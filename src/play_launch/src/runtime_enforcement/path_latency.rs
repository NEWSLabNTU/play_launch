//! `path-latency-runtime` (play_launch #140): each job of a node path is
//! judged against the path's `max_latency`, live, from the records
//! `play_launch measure` reads afterwards.
//!
//! - An input-triggered path's job runs from the take of an input to the
//!   publish, on the same thread, of an output carrying the same
//!   `header.stamp` (`measure`'s pairing): the latest such take before the
//!   publish starts the job.
//! - A timer path's job is one timer callback, from the interceptor's
//!   `JobEnd` (sent for real-time processes, and for every process under
//!   `--record-events`). A timer is the path's once one of its callbacks
//!   published one of the path's outputs on its thread and inside it; from
//!   then on every callback of that timer is a job of the path.
//!
//! - A path that takes an input and publishes with another stamp (a node
//!   that restamps, or a service handler: requests carry none) is paired
//!   with its own take on the publishing thread inside the same callback:
//!   the latest take of the path's input on that thread with no callback
//!   end recorded between it and the publish (callback ends are recorded
//!   under `--record-events` and for real-time processes; without them
//!   nothing is paired this way).
//!
//! A path with no job is reported unverified at the end of the run, never
//! passed, naming why: its trigger was never taken, its outputs carry no
//! stamp, none carries a stamp it took, or no timer callback of it was seen
//! to publish (play_launch #186). The verdict waits for the end because a
//! path that pairs late (one whose node published at startup, before its
//! first take) used to be latched unverified by its early publishes.

use super::view::PathLatencyWatch;
use std::collections::{HashMap, HashSet, VecDeque};

/// Takes remembered per thread, newest last: enough for a node that takes
/// several inputs before it publishes.
pub const TAKES_PER_THREAD: usize = 64;
/// Output publishes of timer paths remembered per thread.
pub const PUBLISHES_PER_THREAD: usize = 32;

/// One take of a path input.
#[derive(Debug, Clone)]
struct Take {
    /// `None`: no `header.stamp` (a service request, an unstamped type).
    stamp: Option<u64>,
    t_ns: u64,
    paths: Vec<usize>,
}

/// What happened to one path so far.
#[derive(Debug, Default, Clone)]
pub struct PathState {
    /// Jobs judged.
    pub jobs: u64,
    /// Takes of its trigger inputs.
    pub takes: u64,
    /// Output publishes after its first take that no job of it, and no job
    /// of another path, accounts for.
    pub unattributed: u64,
    /// Of those, the ones with a stamp.
    pub unattributed_stamped: u64,
    /// Publishes of its outputs at all.
    pub publishes: u64,
    /// Reported unverified at the end.
    pub reported: bool,
}

/// A job to judge: the path and its response.
#[derive(Debug, Clone, PartialEq)]
pub struct Job {
    pub path: usize,
    pub response_ns: u64,
    pub end_ns: u64,
}

/// Why a path is unverified.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unverified {
    /// Its trigger input was never taken in the run.
    NotTriggered,
    /// It was triggered, but published nothing on its outputs.
    NeverPublished,
    /// Its outputs carry no `header.stamp` (or a zero one), and no callback
    /// boundary paired them with a take.
    Unstamped,
    /// Its outputs carry no stamp it took on the publishing thread.
    NoTakeCarried,
    /// No timer callback was seen to publish its outputs.
    NoTimerCallback,
}

/// The monitor's state.
#[derive(Debug, Default)]
pub struct PathLatencyBook {
    /// Input subscription (or service server) ref -> the paths it triggers.
    by_input: HashMap<String, Vec<usize>>,
    /// Output publisher ref -> the paths that publish it.
    by_output: HashMap<String, Vec<usize>>,
    /// Thread -> its recent takes of path inputs.
    takes: HashMap<u32, VecDeque<Take>>,
    /// Thread -> its recent publishes on timer paths' outputs.
    timer_pubs: HashMap<u32, VecDeque<(u64, usize)>>,
    /// (thread, rcl timer id) -> the timer paths it runs.
    timers: HashMap<(u32, u64), Vec<usize>>,
    /// Thread -> when its latest callback ended.
    callback_end: HashMap<u32, u64>,
    pub state: Vec<PathState>,
}

impl PathLatencyBook {
    pub fn new(paths: &[PathLatencyWatch]) -> Self {
        let mut b = Self {
            state: vec![PathState::default(); paths.len()],
            ..Default::default()
        };
        for (i, p) in paths.iter().enumerate() {
            for r in &p.inputs {
                b.by_input.entry(r.clone()).or_default().push(i);
            }
            for r in &p.outputs {
                b.by_output.entry(r.clone()).or_default().push(i);
            }
        }
        b
    }

    pub fn is_empty(&self) -> bool {
        self.state.is_empty()
    }

    /// The paths among `refs` (a take's or publish's candidate endpoints).
    fn paths_of<'r>(
        index: &HashMap<String, Vec<usize>>,
        refs: impl Iterator<Item = &'r String>,
    ) -> Vec<usize> {
        let mut out: Vec<usize> = refs
            .filter_map(|r| index.get(r))
            .flatten()
            .copied()
            .collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    /// A take on `tid` of a subscription (or a service request) among
    /// `refs`, with `stamp` (`None` when it carries none).
    pub fn take<'a>(
        &mut self,
        refs: impl Iterator<Item = &'a String>,
        tid: u32,
        stamp: Option<u64>,
        t_ns: u64,
    ) {
        let paths = Self::paths_of(&self.by_input, refs);
        if paths.is_empty() {
            return;
        }
        for &i in &paths {
            self.state[i].takes += 1;
        }
        if tid == 0 {
            return;
        }
        let q = self.takes.entry(tid).or_default();
        if q.len() == TAKES_PER_THREAD {
            q.pop_front();
        }
        q.push_back(Take { stamp, t_ns, paths });
    }

    /// A callback on `tid` ended at `end_ns` (any `JobEnd`).
    pub fn callback_ended(&mut self, tid: u32, end_ns: u64) {
        if tid != 0 {
            self.callback_end.insert(tid, end_ns);
        }
    }

    /// A publish on `tid` by a publisher among `refs`. Returns the jobs it
    /// ends (input paths).
    pub fn publish<'a>(
        &mut self,
        paths: &[PathLatencyWatch],
        refs: impl Iterator<Item = &'a String>,
        tid: u32,
        stamp: Option<u64>,
        t_ns: u64,
    ) -> Vec<Job> {
        let mut jobs = Vec::new();
        let mut missed = Vec::new();
        for i in Self::paths_of(&self.by_output, refs) {
            self.state[i].publishes += 1;
            if paths[i].inputs.is_empty() {
                // A timer path: remembered for the callback that ends later.
                if tid != 0 {
                    let q = self.timer_pubs.entry(tid).or_default();
                    if q.len() == PUBLISHES_PER_THREAD {
                        q.pop_front();
                    }
                    q.push_back((t_ns, i));
                }
                continue;
            }
            let takes = self.takes.get(&tid);
            let by_stamp = stamp.and_then(|stamp| {
                takes?
                    .iter()
                    .rev()
                    .find(|t| t.stamp == Some(stamp) && t.t_ns <= t_ns && t.paths.contains(&i))
            });
            // Restamped, or a service handler's: the path's own take in the
            // same callback, when callback ends are recorded on the thread.
            let in_callback = || {
                let since = *self.callback_end.get(&tid)?;
                takes?
                    .iter()
                    .rev()
                    .find(|t| t.paths.contains(&i) && t.t_ns <= t_ns)
                    .filter(|t| t.t_ns > since)
            };
            match by_stamp.or_else(in_callback) {
                Some(t) => {
                    self.state[i].jobs += 1;
                    jobs.push(Job {
                        path: i,
                        response_ns: t_ns - t.t_ns,
                        end_ns: t_ns,
                    });
                }
                // Before its first take, the node was not running this path.
                None if self.state[i].takes > 0 => missed.push(i),
                None => {}
            }
        }
        // A publish that ended another path's job is that path's output.
        if jobs.is_empty() {
            for i in missed {
                self.state[i].unattributed += 1;
                if stamp.is_some() {
                    self.state[i].unattributed_stamped += 1;
                }
            }
        }
        jobs
    }

    /// A timer callback ended: `id` on `tid`, `elapsed_ns` long, ending at
    /// `end_ns`. Returns the jobs it is, one per path its timer runs.
    pub fn timer_job(&mut self, tid: u32, id: u64, elapsed_ns: u64, end_ns: u64) -> Vec<Job> {
        self.callback_ended(tid, end_ns);
        let key = (tid, id);
        if !self.timers.contains_key(&key) {
            let start = end_ns.saturating_sub(elapsed_ns);
            let found: HashSet<usize> = self
                .timer_pubs
                .get(&tid)
                .into_iter()
                .flatten()
                .filter(|(t, _)| (start..=end_ns).contains(t))
                .map(|(_, i)| *i)
                .collect();
            if found.is_empty() {
                return Vec::new();
            }
            let mut paths: Vec<usize> = found.into_iter().collect();
            paths.sort_unstable();
            self.timers.insert(key, paths);
        }
        self.timers[&key]
            .iter()
            .map(|&i| {
                self.state[i].jobs += 1;
                Job {
                    path: i,
                    response_ns: elapsed_ns,
                    end_ns,
                }
            })
            .collect()
    }

    /// At the end of the run: each path no job was judged for, and why.
    /// Each is returned once.
    pub fn unverified(&mut self, paths: &[PathLatencyWatch]) -> Vec<(usize, Unverified)> {
        let mut out = Vec::new();
        for (i, st) in self.state.iter_mut().enumerate() {
            if st.jobs > 0 || st.reported {
                continue;
            }
            let timer = paths[i].inputs.is_empty();
            let why = if timer {
                if st.publishes == 0 {
                    // A timer path that never published: nothing to say.
                    continue;
                }
                Unverified::NoTimerCallback
            } else if st.takes == 0 {
                Unverified::NotTriggered
            } else if st.unattributed == 0 {
                Unverified::NeverPublished
            } else if st.unattributed_stamped == 0 {
                Unverified::Unstamped
            } else {
                Unverified::NoTakeCarried
            };
            st.reported = true;
            out.push((i, why));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn watch(key: &str, inputs: &[&str], outputs: &[&str]) -> PathLatencyWatch {
        PathLatencyWatch {
            key: key.into(),
            inputs: inputs.iter().map(|s| s.to_string()).collect(),
            outputs: outputs.iter().map(|s| s.to_string()).collect(),
            max_latency_ms: 5.0,
        }
    }

    fn refs(r: &str) -> Vec<String> {
        vec![r.to_string()]
    }

    #[test]
    fn a_job_runs_from_the_latest_take_of_its_stamp_on_the_same_thread() {
        let paths = [watch("/n/p", &["/n/in"], &["/n/out"])];
        let mut b = PathLatencyBook::new(&paths);
        b.take(refs("/n/in").iter(), 7, Some(1), 100);
        b.take(refs("/n/in").iter(), 7, Some(1), 110);
        b.take(refs("/n/in").iter(), 8, Some(2), 115);
        // Another thread's take of the stamp does not start this job.
        let jobs = b.publish(&paths, refs("/n/out").iter(), 7, Some(1), 130);
        assert_eq!(
            jobs,
            [Job {
                path: 0,
                response_ns: 20,
                end_ns: 130
            }]
        );
        assert!(
            b.publish(&paths, refs("/n/out").iter(), 7, Some(2), 140)
                .is_empty()
        );
    }

    /// #186: publishes before a path's first take do not count against it,
    /// and a path that pairs late is judged, not latched unverified.
    #[test]
    fn a_path_that_pairs_late_is_judged() {
        let paths = [watch("/n/p", &["/n/in"], &["/n/out"])];
        let mut b = PathLatencyBook::new(&paths);
        for k in 0..100 {
            b.publish(&paths, refs("/n/out").iter(), 7, Some(k + 1000), k);
        }
        assert_eq!(b.state[0].unattributed, 0, "before its first take");
        b.take(refs("/n/in").iter(), 7, Some(1), 200);
        assert_eq!(
            b.publish(&paths, refs("/n/out").iter(), 7, Some(1), 210)
                .len(),
            1
        );
        assert!(b.unverified(&paths).is_empty());
    }

    /// #186: a path never triggered says so; one whose outputs another path
    /// published is not charged for them; the end-of-run reasons.
    #[test]
    fn a_path_with_no_job_says_why_at_the_end() {
        let paths = [
            watch("/n/auto", &["/n/a"], &["/n/out"]),
            watch("/n/ext", &["/n/e"], &["/n/out"]),
            watch("/n/plain", &["/n/p"], &["/n/plain"]),
            watch("/n/restamp", &["/n/r"], &["/n/re"]),
            watch("/n/tick", &[], &["/n/t"]),
        ];
        let mut b = PathLatencyBook::new(&paths);
        b.take(refs("/n/a").iter(), 7, Some(1), 10);
        // forward_auto's publish: /n/ext shares the output and is not charged.
        assert_eq!(
            b.publish(&paths, refs("/n/out").iter(), 7, Some(1), 20)
                .len(),
            1
        );
        b.take(refs("/n/p").iter(), 8, Some(2), 30);
        b.publish(&paths, refs("/n/plain").iter(), 8, None, 40);
        b.take(refs("/n/r").iter(), 9, Some(3), 50);
        b.publish(&paths, refs("/n/re").iter(), 9, Some(99), 60);
        b.publish(&paths, refs("/n/t").iter(), 10, None, 70);
        let mut u = b.unverified(&paths);
        u.sort_unstable_by_key(|(i, _)| *i);
        assert_eq!(
            u,
            [
                (1, Unverified::NotTriggered),
                (2, Unverified::Unstamped),
                (3, Unverified::NoTakeCarried),
                (4, Unverified::NoTimerCallback),
            ]
        );
        assert!(b.unverified(&paths).is_empty(), "each once");
    }

    /// #186: a node that restamps, and a service handler (a request carries
    /// no stamp), are paired with their own take inside the same callback,
    /// only where callback ends are recorded on the thread.
    #[test]
    fn a_restamped_output_pairs_with_its_take_in_the_same_callback() {
        let paths = [watch("/n/p", &["/n/in"], &["/n/out"])];
        let mut b = PathLatencyBook::new(&paths);
        b.take(refs("/n/in").iter(), 7, Some(1), 100);
        assert!(
            b.publish(&paths, refs("/n/out").iter(), 7, Some(5), 110)
                .is_empty(),
            "no callback end recorded on the thread: not paired"
        );
        b.callback_ended(7, 120);
        b.take(refs("/n/in").iter(), 7, None, 130);
        let jobs = b.publish(&paths, refs("/n/out").iter(), 7, Some(6), 135);
        assert_eq!(jobs[0].response_ns, 5);
        b.callback_ended(7, 140);
        assert!(
            b.publish(&paths, refs("/n/out").iter(), 7, Some(7), 150)
                .is_empty(),
            "a later callback is not the take's"
        );
    }

    #[test]
    fn a_timer_is_the_paths_once_a_callback_of_it_published_its_output() {
        let paths = [watch("/n/tick", &[], &["/n/out"])];
        let mut b = PathLatencyBook::new(&paths);
        // A callback that published nothing, before the timer is known.
        assert!(b.timer_job(7, 42, 10, 50).is_empty());
        // One that published inside itself, on its thread.
        b.publish(&paths, refs("/n/out").iter(), 7, None, 95);
        assert_eq!(b.timer_job(7, 42, 10, 100).len(), 1);
        // From then on every callback of it is a job, publishing or not.
        assert_eq!(b.timer_job(7, 42, 30, 200)[0].response_ns, 30);
        // Another timer on the thread is not.
        assert!(b.timer_job(7, 43, 10, 300).is_empty());
    }
}
