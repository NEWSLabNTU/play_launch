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
//! A path whose outputs cannot be attributed to a job is reported
//! unverified, never passed: its outputs carry no stamp, or none carries a
//! stamp the path took on the same thread (the node restamps, or the work
//! crosses threads), or no timer callback of it was seen to publish.

use super::view::PathLatencyWatch;
use std::collections::{HashMap, HashSet, VecDeque};

/// Takes remembered per thread, newest last: enough for a node that takes
/// several inputs before it publishes.
pub const TAKES_PER_THREAD: usize = 64;
/// Output publishes of timer paths remembered per thread.
pub const PUBLISHES_PER_THREAD: usize = 32;
/// Stamped outputs of a path with no job found before it is reported
/// unverified.
pub const UNATTRIBUTED_AFTER: u32 = 20;

/// One take of a path input.
#[derive(Debug, Clone)]
struct Take {
    stamp: u64,
    t_ns: u64,
    paths: Vec<usize>,
}

/// What happened to one path so far.
#[derive(Debug, Default, Clone)]
pub struct PathState {
    /// Jobs judged.
    pub jobs: u64,
    /// Output publishes no job could be attributed to.
    pub unattributed: u32,
    /// Reported unverified.
    pub unverified: bool,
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
    /// Its outputs carry no `header.stamp`, so a publish names no take.
    Unstamped,
    /// Its outputs carry no stamp it took on the publishing thread.
    NoTakeCarried,
    /// No timer callback was seen to publish its outputs.
    NoTimerCallback,
}

/// The monitor's state.
#[derive(Debug, Default)]
pub struct PathLatencyBook {
    /// Input subscription ref -> the paths it triggers.
    by_input: HashMap<String, Vec<usize>>,
    /// Output publisher ref -> the paths that publish it.
    by_output: HashMap<String, Vec<usize>>,
    /// Thread -> its recent takes of path inputs.
    takes: HashMap<u32, VecDeque<Take>>,
    /// Thread -> its recent publishes on timer paths' outputs.
    timer_pubs: HashMap<u32, VecDeque<(u64, usize)>>,
    /// (thread, rcl timer id) -> the timer paths it runs.
    timers: HashMap<(u32, u64), Vec<usize>>,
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

    /// A take on `tid` of a subscription among `refs`, with `stamp` (`None`
    /// when unstamped, which starts no job anyone can find).
    pub fn take<'a>(
        &mut self,
        refs: impl Iterator<Item = &'a String>,
        tid: u32,
        stamp: Option<u64>,
        t_ns: u64,
    ) {
        let (Some(stamp), true) = (stamp, tid != 0) else {
            return;
        };
        let paths = Self::paths_of(&self.by_input, refs);
        if paths.is_empty() {
            return;
        }
        let q = self.takes.entry(tid).or_default();
        if q.len() == TAKES_PER_THREAD {
            q.pop_front();
        }
        q.push_back(Take { stamp, t_ns, paths });
    }

    /// A publish on `tid` by a publisher among `refs`. Returns the jobs it
    /// ends (input paths) and the paths it shows unverified.
    pub fn publish<'a>(
        &mut self,
        paths: &[PathLatencyWatch],
        refs: impl Iterator<Item = &'a String>,
        tid: u32,
        stamp: Option<u64>,
        t_ns: u64,
    ) -> (Vec<Job>, Vec<(usize, Unverified)>) {
        let mut jobs = Vec::new();
        let mut unverified = Vec::new();
        for i in Self::paths_of(&self.by_output, refs) {
            if paths[i].inputs.is_empty() {
                // A timer path: remembered for the callback that ends later.
                if tid != 0 {
                    let q = self.timer_pubs.entry(tid).or_default();
                    if q.len() == PUBLISHES_PER_THREAD {
                        q.pop_front();
                    }
                    q.push_back((t_ns, i));
                }
                if self.state[i].jobs == 0 {
                    self.state[i].unattributed += 1;
                    if self.state[i].unattributed >= UNATTRIBUTED_AFTER && !self.state[i].unverified
                    {
                        self.state[i].unverified = true;
                        unverified.push((i, Unverified::NoTimerCallback));
                    }
                }
                continue;
            }
            let Some(stamp) = stamp else {
                if !self.state[i].unverified {
                    self.state[i].unverified = true;
                    unverified.push((i, Unverified::Unstamped));
                }
                continue;
            };
            let take = self.takes.get(&tid).and_then(|q| {
                q.iter()
                    .rev()
                    .find(|t| t.stamp == stamp && t.t_ns <= t_ns && t.paths.contains(&i))
            });
            match take {
                Some(t) => {
                    self.state[i].jobs += 1;
                    jobs.push(Job {
                        path: i,
                        response_ns: t_ns - t.t_ns,
                        end_ns: t_ns,
                    });
                }
                None if self.state[i].jobs == 0 => {
                    self.state[i].unattributed += 1;
                    if self.state[i].unattributed >= UNATTRIBUTED_AFTER && !self.state[i].unverified
                    {
                        self.state[i].unverified = true;
                        unverified.push((i, Unverified::NoTakeCarried));
                    }
                }
                None => {}
            }
        }
        (jobs, unverified)
    }

    /// A timer callback ended: `id` on `tid`, `elapsed_ns` long, ending at
    /// `end_ns`. Returns the jobs it is, one per path its timer runs.
    pub fn timer_job(&mut self, tid: u32, id: u64, elapsed_ns: u64, end_ns: u64) -> Vec<Job> {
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
        let (jobs, _) = b.publish(&paths, refs("/n/out").iter(), 7, Some(1), 130);
        assert_eq!(
            jobs,
            [Job {
                path: 0,
                response_ns: 20,
                end_ns: 130
            }]
        );
        let (jobs, _) = b.publish(&paths, refs("/n/out").iter(), 7, Some(2), 140);
        assert!(jobs.is_empty());
    }

    #[test]
    fn outputs_no_job_explains_are_unverified() {
        let paths = [
            watch("/n/p", &["/n/in"], &["/n/out"]),
            watch("/n/q", &["/n/in"], &["/n/plain"]),
        ];
        let mut b = PathLatencyBook::new(&paths);
        let (_, u) = b.publish(&paths, refs("/n/plain").iter(), 7, None, 1);
        assert_eq!(u, [(1, Unverified::Unstamped)]);
        let mut seen = Vec::new();
        for k in 0..UNATTRIBUTED_AFTER as u64 {
            // A node that restamps: the output's stamp was never taken.
            seen.extend(
                b.publish(&paths, refs("/n/out").iter(), 7, Some(k + 1), k)
                    .1,
            );
        }
        assert_eq!(seen, [(0, Unverified::NoTakeCarried)]);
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

    #[test]
    fn a_timer_path_whose_callbacks_are_not_recorded_is_unverified() {
        let paths = [watch("/n/tick", &[], &["/n/out"])];
        let mut b = PathLatencyBook::new(&paths);
        let mut seen = Vec::new();
        for k in 0..UNATTRIBUTED_AFTER as u64 {
            seen.extend(b.publish(&paths, refs("/n/out").iter(), 7, None, k).1);
        }
        assert_eq!(seen, [(0, Unverified::NoTimerCallback)]);
    }
}
