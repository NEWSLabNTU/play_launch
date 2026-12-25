//! `path-latency-runtime` (play_launch #140): each job of a node path is
//! judged against the path's `max_latency`, live, from the records
//! `play_launch measure` reads afterwards.
//!
//! - An input-triggered path's job runs from the take of an input to the
//!   publish, on the same thread, of an output carrying the same
//!   `header.stamp` (`measure`'s pairing): the latest such take before the
//!   publish starts the job.
//! - A timer path's job is one timer callback that publishes one of the
//!   path's outputs, from the interceptor's `JobEnd` (sent for real-time
//!   processes, and for every process under `--record-events`). Its response
//!   runs from the callback's start to the latest publish of the path's
//!   outputs on its thread inside it (rlm register K53: a path's measured
//!   response runs from its callback's start to its publish), never to the
//!   job's end: in a multi-threaded executor a thread whose callback has
//!   returned waits on the executor's lock before its next `rcl_wait`, and
//!   the job only closes there (play_launch #202).
//! - Which timer's callbacks are the path's is told by the timer's id, not
//!   by the thread, since a multi-threaded executor runs one timer on many
//!   threads. Each output records the timer ids whose callbacks published
//!   it. A callback is a job of the path only if it published an output of
//!   the path that no other timer has published: an output two timers
//!   publish (a controller's `diagnostics`, also published by its
//!   diagnostic updater's timer) says nothing about whose callback it is.
//!   A path whose outputs all are such is unverified, never judged.
//! - A second timer may publish a shared output only after the first has
//!   ticked for a while. So a job attributed through an output is held for
//!   [`SETTLE_NS`] after that output's first publish, and judged when it is
//!   released (or at the end of the run) only if the output still has one
//!   timer. Only a timer whose first publish of an output comes later than
//!   that can still be mistaken for another; from then on that output no
//!   longer attributes.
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
use std::collections::{HashMap, VecDeque};

/// Takes remembered per thread, newest last: enough for a node that takes
/// several inputs before it publishes.
pub const TAKES_PER_THREAD: usize = 64;
/// Output publishes of timer paths remembered per thread.
pub const PUBLISHES_PER_THREAD: usize = 32;
/// How long after an output's first publish a timer job attributed through
/// it is held, in case another timer publishes it too: ten periods of
/// diagnostic_updater's default 1 s.
pub const SETTLE_NS: u64 = 10_000_000_000;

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
    /// Each of its outputs that a timer callback published was published
    /// by callbacks of two or more timers, so none tells its callbacks.
    AmbiguousTimer,
}

/// One output of timer paths.
#[derive(Debug, Default)]
struct TimerOutput {
    /// The timer paths that list it.
    paths: Vec<usize>,
    /// The rcl timer ids whose callbacks published it.
    timers: Vec<u64>,
    /// When a timer callback first published it.
    first_ns: Option<u64>,
}

impl TimerOutput {
    /// Only timer `id` was seen to publish it.
    fn only(&self, id: u64) -> bool {
        self.timers == [id]
    }
}

/// A timer job waiting for its outputs to settle.
#[derive(Debug)]
struct Held {
    job: Job,
    timer: u64,
    /// The outputs that attributed it.
    by: Vec<usize>,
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
    /// Output publisher ref of a timer path -> its index in `timer_outputs`.
    timer_output_of: HashMap<String, usize>,
    timer_outputs: Vec<TimerOutput>,
    /// Thread -> its recent publishes on timer paths' outputs (time, output).
    timer_pubs: HashMap<u32, VecDeque<(u64, usize)>>,
    /// Timer jobs held until their outputs settle, oldest first.
    held: VecDeque<Held>,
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
                if p.inputs.is_empty() {
                    let n = b.timer_outputs.len();
                    let o = *b.timer_output_of.entry(r.clone()).or_insert(n);
                    if o == n {
                        b.timer_outputs.push(TimerOutput::default());
                    }
                    b.timer_outputs[o].paths.push(i);
                }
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
        let refs: Vec<&String> = refs.collect();
        // A timer path's output: remembered for the callback that ends later.
        if tid != 0 {
            for o in refs.iter().filter_map(|r| self.timer_output_of.get(*r)) {
                let q = self.timer_pubs.entry(tid).or_default();
                if q.len() == PUBLISHES_PER_THREAD {
                    q.pop_front();
                }
                q.push_back((t_ns, *o));
            }
        }
        for i in Self::paths_of(&self.by_output, refs.into_iter()) {
            self.state[i].publishes += 1;
            if paths[i].inputs.is_empty() {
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

    /// A callback of timer `id` ended on `tid`, `elapsed_ns` long, ending at
    /// `end_ns`. Returns the jobs judged now: this callback's, for each path
    /// with an output it published on `tid` inside it that only timer `id`
    /// has published, once that output has settled, and earlier held jobs
    /// that settle now. Each runs from its callback's start to its latest
    /// publish of the path's outputs. The window's end is not the
    /// callback's: a thread of a multi-threaded executor waits on the
    /// executor's lock after the callback returns, inside the window
    /// (play_launch #202).
    pub fn timer_job(&mut self, tid: u32, id: u64, elapsed_ns: u64, end_ns: u64) -> Vec<Job> {
        self.callback_ended(tid, end_ns);
        let start = end_ns.saturating_sub(elapsed_ns);
        // output -> its latest publish in the window.
        let mut latest: HashMap<usize, u64> = HashMap::new();
        if let Some(q) = self.timer_pubs.get_mut(&tid) {
            for &(t, o) in q.iter().filter(|(t, _)| (start..=end_ns).contains(t)) {
                let e = latest.entry(o).or_insert(t);
                *e = (*e).max(t);
            }
            // A later callback on the thread starts after this one ended.
            q.retain(|&(t, _)| t > end_ns);
        }
        for (&o, &t) in &latest {
            let out = &mut self.timer_outputs[o];
            if !out.timers.contains(&id) {
                out.timers.push(id);
            }
            out.first_ns = Some(out.first_ns.map_or(t, |f| f.min(t)));
        }
        let mut paths: Vec<usize> = latest
            .keys()
            .flat_map(|&o| self.timer_outputs[o].paths.iter().copied())
            .collect();
        paths.sort_unstable();
        paths.dedup();
        for i in paths {
            let mine = |o: &usize| self.timer_outputs[*o].paths.contains(&i);
            let by: Vec<usize> = latest
                .keys()
                .copied()
                .filter(|o| mine(o) && self.timer_outputs[*o].only(id))
                .collect();
            if by.is_empty() {
                continue;
            }
            let publish = latest
                .iter()
                .filter(|(o, _)| mine(o))
                .map(|(_, &t)| t)
                .max()
                .unwrap_or(start);
            self.held.push_back(Held {
                job: Job {
                    path: i,
                    response_ns: publish - start,
                    end_ns,
                },
                timer: id,
                by,
            });
        }
        self.release(Some(end_ns))
    }

    /// The held jobs whose outputs settled by `now_ns` (all, at the end of
    /// the run: `None`), each judged only if an output that attributed it
    /// still has only its timer.
    fn release(&mut self, now_ns: Option<u64>) -> Vec<Job> {
        let settled = |out: &TimerOutput| {
            now_ns.is_none_or(|now| out.first_ns.is_some_and(|f| now >= f + SETTLE_NS))
        };
        let mut jobs = Vec::new();
        let mut keep = VecDeque::new();
        for h in std::mem::take(&mut self.held) {
            if !h.by.iter().all(|&o| settled(&self.timer_outputs[o])) {
                keep.push_back(h);
            } else if h.by.iter().any(|&o| self.timer_outputs[o].only(h.timer)) {
                self.state[h.job.path].jobs += 1;
                jobs.push(h.job);
            }
        }
        self.held = keep;
        jobs.sort_by_key(|j| (j.end_ns, j.path));
        jobs
    }

    /// At the end of the run, before [`Self::unverified`]: every job still
    /// held, judged by what the whole run saw.
    pub fn flush(&mut self) -> Vec<Job> {
        self.release(None)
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
                // Outputs timer callbacks published: all by several timers?
                let outs: Vec<&TimerOutput> = paths[i]
                    .outputs
                    .iter()
                    .filter_map(|r| self.timer_output_of.get(r))
                    .map(|&o| &self.timer_outputs[o])
                    .filter(|o| !o.timers.is_empty())
                    .collect();
                if !outs.is_empty() && outs.iter().all(|o| o.timers.len() > 1) {
                    Unverified::AmbiguousTimer
                } else {
                    Unverified::NoTimerCallback
                }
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
            miss: None,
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

    /// A callback is a job of the timer path whose output it published on
    /// its thread inside it; one that published nothing is not judged. The
    /// job is held until the output settles, or the run ends.
    #[test]
    fn a_timer_callback_is_a_job_of_the_paths_it_published_for() {
        let paths = [watch("/n/tick", &[], &["/n/out"])];
        let mut b = PathLatencyBook::new(&paths);
        assert!(b.timer_job(7, 42, 10, 50).is_empty(), "published nothing");
        b.publish(&paths, refs("/n/out").iter(), 7, None, 95);
        assert!(b.timer_job(7, 42, 10, 100).is_empty(), "held to settle");
        // A later callback that publishes nothing is not a job of it.
        assert!(b.timer_job(7, 42, 30, 200).is_empty());
        // A publish on another thread is not this callback's.
        b.publish(&paths, refs("/n/out").iter(), 8, None, 295);
        assert!(b.timer_job(7, 42, 10, 300).is_empty());
        assert_eq!(
            b.flush(),
            [Job {
                path: 0,
                response_ns: 5,
                end_ns: 100
            }]
        );
        assert_eq!(b.state[0].jobs, 1);
    }

    /// play_launch #202: in a multi-threaded executor a thread whose timer
    /// callback has returned waits on the executor's lock until its next
    /// `rcl_wait`, where the job closes. The path's response runs from the
    /// callback's start to its latest publish of the path's outputs (rlm
    /// K53), not to the job's end, on whichever thread ran the timer.
    #[test]
    fn a_timer_paths_response_ends_at_its_publish_not_the_jobs_end() {
        let ms = 1_000_000;
        let paths = [watch("/n/control", &[], &["/n/cmd", "/n/debug"])];
        let mut b = PathLatencyBook::new(&paths);
        let mut responses = Vec::new();
        // One timer, its ticks on three threads in turn: each publishes 2.6
        // ms (and its second output 3 ms) after it starts, then its thread
        // waits ~150 ms on the executor's lock.
        for k in 0..6u64 {
            let tid = 100 + (k % 3) as u32;
            let start = k * 60 * ms;
            b.publish(&paths, refs("/n/cmd").iter(), tid, None, start + 2_600_000);
            b.publish(&paths, refs("/n/debug").iter(), tid, None, start + 3 * ms);
            let end = start + 150 * ms;
            responses.extend(
                b.timer_job(tid, 9, end - start, end)
                    .iter()
                    .map(|j| j.response_ns),
            );
        }
        responses.extend(b.flush().iter().map(|j| j.response_ns));
        assert_eq!(responses, [3 * ms; 6], "start to the latest publish");
        assert_eq!(b.state[0].jobs, 6);
    }

    /// #202 review: a controller's `control` path lists `diagnostics`, which
    /// its diagnostic updater's timer publishes too. Only the control
    /// timer's callbacks, told by its `control_cmd`, are the path's; a path
    /// listing only `diagnostics` is unverified, ambiguous, even for the
    /// control timer's ticks before the updater first published.
    #[test]
    fn a_callback_of_another_timer_publishing_a_shared_output_is_not_a_job() {
        let ms = 1_000_000;
        let paths = [
            watch("/n/control", &[], &["/n/control_cmd", "/n/diagnostics"]),
            watch("/n/diag", &[], &["/n/diagnostics"]),
        ];
        let (a, b_id) = (1u64, 2u64);
        let mut b = PathLatencyBook::new(&paths);
        let mut jobs = Vec::new();
        for k in 0..400u64 {
            // Timer A every 30 ms: control_cmd 2 ms in, diagnostics 3 ms in.
            let start = k * 30 * ms;
            b.publish(
                &paths,
                refs("/n/control_cmd").iter(),
                7,
                None,
                start + 2 * ms,
            );
            b.publish(
                &paths,
                refs("/n/diagnostics").iter(),
                7,
                None,
                start + 3 * ms,
            );
            jobs.extend(b.timer_job(7, a, 5 * ms, start + 5 * ms));
            // Timer B every 1 s, first at 0.5 s: diagnostics 40 ms in,
            // its job closing 50 ms in.
            if k % 33 == 17 {
                let start = start + 10 * ms;
                b.publish(
                    &paths,
                    refs("/n/diagnostics").iter(),
                    7,
                    None,
                    start + 40 * ms,
                );
                jobs.extend(b.timer_job(7, b_id, 50 * ms, start + 50 * ms));
            }
        }
        jobs.extend(b.flush());
        assert_eq!(jobs.len(), 400, "A's ticks only: {:?}", &jobs[..3]);
        assert!(jobs.iter().all(|j| j.path == 0 && j.response_ns == 3 * ms));
        assert_eq!(b.state[1].jobs, 0);
        assert_eq!(b.unverified(&paths), [(1, Unverified::AmbiguousTimer)]);
    }

    /// The jobs held for an output to settle are only those of its first
    /// [`SETTLE_NS`]: once it has settled each later tick is judged as it
    /// ends and nothing stays held, so a long run does not grow the book
    /// (#201). A 1 kHz timer over 60 s holds at most its first 10 s of ticks,
    /// releases them at the first tick past the settle time, and holds
    /// nothing after that.
    #[test]
    fn held_jobs_are_only_an_outputs_first_settle_window_and_are_released() {
        let ms = 1_000_000;
        let paths = [watch("/n/fast", &[], &["/n/out"])];
        let mut b = PathLatencyBook::new(&paths);
        let (tick, ticks) = (ms, 60_000u64);
        let settle_ticks = SETTLE_NS / tick;
        let mut judged = 0usize;
        let mut most_held = 0usize;
        for k in 0..ticks {
            let start = k * tick;
            b.publish(&paths, refs("/n/out").iter(), 7, None, start + tick / 4);
            judged += b.timer_job(7, 1, tick / 2, start + tick / 2).len();
            most_held = most_held.max(b.held.len());
            if k > settle_ticks {
                assert!(b.held.is_empty(), "tick {k}: {} held", b.held.len());
            }
        }
        assert!(
            most_held as u64 <= settle_ticks + 1,
            "held {most_held}, more than the first {settle_ticks} ticks"
        );
        assert_eq!(judged as u64, ticks, "every tick judged once it settled");
        assert!(b.flush().is_empty());
    }
}
