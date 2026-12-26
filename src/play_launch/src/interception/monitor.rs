//! The monitor thread: it drains the children's rings and judges the contract
//! (premise N6 of `docs/design/linux-guarantee-chain.md`).
//!
//! It does nothing else, so that it can run above the real-time nodes at a
//! bounded cost. Statistics, files and log lines belong to the ordinary
//! interception task, which gets every event and every verdict from here. This
//! thread waits for nobody: it takes no lock an ordinary thread could hold, and
//! where the ordinary task falls behind, events are dropped and counted rather
//! than waited for.

use super::{ChildConsumer, InterceptionEvent, latency::Histogram};
use crate::runtime_enforcement::{LifecycleState, RuleEngine, monotonic_now_ns};
use play_launch::sched::{AppliedTask, CpuSet, SchedPolicy, thread_deviations};
use serde::Serialize;
use std::{
    path::Path,
    sync::{
        Arc, Mutex, OnceLock,
        atomic::{AtomicBool, Ordering},
        mpsc::{Receiver, SyncSender, TrySendError, sync_channel},
    },
    time::Duration,
};
use tokio::sync::mpsc::UnboundedReceiver;

/// How often the rings are read.
pub const PERIOD: Duration = Duration::from_millis(10);
/// The CPU time one period may use at real-time priority, plus one batch and
/// the check for silence. What is left waits for the next period, so the cost
/// to the nodes below is bounded and a flood shows as delay.
pub const CPU_LIMIT: Duration = Duration::from_millis(2);
/// Events read between two looks at the CPU clock.
const BATCH: u32 = 64;
/// Events held for the ordinary task: about a second of a full Autoware.
pub const QUEUE: usize = 1 << 17;
/// The default of `realtime.monitor_delay_ms`.
pub const DELAY_BOUND_MS: u64 = 50;
pub const FILE_NAME: &str = "monitor.json";

/// What the monitor has done so far.
#[derive(Debug, Clone, Default)]
pub struct Progress {
    /// Everything up to this time (`CLOCK_MONOTONIC`) has been judged.
    judged_to_ns: u64,
    sweeps: u64,
    /// The longest time an event or a silence can have waited, per sweep.
    delay: Histogram,
    /// Sweeps over the bound, and the last of them: when, and how long.
    late: u64,
    last_late: Option<(u64, u64)>,
    cut_short: u64,
    cpu_ns: u64,
    cpu_max_ns: u64,
    events: u64,
    /// Judged, but dropped before the ordinary task counted them.
    uncounted: u64,
}

/// What the rest of play_launch sees of the monitor thread.
pub struct Shared {
    /// It has rules to judge, rather than only events to pass on.
    judges: bool,
    delay_bound: Duration,
    tid: OnceLock<u32>,
    task: OnceLock<AppliedTask>,
    /// The kernel runs it as `task` says, so its CPU time is limited. Stays set
    /// after the stop, for the report.
    real_time: AtomicBool,
    stop: AtomicBool,
    progress: Mutex<Progress>,
}

/// The run's monitor, for the Health page.
static CURRENT: OnceLock<Arc<Shared>> = OnceLock::new();

/// What the Health page reports about the monitor.
#[derive(Debug, Clone, PartialEq)]
pub enum Finding {
    Late {
        /// The latest late wait, or the one in progress.
        delay: Duration,
        bound: Duration,
        real_time: bool,
        /// The longest wait over the run.
        worst: Duration,
        /// Sweeps over the bound, and all sweeps, over the run.
        late: u64,
        sweeps: u64,
    },
    /// It should run at real-time priority and does not.
    NotScheduled(String),
}

/// How long a late sweep stays reported.
const SHOWN_NS: u64 = 60_000_000_000;

/// A share of late sweeps at or past this is material (play_launch #142):
/// detection time is then not bounded for a real part of the run, so the
/// issue is a warning and stays open, however long ago the last late sweep.
pub const LATE_SHARE_MATERIAL: f64 = 0.05;

impl Finding {
    /// The share of sweeps that were late, over the run.
    pub fn late_share(&self) -> Option<f64> {
        match self {
            Finding::Late { late, sweeps, .. } if *sweeps > 0 => {
                Some(*late as f64 / *sweeps as f64)
            }
            _ => None,
        }
    }
}

/// Whether the run's detection time was bounded: written to `run_info.json`
/// and logged at the end of the run (play_launch #142).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Detection {
    /// No sweep was over the bound.
    pub bounded: bool,
    /// The monitor ran at its planned real-time priority.
    pub real_time: bool,
    pub bound_ms: f64,
    pub sweeps: u64,
    pub late_sweeps: u64,
    pub late_share: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_ms: Option<f64>,
}

impl Detection {
    /// The run summary's line for an unbounded run.
    pub fn summary(&self) -> Option<String> {
        (!self.bounded).then(|| {
            format!(
                "detection not bounded: the contract monitor was late in {:.0}% of its \
                 sweeps ({} of {}), at most {:.0} ms against `realtime.monitor_delay_ms` of \
                 {:.0} ms{}",
                self.late_share * 100.0,
                self.late_sweeps,
                self.sweeps,
                self.max_ms.unwrap_or_default(),
                self.bound_ms,
                if self.real_time {
                    ""
                } else {
                    "; it ran as an ordinary thread, so a violation's reported time can lag \
                     by that much"
                }
            )
        })
    }
}

pub fn findings() -> Vec<Finding> {
    CURRENT
        .get()
        .map(|s| s.findings(monotonic_now_ns()))
        .unwrap_or_default()
}

impl Shared {
    pub fn new(judges: bool, delay_bound: Duration) -> Arc<Self> {
        Arc::new(Self {
            judges,
            delay_bound,
            tid: OnceLock::new(),
            task: OnceLock::new(),
            real_time: AtomicBool::new(false),
            stop: AtomicBool::new(false),
            progress: Mutex::default(),
        })
    }

    pub fn stop(&self) {
        self.stop.store(true, Ordering::Release);
    }

    /// Run the thread as `task`. `Err` says why it stays an ordinary thread.
    pub async fn schedule(
        &self,
        helper: Option<&crate::execution::rt_helper_client::SchedHelper>,
        task: AppliedTask,
    ) -> Result<(), String> {
        let tid = *self.tid.get().ok_or("the monitor thread did not start")?;
        let _ = self.task.set(task.clone());
        match helper {
            Some(h) => h.apply_own_thread(tid, &task).await,
            None => play_launch::sched::apply_thread(tid, &task),
        }
        .map_err(|e| e.to_string())?;
        match self.deviation() {
            Some(how) => Err(how),
            None => {
                self.real_time.store(true, Ordering::Release);
                Ok(())
            }
        }
    }

    /// How the kernel's scheduling of the thread differs from the plan.
    fn deviation(&self) -> Option<String> {
        let (tid, task) = (*self.tid.get()?, self.task.get()?);
        let found = thread_deviations(std::process::id(), tid, task);
        (!found.is_empty()).then(|| crate::execution::sched_audit::describe(&found))
    }

    fn findings(&self, now_ns: u64) -> Vec<Finding> {
        if !self.judges || self.stop.load(Ordering::Acquire) {
            return Vec::new();
        }
        let p = self.progress.lock().unwrap().clone();
        let bound_ns = self.delay_bound.as_nanos() as u64;
        // Not back from a sweep yet: a stuck or starved thread reports nothing.
        let waiting = now_ns.saturating_sub(p.judged_to_ns);
        let recent = p
            .last_late
            .filter(|&(at, _)| now_ns.saturating_sub(at) < SHOWN_NS)
            .map(|(_, delay)| delay);
        let current = (p.judged_to_ns > 0 && waiting > bound_ns).then_some(waiting);
        let delay = current.max(recent);
        let worst = current.unwrap_or(0).max(p.delay.max_ns());
        let material = p.late > 0 && p.late as f64 >= LATE_SHARE_MATERIAL * p.sweeps as f64;
        let mut out = Vec::new();
        if delay.is_some() || material {
            out.push(Finding::Late {
                delay: Duration::from_nanos(delay.unwrap_or(worst)),
                bound: self.delay_bound,
                real_time: self.real_time.load(Ordering::Acquire),
                worst: Duration::from_nanos(worst),
                late: p.late,
                sweeps: p.sweeps,
            });
        }
        out.extend(self.deviation().map(Finding::NotScheduled));
        out
    }

    /// Whether detection time was bounded over the run so far; `None` when
    /// the monitor judges nothing or has not swept yet.
    pub fn detection(&self) -> Option<Detection> {
        let p = self.progress.lock().unwrap().clone();
        (self.judges && p.sweeps > 0).then(|| Detection {
            bounded: p.late == 0,
            real_time: self.real_time.load(Ordering::Acquire),
            bound_ms: self.delay_bound.as_secs_f64() * 1e3,
            sweeps: p.sweeps,
            late_sweeps: p.late,
            late_share: p.late as f64 / p.sweeps as f64,
            max_ms: p.delay.max_ms(),
        })
    }

    /// Write what the monitor did to `interception/monitor.json`.
    pub fn write(&self, dir: &Path) -> std::io::Result<()> {
        #[derive(Serialize)]
        struct Report {
            judges: bool,
            /// Absent while it runs as an ordinary thread.
            #[serde(skip_serializing_if = "Option::is_none")]
            scheduling: Option<String>,
            period_ms: f64,
            #[serde(skip_serializing_if = "Option::is_none")]
            cpu_limit_ms: Option<f64>,
            delay_bound_ms: f64,
            delay_p50_ms: Option<f64>,
            delay_p99_ms: Option<f64>,
            delay_max_ms: Option<f64>,
            sweeps: u64,
            sweeps_late: u64,
            sweeps_cut_short: u64,
            cpu_ms: f64,
            cpu_max_per_period_ms: f64,
            events: u64,
            events_not_counted: u64,
        }
        let p = self.progress.lock().unwrap().clone();
        let ms = |d: Duration| d.as_secs_f64() * 1e3;
        let real_time = self.real_time.load(Ordering::Acquire);
        let report = Report {
            judges: self.judges,
            scheduling: self.task.get().filter(|_| real_time).map(describe),
            period_ms: ms(PERIOD),
            cpu_limit_ms: real_time.then_some(ms(CPU_LIMIT)),
            delay_bound_ms: ms(self.delay_bound),
            delay_p50_ms: p.delay.quantile_ms(0.5),
            delay_p99_ms: p.delay.quantile_ms(0.99),
            delay_max_ms: p.delay.max_ms(),
            sweeps: p.sweeps,
            sweeps_late: p.late,
            sweeps_cut_short: p.cut_short,
            cpu_ms: p.cpu_ns as f64 / 1e6,
            cpu_max_per_period_ms: p.cpu_max_ns as f64 / 1e6,
            events: p.events,
            events_not_counted: p.uncounted,
        };
        std::fs::create_dir_all(dir)?;
        std::fs::write(dir.join(FILE_NAME), serde_json::to_vec_pretty(&report)?)
    }

    pub fn uncounted(&self) -> u64 {
        self.progress.lock().unwrap().uncounted
    }
}

pub fn describe(task: &AppliedTask) -> String {
    let cpus = match &task.cpus {
        Some(c) => format!("CPUs {c}"),
        None => "any CPU".into(),
    };
    format!("{} {} on {cpus}", task.policy.name(), task.priority)
}

/// Where the monitor runs: above every real-time node, and off their CPUs when
/// they leave any. `real_time` are the nodes' priorities, `their_cpus` the CPUs
/// they are confined to, `allowed` those play_launch may use.
pub fn placement(
    real_time: impl Iterator<Item = i32>,
    their_cpus: Option<&std::collections::BTreeSet<u32>>,
    allowed: impl IntoIterator<Item = u32>,
) -> AppliedTask {
    // 99 is the kernel's own (`migration/N`).
    let priority = (real_time.max().unwrap_or(0) + 1).clamp(1, 98);
    let free = their_cpus
        .map(|taken| CpuSet::new(allowed.into_iter().filter(|c| !taken.contains(c))))
        .filter(|free| !free.is_empty());
    AppliedTask {
        policy: SchedPolicy::Fifo,
        priority,
        nice: 0,
        cpus: free,
        uclamp: None,
        reservation: None,
        task_name: "monitor".into(),
    }
}

/// What the ordinary task gets, in the order it was read.
#[derive(Debug, Clone, Copy)]
pub enum Forwarded {
    /// One event of a child's ring, with its sample id where it has one.
    Event(u32, InterceptionEvent, Option<super::sample::SampleTag>),
    /// Every ring was read since `began_ns`, so whatever happened before it is
    /// in the queue ahead of this, but for the run's `lost` events: those that
    /// found their ring full, and those that did not fit in this queue.
    Swept { began_ns: u64, lost: u64 },
}

/// What the thread hands back when it stops.
pub struct Finished {
    pub consumers: Vec<ChildConsumer>,
    pub engine: Option<RuleEngine>,
}

pub struct Monitor {
    consumers: Vec<ChildConsumer>,
    engine: Option<RuleEngine>,
    lifecycle: Option<UnboundedReceiver<(String, LifecycleState)>>,
    to: SyncSender<Forwarded>,
    shared: Arc<Shared>,
    /// The sweep in progress: when it began, and the ring it has reached.
    began_ns: Option<u64>,
    ring: usize,
    /// Events still to read from `ring` in this sweep: those it held when
    /// the sweep reached it (#85). Events pushed later belong to the next
    /// sweep, so a ring that refills as fast as it is read cannot hold a
    /// sweep, and silence judgement with it, forever.
    quota: Option<usize>,
    progress: Progress,
}

impl Monitor {
    pub fn new(
        consumers: Vec<ChildConsumer>,
        engine: Option<RuleEngine>,
        lifecycle: Option<UnboundedReceiver<(String, LifecycleState)>>,
        shared: Arc<Shared>,
    ) -> (Self, Receiver<Forwarded>) {
        let (to, events) = sync_channel(QUEUE);
        let monitor = Self {
            consumers,
            engine,
            lifecycle,
            to,
            shared,
            began_ns: None,
            ring: 0,
            quota: None,
            progress: Progress {
                judged_to_ns: monotonic_now_ns(),
                ..Default::default()
            },
        };
        (monitor, events)
    }

    /// Start the thread. It ends, and closes the event queue, after
    /// [`Shared::stop`].
    pub fn spawn(self) -> std::io::Result<std::thread::JoinHandle<Finished>> {
        let shared = self.shared.clone();
        let _ = CURRENT.set(shared.clone());
        let (ready, started) = std::sync::mpsc::channel();
        let thread = std::thread::Builder::new()
            .name("pl-monitor".into())
            .spawn(move || {
                // SAFETY: gettid(2) takes nothing and cannot fail.
                let tid = unsafe { libc::syscall(libc::SYS_gettid) } as u32;
                let _ = self.shared.tid.set(tid);
                let _ = ready.send(());
                self.run()
            })?;
        let _ = started.recv();
        Ok(thread)
    }

    fn run(mut self) -> Finished {
        let mut next = monotonic_now_ns();
        while !self.shared.stop.load(Ordering::Acquire) {
            self.pass();
            next += PERIOD.as_nanos() as u64;
            let now = monotonic_now_ns();
            // Behind: start afresh rather than running without a pause.
            if next <= now {
                next = now + PERIOD.as_nanos() as u64;
            }
            std::thread::sleep(Duration::from_nanos(next - now));
        }
        // The rest has no time limit, so it is not real-time work.
        if self.shared.real_time.load(Ordering::Acquire) {
            let param = libc::sched_param { sched_priority: 0 };
            // SAFETY: lowers the calling thread, which needs no privilege.
            unsafe { libc::sched_setscheduler(0, libc::SCHED_OTHER, &param) };
        }
        self.take_lifecycle();
        for child in 0..self.consumers.len() {
            while let Some(mut event) = self.consumers[child].consumer.pop() {
                self.progress.events += 1;
                let tag = super::sample::split(&mut event);
                if let Some(re) = self.engine.as_mut() {
                    re.observe_tagged(&event, tag);
                }
                if tag.is_some_and(|t| t.status.withdrawn()) {
                    continue;
                }
                // The ordinary task reads until this side is closed.
                let _ = self.to.send(Forwarded::Event(child as u32, event, tag));
            }
        }
        // Whatever a child lost since the last sweep.
        let _ = self.to.send(Forwarded::Swept {
            began_ns: 0,
            lost: self.lost(),
        });
        // Everything is read: judge what the run's end decides (#81).
        if let Some(re) = self.engine.as_mut() {
            re.finish(monotonic_now_ns());
        }
        *self.shared.progress.lock().unwrap() = self.progress;
        Finished {
            consumers: self.consumers,
            engine: self.engine,
        }
    }

    fn take_lifecycle(&mut self) {
        if let (Some(rx), Some(re)) = (self.lifecycle.as_mut(), self.engine.as_mut()) {
            while let Ok((fqn, state)) = rx.try_recv() {
                re.set_lifecycle_state(&fqn, state);
            }
        }
    }

    /// One period: read what the rings hold and judge it.
    fn pass(&mut self) {
        let _cost =
            crate::util::self_cost::section(crate::util::self_cost::Subsystem::Interception);
        let cpu_start = crate::util::self_cost::thread_cpu_ns();
        // First, so that the events below are judged in the latest state.
        self.take_lifecycle();
        let limited = self.shared.real_time.load(Ordering::Acquire);
        let done = self.sweep(|| {
            limited
                && crate::util::self_cost::thread_cpu_ns().saturating_sub(cpu_start)
                    >= CPU_LIMIT.as_nanos() as u64
        });
        let p = &mut self.progress;
        p.cut_short += u64::from(!done);
        let cpu = crate::util::self_cost::thread_cpu_ns().saturating_sub(cpu_start);
        p.cpu_ns += cpu;
        p.cpu_max_ns = p.cpu_max_ns.max(cpu);
        // A reader holds it for a copy at most; the next period publishes.
        if let Ok(mut shared) = self.shared.progress.try_lock() {
            shared.clone_from(&self.progress);
        }
    }

    /// Events of the run so far that the ordinary task never gets.
    fn lost(&self) -> u64 {
        let rings = self.consumers.iter().map(|c| c.consumer.lost());
        rings.sum::<u64>() + self.progress.uncounted
    }

    /// Read every ring once, going on where the last period stopped. False
    /// when `spent` ended it early.
    fn sweep(&mut self, spent: impl Fn() -> bool) -> bool {
        let began = *self.began_ns.get_or_insert_with(monotonic_now_ns);
        if let Some(re) = self.engine.as_mut() {
            re.set_sweep(crate::runtime_enforcement::SweepDetection {
                judged_to_ns: self.progress.judged_to_ns,
                bound_ns: self.shared.delay_bound.as_nanos() as u64,
                real_time: self.shared.real_time.load(Ordering::Acquire),
            });
        }
        let mut read = 0;
        while let Some(child) = self.consumers.get_mut(self.ring) {
            // Everything published before the sweep began is in the ring by
            // now, so reading what it holds now is enough (#85).
            let quota = self.quota.get_or_insert_with(|| child.consumer.len());
            while *quota > 0 {
                let Some(mut event) = child.consumer.pop() else {
                    break;
                };
                *quota -= 1;
                self.progress.events += 1;
                // A sample id rides in the stamp fields of an unstamped
                // message (#329): out before anything reads a stamp.
                let tag = super::sample::split(&mut event);
                if let Some(re) = self.engine.as_mut() {
                    re.observe_tagged(&event, tag);
                }
                // A withdrawn publish is no publish (its call failed).
                if tag.is_some_and(|t| t.status.withdrawn()) {
                    read += 1;
                    continue;
                }
                if let Err(TrySendError::Full(_)) =
                    self.to
                        .try_send(Forwarded::Event(self.ring as u32, event, tag))
                {
                    self.progress.uncounted += 1;
                }
                read += 1;
                if read % BATCH == 0 && spent() {
                    return false;
                }
            }
            self.quota = None;
            self.ring += 1;
        }
        self.ring = 0;
        self.began_ns = None;
        // Where this does not fit, the next sweep's says as much.
        let _ = self.to.try_send(Forwarded::Swept {
            began_ns: began,
            lost: self.lost(),
        });
        // Silence is judged only once every ring was read, and only up to the
        // time that began: an event later than that can still be unread.
        if let Some(re) = self.engine.as_mut() {
            re.tick(began);
        }
        let end = monotonic_now_ns();
        let p = &mut self.progress;
        // Something that happened just after the last sweep began waited until
        // now, and nothing waited longer.
        let delay = end.saturating_sub(p.judged_to_ns);
        p.judged_to_ns = began;
        p.sweeps += 1;
        p.delay.add(delay);
        if delay > self.shared.delay_bound.as_nanos() as u64 {
            p.late += 1;
            p.last_late = Some((end, delay));
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::interception::EventKind;

    fn rings(
        n: usize,
    ) -> (
        Vec<ChildConsumer>,
        Vec<spsc_shm::Producer<InterceptionEvent>>,
    ) {
        (0..n)
            .map(|i| {
                let (shm_fd, event_fd) = spsc_shm::create::<InterceptionEvent>(1024).unwrap();
                // SAFETY: one producer and one consumer of a ring just made.
                let (consumer, producer) = unsafe {
                    (
                        spsc_shm::Consumer::from_raw_fd(shm_fd).unwrap(),
                        spsc_shm::Producer::from_raw_fd(shm_fd).unwrap(),
                    )
                };
                let child = ChildConsumer {
                    node_name: format!("/n{i}"),
                    consumer,
                    event_fd,
                    shm_fd,
                };
                (child, producer)
            })
            .unzip()
    }

    fn event() -> InterceptionEvent {
        InterceptionEvent {
            kind: EventKind::Publish,
            _pad: [0; 3],
            topic_hash: 1,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: 0,
            monotonic_ns: monotonic_now_ns(),
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }

    fn monitor(
        n: usize,
    ) -> (
        Monitor,
        Receiver<Forwarded>,
        Vec<spsc_shm::Producer<InterceptionEvent>>,
    ) {
        let (consumers, producers) = rings(n);
        let shared = Shared::new(true, Duration::from_millis(50));
        let (m, events) = Monitor::new(consumers, None, None, shared);
        (m, events, producers)
    }

    #[test]
    fn a_sweep_cut_short_goes_on_where_it_stopped_and_counts_the_whole_wait() {
        let (mut m, events, mut p) = monitor(2);
        for _ in 0..200 {
            p[0].push(&event()).unwrap();
        }
        p[1].push(&event()).unwrap();
        let began = m.progress.judged_to_ns;
        assert!(!m.sweep(|| true));
        assert_eq!(m.progress.events, 64, "one batch");
        assert_eq!(m.progress.sweeps, 0, "nothing is judged as silent yet");
        assert!(!m.sweep(|| true));
        std::thread::sleep(Duration::from_millis(20));
        assert!(m.sweep(|| false));
        assert_eq!((m.progress.events, m.progress.sweeps), (201, 1));
        let all: Vec<_> = events.try_iter().collect();
        let [
            ..,
            Forwarded::Event(last, ..),
            Forwarded::Swept { began_ns, .. },
        ] = all[..]
        else {
            panic!("one sweep, told once and last: {all:?}")
        };
        assert_eq!(last, 1, "the second child was read last");
        assert_eq!(all.len(), 202);
        assert_eq!(began_ns, m.progress.judged_to_ns);
        assert!(m.progress.delay.max_ms().unwrap() >= 20.0);
        let judged_to = m.progress.judged_to_ns;
        assert!(judged_to > began && judged_to < monotonic_now_ns() - 20_000_000);

        // The ring holds 1024. What finds it full is told by the next sweep,
        // though the child reports nothing.
        for _ in 0..1027 {
            let _ = p[0].push(&event());
        }
        assert!(m.sweep(|| false));
        let last = events.try_iter().last();
        assert!(
            matches!(last, Some(Forwarded::Swept { lost: 3, .. })),
            "{last:?}"
        );
    }

    /// The thread judges the end of the run after its last drain (#81).
    #[test]
    fn the_thread_judges_the_end_of_the_run() {
        use crate::{
            cli::options::EnforceMode,
            runtime_enforcement::{RuleEngine, view::ContractView},
        };
        let (consumers, _producers) = rings(1);
        let dir = tempfile::tempdir().unwrap();
        let engine = RuleEngine::new(
            std::sync::Arc::new(ContractView::default()),
            EnforceMode::Warn,
            dir.path(),
        );
        let shared = Shared::new(false, Duration::from_millis(50));
        let (m, _events) = Monitor::new(consumers, Some(engine), None, shared.clone());
        let thread = m.spawn().unwrap();
        shared.stop();
        let done = thread.join().unwrap();
        assert!(done.engine.expect("the engine comes back").finished());
    }

    /// A ring refilled as fast as it is read cannot hold a sweep open (#85):
    /// a sweep reads what each ring held when it got there, so it ends, and
    /// silence is judged, after a bounded number of cut-short sweeps.
    #[test]
    fn a_ring_that_keeps_refilling_does_not_hold_the_sweep_open() {
        let (mut m, _events, mut p) = monitor(2);
        for _ in 0..100 {
            p[0].push(&event()).unwrap();
        }
        let mut done = false;
        for _ in 0..20 {
            // Each time the sweep stops at its budget, the producer has
            // pushed a batch more.
            if m.sweep(|| true) {
                done = true;
                break;
            }
            for _ in 0..64 {
                p[0].push(&event()).unwrap();
            }
        }
        assert!(
            done,
            "the sweep never ended: {} events read",
            m.progress.events
        );
        assert_eq!(m.progress.sweeps, 1);
    }

    #[test]
    fn a_full_queue_costs_the_count_and_never_a_wait() {
        let (mut m, _events, mut p) = monitor(1);
        let (to, _held) = sync_channel(2);
        m.to = to;
        for _ in 0..5 {
            p[0].push(&event()).unwrap();
        }
        assert!(m.sweep(|| false));
        assert_eq!((m.progress.events, m.progress.uncounted), (5, 3));
    }

    #[test]
    fn a_late_sweep_and_a_stuck_thread_are_both_reported() {
        let ms = 1_000_000;
        let s = Shared::new(true, Duration::from_millis(50));
        let late = |now| match s.findings(now)[..] {
            [] => None,
            [Finding::Late { delay, .. }] => Some(delay.as_millis()),
            ref other => panic!("{other:?}"),
        };
        assert_eq!(late(1_000 * ms), None, "not started");
        s.progress.lock().unwrap().judged_to_ns = 1_000 * ms;
        assert_eq!(late(1_040 * ms), None);
        assert_eq!(late(1_200 * ms), Some(200), "no sweep since");
        {
            let mut p = s.progress.lock().unwrap();
            (p.judged_to_ns, p.last_late) = (2_000 * ms, Some((1_990 * ms, 80 * ms)));
        }
        assert_eq!(late(2_010 * ms), Some(80));
        s.progress.lock().unwrap().judged_to_ns = 70_000 * ms;
        assert_eq!(late(70_010 * ms), None, "shown for a minute");
    }

    /// play_launch #142: the finding carries the run's worst wait and late
    /// share, and stays while the share is material, however long ago the
    /// last late sweep; the run's detection says it was not bounded.
    #[test]
    fn a_run_of_late_sweeps_is_reported_by_its_share_and_worst() {
        let ms = 1_000_000;
        let s = Shared::new(true, Duration::from_millis(50));
        {
            let mut p = s.progress.lock().unwrap();
            for i in 0..100u64 {
                let delay = if i % 2 == 0 { 92 * ms } else { 10 * ms };
                p.delay.add(delay);
                p.sweeps += 1;
                if delay > 50 * ms {
                    p.late += 1;
                    p.last_late = Some((1_000 * ms + i * 10 * ms, delay));
                }
            }
            p.delay.add(767 * ms);
            p.sweeps += 1;
            p.late += 1;
            p.judged_to_ns = 100_000 * ms;
        }
        // Long after the last late sweep: still reported, by its share.
        let f = s.findings(100_010 * ms);
        let [
            Finding::Late {
                worst,
                late,
                sweeps,
                ..
            },
        ] = &f[..]
        else {
            panic!("{f:?}");
        };
        assert_eq!((worst.as_millis(), *late, *sweeps), (767, 51, 101));
        assert!(f[0].late_share().unwrap() > LATE_SHARE_MATERIAL);
        let d = s.detection().unwrap();
        assert!(!d.bounded);
        let line = d.summary().unwrap();
        assert!(line.contains("50% of its sweeps (51 of 101)"), "{line}");
        assert!(line.contains("at most 767 ms"), "{line}");

        // One late sweep in a long run is not material: shown for a minute.
        let s = Shared::new(true, Duration::from_millis(50));
        {
            let mut p = s.progress.lock().unwrap();
            (p.sweeps, p.late, p.judged_to_ns) = (1_000, 1, 100_000 * ms);
            p.last_late = Some((1_000 * ms, 63 * ms));
        }
        assert!(s.findings(100_010 * ms).is_empty());
        assert!(s.detection().unwrap().summary().is_some());
    }

    #[test]
    fn it_runs_above_the_nodes_and_off_their_cpus() {
        let t = placement([40, 60].into_iter(), Some(&[2, 3].into()), 0..4);
        assert_eq!(
            describe(&t),
            "SCHED_FIFO 61 on CPUs 0-1".replace("0-1", &CpuSet::new([0, 1]).to_string())
        );
        // No CPU is left, or a node may run on any: priority alone.
        assert_eq!(
            placement([98].into_iter(), Some(&[0, 1].into()), 0..2).cpus,
            None
        );
        let t = placement([98].into_iter(), None, 0..2);
        assert_eq!((t.priority, t.cpus), (98, None));
    }

    #[test]
    fn the_thread_reads_until_stopped_and_drains_what_is_left() {
        let (m, events, mut p) = monitor(1);
        let shared = m.shared.clone();
        let thread = m.spawn().unwrap();
        p[0].push(&event()).unwrap();
        let mut read = std::iter::repeat_with(|| events.recv_timeout(Duration::from_secs(5)));
        assert!(read.any(|e| matches!(e.unwrap(), Forwarded::Event(0, ..))));
        shared.stop();
        for _ in 0..10 {
            p[0].push(&event()).unwrap();
        }
        let left = events
            .iter()
            .filter(|e| matches!(e, Forwarded::Event(..)))
            .count();
        assert_eq!(left, 10);
        assert_eq!(thread.join().unwrap().consumers.len(), 1);
    }
}
