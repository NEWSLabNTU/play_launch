//! What each callback used: CPU time, elapsed time, and how often its thread
//! gave up the CPU by itself, which is what blocking looks like.
//!
//! A callback has no hook of its own in rcl. Its executor calls `rcl_take`,
//! `rcl_timer_call` or a request or response take right before it, and one of
//! those or `rcl_wait` after it, so a job runs from one such call to the next
//! on the same thread. It includes the take and the executor's own few
//! microseconds.
//!
//! On only in processes play_launch asks (`PLAY_LAUNCH_INTERCEPTION_JOBS`),
//! the real-time ones: a boundary costs about 0.5 us, most of it two system
//! calls.
//!
//! When several threads wait on one wait set (a multi-threaded executor), a
//! thread that finished its callback blocks on the executor's lock before the
//! next boundary. That is not the callback's, so such a process is marked.

use crate::event::{EventKind, InterceptionEvent, monotonic_ns, thread_cpu_ns, tid};
use parking_lot::Mutex;
use spsc_shm::Producer;
use std::{
    cell::{Cell, RefCell},
    collections::HashMap,
    sync::{
        Arc, OnceLock,
        atomic::{AtomicBool, Ordering::Relaxed},
    },
};

const ENV: &str = "PLAY_LAUNCH_INTERCEPTION_JOBS";

/// What started the job. Read by play_launch's `interception::jobs::Trigger`.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Trigger {
    Message = 1,
    Timer = 2,
    Request = 3,
    Response = 4,
}

/// The thread's counters at a boundary.
#[derive(Clone, Copy)]
struct Reading {
    mono_ns: u64,
    cpu_ns: u64,
    /// Times the thread left the CPU by itself, and by force.
    gave_up: i64,
    preempted: i64,
}

impl Reading {
    fn now() -> Self {
        // SAFETY: getrusage fills the struct it is given.
        let used = unsafe {
            let mut u: libc::rusage = std::mem::zeroed();
            libc::getrusage(libc::RUSAGE_THREAD, &mut u);
            u
        };
        Self {
            mono_ns: monotonic_ns(),
            cpu_ns: thread_cpu_ns(),
            gave_up: used.ru_nvcsw as i64,
            preempted: used.ru_nivcsw as i64,
        }
    }
}

/// A callback that has started.
#[derive(Clone, Copy)]
struct Open {
    trigger: Trigger,
    id: u64,
    start: Reading,
    /// A timer's: how long after its nominal instant it started.
    late_ns: Option<u64>,
}

type Sink = Arc<Mutex<Producer<InterceptionEvent>>>;

static SINK: OnceLock<Sink> = OnceLock::new();
/// Several threads waited on one wait set.
static SHARED: AtomicBool = AtomicBool::new(false);
/// Which thread waits on which wait set.
static WAITERS: Mutex<Option<HashMap<usize, u32>>> = Mutex::new(None);

thread_local! {
    static OPEN: RefCell<Option<Open>> = const { RefCell::new(None) };
    /// rcl implements one take by calling another through the hooked symbol.
    static INSIDE: Cell<bool> = const { Cell::new(false) };
    static LAST_WAIT_SET: Cell<usize> = const { Cell::new(0) };
}

/// Called once, when the process's ring opens.
pub(crate) fn enable(sink: &Sink) {
    if std::env::var_os(ENV).is_some() {
        let _ = SINK.set(sink.clone());
    }
}

/// Run `call`, the rcl call that comes right before a callback. The job it
/// opens is dropped when the call fails: no callback follows.
pub(crate) fn before_callback(trigger: Trigger, id: usize, call: impl FnOnce() -> i32) -> i32 {
    before(trigger, id, || None, call)
}

/// [`before_callback`] for a timer; `late` reads how late its tick is
/// (play_launch #185), and is asked only when callbacks are recorded.
pub(crate) fn before_timer(
    id: usize,
    late: impl FnOnce() -> Option<u64>,
    call: impl FnOnce() -> i32,
) -> i32 {
    before(Trigger::Timer, id, late, call)
}

fn before(
    trigger: Trigger,
    id: usize,
    late: impl FnOnce() -> Option<u64>,
    call: impl FnOnce() -> i32,
) -> i32 {
    let Some(sink) = SINK.get() else {
        return call();
    };
    if INSIDE.with(|i| i.replace(true)) {
        return call();
    }
    let now = Reading::now();
    close(sink, &now);
    let open = Open {
        trigger,
        id: id as u64,
        start: now,
        late_ns: late(),
    };
    OPEN.with(|o| *o.borrow_mut() = Some(open));
    let ret = call();
    if ret != 0 {
        OPEN.with(|o| *o.borrow_mut() = None);
    }
    INSIDE.with(|i| i.set(false));
    ret
}

/// The executor is about to wait on `wait_set`: whatever ran has ended.
pub(crate) fn before_wait(wait_set: usize) {
    let Some(sink) = SINK.get() else {
        return;
    };
    if LAST_WAIT_SET.with(|l| l.replace(wait_set)) != wait_set {
        let me = tid();
        let other = WAITERS
            .lock()
            .get_or_insert_default()
            .insert(wait_set, me)
            .is_some_and(|t| t != me);
        if other {
            SHARED.store(true, Relaxed);
        }
    }
    if OPEN.with(|o| o.borrow().is_some()) {
        close(sink, &Reading::now());
    }
}

fn close(sink: &Sink, now: &Reading) {
    let Some(open) = OPEN.with(|o| o.borrow_mut().take()) else {
        return;
    };
    let event = job_event(&open, now, SHARED.load(Relaxed));
    crate::drop_counter::push_or_count(&mut sink.lock(), &event);
}

fn job_event(open: &Open, end: &Reading, shared: bool) -> InterceptionEvent {
    let start = &open.start;
    let count = |a: i64, b: i64| (b - a).clamp(0, i32::MAX as i64);
    InterceptionEvent {
        kind: EventKind::JobEnd,
        _pad: [
            open.trigger as u8,
            shared as u8,
            open.late_ns.is_some() as u8,
        ],
        topic_hash: end.mono_ns.saturating_sub(start.mono_ns),
        stamp_sec: count(start.gave_up, end.gave_up) as i32,
        stamp_nanosec: count(start.preempted, end.preempted) as u32,
        handle: open.id,
        monotonic_ns: end.mono_ns,
        cpu_ns: end.cpu_ns.saturating_sub(start.cpu_ns),
        tid: tid(),
        // Microseconds, rounded up: 32 bits of nanoseconds end at 4.3 s.
        payload_bytes: u32::try_from(open.late_ns.unwrap_or(0).div_ceil(1000)).unwrap_or(u32::MAX),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn timer(start: Reading, late_ns: Option<u64>) -> Open {
        Open {
            trigger: Trigger::Timer,
            id: 7,
            start,
            late_ns,
        }
    }

    #[test]
    fn a_ticks_lateness_is_told_from_an_unknown_one() {
        let now = Reading::now();
        let sent = |late| {
            let e = job_event(&timer(now, late), &now, false);
            (e._pad[2], e.payload_bytes)
        };
        assert_eq!(sent(Some(30_000_001)), (1, 30_001));
        assert_eq!(sent(Some(0)), (1, 0));
        assert_eq!(sent(None), (0, 0));
        assert_eq!(sent(Some(u64::MAX)), (1, u32::MAX));
    }

    #[test]
    fn a_sleep_is_the_threads_own_and_costs_no_cpu_time() {
        let start = Reading::now();
        std::thread::sleep(std::time::Duration::from_millis(20));
        let slept = job_event(&timer(start, None), &Reading::now(), false);
        assert!(slept.stamp_sec >= 1, "{slept:?}");
        assert!(slept.topic_hash >= 20_000_000 && slept.cpu_ns < 5_000_000);

        let start = Reading::now();
        while Reading::now().cpu_ns < start.cpu_ns + 20_000_000 {}
        let burnt = job_event(&timer(start, None), &Reading::now(), false);
        assert_eq!(burnt.stamp_sec, 0, "{burnt:?}");
        assert!((20_000_000..25_000_000).contains(&burnt.cpu_ns));
    }
}
