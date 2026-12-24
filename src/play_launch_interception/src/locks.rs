//! How long the middleware holds its locks (play_launch #124, part (a)): the
//! Rust half of `locks.c`.
//!
//! `locks.c` wraps the pthread mutex, read-write lock and condition-wait
//! entry points and keeps, per lock, the holds and the longest in wall and
//! CPU time. Here it is switched on (`PLAY_LAUNCH_INTERCEPTION_LOCKS`, which
//! play_launch sets in its real-time processes when `interception.locks` is
//! on) and read: once a second, and once more at exit, each lock held since
//! the last reading becomes one `LockHolds` event. One event per lock and
//! second, never one per hold, which would be the lock rate.
//!
//! It measures and never changes a lock. What it reports is the largest
//! hold seen, never a bound.

use crate::event::{EventKind, InterceptionEvent, monotonic_ns};
use parking_lot::Mutex;
use spsc_shm::Producer;
use std::{
    collections::HashMap,
    sync::{Arc, OnceLock},
};

const ENV: &str = "PLAY_LAUNCH_INTERCEPTION_LOCKS";

/// The names the dynamic linker binds, each a jump (not a call) to its
/// wrapper in `locks.c`, so the wrapper still sees the original caller's
/// return address. A cdylib exports only symbols Rust defines; the C ones
/// would stay local.
macro_rules! trampolines {
    ($($name:ident => $target:ident),* $(,)?) => {
        unsafe extern "C" {
            $(fn $target();)*
        }
        $(
            #[unsafe(no_mangle)]
            #[unsafe(naked)]
            pub unsafe extern "C" fn $name() {
                #[cfg(target_arch = "x86_64")]
                core::arch::naked_asm!("jmp {t}", t = sym $target);
                #[cfg(target_arch = "aarch64")]
                core::arch::naked_asm!("b {t}", t = sym $target);
            }
        )*
    };
}

trampolines! {
    pthread_mutex_lock => pl_w_pthread_mutex_lock,
    pthread_mutex_trylock => pl_w_pthread_mutex_trylock,
    pthread_mutex_timedlock => pl_w_pthread_mutex_timedlock,
    pthread_mutex_clocklock => pl_w_pthread_mutex_clocklock,
    pthread_mutex_unlock => pl_w_pthread_mutex_unlock,
    pthread_rwlock_rdlock => pl_w_pthread_rwlock_rdlock,
    pthread_rwlock_wrlock => pl_w_pthread_rwlock_wrlock,
    pthread_rwlock_tryrdlock => pl_w_pthread_rwlock_tryrdlock,
    pthread_rwlock_trywrlock => pl_w_pthread_rwlock_trywrlock,
    pthread_rwlock_unlock => pl_w_pthread_rwlock_unlock,
    pthread_cond_wait => pl_w_pthread_cond_wait,
    pthread_cond_timedwait => pl_w_pthread_cond_timedwait,
    pthread_cond_clockwait => pl_w_pthread_cond_clockwait,
}

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct Row {
    lock: u64,
    holds: u64,
    off_cpu: u64,
    max_wall: u64,
    max_cpu: u64,
    lib: u8,
    kind: u8,
}

unsafe extern "C" {
    fn pl_locks_enable(mode: libc::c_int);
    fn pl_locks_row(i: usize, out: *mut Row) -> libc::c_int;
    fn pl_locks_lost() -> u64;
}

type Sink = Arc<Mutex<Producer<InterceptionEvent>>>;

static SINK: OnceLock<Sink> = OnceLock::new();
/// Holds already reported, per lock.
static REPORTED: Mutex<Option<HashMap<u64, (u64, u64)>>> = Mutex::new(None);

/// Called once, when the process's ring opens.
pub(crate) fn enable(sink: &Sink) {
    // `cpu`: the holder's CPU time too, at about 20 times the cost.
    let mode = match std::env::var(ENV).as_deref() {
        Ok("cpu") => 1 | 4,
        Ok(_) => 1,
        Err(_) => return,
    };
    if SINK.set(sink.clone()).is_err() {
        return;
    }
    // SAFETY: stores a flag the wrappers read.
    unsafe { pl_locks_enable(mode) };
    let _ = std::thread::Builder::new()
        .name("pl-locks".into())
        .spawn(|| {
            loop {
                std::thread::sleep(std::time::Duration::from_secs(1));
                flush();
            }
        });
    // SAFETY: registers a plain function.
    unsafe { libc::atexit(flush_at_exit) };
}

extern "C" fn flush_at_exit() {
    flush();
}

/// One event per lock held since the last call.
fn flush() {
    let Some(sink) = SINK.get() else {
        return;
    };
    let now = monotonic_ns();
    let mut events = Vec::new();
    {
        let mut reported = REPORTED.lock();
        let reported = reported.get_or_insert_default();
        let mut i = 0;
        let mut row = Row::default();
        // SAFETY: `row` is a valid `Row` for the C side to fill.
        while unsafe { pl_locks_row(i, &mut row) } != 0 {
            i += 1;
            if row.lock == 0 || row.holds == 0 {
                continue;
            }
            let last = reported.entry(row.lock).or_insert((0, 0));
            if last.0 == row.holds {
                continue;
            }
            let (holds, off) = (row.holds - last.0, row.off_cpu.saturating_sub(last.1));
            *last = (row.holds, row.off_cpu);
            events.push(hold_event(&row, holds, off, now));
        }
    }
    // SAFETY: reads a counter.
    let lost = unsafe { pl_locks_lost() };
    let mut sink = sink.lock();
    for e in &events {
        crate::drop_counter::push_or_count(&mut sink, e);
    }
    if lost > 0 {
        let e = InterceptionEvent {
            kind: EventKind::LockHolds,
            _pad: [0, 0, 1],
            topic_hash: lost,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: 0,
            monotonic_ns: now,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        };
        crate::drop_counter::push_or_count(&mut sink, &e);
    }
}

fn hold_event(row: &Row, holds: u64, off: u64, now: u64) -> InterceptionEvent {
    let sat = |n: u64| n.min(u32::MAX as u64) as u32;
    InterceptionEvent {
        kind: EventKind::LockHolds,
        _pad: [row.lib, row.kind, 0],
        handle: row.lock,
        topic_hash: row.max_wall,
        cpu_ns: row.max_cpu,
        stamp_sec: sat(holds).min(i32::MAX as u32) as i32,
        stamp_nanosec: sat(off),
        monotonic_ns: now,
        tid: 0,
        payload_bytes: 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    unsafe extern "C" {
        fn pl_real_mutex_lock(m: *mut libc::pthread_mutex_t) -> libc::c_int;
        fn pl_real_mutex_unlock(m: *mut libc::pthread_mutex_t) -> libc::c_int;
    }

    fn rows() -> Vec<Row> {
        let mut out = Vec::new();
        let (mut i, mut row) = (0, Row::default());
        while unsafe { pl_locks_row(i, &mut row) } != 0 {
            i += 1;
            if row.lock != 0 {
                out.push(row);
            }
        }
        out
    }

    /// One test, since the switch is process-wide. The wrappers keep each
    /// hold (the 2 ms one is the longest, in wall and CPU time), a condition
    /// wait is not a hold, and the cost of a lock and unlock pair through
    /// the wrappers is printed and stays small.
    #[test]
    fn holds_are_kept_per_lock_and_a_wait_is_not_one() {
        unsafe { pl_locks_enable(1 | 2 | 4) };
        let mut m: libc::pthread_mutex_t = libc::PTHREAD_MUTEX_INITIALIZER;
        let mut c: libc::pthread_cond_t = libc::PTHREAD_COND_INITIALIZER;
        unsafe {
            libc::pthread_mutex_lock(&mut m);
            let start = std::time::Instant::now();
            while start.elapsed() < std::time::Duration::from_millis(2) {}
            libc::pthread_mutex_unlock(&mut m);
            // A 20 ms wait under the mutex, which a hold must not include.
            libc::pthread_mutex_lock(&mut m);
            let mut t: libc::timespec = std::mem::zeroed();
            libc::clock_gettime(libc::CLOCK_REALTIME, &mut t);
            t.tv_nsec += 20_000_000;
            if t.tv_nsec >= 1_000_000_000 {
                t.tv_sec += 1;
                t.tv_nsec -= 1_000_000_000;
            }
            libc::pthread_cond_timedwait(&mut c, &mut m, &t);
            libc::pthread_mutex_unlock(&mut m);
        }
        let addr = &m as *const _ as u64;
        let row = rows()
            .into_iter()
            .find(|r| r.lock == addr)
            .expect("the mutex");
        assert_eq!(row.holds, 3, "two holds around the wait, one before");
        assert!(
            (2_000_000..15_000_000).contains(&row.max_wall),
            "{}",
            row.max_wall
        );
        assert!(row.max_cpu >= 1_500_000, "{}", row.max_cpu);

        // The cost: a lock and unlock pair through the wrappers, measuring,
        // against the same pair forwarded directly.
        let n = 200_000;
        let mut m2: libc::pthread_mutex_t = libc::PTHREAD_MUTEX_INITIALIZER;
        let time = |f: &mut dyn FnMut()| {
            let s = std::time::Instant::now();
            for _ in 0..n {
                f();
            }
            s.elapsed().as_nanos() as f64 / n as f64
        };
        let direct = time(&mut || unsafe {
            pl_real_mutex_lock(&mut m2);
            pl_real_mutex_unlock(&mut m2);
        });
        let with_cpu = time(&mut || unsafe {
            libc::pthread_mutex_lock(&mut m2);
            libc::pthread_mutex_unlock(&mut m2);
        });
        unsafe { pl_locks_enable(1 | 2) };
        let wrapped = time(&mut || unsafe {
            libc::pthread_mutex_lock(&mut m2);
            libc::pthread_mutex_unlock(&mut m2);
        });
        unsafe { pl_locks_enable(0) };
        let off = time(&mut || unsafe {
            libc::pthread_mutex_lock(&mut m2);
            libc::pthread_mutex_unlock(&mut m2);
        });
        eprintln!(
            "locks: a lock and unlock pair costs {direct:.0} ns forwarded, {wrapped:.0} ns \
             measured in wall time ({:.0} ns more), {with_cpu:.0} ns with CPU time ({:.0} ns \
             more), {off:.0} ns with measuring off",
            wrapped - direct,
            with_cpu - direct
        );
        assert!(wrapped - direct < 500.0, "{wrapped} vs {direct}");
        assert!(off - direct < 100.0, "{off} vs {direct}");
    }
}
