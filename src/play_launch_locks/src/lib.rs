//! How long a process holds its pthread locks (play_launch #124, part (a)).
//!
//! The library is `src/locks.c`, preloaded only into the processes
//! `interception.locks` names; play_launch's interceptor reads its table
//! (`pl_locks_take`) and reports it. This crate links the same file so that
//! its test measures the shipped code: what it keeps and what it costs.

/// One lock's row, as `pl_locks_take` fills it.
#[repr(C)]
#[derive(Default, Clone, Copy, Debug)]
pub struct Row {
    pub lock: u64,
    pub holds: u64,
    pub off_cpu: u64,
    pub max_wall: u64,
    pub max_cpu: u64,
    pub site: u32,
    pub lib: u8,
    pub kind: u8,
}

unsafe extern "C" {
    pub fn pl_locks_enable(mode: libc::c_int);
    pub fn pl_locks_take(i: usize, out: *mut Row) -> libc::c_int;
    pub fn pl_locks_site(site: u32) -> *const libc::c_void;
    pub fn pl_locks_lost() -> u64;
    pub fn pl_real_mutex_lock(m: *mut libc::pthread_mutex_t) -> libc::c_int;
    pub fn pl_real_mutex_unlock(m: *mut libc::pthread_mutex_t) -> libc::c_int;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rows() -> Vec<Row> {
        let mut out = Vec::new();
        let (mut i, mut row) = (0, Row::default());
        while unsafe { pl_locks_take(i, &mut row) } != 0 {
            i += 1;
            if row.lock != 0 {
                out.push(row);
            }
        }
        out
    }

    /// This thread's CPU time, ns.
    fn thread_cpu_ns() -> u64 {
        let mut t: libc::timespec = unsafe { std::mem::zeroed() };
        unsafe { libc::clock_gettime(libc::CLOCK_THREAD_CPUTIME_ID, &mut t) };
        t.tv_sec as u64 * 1_000_000_000 + t.tv_nsec as u64
    }

    /// One test, since the switch is process-wide. The wrappers keep each
    /// hold (the 2 ms one is the longest, in wall and CPU time), a condition
    /// wait is not a hold, and the cost of a lock and unlock pair through
    /// the wrappers is printed and stays small.
    ///
    /// Every bound on a hold comes from what this thread did, never from how
    /// long the host let it run (#303): the long hold spins 2 ms of its own
    /// CPU time, so a preempted spin is longer in wall time but never shorter
    /// in CPU time, and each hold is bounded above by the wall time measured
    /// around it.
    #[test]
    fn holds_are_kept_per_lock_and_a_wait_is_not_one() {
        unsafe { pl_locks_enable(1 | 2 | 4) };
        let mut m: libc::pthread_mutex_t = libc::PTHREAD_MUTEX_INITIALIZER;
        let mut c: libc::pthread_cond_t = libc::PTHREAD_COND_INITIALIZER;
        let around = |f: &mut dyn FnMut()| {
            let s = std::time::Instant::now();
            f();
            s.elapsed().as_nanos() as u64
        };
        let spin_ns = 2_000_000;
        // The long hold: 2 ms of this thread's CPU time under the mutex.
        let outer_spin = around(&mut || unsafe {
            libc::pthread_mutex_lock(&mut m);
            let start = thread_cpu_ns();
            while thread_cpu_ns() - start < spin_ns {}
            libc::pthread_mutex_unlock(&mut m);
        });
        // A 20 ms wait under the mutex, which a hold must not include: the
        // two holds around it are each bounded by the time around them.
        let before_wait = around(&mut || unsafe {
            libc::pthread_mutex_lock(&mut m);
        });
        unsafe {
            let mut t: libc::timespec = std::mem::zeroed();
            libc::clock_gettime(libc::CLOCK_REALTIME, &mut t);
            t.tv_nsec += 20_000_000;
            if t.tv_nsec >= 1_000_000_000 {
                t.tv_sec += 1;
                t.tv_nsec -= 1_000_000_000;
            }
            libc::pthread_cond_timedwait(&mut c, &mut m, &t);
        }
        let after_wait = around(&mut || unsafe {
            libc::pthread_mutex_unlock(&mut m);
        });
        let addr = &m as *const _ as u64;
        let row = rows()
            .into_iter()
            .find(|r| r.lock == addr)
            .expect("the mutex");
        assert_eq!(row.holds, 3, "two holds around the wait, one before");
        // The longest is the spin: at least its CPU time, and no longer than
        // the time around it. A hold that took the wait in would be 20 ms
        // longer than the time around it, and fail here unless the spin
        // itself was held off the CPU for longer than the wait.
        let ceiling = outer_spin.max(before_wait).max(after_wait);
        assert!(
            (spin_ns..=ceiling).contains(&row.max_wall),
            "max_wall {} outside {spin_ns}..={ceiling}",
            row.max_wall
        );
        assert!(row.max_cpu >= spin_ns, "max_cpu {}", row.max_cpu);
        assert!(!unsafe { pl_locks_site(row.site) }.is_null(), "its site");

        // A reading takes the longest: the next one has only the holds since.
        let outer_pair = around(&mut || unsafe {
            libc::pthread_mutex_lock(&mut m);
            libc::pthread_mutex_unlock(&mut m);
        });
        let again = rows()
            .into_iter()
            .find(|r| r.lock == addr)
            .expect("the mutex");
        assert_eq!(again.holds, 4, "holds count from the start");
        assert!(
            (1..=outer_pair).contains(&again.max_wall),
            "the 2 ms hold was read before: {} outside 1..={outer_pair}",
            again.max_wall
        );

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
