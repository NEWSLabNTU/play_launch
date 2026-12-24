//! How long the middleware held its locks in the real-time processes
//! (play_launch #124, part (a)): `LockHolds` events into
//! `interception/locks.json`.
//!
//! The interceptor (`locks.c`) wraps the pthread mutex, read-write lock and
//! condition-wait calls of a process `interception.locks` names, attributes
//! each hold to the library that took the lock, and once a second sends one
//! event per lock held since. This totals them per process and lock.
//!
//! **The largest seen, never a bound.** A run's longest hold is evidence
//! for or against a stated critical-section length, not one: rlm #124's
//! section length is stated, and a run that exceeds it is a violation to
//! report. Nothing here is written into the facts the analysis reads.
//! Wall-time holds include any time the holder was preempted; with
//! `interception.locks: cpu` the holder's CPU time is kept too, and holds
//! that spent more than 20 us off the CPU are counted.

use super::{EventKind, InterceptionEvent};
use serde::Serialize;
use std::{collections::HashMap, path::Path};

pub const ENV: &str = "PLAY_LAUNCH_INTERCEPTION_LOCKS";
const SO_ENV: &str = "PLAY_LAUNCH_LOCKS_SO";
const SO_NAME: &str = "libplay_launch_locks.so";

/// The preload library that measures, or why `interception.locks` is
/// refused: it is built and tested on x86_64 only so far, and a configured
/// measurement is never dropped in silence.
pub fn preload_library() -> eyre::Result<std::path::PathBuf> {
    if !cfg!(target_arch = "x86_64") {
        eyre::bail!(
            "interception.locks is measured on x86_64 only so far; it is not yet built and \
             tested on {}",
            std::env::consts::ARCH
        );
    }
    crate::util::preload_library::find(SO_ENV, SO_NAME, "play_launch_locks").ok_or_else(|| {
        eyre::eyre!(
            "interception.locks: {SO_NAME} not found ({})",
            crate::util::preload_library::not_found(SO_ENV, "just build-locks")
        )
    })
}
pub const FILE_NAME: &str = "locks.json";

/// Locks listed per process, longest first; the rest are counted.
const LISTED: usize = 50;

#[derive(Debug, Default, Clone)]
struct Totals {
    lib: u8,
    kind: u8,
    holds: u64,
    off_cpu: u64,
    max_wall: u64,
    max_cpu: u64,
}

#[derive(Debug, Default)]
pub(super) struct LockBook {
    /// (ring, lock address)
    by_lock: HashMap<(usize, u64), Totals>,
    /// Holds a process had no slot left for.
    lost: HashMap<usize, u64>,
}

fn library(lib: u8) -> &'static str {
    match lib {
        1 => "Fast DDS",
        2 => "Cyclone DDS",
        3 => "rmw",
        4 => "iceoryx",
        5 => "rcl",
        _ => "other",
    }
}

#[derive(Debug, Serialize)]
struct LockRow {
    library: &'static str,
    kind: &'static str,
    lock: String,
    holds: u64,
    largest_hold_us: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    largest_hold_cpu_us: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    holds_off_cpu: Option<u64>,
}

#[derive(Debug, Serialize)]
struct LibraryRow {
    library: &'static str,
    locks: usize,
    holds: u64,
    largest_hold_us: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    largest_hold_cpu_us: Option<f64>,
}

#[derive(Debug, Serialize)]
struct ProcessRow {
    member: String,
    by_library: Vec<LibraryRow>,
    /// The longest-held locks, at most `LISTED`.
    locks: Vec<LockRow>,
    locks_not_listed: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    holds_not_counted: Option<u64>,
}

#[derive(Debug, Serialize)]
struct File {
    note: &'static str,
    cpu_time: bool,
    processes: Vec<ProcessRow>,
}

impl LockBook {
    pub(super) fn observe(&mut self, ring: usize, e: &InterceptionEvent) {
        debug_assert_eq!(e.kind, EventKind::LockHolds);
        if e._pad[2] == 1 {
            *self.lost.entry(ring).or_default() = e.topic_hash;
            return;
        }
        let t = self.by_lock.entry((ring, e.handle)).or_default();
        t.lib = e._pad[0];
        t.kind = e._pad[1];
        t.holds += e.stamp_sec.max(0) as u64;
        t.off_cpu += u64::from(e.stamp_nanosec);
        t.max_wall = t.max_wall.max(e.topic_hash);
        t.max_cpu = t.max_cpu.max(e.cpu_ns);
    }

    fn file(&self, member: &dyn Fn(usize) -> String) -> File {
        let us = |ns: u64| ns as f64 / 1e3;
        let cpu_time = self.by_lock.values().any(|t| t.max_cpu > 0);
        let mut rings: Vec<usize> = self.by_lock.keys().map(|k| k.0).collect();
        rings.sort_unstable();
        rings.dedup();
        let processes = rings
            .into_iter()
            .map(|ring| {
                let mut locks: Vec<(&u64, &Totals)> = self
                    .by_lock
                    .iter()
                    .filter(|((r, _), _)| *r == ring)
                    .map(|((_, l), t)| (l, t))
                    .collect();
                locks.sort_by(|a, b| b.1.max_wall.cmp(&a.1.max_wall).then(a.0.cmp(b.0)));
                let mut libs: Vec<LibraryRow> = Vec::new();
                for (_, t) in &locks {
                    let name = library(t.lib);
                    match libs.iter_mut().find(|l| l.library == name) {
                        Some(l) => {
                            l.locks += 1;
                            l.holds += t.holds;
                            l.largest_hold_us = l.largest_hold_us.max(us(t.max_wall));
                            l.largest_hold_cpu_us =
                                l.largest_hold_cpu_us.map(|c| c.max(us(t.max_cpu)));
                        }
                        None => libs.push(LibraryRow {
                            library: name,
                            locks: 1,
                            holds: t.holds,
                            largest_hold_us: us(t.max_wall),
                            largest_hold_cpu_us: cpu_time.then(|| us(t.max_cpu)),
                        }),
                    }
                }
                libs.sort_by(|a, b| b.largest_hold_us.total_cmp(&a.largest_hold_us));
                let not_listed = locks.len().saturating_sub(LISTED);
                ProcessRow {
                    member: member(ring),
                    by_library: libs,
                    locks: locks
                        .into_iter()
                        .take(LISTED)
                        .map(|(l, t)| LockRow {
                            library: library(t.lib),
                            kind: if t.kind == 2 { "rwlock" } else { "mutex" },
                            lock: format!("{l:#x}"),
                            holds: t.holds,
                            largest_hold_us: us(t.max_wall),
                            largest_hold_cpu_us: cpu_time.then(|| us(t.max_cpu)),
                            holds_off_cpu: cpu_time.then_some(t.off_cpu),
                        })
                        .collect(),
                    locks_not_listed: not_listed,
                    holds_not_counted: self.lost.get(&ring).copied(),
                }
            })
            .collect();
        File {
            note: "The largest hold seen in this run, per lock, never a bound: a stated \
                   critical-section length is judged against it. Wall-time holds include \
                   time the holder was preempted.",
            cpu_time,
            processes,
        }
    }

    /// The longest hold seen in all, for the shutdown log: (us, library).
    pub(super) fn largest(&self) -> Option<(f64, &'static str)> {
        self.by_lock
            .values()
            .max_by_key(|t| t.max_wall)
            .map(|t| (t.max_wall as f64 / 1e3, library(t.lib)))
    }

    pub(super) fn write(&self, dir: &Path, member: &dyn Fn(usize) -> String) -> eyre::Result<()> {
        if self.by_lock.is_empty() {
            return Ok(());
        }
        std::fs::create_dir_all(dir)?;
        std::fs::write(
            dir.join(FILE_NAME),
            serde_json::to_vec_pretty(&self.file(member))?,
        )?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn holds(lock: u64, lib: u8, n: i32, wall: u64, cpu: u64) -> InterceptionEvent {
        InterceptionEvent {
            kind: EventKind::LockHolds,
            _pad: [lib, 1, 0],
            topic_hash: wall,
            stamp_sec: n,
            stamp_nanosec: 0,
            handle: lock,
            monotonic_ns: 0,
            cpu_ns: cpu,
            tid: 0,
            payload_bytes: 0,
        }
    }

    /// Holds add up per lock, the longest is kept, and each process lists
    /// its locks longest first with a total per library.
    #[test]
    fn holds_are_totalled_per_process_and_library() {
        let mut b = LockBook::default();
        b.observe(0, &holds(0x10, 1, 5, 3_000, 2_000));
        b.observe(0, &holds(0x10, 1, 2, 1_000, 900));
        b.observe(0, &holds(0x20, 1, 1, 9_000, 8_000));
        b.observe(0, &holds(0x30, 3, 4, 500, 400));
        b.observe(1, &holds(0x10, 2, 1, 700, 0));
        let f = b.file(&|r| format!("m{r}"));
        let p = &f.processes[0];
        assert_eq!(p.member, "m0");
        assert_eq!(p.locks[0].lock, "0x20");
        let l10 = p.locks.iter().find(|l| l.lock == "0x10").unwrap();
        assert_eq!((l10.holds, l10.largest_hold_us), (7, 3.0));
        assert_eq!(p.by_library[0].library, "Fast DDS");
        assert_eq!(p.by_library[0].holds, 8);
        assert_eq!(p.by_library[0].largest_hold_us, 9.0);
        assert_eq!(f.processes[1].by_library[0].library, "Cyclone DDS");
        assert!(f.cpu_time);
        assert_eq!(b.largest(), Some((9.0, "Fast DDS")));
    }
}
