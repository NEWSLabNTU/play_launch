//! How long the middleware holds its locks (play_launch #124, part (a)): the
//! Rust half of `locks.c`.
//!
//! `libplay_launch_locks.so` (`src/play_launch_locks`) wraps the pthread
//! mutex, read-write lock and condition-wait entry points and keeps, per
//! lock, the holds and the longest in wall and CPU time. play_launch preloads
//! it only into the processes `interception.locks` names, with
//! `PLAY_LAUNCH_INTERCEPTION_LOCKS` set; this crate interposes nothing. Here
//! the library is found by name in the process, switched on, and read: once a
//! second, and once more at exit, each lock held since the last reading
//! becomes one `LockHolds` event. One event per lock and second, never one
//! per hold, which would be the lock rate.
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

/// The library's entry points, found by name (`dlsym`): it is loaded only
/// where play_launch preloaded it.
#[derive(Clone, Copy)]
struct Library {
    enable: unsafe extern "C" fn(libc::c_int),
    row: unsafe extern "C" fn(usize, *mut Row) -> libc::c_int,
    lost: unsafe extern "C" fn() -> u64,
}

static LIBRARY: OnceLock<Library> = OnceLock::new();

fn find() -> Option<Library> {
    // SAFETY: looks up symbols by NUL-terminated name; each, when present,
    // is the C function of the stated type in `locks.c`.
    unsafe {
        let sym = |name: &[u8]| libc::dlsym(libc::RTLD_DEFAULT, name.as_ptr().cast());
        let (enable, row, lost) = (
            sym(b"pl_locks_enable\0"),
            sym(b"pl_locks_row\0"),
            sym(b"pl_locks_lost\0"),
        );
        if enable.is_null() || row.is_null() || lost.is_null() {
            return None;
        }
        Some(Library {
            enable: std::mem::transmute::<*mut libc::c_void, unsafe extern "C" fn(libc::c_int)>(
                enable,
            ),
            row: std::mem::transmute::<
                *mut libc::c_void,
                unsafe extern "C" fn(usize, *mut Row) -> libc::c_int,
            >(row),
            lost: std::mem::transmute::<*mut libc::c_void, unsafe extern "C" fn() -> u64>(lost),
        })
    }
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
    let Some(library) = find() else {
        eprintln!(
            "play_launch_interception: {ENV} is set but libplay_launch_locks.so is not loaded; \
             no lock holds are measured"
        );
        return;
    };
    if SINK.set(sink.clone()).is_err() || LIBRARY.set(library).is_err() {
        return;
    }
    // SAFETY: stores a flag the wrappers read.
    unsafe { (library.enable)(mode) };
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
    let (Some(sink), Some(library)) = (SINK.get(), LIBRARY.get()) else {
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
        while unsafe { (library.row)(i, &mut row) } != 0 {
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
    let lost = unsafe { (library.lost)() };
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

