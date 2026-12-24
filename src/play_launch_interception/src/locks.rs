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
//! per hold, which would be the lock rate. An event's longest hold is the
//! longest of its second, with its call site, so play_launch can tell which
//! phase of the run it ended in (#174); a site's name is sent once.
//!
//! It measures and never changes a lock. What it reports is the largest
//! hold seen, never a bound.

use crate::event::{EventKind, InterceptionEvent, TOPIC_NAME_CHUNK_BYTES, monotonic_ns};
use parking_lot::Mutex;
use spsc_shm::Producer;
use std::{
    collections::{HashMap, HashSet},
    ffi::CStr,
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
    site: u32,
    lib: u8,
    kind: u8,
}

/// The library's entry points, found by name (`dlsym`): it is loaded only
/// where play_launch preloaded it.
#[derive(Clone, Copy)]
struct Library {
    enable: unsafe extern "C" fn(libc::c_int),
    row: unsafe extern "C" fn(usize, *mut Row) -> libc::c_int,
    site: unsafe extern "C" fn(u32) -> *const libc::c_void,
    lost: unsafe extern "C" fn() -> u64,
}

static LIBRARY: OnceLock<Library> = OnceLock::new();

fn find() -> Option<Library> {
    // SAFETY: looks up symbols by NUL-terminated name; each, when present,
    // is the C function of the stated type in `locks.c`.
    unsafe {
        let sym = |name: &[u8]| libc::dlsym(libc::RTLD_DEFAULT, name.as_ptr().cast());
        let (enable, row, site, lost) = (
            sym(b"pl_locks_enable\0"),
            sym(b"pl_locks_take\0"),
            sym(b"pl_locks_site\0"),
            sym(b"pl_locks_lost\0"),
        );
        if enable.is_null() || row.is_null() || site.is_null() || lost.is_null() {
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
            site: std::mem::transmute::<
                *mut libc::c_void,
                unsafe extern "C" fn(u32) -> *const libc::c_void,
            >(site),
            lost: std::mem::transmute::<*mut libc::c_void, unsafe extern "C" fn() -> u64>(lost),
        })
    }
}

type Sink = Arc<Mutex<Producer<InterceptionEvent>>>;

static SINK: OnceLock<Sink> = OnceLock::new();
static REPORTED: Mutex<Option<Reported>> = Mutex::new(None);

struct Reported {
    /// Holds already reported, and of them those off the CPU, per lock.
    holds: HashMap<u64, (u64, u64)>,
    /// Call sites whose name was sent.
    sites: HashSet<u32>,
    /// When the table was last read.
    at_ns: u64,
}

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
    *REPORTED.lock() = Some(Reported {
        holds: HashMap::new(),
        sites: HashSet::new(),
        at_ns: monotonic_ns(),
    });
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
    let mut events = Vec::new();
    let now;
    {
        let mut reported = REPORTED.lock();
        let Some(reported) = reported.as_mut() else {
            return;
        };
        let since = reported.at_ns;
        let mut i = 0;
        let mut row = Row::default();
        // SAFETY: `row` is a valid `Row` for the C side to fill.
        while unsafe { (library.row)(i, &mut row) } != 0 {
            i += 1;
            if row.lock == 0 || row.holds == 0 {
                continue;
            }
            let last = reported.holds.entry(row.lock).or_insert((0, 0));
            if last.0 == row.holds {
                continue;
            }
            let (holds, off) = (row.holds - last.0, row.off_cpu.saturating_sub(last.1));
            *last = (row.holds, row.off_cpu);
            if row.site != 0 && reported.sites.insert(row.site) {
                // SAFETY: reads an address from the library's table.
                let name = site_name(unsafe { (library.site)(row.site) });
                site_events(row.site, &name, &mut events);
            }
            events.push(hold_event(&row, holds, off));
        }
        // Read after the table, so no hold in it ended later.
        now = monotonic_ns();
        let ms = (now - since).div_ceil(1_000_000).min(u32::MAX as u64) as u32;
        for e in events.iter_mut().filter(|e| e.kind == EventKind::LockHolds) {
            e.monotonic_ns = now;
            e.payload_bytes = ms;
        }
        reported.at_ns = now;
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

/// Longer names are cut: a C++ symbol's template arguments can run to
/// kilobytes.
const SITE_NAME_BYTES: usize = 240;

/// "library+0xoffset symbol" of a return address. The symbol is the nearest
/// EXPORTED one before it, so a function the library does not export carries
/// its neighbour's name; the offset is exact.
fn site_name(address: *const libc::c_void) -> String {
    // SAFETY: `info` is plain data for `dladdr` to fill; its strings live as
    // long as the library, which holds the code that took a lock.
    unsafe {
        let mut info: libc::Dl_info = std::mem::zeroed();
        if address.is_null() || libc::dladdr(address, &mut info) == 0 || info.dli_fname.is_null() {
            return String::new();
        }
        let path = CStr::from_ptr(info.dli_fname).to_string_lossy();
        let library = path.rsplit('/').next().unwrap_or(&path);
        let mut name = format!(
            "{library}+{:#x}",
            address as usize - info.dli_fbase as usize
        );
        if !info.dli_sname.is_null() {
            name.push(' ');
            name.push_str(&demangled(CStr::from_ptr(info.dli_sname)));
        }
        while name.len() > SITE_NAME_BYTES {
            name.pop();
        }
        name
    }
}

/// A C++ symbol through the process's own `__cxa_demangle`, else as it is.
fn demangled(symbol: &CStr) -> String {
    type Demangle = unsafe extern "C" fn(
        *const libc::c_char,
        *mut libc::c_char,
        *mut libc::size_t,
        *mut libc::c_int,
    ) -> *mut libc::c_char;
    // SAFETY: the C++ ABI's function under its own name; with no buffer it
    // returns a malloc'ed string or null.
    unsafe {
        let f = libc::dlsym(libc::RTLD_DEFAULT, c"__cxa_demangle".as_ptr());
        if !f.is_null() {
            let f = std::mem::transmute::<*mut libc::c_void, Demangle>(f);
            let mut status = 0;
            let s = f(
                symbol.as_ptr(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                &mut status,
            );
            if !s.is_null() {
                let out = CStr::from_ptr(s).to_string_lossy().into_owned();
                libc::free(s.cast());
                return out;
            }
        }
    }
    symbol.to_string_lossy().into_owned()
}

fn site_events(site: u32, name: &str, events: &mut Vec<InterceptionEvent>) {
    let chunks = name.as_bytes().chunks(TOPIC_NAME_CHUNK_BYTES);
    let total = chunks.len() as u8;
    events.extend(chunks.enumerate().map(|(i, chunk)| {
        InterceptionEvent::name_chunk(EventKind::LockSite, site.into(), i as u8, total, chunk)
    }));
}

/// `flush` fills in when, once the table is read.
fn hold_event(row: &Row, holds: u64, off: u64) -> InterceptionEvent {
    let sat = |n: u64| n.min(u32::MAX as u64) as u32;
    InterceptionEvent {
        kind: EventKind::LockHolds,
        _pad: [row.lib, row.kind, 0],
        handle: row.lock,
        topic_hash: row.max_wall,
        cpu_ns: row.max_cpu,
        stamp_sec: sat(holds).min(i32::MAX as u32) as i32,
        stamp_nanosec: sat(off),
        monotonic_ns: 0,
        tid: row.site,
        payload_bytes: 0,
    }
}
