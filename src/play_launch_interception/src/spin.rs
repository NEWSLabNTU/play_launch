//! When each node first spins (rlm register K36).
//!
//! A contract's `created: init` endpoint must exist, `count` times, by the
//! node's first spin. That is the node's, not the process's: a tf2_ros
//! `TransformListener` spins its own node on its own thread while the main
//! node's constructor is still creating subscriptions, and a container's
//! executor waits while a composable is being built. So a node has spun when
//! a wait set passed to `rcl_wait` holds one of the node's own handles (a
//! subscription, client or service it created).
//!
//! Cost: one relaxed load per `rcl_wait` once every node of the process has
//! spun. The wait set is scanned only while a node waits for its first spin.
//! A node that never puts a handle of its own in a wait set (timers and
//! guard conditions carry no owner in rcl) never reports here, and
//! play_launch counts its `init` endpoints as unverified, never as passed.

use crate::event::{EventKind, InterceptionEvent, monotonic_ns};
use parking_lot::Mutex;
use spsc_shm::Producer;
use std::{
    collections::HashMap,
    ffi::c_void,
    sync::{
        Arc, OnceLock,
        atomic::{AtomicUsize, Ordering::Relaxed},
    },
};

type Sink = Arc<Mutex<Producer<InterceptionEvent>>>;

static SINK: OnceLock<Sink> = OnceLock::new();
/// Nodes that have created a waitable handle and not spun yet.
static WAITING: AtomicUsize = AtomicUsize::new(0);

/// This process runs a Python interpreter (rclpy), read once from
/// `/proc/self/exe`. Sent with each `FirstSpin`, so play_launch can say
/// that rclpy's `TransformListener(spin_thread=True)` spins the node itself.
fn is_python() -> bool {
    static PY: OnceLock<bool> = OnceLock::new();
    *PY.get_or_init(|| {
        std::fs::read_link("/proc/self/exe")
            .ok()
            .and_then(|p| p.file_name().map(|n| n.to_string_lossy().starts_with("python")))
            .unwrap_or(false)
    })
}

#[derive(Default)]
struct Book {
    /// rcl id of a subscription, client or service -> its node's hash, for
    /// nodes that have not spun.
    handles: HashMap<usize, u64>,
    /// Node hash -> whether it has spun.
    nodes: HashMap<u64, bool>,
}

static BOOK: Mutex<Option<Book>> = Mutex::new(None);

/// Called once, when the process's ring opens.
pub(crate) fn enable(sink: &Sink) {
    let _ = SINK.set(sink.clone());
}

/// A node created a waitable handle (rcl id `handle`).
pub(crate) fn handle_created(node_hash: u64, handle: usize) {
    if node_hash == 0 || handle == 0 || SINK.get().is_none() {
        return;
    }
    let mut guard = BOOK.lock();
    let book = guard.get_or_insert_default();
    match book.nodes.get(&node_hash) {
        Some(true) => return,
        Some(false) => {}
        None => {
            book.nodes.insert(node_hash, false);
            WAITING.fetch_add(1, Relaxed);
        }
    }
    book.handles.insert(handle, node_hash);
}

/// The layout every supported distribution gives `rcl_wait_set_t`: six
/// (array, size) pairs, then the impl pointer.
#[repr(C)]
pub(crate) struct WaitSet {
    pub(crate) subscriptions: *const *const c_void,
    pub(crate) size_of_subscriptions: usize,
    pub(crate) guard_conditions: *const *const c_void,
    pub(crate) size_of_guard_conditions: usize,
    pub(crate) timers: *const *const c_void,
    pub(crate) size_of_timers: usize,
    pub(crate) clients: *const *const c_void,
    pub(crate) size_of_clients: usize,
    pub(crate) services: *const *const c_void,
    pub(crate) size_of_services: usize,
}

/// The ids (each handle's impl pointer, as `rcl_id` reads it) of the
/// subscriptions, clients and services `wait_set` holds.
///
/// # Safety
///
/// `wait_set` is null or an `rcl_wait_set_t *`, laid out as `WaitSet`.
pub(crate) unsafe fn waited_handles(wait_set: *const c_void, mut each: impl FnMut(usize)) {
    if wait_set.is_null() {
        return;
    }
    // SAFETY: the caller passes rcl_wait's wait set, laid out as `WaitSet`.
    let ws = unsafe { &*(wait_set as *const WaitSet) };
    for (array, len) in [
        (ws.subscriptions, ws.size_of_subscriptions),
        (ws.clients, ws.size_of_clients),
        (ws.services, ws.size_of_services),
    ] {
        if array.is_null() {
            continue;
        }
        for i in 0..len {
            // SAFETY: rcl sized the array; an entry may be null.
            let entry = unsafe { *array.add(i) };
            if !entry.is_null() {
                // SAFETY: each handle type is `struct { impl *; }`.
                each(unsafe { *(entry as *const usize) });
            }
        }
    }
}

/// The executor is about to wait on `wait_set`.
///
/// # Safety
///
/// `wait_set` is the `rcl_wait_set_t *` rcl_wait was called with.
pub(crate) unsafe fn before_wait(wait_set: *const c_void) {
    if WAITING.load(Relaxed) == 0 || wait_set.is_null() {
        return;
    }
    let Some(sink) = SINK.get() else { return };
    // SAFETY: the caller passes rcl_wait's wait set, laid out as `WaitSet`.
    let ws = unsafe { &*(wait_set as *const WaitSet) };
    let mut spun = Vec::new();
    {
        let mut guard = BOOK.lock();
        let Some(book) = guard.as_mut() else { return };
        for (array, len) in [
            (ws.subscriptions, ws.size_of_subscriptions),
            (ws.clients, ws.size_of_clients),
            (ws.services, ws.size_of_services),
        ] {
            if array.is_null() {
                continue;
            }
            for i in 0..len {
                // SAFETY: rcl sized the array; an entry may be null.
                let entry = unsafe { *array.add(i) };
                if entry.is_null() {
                    continue;
                }
                // SAFETY: each handle type is `struct { impl *; }`.
                let id = unsafe { *(entry as *const usize) };
                if let Some(&node) = book.handles.get(&id)
                    && book.nodes.get(&node) == Some(&false)
                {
                    book.nodes.insert(node, true);
                    spun.push(node);
                }
            }
        }
        if !spun.is_empty() {
            book.handles.retain(|_, n| !spun.contains(n));
            WAITING.fetch_sub(spun.len(), Relaxed);
        }
    }
    let now = monotonic_ns();
    for node in spun {
        let event = InterceptionEvent {
            kind: EventKind::FirstSpin,
            _pad: [is_python() as u8, 0, 0],
            topic_hash: node,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: 0,
            monotonic_ns: now,
            cpu_ns: 0,
            tid: crate::event::tid(),
            payload_bytes: 0,
        };
        crate::drop_counter::push_or_count(&mut sink.lock(), &event);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_wait_set_prefix_has_rcls_layout() {
        // Five (pointer, size) pairs before `events`, as rcl/wait.h lays out.
        assert_eq!(
            std::mem::size_of::<WaitSet>(),
            10 * std::mem::size_of::<usize>()
        );
        assert_eq!(
            std::mem::offset_of!(WaitSet, clients),
            6 * std::mem::size_of::<usize>()
        );
        assert_eq!(
            std::mem::offset_of!(WaitSet, services),
            8 * std::mem::size_of::<usize>()
        );
    }
}
