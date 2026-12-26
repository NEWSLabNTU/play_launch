//! rclcpp's intra-process deliveries, seen through rclcpp's own tracepoints
//! (#364 W2).
//!
//! A composable with `use_intra_process_comms` hands a message to a
//! subscriber in its own process without `rcl_publish` or `rcl_take`. What
//! rclcpp does call, on Humble:
//!
//! - its tracetools functions (`libtracetools.so`, plain C, reached through
//!   the PLT from rclcpp and from the template code compiled into every
//!   component library), which this library overrides and forwards;
//! - `rcl_guard_condition_init` and `rcl_trigger_guard_condition`, for the
//!   guard condition each intra-process subscription owns.
//!
//! The binding, made in `Subscription`'s constructor on one thread
//! (rclcpp 16.0.23, Humble): `SubscriptionBase` calls
//! `rcl_subscription_init`; `subscription.hpp:212` creates the
//! `SubscriptionIntraProcess`, whose base initializes its guard condition
//! (`subscription_intra_process_base.hpp:50`, `gc_(context)`), whose buffer
//! base creates the ring buffer and no guard condition
//! (`subscription_intra_process_buffer.hpp:81-94`), and whose own
//! constructor reports `rclcpp_subscription_callback_added(itself,
//! &callback)` (`subscription_intra_process.hpp:90`); then
//! `subscription.hpp:219` reports `rclcpp_subscription_init(rcl handle,
//! itself)`. The callback and the rcl subscription are tied by those two
//! tracepoints. The guard condition is tied by position, so it is taken
//! only when it is the ONE guard condition this thread initialized since
//! its last `rcl_subscription_init`; with none or several (a user
//! allocator or callback copy that made one, another rclcpp), the
//! subscription is bound without it: its deliveries are seen and its
//! hand-overs are not, never mis-assigned. A plain subscription reports
//! `subscription_init` before `callback_added` and is never taken for one.
//!
//! Each message provided to the intra-process buffer triggers that guard
//! condition (`IntraEnqueue`), and each delivery calls
//! `callback_start(callback, true)` (`IntraTake`). `take_data` also triggers
//! the condition again when data is left; that trigger is followed on the
//! same thread by the delivery's `callback_start` with no rclcpp tracepoint
//! between, and is withdrawn (`IntraWithdraw`). A trigger of any other guard
//! condition counts for nothing.
//!
//! No message pointer reaches any of these on Humble, so a delivery carries
//! no stamp: its times only.
//!
//! Cost: `callback_start` and `callback_end` run for every callback in every
//! process. With `is_intra_process` false they read one thread-local and
//! forward; the maps are read only for an intra-process delivery or for a
//! trigger once some intra-process subscription exists.

use crate::event::{EventKind, InterceptionEvent, monotonic_ns, tid};
use parking_lot::{Mutex, RwLock};
use spsc_shm::Producer;
use std::{
    cell::Cell,
    collections::{HashMap, HashSet},
    ffi::{CStr, c_void},
    sync::{
        Arc, LazyLock, OnceLock,
        atomic::{AtomicBool, Ordering::Relaxed},
    },
};

type Sink = Arc<Mutex<Producer<InterceptionEvent>>>;

static SINK: OnceLock<Sink> = OnceLock::new();

pub(crate) fn enable(sink: &Sink) {
    let _ = SINK.set(sink.clone());
}

/// An intra-process subscription, as its events name it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Sub {
    /// The rcl subscription's id (its `impl` pointer), as `Take` names it.
    handle: u64,
    topic_hash: u64,
    /// Its guard condition, 0 when none was seen.
    gc: usize,
}

#[derive(Default)]
struct Book {
    /// `SubscriptionIntraProcess*` -> (callback, guard condition), between
    /// `callback_added` and `subscription_init`.
    pending: HashMap<usize, (usize, usize)>,
    /// Subscription objects `subscription_init` already reported: a later
    /// `callback_added` for one is a plain subscription's.
    inited: HashSet<usize>,
}

static BOOK: LazyLock<Mutex<Book>> = LazyLock::new(Default::default);
/// Callback -> its intra-process subscription.
static BY_CALLBACK: LazyLock<RwLock<HashMap<usize, Sub>>> = LazyLock::new(Default::default);
/// Guard condition -> its intra-process subscription.
static BY_GC: LazyLock<RwLock<HashMap<usize, Sub>>> = LazyLock::new(Default::default);
/// Set once an intra-process subscription is bound: before that a trigger
/// costs one load.
static ANY: AtomicBool = AtomicBool::new(false);

thread_local! {
    /// The guard conditions this thread initialized since its last
    /// `rcl_subscription_init`: the first, and how many.
    static GCS_SINCE_SUB: Cell<(usize, u32)> = const { Cell::new((0, 0)) };
    /// A mapped trigger this thread made and no rclcpp tracepoint followed
    /// yet: (guard condition, its time).
    static LAST_TRIGGER: Cell<(usize, u64)> = const { Cell::new((0, 0)) };
}

fn push(kind: EventKind, sub: Sub, ts: u64, aux: u64) {
    let Some(sink) = SINK.get() else { return };
    let event = InterceptionEvent {
        kind,
        _pad: [0; 3],
        topic_hash: sub.topic_hash,
        // `IntraWithdraw`: the withdrawn trigger's time.
        stamp_sec: (aux >> 32) as i32,
        stamp_nanosec: aux as u32,
        handle: sub.handle,
        monotonic_ns: ts,
        cpu_ns: 0,
        tid: tid(),
        payload_bytes: 0,
    };
    crate::drop_counter::push_or_count(&mut sink.lock(), &event);
}

/// `rcl_subscription_init` on this thread: a constructor's guard
/// conditions are counted from here.
pub(crate) fn rcl_subscription_initializing() {
    GCS_SINCE_SUB.with(|c| c.set((0, 0)));
}

fn guard_condition_initialized(gc: usize) {
    GCS_SINCE_SUB.with(|c| {
        let (first, n) = c.get();
        c.set((if n == 0 { gc } else { first }, n.saturating_add(1)));
    });
}

fn callback_added(subscription: usize, callback: usize) {
    let mut book = BOOK.lock();
    if book.inited.contains(&subscription) {
        return;
    }
    // The one guard condition since the subscription's rcl init, or none.
    let gc = GCS_SINCE_SUB.with(|c| match c.replace((0, 0)) {
        (gc, 1) => gc,
        _ => 0,
    });
    book.pending.insert(subscription, (callback, gc));
}

fn subscription_init(rcl_subscription: *const c_void, subscription: usize) {
    let bound = {
        let mut book = BOOK.lock();
        match book.pending.remove(&subscription) {
            Some(b) => Some(b),
            None => {
                book.inited.insert(subscription);
                None
            }
        }
    };
    let Some((callback, gc)) = bound else { return };
    if rcl_subscription.is_null() {
        return;
    }
    // SAFETY: rclcpp passes its `rcl_subscription_t*`, `struct { impl *; }`.
    let handle = unsafe { *(rcl_subscription as *const usize) };
    let now = monotonic_ns();
    let Some(entry) = crate::registry::lookup_subscription(handle, now) else {
        return;
    };
    let sub = Sub {
        handle: handle as u64,
        topic_hash: entry.topic_hash,
        gc,
    };
    BY_CALLBACK.write().insert(callback, sub);
    if gc != 0 {
        BY_GC.write().insert(gc, sub);
    }
    ANY.store(true, Relaxed);
    push(EventKind::IntraBind, sub, now, (gc != 0) as u64);
}

fn triggered(gc: usize) {
    if !ANY.load(Relaxed) {
        return;
    }
    let Some(sub) = BY_GC.read().get(&gc).copied() else {
        return;
    };
    let now = monotonic_ns();
    LAST_TRIGGER.with(|c| c.set((gc, now)));
    push(EventKind::IntraEnqueue, sub, now, 0);
}

/// Any rclcpp callback tracepoint on this thread ends the window in which a
/// trigger can be `take_data`'s.
#[inline]
fn tracepoint_passed() {
    LAST_TRIGGER.with(|c| {
        if c.get().0 != 0 {
            c.set((0, 0));
        }
    });
}

fn intra_callback_started(callback: usize) {
    let (last_gc, last_ts) = LAST_TRIGGER.with(|c| c.replace((0, 0)));
    let Some(sub) = BY_CALLBACK.read().get(&callback).copied() else {
        return;
    };
    let now = monotonic_ns();
    if last_gc != 0 && last_gc == sub.gc {
        push(EventKind::IntraWithdraw, sub, now, last_ts);
    }
    push(EventKind::IntraTake, sub, now, 0);
}

// ---------------------------------------------------------------------------
// Originals, resolved on first use: libtracetools may be loaded after this
// library initializes, and a process without it never calls these.
// ---------------------------------------------------------------------------

fn next(name: &CStr) -> *mut c_void {
    // SAFETY: a symbol lookup in the preload chain.
    unsafe { libc::dlsym(libc::RTLD_NEXT, name.as_ptr()) }
}

macro_rules! original {
    ($cell:ident, $name:literal, $ty:ty) => {{
        static $cell: OnceLock<usize> = OnceLock::new();
        let p = *$cell.get_or_init(|| next($name) as usize);
        // SAFETY: the symbol's C type is `$ty`; null is checked by the caller.
        (p != 0).then(|| unsafe { std::mem::transmute::<usize, $ty>(p) })
    }};
}

type CallbackStart = unsafe extern "C" fn(*const c_void, bool);
type CallbackEnd = unsafe extern "C" fn(*const c_void);
type TwoPtr = unsafe extern "C" fn(*const c_void, *const c_void);
pub(crate) type Trigger = unsafe extern "C" fn(*mut c_void) -> i32;

/// `rcl_allocator_t`, five words, passed by value inside the options.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct GuardConditionOptions {
    allocator: [usize; 5],
}

pub(crate) type GcInit =
    unsafe extern "C" fn(*mut c_void, *mut c_void, GuardConditionOptions) -> i32;

/// # Safety
///
/// Called by rclcpp as `ros_trace_callback_start`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ros_trace_callback_start(callback: *const c_void, is_intra_process: bool) {
    if is_intra_process {
        intra_callback_started(callback as usize);
    } else {
        tracepoint_passed();
    }
    if let Some(f) = original!(CALLBACK_START, c"ros_trace_callback_start", CallbackStart) {
        // SAFETY: forwarded with the caller's arguments.
        unsafe { f(callback, is_intra_process) }
    }
}

/// # Safety
///
/// Called by rclcpp as `ros_trace_callback_end`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ros_trace_callback_end(callback: *const c_void) {
    tracepoint_passed();
    if let Some(f) = original!(CALLBACK_END, c"ros_trace_callback_end", CallbackEnd) {
        // SAFETY: forwarded with the caller's arguments.
        unsafe { f(callback) }
    }
}

/// # Safety
///
/// Called by rclcpp as `ros_trace_rclcpp_subscription_init`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ros_trace_rclcpp_subscription_init(
    subscription_handle: *const c_void,
    subscription: *const c_void,
) {
    subscription_init(subscription_handle, subscription as usize);
    if let Some(f) = original!(SUB_INIT, c"ros_trace_rclcpp_subscription_init", TwoPtr) {
        // SAFETY: forwarded with the caller's arguments.
        unsafe { f(subscription_handle, subscription) }
    }
}

/// # Safety
///
/// Called by rclcpp as `ros_trace_rclcpp_subscription_callback_added`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ros_trace_rclcpp_subscription_callback_added(
    subscription: *const c_void,
    callback: *const c_void,
) {
    callback_added(subscription as usize, callback as usize);
    if let Some(f) = original!(
        CB_ADDED,
        c"ros_trace_rclcpp_subscription_callback_added",
        TwoPtr
    ) {
        // SAFETY: forwarded with the caller's arguments.
        unsafe { f(subscription, callback) }
    }
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_guard_condition_init`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_guard_condition_init(
    guard_condition: *mut c_void,
    context: *mut c_void,
    options: GuardConditionOptions,
) -> i32 {
    let Some(f) = crate::guard_condition_originals()
        .0
        .or_else(|| original!(GC_INIT, c"rcl_guard_condition_init", GcInit))
    else {
        return 1; // RCL_RET_ERROR
    };
    // SAFETY: forwarded with the caller's arguments.
    let ret = unsafe { f(guard_condition, context, options) };
    if ret == 0 {
        guard_condition_initialized(guard_condition as usize);
    }
    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for
/// `rcl_trigger_guard_condition`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_trigger_guard_condition(guard_condition: *mut c_void) -> i32 {
    let Some(f) = crate::guard_condition_originals()
        .1
        .or_else(|| original!(GC_TRIGGER, c"rcl_trigger_guard_condition", Trigger))
    else {
        return 1; // RCL_RET_ERROR
    };
    // SAFETY: forwarded with the caller's arguments.
    let ret = unsafe { f(guard_condition) };
    if ret == 0 {
        triggered(guard_condition as usize);
    }
    ret
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The tests share this module's statics.
    static SERIAL: Mutex<()> = Mutex::new(());

    fn reset() {
        *BOOK.lock() = Book::default();
        BY_CALLBACK.write().clear();
        BY_GC.write().clear();
        ANY.store(false, Relaxed);
        LAST_TRIGGER.with(|c| c.set((0, 0)));
        GCS_SINCE_SUB.with(|c| c.set((0, 0)));
    }

    /// The constructor order binds an intra-process subscription; a plain
    /// subscription (init before callback_added) is never bound.
    #[test]
    fn the_constructor_order_tells_an_intra_process_subscription_apart() {
        let _serial = SERIAL.lock();
        reset();
        // Plain: init first, then its callback.
        BOOK.lock().inited.insert(0x10);
        callback_added(0x10, 0x11);
        assert!(BOOK.lock().pending.is_empty());
        // Intra-process: rcl init, its guard condition, callback, then
        // the tracepoint init.
        rcl_subscription_initializing();
        guard_condition_initialized(0x20);
        callback_added(0x30, 0x31);
        assert_eq!(BOOK.lock().pending.get(&0x30), Some(&(0x31, 0x20)));
    }

    /// A second guard condition initialized between the subscription's rcl
    /// init and its callback makes the position ambiguous: the subscription
    /// is bound without a guard condition, so no trigger is assigned to it.
    /// None at all is the same.
    #[test]
    fn an_ambiguous_guard_condition_is_not_bound() {
        let _serial = SERIAL.lock();
        reset();
        rcl_subscription_initializing();
        guard_condition_initialized(0x50);
        guard_condition_initialized(0x51);
        callback_added(0x60, 0x61);
        assert_eq!(BOOK.lock().pending.get(&0x60), Some(&(0x61, 0)));
        rcl_subscription_initializing();
        callback_added(0x70, 0x71);
        assert_eq!(BOOK.lock().pending.get(&0x70), Some(&(0x71, 0)));
        // A guard condition from before the subscription's rcl init does
        // not count.
        guard_condition_initialized(0x80);
        rcl_subscription_initializing();
        guard_condition_initialized(0x81);
        callback_added(0x90, 0x91);
        assert_eq!(BOOK.lock().pending.get(&0x90), Some(&(0x91, 0x81)));
    }

    /// A trigger directly followed by its subscription's delivery on the
    /// same thread is withdrawn; one with a tracepoint between stays.
    #[test]
    fn a_trigger_right_before_its_delivery_is_take_datas() {
        let _serial = SERIAL.lock();
        reset();
        let sub = Sub {
            handle: 1,
            topic_hash: 2,
            gc: 0x40,
        };
        BY_GC.write().insert(0x40, sub);
        BY_CALLBACK.write().insert(0x41, sub);
        ANY.store(true, Relaxed);
        triggered(0x40);
        assert_eq!(LAST_TRIGGER.with(|c| c.get().0), 0x40);
        tracepoint_passed();
        assert_eq!(LAST_TRIGGER.with(|c| c.get().0), 0, "a callback ended");
        triggered(0x40);
        intra_callback_started(0x41);
        assert_eq!(LAST_TRIGGER.with(|c| c.get().0), 0, "consumed");
        // An unmapped guard condition leaves nothing.
        triggered(0x99);
        assert_eq!(LAST_TRIGGER.with(|c| c.get().0), 0);
    }

    /// The fast path: a callback that is not intra-process costs one
    /// thread-local read (run with `cargo test --release -- --ignored
    /// intra_hook_cost --nocapture`).
    #[test]
    #[ignore]
    fn intra_hook_cost() {
        let _serial = SERIAL.lock();
        reset();
        let n = 10_000_000u64;
        let t = std::time::Instant::now();
        for i in 0..n {
            // SAFETY: no original is resolved in the test binary.
            unsafe { ros_trace_callback_start(i as *const c_void, false) };
        }
        let per = t.elapsed().as_nanos() as f64 / n as f64;
        println!("callback_start, not intra-process: {per:.1} ns");
        let sub = Sub {
            handle: 1,
            topic_hash: 2,
            gc: 0x40,
        };
        BY_CALLBACK.write().insert(0x41, sub);
        let t = std::time::Instant::now();
        for _ in 0..n {
            // SAFETY: as above.
            unsafe { ros_trace_callback_start(0x41 as *const c_void, true) };
        }
        let per = t.elapsed().as_nanos() as f64 / n as f64;
        println!("callback_start, intra-process (no sink): {per:.1} ns");
    }
}
