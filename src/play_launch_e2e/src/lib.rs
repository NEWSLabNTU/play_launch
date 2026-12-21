//! E2E protection for stock publishers, by `LD_PRELOAD`.
//!
//! For each publisher of a topic listed in the file named by
//! `PLAY_LAUNCH_E2E_CONFIG`, the library creates a COMPANION publisher on the
//! same node, `<companion_prefix><topic>` (`std_msgs/msg/UInt8MultiArray`,
//! the original's QoS). Every message the original publishes is serialized
//! (`rmw_serialize`), put in normal form ([`cdr::wire_form`]: Fast DDS
//! leaves alignment pads uninitialized), framed with a Data ID, a counter,
//! its length, a wall-clock timestamp and a CRC (see [`frame`]), and
//! published on the companion after the original went out.
//!
//! The receiving side, for subscribers of the same topics, is [`receiver`]. Nothing the original publishes
//! changes: other subscribers see the stock topic as before.
//!
//! The counter belongs to the companion publisher: 0 first, +1 per frame
//! built, wrapping at 255. A frame whose companion publish fails still uses
//! its number, so the receiver sees the gap.
//!
//! Hooks: `rcl_publisher_init` (creates the companion), `rcl_publisher_fini`
//! (finalizes it first), and the three publish paths, typed, serialized and
//! loaned. A loaned message is serialized before the original publish,
//! which ends the loan. Each hook calls the next definition of its symbol
//! (`RTLD_NEXT`), so the library chains with any preload before it; under
//! play_launch the interceptor comes first, and so never sees the
//! companions. Python nodes load rcl with `RTLD_LOCAL`, where `RTLD_NEXT`
//! finds nothing; the library then takes rcl from its already-loaded copy
//! (`dlopen(RTLD_NOLOAD)`), as the interceptor does.
//!
//! Not covered: a message rclcpp delivers intra-process only never reaches
//! `rcl_publish`, so it gets no frame.
//!
//! Without `PLAY_LAUNCH_E2E_CONFIG` the library is inert. A config that
//! cannot be read is reported on stderr and leaves it inert: the receiver
//! then sees no companion at all, which it treats as a silent input.

pub mod cdr;
pub mod check;
pub mod config;
pub mod fault;
pub mod frame;
pub mod introspect;
pub mod matcher;
pub mod receiver;

use std::{
    collections::HashMap,
    ffi::{CStr, CString, c_char, c_int, c_void},
    sync::{
        Arc, OnceLock,
        atomic::{AtomicBool, Ordering},
    },
};

use parking_lot::{Mutex, RwLock};

type RclRet = c_int;
const RCL_RET_OK: RclRet = 0;

/// `rcl_publisher_t`: one pointer, stable across distributions.
#[repr(C)]
pub struct RclPublisher {
    impl_: *mut c_void,
}

/// `rcutils_allocator_t`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Allocator {
    allocate: *const c_void,
    deallocate: *const c_void,
    reallocate: *const c_void,
    zero_allocate: *const c_void,
    state: *mut c_void,
}

/// `rcutils_uint8_array_t`, which is `rmw_serialized_message_t` and
/// `rcl_serialized_message_t`.
#[repr(C)]
pub struct Uint8Array {
    buffer: *mut u8,
    buffer_length: usize,
    buffer_capacity: usize,
    allocator: Allocator,
}

/// `std_msgs__msg__UInt8MultiArray` and the sequences inside it.
#[repr(C)]
struct Sequence {
    data: *mut c_void,
    size: usize,
    capacity: usize,
}
#[repr(C)]
struct MultiArrayLayout {
    dim: Sequence,
    data_offset: u32,
}
#[repr(C)]
struct UInt8MultiArray {
    layout: MultiArrayLayout,
    data: Sequence,
}

type PublisherInitFn = unsafe extern "C" fn(
    *mut RclPublisher,
    *const c_void,
    *const c_void,
    *const c_char,
    *const c_void,
) -> RclRet;
type PublisherFiniFn = unsafe extern "C" fn(*mut RclPublisher, *mut c_void) -> RclRet;
type PublishFn = unsafe extern "C" fn(*const RclPublisher, *const c_void, *mut c_void) -> RclRet;
type PublishSerializedFn =
    unsafe extern "C" fn(*const RclPublisher, *const Uint8Array, *mut c_void) -> RclRet;
type PublishLoanedFn =
    unsafe extern "C" fn(*const RclPublisher, *mut c_void, *mut c_void) -> RclRet;
type TopicNameFn = unsafe extern "C" fn(*const RclPublisher) -> *const c_char;
type SerializeFn = unsafe extern "C" fn(*const c_void, *const c_void, *mut Uint8Array) -> c_int;
type DefaultAllocatorFn = unsafe extern "C" fn() -> Allocator;
type ArrayInitFn = unsafe extern "C" fn(*mut Uint8Array, usize, *const Allocator) -> c_int;
type ArrayFiniFn = unsafe extern "C" fn(*mut Uint8Array) -> c_int;
type TypeSupportFn = unsafe extern "C" fn() -> *const c_void;

/// The next definitions of the hooked functions, and the helpers.
struct Rcl {
    publisher_init: PublisherInitFn,
    publisher_fini: PublisherFiniFn,
    publish: PublishFn,
    publish_serialized: PublishSerializedFn,
    publish_loaned: Option<PublishLoanedFn>,
    topic_name: TopicNameFn,
}

struct Helpers {
    serialize: SerializeFn,
    default_allocator: DefaultAllocatorFn,
    array_init: ArrayInitFn,
    array_fini: ArrayFiniFn,
    u8_multi_array: *const c_void,
}
// SAFETY: function pointers and a static type support handle.
unsafe impl Send for Helpers {}
unsafe impl Sync for Helpers {}

unsafe fn sym(handle: *mut c_void, name: &CStr) -> Option<*mut c_void> {
    let p = unsafe { libc::dlsym(handle, name.as_ptr()) };
    (!p.is_null()).then_some(p)
}

/// `RTLD_NEXT`, else the already-loaded library (rclpy loads rcl locally).
unsafe fn next_or_loaded(lib: &CStr, name: &CStr) -> Option<*mut c_void> {
    if let Some(p) = unsafe { sym(libc::RTLD_NEXT, name) } {
        return Some(p);
    }
    let h = unsafe { libc::dlopen(lib.as_ptr(), libc::RTLD_NOW | libc::RTLD_NOLOAD) };
    if h.is_null() {
        return None;
    }
    unsafe { sym(h, name) }
}

fn rcl() -> Option<&'static Rcl> {
    static RCL: OnceLock<Option<Rcl>> = OnceLock::new();
    RCL.get_or_init(|| unsafe {
        let l = c"librcl.so";
        Some(Rcl {
            publisher_init: std::mem::transmute::<*mut c_void, PublisherInitFn>(next_or_loaded(
                l,
                c"rcl_publisher_init",
            )?),
            publisher_fini: std::mem::transmute::<*mut c_void, PublisherFiniFn>(next_or_loaded(
                l,
                c"rcl_publisher_fini",
            )?),
            publish: std::mem::transmute::<*mut c_void, PublishFn>(next_or_loaded(
                l,
                c"rcl_publish",
            )?),
            publish_serialized: std::mem::transmute::<*mut c_void, PublishSerializedFn>(
                next_or_loaded(l, c"rcl_publish_serialized_message")?,
            ),
            publish_loaned: next_or_loaded(l, c"rcl_publish_loaned_message")
                .map(|p| std::mem::transmute::<*mut c_void, PublishLoanedFn>(p)),
            topic_name: std::mem::transmute::<*mut c_void, TopicNameFn>(next_or_loaded(
                l,
                c"rcl_publisher_get_topic_name",
            )?),
        })
    })
    .as_ref()
}

fn helpers() -> Option<&'static Helpers> {
    static HELPERS: OnceLock<Option<Helpers>> = OnceLock::new();
    HELPERS
        .get_or_init(|| unsafe {
            let ts_lib = libc::dlopen(c"libstd_msgs__rosidl_typesupport_c.so".as_ptr(), libc::RTLD_NOW);
            if ts_lib.is_null() {
                warn("cannot load libstd_msgs__rosidl_typesupport_c.so; no companion can be created");
                return None;
            }
            let ts_fn = sym(
                ts_lib,
                c"rosidl_typesupport_c__get_message_type_support_handle__std_msgs__msg__UInt8MultiArray",
            )?;
            let u8_multi_array = std::mem::transmute::<*mut c_void, TypeSupportFn>(ts_fn)();
            Some(Helpers {
                serialize: std::mem::transmute::<*mut c_void, SerializeFn>(next_or_loaded(
                    c"librmw_implementation.so",
                    c"rmw_serialize",
                )?),
                default_allocator: std::mem::transmute::<*mut c_void, DefaultAllocatorFn>(next_or_loaded(
                    c"librcutils.so",
                    c"rcutils_get_default_allocator",
                )?),
                array_init: std::mem::transmute::<*mut c_void, ArrayInitFn>(next_or_loaded(
                    c"librcutils.so",
                    c"rcutils_uint8_array_init",
                )?),
                array_fini: std::mem::transmute::<*mut c_void, ArrayFiniFn>(next_or_loaded(
                    c"librcutils.so",
                    c"rcutils_uint8_array_fini",
                )?),
                u8_multi_array,
            })
        })
        .as_ref()
}

fn warn(msg: &str) {
    eprintln!("[play_launch_e2e] {msg}");
}

fn config() -> Option<&'static config::Config> {
    static CONFIG: OnceLock<Option<config::Config>> = OnceLock::new();
    CONFIG
        .get_or_init(|| {
            let path = std::env::var_os("PLAY_LAUNCH_E2E_CONFIG")?;
            let text = match std::fs::read_to_string(&path) {
                Ok(t) => t,
                Err(e) => {
                    warn(&format!(
                        "cannot read {}: {e}; no topic is protected",
                        path.to_string_lossy()
                    ));
                    return None;
                }
            };
            match config::Config::parse(&text) {
                Ok(c) => Some(c),
                Err(e) => {
                    warn(&format!(
                        "{}: {e}; no topic is protected",
                        path.to_string_lossy()
                    ));
                    None
                }
            }
        })
        .as_ref()
}

/// The fault plan, when this build has fault injection and the environment
/// asks for it (see [`fault`]).
fn fault_plan() -> Option<&'static fault::Plan> {
    static PLAN: OnceLock<Option<fault::Plan>> = OnceLock::new();
    PLAN.get_or_init(|| {
        let mode = std::env::var("PLAY_LAUNCH_E2E_FAULT").ok()?;
        if !cfg!(feature = "fault-injection") {
            warn("PLAY_LAUNCH_E2E_FAULT is refused: this build has no fault injection (feature `fault-injection`); frames are sent intact");
            return None;
        }
        let every = std::env::var("PLAY_LAUNCH_E2E_FAULT_EVERY").ok();
        match fault::Plan::parse(&mode, every.as_deref()) {
            Ok(p) => {
                warn(&format!("FAULT INJECTION ON: {:?} on every {}th frame of each companion (test build)", p.fault, p.every));
                Some(p)
            }
            Err(e) => {
                warn(&format!("{e}; frames are sent intact"));
                None
            }
        }
    })
    .as_ref()
}

struct State {
    counter: u8,
    /// Frames built so far, for fault injection's `every`.
    frames: u64,
    serialized: Uint8Array,
    frame: Vec<u8>,
    failures_reported: bool,
}

struct Companion {
    /// Boxed: rcl keeps no pointer to it, but a stable address costs nothing.
    publisher: Box<RclPublisher>,
    type_support: *const c_void,
    /// The message's CDR shape: its frames carry the CDR with every pad
    /// zeroed ([`cdr::wire_form`]). `None` without introspection.
    ty: Option<cdr::Type>,
    data_id: u16,
    topic: String,
    state: Mutex<State>,
}
// SAFETY: the rcl publisher is used under `state`'s lock or at fini, after
// the companion left the map; the type support handle is static.
unsafe impl Send for Companion {}
unsafe impl Sync for Companion {}

/// Original publisher's `impl` pointer -> its companion. Keyed by `impl`,
/// not by the handle's address: rcl copies a publisher handle by value
/// (rosout does), and every copy shares `impl`.
fn companions() -> &'static RwLock<HashMap<usize, Arc<Companion>>> {
    static MAP: OnceLock<RwLock<HashMap<usize, Arc<Companion>>>> = OnceLock::new();
    MAP.get_or_init(Default::default)
}
static ANY: AtomicBool = AtomicBool::new(false);

fn companion_of(publisher: *const RclPublisher) -> Option<Arc<Companion>> {
    if !ANY.load(Ordering::Relaxed) || publisher.is_null() {
        return None;
    }
    let key = unsafe { (*publisher).impl_ } as usize;
    companions().read().get(&key).cloned()
}

fn realtime_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe { libc::clock_gettime(libc::CLOCK_REALTIME, &mut ts) };
    (ts.tv_sec as u64) * 1_000_000_000 + ts.tv_nsec as u64
}

/// Where the payload of a frame comes from.
enum Source<'a> {
    /// A ROS message to serialize.
    Message(*const c_void),
    /// Bytes that are already the CDR.
    Serialized(&'a [u8]),
}

impl Companion {
    /// Frame and publish one message. Called with `state` locked by the
    /// caller, which publishes the original in between: `stage` before it
    /// (a loan ends at the original publish), `send` after, only when the
    /// original went out.
    fn stage(&self, st: &mut State, h: &Helpers, src: &Source) -> bool {
        match src {
            Source::Serialized(_) => true,
            Source::Message(msg) => {
                let rc = unsafe { (h.serialize)(*msg, self.type_support, &mut st.serialized) };
                if rc != 0 && !st.failures_reported {
                    st.failures_reported = true;
                    warn(&format!(
                        "rmw_serialize failed ({rc}) on {}; that message gets no frame",
                        self.topic
                    ));
                }
                rc == 0
            }
        }
    }

    fn send(&self, st: &mut State, r: &Rcl, src: &Source, timestamp_ns: u64) {
        let fault = fault_plan().filter(|p| p.hits(st.frames)).map(|p| p.fault);
        st.frames += 1;
        let (data_id, counter, timestamp_ns) = match fault {
            Some(f) => fault::before(f, self.data_id, st.counter, timestamp_ns),
            None => (self.data_id, st.counter, timestamp_ns),
        };
        st.counter = counter.wrapping_add(1);
        let raw: &[u8] = match src {
            Source::Serialized(b) => b,
            Source::Message(_) => unsafe {
                std::slice::from_raw_parts(st.serialized.buffer, st.serialized.buffer_length)
            },
        };
        // Fast DDS leaves alignment padding uninitialized: zero it, so the
        // frame is deterministic and carries no stray memory.
        let normal = self.ty.as_ref().and_then(|t| cdr::wire_form(raw, t));
        let payload: &[u8] = normal.as_deref().unwrap_or(raw);
        // Split borrow: the frame buffer and the serialized buffer are
        // different fields.
        let mut frame = std::mem::take(&mut st.frame);
        if let Err(e) = frame::encode_into(&mut frame, data_id, counter, timestamp_ns, payload) {
            warn(&format!("{}: {e}; that message gets no frame", self.topic));
            st.frame = frame;
            return;
        }
        if let Some(f) = fault {
            fault::after(f, &mut frame);
        }
        let msg = UInt8MultiArray {
            layout: MultiArrayLayout {
                dim: Sequence {
                    data: std::ptr::null_mut(),
                    size: 0,
                    capacity: 0,
                },
                data_offset: 0,
            },
            data: Sequence {
                data: frame.as_mut_ptr().cast(),
                size: frame.len(),
                capacity: frame.len(),
            },
        };
        let rc = unsafe {
            (r.publish)(
                &*self.publisher,
                (&msg as *const UInt8MultiArray).cast(),
                std::ptr::null_mut(),
            )
        };
        if rc != RCL_RET_OK && !st.failures_reported {
            st.failures_reported = true;
            warn(&format!(
                "companion publish failed ({rc}) on {}; frame {counter} is lost",
                self.topic
            ));
        }
        st.frame = frame;
    }
}

/// Run `original` between staging and sending a frame for `src`.
fn protect(c: &Companion, src: Source, original: impl FnOnce() -> RclRet) -> RclRet {
    let (Some(r), Some(h)) = (rcl(), helpers()) else {
        return original();
    };
    let timestamp_ns = realtime_ns();
    let mut st = c.state.lock();
    let staged = c.stage(&mut st, h, &src);
    let ret = original();
    if ret == RCL_RET_OK && staged {
        c.send(&mut st, r, &src, timestamp_ns);
    }
    ret
}

// ---------------------------------------------------------------------------
// Hooks
// ---------------------------------------------------------------------------

/// # Safety
/// As the real `rcl_publisher_init`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_publisher_init(
    publisher: *mut RclPublisher,
    node: *const c_void,
    type_support: *const c_void,
    topic_name: *const c_char,
    options: *const c_void,
) -> RclRet {
    let Some(r) = rcl() else {
        return 1; // RCL_RET_ERROR: rcl is not reachable, nor would the caller's call be
    };
    let ret = unsafe { (r.publisher_init)(publisher, node, type_support, topic_name, options) };
    if ret != RCL_RET_OK {
        return ret;
    }
    let Some(cfg) = config() else { return ret };
    let resolved = unsafe { (r.topic_name)(publisher) };
    if resolved.is_null() {
        return ret;
    }
    let topic = unsafe { CStr::from_ptr(resolved) }
        .to_string_lossy()
        .into_owned();
    let Some(data_id) = cfg.topics.get(&topic).map(|s| s.data_id) else {
        return ret;
    };
    let Some(h) = helpers() else { return ret };

    let companion_topic = cfg.companion_of(&topic);
    let Ok(c_topic) = CString::new(companion_topic.clone()) else {
        return ret;
    };
    let mut cpub = Box::new(RclPublisher {
        impl_: std::ptr::null_mut(),
    });
    // The original's options: the companion takes its QoS (reliability,
    // durability, history, depth), so a transient-local topic keeps its
    // late-joiner behaviour.
    let rc = unsafe {
        (r.publisher_init)(
            &mut *cpub,
            node,
            h.u8_multi_array,
            c_topic.as_ptr(),
            options,
        )
    };
    if rc != RCL_RET_OK {
        warn(&format!(
            "cannot create companion {companion_topic} ({rc}); {topic} is not protected"
        ));
        return ret;
    }
    let allocator = unsafe { (h.default_allocator)() };
    let mut serialized = Uint8Array {
        buffer: std::ptr::null_mut(),
        buffer_length: 0,
        buffer_capacity: 0,
        allocator,
    };
    if unsafe { (h.array_init)(&mut serialized, 0, &allocator) } != 0 {
        unsafe { (r.publisher_fini)(&mut *cpub, node as *mut c_void) };
        warn(&format!(
            "cannot allocate a buffer for {topic}; it is not protected"
        ));
        return ret;
    }
    let key = unsafe { (*publisher).impl_ } as usize;
    companions().write().insert(
        key,
        Arc::new(Companion {
            publisher: cpub,
            type_support,
            ty: unsafe { introspect::type_of(type_support) },
            data_id,
            topic: topic.clone(),
            state: Mutex::new(State {
                counter: 0,
                frames: 0,
                serialized,
                frame: Vec::new(),
                failures_reported: false,
            }),
        }),
    );
    ANY.store(true, Ordering::Relaxed);
    warn(&format!(
        "protecting {topic} as {companion_topic} (data_id {data_id:#06x})"
    ));
    ret
}

/// # Safety
/// As the real `rcl_publisher_fini`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_publisher_fini(
    publisher: *mut RclPublisher,
    node: *mut c_void,
) -> RclRet {
    let Some(r) = rcl() else { return 1 };
    if ANY.load(Ordering::Relaxed) && !publisher.is_null() {
        let key = unsafe { (*publisher).impl_ } as usize;
        let removed = companions().write().remove(&key);
        if let Some(c) = removed {
            // A publish in flight holds the lock; wait it out.
            let mut st = c.state.lock();
            unsafe {
                (r.publisher_fini)(
                    &*c.publisher as *const RclPublisher as *mut RclPublisher,
                    node,
                )
            };
            if let Some(h) = helpers() {
                unsafe { (h.array_fini)(&mut st.serialized) };
            }
        }
    }
    unsafe { (r.publisher_fini)(publisher, node) }
}

/// # Safety
/// As the real `rcl_publish`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_publish(
    publisher: *const RclPublisher,
    ros_message: *const c_void,
    allocation: *mut c_void,
) -> RclRet {
    let Some(r) = rcl() else { return 1 };
    match companion_of(publisher) {
        None => unsafe { (r.publish)(publisher, ros_message, allocation) },
        Some(c) => protect(&c, Source::Message(ros_message), || unsafe {
            (r.publish)(publisher, ros_message, allocation)
        }),
    }
}

/// # Safety
/// As the real `rcl_publish_serialized_message`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_publish_serialized_message(
    publisher: *const RclPublisher,
    serialized_message: *const Uint8Array,
    allocation: *mut c_void,
) -> RclRet {
    let Some(r) = rcl() else { return 1 };
    match companion_of(publisher) {
        Some(c) if !serialized_message.is_null() => {
            let m = unsafe { &*serialized_message };
            let bytes: &[u8] = if m.buffer.is_null() {
                &[]
            } else {
                unsafe { std::slice::from_raw_parts(m.buffer, m.buffer_length) }
            };
            protect(&c, Source::Serialized(bytes), || unsafe {
                (r.publish_serialized)(publisher, serialized_message, allocation)
            })
        }
        _ => unsafe { (r.publish_serialized)(publisher, serialized_message, allocation) },
    }
}

/// # Safety
/// As the real `rcl_publish_loaned_message`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_publish_loaned_message(
    publisher: *const RclPublisher,
    ros_message: *mut c_void,
    allocation: *mut c_void,
) -> RclRet {
    let Some(r) = rcl() else { return 1 };
    let Some(publish_loaned) = r.publish_loaned else {
        return 1;
    };
    match companion_of(publisher) {
        None => unsafe { publish_loaned(publisher, ros_message, allocation) },
        // Serialized in `stage`, before the original publish ends the loan.
        Some(c) => protect(&c, Source::Message(ros_message), || unsafe {
            publish_loaned(publisher, ros_message, allocation)
        }),
    }
}
