//! The receiving side (`docs/design/e2e-receiver.md`): for each
//! subscription to a protected topic, a companion subscription on the same
//! node, and a verdict for every sample the node takes.
//!
//! Hooks: `rcl_subscription_init` (creates the companion), `rcl_subscription_fini`
//! (finalizes it first and reports the counts), and the take paths `rcl_take`,
//! `rcl_take_serialized_message` and `rcl_take_loaned_message`. After the
//! original take succeeds, the frames waiting on the companion go through
//! the [`Matcher`] in arrival order, the sample is matched to its frame by
//! its normalized CDR, and the verdict is stored for
//! [`play_launch_e2e_last_verdict`] and, when it is not `valid`, published
//! on the status topic.

use std::{
    cell::Cell,
    collections::{HashMap, HashSet},
    ffi::{CStr, CString, c_char, c_int, c_void},
    sync::{
        Arc, OnceLock,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};

use parking_lot::{Mutex, RwLock};

use crate::{
    Allocator, RCL_RET_OK, RclRet, Uint8Array, cdr,
    check::{Checker, Gid},
    config, helpers, introspect,
    matcher::{self, Matcher, Verdict},
    next_or_loaded, realtime_ns, warn,
};

/// `rcl_subscription_t`: one pointer.
#[repr(C)]
pub struct RclSubscription {
    impl_: *mut c_void,
}

/// `rcl_publisher_t`, for the status publisher.
#[repr(C)]
struct RclPublisher {
    impl_: *mut c_void,
}

/// `rmw_message_info_t` with room to spare: Humble's is 72 bytes, Jazzy's 64,
/// the publisher GID's bytes at offset 40 in both.
#[repr(C, align(8))]
pub struct MessageInfo([u8; 128]);
const GID_OFFSET: usize = 40;
/// Bytes in the GID on the distribution this is built for (`build.rs`).
const GID_SIZE: usize = include!(concat!(env!("OUT_DIR"), "/gid_size.rs"));
const _: () = assert!(GID_SIZE <= std::mem::size_of::<Gid>());

/// The distribution's GID as [`Gid`] keeps it, zero after its last byte.
/// What follows it in `rmw_message_info_t` is not part of it: on Jazzy that
/// is `from_intra_process` and padding, whose value is not defined.
fn padded(gid: &[u8]) -> Gid {
    let mut out: Gid = [0; 24];
    out[..GID_SIZE].copy_from_slice(&gid[..GID_SIZE]);
    out
}

const RCL_RET_SUBSCRIPTION_TAKE_FAILED: RclRet = 401;

type SubInitFn = unsafe extern "C" fn(
    *mut RclSubscription,
    *const c_void,
    *const c_void,
    *const c_char,
    *const c_void,
) -> RclRet;
type SubFiniFn = unsafe extern "C" fn(*mut RclSubscription, *mut c_void) -> RclRet;
type TakeFn =
    unsafe extern "C" fn(*const RclSubscription, *mut c_void, *mut c_void, *mut c_void) -> RclRet;
type TakeSerializedFn = unsafe extern "C" fn(
    *const RclSubscription,
    *mut Uint8Array,
    *mut c_void,
    *mut c_void,
) -> RclRet;
type TakeLoanedFn = unsafe extern "C" fn(
    *const RclSubscription,
    *mut *mut c_void,
    *mut c_void,
    *mut c_void,
) -> RclRet;
type SubTopicFn = unsafe extern "C" fn(*const RclSubscription) -> *const c_char;
type NodeNameFn = unsafe extern "C" fn(*const c_void) -> *const c_char;
type PubInitFn = unsafe extern "C" fn(
    *mut RclPublisher,
    *const c_void,
    *const c_void,
    *const c_char,
    *const c_void,
) -> RclRet;
type PubFiniFn = unsafe extern "C" fn(*mut RclPublisher, *mut c_void) -> RclRet;
type PubOptionsFn = unsafe extern "C" fn() -> PublisherOptions;
type PublishFn = unsafe extern "C" fn(*const RclPublisher, *const c_void, *mut c_void) -> RclRet;
type TypeSupportFn = unsafe extern "C" fn() -> *const c_void;

/// `rcl_publisher_options_t`, room to spare: the status publisher takes
/// rcl's defaults whole, so only its size has to be enough.
#[repr(C, align(8))]
#[derive(Clone, Copy)]
struct PublisherOptions([u8; 256]);

struct Rcl {
    sub_init: SubInitFn,
    sub_fini: SubFiniFn,
    take: TakeFn,
    take_serialized: TakeSerializedFn,
    take_loaned: Option<TakeLoanedFn>,
    sub_topic: SubTopicFn,
    node_name: NodeNameFn,
    pub_init: PubInitFn,
    pub_fini: PubFiniFn,
    pub_options: PubOptionsFn,
    publish: PublishFn,
    string_ts: Option<*const c_void>,
}
// SAFETY: function pointers and a static type support handle.
unsafe impl Send for Rcl {}
unsafe impl Sync for Rcl {}

fn rcl() -> Option<&'static Rcl> {
    static RCL: OnceLock<Option<Rcl>> = OnceLock::new();
    RCL.get_or_init(|| unsafe {
        let l = c"librcl.so";
        let f = |name: &CStr| next_or_loaded(l, name);
        let string_ts = {
            let lib = libc::dlopen(
                c"libstd_msgs__rosidl_typesupport_c.so".as_ptr(),
                libc::RTLD_NOW,
            );
            (!lib.is_null())
                .then(|| {
                    crate::sym(
                        lib,
                        c"rosidl_typesupport_c__get_message_type_support_handle__std_msgs__msg__String",
                    )
                })
                .flatten()
                .map(|p| std::mem::transmute::<*mut c_void, TypeSupportFn>(p)())
        };
        Some(Rcl {
            sub_init: std::mem::transmute::<*mut c_void, SubInitFn>(f(c"rcl_subscription_init")?),
            sub_fini: std::mem::transmute::<*mut c_void, SubFiniFn>(f(c"rcl_subscription_fini")?),
            take: std::mem::transmute::<*mut c_void, TakeFn>(f(c"rcl_take")?),
            take_serialized: std::mem::transmute::<*mut c_void, TakeSerializedFn>(f(
                c"rcl_take_serialized_message",
            )?),
            take_loaned: f(c"rcl_take_loaned_message")
                .map(|p| std::mem::transmute::<*mut c_void, TakeLoanedFn>(p)),
            sub_topic: std::mem::transmute::<*mut c_void, SubTopicFn>(f(
                c"rcl_subscription_get_topic_name",
            )?),
            node_name: std::mem::transmute::<*mut c_void, NodeNameFn>(f(
                c"rcl_node_get_fully_qualified_name",
            )?),
            pub_init: std::mem::transmute::<*mut c_void, PubInitFn>(f(c"rcl_publisher_init")?),
            pub_fini: std::mem::transmute::<*mut c_void, PubFiniFn>(f(c"rcl_publisher_fini")?),
            pub_options: std::mem::transmute::<*mut c_void, PubOptionsFn>(f(
                c"rcl_publisher_get_default_options",
            )?),
            publish: std::mem::transmute::<*mut c_void, PublishFn>(f(c"rcl_publish")?),
            string_ts,
        })
    })
    .as_ref()
}

// ---------------------------------------------------------------------------
// Status publishers, one per node
// ---------------------------------------------------------------------------

struct Status {
    publisher: Box<RclPublisher>,
    node: usize,
    node_name: String,
    users: usize,
}
// SAFETY: the publisher is used under the map's lock.
unsafe impl Send for Status {}

fn statuses() -> &'static Mutex<HashMap<usize, Status>> {
    static MAP: OnceLock<Mutex<HashMap<usize, Status>>> = OnceLock::new();
    MAP.get_or_init(Default::default)
}

/// `rosidl_runtime_c__String`, and `std_msgs__msg__String` around it.
#[repr(C)]
struct RosString {
    data: *mut c_char,
    size: usize,
    capacity: usize,
}

fn status_acquire(r: &Rcl, node: *const c_void, topic: &str) -> Option<String> {
    let mut map = statuses().lock();
    let key = node as usize;
    if let Some(s) = map.get_mut(&key) {
        s.users += 1;
        return Some(s.node_name.clone());
    }
    let ts = r.string_ts?;
    let c_topic = CString::new(topic).ok()?;
    let mut publisher = Box::new(RclPublisher {
        impl_: std::ptr::null_mut(),
    });
    let options = unsafe { (r.pub_options)() };
    let rc = unsafe {
        (r.pub_init)(
            &mut *publisher,
            node,
            ts,
            c_topic.as_ptr(),
            (&options as *const PublisherOptions).cast(),
        )
    };
    if rc != RCL_RET_OK {
        warn(&format!(
            "cannot create the status publisher {topic} ({rc}); verdicts are not published"
        ));
        return None;
    }
    let name = unsafe { (r.node_name)(node) };
    let node_name = if name.is_null() {
        String::new()
    } else {
        unsafe { CStr::from_ptr(name) }
            .to_string_lossy()
            .into_owned()
    };
    map.insert(
        key,
        Status {
            publisher,
            node: key,
            node_name: node_name.clone(),
            users: 1,
        },
    );
    Some(node_name)
}

fn status_release(r: &Rcl, node: *mut c_void) {
    let mut map = statuses().lock();
    let key = node as usize;
    let last = map.get_mut(&key).is_some_and(|s| {
        s.users -= 1;
        s.users == 0
    });
    if last && let Some(mut s) = map.remove(&key) {
        unsafe { (r.pub_fini)(&mut *s.publisher, s.node as *mut c_void) };
    }
}

fn status_publish(r: &Rcl, node: usize, json: &str) {
    let map = statuses().lock();
    let Some(s) = map.get(&node) else { return };
    let Ok(text) = CString::new(json) else { return };
    let msg = RosString {
        data: text.as_ptr() as *mut c_char,
        size: json.len(),
        capacity: json.len() + 1,
    };
    unsafe {
        (r.publish)(
            &*s.publisher,
            (&msg as *const RosString).cast(),
            std::ptr::null_mut(),
        )
    };
}

// ---------------------------------------------------------------------------
// Protected subscriptions
// ---------------------------------------------------------------------------

struct Receiver {
    companion: Box<RclSubscription>,
    node: usize,
    node_name: String,
    status: bool,
    type_support: *const c_void,
    ty: Option<cdr::Type>,
    topic: String,
    /// Interned: what a verdict's `topic` points at.
    topic_c: *const c_char,
    match_wait: Duration,
    state: Mutex<State>,
}
// SAFETY: the rcl handles are used under `state`'s lock or at fini, after
// the receiver left the map; the type support handle is static.
unsafe impl Send for Receiver {}
unsafe impl Sync for Receiver {}

struct State {
    matcher: Matcher,
    frame_buf: Uint8Array,
    sample_buf: Uint8Array,
    last_summary: Instant,
    failures_reported: bool,
}

fn receivers() -> &'static RwLock<HashMap<usize, Arc<Receiver>>> {
    static MAP: OnceLock<RwLock<HashMap<usize, Arc<Receiver>>>> = OnceLock::new();
    MAP.get_or_init(Default::default)
}
static ANY: AtomicBool = AtomicBool::new(false);

fn receiver_of(sub: *const RclSubscription) -> Option<Arc<Receiver>> {
    if !ANY.load(Ordering::Relaxed) || sub.is_null() {
        return None;
    }
    let key = unsafe { (*sub).impl_ } as usize;
    receivers().read().get(&key).cloned()
}

fn intern(s: &str) -> *const c_char {
    static SET: OnceLock<Mutex<HashSet<&'static CStr>>> = OnceLock::new();
    let set = SET.get_or_init(Default::default);
    let Ok(c) = CString::new(s) else {
        return std::ptr::null();
    };
    let mut set = set.lock();
    if let Some(found) = set.get(c.as_c_str()) {
        return found.as_ptr();
    }
    let leaked: &'static CStr = Box::leak(c.into_boxed_c_str());
    set.insert(leaked);
    leaked.as_ptr()
}

thread_local! {
    static LAST: Cell<Option<Verdict>> = const { Cell::new(None) };
}

/// A sample's identity as its message info gives it: the publisher's GID,
/// the source timestamp and the publication sequence number. rclrs takes a
/// sample on its executor thread and runs the callback later, after it may
/// have taken others, so a thread's last verdict is not the callback's; the
/// callback's message info is.
type SampleKey = (Gid, i64, u64);
/// How many verdicts are kept for [`play_launch_e2e_verdict_of`].
const KEPT_BY_INFO: usize = 4096;

struct ByInfo {
    map: HashMap<SampleKey, Verdict>,
    order: std::collections::VecDeque<SampleKey>,
}

fn by_info() -> &'static Mutex<ByInfo> {
    static M: OnceLock<Mutex<ByInfo>> = OnceLock::new();
    M.get_or_init(|| {
        Mutex::new(ByInfo {
            map: HashMap::new(),
            order: std::collections::VecDeque::new(),
        })
    })
}

/// The key of the sample a take just returned, from its message info.
fn sample_key(info: *const c_void) -> Option<SampleKey> {
    if info.is_null() {
        return None;
    }
    // SAFETY: rcl filled an `rmw_message_info_t` there: source timestamp at
    // 0, publication sequence number at 16, the GID's bytes at 40.
    let b = unsafe { std::slice::from_raw_parts(info.cast::<u8>(), GID_OFFSET + GID_SIZE) };
    let ts = i64::from_ne_bytes(b[0..8].try_into().ok()?);
    let seq = u64::from_ne_bytes(b[16..24].try_into().ok()?);
    Some((padded(&b[GID_OFFSET..]), ts, seq))
}

fn remember(info: *const c_void, v: Verdict) {
    let Some(key) = sample_key(info) else { return };
    let mut m = by_info().lock();
    if m.map.insert(key, v).is_none() {
        m.order.push_back(key);
        if m.order.len() > KEPT_BY_INFO
            && let Some(old) = m.order.pop_front()
        {
            m.map.remove(&old);
        }
    }
}

fn new_array(alloc: Allocator) -> Option<Uint8Array> {
    let h = helpers()?;
    let mut a = Uint8Array {
        buffer: std::ptr::null_mut(),
        buffer_length: 0,
        buffer_capacity: 0,
        allocator: alloc,
    };
    (unsafe { (h.array_init)(&mut a, 0, &alloc) } == 0).then_some(a)
}

/// The `data` of a `std_msgs/UInt8MultiArray` in CDR: the layout's `dim`
/// entries skipped, then `data_offset`, then the bytes.
fn multi_array_data(cdr: &[u8]) -> Option<&[u8]> {
    let little = match cdr.get(..2)? {
        [0, 1] => true,
        [0, 0] => false,
        _ => return None,
    };
    let mut at = 4usize;
    let u32_at = |at: &mut usize| -> Option<u32> {
        *at = 4 + (*at - 4).div_ceil(4) * 4;
        let b: [u8; 4] = cdr.get(*at..*at + 4)?.try_into().ok()?;
        *at += 4;
        Some(if little {
            u32::from_le_bytes(b)
        } else {
            u32::from_be_bytes(b)
        })
    };
    let dims = u32_at(&mut at)?;
    for _ in 0..dims {
        let label = u32_at(&mut at)? as usize;
        at = at.checked_add(label)?;
        u32_at(&mut at)?; // size
        u32_at(&mut at)?; // stride
    }
    u32_at(&mut at)?; // data_offset
    let len = u32_at(&mut at)? as usize;
    cdr.get(at..at.checked_add(len)?)
}

impl Receiver {
    /// Take every frame waiting on the companion; whether any came.
    fn drain(&self, st: &mut State, r: &Rcl) -> bool {
        let mut any = false;
        loop {
            let mut info = MessageInfo([0; 128]);
            let rc = unsafe {
                (r.take_serialized)(
                    &*self.companion,
                    &mut st.frame_buf,
                    (&mut info as *mut MessageInfo).cast(),
                    std::ptr::null_mut(),
                )
            };
            if rc == RCL_RET_SUBSCRIPTION_TAKE_FAILED {
                return any;
            }
            if rc != RCL_RET_OK {
                if !st.failures_reported {
                    st.failures_reported = true;
                    warn(&format!("taking a frame of {} failed ({rc})", self.topic));
                }
                return any;
            }
            any = true;
            let cdr = unsafe {
                std::slice::from_raw_parts(st.frame_buf.buffer, st.frame_buf.buffer_length)
            };
            let gid = Some(padded(&info.0[GID_OFFSET..])).filter(|g| g.iter().any(|&b| b != 0));
            match multi_array_data(cdr) {
                Some(frame) => {
                    let frame = frame.to_vec();
                    st.matcher
                        .on_frame(&frame, gid, realtime_ns(), Instant::now());
                }
                // Not a frame at all: judged as the shortest one.
                None => st.matcher.on_frame(&[], gid, realtime_ns(), Instant::now()),
            }
        }
    }

    /// The verdict for one taken sample (its CDR).
    fn judge(&self, r: &Rcl, sample: &[u8]) -> Verdict {
        let ty = self.ty.as_ref();
        let forms = ty.map(|t| cdr::normalize(sample, t)).unwrap_or_default();
        let mut canon = |p: &[u8]| ty.map(|t| cdr::normalize(p, t)).unwrap_or_default();
        let mut st = self.state.lock();
        let st = &mut *st;
        st.matcher.expire(Instant::now());
        self.drain(st, r);
        if !st.matcher.has_match(sample, &forms, &mut canon)
            && st.matcher.may_wait()
            && !self.match_wait.is_zero()
        {
            st.matcher.counts.waits += 1;
            let until = Instant::now() + self.match_wait;
            loop {
                if self.drain(st, r) && st.matcher.has_match(sample, &forms, &mut canon) {
                    break;
                }
                let now = Instant::now();
                if now >= until {
                    break;
                }
                std::thread::sleep((until - now).min(Duration::from_micros(20)));
            }
        }
        let v = st.matcher.verdict(sample, &forms, &mut canon, self.topic_c);
        LAST.with(|l| l.set(Some(v)));
        if self.status {
            if v.kind != matcher::KIND_VALID || v.flags != 0 || v.lost != 0 {
                status_publish(r, self.node, &self.verdict_json(&v));
            }
            if st.last_summary.elapsed() >= Duration::from_secs(1) {
                st.last_summary = Instant::now();
                status_publish(r, self.node, &self.summary_json(&st.matcher.counts));
            }
        }
        v
    }

    fn verdict_json(&self, v: &Verdict) -> String {
        let gid: String = v.publisher_gid.iter().map(|b| format!("{b:02x}")).collect();
        format!(
            "{{\"v\":1,\"node\":{},\"topic\":{},\"verdict\":\"{}\",\"fault\":{},\"data_id\":{},\"counter\":{},\"lost\":{},\"late\":{},\"repeated\":{},\"publisher_changed\":{},\"refused_so_far\":{},\"stamp_ns\":{},\"age_ns\":{},\"age_unknown\":{},\"publisher_gid\":\"{gid}\"}}",
            json_str(&self.node_name),
            json_str(&self.topic),
            v.kind_name(),
            v.fault_name()
                .map(|f| format!("\"{f}\""))
                .unwrap_or_else(|| "null".into()),
            v.data_id,
            v.counter,
            v.lost,
            v.flags & matcher::FLAG_LATE != 0,
            v.flags & matcher::FLAG_REPEATED != 0,
            v.flags & matcher::FLAG_PUBLISHER_CHANGED != 0,
            v.refused_so_far,
            v.stamp_ns,
            if v.flags & matcher::FLAG_AGE_UNKNOWN != 0 {
                "null".to_string()
            } else {
                v.age_ns.to_string()
            },
            v.flags & matcher::FLAG_AGE_UNKNOWN != 0,
        )
    }

    fn summary_json(&self, c: &matcher::Counts) -> String {
        format!(
            "{{\"v\":1,\"node\":{},\"topic\":{},\"summary\":{{\"samples\":{},\"valid\":{},\"refused\":{},\"no_frame\":{},\"late\":{},\"lost\":{},\"repeated\":{},\"unclaimed\":{},\"waits\":{}}}}}",
            json_str(&self.node_name),
            json_str(&self.topic),
            c.samples,
            c.valid,
            c.refused,
            c.no_frame,
            c.late,
            c.lost,
            c.repeated,
            c.unclaimed,
            c.waits,
        )
    }

    /// Serialize a taken message and judge it.
    fn judge_message(&self, r: &Rcl, msg: *const c_void) -> Option<Verdict> {
        let h = helpers()?;
        let mut st = self.state.lock();
        let rc = unsafe { (h.serialize)(msg, self.type_support, &mut st.sample_buf) };
        if rc != 0 {
            if !st.failures_reported {
                st.failures_reported = true;
                warn(&format!(
                    "rmw_serialize failed ({rc}) on a sample of {}; it gets no verdict",
                    self.topic
                ));
            }
            return None;
        }
        let sample = unsafe {
            std::slice::from_raw_parts(st.sample_buf.buffer, st.sample_buf.buffer_length)
        }
        .to_vec();
        drop(st);
        Some(self.judge(r, &sample))
    }
}

fn json_str(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

// ---------------------------------------------------------------------------
// Hooks
// ---------------------------------------------------------------------------

/// # Safety
/// As the real `rcl_subscription_init`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_subscription_init(
    subscription: *mut RclSubscription,
    node: *const c_void,
    type_support: *const c_void,
    topic_name: *const c_char,
    options: *const c_void,
) -> RclRet {
    let Some(r) = rcl() else {
        return 1;
    };
    let ret = unsafe { (r.sub_init)(subscription, node, type_support, topic_name, options) };
    if ret != RCL_RET_OK {
        return ret;
    }
    let Some(cfg) = config() else { return ret };
    if !cfg.receiver {
        return ret;
    }
    let resolved = unsafe { (r.sub_topic)(subscription) };
    if resolved.is_null() {
        return ret;
    }
    let topic = unsafe { CStr::from_ptr(resolved) }
        .to_string_lossy()
        .into_owned();
    let Some(spec) = cfg.topics.get(&topic).copied() else {
        return ret;
    };
    let Some(h) = helpers() else { return ret };
    let companion_topic = cfg.companion_of(&topic);
    let Ok(c_topic) = CString::new(companion_topic.clone()) else {
        return ret;
    };
    let mut csub = Box::new(RclSubscription {
        impl_: std::ptr::null_mut(),
    });
    // The original's options, so the companion has its QoS.
    let rc = unsafe {
        (r.sub_init)(
            &mut *csub,
            node,
            h.u8_multi_array,
            c_topic.as_ptr(),
            options,
        )
    };
    if rc != RCL_RET_OK {
        warn(&format!(
            "cannot subscribe to {companion_topic} ({rc}); samples of {topic} get no verdict"
        ));
        return ret;
    }
    let alloc = unsafe { (h.default_allocator)() };
    let (Some(frame_buf), Some(sample_buf)) = (new_array(alloc), new_array(alloc)) else {
        unsafe { (r.sub_fini)(&mut *csub, node as *mut c_void) };
        return ret;
    };
    let ty = unsafe { introspect::type_of(type_support) };
    if ty.is_none() {
        warn(&format!(
            "no introspection for {topic}; its samples are matched by raw bytes only"
        ));
    }
    let (status, node_name) = match &cfg.status_topic {
        Some(st) => match status_acquire(r, node, st) {
            Some(name) => (true, name),
            None => (false, String::new()),
        },
        None => (false, String::new()),
    };
    let key = unsafe { (*subscription).impl_ } as usize;
    receivers().write().insert(
        key,
        Arc::new(Receiver {
            companion: csub,
            node: node as usize,
            node_name,
            status,
            type_support,
            ty,
            topic_c: intern(&topic),
            topic: topic.clone(),
            match_wait: Duration::from_nanos(cfg.match_wait_of(&spec)),
            state: Mutex::new(State {
                matcher: Matcher::new(Checker::new(spec.data_id, spec.max_latency_ns)),
                frame_buf,
                sample_buf,
                last_summary: Instant::now(),
                failures_reported: false,
            }),
        }),
    );
    ANY.store(true, Ordering::Relaxed);
    warn(&format!(
        "checking {topic} against {companion_topic} (data_id {:#06x})",
        spec.data_id
    ));
    ret
}

/// # Safety
/// As the real `rcl_subscription_fini`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_subscription_fini(
    subscription: *mut RclSubscription,
    node: *mut c_void,
) -> RclRet {
    let Some(r) = rcl() else { return 1 };
    if ANY.load(Ordering::Relaxed) && !subscription.is_null() {
        let key = unsafe { (*subscription).impl_ } as usize;
        let removed = receivers().write().remove(&key);
        if let Some(rx) = removed {
            let mut st = rx.state.lock();
            unsafe {
                (r.sub_fini)(
                    &*rx.companion as *const RclSubscription as *mut RclSubscription,
                    node,
                )
            };
            if let Some(h) = helpers() {
                unsafe {
                    (h.array_fini)(&mut st.frame_buf);
                    (h.array_fini)(&mut st.sample_buf);
                }
            }
            let c = st.matcher.counts;
            warn(&format!(
                "{}: {} samples, {} valid, {} refused, {} without a frame, {} late, {} lost, {} repeated, {} frames unclaimed",
                rx.topic,
                c.samples,
                c.valid,
                c.refused,
                c.no_frame,
                c.late,
                c.lost,
                c.repeated,
                c.unclaimed
            ));
            if rx.status {
                status_release(r, node);
            }
        }
    }
    unsafe { (r.sub_fini)(subscription, node) }
}

/// # Safety
/// As the real `rcl_take`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_take(
    subscription: *const RclSubscription,
    ros_message: *mut c_void,
    message_info: *mut c_void,
    allocation: *mut c_void,
) -> RclRet {
    let Some(r) = rcl() else { return 1 };
    let ret = unsafe { (r.take)(subscription, ros_message, message_info, allocation) };
    if ret == RCL_RET_OK
        && let Some(rx) = receiver_of(subscription)
        && let Some(v) = rx.judge_message(r, ros_message)
    {
        remember(message_info, v);
    }
    ret
}

/// # Safety
/// As the real `rcl_take_serialized_message`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_take_serialized_message(
    subscription: *const RclSubscription,
    serialized: *mut Uint8Array,
    message_info: *mut c_void,
    allocation: *mut c_void,
) -> RclRet {
    let Some(r) = rcl() else { return 1 };
    let ret = unsafe { (r.take_serialized)(subscription, serialized, message_info, allocation) };
    if ret == RCL_RET_OK
        && !serialized.is_null()
        && let Some(rx) = receiver_of(subscription)
    {
        let m = unsafe { &*serialized };
        let bytes = if m.buffer.is_null() {
            Vec::new()
        } else {
            unsafe { std::slice::from_raw_parts(m.buffer, m.buffer_length) }.to_vec()
        };
        let v = rx.judge(r, &bytes);
        remember(message_info, v);
    }
    ret
}

/// # Safety
/// As the real `rcl_take_loaned_message`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_take_loaned_message(
    subscription: *const RclSubscription,
    loaned: *mut *mut c_void,
    message_info: *mut c_void,
    allocation: *mut c_void,
) -> RclRet {
    let Some(r) = rcl() else { return 1 };
    let Some(take_loaned) = r.take_loaned else {
        return 1;
    };
    let ret = unsafe { take_loaned(subscription, loaned, message_info, allocation) };
    if ret == RCL_RET_OK
        && !loaned.is_null()
        && let Some(rx) = receiver_of(subscription)
        && let Some(v) = rx.judge_message(r, unsafe { *loaned })
    {
        remember(message_info, v);
    }
    ret
}

/// The verdict of the last protected sample taken on this thread. `out`
/// is filled up to `out->size` bytes (the caller sets it to
/// `sizeof(play_launch_e2e_verdict)`). Returns 0 when filled, -1 when this
/// thread has taken no protected sample, -2 when `out` is null or its
/// `size` too small for the fields up to `topic`.
///
/// # Safety
/// `out` must point at writable memory of at least `out->size` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn play_launch_e2e_last_verdict(out: *mut Verdict) -> c_int {
    if out.is_null() {
        return -2;
    }
    let want = unsafe { std::ptr::addr_of!((*out).size).read() } as usize;
    let full = std::mem::size_of::<Verdict>();
    if want < full {
        return -2;
    }
    match LAST.with(|l| l.get()) {
        None => -1,
        Some(v) => {
            unsafe { out.write(v) };
            0
        }
    }
}

/// The verdict of the sample whose message info carried this publisher
/// GID, source timestamp (ns since the epoch) and publication sequence
/// number: for a client library that runs a callback after taking other
/// samples (rclrs). The last 4096 verdicts are kept. Returns 0 when filled,
/// -1 when no kept verdict has that key, -2 when `gid` or `out` is null or
/// `out->size` too small.
///
/// # Safety
/// `gid` must point at the distribution's `RMW_GID_STORAGE_SIZE` readable
/// bytes, `out` at writable memory of at least `out->size` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn play_launch_e2e_verdict_of(
    gid: *const u8,
    source_timestamp_ns: i64,
    publication_sequence_number: u64,
    out: *mut Verdict,
) -> c_int {
    if gid.is_null() || out.is_null() {
        return -2;
    }
    let want = unsafe { std::ptr::addr_of!((*out).size).read() } as usize;
    if want < std::mem::size_of::<Verdict>() {
        return -2;
    }
    let key_gid = padded(unsafe { std::slice::from_raw_parts(gid, GID_SIZE) });
    let key = (key_gid, source_timestamp_ns, publication_sequence_number);
    match by_info().lock().map.get(&key).copied() {
        None => -1,
        Some(v) => {
            unsafe { out.write(v) };
            0
        }
    }
}
