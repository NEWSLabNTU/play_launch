//! LD_PRELOAD interceptor for ROS 2 `rcl_publish` / `rcl_take`.
//!
//! When loaded via `LD_PRELOAD`, this library hooks four rcl functions to
//! extract `header.stamp` from published/received messages and dispatch events
//! to compiled-in plugins.
//!
//! # Compiled-in plugins
//!
//! All plugins are compiled into the interception `.so`:
//! - **FrontierPlugin** — per-topic timestamp frontier tracking
//! - **StatsPlugin** — message counts, rates, latency (every publish/take)
//!
//! Both plugins share a single `spsc_shm` ring buffer (activated when
//! `PLAY_LAUNCH_INTERCEPTION_SHM_FD` is set). FrontierPlugin also supports
//! a standalone socket fallback via `PLAY_LAUNCH_INTERCEPTION_SOCKET`.
//!
//! # Inert mode
//!
//! The library is inert (all hooks pass through with zero extra work) when:
//! - the process doesn't link rcl (dlsym can't find the originals), OR
//! - originals found but no plugins activated (no relevant env vars set)
//!
//! # Python / rclpy support
//!
//! Python nodes load `librcl.so` lazily via `_rclpy_pybind11.so` with
//! `RTLD_LOCAL`, so `dlsym(RTLD_NEXT)` can't find it at ctor time. We use
//! lazy resolution: on first hook invocation, try `RTLD_NEXT` (C++ nodes),
//! then fall back to `dlopen("librcl.so", RTLD_NOLOAD)` + `dlsym(handle)`
//! to find the already-loaded library in its local scope.

mod allowlist;
mod drop_counter;
mod endpoints;
mod event;
mod ffi_ext;
mod fields;
mod introspection;
mod intra;
mod jobs;
mod locks;
mod node_identity;
mod plugin;
mod plugin_dispatch;
mod plugins;
mod registry;
mod sample;
mod spin;
mod tf;

use std::{
    ffi::{CStr, c_char, c_void},
    os::fd::RawFd,
    sync::{Arc, OnceLock},
};

use parking_lot::Mutex;
use plugin::{InterceptionPlugin, Stamp};
use rcl_interception_sys::*;

use event::InterceptionEvent;
use spsc_shm::Producer;

// ---------------------------------------------------------------------------
// Runtime — replaces the old global state
// ---------------------------------------------------------------------------

struct Originals {
    publisher_init: FnRclPublisherInit,
    publish: FnRclPublish,
    subscription_init: FnRclSubscriptionInit,
    take: FnRclTake,
    /// Node accessors for topic-name expansion (Phase 36 polish).
    /// Optional because resolution can fail in non-ROS processes.
    node_get_name: Option<FnRclNodeGetName>,
    node_get_namespace: Option<FnRclNodeGetNamespace>,
    /// Full rcl topic-name expansion (handles `{node}`, `{ns}`,
    /// `{namespace}` substitutions in addition to the simple cases).
    /// Optional — all five must be present together; if any is missing
    /// we fall back to the hand-rolled expansion below.
    expand_topic_name: Option<FnRclExpandTopicName>,
    get_default_topic_name_substitutions: Option<FnRclGetDefaultTopicNameSubstitutions>,
    get_default_allocator: Option<FnRcutilsGetDefaultAllocator>,
    string_map_init: Option<FnRcutilsStringMapInit>,
    string_map_fini: Option<FnRcutilsStringMapFini>,
    /// Post-expansion remap. Applies the node's `--remap` rules so the
    /// final topic_name matches what rmw_create_publisher sees and what
    /// `ros2 topic list` reports. Without this the interceptor would
    /// hash pre-remap names that differ from the manifest's declared
    /// FQNs. Optional — falls back to expansion-only if missing.
    /// `rcl_node_resolve_name` — expansion AND remapping in the one call rcl
    /// makes itself. Optional only because a non-ROS process has no rcl.
    node_resolve_name: Option<FnRclNodeResolveName>,
    /// The serialized and loaned publish/take paths. Optional so a missing
    /// one degrades to an error from that call alone, never a dead
    /// interceptor; all four exist from Foxy on.
    publish_serialized: Option<ffi_ext::FnRclPublishSerialized>,
    publish_loaned: Option<ffi_ext::FnRclPublishLoaned>,
    take_serialized: Option<ffi_ext::FnRclTakeSerialized>,
    take_loaned: Option<ffi_ext::FnRclTakeLoaned>,
    /// Size sampling: `rmw_serialize` plus the rcutils buffer it fills.
    /// Optional together; without them typed messages report no size.
    rmw_serialize: Option<ffi_ext::FnRmwSerialize>,
    uint8_array_init: Option<ffi_ext::FnRcutilsUint8ArrayInit>,
    uint8_array_fini: Option<ffi_ext::FnRcutilsUint8ArrayFini>,
    sample_allocator: Option<FnRcutilsGetDefaultAllocator>,
    /// Sample identity for unstamped types (#329). Optional each: without
    /// them a sample is reported as unidentified, never guessed.
    publisher_get_rmw_handle: Option<ffi_ext::FnRclPublisherGetRmwHandle>,
    get_gid_for_publisher: Option<ffi_ext::FnRmwGetGidForPublisher>,
    get_implementation_identifier: Option<ffi_ext::FnRmwGetImplementationIdentifier>,
    subscription_is_cft_enabled: Option<ffi_ext::FnRclSubscriptionIsCftEnabled>,
    /// The QoS each endpoint actually got, for the live QoS check.
    publisher_get_actual_qos: Option<ffi_ext::FnRclPublisherGetActualQos>,
    subscription_get_actual_qos: Option<ffi_ext::FnRclSubscriptionGetActualQos>,
    /// Services (phase 95). Each optional on its own: a missing one fails
    /// that call alone, never the interceptor.
    client_init: Option<ffi_ext::FnRclCallEndpointInit>,
    service_init: Option<ffi_ext::FnRclCallEndpointInit>,
    client_get_service_name: Option<ffi_ext::FnRclGetServiceName>,
    service_get_service_name: Option<ffi_ext::FnRclGetServiceName>,
    send_request: Option<ffi_ext::FnRclSendRequest>,
    take_request: Option<ffi_ext::FnRclTakeIdOnly>,
    take_request_with_info: Option<ffi_ext::FnRclTakeWithInfo>,
    send_response: Option<ffi_ext::FnRclSendResponse>,
    take_response: Option<ffi_ext::FnRclTakeIdOnly>,
    take_response_with_info: Option<ffi_ext::FnRclTakeWithInfo>,
    /// Callback boundaries (`jobs`).
    wait: Option<ffi_ext::FnRclWait>,
    timer_call: Option<ffi_ext::FnRclTimerCall>,
    timer_call_with_info: Option<ffi_ext::FnRclTimerCallWithInfo>,
    timer_until_next_call: Option<ffi_ext::FnRclTimerUntilNextCall>,
    /// rclcpp's intra-process guard conditions (`intra`, #364).
    guard_condition_init: Option<intra::GcInit>,
    trigger_guard_condition: Option<intra::Trigger>,
    /// RMW-layer originals (Phase 36.1). Optional — resolved separately
    /// from rcl symbols because the rmw symbols live in
    /// `librmw_implementation.so`, which may not be loaded under
    /// `RTLD_NEXT` scope (e.g. in Python processes that lazy-load the
    /// rmw layer). When any rmw symbol is missing, all rmw hooks pass
    /// through with no dispatch.
    rmw: Option<RmwOriginals>,
}

struct RmwOriginals {
    create_publisher: FnRmwCreatePublisher,
    create_subscription: FnRmwCreateSubscription,
    publish: FnRmwPublish,
    take_with_info: FnRmwTakeWithInfo,
    /// DDS event API (Phase 36 DDS events). Optional — if any symbol is
    /// missing the rmw event hooks pass through with no dispatch.
    publisher_event_init: Option<FnRmwPublisherEventInit>,
    subscription_event_init: Option<FnRmwSubscriptionEventInit>,
    take_event: Option<FnRmwTakeEvent>,
}

struct Runtime {
    originals: Originals,
    /// Compiled-in plugins. Empty if no plugins activated (inert mode).
    plugins: Vec<Box<dyn InterceptionPlugin>>,
}

/// Lazily initialized on first hook invocation.
static RUNTIME: OnceLock<Option<Runtime>> = OnceLock::new();

/// `dlsym` of `name` in `source`, taking it from `RTLD_NEXT` first when
/// `source` is a library handle.
///
/// In a Python process rcl is loaded with `RTLD_LOCAL`, so the originals come
/// from its handle (`try_resolve_originals`, strategy 2). A preload listed
/// after this one (the E2E library, `src/play_launch_e2e`) is still in the
/// global scope and defines some of the same hooks; taking those from rcl's
/// handle would skip it, so each symbol is looked up in the chain first and
/// in the handle only where the chain has none. Found by the E2E test: a
/// Python node under both preloads published no companion frame.
unsafe fn next_first(source: *mut c_void, name: *const c_char) -> *mut c_void {
    if source != libc::RTLD_NEXT {
        let p = unsafe { libc::dlsym(libc::RTLD_NEXT, name) };
        if !p.is_null() {
            return p;
        }
    }
    unsafe { libc::dlsym(source, name) }
}

/// Resolve all 4 rcl symbols from `source`, returning `None` if any are
/// missing.
///
/// # Safety
///
/// `source` must be a valid handle for `dlsym` (`RTLD_NEXT` or a dlopen'd
/// handle).
unsafe fn resolve_from(source: *mut c_void) -> Option<Originals> {
    let publisher_init = unsafe { next_first(source, c"rcl_publisher_init".as_ptr()) };
    let publish = unsafe { next_first(source, c"rcl_publish".as_ptr()) };
    let subscription_init = unsafe { next_first(source, c"rcl_subscription_init".as_ptr()) };
    let take = unsafe { next_first(source, c"rcl_take".as_ptr()) };

    if publisher_init.is_null()
        || publish.is_null()
        || subscription_init.is_null()
        || take.is_null()
    {
        return None;
    }

    // Optional node accessors — may be missing in non-ROS processes
    // (in that case topic-name expansion silently skips).
    let node_get_name = unsafe { next_first(source, c"rcl_node_get_name".as_ptr()) };
    let node_get_namespace = unsafe { next_first(source, c"rcl_node_get_namespace".as_ptr()) };
    let node_get_name = if node_get_name.is_null() {
        None
    } else {
        Some(unsafe { std::mem::transmute::<*mut c_void, FnRclNodeGetName>(node_get_name) })
    };
    let node_get_namespace = if node_get_namespace.is_null() {
        None
    } else {
        Some(unsafe {
            std::mem::transmute::<*mut c_void, FnRclNodeGetNamespace>(node_get_namespace)
        })
    };

    // Optional rcl/rcutils helpers for full `{node}` / `{ns}` /
    // `{namespace}` topic substitution. All five must be resolved
    // together; otherwise we fall back to the hand-rolled expansion.
    let expand = unsafe { next_first(source, c"rcl_expand_topic_name".as_ptr()) };
    let default_subs =
        unsafe { next_first(source, c"rcl_get_default_topic_name_substitutions".as_ptr()) };
    let alloc = unsafe { next_first(source, c"rcutils_get_default_allocator".as_ptr()) };
    let map_init = unsafe { next_first(source, c"rcutils_string_map_init".as_ptr()) };
    let map_fini = unsafe { next_first(source, c"rcutils_string_map_fini".as_ptr()) };
    let (
        expand_topic_name,
        get_default_topic_name_substitutions,
        get_default_allocator,
        string_map_init,
        string_map_fini,
    ) = if expand.is_null()
        || default_subs.is_null()
        || alloc.is_null()
        || map_init.is_null()
        || map_fini.is_null()
    {
        (None, None, None, None, None)
    } else {
        unsafe {
            (
                Some(std::mem::transmute::<*mut c_void, FnRclExpandTopicName>(
                    expand,
                )),
                Some(std::mem::transmute::<
                    *mut c_void,
                    FnRclGetDefaultTopicNameSubstitutions,
                >(default_subs)),
                Some(std::mem::transmute::<
                    *mut c_void,
                    FnRcutilsGetDefaultAllocator,
                >(alloc)),
                Some(std::mem::transmute::<*mut c_void, FnRcutilsStringMapInit>(
                    map_init,
                )),
                Some(std::mem::transmute::<*mut c_void, FnRcutilsStringMapFini>(
                    map_fini,
                )),
            )
        }
    };

    // Optional remap support. One symbol, resolved on its own: it is the
    // whole of what rcl does to a topic name, so nothing else needs to be
    // present for it to be correct.
    let resolve = unsafe { next_first(source, c"rcl_node_resolve_name".as_ptr()) };
    let node_resolve_name = if resolve.is_null() || alloc.is_null() {
        None
    } else {
        Some(unsafe { std::mem::transmute::<*mut c_void, FnRclNodeResolveName>(resolve) })
    };

    // `dlsym` on a library handle searches its dependencies too, so the rmw
    // and rcutils symbols resolve from rcl's handle as well as RTLD_NEXT.
    let sym = |name: &CStr| {
        let p = unsafe { next_first(source, name.as_ptr()) };
        (!p.is_null()).then_some(p)
    };
    let publish_serialized = sym(c"rcl_publish_serialized_message")
        .map(|p| unsafe { std::mem::transmute::<*mut c_void, ffi_ext::FnRclPublishSerialized>(p) });
    let publish_loaned = sym(c"rcl_publish_loaned_message")
        .map(|p| unsafe { std::mem::transmute::<*mut c_void, ffi_ext::FnRclPublishLoaned>(p) });
    let take_serialized = sym(c"rcl_take_serialized_message")
        .map(|p| unsafe { std::mem::transmute::<*mut c_void, ffi_ext::FnRclTakeSerialized>(p) });
    let take_loaned = sym(c"rcl_take_loaned_message")
        .map(|p| unsafe { std::mem::transmute::<*mut c_void, ffi_ext::FnRclTakeLoaned>(p) });
    let (rmw_serialize, uint8_array_init, uint8_array_fini, sample_allocator) = match (
        sym(c"rmw_serialize"),
        sym(c"rcutils_uint8_array_init"),
        sym(c"rcutils_uint8_array_fini"),
    ) {
        (Some(ser), Some(init), Some(fini)) if !alloc.is_null() => unsafe {
            (
                Some(std::mem::transmute::<*mut c_void, ffi_ext::FnRmwSerialize>(
                    ser,
                )),
                Some(std::mem::transmute::<
                    *mut c_void,
                    ffi_ext::FnRcutilsUint8ArrayInit,
                >(init)),
                Some(std::mem::transmute::<
                    *mut c_void,
                    ffi_ext::FnRcutilsUint8ArrayFini,
                >(fini)),
                Some(std::mem::transmute::<
                    *mut c_void,
                    FnRcutilsGetDefaultAllocator,
                >(alloc)),
            )
        },
        _ => (None, None, None, None),
    };

    let publisher_get_actual_qos = sym(c"rcl_publisher_get_actual_qos").map(|p| unsafe {
        std::mem::transmute::<*mut c_void, ffi_ext::FnRclPublisherGetActualQos>(p)
    });
    let subscription_get_actual_qos = sym(c"rcl_subscription_get_actual_qos").map(|p| unsafe {
        std::mem::transmute::<*mut c_void, ffi_ext::FnRclSubscriptionGetActualQos>(p)
    });

    macro_rules! opt {
        ($name:literal, $ty:ty) => {
            sym($name).map(|p| unsafe { std::mem::transmute::<*mut c_void, $ty>(p) })
        };
    }
    let client_init = opt!(c"rcl_client_init", ffi_ext::FnRclCallEndpointInit);
    let service_init = opt!(c"rcl_service_init", ffi_ext::FnRclCallEndpointInit);
    let client_get_service_name =
        opt!(c"rcl_client_get_service_name", ffi_ext::FnRclGetServiceName);
    let service_get_service_name = opt!(
        c"rcl_service_get_service_name",
        ffi_ext::FnRclGetServiceName
    );
    let send_request = opt!(c"rcl_send_request", ffi_ext::FnRclSendRequest);
    let take_request = opt!(c"rcl_take_request", ffi_ext::FnRclTakeIdOnly);
    let take_request_with_info = opt!(c"rcl_take_request_with_info", ffi_ext::FnRclTakeWithInfo);
    let send_response = opt!(c"rcl_send_response", ffi_ext::FnRclSendResponse);
    let take_response = opt!(c"rcl_take_response", ffi_ext::FnRclTakeIdOnly);
    let take_response_with_info = opt!(c"rcl_take_response_with_info", ffi_ext::FnRclTakeWithInfo);

    Some(Originals {
        publisher_get_rmw_handle: opt!(
            c"rcl_publisher_get_rmw_handle",
            ffi_ext::FnRclPublisherGetRmwHandle
        ),
        get_gid_for_publisher: opt!(
            c"rmw_get_gid_for_publisher",
            ffi_ext::FnRmwGetGidForPublisher
        ),
        get_implementation_identifier: opt!(
            c"rmw_get_implementation_identifier",
            ffi_ext::FnRmwGetImplementationIdentifier
        ),
        subscription_is_cft_enabled: opt!(
            c"rcl_subscription_is_cft_enabled",
            ffi_ext::FnRclSubscriptionIsCftEnabled
        ),
        wait: opt!(c"rcl_wait", ffi_ext::FnRclWait),
        timer_call: opt!(c"rcl_timer_call", ffi_ext::FnRclTimerCall),
        timer_call_with_info: opt!(c"rcl_timer_call_with_info", ffi_ext::FnRclTimerCallWithInfo),
        timer_until_next_call: opt!(
            c"rcl_timer_get_time_until_next_call",
            ffi_ext::FnRclTimerUntilNextCall
        ),
        guard_condition_init: opt!(c"rcl_guard_condition_init", intra::GcInit),
        trigger_guard_condition: opt!(c"rcl_trigger_guard_condition", intra::Trigger),
        client_init,
        service_init,
        client_get_service_name,
        service_get_service_name,
        send_request,
        take_request,
        take_request_with_info,
        send_response,
        take_response,
        take_response_with_info,
        publisher_init: unsafe {
            std::mem::transmute::<*mut c_void, FnRclPublisherInit>(publisher_init)
        },
        publish: unsafe { std::mem::transmute::<*mut c_void, FnRclPublish>(publish) },
        subscription_init: unsafe {
            std::mem::transmute::<*mut c_void, FnRclSubscriptionInit>(subscription_init)
        },
        take: unsafe { std::mem::transmute::<*mut c_void, FnRclTake>(take) },
        node_get_name,
        node_get_namespace,
        expand_topic_name,
        get_default_topic_name_substitutions,
        get_default_allocator,
        string_map_init,
        string_map_fini,
        node_resolve_name,
        publish_serialized,
        publish_loaned,
        take_serialized,
        take_loaned,
        rmw_serialize,
        uint8_array_init,
        uint8_array_fini,
        sample_allocator,
        publisher_get_actual_qos,
        subscription_get_actual_qos,
        rmw: None, // resolved separately in try_resolve_originals
    })
}

/// Expand a topic name to its fully-qualified form.
///
/// Resolution strategy (in order):
///
/// 1. Already absolute (`/...`) — return unchanged. No FFI needed.
/// 2. **rcl path** — if all five rcl/rcutils helpers are resolved
///    (`rcl_expand_topic_name`, `rcl_get_default_topic_name_substitutions`,
///    `rcutils_get_default_allocator`, `rcutils_string_map_init/fini`)
///    and `node_get_name` / `node_get_namespace` are available, build a
///    substitution map and call `rcl_expand_topic_name`. This covers
///    `{node}`, `{ns}`, `{namespace}` plus any user substitutions
///    registered with rcl. The advantage over the hand-rolled path is
///    that it stays in lockstep with rcl's actual resolution rules.
/// 3. **Hand-rolled fallback** — simple case coverage:
///    - `~` prefix → `<node_ns>/<node_name>`
///    - relative → prepend `<node_ns>/`.
///
/// On any rcl-path error (allocation failure, validation error, unknown
/// substitution) we fall through to the hand-rolled fallback so a
/// malformed name doesn't kill the interceptor — the caller's own
/// `rcl_publisher_init` will surface the same validation error.
/// Record the node's real FQN once per process+node (issue #0017).
///
/// Reads the same two rcl accessors `expand_topic_name` already uses. Kept
/// separate from that function because it must run for ABSOLUTE topic names
/// too, and `expand_topic_name` returns early on those — a node that only ever
/// publishes absolute topics would otherwise never be reported.
fn record_node_identity(originals: &Originals, node: *const rcl_node_t) {
    let (Some(get_name), Some(get_ns)) = (originals.node_get_name, originals.node_get_namespace)
    else {
        return;
    };
    if node.is_null() {
        return;
    }
    let name_ptr = unsafe { get_name(node) };
    let ns_ptr = unsafe { get_ns(node) };
    if name_ptr.is_null() || ns_ptr.is_null() {
        return;
    }
    let name = unsafe { CStr::from_ptr(name_ptr) }.to_string_lossy();
    let ns = unsafe { CStr::from_ptr(ns_ptr) }.to_string_lossy();
    node_identity::observe(name.as_ref(), ns.as_ref());
}

/// Record the endpoint this init call created, for `verify_graph.py` and
/// `play_launch contract capture`.
///
/// Ungated on plugins, for the same reason [`record_node_identity`] is: the
/// endpoint sink is its own opt-in, and a run with no plugins still wants the
/// graph it can only learn here. The topic is expanded to the canonical FQN
/// (remap rules applied) so it names the same string `ros2 topic list` does.
///
/// Issue #0047: `type_support` is resolved here too. It is in scope at both
/// init hooks and used to be dropped on the floor, which left the message type
/// reaching disk only through the traffic-keyed summaries — so an endpoint that
/// was created and never exercised could not be described at all. An
/// unresolvable type is recorded as an EMPTY field, never a missing one.
///
/// # Safety
///
/// `type_support` must be null or a valid `rosidl_message_type_support_t` —
/// i.e. exactly what the caller passed to the real `rcl_*_init`.
unsafe fn record_endpoint(
    originals: &Originals,
    node: *const rcl_node_t,
    type_support: *const rosidl_message_type_support_t,
    topic_name: *const c_char,
    direction: &str,
) {
    if topic_name.is_null() {
        return;
    }
    let Some(fqn) = node_fqn(originals, node) else {
        return;
    };
    let raw = unsafe { CStr::from_ptr(topic_name) }.to_string_lossy();
    let topic = expand_topic_name(originals, node, raw.as_ref());
    let msg_type = if type_support.is_null() {
        None
    } else {
        unsafe { introspection::find_type_identity(type_support) }
    };
    endpoints::observe(&fqn, direction, &topic, msg_type.as_deref().unwrap_or(""));
}

/// The identity of an rcl publisher or subscription: its `impl` pointer,
/// not the address of the handle struct.
///
/// `rcl_publisher_t` and `rcl_subscription_t` are one pointer to the
/// endpoint's state, and C code may copy them by value. rcl's own rosout
/// support does: it initializes the publisher in a stack variable and copies
/// it into a hash map, so every `/rosout` publish arrives with a handle
/// address no init call ever saw, and keying on that address lost all of
/// them. The `impl` pointer is the same in every copy. 0 for a null handle.
fn rcl_id<T>(handle: *const T) -> usize {
    if handle.is_null() {
        return 0;
    }
    // SAFETY: both handle types are `#[repr(C)] struct { impl *; }`.
    unsafe { *(handle as *const usize) }
}

/// The node's fully-qualified name, `None` when rcl cannot say.
fn node_fqn(originals: &Originals, node: *const rcl_node_t) -> Option<String> {
    let (get_name, get_ns) = (originals.node_get_name?, originals.node_get_namespace?);
    if node.is_null() {
        return None;
    }
    let name_ptr = unsafe { get_name(node) };
    let ns_ptr = unsafe { get_ns(node) };
    if name_ptr.is_null() || ns_ptr.is_null() {
        return None;
    }
    let name = unsafe { CStr::from_ptr(name_ptr) }.to_string_lossy();
    let ns = unsafe { CStr::from_ptr(ns_ptr) }.to_string_lossy();
    Some(format!("{}/{}", ns.trim_end_matches('/'), name))
}

/// Tell the plugins which node created `handle`. Called before the init
/// dispatch so the consumer knows the owner when the init event arrives.
fn dispatch_owner(rt: &Runtime, node: *const rcl_node_t, handle: usize) {
    if let Some(fqn) = node_fqn(&rt.originals, node) {
        let node_hash = registry::fnv1a(fqn.as_bytes());
        plugin_dispatch::dispatch_endpoint_owner(&rt.plugins, handle, &fqn, node_hash);
    }
}

/// Note a waitable handle (subscription, client, service) for its node's
/// first spin (`spin`).
fn note_waitable(rt: &Runtime, node: *const rcl_node_t, handle: usize) {
    if let Some(fqn) = node_fqn(&rt.originals, node) {
        spin::handle_created(registry::fnv1a(fqn.as_bytes()), handle);
    }
}

/// Serialize one message to learn its size on the wire, through the same
/// `rmw_serialize` rosbag2 uses, so the answer holds for any middleware.
/// Returns 0 (not measured) when the functions are missing or it fails.
///
/// Called only on sampled messages (see `registry::size_sample_interval_ns`);
/// the buffer is allocated and freed per sample, so a large message is not
/// kept resident between samples.
///
/// # Safety
///
/// `ros_message` must be a valid message of the type `type_support` describes.
unsafe fn sample_payload_bytes(
    originals: &Originals,
    ros_message: *const c_void,
    type_support: usize,
) -> u32 {
    let (Some(serialize), Some(init), Some(fini), Some(get_allocator)) = (
        originals.rmw_serialize,
        originals.uint8_array_init,
        originals.uint8_array_fini,
        originals.sample_allocator,
    ) else {
        return 0;
    };
    if ros_message.is_null() {
        return 0;
    }
    let allocator = unsafe { get_allocator() };
    let mut buf: ffi_ext::rcutils_uint8_array_t = unsafe { std::mem::zeroed() };
    if unsafe { init(&mut buf, 0, &allocator) } != 0 {
        return 0;
    }
    let ret = unsafe {
        serialize(
            ros_message,
            type_support as *const rosidl_message_type_support_t,
            &mut buf,
        )
    };
    let len = if ret == 0 { buf.buffer_length } else { 0 };
    unsafe { fini(&mut buf) };
    u32::try_from(len).unwrap_or(u32::MAX)
}

/// Read `header.stamp` at `offset` within `ros_message`.
///
/// # Safety
///
/// `offset` must come from introspection of this message's type.
unsafe fn read_stamp(ros_message: *const c_void, offset: Option<usize>) -> Option<Stamp> {
    let offset = offset?;
    if ros_message.is_null() {
        return None;
    }
    let stamp = unsafe { &*((ros_message as *const u8).add(offset) as *const BuiltinTime) };
    Some(Stamp {
        sec: stamp.sec,
        nanosec: stamp.nanosec,
    })
}

/// The identity of a publish on a type without a stamp (#329): the
/// writer's GID and this publish's number, counted here. `None` for a
/// stamped type, whose stamp names the sample.
fn publish_tag(publisher: usize, entry: &registry::MsgEntry) -> Option<sample::SampleTag> {
    if entry.stamp_offset.is_some() {
        return None;
    }
    Some(match registry::claim_publish_seq(publisher) {
        Some((gid32, seq)) => sample::SampleTag {
            status: sample::Status::Identified,
            gid32,
            seq: seq as u32,
        },
        None => sample::SampleTag::without(sample::Status::NoSequence),
    })
}

/// After a publish whose call failed (`ret != 0`): the middleware wrote
/// nothing, so the number claimed for it is given back and the id sent for
/// it withdrawn (`play_launch` reads a withdrawn publish as no publish).
fn publish_returned(
    rt: &Runtime,
    publisher: usize,
    sent: Option<(u64, sample::SampleTag)>,
    ret: rcl_ret_t,
) {
    if ret == 0 {
        return;
    }
    if let Some((topic_hash, tag)) = sent
        && tag.status == sample::Status::Identified
    {
        let in_order = registry::withdraw_publish_seq(publisher, tag.seq);
        plugin_dispatch::dispatch_publish(
            &rt.plugins,
            publisher,
            topic_hash,
            None,
            0,
            Some(sample::SampleTag {
                status: if in_order {
                    sample::Status::Withdrawn
                } else {
                    sample::Status::Unordered
                },
                ..tag
            }),
        );
    }
}

/// Dispatch one published TYPED message (`rcl_publish` and the loaned path).
/// Returns the topic and the sample identity it sent, for
/// [`publish_returned`].
///
/// # Safety
///
/// `ros_message` must be the message being published on `publisher`.
unsafe fn on_typed_publish(
    rt: &Runtime,
    publisher: usize,
    ros_message: *const c_void,
) -> Option<(u64, sample::SampleTag)> {
    if let Some(layout) = tf::lookup_transition(publisher) {
        let (start, goal) = unsafe { tf::transition_states(&layout, ros_message) };
        for p in &rt.plugins {
            p.on_lifecycle_transition(publisher, start, goal);
        }
    }
    if let Some((layout, is_static)) = tf::lookup(publisher) {
        let samples = unsafe { tf::samples(&layout, ros_message) };
        for p in &rt.plugins {
            p.on_tf(publisher, is_static, &samples);
        }
    }
    if let Some(entry) = registry::lookup_publisher(publisher, monotonic_ns()) {
        let stamp = unsafe { read_stamp(ros_message, entry.stamp_offset) };
        if !ros_message.is_null() {
            fields::for_each(publisher, |layout| {
                if let Some((kind, bits)) =
                    unsafe { fields::read(layout, ros_message as *const u8) }
                {
                    for p in &rt.plugins {
                        p.on_field(publisher, entry.topic_hash, layout.index, kind, bits, stamp);
                    }
                }
            });
        }
        let bytes = entry
            .sample_with
            .map(|ts| unsafe { sample_payload_bytes(&rt.originals, ros_message, ts) })
            .unwrap_or(0);
        let tag = publish_tag(publisher, &entry);
        plugin_dispatch::dispatch_publish(
            &rt.plugins,
            publisher,
            entry.topic_hash,
            stamp,
            bytes,
            tag,
        );
        return tag.map(|t| (entry.topic_hash, t));
    }
    None
}

/// Take-side counterpart of [`on_typed_publish`]; call only after a take
/// that returned a message.
///
/// # Safety
///
/// `ros_message` must be the message just taken from `subscription`.
unsafe fn on_typed_take(
    rt: &Runtime,
    subscription: *const rcl_subscription_t,
    ros_message: *const c_void,
    message_info: *const rmw_message_info_t,
) {
    let id = rcl_id(subscription);
    if let Some(entry) = registry::lookup_subscription(id, monotonic_ns()) {
        let stamp = unsafe { read_stamp(ros_message, entry.stamp_offset) };
        let bytes = entry
            .sample_with
            .map(|ts| unsafe { sample_payload_bytes(&rt.originals, ros_message, ts) })
            .unwrap_or(0);
        let tag = unsafe { take_tag(rt, subscription, &entry, message_info) };
        plugin_dispatch::dispatch_take(&rt.plugins, id, entry.topic_hash, stamp, bytes, tag);
    }
}

/// The identity of a sample taken on a type without a stamp (#329), read
/// from the message info the take filled. `None` for a stamped type.
///
/// # Safety
///
/// `subscription` is the subscription just taken from, `message_info` null
/// or what that take filled.
unsafe fn take_tag(
    rt: &Runtime,
    subscription: *const rcl_subscription_t,
    entry: &registry::MsgEntry,
    message_info: *const rmw_message_info_t,
) -> Option<sample::SampleTag> {
    if entry.stamp_offset.is_some() {
        return None;
    }
    let filtered = rt
        .originals
        .subscription_is_cft_enabled
        .is_some_and(|f| unsafe { f(subscription) });
    Some(unsafe { sample::of_take(message_info, filtered) })
}

/// The 32-bit hash of a new publisher's writer GID (#329), where its
/// middleware numbers its writes (`sample::fills_sequence`); `None` where
/// it does not, or a symbol is missing, so its samples stay unidentified.
///
/// # Safety
///
/// `publisher` was just initialized successfully.
unsafe fn writer_gid32(originals: &Originals, publisher: *const rcl_publisher_t) -> Option<u32> {
    static FILLS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    let fills = *FILLS.get_or_init(|| {
        originals
            .get_implementation_identifier
            .and_then(|f| unsafe { sample::identifier(f()) })
            .is_some_and(|id| sample::fills_sequence(&id))
    });
    if !fills {
        return None;
    }
    let rmw = unsafe { (originals.publisher_get_rmw_handle?)(publisher) };
    if rmw.is_null() {
        return None;
    }
    // `rmw_gid_t` is a pointer and 24 bytes of data on Humble, 16 on Jazzy
    // (#132): room for either.
    let mut gid = [0u64; 8];
    let ret = unsafe { (originals.get_gid_for_publisher?)(rmw, gid.as_mut_ptr() as *mut c_void) };
    if ret != 0 {
        return None;
    }
    let bytes = unsafe { std::slice::from_raw_parts((gid.as_ptr() as *const u8).add(8), 16) };
    Some(sample::gid32(bytes))
}

/// Size of a serialized message, every message: it is already in hand.
fn serialized_len(msg: *const ffi_ext::rcutils_uint8_array_t) -> u32 {
    if msg.is_null() {
        return 0;
    }
    u32::try_from(unsafe { (*msg).buffer_length }).unwrap_or(u32::MAX)
}

fn expand_topic_name(originals: &Originals, node: *const rcl_node_t, topic: &str) -> String {
    // Strategy 1: ask rcl. This is the only strategy that applies remap rules,
    // and it is tried for an ALREADY-ABSOLUTE name too -- `-r /a:=/b` is a
    // legal rule, so returning early on a leading `/` would skip it.
    if let Some(resolved) = try_rcl_resolve(originals, node, topic) {
        return resolved;
    }
    if topic.starts_with('/') {
        return topic.to_string();
    }
    let (Some(get_name), Some(get_ns)) = (originals.node_get_name, originals.node_get_namespace)
    else {
        return topic.to_string();
    };
    if node.is_null() {
        return topic.to_string();
    }
    let name_ptr = unsafe { get_name(node) };
    let ns_ptr = unsafe { get_ns(node) };
    if name_ptr.is_null() || ns_ptr.is_null() {
        return topic.to_string();
    }
    let name = unsafe { CStr::from_ptr(name_ptr) }.to_string_lossy();
    let ns = unsafe { CStr::from_ptr(ns_ptr) }.to_string_lossy();

    // Strategy 2: full rcl expansion, no remapping. Reached only when
    // `rcl_node_resolve_name` is absent, which no ROS 2 release in support
    // is; a name that reaches here and had a remap rule is wrong.
    if let Some(expanded) = try_rcl_expand(originals, topic, name.as_ref(), ns.as_ref()) {
        return expanded;
    }

    // Strategy 3: hand-rolled fallback for the common cases.
    if let Some(rest) = topic.strip_prefix('~').and_then(|r| r.strip_prefix('/')) {
        let ns = ns.trim_end_matches('/');
        return if ns.is_empty() {
            format!("/{name}/{rest}")
        } else {
            format!("{ns}/{name}/{rest}")
        };
    }
    if topic == "~" {
        let ns = ns.trim_end_matches('/');
        return if ns.is_empty() {
            format!("/{name}")
        } else {
            format!("{ns}/{name}")
        };
    }

    let ns = ns.trim_end_matches('/');
    if ns.is_empty() {
        format!("/{topic}")
    } else {
        format!("{ns}/{topic}")
    }
}

/// Resolve a topic name exactly the way `rcl_publisher_init` does: expand
/// `~`, the namespace and the `{node}`/`{ns}` substitutions, then apply the
/// node's local and global remap rules.
///
/// Returns `None` when rcl is absent or the call fails, and the caller falls
/// back to the hand-rolled expansion — which does NOT remap, so a fallback is
/// a silently wrong name and the reason this function exists.
///
/// It replaces an expand-then-remap pair that never ran: its remap half needed
/// `rcl_get_global_arguments`, a symbol rcl does not export (it appears in
/// `rcl/remap.h` only inside a doc comment), so the whole group resolved to
/// `None` on every installation. Measured on Autoware 1.5.0: the interceptor
/// recorded `/control/control_evaluator/input/odometry` where the running node
/// was subscribed to `/localization/kinematic_state`. Every plugin keyed by
/// topic -- frontier, stats, the Chrome trace, `play_launch measure` -- was
/// therefore naming remapped topics wrongly, and nothing said so.
fn try_rcl_resolve(originals: &Originals, node: *const rcl_node_t, topic: &str) -> Option<String> {
    let resolve = originals.node_resolve_name?;
    let get_alloc = originals.get_default_allocator?;
    if node.is_null() {
        return None;
    }
    let topic_c = std::ffi::CString::new(topic).ok()?;

    // SAFETY: both pointers are dlsym'd rcl/rcutils symbols. The node pointer
    // is the one the application passed to `rcl_publisher_init`, so it is a
    // valid initialised `rcl_node_t`; the allocator is a default
    // `rcutils_allocator_t` (no state). `only_expand = false` is what asks for
    // the remap rules; `is_service = false` because these are topics.
    unsafe {
        let allocator = get_alloc();
        let mut out_ptr: *mut c_char = std::ptr::null_mut();
        let ret = resolve(
            node,
            topic_c.as_ptr(),
            allocator,
            false,
            false,
            &mut out_ptr,
        );
        if ret != 0 || out_ptr.is_null() {
            return None;
        }
        let resolved = CStr::from_ptr(out_ptr).to_string_lossy().into_owned();
        if let Some(dealloc) = allocator.deallocate {
            dealloc(out_ptr as *mut std::ffi::c_void, allocator.state);
        }
        Some(resolved)
    }
}

/// Call `rcl_expand_topic_name` if all the helper symbols are resolved.
/// Returns `Some(fqn)` on success, `None` on any error (caller falls
/// back to the hand-rolled path).
fn try_rcl_expand(
    originals: &Originals,
    topic: &str,
    node_name: &str,
    node_ns: &str,
) -> Option<String> {
    let expand = originals.expand_topic_name?;
    let default_subs = originals.get_default_topic_name_substitutions?;
    let get_alloc = originals.get_default_allocator?;
    let map_init = originals.string_map_init?;
    let map_fini = originals.string_map_fini?;

    let topic_c = std::ffi::CString::new(topic).ok()?;
    let name_c = std::ffi::CString::new(node_name).ok()?;
    let ns_c = std::ffi::CString::new(node_ns).ok()?;

    // SAFETY: All five functions are dlsym'd rcl/rcutils symbols. The
    // allocator and string_map values are zero/default-initialized
    // before use; fini is called unconditionally in the cleanup path.
    let result = unsafe {
        let allocator = get_alloc();
        let mut map = crate::rcutils_string_map_t {
            impl_: std::ptr::null_mut(),
        };
        if map_init(&mut map, 0, allocator) != 0 {
            return None;
        }
        let default_ret = default_subs(&mut map);
        let out = if default_ret == 0 {
            let mut out_ptr: *mut c_char = std::ptr::null_mut();
            let ret = expand(
                topic_c.as_ptr(),
                name_c.as_ptr(),
                ns_c.as_ptr(),
                &map,
                allocator,
                &mut out_ptr,
            );
            if ret == 0 && !out_ptr.is_null() {
                let expanded = CStr::from_ptr(out_ptr).to_string_lossy().into_owned();
                if let Some(dealloc) = allocator.deallocate {
                    dealloc(out_ptr as *mut std::ffi::c_void, allocator.state);
                }
                Some(expanded)
            } else {
                None
            }
        } else {
            None
        };
        let _ = map_fini(&mut map);
        out
    };
    result
}

/// Try to resolve original rcl function pointers.
///
/// 1. `dlopen("librcl.so", RTLD_NOLOAD)`, with each symbol taken from the
///    preload chain first ([`next_first`]) and from librcl's own table
///    otherwise. That handle exists in C++ nodes (librcl in the global
///    scope) and in Python nodes, where `_rclpy_pybind11.so` loads librcl
///    `RTLD_LOCAL` and `RTLD_NEXT` alone cannot see it. `RTLD_NOLOAD` finds
///    the already-loaded library without loading a copy.
/// 2. `RTLD_NEXT` alone, when librcl is not loaded yet.
///
/// The handle comes FIRST because a library later in the preload chain may
/// define some rcl symbols and not others: the E2E library defines the four
/// that [`resolve_from`] requires (it hooks publish and take), so in a
/// Python node `RTLD_NEXT` used to "succeed" with them and leave every
/// symbol only librcl has (`rcl_service_init`, the client calls) unresolved,
/// and rclpy failed at `create_service` with "error not set".
///
/// rmw symbols are resolved separately. They may be missing in
/// non-ROS processes or when LD_PRELOAD'd into Python rclpy before the
/// rmw layer loads — in those cases `Originals.rmw` is `None` and the
/// rmw hooks pass through with zero dispatch.
fn try_resolve_originals() -> Option<Originals> {
    let handle = unsafe { libc::dlopen(c"librcl.so".as_ptr(), libc::RTLD_NOW | libc::RTLD_NOLOAD) };
    // Don't dlclose — the symbols must stay valid for the process lifetime.
    let mut originals = if handle.is_null() {
        None
    } else {
        unsafe { resolve_from(handle) }
    };
    if originals.is_none() {
        originals = unsafe { resolve_from(libc::RTLD_NEXT) };
    }

    let mut originals = originals?;
    originals.rmw = try_resolve_rmw_originals();
    Some(originals)
}

/// Try to resolve the rmw symbols. Returns `None` if any rmw symbol is
/// missing — the rmw hooks then degrade to pass-through.
///
/// `librmw_implementation.so` is a thin forwarder that the active RMW
/// (e.g. `rmw_fastrtps_cpp`) is loaded behind. The symbols
/// `rmw_create_publisher`, `rmw_publish`, etc. live in
/// `librmw_implementation.so` regardless of the active RMW backend, so
/// dlsym there gives the correct function pointers.
fn try_resolve_rmw_originals() -> Option<RmwOriginals> {
    // Strategy 1: RTLD_NEXT.
    if let Some(rmw) = unsafe { resolve_rmw_from(libc::RTLD_NEXT) } {
        return Some(rmw);
    }
    // Strategy 2: dlopen RTLD_NOLOAD.
    let handle = unsafe {
        libc::dlopen(
            c"librmw_implementation.so".as_ptr(),
            libc::RTLD_NOW | libc::RTLD_NOLOAD,
        )
    };
    if handle.is_null() {
        return None;
    }
    unsafe { resolve_rmw_from(handle) }
}

/// Resolve all rmw symbols from `source`.
///
/// # Safety
///
/// `source` must be a valid handle for `dlsym` (`RTLD_NEXT` or a
/// dlopen'd handle).
unsafe fn resolve_rmw_from(source: *mut c_void) -> Option<RmwOriginals> {
    let create_publisher = unsafe { next_first(source, c"rmw_create_publisher".as_ptr()) };
    let create_subscription = unsafe { next_first(source, c"rmw_create_subscription".as_ptr()) };
    let publish = unsafe { next_first(source, c"rmw_publish".as_ptr()) };
    let take_with_info = unsafe { next_first(source, c"rmw_take_with_info".as_ptr()) };

    if create_publisher.is_null()
        || create_subscription.is_null()
        || publish.is_null()
        || take_with_info.is_null()
    {
        return None;
    }

    // Optional DDS event symbols — may not be present in older RMW
    // implementations. Hooks degrade to pass-through when missing.
    let publisher_event_init = unsafe { next_first(source, c"rmw_publisher_event_init".as_ptr()) };
    let subscription_event_init =
        unsafe { next_first(source, c"rmw_subscription_event_init".as_ptr()) };
    let take_event = unsafe { next_first(source, c"rmw_take_event".as_ptr()) };

    let publisher_event_init = if publisher_event_init.is_null() {
        None
    } else {
        Some(unsafe {
            std::mem::transmute::<*mut c_void, FnRmwPublisherEventInit>(publisher_event_init)
        })
    };
    let subscription_event_init = if subscription_event_init.is_null() {
        None
    } else {
        Some(unsafe {
            std::mem::transmute::<*mut c_void, FnRmwSubscriptionEventInit>(subscription_event_init)
        })
    };
    let take_event = if take_event.is_null() {
        None
    } else {
        Some(unsafe { std::mem::transmute::<*mut c_void, FnRmwTakeEvent>(take_event) })
    };

    Some(RmwOriginals {
        create_publisher: unsafe {
            std::mem::transmute::<*mut c_void, FnRmwCreatePublisher>(create_publisher)
        },
        create_subscription: unsafe {
            std::mem::transmute::<*mut c_void, FnRmwCreateSubscription>(create_subscription)
        },
        publish: unsafe { std::mem::transmute::<*mut c_void, FnRmwPublish>(publish) },
        take_with_info: unsafe {
            std::mem::transmute::<*mut c_void, FnRmwTakeWithInfo>(take_with_info)
        },
        publisher_event_init,
        subscription_event_init,
        take_event,
    })
}

/// Try to open the shared memory ring buffer from `PLAY_LAUNCH_INTERCEPTION_SHM_FD`.
fn try_open_producer() -> Option<Arc<Mutex<Producer<InterceptionEvent>>>> {
    let fd_str = std::env::var("PLAY_LAUNCH_INTERCEPTION_SHM_FD").ok()?;
    let fd: RawFd = fd_str.parse().ok()?;
    let producer = unsafe { Producer::<InterceptionEvent>::from_raw_fd(fd) }.ok()?;
    // Phase 42.0: register the process-exit drop-count report as soon
    // as we know a ring is actually in use.
    drop_counter::install_atexit_report();
    let producer = Arc::new(Mutex::new(producer));
    jobs::enable(&producer);
    locks::enable(&producer);
    spin::enable(&producer);
    intra::enable(&producer);
    Some(producer)
}

/// Build the list of compiled-in plugins, activating each based on env vars.
///
/// If `PLAY_LAUNCH_INTERCEPTION_SHM_FD` is set, both FrontierPlugin and
/// StatsPlugin are activated sharing a single ring buffer. FrontierPlugin
/// also supports standalone socket fallback via `PLAY_LAUNCH_INTERCEPTION_SOCKET`.
fn build_plugins() -> Vec<Box<dyn InterceptionPlugin>> {
    let mut plugins: Vec<Box<dyn InterceptionPlugin>> = Vec::new();

    let producer = try_open_producer();

    // TopicNamesPlugin must run FIRST. It emits `TopicNameDeclared`
    // chunks via the SPSC ring; downstream plugins emit the
    // `PublisherInit` / `SubscriptionInit` events that the RuleEngine
    // uses for graph-deviation-runtime. By emitting names first, the
    // consumer's reassembly is complete by the time the init event is
    // observed and `graph-deviation-runtime` messages can show the
    // real FQN instead of falling back to the hash.
    if let Some(ref prod) = producer {
        plugins.push(Box::new(plugins::topic_names::TopicNamesPlugin::new(
            prod.clone(),
        )));
    }

    // FrontierPlugin: prefers shared memory, falls back to socket
    if let Some(frontier) = plugins::frontier::FrontierPlugin::new(producer.clone()) {
        plugins.push(Box::new(frontier));
    }

    // StatsPlugin: requires shared memory
    if let Some(ref prod) = producer {
        plugins.push(Box::new(plugins::stats::StatsPlugin::new(prod.clone())));
    }

    // QosNegotiationPlugin (Phase 36.2): requires shared memory.
    // Activated alongside stats — both rely on the same producer and
    // consumer pipeline.
    if let Some(ref prod) = producer {
        plugins.push(Box::new(
            plugins::qos_negotiation::QosNegotiationPlugin::new(prod.clone()),
        ));
    }

    // CallsPlugin (phase 95): service clients and servers, requests and
    // responses.
    if let Some(ref prod) = producer {
        plugins.push(Box::new(plugins::calls::CallsPlugin::new(prod.clone())));
    }

    // TfPlugin (big-system-observability §H): TF edges read on publish.
    if let Some(ref prod) = producer {
        plugins.push(Box::new(plugins::tf::TfPlugin::new(prod.clone())));
    }

    // DdsEventsPlugin (Phase 36 DDS events): requires shared memory.
    if let Some(ref prod) = producer {
        plugins.push(Box::new(plugins::dds_events::DdsEventsPlugin::new(
            prod.clone(),
        )));
    }

    plugins
}

/// Get the runtime, initializing lazily on first call.
///
/// Returns `None` if `librcl.so` was not found via either strategy.
#[inline(always)]
/// The originals of the two guard-condition calls `intra` overrides, from
/// the same resolution every rcl hook uses (`next_first`, then rcl's own
/// handle in a Python process).
pub(crate) fn guard_condition_originals() -> (Option<intra::GcInit>, Option<intra::Trigger>) {
    runtime().map_or((None, None), |rt| {
        (
            rt.originals.guard_condition_init,
            rt.originals.trigger_guard_condition,
        )
    })
}

fn runtime() -> Option<&'static Runtime> {
    RUNTIME
        .get_or_init(|| {
            let originals = try_resolve_originals()?;
            let plugins = build_plugins();

            if !plugins.is_empty() {
                eprintln!(
                    "[play_launch_interception] active — {} plugin(s)",
                    plugins.len()
                );
            }

            Some(Runtime { originals, plugins })
        })
        .as_ref()
}

// ---------------------------------------------------------------------------
// Hooks
// ---------------------------------------------------------------------------

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_publisher_init`.
/// All pointer arguments must satisfy the same preconditions as the real
/// `rcl_publisher_init`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_publisher_init(
    publisher: *mut rcl_publisher_t,
    node: *const rcl_node_t,
    type_support: *const rosidl_message_type_support_t,
    topic_name: *const c_char,
    options: *const rcl_publisher_options_t,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return 1;
    };

    // Phase 36.7: blocking enforcement — when the allowlist is loaded
    // and the topic isn't on it, refuse to create the publisher.
    // Returns `RCL_RET_TOPIC_INVALID` (1004) so the caller sees a
    // recognizable error from `rcl_publisher_init`.
    if !topic_name.is_null() {
        let topic = unsafe { CStr::from_ptr(topic_name) }.to_string_lossy();
        let topic_hash = registry::fnv1a(topic.as_bytes());
        if !allowlist::is_allowed(topic_hash) {
            eprintln!(
                "[play_launch_interception] BLOCKED publisher init for '{}' (not in allowlist)",
                topic
            );
            return 1004;
        }
    }

    let ret = unsafe {
        (rt.originals.publisher_init)(publisher, node, type_support, topic_name, options)
    };

    // Issue #0017 — the node's real name, which the model cannot know for a
    // node the launch file did not name. Not gated on plugins: the identity
    // sink is its own opt-in, and a run with no plugins still wants it.
    if ret == 0 {
        record_node_identity(&rt.originals, node);
        unsafe { record_endpoint(&rt.originals, node, type_support, topic_name, "pub") };
    }

    if ret == 0 && !rt.plugins.is_empty() {
        let raw_topic = unsafe { CStr::from_ptr(topic_name) }
            .to_string_lossy()
            .into_owned();
        // Phase 36 polish: expand to FQN so the consumer-side
        // RuleEngine's topic_hash_to_fqn map matches manifest-declared
        // absolute names. Without this, bare names like "chatter" never
        // match `/<ns>/chatter` declarations.
        let topic = expand_topic_name(&rt.originals, node, &raw_topic);
        let stamp_offset = unsafe { introspection::find_stamp_offset(type_support) };
        let type_identity = unsafe { introspection::find_type_identity(type_support) };
        let type_hash = type_identity
            .as_deref()
            .map(|id| registry::fnv1a(id.as_bytes()));

        // Register in the shared registry (used for hot-path lookups).
        registry::register_publisher(
            rcl_id(publisher),
            &topic,
            stamp_offset,
            type_support as usize,
        );
        dispatch_owner(rt, node, rcl_id(publisher));
        if stamp_offset.is_none()
            && let Some(gid32) = unsafe { writer_gid32(&rt.originals, publisher) }
        {
            registry::set_publisher_gid(rcl_id(publisher), gid32);
        }

        let topic_hash = registry::fnv1a(topic.as_bytes());
        if let Some(get) = rt.originals.publisher_get_actual_qos {
            // SAFETY: `publisher` was just initialized successfully.
            let qos = unsafe { get(publisher) };
            if !qos.is_null() {
                plugin_dispatch::dispatch_endpoint_qos(
                    &rt.plugins,
                    rcl_id(publisher),
                    topic_hash,
                    unsafe { &*qos },
                );
            }
        }
        if let Some(id) = type_identity.as_deref() {
            for p in &rt.plugins {
                p.on_type_identity_resolved(topic_hash, id);
            }
            if id == "tf2_msgs/msg/TFMessage"
                && let Some(layout) = unsafe { tf::tf_layout(type_support) }
            {
                tf::register(rcl_id(publisher), layout, topic.ends_with("tf_static"));
            }
            unsafe { fields::register(rcl_id(publisher), &topic, type_support) };
            if id == "lifecycle_msgs/msg/TransitionEvent"
                && let Some(layout) = unsafe { tf::transition_layout(type_support) }
            {
                tf::register_transition(rcl_id(publisher), layout);
            }
        }
        plugin_dispatch::dispatch_publisher_init(
            &rt.plugins,
            rcl_id(publisher),
            &topic,
            topic_hash,
            stamp_offset,
            type_hash,
        );
    }

    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_publish`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_publish(
    publisher: *const rcl_publisher_t,
    ros_message: *const c_void,
    allocation: *mut rmw_publisher_allocation_t,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return 1;
    };

    let sent = if !rt.plugins.is_empty() {
        unsafe { on_typed_publish(rt, rcl_id(publisher), ros_message) }
    } else {
        None
    };

    let ret = unsafe { (rt.originals.publish)(publisher, ros_message, allocation) };
    publish_returned(rt, rcl_id(publisher), sent, ret);
    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_subscription_init`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_subscription_init(
    subscription: *mut rcl_subscription_t,
    node: *const rcl_node_t,
    type_support: *const rosidl_message_type_support_t,
    topic_name: *const c_char,
    options: *const rcl_subscription_options_t,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return 1;
    };

    // Phase 36.7: same blocking enforcement on the subscription side.
    if !topic_name.is_null() {
        let topic = unsafe { CStr::from_ptr(topic_name) }.to_string_lossy();
        let topic_hash = registry::fnv1a(topic.as_bytes());
        if !allowlist::is_allowed(topic_hash) {
            eprintln!(
                "[play_launch_interception] BLOCKED subscription init for '{}' (not in allowlist)",
                topic
            );
            return 1004;
        }
    }

    // An intra-process subscription's guard condition is created after this
    // call, in the same constructor (`intra`, #364).
    intra::rcl_subscription_initializing();
    let ret = unsafe {
        (rt.originals.subscription_init)(subscription, node, type_support, topic_name, options)
    };

    // Issue #0017 — see the same call in `rcl_publisher_init`. A node that
    // only subscribes is reported here.
    if ret == 0 {
        record_node_identity(&rt.originals, node);
        unsafe { record_endpoint(&rt.originals, node, type_support, topic_name, "sub") };
    }

    if ret == 0 && !rt.plugins.is_empty() {
        let raw_topic = unsafe { CStr::from_ptr(topic_name) }
            .to_string_lossy()
            .into_owned();
        let topic = expand_topic_name(&rt.originals, node, &raw_topic);
        let stamp_offset = unsafe { introspection::find_stamp_offset(type_support) };
        let type_identity = unsafe { introspection::find_type_identity(type_support) };
        let type_hash = type_identity
            .as_deref()
            .map(|id| registry::fnv1a(id.as_bytes()));

        // Register in the shared registry.
        registry::register_subscription(
            rcl_id(subscription),
            &topic,
            stamp_offset,
            type_support as usize,
        );
        dispatch_owner(rt, node, rcl_id(subscription));
        note_waitable(rt, node, rcl_id(subscription));

        let topic_hash = registry::fnv1a(topic.as_bytes());
        if let Some(get) = rt.originals.subscription_get_actual_qos {
            // SAFETY: `subscription` was just initialized successfully.
            let qos = unsafe { get(subscription) };
            if !qos.is_null() {
                plugin_dispatch::dispatch_endpoint_qos(
                    &rt.plugins,
                    rcl_id(subscription),
                    topic_hash,
                    unsafe { &*qos },
                );
            }
        }
        if let Some(id) = type_identity.as_deref() {
            for p in &rt.plugins {
                p.on_type_identity_resolved(topic_hash, id);
            }
        }
        plugin_dispatch::dispatch_subscription_init(
            &rt.plugins,
            rcl_id(subscription),
            &topic,
            topic_hash,
            stamp_offset,
            type_hash,
        );
    }

    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_take`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_take(
    subscription: *const rcl_subscription_t,
    ros_message: *mut c_void,
    message_info: *mut rmw_message_info_t,
    allocation: *mut rmw_subscription_allocation_t,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return 1;
    };

    let ret = jobs::before_callback(jobs::Trigger::Message, rcl_id(subscription), || unsafe {
        (rt.originals.take)(subscription, ros_message, message_info, allocation)
    });

    if ret == 0 && !rt.plugins.is_empty() {
        unsafe { on_typed_take(rt, subscription, ros_message, message_info) };
    }

    ret
}

// ---------------------------------------------------------------------------
// Serialized and loaned message paths
// ---------------------------------------------------------------------------
//
// rcl moves a message three ways, and counting only `rcl_publish`/`rcl_take`
// left the other two silent: rclcpp's GenericPublisher/GenericSubscription,
// a `SerializedMessage` callback and rosbag2 use the serialized pair, and
// zero-copy transports use the loaned pair. Each path dispatches the same
// publish/take event as the typed one, so the stats see one stream.

/// `RCL_RET_ERROR`, for a path whose original could not be resolved.
const RCL_RET_ERROR: rcl_ret_t = 1;

/// # Safety
///
/// Called by the dynamic linker as an override for
/// `rcl_publish_serialized_message`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_publish_serialized_message(
    publisher: *const rcl_publisher_t,
    serialized_message: *const ffi_ext::rcutils_uint8_array_t,
    allocation: *mut rmw_publisher_allocation_t,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return RCL_RET_ERROR;
    };
    let Some(original) = rt.originals.publish_serialized else {
        return RCL_RET_ERROR;
    };
    let mut sent = None;
    if !rt.plugins.is_empty()
        // `now_ns` 0 never claims a size sample: this path has the exact size.
        && let Some(entry) = registry::lookup_publisher(rcl_id(publisher), 0)
    {
        // Already serialized: no stamp to read without deserializing. A
        // stamped type published this way stays unidentified, as before;
        // an unstamped one is counted like any publish (#329).
        let tag = publish_tag(rcl_id(publisher), &entry);
        plugin_dispatch::dispatch_publish(
            &rt.plugins,
            rcl_id(publisher),
            entry.topic_hash,
            None,
            serialized_len(serialized_message),
            tag,
        );
        sent = tag.map(|t| (entry.topic_hash, t));
    }
    let ret = unsafe { original(publisher, serialized_message, allocation) };
    publish_returned(rt, rcl_id(publisher), sent, ret);
    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for
/// `rcl_publish_loaned_message`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_publish_loaned_message(
    publisher: *const rcl_publisher_t,
    ros_message: *mut c_void,
    allocation: *mut rmw_publisher_allocation_t,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return RCL_RET_ERROR;
    };
    let Some(original) = rt.originals.publish_loaned else {
        return RCL_RET_ERROR;
    };
    // Before the original: publishing hands the loan back to the
    // middleware, after which the message may no longer be read.
    let sent = if !rt.plugins.is_empty() {
        unsafe { on_typed_publish(rt, rcl_id(publisher), ros_message) }
    } else {
        None
    };
    let ret = unsafe { original(publisher, ros_message, allocation) };
    publish_returned(rt, rcl_id(publisher), sent, ret);
    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for
/// `rcl_take_serialized_message`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_take_serialized_message(
    subscription: *const rcl_subscription_t,
    serialized_message: *mut ffi_ext::rcutils_uint8_array_t,
    message_info: *mut rmw_message_info_t,
    allocation: *mut rmw_subscription_allocation_t,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return RCL_RET_ERROR;
    };
    let Some(original) = rt.originals.take_serialized else {
        return RCL_RET_ERROR;
    };
    let ret = jobs::before_callback(jobs::Trigger::Message, rcl_id(subscription), || unsafe {
        original(subscription, serialized_message, message_info, allocation)
    });
    if ret == 0
        && !rt.plugins.is_empty()
        // `now_ns` 0: see `rcl_publish_serialized_message`.
        && let Some(entry) = registry::lookup_subscription(rcl_id(subscription), 0)
    {
        let tag = unsafe { take_tag(rt, subscription, &entry, message_info) };
        plugin_dispatch::dispatch_take(
            &rt.plugins,
            rcl_id(subscription),
            entry.topic_hash,
            None,
            serialized_len(serialized_message),
            tag,
        );
    }
    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_take_loaned_message`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_take_loaned_message(
    subscription: *const rcl_subscription_t,
    loaned_message: *mut *mut c_void,
    message_info: *mut rmw_message_info_t,
    allocation: *mut rmw_subscription_allocation_t,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return RCL_RET_ERROR;
    };
    let Some(original) = rt.originals.take_loaned else {
        return RCL_RET_ERROR;
    };
    let ret = jobs::before_callback(jobs::Trigger::Message, rcl_id(subscription), || unsafe {
        original(subscription, loaned_message, message_info, allocation)
    });
    if ret == 0 && !rt.plugins.is_empty() && !loaned_message.is_null() {
        let msg = unsafe { *loaned_message };
        unsafe { on_typed_take(rt, subscription, msg, message_info) };
    }
    ret
}

// ---------------------------------------------------------------------------
// RMW-layer hooks (Phase 36.1)
// ---------------------------------------------------------------------------
//
// These wrap rmw_create_publisher / rmw_create_subscription / rmw_publish /
// rmw_take_with_info. Like the rcl hooks they're inert when no plugins are
// active or when the rmw symbols couldn't be resolved (Originals.rmw is None).
//
// Hot path: pass-through to original + dispatch via plugin trait's rmw
// defaults (no-op for FrontierPlugin/StatsPlugin, real work for the upcoming
// QosNegotiation/DropMonitor plugins in 36.2).

/// Hash the raw QoS profile bytes so plugins can distinguish profiles
/// without exposing the distro-specific struct layout. The size is
/// stable enough across Humble / Jazzy that a fixed 64-byte read is
/// safe (the struct is always larger). Hash via fnv1a — same scheme
/// already used for topic hashes.
unsafe fn hash_qos_profile(qos: *const rmw_qos_profile_t) -> u64 {
    if qos.is_null() {
        return 0;
    }
    // 64 bytes covers reliability, durability, history, depth, deadline,
    // lifespan, and liveliness fields on every supported distro. Any
    // padding bytes hash deterministically because the struct is
    // memcpy-initialized by RMW.
    let bytes = unsafe { std::slice::from_raw_parts(qos as *const u8, 64) };
    registry::fnv1a(bytes)
}

#[inline]
fn monotonic_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: clock_gettime with a valid clock id and writable pointer.
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts);
    }
    (ts.tv_sec as u64) * 1_000_000_000 + ts.tv_nsec as u64
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rmw_create_publisher`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rmw_create_publisher(
    node: *const rmw_node_t,
    type_support: *const rosidl_message_type_support_t,
    topic_name: *const c_char,
    qos_profile: *const rmw_qos_profile_t,
    options: *const rmw_publisher_options_t,
) -> *mut rmw_publisher_t {
    let Some(rt) = runtime() else {
        return std::ptr::null_mut();
    };
    let Some(ref rmw) = rt.originals.rmw else {
        // rmw symbols unresolved — can't even forward. Returning null
        // would crash callers; safe fallback is to return null and let
        // them surface the error. In practice this branch is
        // unreachable when LD_PRELOAD'd into a real ROS node.
        return std::ptr::null_mut();
    };

    let ret =
        unsafe { (rmw.create_publisher)(node, type_support, topic_name, qos_profile, options) };

    if !ret.is_null() && !rt.plugins.is_empty() {
        let topic = unsafe { CStr::from_ptr(topic_name) }
            .to_string_lossy()
            .into_owned();
        let topic_hash = registry::fnv1a(topic.as_bytes());
        registry::register_rmw_publisher(ret as usize, topic_hash);
        let qos_hash = unsafe { hash_qos_profile(qos_profile) };
        let parsed_qos = unsafe { parse_qos_profile(qos_profile) };
        for p in &rt.plugins {
            p.on_rmw_publisher_created(
                ret as usize,
                &topic,
                topic_hash,
                qos_hash,
                parsed_qos.as_ref(),
            );
        }
    }

    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rmw_create_subscription`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rmw_create_subscription(
    node: *const rmw_node_t,
    type_support: *const rosidl_message_type_support_t,
    topic_name: *const c_char,
    qos_profile: *const rmw_qos_profile_t,
    options: *const rmw_subscription_options_t,
) -> *mut rmw_subscription_t {
    let Some(rt) = runtime() else {
        return std::ptr::null_mut();
    };
    let Some(ref rmw) = rt.originals.rmw else {
        return std::ptr::null_mut();
    };

    let ret =
        unsafe { (rmw.create_subscription)(node, type_support, topic_name, qos_profile, options) };

    if !ret.is_null() && !rt.plugins.is_empty() {
        let topic = unsafe { CStr::from_ptr(topic_name) }
            .to_string_lossy()
            .into_owned();
        let topic_hash = registry::fnv1a(topic.as_bytes());
        registry::register_rmw_subscription(ret as usize, topic_hash);
        let qos_hash = unsafe { hash_qos_profile(qos_profile) };
        let parsed_qos = unsafe { parse_qos_profile(qos_profile) };
        for p in &rt.plugins {
            p.on_rmw_subscription_created(
                ret as usize,
                &topic,
                topic_hash,
                qos_hash,
                parsed_qos.as_ref(),
            );
        }
    }

    ret
}

/// Parse a `rmw_qos_profile_t` pointer into the layout-aware
/// `RmwQosProfile` view. Returns `None` if `qos` is null.
///
/// # Safety
///
/// `qos` must point to a valid `rmw_qos_profile_t` struct (matches
/// the C layout from `rmw/types.h`). The struct must remain valid for
/// the duration of the read. We copy the struct out by value rather
/// than borrow; the caller can drop the original safely after this
/// returns.
unsafe fn parse_qos_profile(
    qos: *const rmw_qos_profile_t,
) -> Option<rcl_interception_sys::qos::RmwQosProfile> {
    if qos.is_null() {
        return None;
    }
    // Cast to the layout-aware view and copy out by value.
    let p = qos as *const rcl_interception_sys::qos::RmwQosProfile;
    Some(unsafe { std::ptr::read(p) })
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rmw_publish`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rmw_publish(
    publisher: *const rmw_publisher_t,
    ros_message: *const c_void,
    allocation: *mut rmw_publisher_allocation_t,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return 1;
    };
    let Some(ref rmw) = rt.originals.rmw else {
        return 1;
    };

    if !rt.plugins.is_empty() {
        let ts = monotonic_ns();
        for p in &rt.plugins {
            p.on_rmw_publish(publisher as usize, ts);
        }
    }

    unsafe { (rmw.publish)(publisher, ros_message, allocation) }
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rmw_take_with_info`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rmw_take_with_info(
    subscription: *const rmw_subscription_t,
    ros_message: *mut c_void,
    taken: *mut bool,
    message_info: *mut rmw_message_info_t,
    allocation: *mut rmw_subscription_allocation_t,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return 1;
    };
    let Some(ref rmw) = rt.originals.rmw else {
        return 1;
    };

    let ret =
        unsafe { (rmw.take_with_info)(subscription, ros_message, taken, message_info, allocation) };

    if ret == 0 && !rt.plugins.is_empty() {
        let was_taken = if !taken.is_null() {
            unsafe { *taken }
        } else {
            false
        };
        let ts = monotonic_ns();
        for p in &rt.plugins {
            p.on_rmw_take(subscription as usize, ts, was_taken);
        }
    }

    ret
}

// ---------------------------------------------------------------------------
// DDS event hooks (Phase 36 DDS events)
// ---------------------------------------------------------------------------
//
// The rmw event API has three calls of interest:
//
//   rmw_publisher_event_init(event, publisher, event_type)
//   rmw_subscription_event_init(event, subscription, event_type)
//   rmw_take_event(event, event_info, taken)
//
// We hook all three to:
//   1. record (event_ptr → entity_ptr + event_type) at init time
//   2. decode the status struct payload at take time
//   3. dispatch via the InterceptionPlugin trait so DdsEventsPlugin
//      can push events to the SPSC ring.
//
// rclcpp executors poll events via `rmw_take_event` whenever the user
// has registered a QoS event callback. We piggyback on these calls —
// passive observation, zero polling thread.

/// # Safety
///
/// Called by the dynamic linker as an override for `rmw_publisher_event_init`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rmw_publisher_event_init(
    rmw_event: *mut rmw_event_t,
    publisher: *const rmw_publisher_t,
    event_type: i32,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return 1;
    };
    let Some(ref rmw) = rt.originals.rmw else {
        return 1;
    };
    let Some(init) = rmw.publisher_event_init else {
        return 1;
    };

    let ret = unsafe { init(rmw_event, publisher, event_type) };

    if ret == 0 && !rmw_event.is_null() {
        registry::register_event(
            rmw_event as usize,
            registry::EventBinding {
                side: registry::EventSide::Publisher,
                entity_ptr: publisher as usize,
                event_type,
            },
        );
    }

    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rmw_subscription_event_init`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rmw_subscription_event_init(
    rmw_event: *mut rmw_event_t,
    subscription: *const rmw_subscription_t,
    event_type: i32,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return 1;
    };
    let Some(ref rmw) = rt.originals.rmw else {
        return 1;
    };
    let Some(init) = rmw.subscription_event_init else {
        return 1;
    };

    let ret = unsafe { init(rmw_event, subscription, event_type) };

    if ret == 0 && !rmw_event.is_null() {
        registry::register_event(
            rmw_event as usize,
            registry::EventBinding {
                side: registry::EventSide::Subscription,
                entity_ptr: subscription as usize,
                event_type,
            },
        );
    }

    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rmw_take_event`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rmw_take_event(
    event_handle: *const rmw_event_t,
    event_info: *mut c_void,
    taken: *mut bool,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return 1;
    };
    let Some(ref rmw) = rt.originals.rmw else {
        return 1;
    };
    let Some(take_event) = rmw.take_event else {
        return 1;
    };

    let ret = unsafe { take_event(event_handle, event_info, taken) };

    if ret != 0 || rt.plugins.is_empty() || event_info.is_null() {
        return ret;
    }
    let was_taken = !taken.is_null() && unsafe { *taken };
    if !was_taken {
        return ret;
    }
    let Some(binding) = registry::lookup_event(event_handle as usize) else {
        return ret;
    };

    // Resolve topic_hash from rmw entity registry.
    let topic_hash = match binding.side {
        registry::EventSide::Publisher => registry::lookup_rmw_publisher(binding.entity_ptr),
        registry::EventSide::Subscription => registry::lookup_rmw_subscription(binding.entity_ptr),
    };
    let Some(topic_hash) = topic_hash else {
        return ret;
    };

    for p in &rt.plugins {
        p.on_rmw_dds_event(
            binding.entity_ptr,
            topic_hash,
            binding.event_type,
            event_info as *const u8,
        );
    }

    ret
}

// ---------------------------------------------------------------------------
// Services (phase 95)
// ---------------------------------------------------------------------------
//
// rclcpp (Humble) calls `rcl_take_request` and `rcl_take_response`, and rcl
// implements each by calling its `_with_info` form through the PLT, so the
// `_with_info` hook sees rclcpp's takes too and is the one that can read the
// source timestamp. Both forms are hooked: a direct caller of either is seen,
// and a thread-local flag keeps a take reported once when the outer form
// reaches the inner hook (an rcl built with `-Bsymbolic` would not, and the
// outer hook then reports it with what the request id carries).

thread_local! {
    /// Set by a `_with_info` take hook that dispatched, read and cleared by
    /// the id-only form around it.
    static CALL_TAKE_REPORTED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

fn guid_hash(id: &ffi_ext::rmw_request_id_t) -> u64 {
    let bytes: [u8; 16] = id.writer_guid.map(|b| b as u8);
    registry::fnv1a(&bytes)
}

fn dispatch_call(
    rt: &Runtime,
    kind: event::EventKind,
    handle: usize,
    seq: i64,
    guid: u64,
    source_ns: i64,
) {
    if let Some(service_hash) = registry::lookup_call_endpoint(handle) {
        for p in &rt.plugins {
            p.on_call(kind, handle, service_hash, seq, guid, source_ns);
        }
    }
}

/// Shared by the client and service init hooks.
///
/// # Safety
///
/// `endpoint` must be the handle the original init just initialized.
unsafe fn after_call_endpoint_init(
    rt: &Runtime,
    endpoint: *const c_void,
    node: *const rcl_node_t,
    is_client: bool,
) {
    let get = if is_client {
        rt.originals.client_get_service_name
    } else {
        rt.originals.service_get_service_name
    };
    let Some(get) = get else {
        return;
    };
    let name_ptr = unsafe { get(endpoint) };
    if name_ptr.is_null() {
        return;
    }
    let name = unsafe { CStr::from_ptr(name_ptr) }
        .to_string_lossy()
        .into_owned();
    let service_hash = registry::fnv1a(name.as_bytes());
    let id = rcl_id(endpoint);
    registry::register_call_endpoint(id, service_hash);
    let fqn = node_fqn(&rt.originals, node);
    let node_hash = fqn
        .as_deref()
        .map(|f| registry::fnv1a(f.as_bytes()))
        .unwrap_or(0);
    spin::handle_created(node_hash, id);
    for p in &rt.plugins {
        p.on_call_endpoint_init(
            id,
            is_client,
            &name,
            service_hash,
            fqn.as_deref(),
            node_hash,
        );
    }
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_client_init`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_client_init(
    client: *mut c_void,
    node: *const rcl_node_t,
    type_support: *const c_void,
    service_name: *const c_char,
    options: *const c_void,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return RCL_RET_ERROR;
    };
    let Some(original) = rt.originals.client_init else {
        return RCL_RET_ERROR;
    };
    let ret = unsafe { original(client, node, type_support, service_name, options) };
    if ret == 0 && !rt.plugins.is_empty() {
        unsafe { after_call_endpoint_init(rt, client, node, true) };
    }
    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_service_init`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_service_init(
    service: *mut c_void,
    node: *const rcl_node_t,
    type_support: *const c_void,
    service_name: *const c_char,
    options: *const c_void,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return RCL_RET_ERROR;
    };
    let Some(original) = rt.originals.service_init else {
        return RCL_RET_ERROR;
    };
    let ret = unsafe { original(service, node, type_support, service_name, options) };
    if ret == 0 && !rt.plugins.is_empty() {
        unsafe { after_call_endpoint_init(rt, service, node, false) };
    }
    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_send_request`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_send_request(
    client: *const c_void,
    ros_request: *const c_void,
    sequence_number: *mut i64,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return RCL_RET_ERROR;
    };
    let Some(original) = rt.originals.send_request else {
        return RCL_RET_ERROR;
    };
    let ret = unsafe { original(client, ros_request, sequence_number) };
    if ret == 0 && !rt.plugins.is_empty() && !sequence_number.is_null() {
        let seq = unsafe { *sequence_number };
        dispatch_call(
            rt,
            event::EventKind::ServiceRequestSent,
            rcl_id(client),
            seq,
            0,
            event::realtime_ns(),
        );
    }
    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for
/// `rcl_take_request_with_info`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_take_request_with_info(
    service: *const c_void,
    request_header: *mut ffi_ext::rmw_service_info_t,
    ros_request: *mut c_void,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return RCL_RET_ERROR;
    };
    let Some(original) = rt.originals.take_request_with_info else {
        return RCL_RET_ERROR;
    };
    let ret = jobs::before_callback(jobs::Trigger::Request, rcl_id(service), || unsafe {
        original(service, request_header, ros_request)
    });
    if ret == 0 && !rt.plugins.is_empty() && !request_header.is_null() {
        let info = unsafe { *request_header };
        CALL_TAKE_REPORTED.with(|c| c.set(true));
        dispatch_call(
            rt,
            event::EventKind::ServiceRequestTaken,
            rcl_id(service),
            info.request_id.sequence_number,
            guid_hash(&info.request_id),
            info.source_timestamp,
        );
    }
    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_take_request`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_take_request(
    service: *const c_void,
    request_header: *mut ffi_ext::rmw_request_id_t,
    ros_request: *mut c_void,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return RCL_RET_ERROR;
    };
    let Some(original) = rt.originals.take_request else {
        return RCL_RET_ERROR;
    };
    CALL_TAKE_REPORTED.with(|c| c.set(false));
    let ret = jobs::before_callback(jobs::Trigger::Request, rcl_id(service), || unsafe {
        original(service, request_header, ros_request)
    });
    let reported = CALL_TAKE_REPORTED.with(|c| c.replace(false));
    if ret == 0 && !reported && !rt.plugins.is_empty() && !request_header.is_null() {
        let id = unsafe { *request_header };
        dispatch_call(
            rt,
            event::EventKind::ServiceRequestTaken,
            rcl_id(service),
            id.sequence_number,
            guid_hash(&id),
            0,
        );
    }
    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_send_response`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_send_response(
    service: *const c_void,
    request_header: *mut ffi_ext::rmw_request_id_t,
    ros_response: *mut c_void,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return RCL_RET_ERROR;
    };
    let Some(original) = rt.originals.send_response else {
        return RCL_RET_ERROR;
    };
    // Read the id before the call: the header is the caller's, and nothing
    // promises it is untouched afterwards.
    let id = (!request_header.is_null()).then(|| unsafe { *request_header });
    let ret = unsafe { original(service, request_header, ros_response) };
    if ret == 0
        && !rt.plugins.is_empty()
        && let Some(id) = id
    {
        dispatch_call(
            rt,
            event::EventKind::ServiceResponseSent,
            rcl_id(service),
            id.sequence_number,
            guid_hash(&id),
            0,
        );
    }
    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for
/// `rcl_take_response_with_info`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_take_response_with_info(
    client: *const c_void,
    request_header: *mut ffi_ext::rmw_service_info_t,
    ros_response: *mut c_void,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return RCL_RET_ERROR;
    };
    let Some(original) = rt.originals.take_response_with_info else {
        return RCL_RET_ERROR;
    };
    let ret = jobs::before_callback(jobs::Trigger::Response, rcl_id(client), || unsafe {
        original(client, request_header, ros_response)
    });
    if ret == 0 && !rt.plugins.is_empty() && !request_header.is_null() {
        let info = unsafe { *request_header };
        CALL_TAKE_REPORTED.with(|c| c.set(true));
        dispatch_call(
            rt,
            event::EventKind::ServiceResponseTaken,
            rcl_id(client),
            info.request_id.sequence_number,
            guid_hash(&info.request_id),
            info.source_timestamp,
        );
    }
    ret
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_take_response`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_take_response(
    client: *const c_void,
    request_header: *mut ffi_ext::rmw_request_id_t,
    ros_response: *mut c_void,
) -> rcl_ret_t {
    let Some(rt) = runtime() else {
        return RCL_RET_ERROR;
    };
    let Some(original) = rt.originals.take_response else {
        return RCL_RET_ERROR;
    };
    CALL_TAKE_REPORTED.with(|c| c.set(false));
    let ret = jobs::before_callback(jobs::Trigger::Response, rcl_id(client), || unsafe {
        original(client, request_header, ros_response)
    });
    let reported = CALL_TAKE_REPORTED.with(|c| c.replace(false));
    if ret == 0 && !reported && !rt.plugins.is_empty() && !request_header.is_null() {
        let id = unsafe { *request_header };
        dispatch_call(
            rt,
            event::EventKind::ServiceResponseTaken,
            rcl_id(client),
            id.sequence_number,
            guid_hash(&id),
            0,
        );
    }
    ret
}

// ---------------------------------------------------------------------------
// Callback boundaries (`jobs`)
// ---------------------------------------------------------------------------

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_wait`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_wait(wait_set: *mut c_void, timeout: i64) -> rcl_ret_t {
    let Some(original) = runtime().and_then(|rt| rt.originals.wait) else {
        return RCL_RET_ERROR;
    };
    // SAFETY: rcl_wait's own wait set.
    unsafe { jobs::before_wait(wait_set) };
    // SAFETY: rcl_wait's own wait set.
    unsafe { spin::before_wait(wait_set) };
    unsafe { original(wait_set, timeout) }
}

/// How long ago the tick `rcl_timer_call` is about to serve was due, on the
/// timer's own clock and grid. Asked before the call, which moves the timer
/// to its next tick. `None` when rcl does not say (a canceled timer).
///
/// # Safety
///
/// `timer` is the timer rcl's caller passed.
unsafe fn timer_lateness_ns(timer: *const c_void) -> Option<u64> {
    let until = runtime()?.originals.timer_until_next_call?;
    let mut ns = 0i64;
    // SAFETY: as above; `ns` outlives the call.
    (unsafe { until(timer, &mut ns) } == 0).then(|| ns.saturating_neg().max(0) as u64)
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_timer_call`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_timer_call(timer: *mut c_void) -> rcl_ret_t {
    let Some(original) = runtime().and_then(|rt| rt.originals.timer_call) else {
        return RCL_RET_ERROR;
    };
    let late = || unsafe { timer_lateness_ns(timer) };
    jobs::before_timer(rcl_id(timer), late, || unsafe { original(timer) })
}

/// # Safety
///
/// Called by the dynamic linker as an override for `rcl_timer_call_with_info`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rcl_timer_call_with_info(
    timer: *mut c_void,
    info: *mut c_void,
) -> rcl_ret_t {
    let Some(original) = runtime().and_then(|rt| rt.originals.timer_call_with_info) else {
        return RCL_RET_ERROR;
    };
    let late = || unsafe { timer_lateness_ns(timer) };
    jobs::before_timer(rcl_id(timer), late, || unsafe { original(timer, info) })
}
