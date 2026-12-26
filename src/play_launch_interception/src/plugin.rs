//! Internal trait for interception plugins.
//!
//! All implementations are compiled into the interception `.so` — no dynamic
//! loading. This trait exists for code organization, not for end users.

/// Timestamp extracted from a ROS message's `header.stamp`.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Stamp {
    pub sec: i32,
    pub nanosec: u32,
}

/// Internal trait for interception plugins.
pub(crate) trait InterceptionPlugin: Send + Sync {
    /// Called once per publisher creation (cold path). `type_hash` is
    /// the fnv1a hash of the runtime message type identity
    /// (`"pkg/msg/Name"`), or `None` if introspection isn't available.
    fn on_publisher_init(
        &self,
        handle: usize,
        topic: &str,
        topic_hash: u64,
        stamp_offset: Option<usize>,
        type_hash: Option<u64>,
    );

    /// Called once per subscription creation (cold path). See
    /// [`on_publisher_init`] for the `type_hash` semantics.
    fn on_subscription_init(
        &self,
        handle: usize,
        topic: &str,
        topic_hash: u64,
        stamp_offset: Option<usize>,
        type_hash: Option<u64>,
    );

    /// Called on every `rcl_publish` (hot path). `stamp` is `None` if the
    /// message has no `header.stamp`.
    fn on_publish(&self, handle: usize, topic_hash: u64, stamp: Option<Stamp>);

    /// Called on every `rcl_take` (hot path). `stamp` is `None` if the
    /// message has no `header.stamp`.
    fn on_take(&self, handle: usize, topic_hash: u64, stamp: Option<Stamp>);

    /// [`on_publish`](Self::on_publish) with the message's serialized size
    /// in bytes, 0 when this message was not measured. Every publish path
    /// (typed, serialized, loaned) arrives here. The default forwards to
    /// `on_publish`, so only a plugin that records sizes overrides it.
    fn on_publish_sized(
        &self,
        handle: usize,
        topic_hash: u64,
        stamp: Option<Stamp>,
        _payload_bytes: u32,
    ) {
        self.on_publish(handle, topic_hash, stamp);
    }

    /// Take-side counterpart of [`on_publish_sized`](Self::on_publish_sized).
    fn on_take_sized(
        &self,
        handle: usize,
        topic_hash: u64,
        stamp: Option<Stamp>,
        _payload_bytes: u32,
    ) {
        self.on_take(handle, topic_hash, stamp);
    }

    /// [`on_publish_sized`](Self::on_publish_sized) with the sample's
    /// identity where its type has no stamp (#329, `sample.rs`). Every
    /// publish path arrives here; the default drops the identity.
    fn on_publish_tagged(
        &self,
        handle: usize,
        topic_hash: u64,
        stamp: Option<Stamp>,
        payload_bytes: u32,
        _sample: Option<crate::sample::SampleTag>,
    ) {
        self.on_publish_sized(handle, topic_hash, stamp, payload_bytes);
    }

    /// Take-side counterpart of [`on_publish_tagged`](Self::on_publish_tagged).
    fn on_take_tagged(
        &self,
        handle: usize,
        topic_hash: u64,
        stamp: Option<Stamp>,
        payload_bytes: u32,
        _sample: Option<crate::sample::SampleTag>,
    ) {
        self.on_take_sized(handle, topic_hash, stamp, payload_bytes);
    }

    /// Called once per publisher/subscription init (cold path), BEFORE the
    /// init callback, naming the node that created the endpoint. In a
    /// container process several nodes share one ring, so the ring alone
    /// cannot say whose endpoint a handle is.
    fn on_endpoint_owner(&self, _handle: usize, _node_fqn: &str, _node_hash: u64) {}

    /// Called once per publisher/subscription init (cold path) with the QoS
    /// the middleware actually applied.
    fn on_endpoint_qos(
        &self,
        _handle: usize,
        _topic_hash: u64,
        _qos: &rcl_interception_sys::qos::RmwQosProfile,
    ) {
    }

    /// Called once per (topic_hash, type_identity) pair the .so resolves
    /// via introspection. `type_identity` is the canonical
    /// `"pkg/msg/Name"` string. Default no-op so existing plugins
    /// (Frontier, Stats) compile unchanged.
    fn on_type_identity_resolved(&self, _topic_hash: u64, _type_identity: &str) {}

    /// Called on every publish of a `tf2_msgs/TFMessage`, with its
    /// transforms (`crate::tf`). `is_static` for a `tf_static` topic.
    fn on_tf(&self, _handle: usize, _is_static: bool, _transforms: &[crate::tf::TfSample<'_>]) {}

    /// Called when a lifecycle node publishes a `TransitionEvent`.
    fn on_lifecycle_transition(&self, _handle: usize, _start: u8, _goal: u8) {}

    /// Called once per declared field of a published message
    /// (`crate::fields`), with the field's index, encoding and value bits.
    fn on_field(
        &self,
        _handle: usize,
        _topic_hash: u64,
        _index: u8,
        _kind: crate::fields::ValueKind,
        _bits: u64,
        _stamp: Option<Stamp>,
    ) {
    }

    /// Phase 95: a service client (`is_client`) or server was created
    /// (cold path). `node_hash` is 0 when the node's name is unknown.
    fn on_call_endpoint_init(
        &self,
        _handle: usize,
        _is_client: bool,
        _service: &str,
        _service_hash: u64,
        _node_fqn: Option<&str>,
        _node_hash: u64,
    ) {
    }

    /// Phase 95: a request sent or taken, a response sent or taken. `kind`
    /// is one of the four call kinds; see `InterceptionEvent::call`.
    fn on_call(
        &self,
        _kind: crate::event::EventKind,
        _handle: usize,
        _service_hash: u64,
        _seq: i64,
        _guid_hash: u64,
        _source_ns: i64,
    ) {
    }

    // -----------------------------------------------------------------
    // RMW-layer hooks (Phase 36.1). Default no-op so existing plugins
    // (FrontierPlugin, StatsPlugin) compile unchanged. New plugins
    // (QosNegotiationPlugin, DropMonitorPlugin) override these.
    // -----------------------------------------------------------------

    /// Called once per `rmw_create_publisher` (cold path).
    ///
    /// `qos` is the parsed policy (reliability, durability, history,
    /// depth, liveliness). `qos_hash` is a stable hash of the raw QoS
    /// bytes useful for fast profile-equality checks.
    fn on_rmw_publisher_created(
        &self,
        _rmw_pub_handle: usize,
        _topic: &str,
        _topic_hash: u64,
        _qos_hash: u64,
        _qos: Option<&rcl_interception_sys::qos::RmwQosProfile>,
    ) {
    }

    /// Called once per `rmw_create_subscription` (cold path).
    fn on_rmw_subscription_created(
        &self,
        _rmw_sub_handle: usize,
        _topic: &str,
        _topic_hash: u64,
        _qos_hash: u64,
        _qos: Option<&rcl_interception_sys::qos::RmwQosProfile>,
    ) {
    }

    /// Called on every `rmw_publish` (hot path). Lower-level than
    /// `on_publish` — sees the DDS write, not the rcl message.
    fn on_rmw_publish(&self, _rmw_pub_handle: usize, _monotonic_ns: u64) {}

    /// Called on every `rmw_take_with_info` (hot path). `taken` reflects
    /// whether a sample was actually available.
    fn on_rmw_take(&self, _rmw_sub_handle: usize, _monotonic_ns: u64, _taken: bool) {}

    /// Called when `rmw_take_event` returns a sample. `event_type` is
    /// the `rmw_event_type_t` discriminant. `status_ptr` points to the
    /// caller-allocated status struct (cast based on event_type):
    ///   - LIVELINESS_CHANGED → `RmwLivelinessChangedStatus`
    ///   - LIVELINESS_LOST → `RmwLivelinessLostStatus`
    ///   - REQUESTED_DEADLINE_MISSED / OFFERED_DEADLINE_MISSED →
    ///     `RmwDeadlineMissedStatus`
    ///   - REQUESTED_QOS_INCOMPATIBLE / OFFERED_QOS_INCOMPATIBLE →
    ///     `RmwQosIncompatibleEventStatus`
    ///   - MESSAGE_LOST → `RmwMessageLostStatus`
    ///
    /// The pointer is valid for the duration of the call.
    fn on_rmw_dds_event(
        &self,
        _entity_ptr: usize,
        _topic_hash: u64,
        _event_type: i32,
        _status_ptr: *const u8,
    ) {
    }
}
