//! Interception event types shared between the interceptor (producer) and
//! play_launch (consumer).
//!
//! These are `#[repr(C)]` + `Copy` so they can be stored directly in the
//! `spsc_shm` ring buffer with zero serialization overhead.

/// Event kind discriminator.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EventKind {
    PublisherInit = 0,
    SubscriptionInit = 1,
    Publish = 2,
    Take = 3,
    /// Phase 36.2: rmw_create_publisher fired. Field overload:
    ///   `_pad[0]` = reliability, `_pad[1]` = durability, `_pad[2]` = history,
    ///   `stamp_sec` = liveliness, `stamp_nanosec` = depth (u32),
    ///   `handle` = rmw_publisher_t*, `topic_hash` = topic FQN hash.
    QosDeclaredPub = 4,
    /// Phase 36.2: rmw_create_subscription fired. Same field overload as
    /// `QosDeclaredPub` with `handle` = rmw_subscription_t*.
    QosDeclaredSub = 5,
    /// DDS event: publisher's offered QoS was found incompatible with a
    /// requesting subscription. Field overload:
    ///   `handle` = rmw_publisher_t*,
    ///   `stamp_sec` = total_count (i32),
    ///   `stamp_nanosec` = total_count_change as u32,
    ///   `_pad[0..2]` = last_policy_kind low 16 bits (little endian),
    ///   `_pad[2]` = 0 (unused).
    OfferedQosIncompatible = 6,
    /// DDS event: subscription's requested QoS was found incompatible.
    /// Same field overload as `OfferedQosIncompatible` with
    /// `handle` = rmw_subscription_t*.
    RequestedQosIncompatible = 7,
    /// DDS event: publisher missed its offered deadline. Field overload:
    ///   `handle` = rmw_publisher_t*,
    ///   `stamp_sec` = total_count,
    ///   `stamp_nanosec` = total_count_change as u32.
    OfferedDeadlineMissed = 8,
    /// DDS event: subscription missed its requested deadline. Same as
    /// `OfferedDeadlineMissed` with `handle` = rmw_subscription_t*.
    RequestedDeadlineMissed = 9,
    /// DDS event: publisher's liveliness was lost. Same as
    /// `OfferedDeadlineMissed` with `handle` = rmw_publisher_t*.
    LivelinessLost = 10,
    /// DDS event: subscription saw a liveliness change. Field overload:
    ///   `handle` = rmw_subscription_t*,
    ///   `stamp_sec` = alive_count,
    ///   `stamp_nanosec` = not_alive_count as u32,
    ///   `_pad[0]` = alive_count_change signed-clamped to i8,
    ///   `_pad[1]` = not_alive_count_change signed-clamped to i8.
    LivelinessChanged = 11,
    /// DDS event: subscription lost message(s). Field overload:
    ///   `handle` = rmw_subscription_t*,
    ///   `stamp_sec` = total_count (saturating cast from usize),
    ///   `stamp_nanosec` = total_count_change (saturating cast from usize).
    MessageLost = 12,
    /// Ships a chunk of a topic FQN string from the .so to the consumer
    /// so graph-deviation-runtime messages can show real topic names
    /// instead of hashes. Each chunk carries 24 bytes of payload; long
    /// names span multiple chunks ordered by `chunk_idx`. Field overload:
    ///   `_pad[0]` = chunk_idx (u8, 0-based),
    ///   `_pad[1]` = total_chunks (u8, 1-based),
    ///   `_pad[2]` = bytes valid in this chunk's payload (1-24),
    ///   `topic_hash` = FQN hash (chunks group by this),
    ///   `stamp_sec`, `stamp_nanosec`, `handle`, `monotonic_ns` reinterpreted
    ///   as 24 raw bytes of UTF-8 payload (little-endian byte order on the
    ///   producer matches the consumer because both run on the same host).
    TopicNameDeclared = 13,
    /// Ships a chunk of a runtime msg-type identity string
    /// (`"pkg/msg/Name"`) keyed by `topic_hash`. Same chunking + field
    /// overload as `TopicNameDeclared`. Lets the consumer build a
    /// `topic_hash → type_string` map for audit + contract backfill.
    TypeNameDeclared = 14,
    /// Phase 42.0: periodic, best-effort report of this process's
    /// cumulative SPSC ring-overflow drop count. Field overload:
    /// `monotonic_ns` = cumulative dropped-event count since process
    /// start (NOT a timestamp), `topic_hash` = 0 (sentinel). Emitted
    /// opportunistically by `drop_counter::maybe_report` — see that
    /// module for the emission policy. Like any other event this can
    /// itself be dropped if the ring stays full, so consumers must
    /// treat the reported count as a lower bound, not ground truth.
    RingOverflowReport = 15,
    /// Frontier-side publish notification, emitted by `FrontierPlugin`
    /// only when its per-topic stamp frontier advances (see
    /// `plugins/frontier.rs::send_publish`). Distinct from `Publish`
    /// (`StatsPlugin`'s unconditional per-message event) so the consumer
    /// doesn't count both plugins' events toward `stats.pub_count` —
    /// each real message previously produced *two* `Publish` events
    /// (one from each plugin) whenever it carried a stamp, doubling
    /// measured rates for every stamped message type. `FrontierPublish`
    /// only feeds frontier-state aggregation (max-stamp + advance
    /// count); `Publish` only feeds `stats.pub_count`. Same field
    /// layout as `Publish` (stamp_sec/stamp_nanosec/handle).
    FrontierPublish = 16,
    /// Names the node that created an endpoint, so per-endpoint stats can
    /// tell apart composables sharing one container process. Emitted once
    /// per publisher/subscription init, BEFORE its `PublisherInit` /
    /// `SubscriptionInit`. Field overload: `handle` = the rcl endpoint
    /// handle, `topic_hash` = FNV-1a hash of the node's FQN, whose string
    /// arrives as `NodeNameDeclared` chunks keyed by that hash.
    EndpointOwner = 17,
    /// A chunk of a node FQN string, keyed by its hash in `topic_hash`.
    /// Same chunking and field overload as `TopicNameDeclared`; a separate
    /// kind so node names never enter the topic-name catalog.
    NodeNameDeclared = 18,
    /// The QoS an endpoint actually got (`rcl_*_get_actual_qos`, so
    /// `SYSTEM_DEFAULT`s are resolved), keyed like the stats. Emitted once per
    /// publisher/subscription init. Field overload:
    ///   `_pad` = reliability, durability, history (rmw enum values, u8),
    ///   `topic_hash` = topic FQN hash, `handle` = rcl endpoint id,
    ///   `stamp_sec` = depth (saturating), `stamp_nanosec` = liveliness kind,
    ///   `monotonic_ns` = deadline, `cpu_ns` = liveliness lease duration —
    ///   both in ns, 0 = unspecified (none), `u64::MAX` = infinite.
    EndpointQos = 19,
    /// One TF edge as one publisher sends it, at most once a second per
    /// (publisher, frame pair) — the `.so` reads `tf2_msgs/TFMessage` on
    /// publish, so play_launch never subscribes to `/tf`. Field overload:
    ///   `handle` = the rcl publisher id, `topic_hash` = FNV-1a hash of
    ///   "parent\nchild" (its string arrives as `TfFramesDeclared` chunks),
    ///   `_pad[0]` = 1 when published on a `tf_static` topic,
    ///   `stamp_*` = the latest transform's stamp,
    ///   `payload_bytes` = transforms of this pair since the last event,
    ///   `cpu_ns` = a hash of the latest transform's seven doubles,
    ///   `tid` = how many times that hash changed since the last event.
    TfEdge = 20,
    /// A chunk of "parent\nchild", keyed by its hash in `topic_hash`; same
    /// chunking as `TopicNameDeclared`.
    TfFramesDeclared = 21,
    /// A lifecycle node published a `lifecycle_msgs/TransitionEvent`: it
    /// went from one state to another, whoever asked. Field overload:
    /// `handle` = the rcl publisher id (its node arrives by `EndpointOwner`),
    /// `_pad[0]` = start state id, `_pad[1]` = goal state id (lifecycle_msgs
    /// `State`: 1 unconfigured, 2 inactive, 3 active, 4 finalized, 10+
    /// transitional).
    LifecycleTransition = 22,
    /// Phase 95: a service CLIENT was created. Field overload: `handle` =
    /// the rcl client id, `topic_hash` = FNV-1a hash of the service's FQN
    /// (its string arrives as `TopicNameDeclared` chunks), `cpu_ns` = hash
    /// of the owning node's FQN (`NodeNameDeclared`), 0 when unknown.
    ServiceClientInit = 23,
    /// Phase 95: a service SERVER was created. As `ServiceClientInit`.
    ServiceServerInit = 24,
    /// Phase 95: a client sent a request (`rcl_send_request`). Field
    /// overload: `handle` = client id, `topic_hash` = service hash, `cpu_ns`
    /// = the request's sequence number, `stamp_sec`/`stamp_nanosec` =
    /// `CLOCK_REALTIME` at the send, the clock the server's take reports the
    /// request's `source_timestamp` on.
    ServiceRequestSent = 25,
    /// Phase 95: a server took a request (`rcl_take_request[_with_info]`).
    /// Field overload: `handle` = service id, `topic_hash` = service hash,
    /// `cpu_ns` = sequence number, `stamp_sec`/`stamp_nanosec` = the
    /// request's `source_timestamp` (0/0 when the middleware filled none,
    /// or only the request id was available), `tid` << 32 | `payload_bytes`
    /// = FNV-1a hash of the request's writer GUID. A take pairs with its
    /// send by (service, sequence number), the source timestamp telling two
    /// clients of one service apart: the GUID cannot pair them, since a
    /// response's request id names another writer than the request's under
    /// Fast DDS (measured, phase 95).
    ServiceRequestTaken = 26,
    /// Phase 95: a server sent a response (`rcl_send_response`). As
    /// `ServiceRequestTaken`, with no stamp.
    ServiceResponseSent = 27,
    /// Phase 95: a client took a response (`rcl_take_response[_with_info]`).
    /// As `ServiceRequestTaken`, with `handle` = client id and the stamp the
    /// response's `source_timestamp`.
    ServiceResponseTaken = 28,
    /// Phase 102 M0: one declared field of a published message
    /// (`crate::fields`). Field overload: `handle` = the rcl publisher id,
    /// `topic_hash` = the topic's hash, `_pad[0]` = the field's index in
    /// `PLAY_LAUNCH_INTERCEPTION_FIELDS`, `_pad[1]` = its `ValueKind`,
    /// `cpu_ns` = the value's 64 bits, `stamp_*` = the message's stamp when
    /// it has one, `monotonic_ns` = the publish.
    FieldValue = 29,
    /// One callback ended (`crate::jobs`). Field overload: `handle` = the rcl
    /// id of the subscription, timer, service or client that started it,
    /// `_pad[0]` = `jobs::Trigger`, `_pad[1]` = 1 when several threads wait on
    /// one wait set, `monotonic_ns` = its end, `topic_hash` = its elapsed
    /// time in ns, `cpu_ns` = its CPU time, `stamp_sec` = times the thread
    /// left the CPU by itself, `stamp_nanosec` = times it was preempted.
    /// `_pad[2]` = 1 on a timer's callback whose lateness is known, and then
    /// `payload_bytes` = how long after its nominal instant it started, in
    /// us, on the timer's own clock.
    JobEnd = 30,
    /// A node's first spin (`crate::spin`, rlm register K36): a wait set
    /// passed to `rcl_wait` held one of the node's own handles for the first
    /// time. Field overload: `topic_hash` = the node's hash (as
    /// `EndpointOwner` carries it), `monotonic_ns` = when, `_pad[0]` = 1 in
    /// a Python (rclpy) process.
    FirstSpin = 31,
    /// How long a lock was held (`crate::locks`, play_launch #124): one per
    /// lock held since the last such event, once a second. Field overload:
    /// `handle` = the lock's address, `topic_hash` = its longest hold
    /// since that event in wall ns, `cpu_ns` = in the holder's CPU ns, `tid` =
    /// the call site of the longest (`LockSite`; 0 unknown),
    /// `payload_bytes` = the ms since that event, `stamp_sec` = holds since the last event, `stamp_nanosec` = of
    /// them, those more than 20 us off the CPU, `_pad[0]` = the library
    /// (`locks.c`: 1 Fast DDS, 2 Cyclone, 3 an rmw, 4 iceoryx, 5 rcl), `_pad[1]`
    /// = 1 a mutex, 2 a read-write lock. `_pad[2]` = 1: holds no slot was
    /// left for, `topic_hash` their count.
    LockHolds = 32,
    /// A chunk of a lock call site's name, "library+0xoffset symbol", keyed by
    /// the site's number in this process in `topic_hash`; same chunking as
    /// `TopicNameDeclared`. Sent once, before the first `LockHolds` naming it.
    LockSite = 33,
    /// An executor's wait ended and it waits again, with no callback in
    /// between (`crate::jobs`, #280). Field overload: `cpu_ns` = the thread's
    /// CPU time from the start of the first wait to the start of the second,
    /// `monotonic_ns` = the latter, `tid` = the thread.
    EmptyWake = 34,
    /// An intra-process subscription was bound through rclcpp's tracepoints
    /// (`crate::intra`, #364): `handle` = its rcl subscription id,
    /// `topic_hash` = its topic, `stamp_nanosec` = 1 when its guard
    /// condition was seen too.
    IntraBind = 35,
    /// A message was provided to that subscription's intra-process buffer:
    /// its guard condition was triggered. Same fields as `IntraBind`.
    IntraEnqueue = 36,
    /// That subscription's callback started on an intra-process message.
    IntraTake = 37,
    /// The `IntraEnqueue` at `(stamp_sec << 32) | stamp_nanosec` was
    /// `take_data`'s trigger for data left in the buffer, not a message.
    IntraWithdraw = 38,
}

/// A single interception event (56 bytes, `#[repr(C)]`).
///
/// Written by plugins in the interception `.so`, read by play_launch's
/// `InterceptionListener` on the consumer side of the SPSC ring buffer.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct InterceptionEvent {
    /// What happened.
    pub kind: EventKind,
    pub _pad: [u8; 3],
    /// FNV-1a hash of the topic name.
    pub topic_hash: u64,
    /// Message `header.stamp.sec` (0 for init events or messages without stamp).
    pub stamp_sec: i32,
    /// Message `header.stamp.nanosec`.
    pub stamp_nanosec: u32,
    /// Opaque handle (publisher/subscription pointer as usize).
    pub handle: u64,
    /// `clock_gettime(CLOCK_MONOTONIC)` in nanoseconds. Used by play_launch to
    /// compute message rates and inter-message latency.
    pub monotonic_ns: u64,
    /// `clock_gettime(CLOCK_THREAD_CPUTIME_ID)` in nanoseconds — CPU time
    /// consumed by the *calling thread* since it started (Phase 58 W2).
    ///
    /// Only `Publish` and `Take` carry a real reading; every other kind
    /// leaves it 0. Differencing it across a path's take and publish gives
    /// execution cost, which is what `budget_us` (a `SCHED_DEADLINE`
    /// runtime) means — unlike `monotonic_ns`, whose difference is
    /// *response* time and includes preemption and DDS wakeup latency.
    ///
    /// Blind spot worth knowing: this is per-thread, so work a node fans
    /// out to another thread is not counted here.
    pub cpu_ns: u64,
    /// Kernel thread id (`gettid`) of the thread that produced this event,
    /// or 0 for kinds that carry no CPU reading (Phase 58 W2).
    ///
    /// `cpu_ns` is a *per-thread* counter, so differencing two readings is
    /// only meaningful when they came from the same thread. Without this
    /// field a take and publish that ran on different threads would still
    /// subtract to a plausible-looking number — silently wrong, and
    /// exactly the case where the declared take→publish path isn't what
    /// actually happened.
    pub tid: u32,
    /// Serialized size of this message in bytes, on `Publish` / `Take` only.
    /// 0 means not measured: the serialized paths report every message's
    /// size, a typed message is serialized only when its endpoint is due a
    /// size sample (once a second by default), so most typed events carry 0.
    pub payload_bytes: u32,
}

const _: () = assert!(size_of::<InterceptionEvent>() == 56);

impl InterceptionEvent {
    /// Build an `EndpointQos` event. See `EventKind::EndpointQos`.
    pub fn endpoint_qos(
        handle: u64,
        topic_hash: u64,
        qos: &rcl_interception_sys::qos::RmwQosProfile,
    ) -> Self {
        fn ns(t: rcl_interception_sys::qos::RmwTime) -> u64 {
            // RMW_DURATION_INFINITE is {9223372036, 854775807}: i64::MAX ns.
            if t.sec >= 9_223_372_036 {
                return u64::MAX;
            }
            t.sec.saturating_mul(1_000_000_000).saturating_add(t.nsec)
        }
        let small = |v: i32| u8::try_from(v).unwrap_or(u8::MAX);
        Self {
            kind: EventKind::EndpointQos,
            _pad: [
                small(qos.reliability),
                small(qos.durability),
                small(qos.history),
            ],
            topic_hash,
            stamp_sec: i32::try_from(qos.depth).unwrap_or(i32::MAX),
            stamp_nanosec: u32::try_from(qos.liveliness).unwrap_or(0),
            handle,
            monotonic_ns: ns(qos.deadline),
            cpu_ns: ns(qos.liveliness_lease_duration),
            tid: 0,
            payload_bytes: 0,
        }
    }

    /// Build a `QosDeclaredPub` or `QosDeclaredSub` event from a parsed
    /// QoS profile. `kind` must be one of the two QoS-declared variants.
    #[inline]
    pub fn qos_declared(
        kind: EventKind,
        handle: u64,
        topic_hash: u64,
        reliability: i32,
        durability: i32,
        history: i32,
        liveliness: i32,
        depth: u32,
    ) -> Self {
        debug_assert!(matches!(
            kind,
            EventKind::QosDeclaredPub | EventKind::QosDeclaredSub
        ));
        Self {
            kind,
            // Saturating clamp to u8 — enum discriminants are small (≤4).
            _pad: [
                reliability.clamp(0, 255) as u8,
                durability.clamp(0, 255) as u8,
                history.clamp(0, 255) as u8,
            ],
            topic_hash,
            stamp_sec: liveliness,
            stamp_nanosec: depth,
            handle,
            monotonic_ns: monotonic_ns(),
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }
}

impl InterceptionEvent {
    /// Build an `OfferedQosIncompatible` or `RequestedQosIncompatible`
    /// event. Encodes total counts in stamp fields, policy kind in pad.
    #[inline]
    pub fn qos_incompatible(
        kind: EventKind,
        handle: u64,
        topic_hash: u64,
        total_count: i32,
        total_count_change: i32,
        last_policy_kind: i32,
    ) -> Self {
        debug_assert!(matches!(
            kind,
            EventKind::OfferedQosIncompatible | EventKind::RequestedQosIncompatible
        ));
        let kind_bytes = (last_policy_kind as u16).to_le_bytes();
        Self {
            kind,
            _pad: [kind_bytes[0], kind_bytes[1], 0],
            topic_hash,
            stamp_sec: total_count,
            stamp_nanosec: total_count_change as u32,
            handle,
            monotonic_ns: monotonic_ns(),
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }

    /// Build a deadline-missed or liveliness-lost event (simple
    /// `total_count + total_count_change` payload).
    #[inline]
    pub fn deadline_or_liveliness_lost(
        kind: EventKind,
        handle: u64,
        topic_hash: u64,
        total_count: i32,
        total_count_change: i32,
    ) -> Self {
        debug_assert!(matches!(
            kind,
            EventKind::OfferedDeadlineMissed
                | EventKind::RequestedDeadlineMissed
                | EventKind::LivelinessLost
        ));
        Self {
            kind,
            _pad: [0; 3],
            topic_hash,
            stamp_sec: total_count,
            stamp_nanosec: total_count_change as u32,
            handle,
            monotonic_ns: monotonic_ns(),
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }

    /// Build a `LivelinessChanged` event.
    #[inline]
    pub fn liveliness_changed(
        handle: u64,
        topic_hash: u64,
        alive_count: i32,
        not_alive_count: i32,
        alive_count_change: i32,
        not_alive_count_change: i32,
    ) -> Self {
        Self {
            kind: EventKind::LivelinessChanged,
            _pad: [
                (alive_count_change.clamp(-128, 127) as i8) as u8,
                (not_alive_count_change.clamp(-128, 127) as i8) as u8,
                0,
            ],
            topic_hash,
            stamp_sec: alive_count,
            stamp_nanosec: not_alive_count as u32,
            handle,
            monotonic_ns: monotonic_ns(),
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }

    /// Build a `MessageLost` event from `usize` counters.
    #[inline]
    pub fn message_lost(
        handle: u64,
        topic_hash: u64,
        total_count: usize,
        total_count_change: usize,
    ) -> Self {
        Self {
            kind: EventKind::MessageLost,
            _pad: [0; 3],
            topic_hash,
            stamp_sec: total_count.min(i32::MAX as usize) as i32,
            stamp_nanosec: total_count_change.min(u32::MAX as usize) as u32,
            handle,
            monotonic_ns: monotonic_ns(),
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }
}

/// Chunk size used by `topic_name_chunk` — the 24-byte payload region
/// of the `InterceptionEvent` (stamp_sec + stamp_nanosec + handle +
/// monotonic_ns = 24 bytes).
pub const TOPIC_NAME_CHUNK_BYTES: usize = 24;

impl InterceptionEvent {
    /// Build a `TopicNameDeclared` or `TypeNameDeclared` event carrying
    /// one chunk of a string payload. `payload` must be ≤ 24 bytes;
    /// shorter slices are zero-padded. The whole event is a normal
    /// 40-byte `InterceptionEvent` so it goes through the same SPSC ring.
    #[inline]
    pub fn name_chunk(
        kind: EventKind,
        topic_hash: u64,
        chunk_idx: u8,
        total_chunks: u8,
        payload: &[u8],
    ) -> Self {
        debug_assert!(matches!(
            kind,
            EventKind::TopicNameDeclared
                | EventKind::TypeNameDeclared
                | EventKind::NodeNameDeclared
                | EventKind::TfFramesDeclared
                | EventKind::LockSite
        ));
        debug_assert!(payload.len() <= TOPIC_NAME_CHUNK_BYTES);
        let mut buf = [0u8; TOPIC_NAME_CHUNK_BYTES];
        let n = payload.len().min(TOPIC_NAME_CHUNK_BYTES);
        buf[..n].copy_from_slice(&payload[..n]);
        // Reinterpret the 24-byte buffer as the four fields. SAFETY:
        // `buf` is exactly 24 bytes and the four fields share the same
        // 24-byte layout per `#[repr(C)]`. Endianness is host-native;
        // .so + play_launch always run on the same host.
        let stamp_sec = i32::from_ne_bytes(buf[0..4].try_into().unwrap());
        let stamp_nanosec = u32::from_ne_bytes(buf[4..8].try_into().unwrap());
        let handle = u64::from_ne_bytes(buf[8..16].try_into().unwrap());
        let monotonic_ns = u64::from_ne_bytes(buf[16..24].try_into().unwrap());
        Self {
            kind,
            _pad: [chunk_idx, total_chunks, n as u8],
            topic_hash,
            stamp_sec,
            stamp_nanosec,
            handle,
            monotonic_ns,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }

    /// Back-compat alias for the `TopicNameDeclared` constructor.
    #[inline]
    pub fn topic_name_chunk(
        topic_hash: u64,
        chunk_idx: u8,
        total_chunks: u8,
        payload: &[u8],
    ) -> Self {
        Self::name_chunk(
            EventKind::TopicNameDeclared,
            topic_hash,
            chunk_idx,
            total_chunks,
            payload,
        )
    }

    /// Inverse of `topic_name_chunk`: copy the 24-byte payload back out
    /// into a fixed buffer plus the chunk metadata. Returns
    /// `(chunk_idx, total_chunks, byte_count, payload_buffer)`.
    #[inline]
    pub fn decode_topic_name_chunk(&self) -> (u8, u8, usize, [u8; TOPIC_NAME_CHUNK_BYTES]) {
        let mut buf = [0u8; TOPIC_NAME_CHUNK_BYTES];
        buf[0..4].copy_from_slice(&self.stamp_sec.to_ne_bytes());
        buf[4..8].copy_from_slice(&self.stamp_nanosec.to_ne_bytes());
        buf[8..16].copy_from_slice(&self.handle.to_ne_bytes());
        buf[16..24].copy_from_slice(&self.monotonic_ns.to_ne_bytes());
        (self._pad[0], self._pad[1], self._pad[2] as usize, buf)
    }
}

impl InterceptionEvent {
    /// Build a `RingOverflowReport` event carrying this process's
    /// cumulative dropped-event count. See `EventKind::RingOverflowReport`
    /// for the field overload.
    #[inline]
    pub fn ring_overflow_report(dropped_count: u64) -> Self {
        Self {
            kind: EventKind::RingOverflowReport,
            _pad: [0; 3],
            topic_hash: 0,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: 0,
            monotonic_ns: dropped_count,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }
}

impl InterceptionEvent {
    /// Build one of the phase 95 call events. `seq` is the request's
    /// sequence number, `guid_hash` the hash of its writer GUID (0 when not
    /// known, as on a send), `source_ns` the middleware's source timestamp
    /// in nanoseconds (0 when none).
    #[inline]
    pub fn call(
        kind: EventKind,
        handle: u64,
        service_hash: u64,
        seq: i64,
        guid_hash: u64,
        source_ns: i64,
    ) -> Self {
        debug_assert!(matches!(
            kind,
            EventKind::ServiceRequestSent
                | EventKind::ServiceRequestTaken
                | EventKind::ServiceResponseSent
                | EventKind::ServiceResponseTaken
        ));
        let (sec, nsec) = if source_ns > 0 {
            (
                (source_ns / 1_000_000_000) as i32,
                (source_ns % 1_000_000_000) as u32,
            )
        } else {
            (0, 0)
        };
        Self {
            kind,
            _pad: [0; 3],
            topic_hash: service_hash,
            stamp_sec: sec,
            stamp_nanosec: nsec,
            handle,
            monotonic_ns: monotonic_ns(),
            cpu_ns: seq as u64,
            tid: (guid_hash >> 32) as u32,
            payload_bytes: guid_hash as u32,
        }
    }
}

thread_local! {
    /// `gettid` is a syscall, and this sits on the per-message hot path —
    /// a thread's id never changes, so read it once per thread.
    static TID: u32 = unsafe { libc::syscall(libc::SYS_gettid) as u32 };
}

/// This thread's kernel thread id, cached per thread.
#[inline]
pub(crate) fn tid() -> u32 {
    TID.with(|t| *t)
}

/// Get this thread's consumed CPU time in nanoseconds
/// (`CLOCK_THREAD_CPUTIME_ID`).
///
/// Phase 58 W2. Read on the hot path, twice per message, so it is one
/// `clock_gettime` and nothing else — no allocation, no lock. On a
/// failure the reading is 0, which the consumer treats as "no cost
/// measurable" rather than "zero cost".
#[inline]
pub(crate) fn thread_cpu_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    let rc = unsafe { libc::clock_gettime(libc::CLOCK_THREAD_CPUTIME_ID, &mut ts) };
    if rc != 0 {
        return 0;
    }
    ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
}

/// Get the current monotonic clock time in nanoseconds.
#[inline]
pub(crate) fn monotonic_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
}

/// `CLOCK_REALTIME` in nanoseconds (phase 95): the clock a DDS source
/// timestamp is taken on, so a request's send can be found again from the
/// `source_timestamp` its server's take reports.
#[inline]
pub(crate) fn realtime_ns() -> i64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe { libc::clock_gettime(libc::CLOCK_REALTIME, &mut ts) };
    ts.tv_sec * 1_000_000_000 + ts.tv_nsec
}

#[cfg(test)]
mod tests {
    use super::*;
    use rcl_interception_sys::qos::{durability, history, liveliness, reliability};

    #[test]
    fn qos_declared_event_field_overload_roundtrip() {
        let e = InterceptionEvent::qos_declared(
            EventKind::QosDeclaredPub,
            0xDEADBEEF,
            0x1234_5678_9ABC_DEF0,
            reliability::RELIABLE,
            durability::TRANSIENT_LOCAL,
            history::KEEP_LAST,
            liveliness::AUTOMATIC,
            5,
        );
        assert_eq!(e.kind, EventKind::QosDeclaredPub);
        assert_eq!(e._pad[0], reliability::RELIABLE as u8);
        assert_eq!(e._pad[1], durability::TRANSIENT_LOCAL as u8);
        assert_eq!(e._pad[2], history::KEEP_LAST as u8);
        assert_eq!(e.handle, 0xDEADBEEF);
        assert_eq!(e.topic_hash, 0x1234_5678_9ABC_DEF0);
        assert_eq!(e.stamp_sec, liveliness::AUTOMATIC);
        assert_eq!(e.stamp_nanosec, 5);
    }

    #[test]
    fn topic_name_chunk_roundtrip_full() {
        let payload = b"/abcd/efgh/ijkl/mnop/qrst"; // 25 bytes — last is dropped
        let e = InterceptionEvent::topic_name_chunk(0x1234, 0, 2, &payload[..24]);
        let (idx, total, n, buf) = e.decode_topic_name_chunk();
        assert_eq!(idx, 0);
        assert_eq!(total, 2);
        assert_eq!(n, 24);
        assert_eq!(&buf[..24], &payload[..24]);
    }

    #[test]
    fn topic_name_chunk_roundtrip_short() {
        let e = InterceptionEvent::topic_name_chunk(0xdeadbeef, 1, 2, b"tail");
        let (idx, total, n, buf) = e.decode_topic_name_chunk();
        assert_eq!(idx, 1);
        assert_eq!(total, 2);
        assert_eq!(n, 4);
        assert_eq!(&buf[..4], b"tail");
        // Padding bytes should be zero.
        assert_eq!(&buf[4..], &[0u8; 20][..]);
        assert_eq!(e.kind, EventKind::TopicNameDeclared);
    }

    #[test]
    fn qos_declared_sub_kind() {
        let e = InterceptionEvent::qos_declared(
            EventKind::QosDeclaredSub,
            0,
            0,
            reliability::BEST_EFFORT,
            durability::VOLATILE,
            history::KEEP_LAST,
            liveliness::AUTOMATIC,
            10,
        );
        assert_eq!(e.kind, EventKind::QosDeclaredSub);
        assert_eq!(e._pad[0], reliability::BEST_EFFORT as u8);
    }
}
