//! Per-endpoint traffic: every publisher and subscription a run created, with
//! how much went through it — including the ones nothing went through.
//!
//! `stats_summary.json` is keyed by TOPIC and built from traffic, so it can
//! say neither which endpoint on a topic carried the load nor that one carried
//! nothing: an endpoint with no messages produces no event that would put it
//! there. This keys by ENDPOINT — `(ring, handle)`, the rcl handle being unique
//! within one process and each process having its own ring — and is seeded by
//! the init event, so an endpoint exists here from the moment it was created.
//!
//! Size comes from `Publish`/`Take` events' `payload_bytes`: exact on every
//! message of the serialized paths, sampled about once a second per endpoint
//! on the typed and loaned paths (the `.so` serializes one message through
//! `rmw_serialize`). Total bytes are therefore an ESTIMATE, the message count
//! times the mean sampled size, and the output says how many samples it rests
//! on. A message whose size varies wildly between samples (a point cloud whose
//! point count changes) makes the estimate correspondingly rough.
//!
//! Blind spot: rclcpp's intra-process transport hands a message from a
//! publisher to a subscription in the same process without going through rcl,
//! so neither end sees it. With intra-process comms on, an endpoint reported
//! silent may not be.

use std::{collections::HashMap, path::Path};

use serde::Serialize;

use super::{
    EventKind, InterceptionEvent, TopicNameAssembly, decode_topic_name_chunk,
    latency::{Latency, Matcher, stamp_key},
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
#[serde(rename_all = "lowercase")]
pub(crate) enum Direction {
    Pub,
    Sub,
}

#[derive(Debug, Clone)]
pub(super) struct Endpoint {
    /// Model key of the process whose ring reported it.
    pub(super) member: String,
    pub(super) node_hash: Option<u64>,
    pub(super) direction: Direction,
    pub(super) topic_hash: u64,
    /// Monotonic time of the init event; the first message's when the init
    /// event was lost to ring overflow.
    pub(super) created_ns: u64,
    /// `true` when the endpoint was first seen through traffic rather than
    /// its init event, so `created_ns` is late and the rate is an upper bound.
    pub(super) seen_without_init: bool,
    pub(super) messages: u64,
    /// Monotonic time of the first message; 0 before one.
    pub(super) first_message_ns: u64,
    pub(super) last_message_ns: u64,
    pub(super) sampled_bytes: u64,
    pub(super) size_samples: u64,
    /// The last ten seconds, for the live view.
    pub(super) window: super::live::Window,
    /// The QoS the middleware applied, from `EndpointQos`.
    pub(super) qos: Option<super::live::Qos>,
    /// Delivery latency, for a subscription that took a stamped message.
    pub(super) latency: Option<Box<Latency>>,
    /// Fed over rclcpp's intra-process transport, as its tracepoints bound
    /// it (#364): its messages are deliveries seen there.
    pub(super) intra_process: bool,
    /// Intra-process messages its full keep-last buffer dropped.
    pub(super) intra_overwritten: u64,
}

impl Endpoint {
    fn new(
        member: &str,
        node_hash: Option<u64>,
        direction: Direction,
        topic_hash: u64,
        at_ns: u64,
    ) -> Self {
        Self {
            member: member.to_string(),
            node_hash,
            direction,
            topic_hash,
            created_ns: at_ns,
            seen_without_init: false,
            messages: 0,
            first_message_ns: 0,
            last_message_ns: 0,
            sampled_bytes: 0,
            size_samples: 0,
            window: Default::default(),
            qos: None,
            latency: None,
            intra_process: false,
            intra_overwritten: 0,
        }
    }
}

/// When a lifecycle node first reached inactive and active, on
/// `CLOCK_MONOTONIC`.
#[derive(Debug, Clone, PartialEq)]
pub struct LifecycleMark {
    pub node: String,
    pub inactive_ns: Option<u64>,
    pub active_ns: Option<u64>,
}

/// A node's first endpoint and first publish, on `CLOCK_MONOTONIC`.
#[derive(Debug, Clone, PartialEq)]
pub struct StartupMark {
    /// Model key of the process.
    pub member: String,
    /// The node's FQN, when the interceptor named it.
    pub node: Option<String>,
    pub first_endpoint_ns: u64,
    pub first_publish_ns: Option<u64>,
}

/// One row of `endpoint_stats.json`.
#[derive(Debug, Serialize, PartialEq)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub(crate) struct EndpointRow {
    /// FQN of the node that created the endpoint; absent when rcl could not
    /// name it (or the announcement was lost to ring overflow).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub node: Option<String>,
    /// Model key of the process the endpoint lives in. For a container this
    /// is the container, and `node` says which composable.
    pub member: String,
    pub direction: Direction,
    /// Topic FQN; absent only when its announcement was lost.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub topic: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub msg_type: Option<String>,
    pub messages: u64,
    /// Seconds from creation to the end of the run.
    pub lifetime_s: f64,
    /// `messages / lifetime_s`: the average over the endpoint's whole life,
    /// silences included.
    pub rate_hz: f64,
    /// Seconds between the last message and the end of the run; absent for
    /// an endpoint that never carried one. A large value on a busy endpoint
    /// means it went quiet.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub since_last_message_s: Option<f64>,
    /// Mean serialized message size over `size_samples` measured messages.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mean_message_bytes: Option<f64>,
    pub size_samples: u64,
    /// `messages * mean_message_bytes`. Exact when every message was
    /// measured (the serialized paths), an estimate otherwise.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub est_total_bytes: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub est_bytes_per_s: Option<f64>,
    /// The endpoint was first seen through a message, its init event having
    /// been lost to ring overflow, so its lifetime is understated.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub created_late: bool,
    /// Delivery latency over the run, publish to take, for a subscription
    /// that took stamped messages; see `latency.rs`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub latency: Option<LatencySummary>,
    /// Fed over rclcpp's intra-process transport (#364): `messages` are its
    /// deliveries, and `latency` runs from the message's hand-over to the
    /// start of its callback, with no stamp.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub intra_process: bool,
    /// Intra-process messages a full keep-last buffer dropped.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub intra_overwritten: Option<u64>,
}

/// A latency histogram reduced to what a reader looks at.
#[derive(Debug, Clone, Serialize, PartialEq)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub(crate) struct LatencySummary {
    pub p50_ms: Option<f64>,
    pub p95_ms: Option<f64>,
    pub p99_ms: Option<f64>,
    pub max_ms: Option<f64>,
    /// Takes matched to their publish.
    pub samples: u64,
    /// Matched over stamped takes: below 1 when some publishes were not seen
    /// (a publisher outside the launch, a ring overflow).
    pub coverage: f64,
}

impl LatencySummary {
    pub(crate) fn of(h: &super::latency::Histogram, lat: &Latency) -> Option<Self> {
        Some(Self {
            p50_ms: h.quantile_ms(0.5),
            p95_ms: h.quantile_ms(0.95),
            p99_ms: h.quantile_ms(0.99),
            max_ms: h.max_ms(),
            samples: h.samples(),
            coverage: lat.coverage()?,
        })
    }
}

/// Aggregates per-endpoint traffic from every child's ring.
#[derive(Debug, Default)]
pub(crate) struct EndpointTracker {
    /// Phase 102 M0: what the run saw of each declared field.
    pub(super) fields: super::fields::FieldBook,
    /// `(child index, handle) -> node hash`, from `EndpointOwner`, which
    /// precedes the endpoint's init event.
    pub(super) owners: HashMap<(usize, u64), u64>,
    pub(super) live: HashMap<(usize, u64), Endpoint>,
    /// Endpoints whose handle was later reused by a new endpoint.
    pub(super) retired: Vec<Endpoint>,
    pub(crate) node_names: HashMap<u64, String>,
    pub(super) node_chunks: HashMap<u64, TopicNameAssembly>,
    /// `(child index, handle) -> QoS`, from `EndpointQos`, which also
    /// precedes the init event.
    pub(super) pending_qos: HashMap<(usize, u64), super::live::Qos>,
    /// `(child, topic hash, direction)` the middleware itself reported an
    /// incompatible-QoS event for.
    pub(super) dds_incompatible: std::collections::HashSet<(usize, u64, Direction)>,
    /// Stamped publishes, for matching the takes of them.
    pub(super) matcher: Matcher<(usize, u64)>,
    /// The topic hash of `/clock`, once its name is known.
    pub(crate) clock_topic: Option<u64>,
    /// Values published on `/clock`.
    pub(super) clock: ClockTrack,
    /// TF edges as published (`tf.rs`).
    pub(super) tf: super::tf::TfBook,
    /// Per node hash: when it first reached inactive (2) and active (3),
    /// from its `TransitionEvent`s.
    pub(super) lifecycle: HashMap<u64, (Option<u64>, Option<u64>)>,
    /// Stamps carried across nodes (`chains.rs`).
    pub(super) chains: super::chains::ChainBook,
    /// Service calls (phase 95, `calls.rs`).
    pub(crate) calls: super::calls::CallBook,
    /// What each real-time callback used (`jobs.rs`).
    pub(super) jobs: super::jobs::JobBook,
    /// Whether each subscription takes a sender's messages in order.
    pub(super) order: super::order::OrderBook,
    /// How long locks were held (`locks.rs`, #124).
    pub(super) locks: super::locks::LockBook,
    /// The first stamped publishes of each topic, with their publisher, for
    /// discovery's lower bound (`discovery.rs`, #264).
    pub(super) early_publishes: HashMap<u64, Vec<EarlyPublish>>,
    /// rclcpp's intra-process deliveries (`intra.rs`, #364).
    pub(super) intra: super::intra::IntraBook,
}

/// A stamped publish early in the run.
#[derive(Debug, Clone, Copy)]
pub(super) struct EarlyPublish {
    pub(super) ns: u64,
    pub(super) publisher: (usize, u64),
    pub(super) publisher_created_ns: u64,
}

/// How many stamped publishes per topic are kept for discovery: discovery
/// happens at the start, and a topic's first publishes are what bound it.
const EARLY_PUBLISHES: usize = 256;

/// `/clock` as published: its value (the interceptor reads a
/// `rosgraph_msgs/Clock`'s `clock` field as the stamp), and whether it ever
/// went back. Two simulators, or a bag looping beside one, interleave values
/// and go back on every other message.
#[derive(Debug, Default)]
pub(super) struct ClockTrack {
    pub(super) messages: u64,
    pub(super) first_mono: u64,
    pub(super) last_mono: u64,
    pub(super) last_value_ns: i128,
    pub(super) backward_jumps: u64,
    pub(super) last_backward_mono: u64,
    pub(super) last_backward_ns: i128,
}

impl ClockTrack {
    fn observe(&mut self, sec: i32, nanosec: u32, mono: u64) {
        let v = sec as i128 * 1_000_000_000 + nanosec as i128;
        if self.messages == 0 {
            self.first_mono = mono;
        } else if v < self.last_value_ns {
            self.backward_jumps += 1;
            self.last_backward_mono = mono;
            self.last_backward_ns = self.last_value_ns - v;
        }
        self.messages += 1;
        self.last_mono = mono;
        self.last_value_ns = v;
    }
}

impl EndpointTracker {
    /// Name what the ids in `jobs` stand for.
    fn with_job_names<T>(
        &self,
        members: &[String],
        topics: &HashMap<u64, String>,
        f: impl FnOnce(&dyn Fn(usize, u64) -> super::jobs::Entity) -> T,
    ) -> T {
        f(&|child, id| {
            let call = self.calls.endpoint(child, id);
            let owner = self.owners.get(&(child, id)).copied();
            let hash = (self.live.get(&(child, id)).map(|e| e.topic_hash)).or(call.map(|c| c.0));
            super::jobs::Entity {
                member: members.get(child).cloned().unwrap_or_default(),
                node: owner
                    .or(call.map(|c| c.1))
                    .and_then(|h| self.node_names.get(&h).cloned()),
                name: hash.and_then(|h| topics.get(&h).cloned()),
                order: self.order.of(child, id),
            }
        })
    }

    pub(super) fn publish_jobs(&self, members: &[String], topics: &HashMap<u64, String>) {
        self.with_job_names(members, topics, |of| self.jobs.publish(of, topics));
    }

    pub(super) fn write_jobs(
        &self,
        dir: &std::path::Path,
        members: &[String],
        topics: &HashMap<u64, String>,
    ) -> eyre::Result<()> {
        self.with_job_names(members, topics, |of| self.jobs.write(dir, of, topics))
    }

    pub(crate) fn observe(&mut self, child: usize, member: &str, event: &InterceptionEvent) {
        let key = (child, event.handle);
        if event.kind == EventKind::Publish {
            self.jobs.published(child, event);
        }
        match event.kind {
            EventKind::LifecycleTransition => {
                if let Some(node) = self.owners.get(&key).copied() {
                    let e = self.lifecycle.entry(node).or_default();
                    match event._pad[1] {
                        2 => {
                            e.0.get_or_insert(event.monotonic_ns);
                        }
                        3 => {
                            e.1.get_or_insert(event.monotonic_ns);
                        }
                        _ => {}
                    }
                }
            }
            EventKind::TfEdge => self.tf.observe_edge(child, event),
            EventKind::ServiceClientInit
            | EventKind::ServiceServerInit
            | EventKind::ServiceRequestSent
            | EventKind::ServiceRequestTaken
            | EventKind::ServiceResponseSent
            | EventKind::ServiceResponseTaken => self.calls.observe(child, member, event),
            EventKind::TfFramesDeclared => self.tf.observe_names(event),
            EventKind::FieldValue => self.fields.observe(child, event),
            EventKind::LockHolds | EventKind::LockSite => self.locks.observe(child, event),
            EventKind::JobEnd => {
                let node = self
                    .owners
                    .get(&key)
                    .copied()
                    .or_else(|| self.calls.endpoint(child, event.handle).map(|c| c.1))
                    .and_then(|h| self.node_names.get(&h));
                self.jobs.observe(child, member, node, event);
            }
            EventKind::EmptyWake => self.jobs.woken_for_nothing(child, event),
            EventKind::IntraBind => {
                if let Some(ep) = self.live.get_mut(&key) {
                    ep.intra_process = true;
                    let depth = ep.qos.as_ref().and_then(|q| q.keep_last_depth());
                    self.intra.bind(key, depth);
                }
            }
            EventKind::IntraEnqueue => self.intra.enqueue(key, event.monotonic_ns),
            EventKind::IntraWithdraw => self.intra.withdraw(
                key,
                ((event.stamp_sec as u32 as u64) << 32) | event.stamp_nanosec as u64,
            ),
            EventKind::IntraTake => {
                let latency = self.intra.take(key, event.monotonic_ns);
                let overwritten = self.intra.counts(key).map_or(0, |c| c.0);
                if let Some(ep) = self.live.get_mut(&key)
                    && ep.intra_process
                {
                    ep.intra_overwritten = overwritten;
                    if ep.messages == 0 {
                        ep.first_message_ns = event.monotonic_ns;
                    }
                    ep.messages += 1;
                    ep.last_message_ns = ep.last_message_ns.max(event.monotonic_ns);
                    ep.window.add(event.monotonic_ns, 0);
                    // Every delivery could be paired, so each counts in the
                    // coverage, as a stamped take does.
                    let lat = ep.latency.get_or_insert_with(Default::default);
                    lat.stamped_takes += 1;
                    if let Some(ns) = latency {
                        lat.add(event.monotonic_ns, ns);
                    }
                }
            }
            EventKind::EndpointOwner => {
                self.owners.insert(key, event.topic_hash);
            }
            EventKind::NodeNameDeclared => {
                let (idx, total, n, buf) = decode_topic_name_chunk(event);
                let entry = self
                    .node_chunks
                    .entry(event.topic_hash)
                    .or_insert_with(|| TopicNameAssembly::new(total.max(1)));
                entry.add(idx, &buf[..n]);
                if let Some(name) = entry.assembled() {
                    self.node_names.entry(event.topic_hash).or_insert(name);
                    self.node_chunks.remove(&event.topic_hash);
                }
            }
            EventKind::EndpointQos => {
                let qos = super::live::Qos::from_event(event);
                if let Some(ep) = self.live.get_mut(&key)
                    && ep.topic_hash == event.topic_hash
                {
                    ep.qos = Some(qos);
                } else {
                    self.pending_qos.insert(key, qos);
                }
            }
            EventKind::OfferedQosIncompatible => {
                self.dds_incompatible
                    .insert((child, event.topic_hash, Direction::Pub));
            }
            EventKind::RequestedQosIncompatible => {
                self.dds_incompatible
                    .insert((child, event.topic_hash, Direction::Sub));
            }
            EventKind::PublisherInit | EventKind::SubscriptionInit => {
                let direction = match event.kind {
                    EventKind::PublisherInit => Direction::Pub,
                    _ => Direction::Sub,
                };
                // An address rcl hands out again after the old endpoint was
                // finalized: the old one's record is complete.
                if let Some(old) = self.live.remove(&key) {
                    self.retired.push(old);
                }
                let owner = self.owners.get(&key).copied();
                let mut ep = Endpoint::new(
                    member,
                    owner,
                    direction,
                    event.topic_hash,
                    event.monotonic_ns,
                );
                ep.qos = self.pending_qos.remove(&key);
                self.live.insert(key, ep);
            }
            EventKind::Publish | EventKind::Take => {
                let direction = match event.kind {
                    EventKind::Publish => Direction::Pub,
                    _ => Direction::Sub,
                };
                let owner = self.owners.get(&key).copied();
                let ep = self.live.entry(key).or_insert_with(|| {
                    let mut ep = Endpoint::new(
                        member,
                        owner,
                        direction,
                        event.topic_hash,
                        event.monotonic_ns,
                    );
                    ep.seen_without_init = true;
                    ep
                });
                if ep.messages == 0 {
                    ep.first_message_ns = event.monotonic_ns;
                }
                ep.messages += 1;
                ep.last_message_ns = ep.last_message_ns.max(event.monotonic_ns);
                if event.payload_bytes > 0 {
                    ep.sampled_bytes += event.payload_bytes as u64;
                    ep.size_samples += 1;
                }
                ep.window.add(event.monotonic_ns, event.payload_bytes);
                if direction == Direction::Pub && self.clock_topic == Some(event.topic_hash) {
                    self.clock
                        .observe(event.stamp_sec, event.stamp_nanosec, event.monotonic_ns);
                }
                let stamp = stamp_key(event.stamp_sec, event.stamp_nanosec);
                let node = (child, owner.unwrap_or(0));
                match direction {
                    Direction::Pub => self.chains.publish(
                        node,
                        event.tid,
                        event.topic_hash,
                        stamp,
                        event.monotonic_ns,
                    ),
                    Direction::Sub => self.chains.take(
                        node,
                        event.tid,
                        event.topic_hash,
                        stamp,
                        event.monotonic_ns,
                    ),
                }
                if let Some(stamp) = stamp {
                    match direction {
                        Direction::Pub => {
                            let early = self.early_publishes.entry(event.topic_hash).or_default();
                            if early.len() < EARLY_PUBLISHES && !ep.seen_without_init {
                                early.push(EarlyPublish {
                                    ns: event.monotonic_ns,
                                    publisher: key,
                                    publisher_created_ns: ep.created_ns,
                                });
                            }
                            self.matcher
                                .publish(event.topic_hash, stamp, event.monotonic_ns);
                        }
                        Direction::Sub => {
                            let lat = ep.latency.get_or_insert_with(Default::default);
                            self.matcher.take(
                                key,
                                lat,
                                event.topic_hash,
                                stamp,
                                event.monotonic_ns,
                            );
                        }
                    }
                }
            }
            _ => {}
        }
    }

    /// Match takes read before their publish; call after each drain pass.
    pub(crate) fn settle(&mut self, now_ns: u64) {
        self.chains.settle(now_ns);
        for (key, take_ns, latency_ns) in self.matcher.settle(now_ns) {
            if let Some(lat) = self
                .live
                .get_mut(&key)
                .and_then(|ep| ep.latency.as_deref_mut())
            {
                lat.add(take_ns, latency_ns);
            }
        }
    }

    /// When each node of each process first created an endpoint and first
    /// published, for the startup timeline. Publishes on `/rosout` and
    /// `/parameter_events` are left out: every node makes them while it
    /// initialises, and the question is when it first published its data.
    pub(crate) fn startup_marks(&self, topic_names: &HashMap<u64, String>) -> Vec<StartupMark> {
        let mut marks: HashMap<(&str, Option<u64>), StartupMark> = HashMap::new();
        for ep in self.retired.iter().chain(self.live.values()) {
            if ep.seen_without_init {
                continue;
            }
            let m = marks
                .entry((ep.member.as_str(), ep.node_hash))
                .or_insert_with(|| StartupMark {
                    member: ep.member.clone(),
                    node: ep.node_hash.and_then(|h| self.node_names.get(&h).cloned()),
                    first_endpoint_ns: ep.created_ns,
                    first_publish_ns: None,
                });
            m.first_endpoint_ns = m.first_endpoint_ns.min(ep.created_ns);
            let infrastructure = topic_names
                .get(&ep.topic_hash)
                .is_some_and(|t| t == "/rosout" || t == "/parameter_events");
            if ep.direction == Direction::Pub && ep.messages > 0 && !infrastructure {
                m.first_publish_ns = Some(
                    m.first_publish_ns
                        .map_or(ep.first_message_ns, |f| f.min(ep.first_message_ns)),
                );
            }
        }
        marks.into_values().collect()
    }

    /// Per lifecycle node FQN: when it first reached inactive and active.
    pub(crate) fn lifecycle_marks(&self) -> Vec<LifecycleMark> {
        self.lifecycle
            .iter()
            .filter_map(|(h, (inactive, active))| {
                Some(LifecycleMark {
                    node: self.node_names.get(h)?.clone(),
                    inactive_ns: *inactive,
                    active_ns: *active,
                })
            })
            .collect()
    }

    /// Triggered edges, each node named by its FQN, else by its process.
    pub(crate) fn chains_snapshot(
        &self,
        now_ns: u64,
        topic_names: &HashMap<u64, String>,
    ) -> super::chains::ChainSnapshot {
        let members: HashMap<usize, &str> = self
            .live
            .iter()
            .map(|((child, _), ep)| (*child, ep.member.as_str()))
            .collect();
        self.chains.snapshot(now_ns, topic_names, |(child, hash)| {
            self.node_names
                .get(&hash)
                .cloned()
                .or_else(|| members.get(&child).map(|m| m.to_string()))
                .unwrap_or_else(|| format!("ring {child}"))
        })
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.live.is_empty() && self.retired.is_empty()
    }

    /// Rows for every endpoint, busiest first: by estimated bandwidth, then
    /// by message rate, so endpoints that never carried a message come last.
    /// `end_ns` is the run's end on the children's clock (`CLOCK_MONOTONIC`).
    pub(crate) fn rows(
        &self,
        end_ns: u64,
        topic_names: &HashMap<u64, String>,
        topic_types: &HashMap<u64, String>,
    ) -> Vec<EndpointRow> {
        let secs = |ns: u64| ns as f64 / 1e9;
        let mut rows: Vec<EndpointRow> = self
            .retired
            .iter()
            .chain(self.live.values())
            .map(|ep| {
                let end = end_ns.max(ep.last_message_ns).max(ep.created_ns);
                let lifetime_s = secs(end - ep.created_ns);
                let rate_hz = if lifetime_s > 0.0 {
                    ep.messages as f64 / lifetime_s
                } else {
                    0.0
                };
                let mean =
                    (ep.size_samples > 0).then(|| ep.sampled_bytes as f64 / ep.size_samples as f64);
                let est_total = mean.map(|m| (m * ep.messages as f64).round() as u64);
                EndpointRow {
                    node: ep.node_hash.and_then(|h| self.node_names.get(&h).cloned()),
                    member: ep.member.clone(),
                    direction: ep.direction,
                    topic: topic_names.get(&ep.topic_hash).cloned(),
                    msg_type: topic_types.get(&ep.topic_hash).cloned(),
                    messages: ep.messages,
                    lifetime_s,
                    rate_hz,
                    since_last_message_s: (ep.messages > 0).then(|| secs(end - ep.last_message_ns)),
                    mean_message_bytes: mean,
                    size_samples: ep.size_samples,
                    est_total_bytes: est_total,
                    est_bytes_per_s: est_total
                        .filter(|_| lifetime_s > 0.0)
                        .map(|b| b as f64 / lifetime_s),
                    created_late: ep.seen_without_init,
                    latency: ep
                        .latency
                        .as_deref()
                        .and_then(|l| LatencySummary::of(&l.run, l)),
                    intra_process: ep.intra_process,
                    intra_overwritten: ep.intra_process.then_some(ep.intra_overwritten),
                }
            })
            .collect();
        rows.sort_by(|a, b| {
            let bw = |r: &EndpointRow| r.est_bytes_per_s.unwrap_or(0.0);
            bw(b)
                .total_cmp(&bw(a))
                .then(b.rate_hz.total_cmp(&a.rate_hz))
                .then_with(|| a.topic.cmp(&b.topic))
                .then_with(|| a.node.cmp(&b.node))
        });
        rows
    }
}

/// Write `endpoint_stats.json` and log what a reader would look for first:
/// how many endpoints never carried a message, and the busiest ones.
pub(crate) fn write(interception_dir: &Path, rows: &[EndpointRow]) -> eyre::Result<()> {
    let path = interception_dir.join("endpoint_stats.json");
    std::fs::write(&path, serde_json::to_string_pretty(rows)?)?;

    let count = |d: Direction| rows.iter().filter(|r| r.direction == d).count();
    let silent = |d: Direction| {
        rows.iter()
            .filter(|r| r.direction == d && r.messages == 0)
            .count()
    };
    tracing::info!(
        "Interception: {} publishers ({} never published), {} subscriptions ({} never received) -> {}",
        count(Direction::Pub),
        silent(Direction::Pub),
        count(Direction::Sub),
        silent(Direction::Sub),
        path.display()
    );
    for row in rows
        .iter()
        .filter(|r| r.direction == Direction::Pub && r.messages > 0)
        .take(3)
    {
        let size = match row.est_bytes_per_s {
            Some(bps) => format!(", {}/s", human_bytes(bps)),
            None => String::new(),
        };
        tracing::info!(
            "Interception: busiest publisher {} on {}: {:.1} msg/s{}",
            row.node.as_deref().unwrap_or(&row.member),
            row.topic.as_deref().unwrap_or("?"),
            row.rate_hz,
            size
        );
    }
    Ok(())
}

fn human_bytes(b: f64) -> String {
    const UNITS: [&str; 4] = ["B", "KiB", "MiB", "GiB"];
    let mut v = b;
    let mut unit = 0;
    while v >= 1024.0 && unit < UNITS.len() - 1 {
        v /= 1024.0;
        unit += 1;
    }
    format!("{v:.1} {}", UNITS[unit])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ev(
        kind: EventKind,
        handle: u64,
        topic_hash: u64,
        mono: u64,
        bytes: u32,
    ) -> InterceptionEvent {
        InterceptionEvent {
            kind,
            _pad: [0; 3],
            topic_hash,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle,
            monotonic_ns: mono,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: bytes,
        }
    }

    const S: u64 = 1_000_000_000;

    fn names() -> (HashMap<u64, String>, HashMap<u64, String>) {
        let mut n = HashMap::new();
        n.insert(0xA, "/chatter".to_string());
        n.insert(0xB, "/silent".to_string());
        (n, HashMap::new())
    }

    #[test]
    fn an_endpoint_that_never_carried_a_message_still_has_a_row() {
        let mut t = EndpointTracker::default();
        t.observe(0, "talker", &ev(EventKind::PublisherInit, 0x10, 0xA, 0, 0));
        t.observe(0, "talker", &ev(EventKind::PublisherInit, 0x20, 0xB, 0, 0));
        for i in 0..10 {
            t.observe(
                0,
                "talker",
                &ev(EventKind::Publish, 0x10, 0xA, i * S / 10, 0),
            );
        }
        let (n, ty) = names();
        let rows = t.rows(10 * S, &n, &ty);
        assert_eq!(rows.len(), 2);
        let silent = rows
            .iter()
            .find(|r| r.topic.as_deref() == Some("/silent"))
            .unwrap();
        assert_eq!(silent.messages, 0);
        assert_eq!(silent.rate_hz, 0.0);
        assert_eq!(silent.since_last_message_s, None);
        assert_eq!(
            rows.last().unwrap().topic.as_deref(),
            Some("/silent"),
            "silent sorts last"
        );
        let busy = &rows[0];
        assert_eq!(busy.messages, 10);
        assert!(
            (busy.rate_hz - 1.0).abs() < 1e-9,
            "10 messages over a 10 s life"
        );
    }

    #[test]
    fn bytes_are_the_count_times_the_mean_sampled_size() {
        let mut t = EndpointTracker::default();
        t.observe(0, "m", &ev(EventKind::PublisherInit, 0x10, 0xA, 0, 0));
        // 100 messages, two of them sampled at 1000 and 3000 bytes.
        for i in 0..100 {
            let bytes = match i {
                0 => 1000,
                50 => 3000,
                _ => 0,
            };
            t.observe(
                0,
                "m",
                &ev(EventKind::Publish, 0x10, 0xA, i * S / 100, bytes),
            );
        }
        let (n, ty) = names();
        let row = &t.rows(4 * S, &n, &ty)[0];
        assert_eq!(row.size_samples, 2);
        assert_eq!(row.mean_message_bytes, Some(2000.0));
        assert_eq!(row.est_total_bytes, Some(200_000));
        assert_eq!(row.est_bytes_per_s, Some(50_000.0));
    }

    #[test]
    fn composables_in_one_process_are_told_apart_by_their_owner() {
        let mut t = EndpointTracker::default();
        let mut name_chunk = |hash: u64, name: &str| {
            let mut e = ev(EventKind::NodeNameDeclared, 0, hash, 0, 0);
            let mut buf = [0u8; 24];
            buf[..name.len()].copy_from_slice(name.as_bytes());
            e.stamp_sec = i32::from_ne_bytes(buf[0..4].try_into().unwrap());
            e.stamp_nanosec = u32::from_ne_bytes(buf[4..8].try_into().unwrap());
            e.handle = u64::from_ne_bytes(buf[8..16].try_into().unwrap());
            e.monotonic_ns = u64::from_ne_bytes(buf[16..24].try_into().unwrap());
            e._pad = [0, 1, name.len() as u8];
            t.observe(0, "container", &e);
        };
        name_chunk(0x1, "/a/first");
        name_chunk(0x2, "/a/second");
        for (handle, owner) in [(0x10, 0x1), (0x20, 0x2)] {
            t.observe(
                0,
                "container",
                &ev(EventKind::EndpointOwner, handle, owner, 0, 0),
            );
            t.observe(
                0,
                "container",
                &ev(EventKind::SubscriptionInit, handle, 0xA, 0, 0),
            );
        }
        t.observe(0, "container", &ev(EventKind::Take, 0x10, 0xA, S, 0));
        let (n, ty) = names();
        let rows = t.rows(2 * S, &n, &ty);
        assert_eq!(rows[0].node.as_deref(), Some("/a/first"));
        assert_eq!(rows[0].messages, 1);
        assert_eq!(rows[1].node.as_deref(), Some("/a/second"));
        assert_eq!(rows[1].messages, 0);
        assert!(rows.iter().all(|r| r.member == "container"));
    }

    #[test]
    fn the_same_handle_in_two_processes_is_two_endpoints() {
        let mut t = EndpointTracker::default();
        t.observe(0, "one", &ev(EventKind::PublisherInit, 0x10, 0xA, 0, 0));
        t.observe(1, "two", &ev(EventKind::SubscriptionInit, 0x10, 0xA, 0, 0));
        t.observe(1, "two", &ev(EventKind::Take, 0x10, 0xA, S, 0));
        let (n, ty) = names();
        let rows = t.rows(2 * S, &n, &ty);
        assert_eq!(rows.len(), 2);
        let sub = rows.iter().find(|r| r.direction == Direction::Sub).unwrap();
        assert_eq!((sub.member.as_str(), sub.messages), ("two", 1));
        let publ = rows.iter().find(|r| r.direction == Direction::Pub).unwrap();
        assert_eq!((publ.member.as_str(), publ.messages), ("one", 0));
    }

    #[test]
    fn a_reused_handle_starts_a_new_endpoint() {
        let mut t = EndpointTracker::default();
        t.observe(0, "m", &ev(EventKind::PublisherInit, 0x10, 0xA, 0, 0));
        t.observe(0, "m", &ev(EventKind::Publish, 0x10, 0xA, S, 0));
        t.observe(0, "m", &ev(EventKind::PublisherInit, 0x10, 0xB, 2 * S, 0));
        let (n, ty) = names();
        let rows = t.rows(3 * S, &n, &ty);
        assert_eq!(rows.len(), 2);
        let old = rows
            .iter()
            .find(|r| r.topic.as_deref() == Some("/chatter"))
            .unwrap();
        assert_eq!(old.messages, 1);
        let new = rows
            .iter()
            .find(|r| r.topic.as_deref() == Some("/silent"))
            .unwrap();
        assert_eq!(new.messages, 0);
        assert!((new.lifetime_s - 1.0).abs() < 1e-9);
    }

    #[test]
    fn traffic_without_an_init_event_is_kept_and_flagged() {
        // The init event can be lost to ring overflow; the messages are not
        // thrown away for it.
        let mut t = EndpointTracker::default();
        t.observe(0, "m", &ev(EventKind::Take, 0x10, 0xA, S, 0));
        let (n, ty) = names();
        let rows = t.rows(2 * S, &n, &ty);
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].direction, Direction::Sub);
        assert!(rows[0].created_late);
    }
}
