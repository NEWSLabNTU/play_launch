//! Runtime enforcement of manifest contracts (Phase 36.3).
//!
//! The `RuleEngine` consumes events from the rcl + rmw interception
//! layers and evaluates them against the merged `ManifestIndex`
//! produced by the static checker. Violations are written to
//! `play_log/<ts>/runtime_violations.jsonl` and optionally trigger
//! shutdown in `EnforceMode::Strict`.
//!
//! Rules implemented in v1:
//!
//! - `qos-match-runtime` — pub × sub QoS compat at endpoint creation
//! - `rate-hierarchy-runtime` — measured rate vs declared `min_rate_hz`
//! - `max-age-runtime` — measured `now - header.stamp` at take vs
//!   declared `max_age_ms`
//!
//! Other rules (drop, latency, graph-deviation, consistency) are
//! tracked in `phase-36-runtime_enforcement.md` and land in later
//! sub-phases.

use std::{
    collections::{HashMap, HashSet},
    path::PathBuf,
    sync::{
        Arc, OnceLock,
        atomic::{AtomicBool, Ordering},
    },
};

use serde::Serialize;

use crate::{
    cli::options::EnforceMode,
    interception::{EventKind, InterceptionEvent, TopicNameAssembly, decode_topic_name_chunk},
};
use sink::{Note, Sink};
mod call_response;
mod call_timeout;
mod cap;
mod chain_outage;
mod creation;
mod depends_on;
pub mod detection;
mod drop;
mod levels;
mod outage;
mod path_latency;
mod publish_age;
pub mod sink;
mod timing;
mod transport;
pub mod view;

/// A predicate's operator as a reader writes it.
fn op_symbol(op: ros_launch_manifest_model::CompareOp) -> &'static str {
    use ros_launch_manifest_model::CompareOp as Op;
    match op {
        Op::Equals => "==",
        Op::NotEquals => "!=",
        Op::Lt => "<",
        Op::Le => "<=",
        Op::Gt => ">",
        Op::Ge => ">=",
    }
}

/// A predicate's constant as the contract wrote it.
fn predicate_constant(v: &ros_launch_manifest_model::PredicateValueContract) -> String {
    use ros_launch_manifest_model::PredicateValueContract as V;
    match v {
        V::Bool(b) => b.to_string(),
        V::Int(i) => i.to_string(),
        V::Float(f) => f.to_string(),
        V::Constant { constant, .. } => constant.clone(),
        V::Str(s) => format!("\"{s}\""),
        V::Read { read } => read.clone(),
    }
}
pub use view::ContractView;

/// One runtime violation entry written to the jsonl log.
#[derive(Debug, Clone, Serialize)]
pub struct RuntimeViolation {
    pub rule_id: String,
    pub severity: Severity,
    /// Resolved topic FQN (or service FQN).
    pub fqn: String,
    pub message: String,
    /// The breach instant (rlm `dynamic.md`, play_launch #32): the earliest
    /// instant, `CLOCK_MONOTONIC` ns on the trace's clock, at which the
    /// trace decides the violation. Absent where this monitor does not
    /// compute it yet, or where it is on a far end's clock with an unknown
    /// offset; never a guess.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub breach_ns: Option<u64>,
    /// The trace instant at which the monitor decided it: the event that
    /// broke the bound, or the tick that found silence (#84).
    pub judged_ns: u64,
    /// `CLOCK_MONOTONIC` ns when the violation was emitted (#84). The time
    /// from `breach_ns` to here is the realizer's detection delay.
    pub reported_ns: u64,
    /// The same as `judged_ns`, kept for one release. It used to mean the
    /// breach instant for `outage-runtime` and `outages-runtime` and the
    /// judging instant for every other rule (#84).
    pub timestamp_ns: u64,
    /// Where a `hazard-reaction` was seen, when it was not the sink's
    /// publish: `take` for a sink published off-host (phase 83 F2), whose
    /// first host take is the earliest the host can see the reaction. Absent
    /// otherwise, so every other line is unchanged.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub observed_at: Option<&'static str>,
    /// The most this report can lag what it reports (play_launch #148):
    /// from the instant up to which the monitor had judged everything
    /// before the sweep that found it, to `reported_ns`. Absent where no
    /// monitor sweep judged it (an engine driven directly).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub detection_delay_ms: Option<f64>,
    /// `detection_delay_ms` is within `realtime.monitor_delay_ms` and the
    /// monitor ran at its planned real-time priority. Per verdict, since a
    /// run-wide flag would mark every verdict of a run that was late once
    /// (`run_info.json`'s `detection` block has the run's figures).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub detection_bounded: Option<bool>,
}

/// What the monitor thread tells the engine about the sweep it is in
/// (play_launch #148).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SweepDetection {
    /// Everything before this (`CLOCK_MONOTONIC` ns) was judged by an
    /// earlier sweep; an event or a silence the sweep finds can have waited
    /// since then.
    pub judged_to_ns: u64,
    /// `realtime.monitor_delay_ms`, ns.
    pub bound_ns: u64,
    /// The monitor runs at its planned real-time priority.
    pub real_time: bool,
}

impl SweepDetection {
    /// The two fields a violation reported at `reported_ns` carries.
    pub fn of(&self, reported_ns: u64) -> (f64, bool) {
        let delay_ns = reported_ns.saturating_sub(self.judged_to_ns);
        (
            delay_ns as f64 / 1e6,
            self.real_time && delay_ns <= self.bound_ns,
        )
    }
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Severity {
    Warning,
    Error,
}

impl Severity {
    /// `Warning < Error`, the static checker's order.
    pub fn at_least(self, threshold: Severity) -> bool {
        match (self, threshold) {
            (_, Severity::Warning) | (Severity::Error, Severity::Error) => true,
            (Severity::Warning, Severity::Error) => false,
        }
    }
}

/// Topics rcl creates for every node before user code runs. Seeded into
/// the runtime view as implicitly external, so `graph-deviation-runtime`
/// reports only topics an author could plausibly have declared (issue
/// #0032). `ContractView::externals` stays exactly what the contracts say.
pub const RCL_INTERNAL_TOPICS: &[&str] = &["/rosout", "/rosout_agg", "/parameter_events"];

/// Live state of one hazard (phase 73).
#[derive(Debug, Default)]
struct HazardRuntime {
    /// Guard FQN → last publish (monotonic ns).
    last_pub: HashMap<String, u64>,
    /// Guard FQN → recent inter-publish gaps, for the cadence-based
    /// silence threshold when no detector is declared.
    gaps: HashMap<String, std::collections::VecDeque<u64>>,
    /// Guard FQN → recent `header.stamp`s it published, so a sink publish
    /// that merely answers the guard's LAST message is not mistaken for the
    /// reaction (measured: 11ms for a 100ms lease before this).
    stamps: HashMap<String, std::collections::VecDeque<u64>>,
    /// The fault in progress: (guard, fault ns = its last publish).
    fault: Option<(String, u64)>,
    detected_ns: Option<u64>,
    reacted: bool,
    /// Recent sink publishes, (monotonic ns, stamp key). The reaction often
    /// lands BEFORE the observer's own silence threshold trips — the node's
    /// watchdog is faster than ten periods — so detection has to look back
    /// for it rather than only forward.
    sink_pubs: std::collections::VecDeque<(u64, Option<u64>, String)>,
    /// Recent host TAKES of a sink (phase 83 F2), same shape as `sink_pubs`.
    /// Read only for a sink no instrumented process publishes: the island's
    /// braking command leaves an MCU and the host first sees it where
    /// `vehicle_cmd_gate` takes it.
    sink_takes: std::collections::VecDeque<(u64, Option<u64>, String)>,
    /// Sinks a host process has been seen publishing: their takes are never
    /// the reaction.
    sink_host_pub: std::collections::HashSet<String>,
    /// Phase 102 M2: each guard publisher's last stamp, `(guard, handle)`,
    /// for `repetition` and `resequencing`.
    last_stamp: HashMap<(String, u64), u64>,
    /// Class findings already reported, `(guard, publisher handle, class)`.
    class_reported: std::collections::HashSet<(String, u64, &'static str)>,
    /// rlm v0.3.18 (#6): levels whose own deadline was judged for the fault
    /// in progress.
    levels_judged: std::collections::HashSet<String>,
    /// When the reaction to the fault in progress was seen, ns, and whether
    /// `fault_reaction.within` was judged for it (register K31).
    reaction_ns: Option<u64>,
    within_judged: bool,
}

/// Per-topic aggregated state used by the runtime rules.
#[derive(Debug, Default)]
struct TopicRuntimeState {
    /// Observed QoS on every publisher endpoint of this topic, indexed
    /// by rmw handle. Populated from `QosDeclaredPub`.
    pub_qos: HashMap<u64, QosSnapshot>,
    /// Observed QoS on every subscriber endpoint, indexed by rmw handle.
    sub_qos: HashMap<u64, QosSnapshot>,
    /// Highest header.stamp seen on a publish (for max-age check).
    latest_stamp_sec: i32,
    latest_stamp_nanosec: u32,
    /// Per-message delivery, settled per subscription, for a `lossless`
    /// topic (`lossless-runtime`, rlm v0.3.48).
    loss: drop::LossMonitor,
    /// Observed runtime msg-type identifier per endpoint
    /// (FNV1A of "pkg/msg/Name" — derived from rosidl introspection
    /// when init events ship `type_hash` in their overloaded slots).
    /// Used by `consistency-runtime`.
    endpoint_type_hash: HashMap<u64, u64>,
    /// Latest publish monotonic_ns for each of the topic's last
    /// [`StampTimes::CAPACITY`] stamps. Every stamp matcher reads it:
    /// `max-latency-runtime`, `publish-age-runtime`, the chain monitors.
    last_pub_for_stamp: StampTimes,
    /// The same for a type without a stamp, keyed by sample id (#349,
    /// `interception::sample`): the per-take timing (`outage-runtime`'s
    /// on-time test, `transport-runtime`, `late-take`) reads it. Kept apart
    /// from the stamp map, whose other readers match real stamps.
    last_pub_for_sample: StampTimes,
    /// Publisher handle -> the expected time since its latest publish, for
    /// the `min_rate` gap check.
    pub_last_ns: HashMap<u64, GapClock>,
    /// Subscription handle -> the expected time since its latest take, for
    /// the subscriber `min_rate` gap check (register K13).
    take_last_ns: HashMap<u64, GapClock>,
    /// No mode publishes the topic now ([`RuleEngine::set_expected`]), so
    /// no `min_rate` gap accrues (4.3, rlm 7a41e50).
    unexpected: bool,
    /// Subscription handle -> its arrival-curve monitor (register K13).
    arrivals: HashMap<u64, timing::ArrivalMonitor>,
    /// Publisher handle -> its `max_rate` monitor (4.3, rlm f7354ef).
    pub_max_rate: HashMap<u64, timing::ArrivalMonitor>,
    /// Subscription handle -> its `max_rate` monitor, per instance.
    take_max_rate: HashMap<u64, timing::ArrivalMonitor>,
}

/// The time a `min_rate` gap has accrued since an endpoint's last event.
/// A gap accrues only while a mode publishes the topic (4.3, rlm 7a41e50),
/// as `max_outage`'s does; it starts at the endpoint's first event.
#[derive(Debug, Clone, Copy)]
struct GapClock {
    /// When accrual was last brought up to date.
    mark_ns: u64,
    /// Expected time accrued before `mark_ns`.
    accrued_ns: u64,
}

impl GapClock {
    fn new(at_ns: u64) -> Self {
        Self {
            mark_ns: at_ns,
            accrued_ns: 0,
        }
    }

    /// The gap at `now_ns`: the expected time since the last event.
    fn gap(&self, now_ns: u64, expected: bool) -> u64 {
        self.accrued_ns
            + if expected {
                now_ns.saturating_sub(self.mark_ns)
            } else {
                0
            }
    }

    /// An event at `now_ns`: the gap it ends, and a new one from it.
    fn event(&mut self, now_ns: u64, expected: bool) -> u64 {
        let gap = self.gap(now_ns, expected);
        *self = Self::new(now_ns);
        gap
    }

    /// The topic's expectation changes at `now_ns`.
    fn set_expected(&mut self, now_ns: u64, was_expected: bool) {
        self.accrued_ns = self.gap(now_ns, was_expected);
        self.mark_ns = now_ns;
    }
}

/// One subscription's outage monitor and the takes it waits on.
#[derive(Debug)]
struct SubOutage {
    /// The declared endpoint whose bounds it judges (`"<node>/<ep>"`).
    sub_ref: String,
    topic: String,
    /// Judges with every undecided take on time: what it finds the trace
    /// decides whatever the undecided takes were, so it is reported.
    monitor: outage::OutageMonitor,
    /// Judges with every undecided take late (#99 step 3), only where an ε
    /// can leave a take undecided. What it finds and `monitor` does not
    /// depends on what cannot be decided: unverified, never violated.
    pessimistic: Option<outage::OutageMonitor>,
    /// Findings of `pessimistic`, per rule, not reported by `monitor`.
    undecided_findings: std::collections::BTreeMap<&'static str, u64>,
    /// Findings `monitor` reported, per rule.
    reported_findings: std::collections::BTreeMap<&'static str, u64>,
    /// Takes whose on-time verdict was undecided.
    undecided_takes: u64,
    /// `max_latency` with the link's timing, when one is stated.
    late: Option<drop::LateBound>,
    /// Takes whose on-time verdict waits on their publish being read:
    /// (stamp, take time, verdict once known: `Some(None)` undecided), in
    /// take order. The monitor is advanced no further than the oldest, so
    /// no silence is reported that a pending take ends.
    pending: std::collections::VecDeque<(u64, u64, Option<Option<bool>>)>,
    /// How many of its outage episodes were written, and the ones held back
    /// past [`OUTAGE_EPISODES_WRITTEN`] (play_launch #119).
    cap: OutageCap,
}

/// play_launch #119: each `outage-runtime` episode is its own violation
/// (#112), but a subscription whose topic flaps would write one per episode
/// with no bound. The first this many episodes of a subscription are written
/// one by one; the rest are counted in the run's total and summarised, at
/// most once per [`OUTAGE_SUMMARY_NS`] and at the end of the run.
/// `outages-runtime` counts every episode regardless.
pub const OUTAGE_EPISODES_WRITTEN: usize = 10;

/// How often a subscription's held-back outage episodes are summarised.
pub const OUTAGE_SUMMARY_NS: u64 = 60_000_000_000;

/// One subscription's outage episodes past [`OUTAGE_EPISODES_WRITTEN`].
#[derive(Debug, Default)]
struct OutageCap {
    /// Episodes reported by the monitor.
    episodes: usize,
    /// Episodes an on-time take has ended.
    closed: usize,
    /// Episodes held back since the last summary.
    held: usize,
    /// The longest of those that has ended, ns.
    held_longest_ns: u64,
    /// When the last summary was written.
    last_summary_ns: u64,
}

impl OutageCap {
    /// The monitor reported an episode: whether to write it.
    fn report(&mut self) -> bool {
        self.episodes += 1;
        if self.episodes <= OUTAGE_EPISODES_WRITTEN {
            return true;
        }
        self.held += 1;
        false
    }

    /// Episodes the monitor's takes ended, with their lengths, in order.
    fn closed(&mut self, lengths: Vec<u64>) {
        for len in lengths {
            self.closed += 1;
            if self.closed > OUTAGE_EPISODES_WRITTEN {
                self.held_longest_ns = self.held_longest_ns.max(len);
            }
        }
    }
}

#[derive(Debug, Clone, Copy)]
#[allow(dead_code)] // history/liveliness/depth currently observed but not yet checked (36.3 follow-up)
struct QosSnapshot {
    reliability: i32,
    durability: i32,
    history: i32,
    liveliness: i32,
    depth: u32,
}

/// ROS 2 managed-node lifecycle state. Mirrors the values from
/// `lifecycle_msgs/msg/State` (only the four primary states; transition
/// states like Configuring/Activating are not used here — observers
/// only care about steady-state).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LifecycleState {
    /// Default before any transition event observed. Non-lifecycle
    /// nodes implicitly stay here forever; lifecycle nodes are
    /// promoted by the transition-event subscriber once observed.
    #[default]
    Unknown,
    Unconfigured,
    Inactive,
    /// Steady-state operational. Rate/age/latency rules apply only when
    /// the node is here.
    Active,
    Finalized,
}

/// The first finding of a kind, for whoever polls it. No lock: the engine may
/// run at real-time priority and its readers do not.
pub type FirstFinding = Arc<OnceLock<String>>;

/// The runtime rule engine. One per `play_launch` invocation.
/// Topics whose publishers the launch's selection switched off (phase 106),
/// shared between the web UI's Apply and the rule engine.
pub type AbsentTopics = Arc<std::sync::RwLock<std::collections::HashSet<String>>>;

/// A chain output waiting for its input publish to be read (#82).
#[derive(Debug, Clone)]
struct HeldOutput {
    chain: String,
    input_hash: u64,
    stamp: u64,
    output_fqn: String,
    ts: u64,
}

/// An event chain's inputs waiting for an output carrying their stamp
/// (#83): (stamp, input publish time), oldest first. Judged only once the
/// chain is armed, by its first matched instance, since a chain that does
/// not carry stamps would otherwise miss every time.
#[derive(Debug, Default)]
struct ChainDeadlines {
    armed: bool,
    pending: std::collections::VecDeque<(u64, u64)>,
    /// Per input topic (its hash), the first publish of each stamp no output
    /// has answered yet (#363): an output carrying the stamp answers every
    /// publish of it on that input, and meets the earliest, so its latency
    /// runs from here. Unlike `pending`, an entry stays past its deadline,
    /// for the late output that answers it, and fan-in chains keep it too:
    /// a stamp of an input their output never carries only ages out.
    first_pub: HashMap<u64, StampTimes>,
    /// Per input topic, the stamps an output has answered: a later output of
    /// one is timed from the stamp's latest publish. An output whose stamp
    /// is in neither map lost its first publish (evicted past
    /// `StampTimes::CAPACITY`, or published before the chain could track
    /// it), so its latency could read too low and is not judged.
    answered: HashMap<u64, StampTimes>,
    /// Per input topic, unanswered stamps evicted from `first_pub`: a later
    /// publish of one is not its first, so it is not recorded as such.
    lost: HashMap<u64, StampTimes>,
}

/// Held chain outputs kept at most; the oldest is dropped beyond it.
const HELD_OUTPUTS_MAX: usize = 4096;

/// The latest publishes kept per output topic of a timeout reaction chain
/// (#187). A call's window `[T_last, T_last + R]` is judged within one
/// sweep of its end, so only a topic publishing faster than this many per
/// window could push an output out before it is read.
const CALL_OUTPUTS_KEPT: usize = 1024;

pub struct RuleEngine {
    view: Arc<ContractView>,
    /// Phase 73 — live fault detection and reaction, one per hazard.
    hazards: Vec<HazardRuntime>,
    /// Phase 75 — which guarded topics are currently silent, and which modes
    /// have already been reported lost (so a transition reports once, not
    /// once per event).
    silent_topics: std::collections::HashSet<String>,
    modes_lost: std::collections::HashSet<String>,
    /// Phase 102 M2 — value functions, active levels and their commands.
    levels: levels::Levels,
    /// The value-lost functions `recheck_modes` last judged with.
    value_lost_seen: std::collections::HashSet<String>,
    mode: EnforceMode,
    /// Map topic_hash → resolved FQN, built from the manifest index at
    /// startup so we don't have to hash on every event.
    topic_hash_to_fqn: HashMap<u64, String>,
    /// Per-topic runtime aggregation, keyed by topic_hash.
    state: HashMap<u64, TopicRuntimeState>,
    /// Lifecycle nodes declared in the manifest tree (FQN set).
    /// Non-lifecycle nodes are treated as always Active and never
    /// looked up in `lifecycle_state`.
    lifecycle_nodes: HashMap<String, bool>,
    /// Observed lifecycle state per node FQN, populated by the
    /// transition-event subscriber task (36.6.1 wiring). Nodes absent
    /// from the map default to `Unknown` — checks are conservatively
    /// suppressed for known-lifecycle nodes in Unknown state until the
    /// first transition is observed.
    lifecycle_state: HashMap<String, LifecycleState>,
    sink: Sink,
    log_dir: PathBuf,
    /// Count of violations seen, of every severity.
    pub violation_count: u64,
    /// Hashes of the node FQNs a contract describes
    /// (`ContractView::contracted_nodes`), as `EndpointOwner` carries them.
    contracted_node_hashes: HashSet<u64>,
    /// Endpoint handle -> owning node's hash, from the `EndpointOwner`
    /// event that precedes the endpoint's init; taken at the init.
    endpoint_owner: HashMap<u64, u64>,
    /// (topic hash, endpoint handle) -> its owning node's hash, kept from
    /// the endpoint's init, so a publish or take is judged by its own
    /// endpoint's declaration (register K15).
    handle_owner: HashMap<(u64, u64), u64>,
    /// Node hash -> its container, for each composable that runs with
    /// rclcpp's intra-process transport in a process it shares
    /// ([`Self::with_intra_process`], #95).
    intra_process: HashMap<u64, String>,
    /// The sample id of the Publish or Take being observed, for a type
    /// without a stamp (#329, `interception::sample`).
    sample: Option<crate::interception::sample::SampleTag>,
    /// (topic hash, subscription handle) whose takes interception cannot
    /// all see: an intra-process publisher of its topic is in its process.
    /// No subscriber rule judges it (#95).
    /// An event chain's outage at its end, on fresh data (#269).
    chain_outage: chain_outage::Book,
    /// `depends_on` (rlm v0.3.48, #259): who took what, what was sent.
    depends: depends_on::Watch,
    blind_subs: HashSet<(u64, u64)>,
    /// Subscriptions fed in process, waiting for rclcpp's tracepoints to bind
    /// them (#364 W2): `(topic, handle) -> (created at, instance)`. Bound,
    /// they are judged on their intra-process deliveries; not bound within
    /// [`INTRA_BIND_WAIT_NS`], they are unverified.
    awaiting_bind: HashMap<(u64, u64), (u64, Option<u32>)>,
    /// Intra-process deliveries, paired first in, first out, keyed
    /// `(topic hash, handle)`.
    intra: crate::interception::intra::IntraBook,
    /// While a synthesized intra-process take is judged: the publish it is
    /// timed from, `None` when no hand-over was paired with it (then it is
    /// not timed, as a take with no stamp).
    intra_published: Option<Option<(u64, Option<u64>)>>,
    /// A key no stamp or sample id takes, per intra-process delivery.
    intra_seq: u64,
    /// Creation counting (rlm register K36): what each contracted node
    /// declares, how many of each it created, and which nodes have spun.
    creations: creation::Creations,
    /// Service hash -> FQN, for the services some server's contract states
    /// a `min_interarrival` on (register K21).
    service_hash_to_fqn: HashMap<u64, String>,
    /// (service hash, server handle) -> the server's node hash, from
    /// `ServiceServerInit`.
    server_owner: HashMap<(u64, u64), u64>,
    /// `(service hash, client id)` -> FNV-1a of its node's FQN.
    client_owner: HashMap<(u64, u64), u64>,
    /// `max-response-runtime` and the client timeout observation
    /// (play_launch #138, #139).
    calls: call_response::CallResponseBook,
    /// (service hash, server handle) -> its request arrivals.
    server_arrivals: HashMap<(u64, u64), timing::ArrivalMonitor>,
    /// Node FQNs by hash, from `NodeNameDeclared` chunks (phase 102 M2), so
    /// a finding about an endpoint can name its node.
    node_names: HashMap<u64, String>,
    node_name_chunks: HashMap<u64, TopicNameAssembly>,
    /// `(topic, owner hash)` publisher findings already reported.
    publisher_reported: HashSet<(String, u64)>,
    /// Shared flag flipped on the first violation at or above
    /// `strict_threshold` in Strict mode. Owners hold a `clone()` of the
    /// `Arc` and poll it to trigger shutdown. Below the threshold a
    /// violation is logged and recorded but does not end a strict run
    /// (issue #0032).
    pub strict_violated: Arc<AtomicBool>,
    /// The severity at which a violation trips `strict_violated`. Default
    /// `Error`: the warning class exists for claims the launch tree cannot
    /// settle (`graph-deviation-runtime`). `--strict-on warning` lowers it.
    strict_threshold: Severity,
    /// `"<rule_id> on <fqn>"` of the first violation that tripped strict
    /// mode, for the exit message.
    first_strict_violation: FirstFinding,
    /// Phase 106 W3: the first error-severity finding in any mode, for
    /// `--fail-on contract`.
    first_error: FirstFinding,
    /// Phase 106: topics every publisher of which is Excluded. Their silence
    /// is the selection's doing, so it detects no hazard and holds no level
    /// to account ("not in this run").
    absent_topics: AbsentTopics,
    /// The engine's copy, renewed at each tick when nobody writes the shared
    /// one, so that a web request never makes the monitor wait.
    absent_now: std::collections::HashSet<String>,
    /// Tracked once per `rule_id+fqn` to suppress repeated identical
    /// violations from spamming the log.
    seen: HashMap<(String, String), u64>,
    /// `CLOCK_REALTIME - CLOCK_MONOTONIC`, ns, read when the engine starts:
    /// turns a publish's monotonic time into the wall-clock time a
    /// `header.stamp` is written in, for `source-latency-runtime`.
    realtime_offset_ns: i128,
    /// The run has ended and every ring is drained ([`Self::finish`]): no
    /// event is still on its way, so nothing waits for one (#81).
    all_read: bool,
    /// Every ring has been read up to this instant: the start of the last
    /// complete sweep, which [`Self::tick`] is called with (#33).
    read_to_ns: u64,
    /// Event chain -> the spread of its observed latencies (`max_jitter`).
    chain_jitter: HashMap<String, timing::JitterSpread>,
    /// `route: earliest` event chain -> the input stamps whose first output
    /// was judged (rlm v0.3.54): a later output carrying the same stamp came
    /// by a slower route and is not the chain's. The last
    /// [`EARLIEST_STAMPS_KEPT`] stamps per chain.
    chain_first_out: HashMap<String, std::collections::VecDeque<u64>>,
    /// Chain outputs read before the input publish carrying their stamp
    /// (another process's ring, later in the same sweep): judged when that
    /// publish is read, or dropped after [`drop::SETTLE_NS`] (#82). Which
    /// ring is read first is not a fact of the trace.
    held_chain_outputs: std::collections::VecDeque<HeldOutput>,
    /// Each event chain's stamped inputs still waiting for an output, so a
    /// missing output is a violation at its deadline (#83).
    chain_deadlines: HashMap<String, ChainDeadlines>,
    /// Event chain name -> its deadline-miss window (register K13).
    chain_miss: HashMap<String, timing::MissMonitor>,
    /// (topic hash, subscription handle) -> its `max_outage` /
    /// `availability` monitor (rlm v0.3.48, register K35), from the
    /// subscription's creation.
    outages: HashMap<(u64, u64), SubOutage>,
    /// (topic hash, subscription handle) -> its `transport-runtime` monitor
    /// (play_launch #141), for a subscriber whose hop crosses a link that
    /// can be timed.
    transport: HashMap<(u64, u64), transport::TransportSub>,
    /// (topic hash, subscription handle) -> its `late-take` monitor
    /// (#327): each take timed against the subscriber's own `max_latency`,
    /// reported as information, never as a violation.
    late: HashMap<(u64, u64), transport::TransportSub>,
    /// `publish-age-runtime`: takes waiting for their publish, and each
    /// subscriber's violation cap.
    publish_age: publish_age::PublishAgeBook,
    /// (service hash, client id) -> the client's ref and its calls under
    /// `on-timeout-runtime` (K52).
    on_timeout: HashMap<(u64, u64), (String, Vec<call_timeout::Track>)>,
    /// The publishes on each output topic of a client's timeout reaction
    /// chain, latest [`CALL_OUTPUTS_KEPT`], for `on-timeout-runtime` (#187).
    /// Keyed by every such topic from the start, so a publish elsewhere
    /// costs one lookup.
    call_outputs: HashMap<String, std::collections::VecDeque<u64>>,
    /// The monitor sweep in progress (#148); `None` for an engine driven
    /// directly.
    detection: Option<SweepDetection>,
    /// `path-latency-runtime`: takes and timer publishes per thread, the
    /// timers of timer paths, and each path's violation cap.
    path_latency: path_latency::PathLatencyBook,
    path_latency_caps: HashMap<usize, cap::Cap>,
    /// A path's `miss` window over its jobs (#278).
    path_miss: HashMap<usize, drop::LossWindow>,
    /// Event chain name -> (outputs seen, whether any output carried a
    /// stamp an input publish had). A chain whose output never carries an
    /// input's stamp cannot be judged, which is said once (register K23).
    chain_stamps: HashMap<String, (u32, bool)>,
    /// Buffer for in-flight `TopicNameDeclared` chunks keyed by
    /// topic_hash. Each entry holds the expected `total_chunks` and the
    /// chunks received so far. On completion the assembled FQN is
    /// inserted into `discovered_names` for use by violation messages.
    topic_name_chunks: HashMap<u64, TopicNameAssembly>,
    /// Runtime-discovered topic FQNs (one entry per unique topic_hash
    /// announced by the .so). Used only to render nicer messages —
    /// kept SEPARATE from `topic_hash_to_fqn` so the membership check
    /// for graph-deviation-runtime continues to reflect manifest
    /// declarations only.
    discovered_names: HashMap<u64, String>,
    /// Per-topic_hash reassembly buffer for `TypeNameDeclared` chunks.
    /// Distinct from `topic_name_chunks` because both event kinds key
    /// on `topic_hash` and a single topic emits both a name and a type.
    type_name_chunks: HashMap<u64, TopicNameAssembly>,
    /// Runtime-discovered msg-type identity per topic_hash. Dumped to
    /// `play_log/<ts>/discovered_topic_types.tsv` on flush.
    discovered_types: HashMap<u64, String>,
}

// `TopicNameAssembly` (multi-chunk string reassembly) and
// `decode_topic_name_chunk` live in `crate::interception` — shared with
// the frontier/stats `NameCatalog` (Phase 42.0), since both decode the
// same `TopicNameDeclared`/`TypeNameDeclared` wire chunk format.

impl RuleEngine {
    pub fn new(view: Arc<ContractView>, mode: EnforceMode, log_dir: &std::path::Path) -> Self {
        let path_latency = path_latency::PathLatencyBook::new(&view.path_latency);
        let call_outputs = view
            .cli_on_timeout
            .values()
            .flat_map(|w| w.outputs.iter().cloned())
            .map(|t| (t, std::collections::VecDeque::new()))
            .collect();
        // Precompute topic_hash → FQN map for fast event lookup.
        // Include declared topics, external ones (`external:`) too, so the
        // graph-deviation-runtime check (36.5) doesn't flag externally
        // wired channels.
        // A service is watched where a server states `min_interarrival` or
        // `max_response`, or a client a `timeout` (#138, #139).
        let service_hash_to_fqn: HashMap<u64, String> = view
            .service_servers
            .iter()
            .filter(|(fqn, servers)| {
                servers.iter().any(|s| {
                    view.srv_arrival.contains_key(s) || view.srv_max_response_ms.contains_key(s)
                }) || view
                    .service_clients
                    .get(*fqn)
                    .is_some_and(|c| c.iter().any(|r| view.cli_timeout_ms.contains_key(r)))
            })
            .map(|(fqn, _)| (fnv1a(fqn.as_bytes()), fqn.clone()))
            .collect();
        let mut topic_hash_to_fqn: HashMap<u64, String> = view
            .topics
            .keys()
            .map(|fqn| (fnv1a(fqn.as_bytes()), fqn.clone()))
            .collect();
        for fqn in &view.externals {
            topic_hash_to_fqn
                .entry(fnv1a(fqn.as_bytes()))
                .or_insert_with(|| fqn.clone());
        }
        // Issue #0032: every node's `/rosout` and `/parameter_events`
        // publishers exist before user code runs; they are not deviations
        // from any launch tree.
        for fqn in RCL_INTERNAL_TOPICS {
            topic_hash_to_fqn
                .entry(fnv1a(fqn.as_bytes()))
                .or_insert_with(|| fqn.to_string());
        }

        // Lifecycle nodes (Phase 36.6): rate/age/latency rules gate on
        // observed lifecycle state.
        let lifecycle_nodes: HashMap<String, bool> = view
            .lifecycle_nodes
            .iter()
            .map(|f| (f.clone(), true))
            .collect();

        let creations = creation::Creations::new(&view);
        let contracted_node_hashes = view
            .contracted_nodes
            .iter()
            .map(|n| fnv1a(n.as_bytes()))
            .collect();

        Self {
            hazards: view
                .hazards
                .iter()
                .map(|_| HazardRuntime::default())
                .collect(),
            silent_topics: std::collections::HashSet::new(),
            modes_lost: std::collections::HashSet::new(),
            levels: levels::Levels::default(),
            value_lost_seen: std::collections::HashSet::new(),
            view,
            mode,
            topic_hash_to_fqn,
            state: HashMap::new(),
            lifecycle_nodes,
            lifecycle_state: HashMap::new(),
            sink: Sink::Here(sink::Writer::new(log_dir)),
            log_dir: log_dir.to_path_buf(),
            violation_count: 0,
            contracted_node_hashes,
            endpoint_owner: HashMap::new(),
            handle_owner: HashMap::new(),
            intra_process: HashMap::new(),
            sample: None,
            blind_subs: HashSet::new(),
            awaiting_bind: HashMap::new(),
            intra: Default::default(),
            intra_published: None,
            intra_seq: 0,
            chain_outage: chain_outage::Book::default(),
            depends: depends_on::Watch::default(),
            creations,
            service_hash_to_fqn,
            server_owner: HashMap::new(),
            client_owner: HashMap::new(),
            calls: call_response::CallResponseBook::default(),
            server_arrivals: HashMap::new(),
            node_names: HashMap::new(),
            node_name_chunks: HashMap::new(),
            publisher_reported: HashSet::new(),
            strict_violated: Arc::new(AtomicBool::new(false)),
            strict_threshold: Severity::Error,
            first_strict_violation: FirstFinding::default(),
            first_error: FirstFinding::default(),
            absent_topics: AbsentTopics::default(),
            absent_now: Default::default(),
            seen: HashMap::new(),
            realtime_offset_ns: realtime_minus_monotonic_ns(),
            all_read: false,
            read_to_ns: 0,
            chain_jitter: HashMap::new(),
            chain_first_out: HashMap::new(),
            held_chain_outputs: std::collections::VecDeque::new(),
            chain_deadlines: HashMap::new(),
            chain_stamps: HashMap::new(),
            outages: HashMap::new(),
            transport: HashMap::new(),
            late: HashMap::new(),
            publish_age: publish_age::PublishAgeBook::default(),
            on_timeout: HashMap::new(),
            call_outputs,
            detection: None,
            path_latency,
            path_latency_caps: HashMap::new(),
            path_miss: HashMap::new(),
            chain_miss: HashMap::new(),
            topic_name_chunks: HashMap::new(),
            discovered_names: HashMap::new(),
            type_name_chunks: HashMap::new(),
            discovered_types: HashMap::new(),
        }
    }

    /// Update the observed lifecycle state of a node. Called by the
    /// transition-event subscriber task (36.6.1) when a node publishes
    /// to `<node>/transition_event`.
    pub fn set_lifecycle_state(&mut self, node_fqn: &str, state: LifecycleState) {
        self.sink.note(Note::Debug(format!(
            "[runtime] lifecycle: {} → {:?}",
            node_fqn, state
        )));
        self.lifecycle_state.insert(node_fqn.to_string(), state);
    }

    /// Iterate over the FQNs of every lifecycle node declared in the
    /// loaded manifest tree. Used by the replay command to wire up the
    /// transition-event subscriber.
    pub fn lifecycle_node_fqns(&self) -> Vec<String> {
        self.lifecycle_nodes.keys().cloned().collect()
    }

    /// Returns true if the node's runtime rules should be enforced
    /// right now. Non-lifecycle nodes always return true. Lifecycle
    /// nodes return true only when their observed state is `Active`.
    fn is_node_enforceable(&self, node_fqn: &str) -> bool {
        if !self.lifecycle_nodes.contains_key(node_fqn) {
            return true;
        }
        matches!(
            self.lifecycle_state
                .get(node_fqn)
                .copied()
                .unwrap_or_default(),
            LifecycleState::Active
        )
    }

    /// Shared handle to the strict-violation flag. Owner holds this
    /// `Arc` and polls it to detect when a violation has tripped strict
    /// mode and shutdown should be triggered.
    pub fn strict_violated_handle(&self) -> Arc<AtomicBool> {
        Arc::clone(&self.strict_violated)
    }

    /// Shared handle to the name of the first violation that tripped
    /// strict mode (`"<rule_id> on <fqn>"`), `None` until one has.
    pub fn first_strict_violation_handle(&self) -> FirstFinding {
        Arc::clone(&self.first_strict_violation)
    }

    /// Share the set of topics the selection silenced (phase 106).
    /// The composables that run with rclcpp's intra-process transport in a
    /// process they share (#95), as node FQN -> container, from the model's
    /// `extra_args` (`ros_launch_resolve::ros::intra_process::composables`). Empty under `isolated`,
    /// where each composable is a process of its own and the transport
    /// finds no peer.
    pub fn with_intra_process(mut self, nodes: HashMap<String, String>) -> Self {
        self.note_intra_process_chains(&nodes);
        self.intra_process = nodes
            .into_iter()
            .map(|(node, container)| (fnv1a(node.as_bytes()), container))
            .collect();
        self
    }

    /// An event chain whose input is delivered over rclcpp's intra-process
    /// transport (#364 W1): a publisher and a subscriber of the input run
    /// with it in one container, so interception sees neither the publish
    /// nor the take and the chain's input stamp is never seen. Without this
    /// such a chain was silently absent from the run's verdicts (no output
    /// matched, and with outputs never published, not even
    /// `latency-unverified` fired). It is said once, at the start, as
    /// `latency-unverified` naming the input; never a violation.
    fn note_intra_process_chains(&mut self, nodes: &HashMap<String, String>) {
        use ros_launch_resolve::ros::intra_process::input_delivered_in_process;
        let mut found: Vec<(String, String, String)> = Vec::new();
        for sp in &self.view.scope_paths {
            if sp.max_latency_ms.is_none() && sp.max_jitter_ms.is_none() {
                continue;
            }
            let ends = |t: &str, publishers: bool| {
                self.view.topics.get(t).map_or_else(Vec::new, |v| {
                    if publishers {
                        v.publishers.clone()
                    } else {
                        v.subscribers.clone()
                    }
                })
            };
            if let Some((topic, container)) = input_delivered_in_process(
                &sp.input_topics,
                |t| ends(t, true),
                |t| ends(t, false),
                nodes,
            ) {
                found.push((sp.name.clone(), topic, container));
            }
        }
        for (name, topic, container) in found {
            if self
                .seen
                .insert(("latency-unverified".to_string(), name.clone()), 0)
                .is_none()
            {
                self.sink.note(Note::Warn(format!(
                    "[runtime] event chain '{name}': its input {topic} is delivered over \
                     rclcpp's intra-process transport in container '{container}', which \
                     bypasses rcl: no stamp of it is seen (rclcpp's intra-process tracepoints \
                     carry the delivery's times, not its message), so the chain's max_latency \
                     and max_jitter are unverified at run time (latency-unverified)"
                )));
            }
        }
    }

    pub fn with_absent_topics(mut self, topics: AbsentTopics) -> Self {
        self.absent_topics = topics;
        self.renew_absent();
        self
    }

    fn not_in_run(&self, topic: &str) -> bool {
        self.absent_now.contains(topic)
    }

    fn renew_absent(&mut self) {
        if let Ok(shared) = self.absent_topics.try_read()
            && *shared != self.absent_now
        {
            self.absent_now.clone_from(&shared);
        }
    }

    /// Hand every verdict and log line to another thread from here on.
    pub fn divert(&mut self) -> Option<(std::sync::mpsc::Receiver<Note>, sink::Writer)> {
        self.sink.divert()
    }

    /// The first error-severity finding, whatever the mode (phase 106 W3).
    pub fn first_error_handle(&self) -> FirstFinding {
        Arc::clone(&self.first_error)
    }

    /// Lower (or restate) the severity at which a violation ends a strict
    /// run: `--strict-on warning|error`.
    pub fn with_strict_threshold(mut self, threshold: Severity) -> Self {
        self.strict_threshold = threshold;
        self
    }

    /// Observe one interception event. Cheap and non-blocking — runs
    /// on the monitor thread.
    pub fn observe(&mut self, event: &InterceptionEvent) {
        self.observe_tagged(event, None);
    }

    /// [`Self::observe`] with the sample id the monitor took out of an
    /// unstamped Publish or Take (#329). A withdrawn publish (its call
    /// failed) is no publish: it only takes its id back.
    pub fn observe_tagged(
        &mut self,
        event: &InterceptionEvent,
        sample: Option<crate::interception::sample::SampleTag>,
    ) {
        if matches!(self.mode, EnforceMode::Off) {
            return;
        }
        if let Some(tag) = sample
            && tag.status.withdrawn()
        {
            if let Some(st) = self.state.get_mut(&event.topic_hash) {
                st.loss.publish_sample(tag, event.monotonic_ns);
            }
            return;
        }
        self.sample = sample;
        if self.intra_event(event) {
            return;
        }
        // Per-endpoint attribution for `endpoint_stats.json`. These carry a
        // NODE hash in `topic_hash`, which must not create topic state below.
        if matches!(event.kind, EventKind::EndpointOwner) {
            self.endpoint_owner.insert(event.handle, event.topic_hash);
        }
        if matches!(event.kind, EventKind::NodeNameDeclared) {
            let (idx, total, n, buf) = decode_topic_name_chunk(event);
            let entry = self
                .node_name_chunks
                .entry(event.topic_hash)
                .or_insert_with(|| TopicNameAssembly::new(total.max(1)));
            if entry.total != total.max(1) {
                *entry = TopicNameAssembly::new(total.max(1));
            }
            entry.add(idx, &buf[..n]);
            if let Some(name) = entry.assembled() {
                self.node_names.entry(event.topic_hash).or_insert(name);
                self.node_name_chunks.remove(&event.topic_hash);
            }
            return;
        }
        if matches!(event.kind, EventKind::FieldValue) {
            self.observe_field(event);
            return;
        }
        if matches!(event.kind, EventKind::Publish)
            && let Some(fqn) = self.topic_hash_to_fqn.get(&event.topic_hash)
            && self.view.modes.iter().any(|m| m.commands.contains_key(fqn))
        {
            let fqn = fqn.clone();
            self.levels.note_publish(&fqn, event.monotonic_ns);
        }
        if matches!(event.kind, EventKind::Publish)
            && !self.call_outputs.is_empty()
            && let Some(fqn) = self.topic_hash_to_fqn.get(&event.topic_hash)
            && let Some(q) = self.call_outputs.get_mut(fqn)
        {
            if q.len() >= CALL_OUTPUTS_KEPT {
                q.pop_front();
            }
            q.push_back(event.monotonic_ns);
        }
        if matches!(event.kind, EventKind::FirstSpin) {
            // `topic_hash` is the NODE's hash: no topic state.
            for f in self
                .creations
                .first_spin(event.topic_hash, event._pad[0] == 1)
            {
                self.emit_creation(f, event.monotonic_ns);
            }
            return;
        }
        if matches!(
            event.kind,
            EventKind::EndpointOwner
                | EventKind::NodeNameDeclared
                // Phase 95: calls are keyed by service, not topic; the
                // interception task pairs them (`interception::calls`).
                | EventKind::ServiceClientInit
                | EventKind::ServiceServerInit
                | EventKind::ServiceRequestSent
                | EventKind::ServiceRequestTaken
                | EventKind::ServiceResponseSent
                | EventKind::ServiceResponseTaken
        ) {
            // A server's or client's creation, with its node in `cpu_ns`
            // (register K36, #69).
            let kind = match event.kind {
                EventKind::ServiceServerInit => Some(creation::Kind::Srv),
                EventKind::ServiceClientInit => Some(creation::Kind::Cli),
                _ => None,
            };
            if let Some(kind) = kind
                && event.cpu_ns != 0
                && let (_, Some(f)) = self.creations.instance(
                    event.cpu_ns,
                    kind,
                    event.topic_hash,
                    event.monotonic_ns,
                )
            {
                self.emit_creation(f, event.monotonic_ns);
            }
            self.observe_service(event);
            return;
        }
        self.observe_hazards(event);

        match event.kind {
            EventKind::Publish => {
                self.check_source_latency(event);
                self.settle_publish_age(event);
                self.path_latency_publish(event);
            }
            EventKind::Take => {
                self.check_external_source_latency(event);
                self.check_publish_age(event);
                self.path_latency_take(event);
            }
            EventKind::JobEnd if event._pad[0] == crate::interception::measure::TIMER_TRIGGER => {
                self.path_latency_timer_job(event);
            }
            EventKind::JobEnd => self
                .path_latency
                .callback_ended(event.tid, event.monotonic_ns),
            _ => {}
        }
        // #201: these carry no topic in `topic_hash` (a callback's elapsed
        // time, a lock site, a field index, a TF pair ...). Topic state made
        // for one of them is a new entry per distinct value, which every
        // tick then walks: with one per callback, the monitor's cost grew
        // with the length of the run.
        if matches!(
            event.kind,
            EventKind::TfEdge
                | EventKind::TfFramesDeclared
                | EventKind::LifecycleTransition
                | EventKind::FieldValue
                | EventKind::JobEnd
                | EventKind::EmptyWake
                | EventKind::IntraBind
                | EventKind::IntraEnqueue
                | EventKind::IntraTake
                | EventKind::IntraWithdraw
                | EventKind::LockHolds
                | EventKind::LockSite
        ) {
            return;
        }
        self.note_chain_end_take(event);
        self.check_depends_on(event);
        let mut transport_found: Vec<((u64, u64), transport::Timed, u64)> = Vec::new();
        let mut late_found: Vec<((u64, u64), transport::Timed, u64)> = Vec::new();
        let entry = self.state.entry(event.topic_hash).or_default();
        match event.kind {
            EventKind::Publish => {
                match self.sample {
                    Some(tag) => entry.loss.publish_sample(tag, event.monotonic_ns),
                    None => entry.loss.publish(
                        (event.stamp_sec != 0 || event.stamp_nanosec != 0)
                            .then(|| pack_stamp(event.stamp_sec, event.stamp_nanosec)),
                        event.monotonic_ns,
                    ),
                }
                // The key a take finds this publish by: its stamp, or for a
                // type without one its sample id (#349).
                let pub_key = if event.stamp_sec != 0 || event.stamp_nanosec != 0 {
                    entry.latest_stamp_sec = event.stamp_sec;
                    entry.latest_stamp_nanosec = event.stamp_nanosec;
                    let stamp_key = pack_stamp(event.stamp_sec, event.stamp_nanosec);
                    entry
                        .last_pub_for_stamp
                        .insert(stamp_key, event.monotonic_ns);
                    Some(stamp_key)
                } else {
                    match self.sample {
                        Some(tag)
                            if tag.status == crate::interception::sample::Status::Identified =>
                        {
                            entry
                                .last_pub_for_sample
                                .insert(tag.key(), event.monotonic_ns);
                            Some(tag.key())
                        }
                        _ => None,
                    }
                };
                if let Some(stamp_key) = pub_key {
                    // A take of this stamp read before its publish waits
                    // for it: its on-time verdict is known now.
                    for (_, o) in self
                        .outages
                        .iter_mut()
                        .filter(|((th, _), _)| *th == event.topic_hash)
                    {
                        for p in o
                            .pending
                            .iter_mut()
                            .filter(|p| p.0 == stamp_key && p.2.is_none())
                        {
                            let latency = p.1.saturating_sub(event.monotonic_ns);
                            p.2 = Some(o.late.map_or(Some(true), |b| b.on_time(latency)));
                        }
                    }
                    // transport-runtime: the takes waiting for this publish.
                    for (key, t) in self
                        .transport
                        .iter_mut()
                        .filter(|((th, _), _)| *th == event.topic_hash)
                    {
                        for (v, take_ns) in t.publish(stamp_key, event.monotonic_ns) {
                            transport_found.push((*key, v, take_ns));
                        }
                    }
                    // late-take: the takes waiting for this publish.
                    for (key, t) in self
                        .late
                        .iter_mut()
                        .filter(|((th, _), _)| *th == event.topic_hash)
                    {
                        for (v, take_ns) in t.publish(stamp_key, event.monotonic_ns) {
                            late_found.push((*key, v, take_ns));
                        }
                    }
                }
                // rate-hierarchy-runtime: the gap since this publisher's
                // previous publish, on every publish; a publisher that
                // stops altogether is caught by `tick`.
                let expected = !entry.unexpected;
                let gap = match entry.pub_last_ns.get_mut(&event.handle) {
                    Some(clock) => Some(clock.event(event.monotonic_ns, expected)),
                    None => {
                        entry
                            .pub_last_ns
                            .insert(event.handle, GapClock::new(event.monotonic_ns));
                        None
                    }
                };
                if let Some(gap) = gap {
                    drop_borrow(&mut self.state);
                    self.check_rate_gap(event.topic_hash, event.handle, gap, event.monotonic_ns);
                }
                drop_borrow(&mut self.state);
                for ((th, handle), v, take_ns) in std::mem::take(&mut transport_found) {
                    self.transport_judged(th, handle, v, take_ns);
                }
                for ((th, handle), v, take_ns) in std::mem::take(&mut late_found) {
                    self.late_judged(th, handle, v, take_ns);
                }
                self.check_max_rate(event.topic_hash, event.handle, true, event.monotonic_ns);
                // This publish may start an event chain's instance, whose
                // output is then due by its deadline (#83).
                if event.stamp_sec != 0 || event.stamp_nanosec != 0 {
                    self.note_chain_input(
                        event.topic_hash,
                        pack_stamp(event.stamp_sec, event.stamp_nanosec),
                        event.monotonic_ns,
                    );
                }
                // A chain output read before this input publish waited for
                // it (#82).
                if (event.stamp_sec != 0 || event.stamp_nanosec != 0)
                    && !self.held_chain_outputs.is_empty()
                {
                    self.release_held_outputs(
                        event.topic_hash,
                        pack_stamp(event.stamp_sec, event.stamp_nanosec),
                        event.monotonic_ns,
                    );
                }
                // max-latency-runtime: on every publish, check any
                // scope path whose output is this topic.
                drop_borrow(&mut self.state);
                self.check_max_latency(
                    event.topic_hash,
                    event.stamp_sec,
                    event.stamp_nanosec,
                    event.monotonic_ns,
                );
                // miss (register K13): this publish may start or end an
                // event chain's activation.
                if event.stamp_sec != 0 || event.stamp_nanosec != 0 {
                    self.observe_chain_miss(
                        event.topic_hash,
                        pack_stamp(event.stamp_sec, event.stamp_nanosec),
                        event.monotonic_ns,
                    );
                }
            }
            // A subscription fed partly over intra-process: what it takes
            // through rcl is not all it takes, so nothing is judged (#95).
            EventKind::Take if self.blind_subs.contains(&(event.topic_hash, event.handle)) => {}
            EventKind::Take => {
                // arrival_curve / min_interarrival at this subscription
                // (register K13).
                if let Some(curve) = self
                    .topic_hash_to_fqn
                    .get(&event.topic_hash)
                    .and_then(|fqn| {
                        let topic = self.view.topics.get(fqn)?;
                        arrival_bound(
                            &self.view,
                            &refs_of(
                                &self.handle_owner,
                                &topic.subscribers,
                                event.topic_hash,
                                event.handle,
                            ),
                        )
                    })
                {
                    let found = entry
                        .arrivals
                        .entry(event.handle)
                        .or_default()
                        .arrive(event.monotonic_ns, &curve);
                    if !found.is_empty() {
                        let fqn = self.topic_hash_to_fqn[&event.topic_hash].clone();
                        for v in found {
                            let message = match v {
                                timing::ArrivalViolation::Curve { burst, rate_hz } => format!(
                                    "topic '{fqn}': a subscriber took more messages in a window \
                                     than its arrival_curve ({rate_hz} Hz, burst {burst}) allows"
                                ),
                                timing::ArrivalViolation::Interarrival { gap_ns, min_ns } => {
                                    format!(
                                        "topic '{fqn}': two takes {:.2} ms apart, under the \
                                         declared min_interarrival ({:.2} ms)",
                                        gap_ns as f64 / 1e6,
                                        min_ns as f64 / 1e6
                                    )
                                }
                            };
                            self.emit_breach(
                                "arrival-curve-runtime".to_string(),
                                Severity::Error,
                                fqn.clone(),
                                message,
                                event.monotonic_ns,
                                Some(event.monotonic_ns),
                            );
                        }
                    }
                }
                let entry = self.state.entry(event.topic_hash).or_default();
                // sub.min_rate (register K13): the gap since this
                // subscription's previous take; one that stops taking
                // altogether is caught by `tick`.
                let expected = !entry.unexpected;
                let take_gap = match entry.take_last_ns.get_mut(&event.handle) {
                    Some(clock) => Some(clock.event(event.monotonic_ns, expected)),
                    None => {
                        entry
                            .take_last_ns
                            .insert(event.handle, GapClock::new(event.monotonic_ns));
                        None
                    }
                };
                let blind = match self.sample {
                    // An intra-process delivery: no publish of it is seen,
                    // so it settles no loss (`lossless` stays unverified).
                    _ if self.intra_published.is_some() => None,
                    Some(tag) => entry
                        .loss
                        .take_sample(event.handle, tag, event.monotonic_ns),
                    None => {
                        entry.loss.take(
                            event.handle,
                            (event.stamp_sec != 0 || event.stamp_nanosec != 0)
                                .then(|| pack_stamp(event.stamp_sec, event.stamp_nanosec)),
                            event.monotonic_ns,
                        );
                        None
                    }
                };
                let published = if let Some(intra) = self.intra_published {
                    intra
                } else if event.stamp_sec != 0 || event.stamp_nanosec != 0 {
                    let key = pack_stamp(event.stamp_sec, event.stamp_nanosec);
                    Some((key, entry.last_pub_for_stamp.get(&key).copied()))
                } else {
                    // A type without a stamp: paired by sample id where the
                    // take has one and its writer's ids are still the
                    // middleware's (#349); otherwise not timed.
                    match self.sample {
                        Some(tag)
                            if tag.status == crate::interception::sample::Status::Identified
                                && !entry.loss.is_unordered(tag.gid32) =>
                        {
                            Some((
                                tag.key(),
                                entry.last_pub_for_sample.get(&tag.key()).copied(),
                            ))
                        }
                        _ => None,
                    }
                };

                drop_borrow(&mut self.state);
                self.transport_take(
                    event.topic_hash,
                    event.handle,
                    published,
                    event.monotonic_ns,
                );
                self.late_take(
                    event.topic_hash,
                    event.handle,
                    published,
                    event.monotonic_ns,
                );

                // max_outage / availability (rlm v0.3.48): an on-time take
                // ends the subscription's current interval.
                drop_borrow(&mut self.state);
                self.outage_take(
                    event.topic_hash,
                    event.handle,
                    published,
                    event.monotonic_ns,
                );

                if let Some(gap) = take_gap {
                    drop_borrow(&mut self.state);
                    self.check_sub_rate_gap(
                        event.topic_hash,
                        event.handle,
                        gap,
                        event.monotonic_ns,
                    );
                }
                drop_borrow(&mut self.state);
                self.check_max_rate(event.topic_hash, event.handle, false, event.monotonic_ns);

                // lossless: settle publishes old enough to have been taken.
                drop_borrow(&mut self.state);
                if let Some(why) = blind {
                    self.note_unidentified(event.topic_hash, event.handle, why, event.monotonic_ns);
                }
                self.check_lossless(event.topic_hash, event.monotonic_ns);
            }
            EventKind::QosDeclaredPub => {
                let snap = QosSnapshot {
                    reliability: event._pad[0] as i32,
                    durability: event._pad[1] as i32,
                    history: event._pad[2] as i32,
                    liveliness: event.stamp_sec,
                    depth: event.stamp_nanosec,
                };
                entry.pub_qos.insert(event.handle, snap);
                drop_borrow(&mut self.state);
                self.check_qos_match(event.topic_hash, event.monotonic_ns);
            }
            EventKind::QosDeclaredSub => {
                let snap = QosSnapshot {
                    reliability: event._pad[0] as i32,
                    durability: event._pad[1] as i32,
                    history: event._pad[2] as i32,
                    liveliness: event.stamp_sec,
                    depth: event.stamp_nanosec,
                };
                entry.sub_qos.insert(event.handle, snap);
                drop_borrow(&mut self.state);
                self.check_qos_match(event.topic_hash, event.monotonic_ns);
            }
            EventKind::TopicNameDeclared => {
                // Reassemble multi-chunk topic-name announcement.
                let (idx, total, n, buf) = decode_topic_name_chunk(event);
                let entry = self
                    .topic_name_chunks
                    .entry(event.topic_hash)
                    .or_insert_with(|| TopicNameAssembly::new(total.max(1)));
                if entry.total != total.max(1) {
                    // Mismatched total — discard and restart. Should never
                    // happen since the .so sends a coherent sequence per
                    // topic_hash; treat defensively.
                    *entry = TopicNameAssembly::new(total.max(1));
                }
                entry.add(idx, &buf[..n]);
                if let Some(fqn) = entry.assembled() {
                    self.discovered_names.entry(event.topic_hash).or_insert(fqn);
                    self.topic_name_chunks.remove(&event.topic_hash);
                }
            }
            EventKind::TypeNameDeclared => {
                // Same chunk encoding as TopicNameDeclared but stores
                // into discovered_types for audit + contract backfill.
                let (idx, total, n, buf) = decode_topic_name_chunk(event);
                let entry = self
                    .type_name_chunks
                    .entry(event.topic_hash)
                    .or_insert_with(|| TopicNameAssembly::new(total.max(1)));
                if entry.total != total.max(1) {
                    *entry = TopicNameAssembly::new(total.max(1));
                }
                entry.add(idx, &buf[..n]);
                if let Some(type_id) = entry.assembled() {
                    self.discovered_types
                        .entry(event.topic_hash)
                        .or_insert(type_id);
                    self.type_name_chunks.remove(&event.topic_hash);
                }
            }
            EventKind::OfferedQosIncompatible | EventKind::RequestedQosIncompatible => {
                // Phase 36 DDS events: the DDS layer reported an
                // incompatible QoS match on this topic. Emit a
                // `qos-match-runtime` violation tagged with the source
                // side so operators can distinguish offered vs
                // requested incompatibility. The static check covers
                // declared QoS; this catches mismatches that only
                // surface once DDS discovery completes.
                drop_borrow(&mut self.state);
                self.emit_dds_qos_incompatible(event);
            }
            EventKind::OfferedDeadlineMissed | EventKind::RequestedDeadlineMissed => {
                drop_borrow(&mut self.state);
                self.emit_dds_deadline_missed(event);
            }
            EventKind::LivelinessLost | EventKind::LivelinessChanged => {
                drop_borrow(&mut self.state);
                self.emit_dds_liveliness(event);
            }
            EventKind::MessageLost => {
                drop_borrow(&mut self.state);
                self.emit_dds_message_lost(event);
            }
            EventKind::PublisherInit | EventKind::SubscriptionInit => {
                // Decode the runtime msg-type hash carried via the
                // overloaded stamp slots (Phase 36 consistency-runtime).
                // 0 = type unknown (introspection unavailable).
                let runtime_type_hash =
                    ((event.stamp_sec as u32 as u64) << 32) | (event.stamp_nanosec as u64);
                if runtime_type_hash != 0 {
                    entry
                        .endpoint_type_hash
                        .insert(event.handle, runtime_type_hash);
                    drop_borrow(&mut self.state);
                    self.check_consistency(event.topic_hash, runtime_type_hash, event.monotonic_ns);
                }

                // Phase 36.5: graph-deviation-runtime — fires when the
                // endpoint's topic hash isn't recognized by the manifest
                // tree (not under any `topics:`).
                // The endpoint is still created — this is the warn-only
                // half. Blocking (36.7) lives in the .so via
                // `rcl_publisher_init` hook returning RCL_RET_ERROR.
                // #0080: only a node some contract describes is under a
                // claim. An endpoint whose owner is known and is not such a
                // node is outside every contract, so its topic deviates
                // from nothing. An unknown owner (an interceptor that sends
                // no `EndpointOwner`) is still judged, as before.
                let owner = self.endpoint_owner.remove(&event.handle);
                if let Some(o) = owner {
                    self.handle_owner
                        .insert((event.topic_hash, event.handle), o);
                }
                let mut instance = None;
                if let Some(o) = owner {
                    let (index, finding) = self.creations.instance(
                        o,
                        if matches!(event.kind, EventKind::PublisherInit) {
                            creation::Kind::Pub
                        } else {
                            creation::Kind::Sub
                        },
                        event.topic_hash,
                        event.monotonic_ns,
                    );
                    instance = index;
                    if let Some(f) = finding {
                        drop_borrow(&mut self.state);
                        self.emit_creation(f, event.monotonic_ns);
                    }
                }
                if matches!(event.kind, EventKind::SubscriptionInit) {
                    drop_borrow(&mut self.state);
                    self.subscription_created(
                        event.topic_hash,
                        event.handle,
                        event.monotonic_ns,
                        instance,
                    );
                }
                if matches!(event.kind, EventKind::PublisherInit)
                    && let Some(o) = owner
                    && let Some(fqn) = self.topic_hash_to_fqn.get(&event.topic_hash).cloned()
                {
                    drop_borrow(&mut self.state);
                    self.judge_publisher(&fqn, o, event.monotonic_ns);
                }
                let uncontracted = owner.is_some_and(|o| !self.contracted_node_hashes.contains(&o));
                if !uncontracted && !self.topic_hash_to_fqn.contains_key(&event.topic_hash) {
                    let kind = if matches!(event.kind, EventKind::PublisherInit) {
                        "publisher"
                    } else {
                        "subscription"
                    };
                    // Prefer the reassembled FQN from the
                    // `TopicNameDeclared` chunks if one has arrived;
                    // otherwise fall back to the bare hash so the
                    // violation still records the endpoint.
                    let fqn = self
                        .discovered_names
                        .get(&event.topic_hash)
                        .cloned()
                        .unwrap_or_else(|| format!("(unknown hash {:#x})", event.topic_hash));
                    let message = format!(
                        "unknown topic at {kind} creation — no manifest declares '{fqn}' \
                         (hash {:#x}); declare it under `topics:` (`external: <side>` for an \
                         end outside the tree)",
                        event.topic_hash
                    );
                    self.emit_breach(
                        "graph-deviation-runtime".to_string(),
                        Severity::Warning,
                        fqn,
                        message,
                        event.monotonic_ns,
                        Some(event.monotonic_ns),
                    );
                }
            }
            EventKind::EndpointOwner | EventKind::NodeNameDeclared => {
                // Returned early above: no topic is involved.
            }
            EventKind::EndpointQos => {
                // The live Entities view's QoS; `qos-match-runtime` reads the
                // rmw-layer QosDeclared events and the DDS verdicts instead.
            }
            EventKind::TfEdge
            | EventKind::TfFramesDeclared
            | EventKind::LifecycleTransition
            | EventKind::FieldValue
            | EventKind::JobEnd
            | EventKind::EmptyWake
            | EventKind::IntraBind
            | EventKind::IntraEnqueue
            | EventKind::IntraTake
            | EventKind::IntraWithdraw
            | EventKind::LockHolds
            | EventKind::LockSite
            | EventKind::FirstSpin
            | EventKind::ServiceClientInit
            | EventKind::ServiceServerInit
            | EventKind::ServiceRequestSent
            | EventKind::ServiceRequestTaken
            | EventKind::ServiceResponseSent
            | EventKind::ServiceResponseTaken => {
                // TF edges for the Health page; no contract rule reads them.
            }
            EventKind::RingOverflowReport => {
                // Phase 42.0: ring-overflow drop-count telemetry, not a
                // manifest-relevant event. Aggregated by the
                // frontier/stats consumer (`interception::mod.rs`),
                // not by the RuleEngine.
            }
            EventKind::FrontierPublish => {
                // Phase 42.x: FrontierPlugin's advance-only publish
                // notification. Not used here — rate-hierarchy and
                // max-latency tracking above are already driven by the
                // unconditional `Publish` event (one per message, from
                // StatsPlugin). Before this event kind existed, both
                // plugins emitted plain `Publish` for every stamped
                // message, so this match arm's absence would have meant
                // the RuleEngine silently double-counted here too.
            }
        }
    }

    /// `qos-match-runtime` — DDS offered ≥ requested matrix on
    /// `reliability` and `durability`. Fires when a topic has both at
    /// least one pub and one sub observed.
    fn check_qos_match(&mut self, topic_hash: u64, ts: u64) {
        let Some(fqn) = self.topic_hash_to_fqn.get(&topic_hash).cloned() else {
            return;
        };
        let Some(st) = self.state.get(&topic_hash) else {
            return;
        };
        let pubs: Vec<_> = st.pub_qos.values().copied().collect();
        let subs: Vec<_> = st.sub_qos.values().copied().collect();
        if pubs.is_empty() || subs.is_empty() {
            return;
        }
        let mut to_emit: Vec<(String, Severity, String)> = Vec::new();
        for p in &pubs {
            for s in &subs {
                if !reliability_compat(p.reliability, s.reliability) {
                    to_emit.push((
                        "qos-match-runtime".to_string(),
                        Severity::Error,
                        format!(
                            "incompatible reliability on '{fqn}' at runtime: \
                             pub offers {} sub requests {}",
                            reliability_name(p.reliability),
                            reliability_name(s.reliability)
                        ),
                    ));
                }
                if !durability_compat(p.durability, s.durability) {
                    to_emit.push((
                        "qos-match-runtime".to_string(),
                        Severity::Error,
                        format!(
                            "incompatible durability on '{fqn}' at runtime: \
                             pub offers {} sub requests {}",
                            durability_name(p.durability),
                            durability_name(s.durability)
                        ),
                    ));
                }
            }
        }
        for (rule_id, severity, message) in to_emit {
            self.emit_breach(rule_id, severity, fqn.clone(), message, ts, Some(ts));
        }
    }

    /// The longest gap a publisher of `fqn` may leave between two
    /// publishes, ns: `1 / min_rate + tolerance` (contract-semantics.md 4.3,
    /// register K9). `None`: nothing declares a `min_rate`, or a publisher
    /// node is not enforceable now. `Some(Err(min_rate))`: the tolerance
    /// fact is missing, so the bound is unverified at run time.
    fn rate_gap_bound(&self, fqn: &str, topic_hash: u64, handle: u64) -> Option<Result<u64, f64>> {
        let topic = self.view.topics.get(fqn)?;
        let mut min_rate: Option<f64> = None;
        let mut tol_ms: Option<f64> = Some(0.0);
        for pub_ref in refs_of(&self.handle_owner, &topic.publishers, topic_hash, handle) {
            let Some(&rate) = self.view.pub_min_rate.get(pub_ref) else {
                continue;
            };
            let (node_fqn, _) = split_endpoint_ref(pub_ref)?;
            if !self.is_node_enforceable(&node_fqn) {
                return None;
            }
            // Several refs (an unattributed handle, or one node declaring
            // several publishers on the topic): the weakest bound, so no
            // publisher is judged by another's promise.
            min_rate = Some(min_rate.map_or(rate, |m: f64| m.min(rate)));
            tol_ms = match (tol_ms, self.view.pub_rate_tolerance_ms.get(pub_ref)) {
                (Some(t), Some(&j)) => Some(t.max(j)),
                _ => None,
            };
        }
        let rate = min_rate.filter(|r| *r > 0.0)?;
        Some(match tol_ms {
            Some(t) => Ok(((1e3 / rate + t) * 1e6) as u64),
            None => Err(rate),
        })
    }

    /// `max-rate-runtime` (4.3, rlm f7354ef): at most `1 + f·Δ` of an
    /// endpoint's events in any interval of length Δ, i.e. a token bucket of
    /// depth 1 at rate `f`: any two events at least `1 / f` apart, so two at
    /// one instant breach it. The events are a publisher's publishes
    /// (`publisher`), or one subscription instance's takes. Judged by the
    /// endpoint's own declaration; with the owner unknown, the most
    /// permissive among the topic's declared endpoints, and not at all if
    /// any of them states no `max_rate`.
    fn check_max_rate(&mut self, topic_hash: u64, handle: u64, publisher: bool, ts: u64) {
        let Some(fqn) = self.topic_hash_to_fqn.get(&topic_hash).cloned() else {
            return;
        };
        let Some(topic) = self.view.topics.get(&fqn) else {
            return;
        };
        let (declared, rates) = if publisher {
            (&topic.publishers, &self.view.pub_max_rate)
        } else {
            (&topic.subscribers, &self.view.sub_max_rate)
        };
        let refs = refs_of(&self.handle_owner, declared, topic_hash, handle);
        let mut rate: Option<f64> = None;
        for r in &refs {
            let Some(&hz) = rates.get(*r).filter(|hz| **hz > 0.0) else {
                return;
            };
            if let Some((node, _)) = split_endpoint_ref(r)
                && !self.is_node_enforceable(&node)
            {
                return;
            }
            rate = Some(rate.map_or(hz, |f: f64| f.max(hz)));
        }
        let Some(rate) = rate else {
            return;
        };
        let curve = timing::ArrivalCurve {
            rate_hz: None,
            burst: None,
            min_interarrival_ns: Some((1e9 / rate) as u64),
        };
        let st = self.state.entry(topic_hash).or_default();
        let monitors = if publisher {
            &mut st.pub_max_rate
        } else {
            &mut st.take_max_rate
        };
        let found = monitors.entry(handle).or_default().arrive(ts, &curve);
        for v in found {
            let timing::ArrivalViolation::Interarrival { gap_ns, min_ns } = v else {
                continue;
            };
            let (what, whose) = if publisher {
                ("publishes", "publisher")
            } else {
                ("takes", "subscription")
            };
            self.emit_breach(
                "max-rate-runtime".to_string(),
                Severity::Error,
                fqn.clone(),
                format!(
                    "topic '{fqn}': two {what} of one {whose} {:.3} ms apart, closer than \
                     1 / max_rate ({rate} Hz, {:.3} ms)",
                    gap_ns as f64 / 1e6,
                    min_ns as f64 / 1e6
                ),
                ts,
                Some(ts),
            );
        }
    }

    /// `rate-hierarchy-runtime` — a gap between two publishes of one
    /// publisher longer than `1 / min_rate + tolerance`.
    fn check_rate_gap(&mut self, topic_hash: u64, handle: u64, gap_ns: u64, ts: u64) {
        let Some(fqn) = self.topic_hash_to_fqn.get(&topic_hash).cloned() else {
            return;
        };
        match self.rate_gap_bound(&fqn, topic_hash, handle) {
            None => {}
            Some(Err(rate)) => self.note_rate_unverified(&fqn, rate, ts),
            Some(Ok(bound)) if gap_ns > bound => self.emit_breach(
                "rate-hierarchy-runtime".to_string(),
                Severity::Error,
                fqn.clone(),
                format!(
                    "topic '{fqn}': {:.1} ms passed between two publishes of one publisher, \
                     over the {:.1} ms its declared min_rate and timer jitter allow",
                    gap_ns as f64 / 1e6,
                    bound as f64 / 1e6
                ),
                ts,
                Some(ts.saturating_sub(gap_ns - bound)),
            ),
            Some(Ok(_)) => {}
        }
    }

    /// Without a tolerance fact the bound is unverified, never judged with
    /// a constant; said once per topic, as a log line rather than a
    /// violation so strict mode does not read it as broken.
    fn note_rate_unverified(&mut self, fqn: &str, rate: f64, ts: u64) {
        if self
            .seen
            .insert(("rate-unverified".to_string(), fqn.to_string()), ts)
            .is_none()
        {
            self.sink.note(Note::Warn(format!(
                "[runtime] topic '{fqn}' declares min_rate {rate} Hz but no release jitter \
                 for the timer that produces it, so the gap a publish may leave is unknown: \
                 the bound is unverified at run time (rate-unverified)"
            )));
        }
    }

    /// `depends-on-runtime` (rlm v0.3.48, #259): a node took a sample of a
    /// topic that `depends_on` another while it had taken none of that one,
    /// though one was sent after its own subscription to it was created and
    /// the discovery allowance passed. Before that, or with the take's node
    /// unknown, it is `depends-on-unverified`, a log line.
    fn check_depends_on(&mut self, event: &InterceptionEvent) {
        match event.kind {
            EventKind::Publish => self.depends.publish(event.topic_hash, event.monotonic_ns),
            // Its owner is still pending here: the init below takes it.
            EventKind::SubscriptionInit => {
                if let Some(&node) = self.endpoint_owner.get(&event.handle) {
                    let allowance = self
                        .view
                        .discovery_allowance_ms
                        .map_or(0, |ms| (ms * 1e6) as u64);
                    self.depends
                        .subscribe(node, event.topic_hash, event.monotonic_ns, allowance);
                }
            }
            EventKind::Take if !self.blind_subs.contains(&(event.topic_hash, event.handle)) => {
                let fqn = self.topic_hash_to_fqn.get(&event.topic_hash).cloned();
                let needs = fqn
                    .as_ref()
                    .and_then(|f| self.view.depends_on.get(f))
                    .cloned();
                let node = self
                    .handle_owner
                    .get(&(event.topic_hash, event.handle))
                    .copied();
                let verdict = self.depends.take(
                    node,
                    event.topic_hash,
                    needs.as_deref().map(|d| fnv1a(d.as_bytes())),
                );
                let (Some(fqn), Some(needs)) = (fqn, needs) else {
                    return;
                };
                match verdict {
                    Some(depends_on::Verdict::Unusable) => self.emit_breach_keyed(
                        "depends-on-runtime".to_string(),
                        Severity::Warning,
                        fqn.clone(),
                        format!("{fqn}#{:x}", event.handle),
                        format!(
                            "topic '{fqn}': a subscriber took a sample before it had taken any \
                             of '{needs}', which it depends_on and which was published after its \
                             subscription to it was matched, so it could not use that sample"
                        ),
                        event.monotonic_ns,
                        Some(event.monotonic_ns),
                    ),
                    Some(depends_on::Verdict::Unverified)
                        if self
                            .seen
                            .insert(
                                ("depends-on-unverified".to_string(), fqn.clone()),
                                event.monotonic_ns,
                            )
                            .is_none() =>
                    {
                        self.sink.note(Note::Warn(format!(
                            "[runtime] topic '{fqn}' depends_on '{needs}': a sample was taken \
                             before any of '{needs}' could have reached its node (none was \
                             published since its subscription was created and matched), or by \
                             a node interception could not name, so whether it was usable is \
                             unverified (depends-on-unverified)"
                        )));
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }

    /// A publisher that went quiet: its last publish is older than the gap
    /// bound. Called from `tick`, since silence produces no event.
    fn tick_rate_gaps(&mut self, now_ns: u64) {
        let mut overdue: Vec<(u64, u64, u64)> = Vec::new();
        for (&topic_hash, st) in &self.state {
            for (&handle, clock) in &st.pub_last_ns {
                overdue.push((topic_hash, handle, clock.gap(now_ns, !st.unexpected)));
            }
        }
        for (topic_hash, handle, gap) in overdue {
            let Some(fqn) = self.topic_hash_to_fqn.get(&topic_hash) else {
                continue;
            };
            if let Some(Ok(bound)) = self.rate_gap_bound(fqn, topic_hash, handle)
                && gap > bound
            {
                self.check_rate_gap(topic_hash, handle, gap, now_ns);
            }
        }
    }

    /// A subscriber's `min_rate` as a gap bound at the take (register
    /// K13, dynamic.md): `1 / min_rate` plus rlm's
    /// `consequence::sub_rate_tolerance_ms` (the producing timers' jitter
    /// plus the link's measured transport, which bounds its variation).
    /// A take is judged by its own subscription's bound (register K15,
    /// [`refs_of`]); one whose owner is unknown, by the most permissive
    /// among the topic's declared subscribers. `Err(rate)` when any of them
    /// lacks a fact.
    fn sub_rate_gap_bound(
        &self,
        fqn: &str,
        topic_hash: u64,
        handle: u64,
    ) -> Option<Result<u64, f64>> {
        let topic = self.view.topics.get(fqn)?;
        let jitters: Vec<Option<f64>> = topic
            .publishers
            .iter()
            .map(|p| self.view.pub_rate_tolerance_ms.get(p).copied())
            .collect();
        let mut bound_ms: Option<f64> = None;
        let mut weakest_rate: Option<f64> = None;
        let mut unverified = false;
        for sub_ref in refs_of(&self.handle_owner, &topic.subscribers, topic_hash, handle) {
            let Some(&rate) = self.view.sub_min_rate.get(sub_ref) else {
                continue;
            };
            if rate <= 0.0 {
                continue;
            }
            let (node_fqn, _) = split_endpoint_ref(sub_ref)?;
            if !self.is_node_enforceable(&node_fqn) {
                return None;
            }
            weakest_rate = Some(weakest_rate.map_or(rate, |r: f64| r.min(rate)));
            match ros_launch_manifest_types::consequence::sub_rate_tolerance_ms(
                &jitters,
                self.view.sub_link_measured_ms.get(sub_ref).copied(),
            ) {
                Some(tol) => {
                    let b = 1e3 / rate + tol;
                    bound_ms = Some(bound_ms.map_or(b, |m: f64| m.max(b)));
                }
                None => unverified = true,
            }
        }
        let rate = weakest_rate?;
        Some(match (unverified, bound_ms) {
            (false, Some(b)) => Ok((b * 1e6) as u64),
            _ => Err(rate),
        })
    }

    /// `sub-rate-runtime` — a gap between two takes of one subscription
    /// longer than its `min_rate` gap bound.
    fn check_sub_rate_gap(&mut self, topic_hash: u64, handle: u64, gap_ns: u64, ts: u64) {
        let Some(fqn) = self.topic_hash_to_fqn.get(&topic_hash).cloned() else {
            return;
        };
        match self.sub_rate_gap_bound(&fqn, topic_hash, handle) {
            None => {}
            Some(Err(rate)) => {
                if self
                    .seen
                    .insert(("sub-rate-unverified".to_string(), fqn.clone()), ts)
                    .is_none()
                {
                    self.sink.note(Note::Warn(format!(
                        "[runtime] topic '{fqn}': a subscriber declares min_rate {rate} Hz, but \
                         the target states no release jitter for a timer producing it or no \
                         measured transport for its link, so the gap a take may leave is \
                         unknown: the bound is unverified at run time (sub-rate-unverified)"
                    )));
                }
            }
            Some(Ok(bound)) if gap_ns > bound => self.emit_breach(
                "sub-rate-runtime".to_string(),
                Severity::Error,
                fqn.clone(),
                format!(
                    "topic '{fqn}': {:.1} ms passed between two takes of one subscription, \
                     over the {:.1} ms its declared min_rate, the producing timer's jitter \
                     and the link's measured transport allow",
                    gap_ns as f64 / 1e6,
                    bound as f64 / 1e6
                ),
                ts,
                Some(ts.saturating_sub(gap_ns - bound)),
            ),
            Some(Ok(_)) => {}
        }
    }

    /// A subscription that stopped taking: its last take is older than the
    /// gap bound. Called from `tick`.
    fn tick_sub_rate_gaps(&mut self, now_ns: u64) {
        let mut overdue: Vec<(u64, u64, u64)> = Vec::new();
        for (&topic_hash, st) in &self.state {
            for (&handle, clock) in &st.take_last_ns {
                overdue.push((topic_hash, handle, clock.gap(now_ns, !st.unexpected)));
            }
        }
        for (topic_hash, handle, gap) in overdue {
            let Some(fqn) = self.topic_hash_to_fqn.get(&topic_hash) else {
                continue;
            };
            if let Some(Ok(bound)) = self.sub_rate_gap_bound(fqn, topic_hash, handle)
                && gap > bound
            {
                self.check_sub_rate_gap(topic_hash, handle, gap, now_ns);
            }
        }
    }

    /// A subscription was created: start its outage clock (rlm v0.3.48,
    /// contract-semantics.md 4.3), from creation and not from its first
    /// take, and charge it for a `lossless` topic's samples from creation
    /// plus the target's discovery allowance. Its bounds are its own
    /// declaration's (register K15); with the owner unknown and several
    /// declared subscribers, the weakest (largest `max_outage`).
    /// Whether this subscription takes over rclcpp's intra-process
    /// transport (#95): its node runs with it, and so does a publisher of
    /// its topic in the same container. Such a delivery goes around rcl, so
    /// interception sees neither the publish nor the take, and every
    /// subscriber rule would read silence or loss that did not happen. Where
    /// the topic also has publishers outside the process, the takes come
    /// over both paths, which is no better. The subscription is marked and
    /// said once to be unverified; it is never a violation.
    fn in_process_publisher(
        &self,
        topic_hash: u64,
        handle: u64,
        fqn: &str,
    ) -> Option<(String, String)> {
        let owner = self.handle_owner.get(&(topic_hash, handle))?;
        let container = self.intra_process.get(owner)?;
        let topic = self.view.topics.get(fqn)?;
        let publisher = topic.publishers.iter().find(|r| {
            split_endpoint_ref(r).is_some_and(|(n, _)| {
                self.intra_process.get(&fnv1a(n.as_bytes())) == Some(container)
            })
        })?;
        Some((publisher.clone(), container.clone()))
    }

    /// rclcpp's intra-process events (#364 W2). Returns true when `event`
    /// was one: a take is judged as a take through rcl would be, timed
    /// from the message's hand-over (the subscription's guard condition),
    /// with no stamp.
    fn intra_event(&mut self, event: &InterceptionEvent) -> bool {
        let key = (event.topic_hash as usize, event.handle);
        match event.kind {
            EventKind::IntraBind => {
                self.intra.bind(key, None);
                // Bound without its guard condition (none, or several, made
                // in its constructor): its deliveries are judged, untimed.
                if event.stamp_nanosec == 0
                    && let Some(fqn) = self.topic_hash_to_fqn.get(&event.topic_hash).cloned()
                    && self
                        .seen
                        .insert(
                            ("intra-process-handover-unverified".to_string(), fqn.clone()),
                            event.monotonic_ns,
                        )
                        .is_none()
                {
                    self.sink.note(Note::Warn(format!(
                        "[runtime] a subscription on '{fqn}' takes over rclcpp's intra-process \
                         transport, and the guard condition its messages are handed over by \
                         could not be told apart in its constructor: its deliveries are judged, \
                         but not timed from their hand-over (intra-process-handover-unverified)"
                    )));
                }
                if let Some((ts, instance)) =
                    self.awaiting_bind.remove(&(event.topic_hash, event.handle))
                    && let Some(fqn) = self.topic_hash_to_fqn.get(&event.topic_hash).cloned()
                {
                    self.subscription_judged_from(
                        event.topic_hash,
                        event.handle,
                        &fqn,
                        ts,
                        instance,
                    );
                }
                true
            }
            EventKind::IntraEnqueue => {
                self.intra.enqueue(key, event.monotonic_ns);
                true
            }
            EventKind::IntraWithdraw => {
                self.intra.withdraw(
                    key,
                    ((event.stamp_sec as u32 as u64) << 32) | event.stamp_nanosec as u64,
                );
                true
            }
            EventKind::IntraTake => {
                let latency = self.intra.take(key, event.monotonic_ns);
                self.intra_seq += 1;
                // A key no stamp takes: the high bit, then the delivery.
                let synthetic = (1u64 << 63) | self.intra_seq;
                self.intra_published =
                    Some(latency.map(|l| (synthetic, Some(event.monotonic_ns.saturating_sub(l)))));
                let take = InterceptionEvent {
                    kind: EventKind::Take,
                    stamp_sec: 0,
                    stamp_nanosec: 0,
                    ..*event
                };
                self.observe_tagged(&take, None);
                self.intra_published = None;
                true
            }
            _ => false,
        }
    }

    /// Fed in process and not bound by rclcpp's tracepoints within
    /// [`INTRA_BIND_WAIT_NS`]: unverified.
    fn expire_unbound(&mut self, now_ns: u64) {
        let due: Vec<(u64, u64)> = self
            .awaiting_bind
            .iter()
            .filter(|(_, (ts, _))| now_ns.saturating_sub(*ts) >= INTRA_BIND_WAIT_NS)
            .map(|(k, _)| *k)
            .collect();
        for (topic_hash, handle) in due {
            self.awaiting_bind.remove(&(topic_hash, handle));
            if let Some(fqn) = self.topic_hash_to_fqn.get(&topic_hash).cloned() {
                self.fed_in_process(topic_hash, handle, &fqn);
            }
        }
    }

    /// A subscription fed in process that rclcpp's tracepoints never bound:
    /// marked and said once to be unverified (#95; since #364 only where the
    /// tracepoints are silent).
    fn fed_in_process(&mut self, topic_hash: u64, handle: u64, fqn: &str) -> bool {
        let Some((publisher, container)) = self.in_process_publisher(topic_hash, handle, fqn)
        else {
            return false;
        };
        let Some(topic) = self.view.topics.get(fqn) else {
            return false;
        };
        let sub = refs_of(&self.handle_owner, &topic.subscribers, topic_hash, handle)
            .first()
            .map_or_else(|| fqn.to_string(), |r| (*r).clone());
        self.blind_subs.insert((topic_hash, handle));
        let key = ("intra-process-unverified".to_string(), sub.clone());
        if self.seen.insert(key, 0).is_none() {
            self.sink.note(Note::Warn(format!(
                "[runtime] subscriber '{sub}' on '{fqn}' takes from '{publisher}' over rclcpp's \
                 intra-process transport in container '{container}', which bypasses rcl, so \
                 interception sees neither the publish nor the take (and with publishers \
                 outside the process too, sees only some of its takes), and rclcpp's \
                 tracepoints did not report the subscription (tracetools built disabled, or \
                 a client library other than rclcpp): its outage, availability, lossless, rate \
                 and latency bounds are not judged at run time (intra-process-unverified)"
            )));
        }
        true
    }

    /// `instance`: the subscription's index among its endpoint's `count`
    /// instances, where that is above 1 (register K36). Each instance is
    /// judged from its own creation on its own takes, and named.
    fn subscription_created(
        &mut self,
        topic_hash: u64,
        handle: u64,
        ts: u64,
        instance: Option<u32>,
    ) {
        let Some(fqn) = self.topic_hash_to_fqn.get(&topic_hash).cloned() else {
            return;
        };
        if self
            .in_process_publisher(topic_hash, handle, &fqn)
            .is_some()
        {
            // Judged once rclcpp's tracepoints bind it (#364 W2).
            self.awaiting_bind
                .insert((topic_hash, handle), (ts, instance));
            return;
        }
        self.subscription_judged_from(topic_hash, handle, &fqn, ts, instance);
    }

    /// [`Self::subscription_created`]'s monitors, for a subscription whose
    /// takes interception sees: through rcl, or through rclcpp's
    /// intra-process tracepoints.
    fn subscription_judged_from(
        &mut self,
        topic_hash: u64,
        handle: u64,
        fqn: &str,
        ts: u64,
        instance: Option<u32>,
    ) {
        let fqn = fqn.to_string();
        self.transport_created(topic_hash, handle, &fqn, ts);
        self.late_created(topic_hash, handle, &fqn);
        let Some(topic) = self.view.topics.get(&fqn) else {
            return;
        };
        let allowance_ns = self
            .view
            .discovery_allowance_ms
            .map_or(0, |ms| (ms * 1e6) as u64);
        if topic.lossless {
            self.state
                .entry(topic_hash)
                .or_default()
                .loss
                .subscribe(handle, ts + allowance_ns);
        }
        let ns = |ms: f64| (ms * 1e6) as u64;
        let chosen = refs_of(&self.handle_owner, &topic.subscribers, topic_hash, handle)
            .into_iter()
            .filter_map(|r| Some((r.clone(), *self.view.sub_transmission.get(r)?)))
            .filter(|(_, t)| {
                t.max_outage_ms.is_some() || t.max_latency_ms.is_some() || t.outages.is_some()
            })
            .max_by(|a, b| {
                a.1.max_outage_ms
                    .unwrap_or(f64::INFINITY)
                    .total_cmp(&b.1.max_outage_ms.unwrap_or(f64::INFINITY))
            });
        let Some((sub_ref, t)) = chosen else {
            return;
        };
        // `outages` (rlm v0.3.55, register K39) is judged against the
        // topic's nominal gap; where a fact it needs is unstated (a producing
        // timer's jitter, the subscriber's `max_latency`) it is unverified,
        // logged once, never filled with a constant (register K12).
        let outages = match (t.outages, t.nominal_gap_ms) {
            (Some((max, in_ms)), Some(gap)) => Some((max, ns(in_ms), ns(gap))),
            (Some(_), None) => {
                let key = ("outages-unverified".to_string(), sub_ref.clone());
                if self.seen.insert(key, ts).is_none() {
                    self.sink.note(Note::Warn(format!(
                        "[runtime] subscriber '{sub_ref}' on '{fqn}' states `outages`, but the \
                         topic's nominal gap is not known (a producing timer's jitter or the \
                         subscriber's `max_latency` is unstated), so an outage episode cannot \
                         be told from a healthy gap: not judged (outages-unverified)"
                    )));
                }
                None
            }
            (None, _) => None,
        };
        let bound = outage::OutageBound {
            max_outage_ns: t.max_outage_ms.map(ns),
            allowance_ns,
            availability: t.availability.map(|(min, over)| (min, ns(over))),
            outages,
        };
        let sub_ref = match instance {
            Some(i) => format!("{sub_ref} (instance {i})"),
            None => sub_ref,
        };
        // #99 step 3: a take is timed against `max_latency` across a link
        // whose clocks are synchronised or whose target states an ε, and is
        // undecided within ε of the bound.
        let late = t.max_latency_ms.map(|max| drop::LateBound {
            max_latency_ns: ns(max),
            timed: t.synced || t.clock_offset_ms.is_some(),
            offset_ns: t.clock_offset_ms.map_or(0, ns),
        });
        self.outages.insert(
            (topic_hash, handle),
            SubOutage {
                sub_ref,
                topic: fqn,
                pessimistic: late
                    .filter(|b| b.timed && b.offset_ns > 0)
                    .map(|_| outage::OutageMonitor::new(bound, ts)),
                monitor: outage::OutageMonitor::new(bound, ts),
                undecided_findings: Default::default(),
                reported_findings: Default::default(),
                undecided_takes: 0,
                late,
                pending: Default::default(),
                cap: OutageCap {
                    last_summary_ns: ts,
                    ..Default::default()
                },
            },
        );
    }

    /// `transport-runtime` (#141): a subscription whose declared subscriber
    /// crosses a link is timed against its `max_transport`, widened by the
    /// link's ε. Where the owner is not known yet the weakest bound among
    /// the topic's subscribers is taken, never a tighter one. A link whose
    /// clocks are neither synchronised nor bounded by an ε cannot be timed:
    /// said once (`transport-unverified`), never a pass.
    fn transport_created(&mut self, topic_hash: u64, handle: u64, fqn: &str, ts: u64) {
        let Some(topic) = self.view.topics.get(fqn) else {
            return;
        };
        let refs = refs_of(&self.handle_owner, &topic.subscribers, topic_hash, handle);
        let each: Vec<(String, view::SubTransport)> = refs
            .iter()
            .filter_map(|r| Some(((*r).clone(), self.view.sub_transport.get(*r)?.clone())))
            .collect();
        if each.is_empty() {
            return;
        }
        let name = match refs.as_slice() {
            [one] => (*one).clone(),
            _ => format!("{fqn} (subscription {handle:#x})"),
        };
        let untimed: Vec<&str> = each
            .iter()
            .filter(|(_, t)| !t.synced && t.clock_offset_ms.is_none())
            .map(|(_, t)| t.link.as_str())
            .collect();
        if let Some(link) = untimed.first() {
            let key = ("transport-unverified".to_string(), name.clone());
            if self.seen.insert(key, ts).is_none() {
                self.sink.note(Note::Warn(format!(
                    "[runtime] subscriber '{name}' on '{fqn}' crosses link '{link}', whose \
                     clocks are not synchronised and whose clock offset the target does not \
                     state, so a take cannot be timed against its publish: max_transport is \
                     not judged (transport-unverified)"
                )));
            }
            return;
        }
        let ns = |ms: f64| (ms * 1e6) as u64;
        let Some((_, worst)) = each.into_iter().max_by(|a, b| {
            (a.1.max_transport_ms + a.1.clock_offset_ms.unwrap_or(0.0))
                .total_cmp(&(b.1.max_transport_ms + b.1.clock_offset_ms.unwrap_or(0.0)))
        }) else {
            return;
        };
        let bound = transport::TransportBound {
            max_ns: ns(worst.max_transport_ms),
            offset_ns: worst.clock_offset_ms.map_or(0, ns),
        };
        self.transport.insert(
            (topic_hash, handle),
            transport::TransportSub::new(name, fqn.to_string(), Some(worst.link), bound),
        );
    }

    fn transport_take(
        &mut self,
        topic_hash: u64,
        handle: u64,
        published: Option<(u64, Option<u64>)>,
        ts: u64,
    ) {
        let Some(t) = self.transport.get_mut(&(topic_hash, handle)) else {
            return;
        };
        let Some((stamp, pub_ns)) = published else {
            let key = ("transport-unverified".to_string(), t.sub_ref.clone());
            if self.seen.insert(key, ts).is_none() {
                self.sink.note(Note::Warn(format!(
                    "[runtime] subscriber '{}' on '{}' crosses a link with a max_transport, \
                     but the topic's messages carry no header.stamp and its take no sample \
                     number from the middleware (Fast DDS and Zenoh give one, Cyclone DDS \
                     does not), so a take cannot be matched to its publish: not judged \
                     (transport-unverified)",
                    t.sub_ref, t.topic
                )));
            }
            return;
        };
        if let Some(v) = t.take(stamp, ts, pub_ns) {
            self.transport_judged(topic_hash, handle, v, ts);
        }
    }

    /// The first take over the bound is the subscriber's violation, with
    /// its breach at the take; the count and the worst are summarised at
    /// the end of the run. A take within ε of the bound is undecided:
    /// said once, never a violation.
    fn transport_judged(&mut self, topic_hash: u64, handle: u64, v: transport::Timed, ts: u64) {
        let Some(t) = self.transport.get(&(topic_hash, handle)) else {
            return;
        };
        let (sub_ref, topic, bound) = (t.sub_ref.clone(), t.topic.clone(), t.bound);
        let link = t.link.clone().unwrap_or_default();
        match v {
            transport::Timed::Within => {}
            transport::Timed::Undecided(ns) => {
                let key = ("transport-unverified".to_string(), sub_ref.clone());
                if self.seen.insert(key, ts).is_none() {
                    self.sink.note(Note::Warn(format!(
                        "[runtime] subscriber '{sub_ref}' on '{topic}' took a message {:.2} ms \
                         after its publish, within link '{link}''s clock offset of its \
                         max_transport {:.2} ms: within or over depending on how the clocks \
                         differ, so the bound is unverified (transport-unverified)",
                        ns as f64 / 1e6,
                        bound.max_ns as f64 / 1e6
                    )));
                }
            }
            transport::Timed::Over(ns) => {
                let message = format!(
                    "topic '{topic}': subscriber '{sub_ref}' took a message {:.2} ms after its \
                     publish, past link '{link}''s max_transport {:.2} ms{}",
                    ns as f64 / 1e6,
                    bound.max_ns as f64 / 1e6,
                    if bound.offset_ns > 0 {
                        format!(
                            " and its clock offset {:.2} ms",
                            bound.offset_ns as f64 / 1e6
                        )
                    } else {
                        String::new()
                    }
                );
                self.emit_breach_keyed(
                    "transport-runtime".to_string(),
                    Severity::Error,
                    topic,
                    sub_ref,
                    message,
                    ts,
                    Some(ts),
                );
            }
        }
    }

    /// Expire takes whose publish was never read; at the end of the run,
    /// summarise each subscriber with more than one take over its bound.
    fn tick_transport(&mut self, now_ns: u64) {
        let all_read = self.all_read;
        for t in self.transport.values_mut() {
            t.expire(now_ns, all_read);
        }
        if !all_read {
            return;
        }
        let summaries: Vec<(String, String)> = self
            .transport
            .values()
            .filter(|t| t.over > 1 || t.dropped > 0 || t.unpaired > 0)
            .map(|t| {
                let worst = if t.over > 0 {
                    format!(", the worst {:.2} ms", t.worst_ns as f64 / 1e6)
                } else {
                    String::new()
                };
                // Takes not judged, so the count is not read as coverage.
                let mut unjudged = Vec::new();
                if t.dropped > 0 {
                    unjudged.push(format!(
                        "{} dropped while too many waited for their publish",
                        t.dropped
                    ));
                }
                if t.unpaired > 0 {
                    unjudged.push(format!("{} whose publish was never read", t.unpaired));
                }
                let unjudged = if unjudged.is_empty() {
                    String::new()
                } else {
                    format!("; not judged: {}", unjudged.join(", "))
                };
                (
                    t.sub_ref.clone(),
                    format!(
                        "[runtime] subscriber '{}' on '{}': {} of {} timed take(s) past its \
                         max_transport {:.2} ms{worst}{unjudged} (transport-runtime)",
                        t.sub_ref,
                        t.topic,
                        t.over,
                        t.timed,
                        t.bound.max_ns as f64 / 1e6,
                    ),
                )
            })
            .collect();
        for (sub_ref, line) in summaries {
            let key = ("transport-summary".to_string(), sub_ref);
            if self.seen.insert(key, now_ns).is_none() {
                self.sink.note(Note::Warn(line));
            }
        }
    }

    /// `late-take` (#327): ros-contract's `dynamic.md` makes a take past its
    /// subscriber's `max_latency` no violation by itself (it counts as not
    /// on time for `max_outage` and as lost on a `lossless` topic) and lets
    /// a realizer note it as information; nano-ros has `late-take-runtime`.
    /// A subscription is timed where its hop's clocks are synchronised (or
    /// it names no link) or the target states ε; a take is late only past
    /// `max_latency + ε`. Where the owner is not known yet the weakest bound
    /// among the topic's declared subscribers is taken. A take whose
    /// publish was never read, or whose message carries no stamp, is not
    /// timed (the outage and lossless monitors already say so).
    fn late_created(&mut self, topic_hash: u64, handle: u64, fqn: &str) {
        let Some(topic) = self.view.topics.get(fqn) else {
            return;
        };
        let refs = refs_of(&self.handle_owner, &topic.subscribers, topic_hash, handle);
        let bounds: Vec<transport::TransportBound> = refs
            .iter()
            .filter_map(|r| {
                let t = self.view.sub_transmission.get(*r)?;
                let max = t.max_latency_ms?;
                (t.synced || t.clock_offset_ms.is_some()).then(|| transport::TransportBound {
                    max_ns: (max * 1e6) as u64,
                    offset_ns: (t.clock_offset_ms.unwrap_or(0.0) * 1e6) as u64,
                })
            })
            .collect();
        // Every candidate declaration must be timed, or the weakest is not
        // known.
        if bounds.is_empty() || bounds.len() != refs.len() {
            return;
        }
        let Some(bound) = bounds
            .into_iter()
            .max_by_key(|b| b.max_ns.saturating_add(b.offset_ns))
        else {
            return;
        };
        let name = match refs.as_slice() {
            [one] => (*one).clone(),
            _ => format!("{fqn} (subscription {handle:#x})"),
        };
        self.late.insert(
            (topic_hash, handle),
            transport::TransportSub::new(name, fqn.to_string(), None, bound),
        );
    }

    fn late_take(
        &mut self,
        topic_hash: u64,
        handle: u64,
        published: Option<(u64, Option<u64>)>,
        ts: u64,
    ) {
        let Some(t) = self.late.get_mut(&(topic_hash, handle)) else {
            return;
        };
        let Some((stamp, pub_ns)) = published else {
            return;
        };
        if let Some(v) = t.take(stamp, ts, pub_ns) {
            self.late_judged(topic_hash, handle, v, ts);
        }
    }

    /// The first late take of a subscription is noted with its latency and
    /// bound; the rest are counted for the end of the run.
    fn late_judged(&mut self, topic_hash: u64, handle: u64, v: transport::Timed, ts: u64) {
        let transport::Timed::Over(ns) = v else {
            return;
        };
        let Some(t) = self.late.get(&(topic_hash, handle)) else {
            return;
        };
        let key = ("late-take".to_string(), t.sub_ref.clone());
        if self.seen.insert(key, ts).is_none() {
            self.sink.note(Note::Info(format!(
                "[runtime] subscriber '{}' on '{}' took a message {:.2} ms after its publish, \
                 past its max_latency {:.2} ms{}: not a violation by itself, it counts as not \
                 on time for max_outage and as lost on a lossless topic (late-take)",
                t.sub_ref,
                t.topic,
                ns as f64 / 1e6,
                t.bound.max_ns as f64 / 1e6,
                clock_offset_clause(t.bound.offset_ns),
            )));
        }
    }

    /// Expire takes whose publish was never read; at the end of the run,
    /// say how many takes of each subscription were late.
    fn tick_late(&mut self, now_ns: u64) {
        let all_read = self.all_read;
        for t in self.late.values_mut() {
            t.expire(now_ns, all_read);
        }
        if !all_read {
            return;
        }
        let summaries: Vec<(String, String)> = self
            .late
            .values()
            .filter(|t| t.over > 0)
            .map(|t| {
                (
                    t.sub_ref.clone(),
                    format!(
                        "[runtime] subscriber '{}' on '{}': {} of {} timed take(s) past its \
                         max_latency {:.2} ms{}, the worst {:.2} ms (late-take)",
                        t.sub_ref,
                        t.topic,
                        t.over,
                        t.timed,
                        t.bound.max_ns as f64 / 1e6,
                        clock_offset_clause(t.bound.offset_ns),
                        t.worst_ns as f64 / 1e6,
                    ),
                )
            })
            .collect();
        for (sub_ref, line) in summaries {
            let key = ("late-take-summary".to_string(), sub_ref);
            if self.seen.insert(key, now_ns).is_none() {
                self.sink.note(Note::Info(line));
            }
        }
    }

    /// A take by a subscription with an outage monitor: on time when its
    /// publish is within `max_latency` (or no latency bound applies), and
    /// held until its publish is read when that is not known yet.
    fn outage_take(
        &mut self,
        topic_hash: u64,
        handle: u64,
        published: Option<(u64, Option<u64>)>,
        ts: u64,
    ) {
        let Some(o) = self.outages.get_mut(&(topic_hash, handle)) else {
            return;
        };
        let verdict = match (o.late.filter(|b| b.timed), published) {
            (None, _) => Some(Some(true)),
            // No stamp: a take cannot be timed against its publish.
            (Some(_), None) => {
                let key = ("max-latency-unverified".to_string(), o.sub_ref.clone());
                if self.seen.insert(key, ts).is_none() {
                    self.sink.note(Note::Warn(format!(
                        "[runtime] subscriber '{}' on '{}' states `max_latency`, but the \
                         topic's messages carry no header.stamp and its take no sample \
                         number from the middleware (Fast DDS and Zenoh give one, Cyclone DDS \
                         does not), so a take cannot be timed against its publish: every take \
                         counts as on time for its max_outage (max-latency-unverified)",
                        o.sub_ref, o.topic
                    )));
                }
                Some(Some(true))
            }
            (Some(b), Some((_, Some(pub_ns)))) => Some(b.on_time(ts.saturating_sub(pub_ns))),
            (Some(_), Some((_, None))) => None,
        };
        let stamp = published.map_or(0, |(k, _)| k);
        o.pending.push_back((stamp, ts, verdict));
        self.drain_outage(topic_hash, handle, ts);
    }

    /// Apply the settled takes of one subscription in take order, then
    /// account its silence up to `now_ns`, or up to its oldest unsettled
    /// take.
    fn drain_outage(&mut self, topic_hash: u64, handle: u64, now_ns: u64) {
        let Some(o) = self.outages.get_mut(&(topic_hash, handle)) else {
            return;
        };
        let mut found = Vec::new();
        let mut doubtful = Vec::new();
        while let Some(&(_, at, verdict)) = o.pending.front() {
            // A publish never read in the settle window: the take counts as
            // on time, as the trace cannot say otherwise.
            let verdict = match verdict {
                Some(v) => v,
                None if self.all_read || now_ns.saturating_sub(at) >= drop::SETTLE_NS => Some(true),
                None => break,
            };
            o.pending.pop_front();
            if verdict.is_none() {
                o.undecided_takes += 1;
            }
            // An undecided take is on time for the reported monitor, late
            // for the pessimistic one (rlm `undecided`).
            if verdict != Some(false) {
                found.extend(o.monitor.on_time_take(at));
            } else {
                found.extend(o.monitor.advance(at));
            }
            if let Some(p) = o.pessimistic.as_mut() {
                if verdict == Some(true) {
                    doubtful.extend(p.on_time_take(at));
                } else {
                    doubtful.extend(p.advance(at));
                }
            }
        }
        let upto = o.pending.front().map_or(now_ns, |p| p.1.min(now_ns));
        found.extend(o.monitor.advance(upto));
        if let Some(p) = o.pessimistic.as_mut() {
            doubtful.extend(p.advance(upto));
            p.take_closed();
        }
        for f in &found {
            *o.reported_findings.entry(f.rule()).or_default() += 1;
        }
        for f in &doubtful {
            *o.undecided_findings.entry(f.rule()).or_default() += 1;
        }
        // The lengths of the episodes these takes ended. An episode is
        // reported before the take that ends it, so these never belong to
        // an episode `found` reports now.
        let ended = o.monitor.take_closed();
        o.cap.closed(ended);
        let (sub_ref, topic) = (o.sub_ref.clone(), o.topic.clone());
        self.emit_outages((topic_hash, handle), &sub_ref, &topic, found, now_ns);
    }

    fn tick_outages(&mut self, now_ns: u64) {
        let keys: Vec<(u64, u64)> = self.outages.keys().copied().collect();
        for (topic_hash, handle) in keys {
            self.drain_outage(topic_hash, handle, now_ns);
            self.summarise_held_outages((topic_hash, handle), now_ns);
            if self.all_read {
                self.note_undecided_outages((topic_hash, handle), now_ns);
            }
        }
    }

    /// #99 step 3, at the end of the run: a bound the subscriber breaks only
    /// if its undecided takes (within ε of `max_latency`) were late is
    /// unverified, as rlm's `undecided` rules, and said once per rule.
    fn note_undecided_outages(&mut self, key: (u64, u64), now_ns: u64) {
        let Some(o) = self.outages.get(&key) else {
            return;
        };
        let (sub_ref, topic, takes) = (o.sub_ref.clone(), o.topic.clone(), o.undecided_takes);
        let open: Vec<&'static str> = o
            .undecided_findings
            .keys()
            .filter(|r| !o.reported_findings.contains_key(*r))
            .copied()
            .collect();
        for rule in open {
            let unverified = rule.replace("-runtime", "-unverified");
            let seen_key = (unverified.clone(), format!("{topic} at {sub_ref}"));
            if self.seen.insert(seen_key, now_ns).is_none() {
                self.sink.note(Note::Warn(format!(
                    "[runtime] topic '{topic}': subscriber '{sub_ref}' breaks its {} only if \
                     its {takes} take(s) within the link's clock offset of max_latency were \
                     late, which the clocks cannot decide: not judged ({unverified})",
                    match rule {
                        "outages-runtime" => "outages",
                        "availability-runtime" => "availability",
                        _ => "max_outage",
                    }
                )));
            }
        }
    }

    /// play_launch #119: the episodes held back past
    /// [`OUTAGE_EPISODES_WRITTEN`] since the last summary, written as one
    /// violation once [`OUTAGE_SUMMARY_NS`] has passed and at the end of the
    /// run. Each was already counted in the run's total when it happened.
    fn summarise_held_outages(&mut self, key: (u64, u64), now_ns: u64) {
        let all_read = self.all_read;
        let Some(o) = self.outages.get_mut(&key) else {
            return;
        };
        if o.cap.held == 0
            || (!all_read && now_ns.saturating_sub(o.cap.last_summary_ns) < OUTAGE_SUMMARY_NS)
        {
            return;
        }
        let (held, longest) = (o.cap.held, o.cap.held_longest_ns);
        o.cap.held = 0;
        o.cap.held_longest_ns = 0;
        o.cap.last_summary_ns = now_ns;
        let (sub_ref, topic) = (o.sub_ref.clone(), o.topic.clone());
        let longest = if longest > 0 {
            format!(
                ", the longest that ended lasting {:.2} ms",
                longest as f64 / 1e6
            )
        } else {
            String::new()
        };
        let message = format!(
            "topic '{topic}': subscriber '{sub_ref}' had {held} more outage episode(s) past \
             its max_outage after the first {OUTAGE_EPISODES_WRITTEN} written one by one{longest}"
        );
        self.note_violation(
            "outage-runtime".to_string(),
            Severity::Error,
            topic,
            message,
            now_ns,
            None,
        );
    }

    /// The publisher of `topic` is (or is no longer) expected to send: the
    /// current mode's contract has a path publishing it active (contract-
    /// semantics.md 4.3). Outside such a time no outage accrues, and no
    /// publisher's or subscriber's `min_rate` gap (rlm 7a41e50). Nothing
    /// derives this from the model yet, which names no mode's paths, so every
    /// subscriber is expected from its creation; the conformance traces
    /// drive it directly.
    #[allow(dead_code)]
    pub(crate) fn set_expected(&mut self, topic: &str, expected: bool, now_ns: u64) {
        // min_rate gaps accrue only while the topic is expected (4.3).
        let hashes: Vec<u64> = self
            .topic_hash_to_fqn
            .iter()
            .filter(|(_, f)| f.as_str() == topic)
            .map(|(h, _)| *h)
            .collect();
        for h in hashes {
            let st = self.state.entry(h).or_default();
            let was_expected = !st.unexpected;
            if was_expected != expected {
                for clock in st
                    .pub_last_ns
                    .values_mut()
                    .chain(st.take_last_ns.values_mut())
                {
                    clock.set_expected(now_ns, was_expected);
                }
                st.unexpected = !expected;
            }
        }
        let keys: Vec<(u64, u64)> = self
            .outages
            .iter()
            .filter(|(_, o)| o.topic == topic)
            .map(|(k, _)| *k)
            .collect();
        for (topic_hash, handle) in keys {
            self.drain_outage(topic_hash, handle, now_ns);
            let Some(o) = self.outages.get_mut(&(topic_hash, handle)) else {
                continue;
            };
            let found = o.monitor.set_expected(expected, now_ns);
            let (sub_ref, topic) = (o.sub_ref.clone(), o.topic.clone());
            self.emit_outages((topic_hash, handle), &sub_ref, &topic, found, now_ns);
        }
    }

    fn emit_outages(
        &mut self,
        key: (u64, u64),
        sub_ref: &str,
        topic: &str,
        found: Vec<outage::OutageFinding>,
        judged_ns: u64,
    ) {
        let node = split_endpoint_ref(sub_ref).map(|(n, _)| n);
        if node
            .as_deref()
            .is_some_and(|n| !self.is_node_enforceable(n))
        {
            return;
        }
        let ms = |ns: u64| ns as f64 / 1e6;
        for f in found {
            let (rule, message, at) = match f {
                outage::OutageFinding::Outage {
                    bound_ns,
                    first,
                    at_ns,
                } => (
                    "outage-runtime",
                    if first {
                        format!(
                            "topic '{topic}': subscriber '{sub_ref}' had no on-time take for \
                             {:.2} ms from its creation, past its max_outage plus the discovery \
                             allowance",
                            ms(bound_ns)
                        )
                    } else {
                        format!(
                            "topic '{topic}': subscriber '{sub_ref}' had no on-time take for \
                             {:.2} ms, past its max_outage",
                            ms(bound_ns)
                        )
                    },
                    at_ns,
                ),
                outage::OutageFinding::Outages {
                    count,
                    max,
                    in_ns,
                    nominal_ns,
                    at_ns,
                } => (
                    "outages-runtime",
                    format!(
                        "topic '{topic}': subscriber '{sub_ref}' had {count} outage episodes \
                         (gaps between on-time takes past the topic's nominal {:.2} ms) start \
                         within {:.2} ms, over the {max} its outages allows",
                        ms(nominal_ns),
                        ms(in_ns)
                    ),
                    at_ns,
                ),
                outage::OutageFinding::Availability {
                    down_ns,
                    budget_ns,
                    over_ns,
                    at_ns,
                } => (
                    "availability-runtime",
                    format!(
                        "topic '{topic}': subscriber '{sub_ref}' was past its max_outage for \
                         {:.2} ms of the last {:.2} ms, over the {:.2} ms its availability \
                         allows",
                        ms(down_ns),
                        ms(over_ns),
                        ms(budget_ns)
                    ),
                    at_ns,
                ),
            };
            // play_launch #112 (autoware-contract #157): each outage episode is its own
            // violation. The monitor reports an episode once, when it
            // passes its bound, and again only after an on-time take has
            // ended it, so a separate later outage is never hidden behind
            // the first. The other two findings, and every one per
            // subscriber, stay once per subscriber.
            let sub_key = format!("{topic} at {sub_ref}");
            if rule == "outage-runtime" {
                // play_launch #119: past the first OUTAGE_EPISODES_WRITTEN,
                // an episode is counted and held for the next summary.
                let write = self.outages.get_mut(&key).is_none_or(|o| o.cap.report());
                if !write {
                    self.violation_count += 1;
                    continue;
                }
                self.emit_breach_episode(
                    rule.to_string(),
                    Severity::Error,
                    topic.to_string(),
                    message,
                    judged_ns.max(at),
                    at,
                );
            } else {
                self.emit_breach_keyed(
                    rule.to_string(),
                    Severity::Error,
                    topic.to_string(),
                    sub_key,
                    message,
                    judged_ns.max(at),
                    Some(at),
                );
            }
        }
    }

    /// `source-latency-runtime` (rlm v0.3.55, register K38): at an origin,
    /// a publish's age, from the instant its `header.stamp` names to the
    /// publish, is at most the publisher's `source_latency`. The publish is
    /// timed on `CLOCK_MONOTONIC` and the stamp is wall-clock time, so the
    /// age is judged on the engine's realtime offset; a stamp more than an
    /// hour from the wall clock is not wall-clock time (a node on
    /// `use_sim_time`, a stamp counted from boot), and the bound is then
    /// logged once as unverified, never judged against a constant; so is a
    /// message with no stamp.
    fn check_source_latency(&mut self, event: &InterceptionEvent) {
        if self.view.pub_source_latency_ms.is_empty() {
            return;
        }
        let Some(fqn) = self.topic_hash_to_fqn.get(&event.topic_hash) else {
            return;
        };
        let Some(topic) = self.view.topics.get(fqn) else {
            return;
        };
        // The publisher's own bound (register K15); with the owner unknown,
        // the weakest on the topic, and none if any candidate states none.
        let refs = refs_of(
            &self.handle_owner,
            &topic.publishers,
            event.topic_hash,
            event.handle,
        );
        let mut bound: Option<(f64, String)> = None;
        for r in refs {
            let Some(&ms) = self.view.pub_source_latency_ms.get(r) else {
                return;
            };
            if bound.as_ref().is_none_or(|(b, _)| ms > *b) {
                bound = Some((ms, r.clone()));
            }
        }
        let Some((bound_ms, pub_ref)) = bound else {
            return;
        };
        let fqn = fqn.clone();
        // No stamp: the sample names no instant, so its age cannot be
        // observed (issue #0131; register K12).
        if event.stamp_sec == 0 && event.stamp_nanosec == 0 {
            let key = ("source-latency-unverified".to_string(), pub_ref.clone());
            if self.seen.insert(key, event.monotonic_ns).is_none() {
                self.sink.note(Note::Warn(format!(
                    "[runtime] publisher '{pub_ref}' on '{fqn}' states `source_latency`, but its \
                     messages carry no header.stamp, so their age cannot be observed: not \
                     judged (source-latency-unverified)"
                )));
            }
            return;
        }
        let stamp_ns = event.stamp_sec as i128 * 1_000_000_000 + event.stamp_nanosec as i128;
        let wall_ns = event.monotonic_ns as i128 + self.realtime_offset_ns;
        let age_ns = wall_ns - stamp_ns;
        const HOUR_NS: i128 = 3_600 * 1_000_000_000;
        if age_ns.abs() > HOUR_NS {
            let key = ("source-latency-unverified".to_string(), pub_ref.clone());
            if self.seen.insert(key, event.monotonic_ns).is_none() {
                self.sink.note(Note::Warn(format!(
                    "[runtime] publisher '{pub_ref}' on '{fqn}' states `source_latency`, but its \
                     header.stamp is {:.0} s from the wall clock, so it is not wall-clock time \
                     (use_sim_time, or a stamp counted from boot): not judged \
                     (source-latency-unverified)",
                    age_ns as f64 / 1e9
                )));
            }
            return;
        }
        let age_ms = age_ns as f64 / 1e6;
        if age_ms > bound_ms {
            self.emit_breach(
                "source-latency-runtime".to_string(),
                Severity::Error,
                pub_ref.clone(),
                format!(
                    "topic '{fqn}': publisher '{pub_ref}' published a sample {age_ms:.2} ms after \
                     the instant its header.stamp names, past its source_latency of \
                     {bound_ms:.2} ms"
                ),
                event.monotonic_ns,
                Some(event.monotonic_ns),
            );
        }
    }

    /// `publish-age-runtime` (rlm v0.3.55, register K38) at a take: the
    /// sample's publish age, from the instant its `header.stamp` names to
    /// its publish, is at most the taking subscriber's `max_publish_age`.
    /// The subscriber's own bound (register K15); with the owner unknown,
    /// the weakest on the topic, and none if any candidate states none. A
    /// take whose publish is not read yet is held for it
    /// ([`publish_age`]); a message with no stamp is reported unverified,
    /// once per subscriber, never judged.
    fn check_publish_age(&mut self, event: &InterceptionEvent) {
        if self.view.sub_publish_age_ms.is_empty() {
            return;
        }
        let Some(fqn) = self.topic_hash_to_fqn.get(&event.topic_hash) else {
            return;
        };
        let Some(topic) = self.view.topics.get(fqn) else {
            return;
        };
        let refs = refs_of(
            &self.handle_owner,
            &topic.subscribers,
            event.topic_hash,
            event.handle,
        );
        let mut bound: Option<(f64, String)> = None;
        for r in refs {
            let Some(&ms) = self.view.sub_publish_age_ms.get(r) else {
                return;
            };
            if bound.as_ref().is_none_or(|(b, _)| ms > *b) {
                bound = Some((ms, r.clone()));
            }
        }
        let Some((bound_ms, sub_ref)) = bound else {
            return;
        };
        let fqn = fqn.clone();
        if event.stamp_sec == 0 && event.stamp_nanosec == 0 {
            self.publish_age_unverified(
                &sub_ref,
                &fqn,
                "the topic's messages carry no header.stamp, so a sample names no instant",
                event.monotonic_ns,
            );
            return;
        }
        let stamp_key = pack_stamp(event.stamp_sec, event.stamp_nanosec);
        let held = publish_age::Held {
            topic_hash: event.topic_hash,
            stamp_key,
            stamp_ns: event.stamp_sec as i128 * 1_000_000_000 + event.stamp_nanosec as i128,
            sub_ref,
            topic: fqn,
            bound_ms,
            take_ns: event.monotonic_ns,
        };
        let published = self
            .state
            .get(&event.topic_hash)
            .and_then(|st| st.last_pub_for_stamp.get(&stamp_key).copied());
        match published {
            Some(pub_ns) => self.judge_publish_age(held, pub_ns, event.monotonic_ns),
            None => self.publish_age.held.push_back(held),
        }
    }

    /// A publish settles the takes of its stamp that were read before it.
    fn settle_publish_age(&mut self, event: &InterceptionEvent) {
        if self.publish_age.held.is_empty() || (event.stamp_sec == 0 && event.stamp_nanosec == 0) {
            return;
        }
        let key = pack_stamp(event.stamp_sec, event.stamp_nanosec);
        for h in self.publish_age.settle(event.topic_hash, key) {
            self.judge_publish_age(h, event.monotonic_ns, event.monotonic_ns);
        }
    }

    fn judge_publish_age(&mut self, h: publish_age::Held, pub_ns: u64, judged_ns: u64) {
        let Some(age_ms) = publish_age::age_ms(h.stamp_ns, pub_ns, self.realtime_offset_ns) else {
            self.publish_age_unverified(
                &h.sub_ref,
                &h.topic,
                "the header.stamp is more than an hour from the wall clock, so it is not \
                 wall-clock time (use_sim_time, or a stamp counted from boot)",
                judged_ns,
            );
            return;
        };
        self.publish_age
            .tally
            .entry(h.sub_ref.clone())
            .or_insert_with(|| publish_age::Tally {
                topic: h.topic.clone(),
                ..Default::default()
            })
            .judged += 1;
        if age_ms <= h.bound_ms {
            return;
        }
        let write = self
            .publish_age
            .caps
            .entry(h.sub_ref.clone())
            .or_default()
            .report(age_ms);
        if !write {
            self.violation_count += 1;
            return;
        }
        self.emit_breach_episode(
            "publish-age-runtime".to_string(),
            Severity::Error,
            h.topic.clone(),
            format!(
                "topic '{}': subscriber '{}' took a sample published {age_ms:.2} ms after the \
                 instant its header.stamp names, past its max_publish_age of {:.2} ms",
                h.topic, h.sub_ref, h.bound_ms
            ),
            judged_ns.max(h.take_ns),
            h.take_ns,
        );
    }

    fn publish_age_unverified(&mut self, sub_ref: &str, topic: &str, why: &str, ts: u64) {
        let key = ("publish-age-unverified".to_string(), sub_ref.to_string());
        if self.seen.insert(key, ts).is_none() {
            self.sink.note(Note::Warn(format!(
                "[runtime] subscriber '{sub_ref}' on '{topic}' states `max_publish_age`, but \
                 {why}: not judged (publish-age-unverified)"
            )));
        }
    }

    /// Held takes whose publish was never read are counted, and the
    /// counts reported once, at the end of the run, against the takes
    /// judged; each subscriber's held-back violations are summarised once
    /// [`cap::SUMMARY_NS`] has passed and at the end of the run.
    fn tick_publish_age(&mut self, now_ns: u64) {
        for h in self.publish_age.expire(now_ns, self.all_read) {
            self.publish_age
                .tally
                .entry(h.sub_ref)
                .or_insert_with(|| publish_age::Tally {
                    topic: h.topic,
                    ..Default::default()
                })
                .unmatched += 1;
        }
        if self.all_read && !self.publish_age.reported {
            self.publish_age.reported = true;
            let mut notes: Vec<(String, String)> = self
                .publish_age
                .tally
                .iter()
                .filter_map(|(r, t)| t.note(r).map(|n| (r.clone(), n)))
                .collect();
            notes.sort();
            for (sub_ref, text) in notes {
                self.seen
                    .entry(("publish-age-unverified".to_string(), sub_ref))
                    .or_insert(now_ns);
                self.sink.note(Note::Warn(text));
            }
        }
        let all_read = self.all_read;
        let due: Vec<(String, usize, f64)> = self
            .publish_age
            .caps
            .iter_mut()
            .filter_map(|(r, c)| c.due(now_ns, all_read).map(|(n, w)| (r.clone(), n, w)))
            .collect();
        for (sub_ref, held, worst) in due {
            let topic = self
                .view
                .topics
                .iter()
                .find(|(_, t)| t.subscribers.contains(&sub_ref))
                .map_or_else(String::new, |(f, _)| f.clone());
            self.note_violation(
                "publish-age-runtime".to_string(),
                Severity::Error,
                topic.clone(),
                format!(
                    "topic '{topic}': subscriber '{sub_ref}' took {held} more sample(s) past its \
                     max_publish_age after the first {} written one by one, the oldest \
                     published {worst:.2} ms after its stamp",
                    cap::WRITTEN
                ),
                now_ns,
                None,
            );
        }
    }

    /// `path-latency-runtime` (play_launch #140): a take of a path input
    /// may start a job of that path ([`path_latency`]).
    fn path_latency_take(&mut self, event: &InterceptionEvent) {
        if self.path_latency.is_empty() {
            return;
        }
        let Some(topic) = self
            .topic_hash_to_fqn
            .get(&event.topic_hash)
            .and_then(|f| self.view.topics.get(f))
        else {
            return;
        };
        let refs = refs_of(
            &self.handle_owner,
            &topic.subscribers,
            event.topic_hash,
            event.handle,
        );
        let stamp = (event.stamp_sec != 0 || event.stamp_nanosec != 0)
            .then(|| pack_stamp(event.stamp_sec, event.stamp_nanosec));
        self.path_latency
            .take(refs.into_iter(), event.tid, stamp, event.monotonic_ns);
    }

    /// A publish on a path output ends a job of an input path, or is
    /// remembered for the timer callback it runs in.
    fn path_latency_publish(&mut self, event: &InterceptionEvent) {
        if self.path_latency.is_empty() {
            return;
        }
        let view = self.view.clone();
        let Some(topic) = self
            .topic_hash_to_fqn
            .get(&event.topic_hash)
            .and_then(|f| view.topics.get(f))
        else {
            return;
        };
        let refs = refs_of(
            &self.handle_owner,
            &topic.publishers,
            event.topic_hash,
            event.handle,
        );
        let stamp = (event.stamp_sec != 0 || event.stamp_nanosec != 0)
            .then(|| pack_stamp(event.stamp_sec, event.stamp_nanosec));
        let jobs = self.path_latency.publish(
            &view.path_latency,
            refs.into_iter(),
            event.tid,
            stamp,
            event.monotonic_ns,
        );
        for job in jobs {
            self.judge_path_job(job, false);
        }
    }

    /// A timer callback ended: a job of the timer paths its timer runs.
    fn path_latency_timer_job(&mut self, event: &InterceptionEvent) {
        if self.path_latency.is_empty() {
            return;
        }
        // `JobEnd`: the timer id in `handle`, the elapsed time in
        // `topic_hash` (`interception::jobs`).
        for job in self.path_latency.timer_job(
            event.tid,
            event.handle,
            event.topic_hash,
            event.monotonic_ns,
        ) {
            self.judge_path_job(job, true);
        }
    }

    /// A late job or output under a stated `miss`: counted, not a
    /// violation; logged once per path or chain at info (#278).
    fn note_counted_miss(&mut self, rule: &str, key: &str, what: &str) {
        if self
            .seen
            .insert((format!("{rule}-counted"), key.to_string()), 0)
            .is_none()
        {
            self.sink.note(Note::Warn(format!(
                "[runtime] {what}: counted as a miss, not a violation, since a miss is stated \
                 ({rule} at info; the miss window decides)"
            )));
        }
    }

    /// A path's miss window counts the jobs play_launch identifies; an
    /// activation that published none of the path's outputs is not seen,
    /// so the window is a lower bound on misses (`path-miss-partial`, once
    /// per path).
    fn note_partial_activations(&mut self, key: &str) {
        if self
            .seen
            .insert(("path-miss-partial".to_string(), key.to_string()), 0)
            .is_none()
        {
            self.sink.note(Note::Warn(format!(
                "[runtime] path '{key}': its miss window counts the jobs that published an \
                 output; an activation that published none is not seen, so misses may be \
                 undercounted (path-miss-partial)"
            )));
        }
    }

    fn judge_path_job(&mut self, job: path_latency::Job, timer: bool) {
        let w = &self.view.path_latency[job.path];
        let response_ms = job.response_ns as f64 / 1e6;
        let late = response_ms > w.max_latency_ms;
        // With `miss` stated, max_latency is a weakly-hard deadline: a late
        // job is one counted miss, only the window or the run a violation
        // (ros-contract 4.3, ruled for #278).
        if let Some(bound) = w.miss {
            let key = w.key.clone();
            let max = w.max_latency_ms;
            self.note_partial_activations(&key);
            if late {
                self.note_counted_miss(
                    "path-latency-runtime",
                    &key,
                    &format!("path '{key}': a job took {response_ms:.2} ms, past its max_latency of {max:.2} ms"),
                );
            }
            let found = self
                .path_miss
                .entry(job.path)
                .or_default()
                .record(late, &bound);
            for v in found {
                let (rule, message) = match v {
                    drop::DropViolation::Window {
                        lost,
                        max: m,
                        window,
                    } => (
                        "path-miss-window-runtime",
                        format!(
                            "path '{key}': {lost} of its last {window} jobs missed its max_latency \
                             ({max:.2} ms), over the declared miss of {m} in {window}"
                        ),
                    ),
                    drop::DropViolation::Consecutive { run, max: m } => (
                        "path-miss-consecutive-runtime",
                        format!(
                            "path '{key}': {run} consecutive jobs missed its max_latency \
                             ({max:.2} ms), over the declared miss.max_consecutive of {m}"
                        ),
                    ),
                };
                self.emit_breach(
                    rule.to_string(),
                    Severity::Error,
                    key.clone(),
                    message,
                    job.end_ns,
                    Some(job.end_ns),
                );
            }
            return;
        }
        if !late {
            return;
        }
        let (key, bound) = (w.key.clone(), w.max_latency_ms);
        let write = self
            .path_latency_caps
            .entry(job.path)
            .or_default()
            .report(response_ms);
        if !write {
            self.violation_count += 1;
            return;
        }
        let what = if timer {
            "a timer callback of it took, from its start to its output's publish,"
        } else {
            "a job took, from its input's take to its output's publish,"
        };
        self.emit_breach_episode(
            "path-latency-runtime".to_string(),
            Severity::Error,
            key.clone(),
            format!(
                "path '{key}': {what} {response_ms:.2} ms, past its max_latency of {bound:.2} ms"
            ),
            job.end_ns,
            job.end_ns,
        );
    }

    /// A path with no job judged, at the end of the run (#186): once, with
    /// why. Judged at the end, so a path that pairs late is judged, not
    /// latched unverified by what came before its first job.
    fn report_unjudged_paths(&mut self, now_ns: u64) {
        // Timer jobs still held for their outputs to settle are judged first.
        for job in self.path_latency.flush() {
            self.judge_path_job(job, true);
        }
        let view = self.view.clone();
        for (i, why) in self.path_latency.unverified(&view.path_latency) {
            let key = &view.path_latency[i].key;
            let st = &self.path_latency.state[i];
            let why = match why {
                path_latency::Unverified::NotTriggered => {
                    "its trigger was never taken in the run".to_string()
                }
                path_latency::Unverified::NeverPublished => format!(
                    "it was triggered {} time(s) and published none of its outputs",
                    st.takes
                ),
                path_latency::Unverified::Unstamped => format!(
                    "its {} output publish(es) after its first take carry no header.stamp (or a \
                     zero one), and no recorded callback boundary paired one with its take",
                    st.unattributed
                ),
                path_latency::Unverified::NoTakeCarried => format!(
                    "none of its {} output publish(es) after its first take carried a stamp it \
                     took on the publishing thread, and no recorded callback boundary paired one \
                     with its take (the node restamps, or the work crosses threads)",
                    st.unattributed
                ),
                path_latency::Unverified::NoTimerCallback => {
                    "no timer callback of it was seen to publish its outputs: callback \
                     boundaries are recorded for real-time processes and under \
                     --record-events"
                        .to_string()
                }
                path_latency::Unverified::AmbiguousTimer => {
                    "each of its outputs a timer callback published was published by callbacks \
                     of more than one timer, so none tells which callbacks are its"
                        .to_string()
                }
            };
            let seen_key = ("path-latency-unverified".to_string(), key.clone());
            if self.seen.insert(seen_key, now_ns).is_none() {
                self.sink.note(Note::Warn(format!(
                    "[runtime] path '{key}' states `max_latency`, but {why}: its jobs are not \
                     judged (path-latency-unverified)"
                )));
            }
        }
    }

    /// Each path's held-back violations, once a minute and at the end.
    fn tick_path_latency(&mut self, now_ns: u64) {
        let all_read = self.all_read;
        if all_read && !self.path_latency.is_empty() {
            self.report_unjudged_paths(now_ns);
        }
        let due: Vec<(usize, usize, f64)> = self
            .path_latency_caps
            .iter_mut()
            .filter_map(|(i, c)| c.due(now_ns, all_read).map(|(n, w)| (*i, n, w)))
            .collect();
        for (i, held, worst) in due {
            let w = &self.view.path_latency[i];
            let (key, bound) = (w.key.clone(), w.max_latency_ms);
            self.note_violation(
                "path-latency-runtime".to_string(),
                Severity::Error,
                key.clone(),
                format!(
                    "path '{key}': {held} more job(s) past its max_latency of {bound:.2} ms \
                     after the first {} written one by one, the longest {worst:.2} ms",
                    cap::WRITTEN
                ),
                now_ns,
                None,
            );
        }
    }

    /// An external producer's `source_latency` (rlm v0.3.55, issue #36),
    /// judged at each in-tree take as rlm v0.3.66 defines it (#108,
    /// `source-latency-external`): the age `take - header.stamp`, on the
    /// wall clock, past `source_latency + max_latency + ε` is a violation.
    /// The span cannot be split between the producer and the hop, and the
    /// breach instant is on the far clock, so none is stated. Where the
    /// subscriber states no `max_latency`, no `ε` is stated for its link, or
    /// the sample has no wall-clock stamp, the take is unverified, logged
    /// once per subscription, never a violation.
    fn check_external_source_latency(&mut self, event: &InterceptionEvent) {
        if self.view.external_source_latency_ms.is_empty() {
            return;
        }
        let Some(fqn) = self.topic_hash_to_fqn.get(&event.topic_hash) else {
            return;
        };
        let Some(&bound_ms) = self.view.external_source_latency_ms.get(fqn) else {
            return;
        };
        let Some(topic) = self.view.topics.get(fqn) else {
            return;
        };
        let refs = refs_of(
            &self.handle_owner,
            &topic.subscribers,
            event.topic_hash,
            event.handle,
        );
        // An undeclared subscription is judged by nothing (register K15).
        let Some(sub_ref) = refs.first().map(|r| (*r).clone()) else {
            return;
        };
        let fqn = fqn.clone();
        let bounds: Vec<Option<(f64, f64)>> = refs
            .iter()
            .map(|r| {
                let t = self.view.sub_transmission.get(*r)?;
                Some((t.max_latency_ms?, t.clock_offset_ms?))
            })
            .collect();
        let wall_ns = event.monotonic_ns as i128 + self.realtime_offset_ns;
        let stamp_ns = event.stamp_sec as i128 * 1_000_000_000 + event.stamp_nanosec as i128;
        // rlm v0.3.66 (#108, `source-latency-external`): every take has
        // `take - stamp <= source_latency + max_latency + ε`, ε the target's
        // bound on the offset between the subscriber's clock and the far end
        // of its link. Unverified, logged once, never a violation (K12),
        // where a fact is missing or the sample cannot be timed.
        let missing = bounds.iter().any(Option::is_none);
        let reason = external_unverified(
            event.stamp_sec,
            event.stamp_nanosec,
            wall_ns,
            !refs.iter().any(|r| {
                self.view
                    .sub_transmission
                    .get(*r)
                    .is_none_or(|t| t.max_latency_ms.is_none())
            }),
            !missing,
        );
        if let Some(why) = reason {
            let key = ("source-latency-unverified".to_string(), sub_ref.clone());
            if self.seen.insert(key, event.monotonic_ns).is_none() {
                self.sink.note(Note::Warn(format!(
                    "[runtime] topic '{fqn}' has an external producer stating source_latency \
                     {bound_ms:.2} ms; at subscriber '{sub_ref}' {why}: not judged \
                     (source-latency-unverified)"
                )));
            }
            return;
        }
        // The loosest bound among the subscriber declarations this
        // subscription may be (an unknown owner falls back to the weakest).
        let (max_latency_ms, eps_ms) = bounds
            .iter()
            .flatten()
            .copied()
            .reduce(|a, b| (a.0.max(b.0), a.1.max(b.1)))
            .expect("every bound present");
        let limit_ms = bound_ms + max_latency_ms + eps_ms;
        let age_ms = (wall_ns - stamp_ns) as f64 / 1e6;
        if age_ms > limit_ms + 1e-9 {
            self.emit_breach(
                "source-latency-external-runtime".to_string(),
                Severity::Error,
                fqn.clone(),
                format!(
                    "topic '{fqn}': subscriber '{sub_ref}' took a sample {age_ms:.2} ms after \
                     its header.stamp, past the external producer's source_latency \
                     {bound_ms:.2} ms + its max_latency {max_latency_ms:.2} ms + the clocks' \
                     offset bound {eps_ms:.2} ms = {limit_ms:.2} ms; the producer may have \
                     been late or the hop slow, which this check cannot tell apart"
                ),
                event.monotonic_ns,
                // On the far end's clock, offset by up to ε: not stated.
                None,
            );
        }
    }

    /// A subscription of a `lossless` topic of an unstamped type whose take
    /// carried no sample id (#329): it is judged by nothing from now, and
    /// said once. Not a violation: the bound is unverified there.
    fn note_unidentified(
        &mut self,
        topic_hash: u64,
        handle: u64,
        why: crate::interception::sample::Status,
        ts: u64,
    ) {
        use crate::interception::sample::Status;
        let Some(fqn) = self.topic_hash_to_fqn.get(&topic_hash).cloned() else {
            return;
        };
        let Some(topic) = self.view.topics.get(&fqn) else {
            return;
        };
        if !topic.lossless {
            return;
        }
        let name = refs_of(&self.handle_owner, &topic.subscribers, topic_hash, handle)
            .first()
            .map_or_else(
                || format!("{fqn} (subscription {handle:#x})"),
                |r| (*r).clone(),
            );
        let reason = match why {
            Status::NoSequence => {
                "the middleware gives its samples no publication sequence number (Cyclone DDS \
                 does not; Fast DDS and Zenoh do)"
            }
            Status::Filtered => {
                "it is content-filtered, so a sample it does not take may have been filtered, \
                 not lost"
            }
            _ => "its take was given no message info to read the sample's number from",
        };
        if self
            .seen
            .insert(("lossless-unverified".to_string(), name.clone()), ts)
            .is_none()
        {
            self.sink.note(Note::Warn(format!(
                "[runtime] topic '{fqn}' is `lossless` and its type has no header.stamp, and \
                 for subscriber '{name}' {reason}: its samples are not judged \
                 (lossless-unverified)"
            )));
        }
    }

    /// `lossless-runtime` (rlm v0.3.48): on a `lossless` topic any sample
    /// settled as lost, never taken or taken past the subscriber's
    /// `max_latency`, is a violation. Messages are matched by stamp; a
    /// topic that publishes without one is reported unmonitored once.
    fn check_lossless(&mut self, topic_hash: u64, ts: u64) {
        let Some(fqn) = self.topic_hash_to_fqn.get(&topic_hash).cloned() else {
            return;
        };
        if !self.view.topics.get(&fqn).is_some_and(|t| t.lossless) {
            return;
        }
        // Each subscription is judged by its own subscriber's `max_latency`
        // (4.3, rlm fd90ff0). Its owner names the declaration; where the
        // owner is not known yet, the weakest bound among the topic's
        // subscribers, never another endpoint's tighter one. A declared
        // subscriber with no `max_latency` is not judged
        // (`lossless-unverified`); an undeclared one is judged by nothing.
        let handles: Vec<u64> = match self.state.get(&topic_hash) {
            Some(st) => st.loss.subscriptions().collect(),
            None => return,
        };
        let mut bounds: HashMap<u64, Option<drop::LateBound>> = HashMap::new();
        for handle in handles {
            let refs = refs_of(
                &self.handle_owner,
                &self.view.topics[&fqn].subscribers,
                topic_hash,
                handle,
            );
            if refs.is_empty() {
                bounds.insert(handle, None);
                continue;
            }
            let each: Vec<Option<drop::LateBound>> = refs
                .iter()
                .map(|r| {
                    let t = self.view.sub_transmission.get(*r)?;
                    Some(drop::LateBound {
                        max_latency_ns: (t.max_latency_ms? * 1e6) as u64,
                        timed: t.synced || t.clock_offset_ms.is_some(),
                        offset_ns: t.clock_offset_ms.map_or(0, |e| (e * 1e6) as u64),
                    })
                })
                .collect();
            let bound = if each.iter().any(Option::is_none) {
                None
            } else {
                each.iter()
                    .flatten()
                    .copied()
                    .reduce(|a, b| drop::LateBound {
                        max_latency_ns: a.max_latency_ns.max(b.max_latency_ns),
                        timed: a.timed && b.timed,
                        offset_ns: a.offset_ns.max(b.offset_ns),
                    })
            };
            if bound.is_none() {
                let name = match refs.as_slice() {
                    [one] => (*one).clone(),
                    _ => format!("{fqn} (subscription {handle:#x})"),
                };
                let key = ("lossless-unverified".to_string(), name.clone());
                if self.seen.insert(key, ts).is_none() {
                    self.sink.note(Note::Warn(format!(
                        "[runtime] topic '{fqn}' is `lossless`, but subscriber '{name}' states \
                         no `max_latency`, so the time by which a sample counts as lost is \
                         unknown: its samples are not judged (lossless-unverified)"
                    )));
                }
            }
            bounds.insert(handle, bound);
        }
        let Some(st) = self.state.get_mut(&topic_hash) else {
            return;
        };
        let unstamped = st.loss.unstamped;
        let found = st.loss.settle(ts, self.read_to_ns, self.all_read, |sub| {
            bounds.get(&sub).copied().flatten()
        });
        // Not a violation: the bound is unverified, which strict mode must
        // not treat as broken. Said once per topic.
        if unstamped
            && self
                .seen
                .insert(("lossless-unmonitored".to_string(), fqn.clone()), ts)
                .is_none()
        {
            self.sink.note(Note::Warn(format!(
                "[runtime] topic '{fqn}' is `lossless` but its messages carry no \
                 header.stamp, and the middleware publishing them numbers no sample (play_launch \
                 reads Fast DDS's and Zenoh's sequence numbers), so a lost message cannot be \
                 told from a delivered one: the bound is unverified at run time \
                 (lossless-unmonitored)"
            )));
        }
        for (_sub, _stamp, how, breach) in found {
            if let drop::Lost::Undecided { latency_ns } = how {
                if self
                    .seen
                    .insert(("lossless-unverified".to_string(), fqn.clone()), ts)
                    .is_none()
                {
                    self.sink.note(Note::Warn(format!(
                        "[runtime] topic '{fqn}' is `lossless`, and a subscriber took a sample \
                         {:.2} ms after its publish, within the clocks' stated offset of its \
                         max_latency: on time or late depending on how the clocks differ, so \
                         the bound is unverified (lossless-unverified)",
                        latency_ns as f64 / 1e6
                    )));
                }
                continue;
            }
            let message = match how {
                drop::Lost::Never => format!(
                    "topic '{fqn}' is lossless, but a subscriber never took one of its samples \
                     by the end of the run"
                ),
                drop::Lost::NotTaken { waited_ns, timed } => format!(
                    "topic '{fqn}' is lossless, but a subscriber had not taken one of its \
                     samples {:.2} ms after its publish, {}, which counts as lost",
                    waited_ns as f64 / 1e6,
                    if timed {
                        "past its max_latency"
                    } else {
                        "past the settle window of a link whose clocks are not synchronised"
                    }
                ),
                drop::Lost::Late { latency_ns } => format!(
                    "topic '{fqn}' is lossless, but a subscriber took a sample {:.2} ms after \
                     its publish, past its max_latency, which counts as lost",
                    latency_ns as f64 / 1e6
                ),
                drop::Lost::Undecided { .. } => unreachable!("handled above"),
            };
            self.emit_breach(
                "lossless-runtime".to_string(),
                Severity::Error,
                fqn.clone(),
                message,
                ts,
                breach,
            );
        }
    }

    /// Register K23: `max-latency-runtime` and `max-jitter-runtime` judge
    /// a chain only through an output that carries an input's
    /// `header.stamp`. A chain whose nodes restamp, or that crosses a
    /// timer, never offers one, and its bounds would pass in silence. So
    /// after [`STAMP_EVIDENCE_OUTPUTS`] outputs with no match, the bounds
    /// are said unverified once, as `rate-unverified` says of a rate: a
    /// log line, not a violation. The count decides only whether the
    /// chain is observable; it judges no bound.
    fn note_chain_stamps(
        &mut self,
        output_fqn: &str,
        unstamped: bool,
        stamp_sec: i32,
        stamp_nanosec: u32,
        ts: u64,
    ) {
        let stamp_key = pack_stamp(stamp_sec, stamp_nanosec);
        let mut unverified: Vec<String> = Vec::new();
        for sp in &self.view.scope_paths {
            if sp.is_loop()
                || !sp.output_topics.iter().any(|t| t == output_fqn)
                || (sp.max_latency_ms.is_none() && sp.max_jitter_ms.is_none())
            {
                continue;
            }
            let matched = !unstamped
                && sp.input_topics.iter().any(|i| {
                    self.state
                        .get(&fnv1a(i.as_bytes()))
                        .is_some_and(|st| st.last_pub_for_stamp.contains_key(&stamp_key))
                });
            let entry = self.chain_stamps.entry(sp.name.clone()).or_default();
            entry.0 = entry.0.saturating_add(1);
            entry.1 |= matched;
            if entry.0 >= STAMP_EVIDENCE_OUTPUTS && !entry.1 {
                unverified.push(sp.name.clone());
            }
        }
        for name in unverified {
            if self
                .seen
                .insert(("latency-unverified".to_string(), name.clone()), ts)
                .is_none()
            {
                self.sink.note(Note::Warn(format!(
                    "[runtime] event chain '{name}': {STAMP_EVIDENCE_OUTPUTS} outputs carried \
                     no input's header.stamp (a node restamps, or the chain crosses a timer), \
                     so its max_latency and max_jitter are unverified at run time \
                     (latency-unverified)"
                )));
            }
        }
    }

    /// `max-latency-runtime` — for every scope path whose output topic
    /// is `topic_hash` and whose declared `max_latency_ms` is set,
    /// look up the most recent publish on the input topic that carried
    /// the same stamp. Latency = current_monotonic_ns − input_pub_monotonic_ns.
    fn check_max_latency(
        &mut self,
        output_topic_hash: u64,
        stamp_sec: i32,
        stamp_nanosec: u32,
        ts: u64,
    ) {
        let Some(output_fqn) = self.topic_hash_to_fqn.get(&output_topic_hash).cloned() else {
            return;
        };
        let unstamped = stamp_sec == 0 && stamp_nanosec == 0;
        self.note_chain_stamps(&output_fqn, unstamped, stamp_sec, stamp_nanosec, ts);
        if unstamped {
            return;
        }
        let stamp_key = pack_stamp(stamp_sec, stamp_nanosec);

        // Collect candidate scope paths whose output matches this topic
        // before recursing into &mut self for emit.
        let scope_paths = self.view.scope_paths.clone();
        for sp in &scope_paths {
            if sp.is_loop() || !sp.output_topics.iter().any(|t| t == &output_fqn) {
                continue;
            }
            if sp.max_latency_ms.is_none() && sp.max_jitter_ms.is_none() {
                continue;
            }
            for input_fqn in &sp.input_topics {
                let input_hash = fnv1a(input_fqn.as_bytes());
                // The earliest publish of the stamp on this input that the
                // chain has not answered (#363); else, for a stamp already
                // answered, the latest publish of it.
                let d = self.chain_deadlines.get(&sp.name);
                let first = d.and_then(|d| d.first_pub.get(&input_hash)?.get(&stamp_key).copied());
                let answered = d
                    .and_then(|d| d.answered.get(&input_hash))
                    .is_some_and(|a| a.contains_key(&stamp_key));
                let latest = self
                    .state
                    .get(&input_hash)
                    .and_then(|st| st.last_pub_for_stamp.get(&stamp_key).copied());
                if first.is_none() && !answered && latest.is_some() {
                    // The stamp's first publish is no longer held: timed
                    // from its latest, the latency could read too low, the
                    // under-reading #363 fixes. Not judged; said once.
                    self.note_first_publish_lost(&sp.name, input_fqn);
                    continue;
                }
                let input_pub = first.or(latest);
                match input_pub {
                    Some(input_pub_ns) => self.judge_chain_instance(
                        sp,
                        input_fqn,
                        &output_fqn,
                        stamp_key,
                        input_pub_ns,
                        ts,
                    ),
                    // The input publish may be in a ring not read yet: hold
                    // the output until it is (#82).
                    None => {
                        if self.held_chain_outputs.len() >= HELD_OUTPUTS_MAX {
                            self.held_chain_outputs.pop_front();
                        }
                        self.held_chain_outputs.push_back(HeldOutput {
                            chain: sp.name.clone(),
                            input_hash,
                            stamp: stamp_key,
                            output_fqn: output_fqn.clone(),
                            ts,
                        });
                    }
                }
            }
        }
    }

    /// `latency-unverified` for a chain output whose input stamp lost its
    /// first publish (#363): logged once per chain.
    fn note_first_publish_lost(&mut self, chain: &str, input_fqn: &str) {
        let key = (
            "latency-unverified".to_string(),
            format!("{chain} (first publish)"),
        );
        if self.seen.insert(key, 0).is_none() {
            self.sink.note(Note::Warn(format!(
                "[runtime] event chain '{chain}': an output carried a stamp of '{input_fqn}' \
                 whose first publish is no longer held (more than {} unanswered stamps, or \
                 published before the chain was tracked), so that output's latency is \
                 unverified, never judged from a later publish (latency-unverified)",
                StampTimes::CAPACITY
            )));
        }
    }

    /// A stamped take of an event chain's output by a subscriber that states
    /// a `max_outage`: an end the chain's outage is judged at (#269).
    fn note_chain_end_take(&mut self, event: &InterceptionEvent) {
        if !matches!(event.kind, EventKind::Take)
            || (event.stamp_sec == 0 && event.stamp_nanosec == 0)
            || self.blind_subs.contains(&(event.topic_hash, event.handle))
        {
            return;
        }
        let Some(fqn) = self.topic_hash_to_fqn.get(&event.topic_hash) else {
            return;
        };
        let Some(topic) = self.view.topics.get(fqn) else {
            return;
        };
        let bound = refs_of(
            &self.handle_owner,
            &topic.subscribers,
            event.topic_hash,
            event.handle,
        )
        .iter()
        .filter_map(|r| self.view.sub_transmission.get(*r)?.max_outage_ms)
        .reduce(f64::min);
        let Some(bound_ms) = bound else {
            return;
        };
        let stamp = pack_stamp(event.stamp_sec, event.stamp_nanosec);
        for sp in &self.view.scope_paths {
            if sp.is_loop() || !sp.output_topics.iter().any(|t| t == fqn) {
                continue;
            }
            self.chain_outage.take(
                &sp.name,
                event.handle,
                (bound_ms * 1e6) as u64,
                stamp,
                event.monotonic_ns,
            );
        }
    }

    /// `chain-outage-runtime` (#269): an end that took no fresh data, a
    /// stamp its chain's input published after the last fresh one, for
    /// longer than its `max_outage`. `chain-outage-unverified` where the
    /// chain's outputs carry no input's stamp.
    fn tick_chain_outage(&mut self, now_ns: u64) {
        let inputs: HashMap<String, Vec<u64>> = self
            .view
            .scope_paths
            .iter()
            .map(|sp| {
                (
                    sp.name.clone(),
                    sp.input_topics
                        .iter()
                        .map(|t| fnv1a(t.as_bytes()))
                        .collect(),
                )
            })
            .collect();
        let state = &self.state;
        self.chain_outage.resolve(now_ns, |chain, stamp| {
            inputs
                .get(chain)?
                .iter()
                .filter_map(|h| state.get(h)?.last_pub_for_stamp.get(&stamp).copied())
                .min()
        });
        for b in self.chain_outage.judge(now_ns) {
            self.emit_breach_episode(
                "chain-outage-runtime".to_string(),
                Severity::Error,
                b.chain.clone(),
                format!(
                    "event chain '{}': an end subscription took no sample carrying a new input \
                     stamp for longer than its max_outage ({:.2} ms) since {:.3} s: its takes, if \
                     any, carried data the input had already sent",
                    b.chain,
                    b.bound_ns as f64 / 1e6,
                    b.since_ns as f64 / 1e9
                ),
                now_ns,
                b.since_ns.saturating_add(b.bound_ns),
            );
        }
        for chain in self.chain_outage.unverified(STAMP_EVIDENCE_OUTPUTS) {
            if self
                .seen
                .insert(
                    ("chain-outage-unverified".to_string(), chain.clone()),
                    now_ns,
                )
                .is_none()
            {
                self.sink.note(Note::Warn(format!(
                    "[runtime] event chain '{chain}': {STAMP_EVIDENCE_OUTPUTS} takes at its end \
                     carried no stamp its input published, so its outage on fresh data is \
                     unverified at run time (chain-outage-unverified)"
                )));
            }
        }
    }

    /// A stamped publish on `topic_hash`: an input of every event chain with
    /// a `max_latency` that names it, due an output by `t + max_latency`.
    fn note_chain_input(&mut self, topic_hash: u64, stamp: u64, t: u64) {
        let Some(fqn) = self.topic_hash_to_fqn.get(&topic_hash) else {
            return;
        };
        for sp in &self.view.scope_paths {
            if sp.is_loop()
                || (sp.max_latency_ms.is_none() && sp.max_jitter_ms.is_none())
                || !sp.input_topics.iter().any(|i| i == fqn)
            {
                continue;
            }
            // Every input, a fan-in's too: its output is timed from the
            // first unanswered publish of the stamp it carries (#363).
            let d = self.chain_deadlines.entry(sp.name.clone()).or_default();
            let lost = d
                .lost
                .get(&topic_hash)
                .is_some_and(|l| l.contains_key(&stamp));
            let first = d.first_pub.entry(topic_hash).or_default();
            if !lost
                && !first.contains_key(&stamp)
                && let Some(evicted) = first.insert_evicting(stamp, t)
            {
                d.lost.entry(topic_hash).or_default().insert(evicted, t);
            }
            // The deadline, for one input topic only: a fan-in's output
            // carries the stamp of one of its inputs (with `sync:`, one per
            // matched set), so the other inputs' stamps would read as
            // missing outputs.
            if sp.max_latency_ms.is_none()
                || sp.input_topics.len() != 1
                || d.pending.iter().any(|&(s, _)| s == stamp)
            {
                continue;
            }
            if d.pending.len() >= HELD_OUTPUTS_MAX {
                d.pending.pop_front();
            }
            d.pending.push_back((stamp, t));
        }
    }

    /// Inputs whose deadline passed by `now_ns` with no output carrying
    /// their stamp: `max-latency-runtime` (#83). rlm's formula
    /// `□ (pub_in → ◇_[0, max_latency] pub_out)` is broken at the deadline
    /// whether an output ever comes or not; it used to be judged only when a
    /// late output arrived.
    fn tick_chain_deadlines(&mut self, now_ns: u64) {
        let chains: Vec<(String, u64, String)> = self
            .view
            .scope_paths
            .iter()
            .filter(|sp| !sp.is_loop())
            .filter_map(|sp| {
                Some((
                    sp.name.clone(),
                    (sp.max_latency_ms? * 1e6) as u64,
                    sp.output_topics.first()?.clone(),
                ))
            })
            .collect();
        let with_miss: HashSet<String> = self
            .view
            .scope_paths
            .iter()
            .filter(|sp| sp.miss.is_some())
            .map(|sp| sp.name.clone())
            .collect();
        for (name, max_ns, output_fqn) in chains {
            let Some(d) = self.chain_deadlines.get_mut(&name) else {
                continue;
            };
            let mut missed = None;
            while let Some(&(_, t_in)) = d.pending.front() {
                if t_in.saturating_add(max_ns) >= now_ns {
                    break;
                }
                d.pending.pop_front();
                if d.armed && missed.is_none() {
                    missed = Some(t_in);
                }
            }
            if let Some(t_in) = missed {
                let message = format!(
                    "event chain '{name}': no output carried the stamp of the input published \
                     at {:.3} s within the declared max ({} ms)",
                    t_in as f64 / 1e9,
                    max_ns as f64 / 1e6
                );
                // A miss is stated: counted by the window, not a violation.
                if with_miss.contains(&name) {
                    self.note_counted_miss("max-latency-runtime", &name, &message);
                    continue;
                }
                self.emit(
                    "max-latency-runtime".to_string(),
                    Severity::Error,
                    output_fqn,
                    message,
                    t_in + max_ns,
                );
            }
        }
    }

    /// The input publish of `stamp` on `input_hash` was read at
    /// `input_pub_ns`: judge the chain outputs that waited for it (#82), and
    /// drop the ones held past [`drop::SETTLE_NS`], whose input was never
    /// read.
    fn release_held_outputs(&mut self, input_hash: u64, stamp: u64, input_pub_ns: u64) {
        let now = input_pub_ns;
        self.held_chain_outputs
            .retain(|h| now.saturating_sub(h.ts) < drop::SETTLE_NS || h.ts > now);
        let (ready, kept): (Vec<HeldOutput>, Vec<HeldOutput>) = self
            .held_chain_outputs
            .drain(..)
            .partition(|h| h.input_hash == input_hash && h.stamp == stamp);
        self.held_chain_outputs = kept.into();
        if ready.is_empty() {
            return;
        }
        let scope_paths = self.view.scope_paths.clone();
        for h in ready {
            let Some(sp) = scope_paths.iter().find(|sp| sp.name == h.chain) else {
                continue;
            };
            let Some(input_fqn) = sp
                .input_topics
                .iter()
                .find(|t| fnv1a(t.as_bytes()) == input_hash)
            else {
                continue;
            };
            self.judge_chain_instance(sp, input_fqn, &h.output_fqn, stamp, input_pub_ns, h.ts);
        }
    }

    /// One chain instance: the input publish of `stamp` at `input_pub_ns`,
    /// its output at `ts`.
    fn judge_chain_instance(
        &mut self,
        sp: &view::ScopePathView,
        input_fqn: &str,
        output_fqn: &str,
        stamp_key: u64,
        input_pub_ns: u64,
        ts: u64,
    ) {
        if ts <= input_pub_ns {
            return;
        }
        // The input has its output: no deadline to judge (#83), and a later
        // publish of the stamp starts a new instance (#363).
        let d = self.chain_deadlines.entry(sp.name.clone()).or_default();
        d.armed = true;
        d.pending.retain(|&(s, _)| s != stamp_key);
        let input_hash = fnv1a(input_fqn.as_bytes());
        if let Some(first) = d.first_pub.get_mut(&input_hash) {
            first.remove(&stamp_key);
        }
        d.answered
            .entry(input_hash)
            .or_default()
            .insert(stamp_key, ts);
        // `route: earliest`: only the first output carrying this input's
        // stamp is the chain's.
        if sp.earliest {
            let judged = self.chain_first_out.entry(sp.name.clone()).or_default();
            if judged.contains(&stamp_key) {
                return;
            }
            judged.push_back(stamp_key);
            if judged.len() > EARLIEST_STAMPS_KEPT {
                judged.pop_front();
            }
        }
        let latency_ms = (ts - input_pub_ns) as f64 / 1_000_000.0;
        // `max_jitter` (register K13): the spread of the chain's latencies
        // over every instance seen.
        if let Some(j) = sp.max_jitter_ms
            && let Some(spread) = self
                .chain_jitter
                .entry(sp.name.clone())
                .or_default()
                .record(ts - input_pub_ns, (j * 1e6) as u64)
        {
            let message = format!(
                "event chain '{}': its latencies now span {:.2} ms, over the declared \
                 max_jitter ({j} ms)",
                sp.name,
                spread as f64 / 1e6
            );
            self.emit(
                "max-jitter-runtime".to_string(),
                Severity::Error,
                output_fqn.to_string(),
                message,
                ts,
            );
        }
        if let Some(max) = sp.max_latency_ms
            && latency_ms > max
        {
            let message = format!(
                "event chain '{}' (input '{}' → output '{}'): observed latency {:.2} ms > \
                 declared max ({})",
                sp.name, input_fqn, output_fqn, latency_ms, max
            );
            // With `miss` stated, a late output is a counted miss, judged by
            // the window (#278).
            if sp.miss.is_some() {
                self.note_counted_miss("max-latency-runtime", &sp.name, &message);
                return;
            }
            self.emit(
                "max-latency-runtime".to_string(),
                Severity::Error,
                output_fqn.to_string(),
                message,
                ts,
            );
        }
    }

    /// A feedback loop's `max_latency` (rlm docs/design/feedback-loops.md),
    /// judged on the data-age tracker's loop samples (`chains.rs`): the
    /// time from a publish on the loop's topic to the next publish there
    /// that carries its data around the loop. A sample that crossed a
    /// sampled hop is attributed by estimate, so a loop with any such sample
    /// is logged once as `latency-unverified`, never a violation; a loop
    /// measured on carried stamps alone is judged (`loop-latency-runtime`).
    fn emit_creation(&mut self, f: creation::Finding, ts: u64) {
        match f {
            // Decided at the event that breaks the count (a creation over
            // it, or the first spin under it): that is the breach (#32).
            creation::Finding::Violation { ep_ref, message } => self.emit_breach(
                "endpoint-count-runtime".to_string(),
                Severity::Error,
                ep_ref,
                message,
                ts,
                Some(ts),
            ),
            creation::Finding::Unverified { node, message } => {
                let key = ("endpoint-count-unverified".to_string(), node);
                if self.seen.insert(key, ts).is_none() {
                    self.sink.note(Note::Warn(message));
                }
            }
        }
    }

    /// At the end of a run: a node with `created: init` endpoints that never
    /// put a handle of its own in a wait set was never seen to spin, so its
    /// count at the first spin is unverified, never passed (register K36).
    pub fn judge_unspun(&mut self, ts: u64) {
        for f in self.creations.unspun() {
            self.emit_creation(f, ts);
        }
    }

    pub fn judge_loops(&mut self, loops: &[crate::interception::chains::TopicLoop], ts: u64) {
        let chains: Vec<(String, String, f64)> = self
            .view
            .scope_paths
            .iter()
            .filter(|sp| sp.is_loop())
            .filter_map(|sp| {
                Some((
                    sp.name.clone(),
                    sp.input_topics[0].clone(),
                    sp.max_latency_ms?,
                ))
            })
            .collect();
        for (name, topic, max) in chains {
            let Some(l) = loops.iter().find(|l| l.topic == topic) else {
                continue;
            };
            let Some(observed) = l.max_ms else {
                continue;
            };
            if l.estimated_share > 0.0 {
                if self
                    .seen
                    .insert(("latency-unverified".to_string(), name.clone()), ts)
                    .is_none()
                {
                    self.sink.note(Note::Warn(format!(
                        "[runtime] feedback loop '{name}' on {topic}: {} traversal(s), max \
                         {observed:.2} ms against max_latency {max} ms, attributed through \
                         sampled hops ({:.0}% of traversals), so unverified at run time \
                         (latency-unverified)",
                        l.samples,
                        l.estimated_share * 100.0
                    )));
                }
                continue;
            }
            if observed > max {
                self.emit(
                    "loop-latency-runtime".to_string(),
                    Severity::Error,
                    topic.clone(),
                    format!(
                        "feedback loop '{name}' on {topic}: observed loop latency \
                         {observed:.2} ms > declared max ({max})"
                    ),
                    ts,
                );
            }
        }
    }

    /// A service server's `min_interarrival`, judged on each request it
    /// takes (register K21). The server is matched to its declaration
    /// through the node that created it (`ServiceServerInit` carries the
    /// node hash); with the owner unknown, the weakest bound among the
    /// service's servers, and none when one of them states none.
    /// The endpoint refs among `list` owned by `owner`, or all of them when
    /// the owner is unknown or owns none (register K15).
    fn owned_refs(list: &[String], owner: Option<u64>) -> Vec<String> {
        let mine: Vec<String> = list
            .iter()
            .filter(|r| match (owner, r.rsplit_once('/')) {
                (Some(o), Some((node, _))) => fnv1a(node.as_bytes()) == o,
                _ => true,
            })
            .cloned()
            .collect();
        if mine.is_empty() { list.to_vec() } else { mine }
    }

    /// The weakest of `refs`' bounds in `bounds`, with the ref stating it;
    /// `None` when any of them states none.
    fn weakest(refs: &[String], bounds: &HashMap<String, f64>) -> Option<(f64, String)> {
        let mut out: Option<(f64, String)> = None;
        for r in refs {
            let ms = *bounds.get(r)?;
            if out.as_ref().is_none_or(|(b, _)| ms > *b) {
                out = Some((ms, r.clone()));
            }
        }
        out
    }

    /// play_launch #138, #139: a request taken, answered, sent or answered
    /// back, for `max-response-runtime` and the client timeout observation.
    fn observe_call(&mut self, event: &InterceptionEvent) {
        let key = (event.topic_hash, event.handle);
        let seq = event.cpu_ns as i64;
        let Some(fqn) = self.service_hash_to_fqn.get(&event.topic_hash).cloned() else {
            return;
        };
        match event.kind {
            EventKind::ServiceRequestTaken | EventKind::ServiceResponseSent => {
                if self.view.srv_max_response_ms.is_empty() {
                    return;
                }
                let Some(servers) = self.view.service_servers.get(&fqn) else {
                    return;
                };
                let refs = Self::owned_refs(servers, self.server_owner.get(&key).copied());
                let Some((bound_ms, server_ref)) =
                    Self::weakest(&refs, &self.view.srv_max_response_ms)
                else {
                    return;
                };
                let writer = ((event.tid as u64) << 32) | event.payload_bytes as u64;
                if event.kind == EventKind::ServiceRequestTaken {
                    self.calls.take(
                        key,
                        (seq, writer),
                        call_response::OpenTake {
                            take_ns: event.monotonic_ns,
                            server_ref,
                            service: fqn,
                            bound_ms,
                            reported: false,
                        },
                    );
                    return;
                }
                let Some(t) = self.calls.respond(key, (seq, writer)) else {
                    let k = ("max-response-unverified".to_string(), server_ref.clone());
                    if self.seen.insert(k, event.monotonic_ns).is_none() {
                        self.sink.note(Note::Warn(format!(
                            "[runtime] server '{server_ref}' on '{fqn}' states `max_response`, but \
                             it sent a response whose request it was not seen to take, so that \
                             response time is not known: not judged (max-response-unverified)"
                        )));
                    }
                    return;
                };
                let ms = event.monotonic_ns.saturating_sub(t.take_ns) as f64 / 1e6;
                let tally = self.calls.tally.entry(fqn.clone()).or_default();
                if ms <= t.bound_ms {
                    tally.on_time += 1;
                    return;
                }
                if t.reported {
                    // Reported when the bound passed; the answer came late
                    // rather than never.
                    tally.unanswered = tally.unanswered.saturating_sub(1);
                    tally.late += 1;
                    return;
                }
                tally.late += 1;
                self.emit_breach_episode(
                    "max-response-runtime".to_string(),
                    Severity::Error,
                    fqn.clone(),
                    format!(
                        "service '{fqn}': server '{}' answered a request {ms:.2} ms after taking \
                         it, past its max_response of {:.2} ms",
                        t.server_ref, t.bound_ms
                    ),
                    event.monotonic_ns,
                    t.take_ns + (t.bound_ms * 1e6) as u64,
                );
            }
            EventKind::ServiceRequestSent | EventKind::ServiceResponseTaken => {
                if self.view.cli_timeout_ms.is_empty() {
                    return;
                }
                if event.kind == EventKind::ServiceResponseTaken {
                    if let Some((_, tracks)) = self.on_timeout.get_mut(&key)
                        && let Some(t) = tracks.iter_mut().find(|t| t.seqs.contains(&seq))
                    {
                        t.responses.push(event.monotonic_ns);
                    }
                    self.calls.answered(key, seq, event.monotonic_ns);
                    return;
                }
                let Some(clients) = self.view.service_clients.get(&fqn) else {
                    return;
                };
                let refs = Self::owned_refs(clients, self.client_owner.get(&key).copied());
                let Some((timeout_ms, client_ref)) =
                    Self::weakest(&refs, &self.view.cli_timeout_ms)
                else {
                    return;
                };
                if let Some(w) = self.view.cli_on_timeout.get(&client_ref) {
                    let (_, tracks) = self
                        .on_timeout
                        .entry(key)
                        .or_insert_with(|| (client_ref.clone(), Vec::new()));
                    match tracks
                        .iter_mut()
                        .rev()
                        .find(|t| t.takes_retry(w, event.monotonic_ns))
                    {
                        Some(t) => {
                            t.sends.push(event.monotonic_ns);
                            t.seqs.push(seq);
                        }
                        None => tracks.push(call_timeout::Track {
                            sends: vec![event.monotonic_ns],
                            seqs: vec![seq],
                            responses: Vec::new(),
                        }),
                    }
                    // A client that never times out keeps no unbounded list.
                    if tracks.len() > call_response::OPEN_CAP {
                        tracks.remove(0);
                    }
                }
                self.calls.send(
                    key,
                    seq,
                    call_response::OpenSend {
                        send_ns: event.monotonic_ns,
                        client_ref,
                        service: fqn,
                        timeout_ms,
                        timed_out: false,
                    },
                );
            }
            _ => {}
        }
    }

    /// Requests whose server's bound passed unanswered, and calls whose
    /// client's timeout passed, as of `now_ns`.
    fn tick_calls(&mut self, now_ns: u64) {
        self.tick_on_timeout(now_ns);
        for t in self.calls.overdue(now_ns) {
            self.calls
                .tally
                .entry(t.service.clone())
                .or_default()
                .unanswered += 1;
            self.emit_breach_episode(
                "max-response-runtime".to_string(),
                Severity::Error,
                t.service.clone(),
                format!(
                    "service '{}': server '{}' took a request and had not answered it when its \
                     max_response of {:.2} ms passed",
                    t.service, t.server_ref, t.bound_ms
                ),
                now_ns,
                t.take_ns + (t.bound_ms * 1e6) as u64,
            );
        }
        for s in self.calls.timed_out(now_ns) {
            // The degraded path the contract declares, charged by the
            // static walk: written as an observation, never counted and
            // never failing a strict run (play_launch #139).
            let bound = self.view.service_servers.get(&s.service).and_then(|refs| {
                refs.iter()
                    .filter_map(|r| self.view.srv_max_response_ms.get(r).copied())
                    .reduce(f64::max)
            });
            let verdict = self
                .calls
                .tally
                .get(&s.service)
                .copied()
                .unwrap_or_default()
                .describe(bound);
            let late = self
                .calls
                .late_takes
                .get(&s.client_ref)
                .copied()
                .unwrap_or(0);
            let late = if late > 0 {
                format!("; it took {late} response(s) after its timeout so far")
            } else {
                String::new()
            };
            self.note_violation(
                "call-timeout".to_string(),
                Severity::Warning,
                s.service.clone(),
                format!(
                    "client '{}' gave up on '{}' after {:.2} ms with no response, its stated \
                     timeout, so its on_timeout follows; {verdict}{late}",
                    s.client_ref, s.service, s.timeout_ms
                ),
                now_ns,
                Some(s.send_ns + (s.timeout_ms * 1e6) as u64),
            );
        }
    }

    /// `on-timeout-runtime` (K52): each call is judged by rlm's
    /// `call_timeout_verdict` as of `now_ns`. A violation is final when
    /// found; any other verdict once nothing more can change it (the call's
    /// horizon, or the end of the run). An unverified call is noted once
    /// per client, never passed.
    fn tick_on_timeout(&mut self, now_ns: u64) {
        if self.on_timeout.is_empty() {
            return;
        }
        let call_outputs = &self.call_outputs;
        // #187: a chain reaction is judged on its outputs within R.
        let evidence_of = |w: &call_timeout::OnTimeoutWatch| call_timeout::Evidence {
            outputs: w
                .outputs
                .iter()
                .filter_map(|t| call_outputs.get(t))
                .flatten()
                .copied()
                .collect(),
            route_ms: w.route_ms,
            // K52 (#346): the window a retry is due in.
            epsilon_ms: w.epsilon_ms,
            ..Default::default()
        };
        let all_read = self.all_read;
        let mut violated = Vec::new();
        let mut unverified = Vec::new();
        for (key, (client_ref, tracks)) in self.on_timeout.iter_mut() {
            let Some(w) = self.view.cli_on_timeout.get(client_ref.as_str()) else {
                continue;
            };
            let fqn = self
                .service_hash_to_fqn
                .get(&key.0)
                .cloned()
                .unwrap_or_default();
            let evidence = evidence_of(w);
            tracks.retain(|t| {
                let (verdict, breach) = t.judge(w, &evidence, now_ns);
                if verdict == ros_launch_manifest_check::conformance::Verdict::Violated {
                    violated.push((
                        client_ref.clone(),
                        fqn.clone(),
                        w.clone(),
                        t.clone(),
                        breach,
                    ));
                    return false;
                }
                let answered = t.responses.iter().any(|&r| {
                    t.sends
                        .iter()
                        .any(|&s| r > s && (r - s) as f64 <= w.timeout_ms * 1e6)
                });
                if !(all_read || answered || now_ns >= t.horizon_ns(w, &evidence)) {
                    return true;
                }
                if verdict == ros_launch_manifest_check::conformance::Verdict::Unverified {
                    unverified.push((client_ref.clone(), fqn.clone(), w.clone(), t.clone()));
                }
                false
            });
        }
        for (client_ref, fqn, w, t, breach) in violated {
            let what = if t.sends.len() > 1 {
                format!(
                    "sent attempt {} of {} outside its window after the previous attempt's \
                     timeout of {:.2} ms and backoff of {:.2} ms",
                    t.sends.len(),
                    w.attempts,
                    w.timeout_ms,
                    w.backoff_ms
                )
            } else if let (
                ros_launch_manifest_check::conformance::CallReaction::Chain(chain),
                Some(route_ms),
            ) = (&w.reaction, w.route_ms)
            {
                // ros-contract K52: no output of the chain within
                // [T_last, T_last + R], R the route the walk charged it.
                // #368: and when the next one came, so a late reaction reads
                // apart from outputs never seen.
                let outputs: Vec<u64> = w
                    .outputs
                    .iter()
                    .filter_map(|o| self.call_outputs.get(o))
                    .flatten()
                    .copied()
                    .collect();
                let next = match t.next_output_after_timeout_ms(&w, &outputs) {
                    Some(ms) => format!("its next output came {ms:.2} ms after the timeout"),
                    None => "no output came after the timeout".to_string(),
                };
                format!(
                    "timed out after {:.2} ms, and its on_timeout reaction '{chain}' published \
                     nothing on {} within {route_ms:.2} ms of the timeout (the route the \
                     static check charged it); {next}",
                    w.timeout_ms,
                    w.outputs.join(", ")
                )
            } else {
                format!(
                    "timed out after {:.2} ms and its on_timeout did not follow in time",
                    w.timeout_ms
                )
            };
            self.emit_breach_episode(
                "on-timeout-runtime".to_string(),
                Severity::Error,
                fqn.clone(),
                format!("service '{fqn}': client '{client_ref}' {what}"),
                now_ns,
                breach.unwrap_or(now_ns),
            );
        }
        for (client_ref, fqn, w, t) in unverified {
            let k = ("on-timeout-unverified".to_string(), client_ref.clone());
            if self.seen.insert(k, now_ns).is_none() {
                self.sink.note(Note::Warn(format!(
                    "[runtime] client '{client_ref}' on '{fqn}' states `on_timeout`, but {}: \
                     not judged (on-timeout-unverified)",
                    call_timeout::why_unverified(&w, &t)
                )));
            }
        }
    }

    fn observe_service(&mut self, event: &InterceptionEvent) {
        let key = (event.topic_hash, event.handle);
        self.observe_call(event);
        match event.kind {
            EventKind::ServiceServerInit => {
                self.server_owner.insert(key, event.cpu_ns);
            }
            EventKind::ServiceClientInit => {
                self.client_owner.insert(key, event.cpu_ns);
            }
            EventKind::ServiceRequestTaken => {
                let Some(fqn) = self.service_hash_to_fqn.get(&event.topic_hash).cloned() else {
                    return;
                };
                let Some(servers) = self.view.service_servers.get(&fqn) else {
                    return;
                };
                let owner = self.server_owner.get(&key).copied();
                let mine: Vec<&String> = servers
                    .iter()
                    .filter(|r| match (owner, r.rsplit_once('/')) {
                        (Some(o), Some((node, _))) => fnv1a(node.as_bytes()) == o,
                        _ => true,
                    })
                    .collect();
                let refs = if mine.is_empty() {
                    servers.iter().collect()
                } else {
                    mine
                };
                // A path triggered by the service starts a job at the take
                // (#186); a request carries no stamp, so the job is paired
                // with a publish in the same callback.
                if !self.path_latency.is_empty() {
                    self.path_latency.take(
                        refs.iter().copied(),
                        event.tid,
                        None,
                        event.monotonic_ns,
                    );
                }
                let bounds: Vec<u64> = refs
                    .iter()
                    .filter_map(|r| self.view.srv_arrival.get(*r)?.min_interarrival_ns)
                    .collect();
                if bounds.is_empty() || bounds.len() < refs.len() {
                    return;
                }
                let curve = timing::ArrivalCurve {
                    min_interarrival_ns: bounds.into_iter().min(),
                    ..Default::default()
                };
                let found = self
                    .server_arrivals
                    .entry(key)
                    .or_default()
                    .arrive(event.monotonic_ns, &curve);
                for v in found {
                    if let timing::ArrivalViolation::Interarrival { gap_ns, min_ns } = v {
                        self.emit_breach(
                            "arrival-curve-runtime".to_string(),
                            Severity::Error,
                            fqn.clone(),
                            format!(
                                "service '{fqn}': two requests taken {:.2} ms apart, under \
                                 the server's declared min_interarrival ({:.2} ms)",
                                gap_ns as f64 / 1e6,
                                min_ns as f64 / 1e6
                            ),
                            event.monotonic_ns,
                            Some(event.monotonic_ns),
                        );
                    }
                }
            }
            _ => {}
        }
    }

    /// `miss` over an event chain's activations (register K13, dynamic.md):
    /// each stamped publish on an input topic is an activation; it misses
    /// when no output carrying its stamp is published within
    /// `max_latency`. Counted from the chain's first matched output, since
    /// before that the chain may not carry stamps at all.
    fn observe_chain_miss(&mut self, topic_hash: u64, stamp: u64, ts: u64) {
        let Some(fqn) = self.topic_hash_to_fqn.get(&topic_hash).cloned() else {
            return;
        };
        let chains: Vec<(String, bool, bool, u64, drop::DropBound)> = self
            .view
            .scope_paths
            .iter()
            .filter(|sp| !sp.is_loop())
            .filter_map(|sp| {
                let bound = sp.miss?;
                let max_ns = (sp.max_latency_ms? * 1e6) as u64;
                Some((
                    sp.name.clone(),
                    sp.input_topics.iter().any(|t| t == &fqn),
                    sp.output_topics.iter().any(|t| t == &fqn),
                    max_ns,
                    bound,
                ))
            })
            .filter(|(_, i, o, _, _)| *i || *o)
            .collect();
        for (name, is_input, is_output, max_ns, bound) in chains {
            let mon = self.chain_miss.entry(name.clone()).or_default();
            if is_output {
                mon.output(stamp, ts);
            }
            if is_input {
                mon.activate(stamp, ts);
            }
            let found = mon.settle(ts, max_ns, &bound);
            self.emit_chain_misses(&name, found, ts);
        }
    }

    /// Activations whose deadline passed with no output (from `tick`).
    fn tick_chain_misses(&mut self, now_ns: u64) {
        let chains: Vec<(String, u64, drop::DropBound)> = self
            .view
            .scope_paths
            .iter()
            .filter(|sp| !sp.is_loop())
            .filter_map(|sp| Some((sp.name.clone(), (sp.max_latency_ms? * 1e6) as u64, sp.miss?)))
            .collect();
        for (name, max_ns, bound) in chains {
            let Some(mon) = self.chain_miss.get_mut(&name) else {
                continue;
            };
            let found = mon.settle(now_ns, max_ns, &bound);
            self.emit_chain_misses(&name, found, now_ns);
        }
    }

    fn emit_chain_misses(&mut self, chain: &str, found: Vec<(drop::DropViolation, u64)>, ts: u64) {
        for (v, breach) in found {
            let (rule, message) = match v {
                drop::DropViolation::Window { lost, max, window } => (
                    "miss-window-runtime",
                    format!(
                        "event chain '{chain}': {lost} of its last {window} activations missed \
                         max_latency, over the declared miss of {max} in {window}"
                    ),
                ),
                drop::DropViolation::Consecutive { run, max } => (
                    "miss-consecutive-runtime",
                    format!(
                        "event chain '{chain}': {run} consecutive activations missed \
                         max_latency, over the declared miss.max_consecutive of {max}"
                    ),
                ),
            };
            self.emit_breach(
                rule.to_string(),
                Severity::Error,
                chain.to_string(),
                message,
                ts.max(breach),
                Some(breach),
            );
        }
    }

    /// `consistency-runtime` — runtime msg-type hash from introspection
    /// vs declared `type:` in the manifest.
    fn check_consistency(&mut self, topic_hash: u64, runtime_type_hash: u64, ts: u64) {
        let Some(fqn) = self.topic_hash_to_fqn.get(&topic_hash).cloned() else {
            return;
        };
        // External topics don't carry a declared type — skip to avoid false
        // positives.
        let declared_type = self
            .view
            .topics
            .get(&fqn)
            .map(|topic| topic.msg_type.clone());
        let Some(declared) = declared_type else {
            return;
        };
        // A topic the model derived from a launch file's remaps (phase 76)
        // carries no type: nothing was declared, so there is nothing to
        // disagree with. Hashing the empty string reported every such topic
        // as a mismatch (#0079: 100 errors on Autoware).
        if declared.is_empty() || declared.starts_with("TODO/") {
            return;
        }
        let declared_hash = fnv1a(declared.as_bytes());
        if declared_hash == runtime_type_hash {
            return;
        }
        let message = format!(
            "topic '{fqn}' runtime msg type (hash {:#x}) disagrees with declared '{declared}' \
             (hash {:#x})",
            runtime_type_hash, declared_hash
        );
        self.emit_breach(
            "consistency-runtime".to_string(),
            Severity::Error,
            fqn,
            message,
            ts,
            Some(ts),
        );
    }

    /// Issue #0032: strict mode acts on the engine's own severity
    /// vocabulary. Only a violation at or above the threshold (default
    /// `Error`) ends the run; the rest are logged and written to
    /// `runtime_violations.jsonl` like any other violation. The first one
    /// that trips is remembered by name for the exit message.
    fn trip_strict(&self, rule_id: &str, fqn: &str, severity: Severity) {
        if severity.at_least(Severity::Error) && self.first_error.get().is_none() {
            let _ = self.first_error.set(format!("{rule_id} on {fqn}"));
        }
        if matches!(self.mode, EnforceMode::Strict) && severity.at_least(self.strict_threshold) {
            let _ = self
                .first_strict_violation
                .set(format!("{rule_id} on {fqn}"));
            self.strict_violated.store(true, Ordering::Release);
        }
    }

    /// Emit a violation. Idempotent — duplicate `(rule_id, fqn)` pairs
    /// are silently suppressed after the first occurrence.
    fn emit(
        &mut self,
        rule_id: String,
        severity: Severity,
        fqn: String,
        message: String,
        judged_ns: u64,
    ) {
        self.emit_breach(rule_id, severity, fqn, message, judged_ns, None);
    }

    /// [`Self::emit`] with the breach instant, where the monitor knows it.
    fn emit_breach(
        &mut self,
        rule_id: String,
        severity: Severity,
        fqn: String,
        message: String,
        judged_ns: u64,
        breach_ns: Option<u64>,
    ) {
        let key = fqn.clone();
        self.emit_breach_keyed(rule_id, severity, fqn, key, message, judged_ns, breach_ns);
    }

    /// [`Self::emit_breach`], deduplicated by `(rule_id, key)` rather than
    /// by the topic alone, so two subscribers of one topic are each judged.
    #[allow(clippy::too_many_arguments)]
    fn emit_breach_keyed(
        &mut self,
        rule_id: String,
        severity: Severity,
        fqn: String,
        key: String,
        message: String,
        judged_ns: u64,
        breach_ns: Option<u64>,
    ) {
        let key = (rule_id.clone(), key);
        if self.seen.contains_key(&key) {
            return;
        }
        self.seen.insert(key, judged_ns);
        self.emit_breach_now(rule_id, severity, fqn, message, judged_ns, breach_ns);
    }

    /// One outage episode (play_launch #112): not deduplicated, since
    /// the monitor reports each episode once.
    fn emit_breach_episode(
        &mut self,
        rule_id: String,
        severity: Severity,
        fqn: String,
        message: String,
        judged_ns: u64,
        breach_ns: u64,
    ) {
        self.emit_breach_now(rule_id, severity, fqn, message, judged_ns, Some(breach_ns));
    }

    fn emit_breach_now(
        &mut self,
        rule_id: String,
        severity: Severity,
        fqn: String,
        message: String,
        judged_ns: u64,
        breach_ns: Option<u64>,
    ) {
        self.violation_count += 1;
        self.trip_strict(&rule_id, &fqn, severity);
        self.note_violation(rule_id, severity, fqn, message, judged_ns, breach_ns);
    }

    /// Write a violation, with its detection delay when a monitor sweep
    /// judged it (#148).
    fn report(&mut self, mut v: RuntimeViolation) {
        debug_assert!(
            detection::delay(&v.rule_id).is_some() || detection::is_note(&v.rule_id),
            "rule `{}` has no detection delay in runtime_enforcement::detection::ROWS (#32)",
            v.rule_id
        );
        if let Some(d) = self.detection {
            let (delay_ms, bounded) = d.of(v.reported_ns);
            v.detection_delay_ms = Some(delay_ms);
            v.detection_bounded = Some(bounded);
        }
        self.sink.note(Note::Violation(v));
    }

    /// The monitor thread's sweep, before it calls [`Self::observe`] and
    /// [`Self::tick`] (#148).
    pub fn set_sweep(&mut self, d: SweepDetection) {
        self.detection = Some(d);
    }

    /// Write a violation without counting it: a summary of findings each
    /// already counted (play_launch #119).
    fn note_violation(
        &mut self,
        rule_id: String,
        severity: Severity,
        fqn: String,
        message: String,
        judged_ns: u64,
        breach_ns: Option<u64>,
    ) {
        let v = RuntimeViolation {
            rule_id,
            severity,
            fqn,
            message,
            breach_ns,
            judged_ns,
            reported_ns: monotonic_now_ns(),
            timestamp_ns: judged_ns,
            observed_at: None,
            detection_delay_ms: None,
            detection_bounded: None,
        };
        self.report(v);
    }

    /// Emit a DDS-event violation. Unlike [`emit`], these are NOT
    /// deduplicated by `(rule_id, fqn)` — each fire of `total_count_change`
    /// represents new occurrences inside the DDS implementation, so we
    /// want one violation per emission.
    fn emit_repeatable(
        &mut self,
        rule_id: String,
        severity: Severity,
        fqn: String,
        message: String,
        timestamp_ns: u64,
    ) {
        self.emit_repeatable_at(rule_id, severity, fqn, message, timestamp_ns, None);
    }

    /// [`Self::emit_repeatable`] with the place the event was observed, for a
    /// reaction seen at a take rather than a publish (phase 83 F2).
    fn emit_repeatable_at(
        &mut self,
        rule_id: String,
        severity: Severity,
        fqn: String,
        message: String,
        timestamp_ns: u64,
        observed_at: Option<&'static str>,
    ) {
        self.violation_count += 1;
        self.trip_strict(&rule_id, &fqn, severity);
        let v = RuntimeViolation {
            rule_id,
            severity,
            fqn,
            message,
            breach_ns: None,
            judged_ns: timestamp_ns,
            reported_ns: monotonic_now_ns(),
            timestamp_ns,
            observed_at,
            detection_delay_ms: None,
            detection_bounded: None,
        };
        self.report(v);
    }

    // -----------------------------------------------------------------------
    // Phase 73 — live fault detection and reaction
    // -----------------------------------------------------------------------

    /// Feed a hazard's guards and sinks from the event stream.
    ///
    /// A guard publish records cadence and provenance; a DDS liveliness or
    /// deadline event on a guard is a detection by the middleware
    /// (`mechanism: qos`); a sink publish during a fault that carries no
    /// guard provenance is the reaction. Silence itself is judged in
    /// [`RuleEngine::tick`], because a dead topic never produces an event.
    fn observe_hazards(&mut self, event: &InterceptionEvent) {
        if self.view.hazards.is_empty() {
            return;
        }
        let Some(fqn) = self.topic_hash_to_fqn.get(&event.topic_hash).cloned() else {
            return;
        };
        let stamp = (event.stamp_sec != 0 || event.stamp_nanosec != 0)
            .then(|| pack_stamp(event.stamp_sec, event.stamp_nanosec));
        let mut pending: Vec<Pending> = Vec::new();
        for (i, watch) in self.view.hazards.iter().enumerate() {
            let rt = &mut self.hazards[i];
            let is_guard = watch.guards.contains(&fqn);
            let is_sink = watch.sinks.contains(&fqn);
            match event.kind {
                EventKind::Publish if is_guard => {
                    if let Some(prev) = rt.last_pub.get(&fqn) {
                        let gaps = rt.gaps.entry(fqn.clone()).or_default();
                        gaps.push_back(event.monotonic_ns.saturating_sub(*prev));
                        if gaps.len() > 32 {
                            gaps.pop_front();
                        }
                    }
                    rt.last_pub.insert(fqn.clone(), event.monotonic_ns);
                    // Phase 102 M2: a stamp equal to, or earlier than, this
                    // publisher's previous one, where the hazard asks.
                    if let Some(k) = stamp
                        && let Some(classes) = self.view.hazard_classes.get(&watch.key)
                    {
                        use ros_launch_manifest_model::FaultKind as F;
                        let prev = rt.last_stamp.insert((fqn.clone(), event.handle), k);
                        let class = match prev {
                            Some(p) if p == k && classes.contains(&F::Repetition) => {
                                Some("repetition")
                            }
                            Some(p) if p > k && classes.contains(&F::Resequencing) => {
                                Some("resequencing")
                            }
                            _ => None,
                        };
                        if let Some(class) = class
                            && rt.class_reported.insert((fqn.clone(), event.handle, class))
                        {
                            pending.push((
                                "hazard-detected".to_string(),
                                Severity::Error,
                                watch.key.clone(),
                                format!(
                                    "hazard '{}': '{fqn}' carried a {class} -- a stamp {} the \
                                     same publisher's previous one",
                                    watch.key,
                                    if class == "repetition" {
                                        "equal to"
                                    } else {
                                        "earlier than"
                                    }
                                ),
                                None,
                            ));
                        }
                    }
                    if let Some(k) = stamp {
                        let st = rt.stamps.entry(fqn.clone()).or_default();
                        st.push_back(k);
                        if st.len() > 512 {
                            st.pop_front();
                        }
                    }
                    if let Some((g, fault_ns)) = &rt.fault
                        && *g == fqn
                    {
                        pending.push((
                            "hazard-recovered".to_string(),
                            Severity::Warning,
                            watch.key.clone(),
                            {
                                // Phase 102 M2: the recovery the run took, against
                                // the FTTI the static credit judged it by.
                                let after =
                                    event.monotonic_ns.saturating_sub(*fault_ns) as f64 / 1e6;
                                let verdict = match watch.ftti_ms {
                                    Some(f) if after <= f => format!(", inside the FTTI {f:.2}ms"),
                                    Some(f) => format!(", past the FTTI {f:.2}ms"),
                                    None => String::new(),
                                };
                                format!(
                                    "hazard '{}': '{fqn}' resumed publishing {after:.2}ms after it \
                                     went silent{verdict}",
                                    watch.key,
                                )
                            },
                            None,
                        ));
                        rt.fault = None;
                        rt.detected_ns = None;
                        rt.reacted = false;
                        rt.levels_judged.clear();
                        rt.reaction_ns = None;
                        rt.within_judged = false;
                    }
                }
                EventKind::Publish if is_sink => {
                    rt.sink_host_pub.insert(fqn.clone());
                    rt.sink_pubs
                        .push_back((event.monotonic_ns, stamp, fqn.clone()));
                    if rt.sink_pubs.len() > 256 {
                        rt.sink_pubs.pop_front();
                    }
                    // rlm v0.3.18 (#6): each level's own deadline.
                    pending.extend(levels_within_of(
                        rt,
                        watch,
                        self.view.level_deadlines.get(&watch.key),
                    ));
                    if rt.fault.is_some()
                        && !rt.reacted
                        && let Some(p) = reaction_of(rt, watch)
                    {
                        pending.push(p);
                    }
                }
                // Phase 83 F2: a sink published off-host is seen first where a
                // host process takes it.
                EventKind::Take if is_sink => {
                    rt.sink_takes
                        .push_back((event.monotonic_ns, stamp, fqn.clone()));
                    if rt.sink_takes.len() > 256 {
                        rt.sink_takes.pop_front();
                    }
                    if rt.fault.is_some()
                        && !rt.reacted
                        && let Some(p) = reaction_of(rt, watch)
                    {
                        pending.push(p);
                    }
                }
                EventKind::LivelinessChanged
                | EventKind::LivelinessLost
                | EventKind::RequestedDeadlineMissed
                    if is_guard && rt.fault.is_none() =>
                {
                    // The middleware detected it before the observer's own
                    // silence threshold did: `mechanism: qos`.
                    let not_alive =
                        event.kind != EventKind::LivelinessChanged || (event._pad[1] as i8) > 0;
                    if !not_alive {
                        continue;
                    }
                    let fault_ns = rt.last_pub.get(&fqn).copied().unwrap_or(event.monotonic_ns);
                    rt.fault = Some((fqn.clone(), fault_ns));
                    rt.detected_ns = Some(event.monotonic_ns);
                    pending.push((
                        "hazard-detected".to_string(),
                        Severity::Error,
                        watch.key.clone(),
                        format!(
                            "hazard '{}': '{fqn}' reported {:?} by DDS {:.2}ms after its last \
                             publish (mechanism: qos)",
                            watch.key,
                            event.kind,
                            event.monotonic_ns.saturating_sub(fault_ns) as f64 / 1e6
                        ),
                        None,
                    ));
                    if let Some(p) = reaction_of(rt, watch) {
                        pending.push(p);
                    }
                }
                EventKind::Publish if watch.via_diagnostics && fqn == "/diagnostics" => {
                    if let Some((_, fault_ns)) = rt.fault
                        && rt.detected_ns.is_none()
                        && event.monotonic_ns > fault_ns
                    {
                        rt.detected_ns = Some(event.monotonic_ns);
                    }
                }
                _ => {}
            }
        }
        for (rule, sev, key, msg, at) in pending {
            self.emit_repeatable_at(rule, sev, key, msg, event.monotonic_ns, at);
        }
        self.recheck_modes(event.monotonic_ns);
    }

    /// Phase 75 — derive mode availability from the guards that are silent.
    ///
    /// A function is lost when its group is (every member for `all_of`, any
    /// member otherwise); a mode is lost when a function it requires is. The
    /// ladder is walked in order and the first still-available rung is what
    /// the system falls to — the selection `mrm_handler` makes at runtime,
    /// reported here against the contract that predicted it.
    ///
    /// Reported once per transition: a 50 Hz guard would otherwise emit the
    /// same line fifty times a second.
    fn recheck_modes(&mut self, ts: u64) {
        if self.view.modes.is_empty() {
            return;
        }
        // Which guarded topics are silent, from the hazards' own state — the
        // observer already tracks exactly this, per guard.
        let silent: std::collections::HashSet<String> = self
            .hazards
            .iter()
            .filter_map(|rt| rt.fault.as_ref().map(|(g, _)| g.clone()))
            .collect();
        if silent == self.silent_topics && self.levels.value_lost == self.value_lost_seen {
            return;
        }
        self.silent_topics = silent;
        self.value_lost_seen = self.levels.value_lost.clone();
        let value_lost = self.value_lost_seen.clone();

        // A function is lost by silence (any member; for a redundant group,
        // when fewer than `m` members still publish) or, for a value
        // function, by value (phase 102 M2).
        let lost = |w: &crate::runtime_enforcement::view::ModeWatch,
                    silent: &std::collections::HashSet<String>| {
            w.requires.iter().any(|r| {
                let by_value = r.value_fn.as_ref().is_some_and(|k| value_lost.contains(k));
                let by_silence = if r.all_of {
                    let held = r.members.iter().filter(|t| !silent.contains(*t)).count();
                    held < r.m.unwrap_or(1) as usize
                } else {
                    r.members.iter().any(|t| silent.contains(t))
                };
                by_value || by_silence
            })
        };
        // rlm v0.3.18 (#4): a level that `requires_lost` is selectable only
        // while one of those functions is lost.
        let fn_lost = |r: &crate::runtime_enforcement::view::RequiredFn,
                       silent: &std::collections::HashSet<String>| {
            let by_value = r.value_fn.as_ref().is_some_and(|k| value_lost.contains(k));
            let by_silence = if r.all_of {
                let held = r.members.iter().filter(|t| !silent.contains(*t)).count();
                held < r.m.unwrap_or(1) as usize
            } else {
                r.members.iter().any(|t| silent.contains(t))
            };
            by_value || by_silence
        };
        let selectable = |m: &crate::runtime_enforcement::view::ModeWatch,
                          silent: &std::collections::HashSet<String>| {
            !lost(m, silent)
                && (m.requires_lost.is_empty()
                    || m.requires_lost.iter().any(|r| fn_lost(r, silent)))
        };
        let mut pending: Vec<(Severity, String, String, bool)> = Vec::new();
        // rlm v0.3.18 (#5): an active level whose exit function holds
        // re-enters the level above it that the exit names.
        let mut reentries: Vec<(String, String)> = Vec::new();
        for w in &self.view.modes {
            if let Some(x) = &w.exit
                && self.levels.active.contains_key(&w.key)
                && !fn_lost(&x.holds, &self.silent_topics)
            {
                reentries.push((w.key.clone(), x.to.clone()));
            }
        }
        for (from, to) in reentries {
            self.levels.leave(&from);
            self.levels.enter(&to, ts);
            self.emit_repeatable(
                "mode-availability".to_string(),
                Severity::Warning,
                from.clone(),
                format!("mode '{from}': its exit holds -- re-entering '{to}'"),
                ts,
            );
        }
        for w in &self.view.modes {
            let is_lost = lost(w, &self.silent_topics);
            if is_lost == self.modes_lost.contains(&w.key) {
                continue;
            }
            if is_lost {
                let rung = w.fallback.iter().find(|name| {
                    self.view
                        .modes
                        .iter()
                        .find(|m| &m.key == *name)
                        .is_some_and(|m| selectable(m, &self.silent_topics))
                });
                if let Some(r) = rung {
                    self.levels.enter(r, ts);
                }
                let (sev, to) = match rung {
                    Some(r) => (Severity::Warning, format!("falling to '{r}'")),
                    None if w.fallback.is_empty() => (
                        Severity::Warning,
                        "no fallback sequence declared".to_string(),
                    ),
                    None => (
                        Severity::Error,
                        format!(
                            "NO degradation level of [{}] is available either — the fallback sequence has no \
                                 minimal risk condition left",
                            w.fallback.join(", ")
                        ),
                    ),
                };
                pending.push((
                    sev,
                    w.key.clone(),
                    format!("mode '{}': LOST — {to}", w.key),
                    true,
                ));
            } else {
                // The mode is back: every level it had fallen to is left.
                for l in &w.fallback {
                    self.levels.leave(l);
                }
                pending.push((
                    Severity::Warning,
                    w.key.clone(),
                    format!("mode '{}': available again", w.key),
                    false,
                ));
            }
        }
        for (sev, key, msg, now_lost) in pending {
            self.emit_repeatable("mode-availability".to_string(), sev, key.clone(), msg, ts);
            if now_lost {
                self.modes_lost.insert(key);
            } else {
                self.modes_lost.remove(&key);
            }
        }
    }

    /// Phase 102 M2: a publisher created on a topic the contract constrains.
    /// On a commanded topic any node but its arbiter (the topic's one
    /// declared publisher) is `arbiter-bypass`; on a hazard's monitored
    /// topic whose `on:` names `insertion`, a node the contract does not
    /// name is that fault. A commanded topic reports the bypass only, once.
    fn judge_publisher(&mut self, topic: &str, owner: u64, now: u64) {
        let declared: HashSet<u64> = self
            .view
            .topics
            .get(topic)
            .map(|t| {
                t.publishers
                    .iter()
                    .filter_map(|ep| ep.rsplit_once('/').map(|(n, _)| fnv1a(n.as_bytes())))
                    .collect()
            })
            .unwrap_or_default();
        if declared.contains(&owner) {
            return;
        }
        let commanded = self
            .view
            .modes
            .iter()
            .any(|m| m.commands.contains_key(topic));
        let inserted_into: Vec<String> =
            self.view
                .hazards
                .iter()
                .filter(|h| h.guards.iter().any(|g| g == topic))
                .filter(|h| {
                    self.view.hazard_classes.get(&h.key).is_some_and(|c| {
                        c.contains(&ros_launch_manifest_model::FaultKind::Insertion)
                    })
                })
                .map(|h| h.key.clone())
                .collect();
        if (!commanded && inserted_into.is_empty())
            || !self.publisher_reported.insert((topic.to_string(), owner))
        {
            return;
        }
        let node = self
            .node_names
            .get(&owner)
            .cloned()
            .unwrap_or_else(|| format!("a node (hash {owner:016x})"));
        let arbiter = self
            .view
            .topics
            .get(topic)
            .map(|t| t.publishers.join(", "))
            .unwrap_or_default();
        if commanded {
            self.emit_repeatable(
                "arbiter-bypass".into(),
                Severity::Error,
                topic.to_string(),
                format!(
                    "{node} created a publisher on '{topic}', a commanded topic whose arbiter is \
                     {arbiter}: a command can now reach it around the level's reaction"
                ),
                now,
            );
            return;
        }
        for key in inserted_into {
            self.emit_repeatable(
                "hazard-detected".into(),
                Severity::Error,
                key.clone(),
                format!(
                    "hazard '{key}': {node} created a publisher on the monitored '{topic}', which \
                     the contract does not name (insertion; declared: {arbiter})"
                ),
                now,
            );
        }
    }

    /// Phase 102 M2: one declared field of a published message. It updates
    /// the value functions that read it, and is judged against the
    /// `commands` of every active level past its derived bound.
    fn observe_field(&mut self, event: &InterceptionEvent) {
        let Some((topic, path)) = self.view.fields.get(event._pad[0] as usize).cloned() else {
            return;
        };
        let (kind, bits, now) = (event._pad[1], event.cpu_ns, event.monotonic_ns);

        let mut changed = false;
        for (key, vf) in &self.view.value_fns {
            if vf.when.field != path || !vf.topics.contains(&topic) {
                continue;
            }
            match levels::eval(&vf.when, kind, bits) {
                Some(true) => changed |= self.levels.value_lost.insert(key.clone()),
                Some(false) => changed |= self.levels.value_lost.remove(key),
                None => {}
            }
        }
        if changed {
            self.recheck_modes(now);
        }

        let mut pending: Vec<(Severity, String, String, String)> = Vec::new();
        for m in &self.view.modes {
            let Some(&entered) = self.levels.active.get(&m.key) else {
                continue;
            };
            let Some(preds) = m.commands.get(&topic) else {
                continue;
            };
            let Some(bound_ms) = m.bound_ms else {
                if self
                    .levels
                    .reported
                    .insert((m.key.clone(), "unjudged".into()))
                {
                    pending.push((
                        Severity::Warning,
                        "safe-state-unjudged".into(),
                        m.key.clone(),
                        format!(
                            "level '{}' commands '{topic}', but no hazard's reaction route reaches \
                             it, so when its commands must hold is unknown -- NOT judged",
                            m.key
                        ),
                    ));
                }
                continue;
            };
            let start = entered + (bound_ms * 1e6) as u64;
            if now < start {
                continue;
            }
            for pred in preds.iter().filter(|p| p.field == path) {
                if levels::eval(pred, kind, bits) != Some(false) {
                    continue;
                }
                if !self
                    .levels
                    .reported
                    .insert((m.key.clone(), format!("{topic}.{path}")))
                {
                    continue;
                }
                pending.push((
                    Severity::Error,
                    "safe-state-violated".into(),
                    m.key.clone(),
                    format!(
                        "level '{}' commands {topic} {path} {} {}, and a message carried {} \
                         {:.2}ms after the level's derived bound ({bound_ms:.2}ms after it was \
                         entered)",
                        m.key,
                        op_symbol(pred.op),
                        predicate_constant(&pred.value),
                        levels::show(kind, bits),
                        now.saturating_sub(start) as f64 / 1e6,
                    ),
                ));
            }
        }
        for (sev, rule, key, msg) in pending {
            self.emit_repeatable(rule, sev, key, msg, now);
        }
    }

    /// Phase 102 M2: a commanded topic gone silent while its level holds,
    /// and its consumer states nothing it does on silence.
    fn tick_levels(&mut self, now: u64) {
        // `dwell` is static-only on Linux (register K29): no topic carries
        // the system's mode, and this observer infers a level from
        // availability, so it can see neither entering nor leaving one.
        let mut pending: Vec<(Severity, String, String)> = Vec::new();
        for m in &self.view.modes {
            let Some(&entered) = self.levels.active.get(&m.key) else {
                continue;
            };
            let Some(bound_ms) = m.bound_ms else {
                continue;
            };
            let start = entered + (bound_ms * 1e6) as u64;
            if now < start {
                continue;
            }
            for topic in m.commands.keys() {
                if self.view.silence_handled.contains(topic) || self.not_in_run(topic) {
                    continue;
                }
                let last = self
                    .levels
                    .last_pub
                    .get(topic)
                    .copied()
                    .unwrap_or(0)
                    .max(start);
                let quiet = now.saturating_sub(last);
                // Register K27: an external consumer's `on_silence.after`
                // is the silence it tolerates before it is in its safe
                // state by itself; without one, ten median gaps.
                let after_ms = self.view.silence_after_ms.get(topic).copied();
                let bound_ns = after_ms
                    .map(|ms| (ms * 1e6) as u64)
                    .unwrap_or_else(|| self.levels.silence_ns(topic));
                if quiet <= bound_ns {
                    continue;
                }
                if !self
                    .levels
                    .reported
                    .insert((m.key.clone(), format!("silent:{topic}")))
                {
                    continue;
                }
                pending.push(match after_ms {
                    Some(after) => (
                        Severity::Warning,
                        m.key.clone(),
                        format!(
                            "level '{}' commands {topic}, which has been silent {:.2}ms while \
                             the level holds, past its external consumer's on_silence.after \
                             ({after:.2}ms): the consumer is in its own safe state, not the \
                             level's commanded one",
                            m.key,
                            quiet as f64 / 1e6
                        ),
                    ),
                    None => (
                        Severity::Error,
                        m.key.clone(),
                        format!(
                            "level '{}' commands {topic}, which has been silent {:.2}ms while \
                             the level holds, and its consumer states nothing it does on \
                             silence (a subscriber's `max_age` + `fault_reaction`, or \
                             `external: {{ side: sub, on_silence }}`)",
                            m.key,
                            quiet as f64 / 1e6
                        ),
                    ),
                });
            }
        }
        for (sev, key, msg) in pending {
            self.emit_repeatable("final-element-silent".into(), sev, key, msg, now);
        }
    }

    /// Judge silence. A dead guard produces no event, so this runs on the
    /// consumer's poll tick with the current `CLOCK_MONOTONIC` time. The
    /// threshold is the fastest declared detector among the guard's reacting
    /// subscribers (`max_age` today), else ten of the topic's own median
    /// inter-publish gaps and at least 50ms — the same rule `measure` uses
    /// after the fact.
    /// The run has ended at `end_ns` and every event has been observed:
    /// judge what the trace up to the end decides (#81). Silence up to the
    /// end is judged as on any tick; a take whose publish was never read
    /// counts as on time, and a lossless publish settles as soon as its
    /// subscribers' `max_latency` has passed, since no event can still be
    /// on its way. What the end does not decide (a bound that runs past it)
    /// is not judged. The monitor thread calls it after its last drain; it
    /// used to stop with no judgement at all, so silence at the end of a
    /// run, the last second of lossless publishes and pending chain
    /// activations were never judged.
    pub fn finish(&mut self, end_ns: u64) {
        self.all_read = true;
        self.tick(end_ns);
    }

    /// Whether [`Self::finish`] has run.
    #[cfg(test)]
    pub fn finished(&self) -> bool {
        self.all_read
    }

    pub fn tick(&mut self, now_ns: u64) {
        if matches!(self.mode, EnforceMode::Off) {
            return;
        }
        self.read_to_ns = self.read_to_ns.max(now_ns);
        self.expire_unbound(now_ns);
        self.renew_absent();
        self.tick_levels(now_ns);
        self.tick_rate_gaps(now_ns);
        self.tick_sub_rate_gaps(now_ns);
        self.tick_chain_misses(now_ns);
        self.tick_chain_deadlines(now_ns);
        self.tick_chain_outage(now_ns);
        // A subscriber that stopped taking still owes the settle and its
        // outage: without a take nothing else would call them.
        self.tick_outages(now_ns);
        self.tick_transport(now_ns);
        self.tick_late(now_ns);
        self.tick_publish_age(now_ns);
        self.tick_calls(now_ns);
        self.tick_path_latency(now_ns);
        let topics: Vec<u64> = self.state.keys().copied().collect();
        for topic_hash in topics {
            self.check_lossless(topic_hash, now_ns);
        }
        if self.view.hazards.is_empty() {
            return;
        }
        let mut pending: Vec<Pending> = Vec::new();
        for (i, watch) in self.view.hazards.iter().enumerate() {
            pending.extend(within_of(&mut self.hazards[i], watch, now_ns));
        }
        let mut unverified: Vec<(String, String)> = Vec::new();
        for (i, watch) in self.view.hazards.iter().enumerate() {
            let rt = &mut self.hazards[i];
            if rt.fault.is_some() {
                continue;
            }
            for guard in &watch.guards {
                if self.absent_now.contains(guard) {
                    // Switched off on purpose: forget its cadence, so it is
                    // judged afresh when it comes back.
                    rt.last_pub.remove(guard);
                    rt.gaps.remove(guard);
                    continue;
                }
                let Some(&last) = rt.last_pub.get(guard) else {
                    continue;
                };
                let gaps = rt.gaps.get(guard);
                if gaps.is_none_or(|g| g.len() < 4) {
                    continue; // not enough cadence to judge silence against
                }
                // Register K28: silence is judged only against a stated
                // detector (a reacting subscriber's max_age or a lease). With
                // none, the detection is unverified, said once; no constant
                // stands in for the missing fact.
                let Some(ms) = watch.silence_ms else {
                    unverified.push((watch.key.clone(), guard.clone()));
                    continue;
                };
                let threshold_ns = (ms * 1e6) as u64;
                if now_ns.saturating_sub(last) > threshold_ns {
                    rt.fault = Some((guard.clone(), last));
                    rt.detected_ns = Some(now_ns);
                    pending.push((
                        "hazard-detected".to_string(),
                        Severity::Error,
                        watch.key.clone(),
                        format!(
                            "hazard '{}': '{guard}' silent for {:.2}ms (threshold {:.2}ms, {}) — the \
                             fault the hazard guards against is in progress",
                            watch.key,
                            now_ns.saturating_sub(last) as f64 / 1e6,
                            threshold_ns as f64 / 1e6,
"the declared lease / max_age"
                        ),
                        None,
                    ));
                    // The node's own watchdog is usually faster than this
                    // threshold, so the reaction may already have happened.
                    if let Some(p) = reaction_of(rt, watch) {
                        pending.push(p);
                    }
                    pending.extend(levels_within_of(
                        rt,
                        watch,
                        self.view.level_deadlines.get(&watch.key),
                    ));
                    break;
                }
            }
        }
        for (key, guard) in unverified {
            if self
                .seen
                .insert(
                    ("detection-unverified".to_string(), format!("{key} {guard}")),
                    now_ns,
                )
                .is_none()
            {
                self.sink.note(Note::Warn(format!(
                    "[runtime] hazard '{key}': no reacting subscriber of '{guard}' states a \
                     max_age or a lease_duration, so its silence has no detection bound: \
                     detection by silence is unverified at run time (detection-unverified)"
                )));
            }
        }
        for (rule, sev, key, msg, at) in pending {
            self.emit_repeatable_at(rule, sev, key, msg, now_ns, at);
        }
        self.recheck_modes(now_ns);
    }

    /// Resolve `topic_hash` → FQN string. Falls back to `(unknown hash 0x…)`
    /// when the manifest tree didn't declare the topic.
    fn resolve_fqn(&self, topic_hash: u64) -> String {
        self.topic_hash_to_fqn
            .get(&topic_hash)
            .cloned()
            .unwrap_or_else(|| format!("(unknown hash {:#x})", topic_hash))
    }

    /// Map `rmw_qos_policy_kind_t` bitmask to a short policy name for
    /// the `qos-match-runtime` message body.
    fn policy_kind_name(kind: i32) -> &'static str {
        match kind {
            x if x == (1 << 0) => "INVALID",
            x if x == (1 << 1) => "DURABILITY",
            x if x == (1 << 2) => "DEADLINE",
            x if x == (1 << 3) => "LIVELINESS",
            x if x == (1 << 4) => "RELIABILITY",
            x if x == (1 << 5) => "HISTORY",
            x if x == (1 << 6) => "LIFESPAN",
            x if x == (1 << 7) => "DEPTH",
            x if x == (1 << 8) => "LIVELINESS_LEASE_DURATION",
            x if x == (1 << 9) => "AVOID_ROS_NAMESPACE_CONVENTIONS",
            _ => "UNKNOWN",
        }
    }

    fn emit_dds_qos_incompatible(&mut self, event: &InterceptionEvent) {
        // Only emit when there's actually a delta — DDS may surface
        // status reads with `total_count_change == 0` (rare but
        // possible after reading the same status twice).
        if event.stamp_nanosec == 0 {
            return;
        }
        let fqn = self.resolve_fqn(event.topic_hash);
        let kind_bytes = [event._pad[0], event._pad[1]];
        let policy_kind = i16::from_le_bytes(kind_bytes) as i32;
        let side = if matches!(event.kind, EventKind::OfferedQosIncompatible) {
            "offered"
        } else {
            "requested"
        };
        let msg = format!(
            "DDS reported incompatible QoS on {fqn} ({side} side): {} new mismatch(es) on policy {} (total {})",
            event.stamp_nanosec,
            Self::policy_kind_name(policy_kind),
            event.stamp_sec,
        );
        self.emit_repeatable(
            "qos-match-runtime".to_string(),
            Severity::Error,
            fqn,
            msg,
            event.monotonic_ns,
        );
    }

    fn emit_dds_deadline_missed(&mut self, event: &InterceptionEvent) {
        if event.stamp_nanosec == 0 {
            return;
        }
        let fqn = self.resolve_fqn(event.topic_hash);
        let side = if matches!(event.kind, EventKind::OfferedDeadlineMissed) {
            "publisher"
        } else {
            "subscription"
        };
        let msg = format!(
            "DDS deadline missed on {fqn} ({side} side): {} new miss(es), total {}",
            event.stamp_nanosec, event.stamp_sec,
        );
        self.emit_repeatable(
            "deadline-runtime".to_string(),
            Severity::Warning,
            fqn,
            msg,
            event.monotonic_ns,
        );
    }

    fn emit_dds_liveliness(&mut self, event: &InterceptionEvent) {
        let fqn = self.resolve_fqn(event.topic_hash);
        match event.kind {
            EventKind::LivelinessLost => {
                if event.stamp_nanosec == 0 {
                    return;
                }
                let msg = format!(
                    "DDS liveliness lost on {fqn} (publisher): {} new loss(es), total {}",
                    event.stamp_nanosec, event.stamp_sec,
                );
                self.emit_repeatable(
                    "liveliness-runtime".to_string(),
                    Severity::Error,
                    fqn,
                    msg,
                    event.monotonic_ns,
                );
            }
            EventKind::LivelinessChanged => {
                // Only emit on transitions to or from not-alive.
                let alive_change = event._pad[0] as i8 as i32;
                let not_alive_change = event._pad[1] as i8 as i32;
                if not_alive_change == 0 && alive_change == 0 {
                    return;
                }
                let alive = event.stamp_sec;
                let not_alive = event.stamp_nanosec as i32;
                let msg = format!(
                    "DDS liveliness changed on {fqn} (subscription): alive={} (Δ{}) not_alive={} (Δ{})",
                    alive, alive_change, not_alive, not_alive_change,
                );
                // Only flag as a violation when publishers transitioned
                // into the not-alive state. Pure recoveries (alive++,
                // not_alive--) are logged as warnings still since the
                // topic graph changed shape — operators usually want to
                // know.
                let _ = alive_change;
                let _ = not_alive_change;
                self.emit_repeatable(
                    "liveliness-runtime".to_string(),
                    Severity::Warning,
                    fqn,
                    msg,
                    event.monotonic_ns,
                );
            }
            _ => {}
        }
    }

    fn emit_dds_message_lost(&mut self, event: &InterceptionEvent) {
        if event.stamp_nanosec == 0 {
            return;
        }
        let fqn = self.resolve_fqn(event.topic_hash);
        let msg = format!(
            "DDS dropped messages on {fqn}: {} new loss(es), total {}",
            event.stamp_nanosec, event.stamp_sec,
        );
        self.emit_repeatable(
            "drop-rate-runtime".to_string(),
            Severity::Warning,
            fqn,
            msg,
            event.monotonic_ns,
        );
    }

    /// Final flush — call before dropping.
    pub fn flush(&mut self) {
        // Dump runtime-discovered (topic, type) pairs alongside the
        // violations jsonl. Useful for auditing manifest coverage and
        // backfilling missing `type:` fields on `external_topics:`
        // declarations.
        {
            let dir = &self.log_dir;
            let tsv_path = dir.join("discovered_topic_types.tsv");
            let mut lines: Vec<String> = Vec::with_capacity(self.discovered_types.len());
            for (hash, ty) in &self.discovered_types {
                let topic = self
                    .discovered_names
                    .get(hash)
                    .cloned()
                    .or_else(|| self.topic_hash_to_fqn.get(hash).cloned())
                    .unwrap_or_else(|| format!("hash:{hash:#x}"));
                lines.push(format!("{topic}\t{ty}"));
            }
            lines.sort();
            if !lines.is_empty() {
                let _ = std::fs::create_dir_all(dir);
                let _ = std::fs::write(&tsv_path, lines.join("\n") + "\n");
            }
        }
        self.sink.note(Note::Debug(format!(
            "RuleEngine flushed: {} violation(s), {} discovered topic-type pair(s)",
            self.violation_count,
            self.discovered_types.len(),
        )));
    }
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// A diagnostic waiting to be emitted: rule, severity, hazard key, message,
/// and where the event was observed when it was not a publish.
type Pending = (String, Severity, String, String, Option<&'static str>);

/// The reaction to the fault in progress, if a provenance-free sink publish
/// after the fault has been seen — looking BACK through the sink buffer,
/// since the node's watchdog usually reacts before the observer's threshold
/// trips. Marks the hazard reacted and returns the diagnostic to emit.
///
/// A sink no instrumented process publishes (phase 83 F2: declared
/// `external: pub`, or simply never seen published by a host process) is
/// judged by its host TAKES instead, and the diagnostic says so: the number
/// then includes the hop from the off-host publisher, which is the island's
/// link, and hiding that would credit the link's latency to the island.
/// rlm v0.3.18 (#6): every level of the hazard's own deadline list not yet
/// judged for the fault in progress, judged on the first provenance-free
/// publish on its output after the fault (looking back through the sink
/// buffer, as [`reaction_of`] does), plus the settle commanded there.
fn levels_within_of(
    rt: &mut HazardRuntime,
    watch: &crate::runtime_enforcement::view::HazardWatch,
    levels: Option<&Vec<crate::runtime_enforcement::view::LevelDeadline>>,
) -> Vec<Pending> {
    let mut out = Vec::new();
    let (Some((guard, fault_ns)), Some(levels)) = (rt.fault.clone(), levels) else {
        return out;
    };
    let gap = median_gap(rt.gaps.get(&guard));
    for l in levels {
        if rt.levels_judged.contains(&l.level) {
            continue;
        }
        let hit = rt
            .sink_pubs
            .iter()
            .filter(|(t, _, sink)| *t > fault_ns && l.outputs.contains(sink))
            .find(|(t, stamp, _)| match stamp {
                Some(k) => !rt.stamps.get(&guard).is_some_and(|s| s.contains(k)),
                None => *t > fault_ns + gap,
            })
            .cloned();
        let Some((t, _, sink)) = hit else {
            continue;
        };
        rt.levels_judged.insert(l.level.clone());
        let seen = (t - fault_ns) as f64 / 1e6;
        let settle = l.settle_ms.unwrap_or(0.0);
        let total = seen + settle;
        let fits = total <= l.within_ms;
        out.push((
            "level-within".to_string(),
            if fits {
                Severity::Warning
            } else {
                Severity::Error
            },
            watch.key.clone(),
            format!(
                "hazard '{}': level '{}' entered on '{sink}' {seen:.2}ms after '{guard}' went \
                 silent; + settle {settle:.2}ms = {total:.2}ms -- {} its within {:.2}ms",
                watch.key,
                l.level,
                if fits { "fits" } else { "EXCEEDS" },
                l.within_ms
            ),
            None,
        ));
    }
    out
}

/// `fault_reaction.within` (contract-semantics.md 4.3, register K31):
/// `□ (violation → ◇_[0, within] react)`. The violation is when the stated
/// detector's bound ran out (the guard's last publish plus its `max_age` or
/// lease), else when the observer detected it; the reaction is the one
/// [`reaction_of`] found. Judged once per fault: as soon as the reaction is
/// seen, or when `within` has passed with none.
///
/// A reaction that is a timer path (a watchdog, rlm K34, v0.3.44) is
/// released by its next tick after the violation, so its output can come up
/// to one period plus jitter after the violation, on top of its
/// `max_latency`. That wait is inside `within` by definition (the static
/// `reaction-within` compares `within` with `reaction_hop_ms`), so the
/// run-time deadline is the same `within` from the violation, with no
/// further allowance.
fn within_of(
    rt: &mut HazardRuntime,
    watch: &crate::runtime_enforcement::view::HazardWatch,
    now_ns: u64,
) -> Option<Pending> {
    let (guard, fault_ns) = rt.fault.clone()?;
    if rt.within_judged {
        return None;
    }
    // The subscriber whose bound ran out first on the silent guard detected
    // the fault, and its own `within` applies (4.3, rlm 21fc9c2). Ties: the
    // tightest `within`, since each of them detected at that instant.
    let inf = |v: Option<f64>| v.unwrap_or(f64::INFINITY);
    let detector = watch
        .detectors
        .iter()
        .filter(|d| d.guard == guard)
        .min_by(|a, b| {
            inf(a.silence_ms)
                .total_cmp(&inf(b.silence_ms))
                .then(inf(a.within_ms).total_cmp(&inf(b.within_ms)))
        })?;
    let within = detector.within_ms?;
    let violation_ns = match detector.silence_ms {
        Some(ms) => fault_ns + (ms * 1e6) as u64,
        None => rt.detected_ns?,
    };
    let deadline = violation_ns + (within * 1e6) as u64;
    let message = match rt.reaction_ns {
        Some(t) => {
            let after = t.saturating_sub(violation_ns) as f64 / 1e6;
            rt.within_judged = true;
            if t <= deadline {
                return None;
            }
            format!(
                "hazard '{}': the reaction to '{guard}' came {after:.2}ms after the violation, \
                 past the fault_reaction.within ({within:.2}ms) of '{}', which detected it",
                watch.key, detector.subscriber
            )
        }
        None if now_ns > deadline => {
            rt.within_judged = true;
            format!(
                "hazard '{}': no reaction to '{guard}' within the fault_reaction.within \
                 ({within:.2}ms) of '{}', which detected it",
                watch.key, detector.subscriber
            )
        }
        None => return None,
    };
    Some((
        "reaction-within-runtime".to_string(),
        Severity::Error,
        watch.key.clone(),
        message,
        None,
    ))
}

fn reaction_of(
    rt: &mut HazardRuntime,
    watch: &crate::runtime_enforcement::view::HazardWatch,
) -> Option<Pending> {
    let (guard, fault_ns) = rt.fault.clone()?;
    let gap = median_gap(rt.gaps.get(&guard));
    let provenance_free = |(t, stamp, _): &&(u64, Option<u64>, String)| match stamp {
        Some(k) => !rt.stamps.get(&guard).is_some_and(|s| s.contains(k)),
        None => *t > fault_ns + gap,
    };
    let published = rt
        .sink_pubs
        .iter()
        .filter(|(t, _, _)| *t > fault_ns)
        .find(provenance_free)
        .cloned();
    let (hit, observed_at) = match published {
        Some(h) => (h, None),
        None => {
            let off_host = |sink: &String| {
                watch.off_host_sinks.contains(sink) || !rt.sink_host_pub.contains(sink)
            };
            let taken = rt
                .sink_takes
                .iter()
                .filter(|(t, _, sink)| *t > fault_ns && off_host(sink))
                .find(provenance_free)
                .cloned()?;
            (taken, Some("take"))
        }
    };
    rt.reacted = true;
    let (t, _, sink) = hit;
    rt.reaction_ns = Some(t);
    let react_ms = (t - fault_ns) as f64 / 1e6;
    let settle = watch.settle_ms.unwrap_or(0.0);
    let total = react_ms + settle;
    let (sev, verdict) = match watch.ftti_ms {
        Some(ftti) if total <= ftti => (
            Severity::Warning,
            format!("fits ftti {ftti:.2}ms with {:.2}ms of slack", ftti - total),
        ),
        Some(ftti) => (
            Severity::Error,
            format!("EXCEEDS ftti {ftti:.2}ms by {:.2}ms", total - ftti),
        ),
        None => (Severity::Warning, "no ftti declared".to_string()),
    };
    let detected = rt
        .detected_ns
        .map(|d| {
            format!(
                ", observer noticed at {:.2}ms",
                d.saturating_sub(fault_ns) as f64 / 1e6
            )
        })
        .unwrap_or_default();
    let at = if observed_at.is_some() {
        " (observed_at: take -- the sink is published off-host, so this is its first host \
         take, and the link hop is inside the number)"
    } else {
        ""
    };
    Some((
        "hazard-reaction".to_string(),
        sev,
        watch.key.clone(),
        format!(
            "hazard '{}': reaction on '{sink}' {react_ms:.2}ms after '{guard}' went \
             silent{detected}{at}; + settle {settle:.2}ms = {total:.2}ms — {verdict}",
            watch.key
        ),
        observed_at,
    ))
}

/// Median of recorded inter-publish gaps, ns; a generous default when there
/// is no cadence yet so a sink publish is never mistaken for a reaction on
/// the strength of no evidence.
/// Outputs of an event chain seen with no input's stamp before its latency
/// bounds are said unverified (register K23).
const STAMP_EVIDENCE_OUTPUTS: u32 = 20;

/// How long after its creation a subscription fed in process waits for
/// rclcpp's tracepoints to bind it (#364 W2). They do so in the
/// subscription's own constructor, right after `rcl_subscription_init`, so
/// on the same ring the bind follows the init within microseconds; a
/// second leaves room for a ring drained in turns.
const INTRA_BIND_WAIT_NS: u64 = 1_000_000_000;

/// How many input stamps a `route: earliest` chain remembers having judged
/// the first output of (rlm v0.3.54). Outputs reflecting one input come
/// within the chain's slowest route, far fewer than this many inputs apart.
const EARLIEST_STAMPS_KEPT: usize = 256;

fn median_gap(gaps: Option<&std::collections::VecDeque<u64>>) -> u64 {
    let Some(g) = gaps.filter(|g| !g.is_empty()) else {
        return 50_000_000;
    };
    let mut v: Vec<u64> = g.iter().copied().collect();
    v.sort_unstable();
    v[v.len() / 2]
}

/// `CLOCK_MONOTONIC` in ns, the clock every interception event carries.
/// The arrival curve a take is judged by: its subscription's own (register
/// K15, `subs` from [`refs_of`]), or for a take whose owner is unknown the
/// most permissive among the topic's subscribers, so no subscriber is
/// judged by another's curve. `None` when one of `subs` states none.
fn arrival_bound(view: &ContractView, subs: &[&String]) -> Option<timing::ArrivalCurve> {
    let curves: Vec<&timing::ArrivalCurve> = subs
        .iter()
        .filter_map(|s| view.sub_arrival.get(*s))
        .collect();
    if curves.is_empty() || curves.len() < subs.len() {
        // A subscriber with no curve may take anything: judging the
        // topic's takes by another's curve would charge it.
        return None;
    }
    let rate = curves
        .iter()
        .map(|c| c.rate_hz)
        .collect::<Option<Vec<f64>>>();
    let burst = curves.iter().map(|c| c.burst).collect::<Option<Vec<u32>>>();
    let min_ia = curves
        .iter()
        .map(|c| c.min_interarrival_ns)
        .collect::<Option<Vec<u64>>>();
    Some(timing::ArrivalCurve {
        rate_hz: rate.and_then(|v| v.into_iter().reduce(f64::max)),
        burst: burst.and_then(|v| v.into_iter().max()),
        min_interarrival_ns: min_ia.and_then(|v| v.into_iter().min()),
    })
}

pub fn monotonic_now_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: `ts` is a valid out-pointer; CLOCK_MONOTONIC always exists.
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
}

pub(crate) fn fnv1a(bytes: &[u8]) -> u64 {
    let mut hash: u64 = 0xCBF29CE484222325;
    for b in bytes {
        hash ^= *b as u64;
        hash = hash.wrapping_mul(0x100000001B3);
    }
    hash
}

/// Stamp -> publish instant for one topic's latest stamps, the oldest
/// evicted first (play_launch #173). It used to be cleared whole at 512
/// entries, so a take read just after the clear found no publish for a
/// stamp published just before it: on a 30 Hz topic once every ~17 s, each
/// time a held take that no publish would ever settle.
#[derive(Debug, Default)]
struct StampTimes {
    at: HashMap<u64, u64>,
    order: std::collections::VecDeque<u64>,
}

impl StampTimes {
    const CAPACITY: usize = 512;

    fn insert(&mut self, stamp_key: u64, pub_ns: u64) {
        self.insert_evicting(stamp_key, pub_ns);
    }

    /// [`Self::insert`], returning the stamp evicted to make room, if any.
    fn insert_evicting(&mut self, stamp_key: u64, pub_ns: u64) -> Option<u64> {
        if self.at.insert(stamp_key, pub_ns).is_none() {
            self.order.push_back(stamp_key);
            if self.order.len() > Self::CAPACITY
                && let Some(old) = self.order.pop_front()
            {
                self.at.remove(&old);
                return Some(old);
            }
        }
        None
    }

    fn get(&self, stamp_key: &u64) -> Option<&u64> {
        self.at.get(stamp_key)
    }

    fn contains_key(&self, stamp_key: &u64) -> bool {
        self.at.contains_key(stamp_key)
    }

    fn remove(&mut self, stamp_key: &u64) {
        if self.at.remove(stamp_key).is_some() {
            self.order.retain(|k| k != stamp_key);
        }
    }
}

/// Pack a `header.stamp` into a u64 key for the per-stamp publish
/// monotonic_ns map. Combines sec×1e9 + nsec into a single nanosecond
/// timestamp.
#[inline]
fn pack_stamp(sec: i32, nsec: u32) -> u64 {
    (sec as u32 as u64) * 1_000_000_000 + (nsec as u64)
}

/// Register K15: the declared endpoints a publish or take is. With the
/// endpoint's owner known (`EndpointOwner` at its init), the refs on the
/// topic whose node is that owner: possibly none, an undeclared endpoint
/// that no declaration judges. Without one (an interceptor that sends no
/// owner), every ref, the topic-wide reading.
fn refs_of<'a>(
    owners: &HashMap<(u64, u64), u64>,
    refs: &'a [String],
    topic_hash: u64,
    handle: u64,
) -> Vec<&'a String> {
    match owners.get(&(topic_hash, handle)) {
        Some(&o) => refs
            .iter()
            .filter(|r| split_endpoint_ref(r).is_some_and(|(n, _)| fnv1a(n.as_bytes()) == o))
            .collect(),
        None => refs.iter().collect(),
    }
}

/// `CLOCK_REALTIME - CLOCK_MONOTONIC`, ns.
fn realtime_minus_monotonic_ns() -> i128 {
    let read = |clock| {
        let mut ts = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        // SAFETY: `ts` is a valid out-pointer; both clocks always exist.
        unsafe { libc::clock_gettime(clock, &mut ts) };
        ts.tv_sec as i128 * 1_000_000_000 + ts.tv_nsec as i128
    };
    read(libc::CLOCK_REALTIME) - read(libc::CLOCK_MONOTONIC)
}

fn split_endpoint_ref(ep_ref: &str) -> Option<(String, String)> {
    let pos = ep_ref.rfind('/')?;
    let node = &ep_ref[..pos];
    let ep = &ep_ref[pos + 1..];
    if node.is_empty() || ep.is_empty() {
        return None;
    }
    Some((node.to_string(), ep.to_string()))
}

/// Phase 47.B3: only `ContractView::from_manifest_index` calls this now,
/// and that's `#[allow(dead_code)]`-kept for tests only — see its doc
/// comment.
#[allow(dead_code)]
/// Why a take of an external producer's topic is not judged against its
/// `source_latency` (issue #36), the first reason that applies, or `None`
/// when it is judged: ros-contract v0.3.66's `source-latency-external`
/// (ros-launch-manifest#108) needs the subscriber's `max_latency`, the
/// target's clock offset bound for its link, and a wall-clock stamp.
/// " and its clock offset X ms" when ε is stated, else nothing.
fn clock_offset_clause(offset_ns: u64) -> String {
    if offset_ns > 0 {
        format!(" and its clock offset {:.2} ms", offset_ns as f64 / 1e6)
    } else {
        String::new()
    }
}

fn external_unverified(
    stamp_sec: i32,
    stamp_nanosec: u32,
    wall_ns: i128,
    max_latency: bool,
    clock_offset: bool,
) -> Option<String> {
    const HOUR_NS: i128 = 3_600 * 1_000_000_000;
    let stamp_ns = stamp_sec as i128 * 1_000_000_000 + stamp_nanosec as i128;
    if !max_latency {
        Some("the subscriber states no max_latency, the hop's share of the age".to_string())
    } else if !clock_offset {
        Some(
            "no bound on the offset between its clock and the producer's is stated \
             (`measured.<target>.clock_offset.<link>`, on the link the subscriber names)"
                .to_string(),
        )
    } else if stamp_sec == 0 && stamp_nanosec == 0 {
        Some("its messages carry no header.stamp, so their age cannot be observed".to_string())
    } else if (wall_ns - stamp_ns).abs() > HOUR_NS {
        Some(format!(
            "its header.stamp is {:.0} s from the wall clock, so it is not wall-clock time \
             (use_sim_time, or a stamp counted from boot)",
            (wall_ns - stamp_ns) as f64 / 1e9
        ))
    } else {
        None
    }
}

pub(crate) fn qualify(ns: &str, name: &str) -> String {
    if name.starts_with('/') {
        return name.to_string();
    }
    let ns = ns.trim_end_matches('/');
    if ns.is_empty() {
        format!("/{name}")
    } else {
        format!("{ns}/{name}")
    }
}

/// No-op marker that we're done borrowing `&self.state` so we can call
/// `&mut self` methods afterwards. Used after extracting state values
/// by value or copy.
#[inline]
fn drop_borrow<T>(_: &mut T) {}

// ---------------------------------------------------------------------------
// QoS compatibility (mirrors check crate)
// ---------------------------------------------------------------------------

fn reliability_compat(pub_v: i32, sub_v: i32) -> bool {
    // reliable=1, best_effort=2. Offered ≥ requested.
    !(pub_v == 2 && sub_v == 1)
}

fn durability_compat(pub_v: i32, sub_v: i32) -> bool {
    // transient_local=1, volatile=2. Offered ≥ requested.
    !(pub_v == 2 && sub_v == 1)
}

fn reliability_name(v: i32) -> &'static str {
    match v {
        0 => "system_default",
        1 => "reliable",
        2 => "best_effort",
        _ => "unknown",
    }
}

fn durability_name(v: i32) -> &'static str {
    match v {
        0 => "system_default",
        1 => "transient_local",
        2 => "volatile",
        _ => "unknown",
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use ros_launch_resolve::ros::manifest_loader::ManifestIndex;

    #[test]
    fn reliability_matrix() {
        assert!(reliability_compat(1, 1)); // reliable / reliable
        assert!(reliability_compat(1, 2)); // reliable / best_effort
        assert!(!reliability_compat(2, 1)); // best_effort / reliable → bad
        assert!(reliability_compat(2, 2));
    }

    #[test]
    fn durability_matrix() {
        assert!(durability_compat(1, 1));
        assert!(durability_compat(1, 2));
        assert!(!durability_compat(2, 1)); // volatile / transient_local → bad
        assert!(durability_compat(2, 2));
    }

    #[test]
    fn qos_match_runtime_fires_on_incompatible_pair() {
        use crate::interception::{EventKind, InterceptionEvent};
        use ros_launch_resolve::ros::manifest_loader::ResolvedTopic;

        // Build a minimal ManifestIndex containing one topic.
        let mut index = ManifestIndex::default();
        let fqn = "/test/topic".to_string();
        index.topics.insert(
            fqn.clone(),
            ResolvedTopic {
                derived_from_remaps: false,
                fqn: fqn.clone(),
                msg_type: "std_msgs/msg/String".to_string(),
                publishers: vec!["/test/pub_node/out".to_string()],
                subscribers: vec!["/test/sub_node/in".to_string()],
                rate_hz: None,
                derived_rate_hz: None,
                qos: None,
                lossless: false,
                e2e: None,
                depends_on: None,
                scope_ids: vec![0],
                on_silence_after_ms: None,
            },
        );

        let tmp = std::env::temp_dir().join(format!(
            "play_launch_rule_engine_test_{}",
            std::process::id()
        ));
        std::fs::create_dir_all(&tmp).unwrap();

        let mut re = RuleEngine::new(
            Arc::new(ContractView::from_manifest_index(&index)),
            EnforceMode::Warn,
            &tmp,
        );
        let topic_hash = fnv1a(fqn.as_bytes());

        // Publisher with reliability=best_effort
        let pub_event = InterceptionEvent {
            kind: EventKind::QosDeclaredPub,
            _pad: [2, 2, 1], // best_effort, volatile, keep_last
            topic_hash,
            stamp_sec: 1, // liveliness automatic
            stamp_nanosec: 5,
            handle: 0xAAA,
            monotonic_ns: 1_000_000_000,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        };
        re.observe(&pub_event);
        // Subscriber with reliability=reliable
        let sub_event = InterceptionEvent {
            kind: EventKind::QosDeclaredSub,
            _pad: [1, 2, 1], // reliable, volatile, keep_last
            topic_hash,
            stamp_sec: 1,
            stamp_nanosec: 5,
            handle: 0xBBB,
            monotonic_ns: 1_000_000_100,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        };
        re.observe(&sub_event);
        re.flush();

        assert!(
            re.violation_count >= 1,
            "expected at least 1 violation, got {}",
            re.violation_count
        );

        let path = tmp.join("runtime_violations.jsonl");
        let contents = std::fs::read_to_string(&path).expect("violations file");
        assert!(
            contents.contains("qos-match-runtime"),
            "violations file missing qos-match-runtime entry: {contents}"
        );
        assert!(contents.contains("reliability"), "{contents}");

        // Clean up
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Sends an `EndpointOwner` for node `owner`, then a publisher init on
    /// an undeclared topic, to an engine whose contracts describe
    /// `/described`. Returns the violations file.
    fn graph_deviation_with_owner(owner: &str, tag: &str) -> String {
        use crate::interception::{EventKind, InterceptionEvent};

        let view = ContractView {
            contracted_nodes: ["/described".to_string()].into_iter().collect(),
            ..ContractView::default()
        };
        let tmp = std::env::temp_dir().join(format!(
            "play_launch_graph_dev_owner_{tag}_{}",
            std::process::id()
        ));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(Arc::new(view), EnforceMode::Warn, &tmp);
        let event = |kind, topic_hash| InterceptionEvent {
            kind,
            _pad: [0; 3],
            topic_hash,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: 0x7,
            monotonic_ns: 1_000_000,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        };
        re.observe(&event(EventKind::EndpointOwner, fnv1a(owner.as_bytes())));
        re.observe(&event(EventKind::PublisherInit, 0xDEADBEEFu64));
        re.flush();
        let contents =
            std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap_or_default();
        let _ = std::fs::remove_dir_all(&tmp);
        contents
    }

    #[test]
    fn graph_deviation_judges_only_a_node_a_contract_describes() {
        // #0080: a described node's undeclared topic is a deviation; an
        // undescribed node's is not, since no contract makes a claim on it.
        let described = graph_deviation_with_owner("/described", "described");
        assert!(described.contains("graph-deviation-runtime"), "{described}");
        let other = graph_deviation_with_owner("/elsewhere/node", "other");
        assert!(!other.contains("graph-deviation-runtime"), "{other}");
    }

    #[test]
    fn graph_deviation_fires_on_unknown_topic() {
        use crate::interception::{EventKind, InterceptionEvent};

        // Empty manifest index — every topic is "unknown".
        let index = ManifestIndex::default();
        let tmp =
            std::env::temp_dir().join(format!("play_launch_graph_dev_test_{}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(
            Arc::new(ContractView::from_manifest_index(&index)),
            EnforceMode::Warn,
            &tmp,
        );

        let event = InterceptionEvent {
            kind: EventKind::PublisherInit,
            _pad: [0; 3],
            topic_hash: 0xDEADBEEFu64,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: 0x1,
            monotonic_ns: 1_000_000,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        };
        re.observe(&event);
        re.flush();

        assert!(
            re.violation_count >= 1,
            "expected graph-deviation violation"
        );
        let contents = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap();
        assert!(contents.contains("graph-deviation-runtime"), "{contents}");

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn lifecycle_gating_default_unknown_blocks_check() {
        use crate::interception::{EventKind, InterceptionEvent};
        use ros_launch_manifest_types::{Manifest, NodeDecl};
        use ros_launch_resolve::ros::manifest_loader::{ResolvedManifest, ResolvedTopic};

        // Build a manifest where `talker` is lifecycle=true and publishes
        // to /chatter at declared min_rate_hz=30.
        let mut nodes = std::collections::BTreeMap::new();
        let mut talker = NodeDecl {
            lifecycle: Some(true),
            ..Default::default()
        };
        let pub_props = ros_launch_manifest_types::EndpointProps {
            min_rate_hz: Some(ros_launch_manifest_types::spelled(
                ros_launch_manifest_types::field_table::Context::Endpoint,
                "min_rate",
                30.0,
            )),
            ..Default::default()
        };
        talker.publishers.insert("chatter".to_string(), pub_props);
        nodes.insert("talker".to_string(), talker);

        let manifest = Manifest {
            version: 1,
            nodes,
            ..Default::default()
        };
        let resolved = ResolvedManifest {
            scope_id: 0,
            pkg: None,
            file: String::new(),
            ns: "/".to_string(),
            channel: ros_launch_resolve::ros::manifest_loader::ContractChannel::Provider,
            contract_path: std::path::PathBuf::new(),
            manifest,
            source: String::new(),
            diagnostics: vec![],
        };

        let mut index = ManifestIndex::default();
        index.manifests.insert(0, resolved);
        index.topics.insert(
            "/chatter".to_string(),
            ResolvedTopic {
                derived_from_remaps: false,
                fqn: "/chatter".to_string(),
                msg_type: "std_msgs/msg/String".to_string(),
                publishers: vec!["/talker/chatter".to_string()],
                subscribers: vec![],
                rate_hz: None,
                derived_rate_hz: None,
                qos: None,
                lossless: false,
                e2e: None,
                depends_on: None,
                scope_ids: vec![0],
                on_silence_after_ms: None,
            },
        );

        let tmp =
            std::env::temp_dir().join(format!("play_launch_lifecycle_test_{}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(
            Arc::new(ContractView::from_manifest_index(&index)),
            EnforceMode::Warn,
            &tmp,
        );

        // Confirm lifecycle_nodes was populated from the manifest.
        assert!(re.lifecycle_nodes.contains_key("/talker"));
        // Default state is Unknown → not enforceable.
        assert!(!re.is_node_enforceable("/talker"));

        // Promote to Active → now enforceable.
        re.set_lifecycle_state("/talker", LifecycleState::Active);
        assert!(re.is_node_enforceable("/talker"));

        // Demote to Inactive → suppressed again.
        re.set_lifecycle_state("/talker", LifecycleState::Inactive);
        assert!(!re.is_node_enforceable("/talker"));

        // Non-lifecycle nodes are always enforceable regardless of map state.
        assert!(re.is_node_enforceable("/some_other_node"));

        // Drive a measurable low rate while node is Inactive — should
        // NOT fire violation (lifecycle gate blocks the check).
        let topic_hash = fnv1a("/chatter".as_bytes());
        for i in 0..1024 {
            re.observe(&InterceptionEvent {
                kind: EventKind::Publish,
                _pad: [0; 3],
                topic_hash,
                stamp_sec: 0,
                stamp_nanosec: 0,
                handle: 0xA,
                // 1 Hz — far below declared min 30 Hz
                monotonic_ns: (i as u64) * 1_000_000_000,
                cpu_ns: 0,
                tid: 0,
                payload_bytes: 0,
            });
        }
        re.flush();
        assert_eq!(
            re.violation_count, 0,
            "lifecycle gate should suppress rate-hierarchy violation"
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Declares `/chatter` with `msg_type` (derived from remaps when empty),
    /// sends a publisher init with a type hash that matches nothing, and
    /// returns how many violations the engine counted and the violations file.
    fn consistency_run(msg_type: &str, tag: &str) -> (u64, String) {
        use crate::interception::{EventKind, InterceptionEvent};
        use ros_launch_resolve::ros::manifest_loader::ResolvedTopic;

        let mut index = ManifestIndex::default();
        let fqn = "/chatter".to_string();
        index.topics.insert(
            fqn.clone(),
            ResolvedTopic {
                derived_from_remaps: msg_type.is_empty(),
                fqn: fqn.clone(),
                msg_type: msg_type.to_string(),
                publishers: vec!["/talker/out".to_string()],
                subscribers: vec![],
                rate_hz: None,
                derived_rate_hz: None,
                qos: None,
                lossless: false,
                e2e: None,
                depends_on: None,
                scope_ids: vec![0],
                on_silence_after_ms: None,
            },
        );

        let tmp = std::env::temp_dir().join(format!(
            "play_launch_consistency_test_{tag}_{}",
            std::process::id()
        ));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(
            Arc::new(ContractView::from_manifest_index(&index)),
            EnforceMode::Warn,
            &tmp,
        );

        // Send a PublisherInit with the wrong runtime type hash —
        // declared is std_msgs/msg/String. Use a deliberately wrong
        // hash that won't collide.
        let wrong_hash: u64 = 0xDEAD_BEEF_DEAD_BEEF;
        let event = InterceptionEvent {
            kind: EventKind::PublisherInit,
            _pad: [0; 3],
            topic_hash: fnv1a(fqn.as_bytes()),
            stamp_sec: (wrong_hash >> 32) as i32,
            stamp_nanosec: (wrong_hash & 0xFFFF_FFFF) as u32,
            handle: 0xAA,
            monotonic_ns: 1_000_000,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        };
        re.observe(&event);
        re.flush();

        let count = re.violation_count;
        let contents =
            std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap_or_default();
        let _ = std::fs::remove_dir_all(&tmp);
        (count, contents)
    }

    #[test]
    fn consistency_runtime_fires_on_type_mismatch() {
        let (count, contents) = consistency_run("std_msgs/msg/String", "mismatch");
        assert!(count >= 1);
        assert!(contents.contains("consistency-runtime"), "{contents}");
    }

    #[test]
    fn consistency_runtime_ignores_a_topic_with_no_declared_type() {
        // #0079: a topic derived from remaps has an empty type; the engine
        // must not compare the runtime type against the empty string.
        let (_, contents) = consistency_run("", "untyped");
        assert!(!contents.contains("consistency-runtime"), "{contents}");
    }

    #[test]
    fn outage_runtime_fires_from_a_contract_on_a_silent_subscription() {
        use crate::interception::{EventKind, InterceptionEvent};
        use ros_launch_manifest_types::{Manifest, NodeDecl};
        use ros_launch_resolve::ros::manifest_loader::{ResolvedManifest, ResolvedTopic};

        // Build manifest: subscriber declares max_outage: 10ms.
        let mut nodes = std::collections::BTreeMap::new();
        let mut sub_node = NodeDecl::default();
        let sub_props = ros_launch_manifest_types::EndpointProps {
            max_outage: Some(ros_launch_manifest_types::spelled(
                ros_launch_manifest_types::field_table::Context::Endpoint,
                "max_outage",
                ros_launch_manifest_types::duration::Duration::from_millis_f64(10.0),
            )),
            ..Default::default()
        };
        sub_node.subscribers.insert("in".to_string(), sub_props);
        nodes.insert("listener".to_string(), sub_node);

        let manifest = Manifest {
            version: 1,
            nodes,
            ..Default::default()
        };
        let resolved = ResolvedManifest {
            scope_id: 0,
            pkg: None,
            file: String::new(),
            ns: "/".to_string(),
            channel: ros_launch_resolve::ros::manifest_loader::ContractChannel::Provider,
            contract_path: std::path::PathBuf::new(),
            manifest,
            source: String::new(),
            diagnostics: vec![],
        };
        let mut index = ManifestIndex::default();
        index.manifests.insert(0, resolved);
        let fqn = "/chatter".to_string();
        index.topics.insert(
            fqn.clone(),
            ResolvedTopic {
                derived_from_remaps: false,
                fqn: fqn.clone(),
                msg_type: "std_msgs/msg/String".to_string(),
                publishers: vec![],
                subscribers: vec!["/listener/in".to_string()],
                rate_hz: None,
                derived_rate_hz: None,
                qos: None,
                lossless: false,
                e2e: None,
                depends_on: None,
                scope_ids: vec![0],
                on_silence_after_ms: None,
            },
        );

        let tmp =
            std::env::temp_dir().join(format!("play_launch_outage_test_{}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(
            Arc::new(ContractView::from_manifest_index(&index)),
            EnforceMode::Warn,
            &tmp,
        );

        // The subscription is created at 1 ms and never takes: past its
        // 10 ms max_outage from creation (no discovery allowance stated).
        let event = InterceptionEvent {
            kind: EventKind::SubscriptionInit,
            _pad: [0; 3],
            topic_hash: fnv1a(fqn.as_bytes()),
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: 0x1,
            monotonic_ns: 1_000_000,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        };
        re.observe(&event);
        re.tick(20_000_000);
        re.flush();

        assert!(re.violation_count >= 1);
        let contents = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap();
        assert!(contents.contains("outage-runtime"), "{contents}");

        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Issue #0032: strict mode trips on `Severity::Error` only. The
    /// `graph-deviation-runtime` WARNING that every node's `/rosout`
    /// publisher raises is logged and recorded but leaves the flag alone;
    /// the `rate-hierarchy-runtime` ERROR the contract was written for
    /// sets it.
    #[test]
    fn strict_mode_trips_on_error_severity_only() {
        use crate::interception::{EventKind, InterceptionEvent};
        use ros_launch_manifest_types::{Manifest, NodeDecl};
        use ros_launch_resolve::ros::manifest_loader::{ResolvedManifest, ResolvedTopic};

        // A plain (non-lifecycle) talker publishing /chatter with a declared
        // min_rate_hz of 30.
        let mut nodes = std::collections::BTreeMap::new();
        let mut talker = NodeDecl::default();
        talker.publishers.insert(
            "chatter".to_string(),
            ros_launch_manifest_types::EndpointProps {
                min_rate_hz: Some(ros_launch_manifest_types::spelled(
                    ros_launch_manifest_types::field_table::Context::Endpoint,
                    "min_rate",
                    30.0,
                )),
                ..Default::default()
            },
        );
        // The timer producing it, with the release jitter the `min_rate`
        // gap bound needs as its tolerance (register K9).
        talker.paths.insert(
            "tick".to_string(),
            ros_launch_manifest_types::PathDecl {
                trigger: Some(ros_launch_manifest_types::Trigger::Timer {
                    rate_hz: 30.0,
                    jitter: Some(ros_launch_manifest_types::spelled(
                        ros_launch_manifest_types::field_table::Context::TriggerTimer,
                        "jitter",
                        ros_launch_manifest_types::duration::Duration::from_millis_f64(1.0),
                    )),
                }),
                output: vec!["chatter".to_string()],
                ..Default::default()
            },
        );
        nodes.insert("talker".to_string(), talker);
        let resolved = ResolvedManifest {
            scope_id: 0,
            pkg: None,
            file: String::new(),
            ns: "/".to_string(),
            channel: ros_launch_resolve::ros::manifest_loader::ContractChannel::Provider,
            contract_path: std::path::PathBuf::new(),
            manifest: Manifest {
                version: 1,
                nodes,
                ..Default::default()
            },
            source: String::new(),
            diagnostics: vec![],
        };
        let mut index = ManifestIndex::default();
        index.manifests.insert(0, resolved);
        index.topics.insert(
            "/chatter".to_string(),
            ResolvedTopic {
                derived_from_remaps: false,
                fqn: "/chatter".to_string(),
                msg_type: "std_msgs/msg/String".to_string(),
                publishers: vec!["/talker/chatter".to_string()],
                subscribers: vec![],
                rate_hz: None,
                derived_rate_hz: None,
                qos: None,
                lossless: false,
                e2e: None,
                depends_on: None,
                scope_ids: vec![0],
                on_silence_after_ms: None,
            },
        );

        let tmp =
            std::env::temp_dir().join(format!("play_launch_strict_test_{}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(
            Arc::new(ContractView::from_manifest_index(&index)),
            EnforceMode::Strict,
            &tmp,
        );
        let handle = re.strict_violated_handle();
        assert!(!handle.load(Ordering::Acquire));

        // A graph deviation: an unknown topic's publisher is created.
        // Warning severity -- recorded, not fatal.
        re.observe(&InterceptionEvent {
            kind: EventKind::PublisherInit,
            _pad: [0; 3],
            topic_hash: 0xCAFE,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: 0x1,
            monotonic_ns: 1_000_000,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        });
        assert_eq!(re.violation_count, 1, "the warning is still a violation");
        assert!(
            !handle.load(Ordering::Acquire),
            "a warning-severity violation must not end a strict run"
        );

        // The talker at 1 Hz: a 1 s gap between two publishes is past the
        // 1/30 s + 1 ms its min_rate and jitter allow, so
        // rate-hierarchy-runtime fires at Error severity.
        let topic_hash = fnv1a("/chatter".as_bytes());
        for i in 0..8u64 {
            re.observe(&InterceptionEvent {
                kind: EventKind::Publish,
                _pad: [0; 3],
                topic_hash,
                stamp_sec: 0,
                stamp_nanosec: 0,
                handle: 0xA,
                monotonic_ns: 2_000_000 + i * 1_000_000_000,
                cpu_ns: 0,
                tid: 0,
                payload_bytes: 0,
            });
        }
        re.flush();
        assert!(
            handle.load(Ordering::Acquire),
            "an error-severity violation must trip the strict flag"
        );
        assert_eq!(
            re.first_strict_violation_handle().get().map(String::as_str),
            Some("rate-hierarchy-runtime on /chatter"),
            "the exit names the violation that tripped strict mode"
        );
        let contents = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap();
        assert!(contents.contains("graph-deviation-runtime"), "{contents}");
        assert!(contents.contains("rate-hierarchy-runtime"), "{contents}");

        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// `--strict-on warning`: the other reading, as a threshold. The same
    /// graph deviation that the default leaves alone ends the run.
    #[test]
    fn strict_on_warning_makes_a_warning_fatal() {
        use crate::interception::{EventKind, InterceptionEvent};

        let index = ManifestIndex::default();
        let tmp = std::env::temp_dir().join(format!(
            "play_launch_strict_on_warning_test_{}",
            std::process::id()
        ));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(
            Arc::new(ContractView::from_manifest_index(&index)),
            EnforceMode::Strict,
            &tmp,
        )
        .with_strict_threshold(Severity::Warning);
        let handle = re.strict_violated_handle();
        re.observe(&InterceptionEvent {
            kind: EventKind::PublisherInit,
            _pad: [0; 3],
            topic_hash: 0xCAFE,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: 0x1,
            monotonic_ns: 1_000_000,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        });
        assert!(handle.load(Ordering::Acquire));
        assert_eq!(
            re.first_strict_violation_handle().get().map(String::as_str),
            Some("graph-deviation-runtime on (unknown hash 0xcafe)")
        );

        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Issue #0032: `/rosout`, `/rosout_agg` and `/parameter_events` exist
    /// for every node before user code runs. They are not graph deviations,
    /// whatever the contract says.
    #[test]
    fn rcl_internal_topics_are_not_graph_deviations() {
        use crate::interception::{EventKind, InterceptionEvent};

        let index = ManifestIndex::default();
        let tmp = std::env::temp_dir().join(format!(
            "play_launch_rcl_internal_test_{}",
            std::process::id()
        ));
        std::fs::create_dir_all(&tmp).unwrap();
        let view = ContractView::from_manifest_index(&index);
        assert!(
            view.externals.is_empty(),
            "the contract view is not touched"
        );
        let mut re = RuleEngine::new(Arc::new(view), EnforceMode::Strict, &tmp);
        for fqn in RCL_INTERNAL_TOPICS {
            re.observe(&InterceptionEvent {
                kind: EventKind::PublisherInit,
                _pad: [0; 3],
                topic_hash: fnv1a(fqn.as_bytes()),
                stamp_sec: 0,
                stamp_nanosec: 0,
                handle: 0x1,
                monotonic_ns: 1_000_000,
                cpu_ns: 0,
                tid: 0,
                payload_bytes: 0,
            });
        }
        assert_eq!(
            re.violation_count, 0,
            "rcl-internal topics are implicitly external"
        );
        assert!(!re.strict_violated_handle().load(Ordering::Acquire));

        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Phase 73: a guard that goes silent is detected on the tick, and the
    /// first sink publish afterwards WITHOUT the guard's provenance is the
    /// reaction. The sink's answer to the guard's last message — same stamp —
    /// is not.
    #[test]
    fn hazard_silence_is_detected_and_the_provenance_free_sink_publish_is_the_reaction() {
        use crate::{
            interception::{EventKind, InterceptionEvent},
            runtime_enforcement::view::{HazardWatch, TopicView},
        };
        let mut view = ContractView::default();
        for t in ["/safety/scan", "/safety/brake_cmd"] {
            view.topics.insert(
                t.to_string(),
                TopicView {
                    msg_type: "x".into(),
                    ..Default::default()
                },
            );
        }
        view.hazards.push(HazardWatch {
            key: "drive_blind".into(),
            guards: vec!["/safety/scan".into()],
            sinks: vec!["/safety/brake_cmd".into()],
            ftti_ms: Some(500.0),
            settle_ms: Some(200.0),
            silence_ms: Some(100.0),
            via_diagnostics: false,
            detectors: vec![],
            off_host_sinks: vec![],
        });
        let tmp =
            std::env::temp_dir().join(format!("play_launch_hazard_rt_{}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(Arc::new(view), EnforceMode::Warn, &tmp);
        let scan = fnv1a(b"/safety/scan");
        let brake = fnv1a(b"/safety/brake_cmd");
        let ev = |kind: EventKind, h: u64, t: u64, stamp: u32| InterceptionEvent {
            kind,
            _pad: [0; 3],
            topic_hash: h,
            stamp_sec: 1,
            stamp_nanosec: stamp,
            handle: 1,
            monotonic_ns: t,
            cpu_ns: 0,
            tid: 1,
            payload_bytes: 0,
        };
        // 20ms cadence; the brake answers each scan 7ms later with its stamp.
        for i in 0..20u64 {
            let t = 1_000_000_000 + i * 20_000_000;
            re.observe(&ev(EventKind::Publish, scan, t, 100 + i as u32));
            re.observe(&ev(
                EventKind::Publish,
                brake,
                t + 7_000_000,
                100 + i as u32,
            ));
        }
        let last = 1_000_000_000 + 19 * 20_000_000;
        re.tick(last + 50_000_000);
        assert_eq!(
            re.violation_count, 0,
            "50ms of silence is under the 100ms threshold"
        );
        // The node's own watchdog reacts at 80ms — BEFORE the observer's
        // threshold. The provenance-free publish is buffered.
        re.observe(&ev(EventKind::Publish, brake, last + 80_000_000, 999_999));
        assert_eq!(re.violation_count, 0, "no fault is known yet");
        re.tick(last + 120_000_000);
        assert_eq!(
            re.violation_count, 2,
            "hazard-detected on the tick, and the buffered reaction with it"
        );
        // The brake's answer to the LAST scan (same stamp) is never a reaction.
        re.observe(&ev(EventKind::Publish, brake, last + 125_000_000, 119));
        assert_eq!(re.violation_count, 2);
        re.flush();
        let log = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap();
        assert!(log.contains("hazard-detected"), "{log}");
        assert!(log.contains("hazard-reaction"), "{log}");
        assert!(log.contains("80.00ms after"), "{log}");
        assert!(log.contains("fits ftti 500.00ms"), "{log}");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Phase 83 F2: the island publishes its braking command on an MCU, so
    /// the host never sees the sink PUBLISHED -- only vehicle_cmd_gate's
    /// TAKE of it. That take is the reaction, labelled `observed_at: take`,
    /// where it used to be no reaction at all.
    #[test]
    fn an_off_host_sink_is_observed_at_its_first_host_take() {
        use crate::{
            interception::{EventKind, InterceptionEvent},
            runtime_enforcement::view::{HazardWatch, TopicView},
        };
        let mut view = ContractView::default();
        for t in [
            "/system/operation_mode/availability",
            "/system/emergency/control_cmd",
        ] {
            view.topics.insert(
                t.to_string(),
                TopicView {
                    msg_type: "x".into(),
                    ..Default::default()
                },
            );
        }
        view.hazards.push(HazardWatch {
            key: "hpc_loss".into(),
            guards: vec!["/system/operation_mode/availability".into()],
            sinks: vec!["/system/emergency/control_cmd".into()],
            ftti_ms: Some(10_000.0),
            settle_ms: Some(4165.33),
            silence_ms: Some(500.0),
            via_diagnostics: false,
            detectors: vec![],
            off_host_sinks: vec![],
        });
        let tmp =
            std::env::temp_dir().join(format!("play_launch_hazard_take_{}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(Arc::new(view), EnforceMode::Warn, &tmp);
        let avail = fnv1a(b"/system/operation_mode/availability");
        let cmd = fnv1a(b"/system/emergency/control_cmd");
        let ev = |kind: EventKind, h: u64, t: u64, stamp: u32| InterceptionEvent {
            kind,
            _pad: [0; 3],
            topic_hash: h,
            stamp_sec: 1,
            stamp_nanosec: stamp,
            handle: 1,
            monotonic_ns: t,
            cpu_ns: 0,
            tid: 1,
            payload_bytes: 0,
        };
        for i in 0..20u64 {
            re.observe(&ev(
                EventKind::Publish,
                avail,
                1_000_000_000 + i * 100_000_000,
                100 + i as u32,
            ));
        }
        let last = 1_000_000_000 + 19 * 100_000_000;
        re.tick(last + 520_000_000);
        assert_eq!(re.violation_count, 1, "hazard-detected on the tick");
        // The gate takes the island's first braking command 589ms after the
        // last availability sample -- phase 8's board measurement.
        re.observe(&ev(EventKind::Take, cmd, last + 589_000_000, 7_777));
        assert_eq!(re.violation_count, 2, "the take is the reaction");
        re.flush();
        let log = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap();
        let reaction = log
            .lines()
            .find(|l| l.contains("hazard-reaction"))
            .expect("a reaction line");
        assert!(reaction.contains("589.00ms after"), "{reaction}");
        assert!(reaction.contains(r#""observed_at":"take""#), "{reaction}");
        assert!(reaction.contains("link hop"), "{reaction}");
        // Every other line is unchanged: no observed_at key.
        let detected = log.lines().find(|l| l.contains("hazard-detected")).unwrap();
        assert!(!detected.contains("observed_at"), "{detected}");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// And a sink a host process publishes is never judged by its takes.
    #[test]
    fn a_host_published_sink_is_not_judged_by_its_takes() {
        use crate::{
            interception::{EventKind, InterceptionEvent},
            runtime_enforcement::view::{HazardWatch, TopicView},
        };
        let mut view = ContractView::default();
        for t in ["/scan", "/brake"] {
            view.topics.insert(
                t.to_string(),
                TopicView {
                    msg_type: "x".into(),
                    ..Default::default()
                },
            );
        }
        view.hazards.push(HazardWatch {
            key: "blind".into(),
            guards: vec!["/scan".into()],
            sinks: vec!["/brake".into()],
            ftti_ms: Some(500.0),
            settle_ms: None,
            silence_ms: Some(100.0),
            via_diagnostics: false,
            detectors: vec![],
            off_host_sinks: vec![],
        });
        let tmp =
            std::env::temp_dir().join(format!("play_launch_hazard_host_{}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(Arc::new(view), EnforceMode::Warn, &tmp);
        let (scan, brake) = (fnv1a(b"/scan"), fnv1a(b"/brake"));
        let ev = |kind: EventKind, h: u64, t: u64, stamp: u32| InterceptionEvent {
            kind,
            _pad: [0; 3],
            topic_hash: h,
            stamp_sec: 1,
            stamp_nanosec: stamp,
            handle: 1,
            monotonic_ns: t,
            cpu_ns: 0,
            tid: 1,
            payload_bytes: 0,
        };
        for i in 0..20u64 {
            let t = 1_000_000_000 + i * 20_000_000;
            re.observe(&ev(EventKind::Publish, scan, t, 100 + i as u32));
            re.observe(&ev(
                EventKind::Publish,
                brake,
                t + 5_000_000,
                100 + i as u32,
            ));
        }
        let last = 1_000_000_000 + 19 * 20_000_000;
        re.tick(last + 120_000_000);
        assert_eq!(re.violation_count, 1);
        re.observe(&ev(EventKind::Take, brake, last + 130_000_000, 5_555));
        assert_eq!(
            re.violation_count, 1,
            "a take of a host-published sink is not the reaction"
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Phase 74: a DDS liveliness event on a guard is the detection —
    /// exact, from the middleware, before the observer's own threshold.
    #[test]
    fn a_dds_liveliness_event_on_a_guard_is_the_detection() {
        use crate::{
            interception::{EventKind, InterceptionEvent},
            runtime_enforcement::view::{HazardWatch, TopicView},
        };
        let mut view = ContractView::default();
        view.topics.insert(
            "/safety/scan".to_string(),
            TopicView {
                msg_type: "x".into(),
                ..Default::default()
            },
        );
        view.hazards.push(HazardWatch {
            key: "drive_blind".into(),
            guards: vec!["/safety/scan".into()],
            sinks: vec![],
            ftti_ms: Some(500.0),
            settle_ms: None,
            silence_ms: Some(100.0),
            via_diagnostics: false,
            detectors: vec![],
            off_host_sinks: vec![],
        });
        let tmp =
            std::env::temp_dir().join(format!("play_launch_hazard_dds_{}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(Arc::new(view), EnforceMode::Warn, &tmp);
        let scan = fnv1a(b"/safety/scan");
        let publish = |t: u64| InterceptionEvent {
            kind: EventKind::Publish,
            _pad: [0; 3],
            topic_hash: scan,
            stamp_sec: 1,
            stamp_nanosec: 7,
            handle: 1,
            monotonic_ns: t,
            cpu_ns: 0,
            tid: 1,
            payload_bytes: 0,
        };
        re.observe(&publish(1_000_000_000));
        re.observe(&publish(1_020_000_000));
        // not_alive_change = +1 rides `_pad[1]`.
        re.observe(&InterceptionEvent {
            kind: EventKind::LivelinessChanged,
            _pad: [0xff, 1, 0], // alive -1, not_alive +1
            topic_hash: scan,
            stamp_sec: 0,
            stamp_nanosec: 1,
            handle: 1,
            monotonic_ns: 1_119_000_000,
            cpu_ns: 0,
            tid: 1,
            payload_bytes: 0,
        });
        // Two lines for one event: phase 36's `liveliness-runtime` (the DDS
        // fact) and phase 74's `hazard-detected` (what it means).
        assert_eq!(re.violation_count, 2);
        re.flush();
        let log = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap();
        assert!(
            log.contains("reported LivelinessChanged by DDS 99.00ms"),
            "{log}"
        );
        // The tick does not report it a second time.
        re.tick(1_300_000_000);
        assert_eq!(re.violation_count, 2);
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Phase 75: a silent guard makes its function lost, which makes every
    /// mode requiring it lost, and the ladder names the rung that is still
    /// available. Reported once per transition, and cleared on recovery.
    #[test]
    fn a_lost_function_loses_its_modes_and_names_the_rung() {
        use crate::{
            interception::{EventKind, InterceptionEvent},
            runtime_enforcement::view::{HazardWatch, ModeWatch, TopicView},
        };
        let mut view = ContractView::default();
        view.topics.insert(
            "/safety/scan".to_string(),
            TopicView {
                msg_type: "x".into(),
                ..Default::default()
            },
        );
        view.hazards.push(HazardWatch {
            key: "drive_blind".into(),
            guards: vec!["/safety/scan".into()],
            sinks: vec![],
            ftti_ms: Some(500.0),
            settle_ms: None,
            silence_ms: Some(100.0),
            via_diagnostics: false,
            detectors: vec![],
            off_host_sinks: vec![],
        });
        view.modes.push(ModeWatch {
            key: "driving".into(),
            requires: vec![crate::runtime_enforcement::view::RequiredFn::topics(vec![
                "/safety/scan".into(),
            ])],
            fallback: vec!["stopped".into()],
            ..Default::default()
        });
        view.modes.push(ModeWatch {
            key: "stopped".into(),
            ..Default::default()
        });
        let tmp = std::env::temp_dir().join(format!("play_launch_modes_{}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(Arc::new(view), EnforceMode::Warn, &tmp);
        let scan = fnv1a(b"/safety/scan");
        let pubev = |t: u64, stamp: u32| InterceptionEvent {
            kind: EventKind::Publish,
            _pad: [0; 3],
            topic_hash: scan,
            stamp_sec: 1,
            stamp_nanosec: stamp,
            handle: 1,
            monotonic_ns: t,
            cpu_ns: 0,
            tid: 1,
            payload_bytes: 0,
        };
        for i in 0..10u64 {
            re.observe(&pubev(1_000_000_000 + i * 20_000_000, 100 + i as u32));
        }
        let last = 1_000_000_000 + 9 * 20_000_000;
        assert_eq!(re.violation_count, 0);
        re.tick(last + 150_000_000);
        // hazard-detected + mode-availability for `driving`. `stopped`
        // requires nothing, so it is never lost and never reported.
        assert_eq!(re.violation_count, 2);
        re.flush();
        let log = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap();
        assert!(
            log.contains("mode 'driving': LOST — falling to 'stopped'"),
            "{log}"
        );
        assert!(
            !log.contains("mode 'stopped'"),
            "a mode requiring nothing is never lost: {log}"
        );
        // Idempotent: a second tick reports nothing new.
        re.tick(last + 300_000_000);
        assert_eq!(re.violation_count, 2);
        // The guard resumes: hazard-recovered + mode available again.
        re.observe(&pubev(last + 400_000_000, 999));
        assert_eq!(re.violation_count, 4);
        re.flush();
        let log = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap();
        assert!(log.contains("mode 'driving': available again"), "{log}");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// `s/driving` requires `/avail`'s `ok`; losing it falls to `s/stopped`,
    /// which commands `/cmd linear.x == 0` from a 10 ms bound.
    fn level_view() -> ContractView {
        use crate::runtime_enforcement::view::{ModeWatch, RequiredFn, TopicView, ValueFn};
        use ros_launch_manifest_model::{CompareOp, PredicateContract, PredicateValueContract};
        let mut view = ContractView::default();
        for t in ["/avail", "/cmd"] {
            view.topics.insert(
                t.to_string(),
                TopicView {
                    msg_type: "x".into(),
                    ..Default::default()
                },
            );
        }
        view.fields = vec![
            ("/avail".into(), "ok".into()),
            ("/cmd".into(), "linear.x".into()),
        ];
        view.value_fns.insert(
            "s/avail_ok".into(),
            ValueFn {
                topics: vec!["/avail".into()],
                when: PredicateContract {
                    field: "ok".into(),
                    op: CompareOp::Equals,
                    value: PredicateValueContract::Bool(false),
                },
            },
        );
        view.modes.push(ModeWatch {
            key: "s/driving".into(),
            requires: vec![RequiredFn {
                members: vec!["/avail".into()],
                value_fn: Some("s/avail_ok".into()),
                ..Default::default()
            }],
            fallback: vec!["s/stopped".into()],
            ..Default::default()
        });
        let mut commands = std::collections::BTreeMap::new();
        commands.insert(
            "/cmd".to_string(),
            vec![PredicateContract {
                field: "linear.x".into(),
                op: CompareOp::Equals,
                value: PredicateValueContract::Int(0),
            }],
        );
        view.modes.push(ModeWatch {
            key: "s/stopped".into(),
            commands,
            bound_ms: Some(10.0),
            ..Default::default()
        });
        view
    }

    /// Phase 102 M2: a value function lost by value takes its mode down;
    /// the level it falls to commands `/cmd linear.x == 0` from its derived
    /// bound (10 ms) on. A message before the bound is not judged, one after
    /// it that breaks the predicate is `safe-state-violated` (once per
    /// entry), and silence with no declared consumer behaviour is
    /// `final-element-silent`. The mode coming back leaves the level.
    #[test]
    fn a_level_holds_its_commands_from_its_bound() {
        use crate::interception::{EventKind, InterceptionEvent};
        let view = level_view();
        let tmp = std::env::temp_dir().join(format!("play_launch_levels_{}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(Arc::new(view), EnforceMode::Warn, &tmp);
        let field = |t: u64, index: u8, kind: u8, bits: u64| InterceptionEvent {
            kind: EventKind::FieldValue,
            _pad: [index, kind, 0],
            topic_hash: 0,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: 1,
            monotonic_ns: t,
            cpu_ns: bits,
            tid: 0,
            payload_bytes: 0,
        };
        let ms = 1_000_000u64;
        let t0 = 1_000 * ms;
        re.observe(&field(t0, 0, 4, 1));
        assert_eq!(re.violation_count, 0, "available while ok is true");
        re.observe(&field(t0 + ms, 0, 4, 0));
        assert_eq!(re.violation_count, 1, "mode-availability: driving lost");
        // Before the bound a moving command is not judged.
        re.observe(&field(t0 + 5 * ms, 1, 1, 0.5f64.to_bits()));
        assert_eq!(re.violation_count, 1);
        // After it, it is, once per entry; a stopped command is fine.
        re.observe(&field(t0 + 20 * ms, 1, 1, 0.5f64.to_bits()));
        re.observe(&field(t0 + 25 * ms, 1, 1, 0.5f64.to_bits()));
        re.observe(&field(t0 + 30 * ms, 1, 1, 0.0f64.to_bits()));
        assert_eq!(re.violation_count, 2);
        // Silent for longer than 1 s (no cadence known), nothing declared.
        re.tick(t0 + 2_000 * ms);
        assert_eq!(re.violation_count, 3);
        re.flush();
        let log = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap();
        assert!(log.contains("safe-state-violated"), "{log}");
        assert!(
            log.contains("/cmd linear.x == 0, and a message carried 0.5"),
            "{log}"
        );
        assert!(log.contains("final-element-silent"), "{log}");
        // Back to ok: the mode is available and the level left.
        re.observe(&field(t0 + 2_100 * ms, 0, 4, 1));
        assert_eq!(re.violation_count, 4, "mode-availability: available again");
        re.observe(&field(t0 + 2_200 * ms, 1, 1, 0.5f64.to_bits()));
        assert_eq!(re.violation_count, 4, "no level active, nothing judged");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Register K27: a commanded topic whose external consumer states
    /// `on_silence.after` is judged against that silence, not ten median
    /// gaps, and past it the warning says the consumer took its own safe
    /// state.
    #[test]
    fn a_commanded_topics_silence_is_judged_against_on_silence_after() {
        use crate::interception::{EventKind, InterceptionEvent};
        let mut view = level_view();
        view.silence_after_ms.insert("/cmd".into(), 3_000.0);
        let tmp = std::env::temp_dir().join(format!("play_launch_k27_{}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(Arc::new(view), EnforceMode::Warn, &tmp);
        let field = |t: u64, index: u8, kind: u8, bits: u64| InterceptionEvent {
            kind: EventKind::FieldValue,
            _pad: [index, kind, 0],
            topic_hash: 0,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: 1,
            monotonic_ns: t,
            cpu_ns: bits,
            tid: 0,
            payload_bytes: 0,
        };
        let ms = 1_000_000u64;
        let t0 = 1_000 * ms;
        re.observe(&field(t0, 0, 4, 1));
        re.observe(&field(t0 + ms, 0, 4, 0));
        assert_eq!(re.violation_count, 1, "mode-availability: driving lost");
        // 2 s of silence is past the 1 s default, within the 3 s stated.
        re.tick(t0 + 2_000 * ms);
        assert_eq!(re.violation_count, 1);
        re.tick(t0 + 4_000 * ms);
        assert_eq!(re.violation_count, 2);
        re.flush();
        let log = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap();
        assert!(log.contains("final-element-silent"), "{log}");
        assert!(log.contains("on_silence.after (3000.00ms)"), "{log}");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Phase 102 M2: a publisher created on a commanded topic by any node
    /// but its arbiter is `arbiter-bypass`; on a monitored topic whose
    /// hazard names `insertion`, a node the contract does not name is that
    /// fault; and a stamp equal to the same publisher's previous one is
    /// `repetition`. Each reported once.
    #[test]
    fn publishers_and_stamps_are_judged_where_the_contract_asks() {
        use crate::{
            interception::{EventKind, InterceptionEvent},
            runtime_enforcement::view::{HazardWatch, ModeWatch, TopicView},
        };
        use ros_launch_manifest_model::{
            CompareOp, FaultKind, PredicateContract, PredicateValueContract,
        };
        let mut view = ContractView::default();
        view.topics.insert(
            "/cmd".to_string(),
            TopicView {
                msg_type: "x".into(),
                publishers: vec!["/gate/cmd".into()],
                ..Default::default()
            },
        );
        view.topics.insert(
            "/scan".to_string(),
            TopicView {
                msg_type: "x".into(),
                publishers: vec!["/lidar/scan".into()],
                ..Default::default()
            },
        );
        let mut commands = std::collections::BTreeMap::new();
        commands.insert(
            "/cmd".to_string(),
            vec![PredicateContract {
                field: "x".into(),
                op: CompareOp::Equals,
                value: PredicateValueContract::Int(0),
            }],
        );
        view.modes.push(ModeWatch {
            key: "s/stopped".into(),
            commands,
            ..Default::default()
        });
        view.hazards.push(HazardWatch {
            key: "s/blind".into(),
            guards: vec!["/scan".into()],
            sinks: vec![],
            ftti_ms: None,
            settle_ms: None,
            silence_ms: None,
            via_diagnostics: false,
            detectors: vec![],
            off_host_sinks: vec![],
        });
        view.hazard_classes.insert(
            "s/blind".into(),
            vec![FaultKind::Insertion, FaultKind::Repetition],
        );
        // Phase 102 E2: the same system, with resequencing asked for.
        let mut reseq_view = view.clone();
        reseq_view
            .hazard_classes
            .insert("s/blind".into(), vec![FaultKind::Resequencing]);
        let tmp = std::env::temp_dir().join(format!("play_launch_pubs_{}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(Arc::new(view), EnforceMode::Warn, &tmp);
        let ev = |kind: EventKind, topic: u64, handle: u64, stamp: u32| InterceptionEvent {
            kind,
            _pad: [0; 3],
            topic_hash: topic,
            stamp_sec: if matches!(kind, EventKind::Publish) {
                1
            } else {
                0
            },
            stamp_nanosec: stamp,
            handle,
            monotonic_ns: 1_000_000,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        };
        let (cmd, scan) = (fnv1a(b"/cmd"), fnv1a(b"/scan"));
        let owned = |re: &mut RuleEngine, node: &str, topic: u64, handle: u64| {
            re.observe(&ev(
                EventKind::EndpointOwner,
                fnv1a(node.as_bytes()),
                handle,
                0,
            ));
            re.observe(&ev(EventKind::PublisherInit, topic, handle, 0));
        };
        owned(&mut re, "/gate", cmd, 1);
        owned(&mut re, "/lidar", scan, 2);
        assert_eq!(re.violation_count, 0, "the declared publishers");
        owned(&mut re, "/teleop", cmd, 3);
        owned(&mut re, "/teleop", cmd, 4);
        assert_eq!(re.violation_count, 1, "arbiter-bypass, once");
        owned(&mut re, "/spoof", scan, 5);
        assert_eq!(re.violation_count, 2, "insertion");
        re.observe(&ev(EventKind::Publish, scan, 2, 10));
        re.observe(&ev(EventKind::Publish, scan, 2, 20));
        assert_eq!(re.violation_count, 2, "advancing stamps");
        re.observe(&ev(EventKind::Publish, scan, 2, 20));
        re.observe(&ev(EventKind::Publish, scan, 2, 20));
        assert_eq!(re.violation_count, 3, "repetition, once");
        re.observe(&ev(EventKind::Publish, scan, 2, 5));
        assert_eq!(re.violation_count, 3, "resequencing is not asked for");
        re.flush();
        let log = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap();
        assert!(log.contains("arbiter-bypass"), "{log}");
        assert!(log.contains("(insertion; declared: /lidar/scan)"), "{log}");
        assert!(log.contains("carried a repetition"), "{log}");
        let _ = std::fs::remove_dir_all(&tmp);

        // A stamp earlier than the publisher's previous one is resequencing
        // where the hazard names it; a repeated stamp is not judged there.
        let tmp2 = std::env::temp_dir().join(format!("play_launch_reseq_{}", std::process::id()));
        std::fs::create_dir_all(&tmp2).unwrap();
        let mut re = RuleEngine::new(Arc::new(reseq_view), EnforceMode::Warn, &tmp2);
        owned(&mut re, "/lidar", scan, 2);
        re.observe(&ev(EventKind::Publish, scan, 2, 10));
        re.observe(&ev(EventKind::Publish, scan, 2, 20));
        re.observe(&ev(EventKind::Publish, scan, 2, 20));
        assert_eq!(re.violation_count, 0, "repetition is not asked for");
        re.observe(&ev(EventKind::Publish, scan, 2, 5));
        assert_eq!(re.violation_count, 1, "resequencing");
        re.flush();
        let log = std::fs::read_to_string(tmp2.join("runtime_violations.jsonl")).unwrap();
        assert!(log.contains("resequencing"), "{log}");
        let _ = std::fs::remove_dir_all(&tmp2);
    }

    /// rlm v0.3.18 (#4, #5): a level that `requires_lost` the scan is
    /// selected only while the scan is lost, and its exit, when the scan is
    /// back, re-enters the level above it.
    #[test]
    fn a_level_after_a_loss_is_selected_by_it_and_its_exit_reenters_above() {
        use crate::{
            interception::{EventKind, InterceptionEvent},
            runtime_enforcement::view::{ExitWatch, HazardWatch, ModeWatch, RequiredFn, TopicView},
        };
        let mut view = ContractView::default();
        for t in ["/scan", "/odd"] {
            view.topics.insert(
                t.to_string(),
                TopicView {
                    msg_type: "x".into(),
                    ..Default::default()
                },
            );
            view.hazards.push(HazardWatch {
                key: format!("lost{t}"),
                guards: vec![t.into()],
                silence_ms: Some(100.0),
                ..Default::default()
            });
        }
        let scan = || RequiredFn::topics(vec!["/scan".into()]);
        view.modes.push(ModeWatch {
            key: "driving".into(),
            requires: vec![scan(), RequiredFn::topics(vec!["/odd".into()])],
            fallback: vec!["constrained".into(), "hold".into(), "stopped".into()],
            ..Default::default()
        });
        view.modes.push(ModeWatch {
            key: "constrained".into(),
            requires: vec![scan()],
            ..Default::default()
        });
        view.modes.push(ModeWatch {
            key: "hold".into(),
            requires_lost: vec![scan()],
            exit: Some(ExitWatch {
                holds: scan(),
                to: "constrained".into(),
            }),
            ..Default::default()
        });
        view.modes.push(ModeWatch {
            key: "stopped".into(),
            ..Default::default()
        });
        let run = |silent: &[&str], tag: &str| {
            let tmp =
                std::env::temp_dir().join(format!("play_launch_lost_{tag}_{}", std::process::id()));
            std::fs::create_dir_all(&tmp).unwrap();
            let mut re = RuleEngine::new(Arc::new(view.clone()), EnforceMode::Warn, &tmp);
            let ev = |t: u64, topic: &str, stamp: u32| InterceptionEvent {
                kind: EventKind::Publish,
                _pad: [0; 3],
                topic_hash: fnv1a(topic.as_bytes()),
                stamp_sec: 1,
                stamp_nanosec: stamp,
                handle: 1,
                monotonic_ns: t,
                cpu_ns: 0,
                tid: 1,
                payload_bytes: 0,
            };
            for i in 0..10u64 {
                for t in ["/scan", "/odd"] {
                    re.observe(&ev(1_000_000_000 + i * 20_000_000, t, 100 + i as u32));
                }
            }
            let last = 1_000_000_000 + 9 * 20_000_000;
            // Only the topics not named silent go on.
            for k in 1..10u64 {
                for t in ["/scan", "/odd"].iter().filter(|t| !silent.contains(t)) {
                    re.observe(&ev(last + k * 20_000_000, t, 200 + k as u32));
                }
            }
            re.tick(last + 200_000_000);
            (re, tmp, last)
        };
        // The ODD lost, the scan alive: `hold` is never available.
        let (mut re, tmp, _) = run(&["/odd"], "odd");
        re.flush();
        let log = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap();
        assert!(
            log.contains("mode 'driving': LOST — falling to 'constrained'"),
            "{log}"
        );
        let _ = std::fs::remove_dir_all(&tmp);
        // Both lost: `constrained` needs the scan, `hold` needs it LOST.
        let (mut re, tmp, last) = run(&["/odd", "/scan"], "both");
        assert!(re.levels.active.contains_key("hold"));
        // The scan comes back, the ODD does not: hold's exit re-enters
        // `constrained`, the level above it.
        re.observe(&InterceptionEvent {
            kind: EventKind::Publish,
            _pad: [0; 3],
            topic_hash: fnv1a(b"/scan"),
            stamp_sec: 2,
            stamp_nanosec: 0,
            handle: 1,
            monotonic_ns: last + 300_000_000,
            cpu_ns: 0,
            tid: 1,
            payload_bytes: 0,
        });
        assert!(!re.levels.active.contains_key("hold"));
        assert!(re.levels.active.contains_key("constrained"));
        re.flush();
        let log = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap();
        assert!(
            log.contains("mode 'driving': LOST — falling to 'hold'"),
            "{log}"
        );
        assert!(
            log.contains("mode 'hold': its exit holds -- re-entering 'constrained'"),
            "{log}"
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// rlm v0.3.18 (#6): a level's own deadline, judged on the first
    /// provenance-free publish on its output after the fault, plus its
    /// settle: 80 ms + 10 ms against 50 ms is `level-within`.
    #[test]
    fn a_level_is_judged_against_its_own_within() {
        use crate::{
            interception::{EventKind, InterceptionEvent},
            runtime_enforcement::view::{HazardWatch, LevelDeadline, TopicView},
        };
        let mut view = ContractView::default();
        for t in ["/scan", "/hold_cmd"] {
            view.topics.insert(
                t.to_string(),
                TopicView {
                    msg_type: "x".into(),
                    ..Default::default()
                },
            );
        }
        view.hazards.push(HazardWatch {
            key: "hpc_loss".into(),
            guards: vec!["/scan".into()],
            sinks: vec!["/hold_cmd".into()],
            ftti_ms: Some(5000.0),
            silence_ms: Some(100.0),
            ..Default::default()
        });
        view.level_deadlines.insert(
            "hpc_loss".into(),
            vec![LevelDeadline {
                level: "hold".into(),
                outputs: vec!["/hold_cmd".into()],
                within_ms: 50.0,
                settle_ms: Some(10.0),
            }],
        );
        let tmp = std::env::temp_dir().join(format!("play_launch_within_{}", std::process::id()));
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(Arc::new(view), EnforceMode::Warn, &tmp);
        let ev = |t: u64, topic: &[u8], stamp: u32| InterceptionEvent {
            kind: EventKind::Publish,
            _pad: [0; 3],
            topic_hash: fnv1a(topic),
            stamp_sec: 1,
            stamp_nanosec: stamp,
            handle: 1,
            monotonic_ns: t,
            cpu_ns: 0,
            tid: 1,
            payload_bytes: 0,
        };
        for i in 0..10u64 {
            re.observe(&ev(
                1_000_000_000 + i * 20_000_000,
                b"/scan",
                100 + i as u32,
            ));
        }
        let last = 1_000_000_000 + 9 * 20_000_000;
        re.observe(&ev(last + 80_000_000, b"/hold_cmd", 999_999));
        re.tick(last + 120_000_000);
        re.flush();
        let log = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap();
        assert!(log.contains("level-within"), "{log}");
        assert!(
            log.contains(
                "level 'hold' entered on '/hold_cmd' 80.00ms after '/scan' went silent; \
                 + settle 10.00ms = 90.00ms -- EXCEEDS its within 50.00ms"
            ),
            "{log}"
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    // ── contract-semantics 4.3 as traces (stage F4) ─────────────────────
    //
    // Each test feeds a synthetic trace to the engine and checks the
    // verdict the key's definition gives on that trace.

    fn trace_engine(view: ContractView, tag: &str) -> (RuleEngine, std::path::PathBuf) {
        let tmp = std::env::temp_dir().join(format!("play_launch_f4_{tag}_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        (
            RuleEngine::new(Arc::new(view), EnforceMode::Warn, &tmp),
            tmp,
        )
    }

    fn ev(
        kind: crate::interception::EventKind,
        topic: &str,
        handle: u64,
        t_ms: u64,
        stamp: u32,
    ) -> crate::interception::InterceptionEvent {
        crate::interception::InterceptionEvent {
            kind,
            _pad: [0; 3],
            topic_hash: fnv1a(topic.as_bytes()),
            stamp_sec: if stamp == 0 { 0 } else { 1 },
            stamp_nanosec: stamp,
            handle,
            monotonic_ns: t_ms * 1_000_000,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }

    fn violations(re: &mut RuleEngine, tmp: &std::path::Path) -> String {
        re.flush();
        let out = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap_or_default();
        LAST_VIOLATIONS.with(|l| l.borrow_mut().clone_from(&out));
        out
    }

    std::thread_local! {
        /// What the last [`violations`] call read, for the breach check of
        /// `rlm_trace_conformance`.
        static LAST_VIOLATIONS: std::cell::RefCell<String> = const {
            std::cell::RefCell::new(String::new())
        };
    }

    /// The earliest `breach_ns` among the violations of `rule` in `out`.
    fn first_breach_ns(out: &str, rule: &str) -> Option<u64> {
        out.lines()
            .filter_map(|l| serde_json::from_str::<serde_json::Value>(l).ok())
            .filter(|v| v["rule_id"].as_str().is_some_and(|r| r.starts_with(rule)))
            .filter_map(|v| v["breach_ns"].as_u64())
            .min()
    }

    /// #99 step 3: `max_outage` and `availability` across a link with a
    /// stated clock offset ε agree with rlm's definition (`judge_trace`,
    /// `breach`) on every trace of a sweep: one take moved through surely
    /// on time, undecided (within ε of `max_latency`) and surely late, at
    /// each position, with and without a later recovery.
    #[test]
    fn outage_and_availability_take_the_clock_offset_as_rlm_defines() {
        use ros_launch_manifest_check::conformance::{
            SubTrace, TraceCheck, Verdict, breach, judge_trace,
        };
        let mut seen = std::collections::BTreeSet::new();
        let mut cases = 0;
        for slow in 0..6usize {
            for latency in [5u64, 8, 9, 11, 12, 13] {
                for gap_after in [false, true] {
                    let publish_at_ms: Vec<u64> = (0..6).map(|k| k * 100).collect();
                    let latency_ms: Vec<Option<u64>> = (0..6)
                        .map(|k| {
                            if gap_after && k == slow + 1 {
                                None
                            } else if k == slow {
                                Some(latency)
                            } else {
                                Some(5)
                            }
                        })
                        .collect();
                    let trace = SubTrace {
                        endpoint: "/s/in".into(),
                        max_latency_ms: Some(10.0),
                        max_outage_ms: Some(150.0),
                        allowance_ms: None,
                        synced: false,
                        clock_offset_ms: Some(2.0),
                        active_ms: vec![(0, 700)],
                        publish_at_ms,
                        latency_ms,
                        end_ms: 700,
                    };
                    let checks = [
                        ("outage", TraceCheck::Outage(trace.clone())),
                        (
                            "availability",
                            TraceCheck::Availability {
                                trace,
                                min: 0.75,
                                over_ms: 400.0,
                            },
                        ),
                    ];
                    for (rule, check) in checks {
                        cases += 1;
                        let want = judge_trace(&check);
                        seen.insert(format!("{want:?}"));
                        let tag = format!("eps_{rule}_{slow}_{latency}_{gap_after}");
                        let out = match &check {
                            TraceCheck::Outage(t) => run_sub_trace(t, None, false, &tag),
                            TraceCheck::Availability {
                                trace,
                                min,
                                over_ms,
                                ..
                            } => run_sub_trace(trace, Some((*min, *over_ms)), false, &tag),
                            _ => unreachable!(),
                        };
                        let have = if out.contains(&format!("{rule}-runtime")) {
                            Verdict::Violated
                        } else if out.contains(&format!("{rule}-unverified")) {
                            Verdict::Unverified
                        } else {
                            Verdict::Holds
                        };
                        assert_eq!(have, want, "{tag}: {out}");
                        if let Some(b) = breach(&check) {
                            let at = first_breach_ns(
                                &LAST_VIOLATIONS.with(|l| l.borrow().clone()),
                                &format!("{rule}-runtime"),
                            );
                            assert_eq!(at, Some((b.at_ms * 1e6).round() as u64), "{tag}: {out}");
                        }
                    }
                }
            }
        }
        // The sweep reaches all three verdicts, or it proves nothing.
        assert_eq!(seen.len(), 3, "{seen:?} over {cases} traces");
    }

    /// Topic `/t`, published by `/p/out`, taken by `/s/in` with `t`.
    fn sub_view(t: view::SubTransmission, lossless: bool) -> ContractView {
        let mut view = ContractView::default();
        view.topics.insert(
            "/t".into(),
            view::TopicView {
                msg_type: "std_msgs/msg/Header".into(),
                publishers: vec!["/p/out".into()],
                subscribers: vec!["/s/in".into()],
                lossless,
            },
        );
        view.sub_transmission.insert("/s/in".into(), t);
        view
    }

    fn transmission(latency_ms: Option<f64>, outage_ms: Option<f64>) -> view::SubTransmission {
        view::SubTransmission {
            max_latency_ms: latency_ms,
            max_outage_ms: outage_ms,
            availability: None,
            synced: true,
            ..Default::default()
        }
    }

    /// #327: a take past its subscriber's `max_latency` is `late-take`,
    /// noted once as information with its latency and never a violation;
    /// a take within the bound notes nothing.
    #[test]
    fn a_late_take_is_noted_never_a_violation() {
        use crate::interception::EventKind::{Publish, SubscriptionInit, Take};
        let run = |late_ms: u64, tag: &str| {
            let (mut re, tmp) = trace_engine(sub_view(transmission(Some(10.0), None), false), tag);
            re.observe(&ev(SubscriptionInit, "/t", 9, 0, 0));
            re.observe(&ev(Publish, "/t", 1, 100, 1));
            re.observe(&ev(Take, "/t", 9, 105, 1));
            re.observe(&ev(Publish, "/t", 1, 200, 2));
            re.observe(&ev(Take, "/t", 9, 200 + late_ms, 2));
            // A take read before its publish is held, then timed.
            re.observe(&ev(Take, "/t", 9, 300 + late_ms, 3));
            re.observe(&ev(Publish, "/t", 1, 300, 3));
            re.all_read = true;
            re.tick((400 + late_ms) * 1_000_000);
            let out = violations(&mut re, &tmp);
            let noted = re
                .seen
                .keys()
                .any(|(r, s)| r == "late-take" && s == "/s/in");
            let summed = re
                .late
                .values()
                .map(|t| (t.over, t.timed))
                .next()
                .unwrap_or_default();
            let _ = std::fs::remove_dir_all(&tmp);
            (out, noted, summed)
        };
        let (out, noted, summed) = run(15, "late_take");
        assert!(noted, "the late take is noted");
        assert_eq!(summed, (2, 3), "two of three timed takes were late");
        assert!(!out.contains("late-take"), "never a violation: {out}");
        let (_, noted, summed) = run(5, "late_take_none");
        assert!(!noted, "a take within max_latency notes nothing");
        assert_eq!(summed, (0, 3));
    }

    /// #349: a type without a stamp is timed by its sample id where the
    /// take has one. Takes 30 ms after their publish against a 10 ms
    /// `max_latency` are late, so none is on time for a 150 ms
    /// `max_outage` and the subscription is in an outage, and the late
    /// take is noted. The same takes with no sample number (Cyclone DDS)
    /// cannot be timed: every one counts as on time, there is no outage,
    /// and the log says the bound is unverified. Negative control: on-time
    /// takes by sample id give no outage and no late take.
    #[test]
    fn an_unstamped_take_is_timed_by_its_sample_id() {
        use crate::interception::{
            EventKind::{Publish, SubscriptionInit, Take},
            sample::{SampleTag, Status},
        };
        let id = |seq: u32| SampleTag {
            status: Status::Identified,
            gid32: 7,
            seq,
        };
        let none = SampleTag {
            status: Status::NoSequence,
            gid32: 0,
            seq: 0,
        };
        let run = |delay_ms: u64, numbered: bool, tag: &str| {
            let (mut re, tmp) =
                trace_engine(sub_view(transmission(Some(10.0), Some(150.0)), false), tag);
            re.observe(&ev(SubscriptionInit, "/t", 9, 0, 0));
            for n in 1..=10u32 {
                let at = u64::from(n) * 100;
                let pub_tag = if numbered { id(n) } else { none };
                let take_tag = if numbered { id(n) } else { none };
                re.observe_tagged(&ev(Publish, "/t", 1, at, 0), Some(pub_tag));
                re.observe_tagged(&ev(Take, "/t", 9, at + delay_ms, 0), Some(take_tag));
            }
            re.all_read = true;
            // Before the last take's interval could pass `max_outage`.
            re.tick(1_100 * 1_000_000);
            let out = violations(&mut re, &tmp);
            let seen: Vec<String> = re.seen.keys().map(|(r, _)| r.clone()).collect();
            let _ = std::fs::remove_dir_all(&tmp);
            (out, seen)
        };
        let (out, seen) = run(30, true, "unstamped_late");
        assert!(
            out.contains("outage-runtime"),
            "late takes are not on time: {out}"
        );
        assert!(seen.iter().any(|r| r == "late-take"), "{seen:?}");
        let (out, seen) = run(30, false, "unstamped_unnumbered");
        assert!(
            !out.contains("outage-runtime"),
            "an untimed take counts as on time: {out}"
        );
        assert!(
            seen.iter().any(|r| r == "max-latency-unverified"),
            "{seen:?}"
        );
        assert!(!seen.iter().any(|r| r == "late-take"), "{seen:?}");
        let (out, seen) = run(5, true, "unstamped_on_time");
        assert!(!out.contains("outage-runtime"), "{out}");
        assert!(
            !seen
                .iter()
                .any(|r| r == "late-take" || r == "max-latency-unverified"),
            "{seen:?}"
        );
    }

    /// A subscription whose topic has an intra-process publisher in its
    /// own container is unverified, never an outage (#95); one whose
    /// intra-process publisher is in another container is still judged.
    #[test]
    fn an_intra_process_subscription_in_the_publishers_container_is_not_judged() {
        use crate::interception::EventKind::{EndpointOwner, SubscriptionInit};
        let run = |pub_container: &str, tag: &str| {
            let v = sub_view(transmission(None, Some(50.0)), false);
            let (re, tmp) = trace_engine(v, tag);
            let mut re = re.with_intra_process(HashMap::from([
                ("/p".to_string(), pub_container.to_string()),
                ("/s".to_string(), "/c".to_string()),
            ]));
            re.observe(&ev(EndpointOwner, "/s", 9, 0, 0));
            re.observe(&ev(SubscriptionInit, "/t", 9, 0, 0));
            re.tick(200 * 1_000_000);
            let out = violations(&mut re, &tmp);
            let _ = std::fs::remove_dir_all(&tmp);
            out
        };
        let same = run("/c", "ipc_same");
        assert!(!same.contains("outage-runtime"), "{same}");
        let other = run("/d", "ipc_other");
        assert!(other.contains("outage-runtime"), "{other}");
    }

    /// #364 W1: an event chain whose input a subscriber in the publisher's
    /// container takes over intra-process is reported once as
    /// `latency-unverified`, naming the input, with no event at all; one
    /// whose intra-process publisher is in another container is not.
    #[test]
    fn a_chain_with_an_intra_process_input_is_unverified_from_the_start() {
        let view = || {
            let mut v = ContractView::default();
            for (t, p, s) in [("/in", "/p/out", "/s/in"), ("/out", "/s/out", "/q/in")] {
                v.topics.insert(
                    t.into(),
                    view::TopicView {
                        msg_type: "sensor_msgs/msg/PointCloud2".into(),
                        publishers: vec![p.into()],
                        subscribers: vec![s.into()],
                        lossless: false,
                    },
                );
            }
            v.scope_paths.push(view::ScopePathView {
                name: "cloud_to_objects".into(),
                input_topics: vec!["/in".into()],
                output_topics: vec!["/out".into()],
                max_latency_ms: Some(100.0),
                max_jitter_ms: None,
                miss: None,
                earliest: false,
            });
            v
        };
        let key = (
            "latency-unverified".to_string(),
            "cloud_to_objects".to_string(),
        );
        let run = |pub_container: &str, tag: &str| {
            let (re, tmp) = trace_engine(view(), tag);
            let re = re.with_intra_process(HashMap::from([
                ("/p".to_string(), pub_container.to_string()),
                ("/s".to_string(), "/c".to_string()),
            ]));
            let _ = std::fs::remove_dir_all(&tmp);
            re
        };
        assert!(run("/c", "ipc_chain_same").seen.contains_key(&key));
        // Negative control: the publisher is in another container, so the
        // input goes through rcl and the chain is judged as before.
        assert!(!run("/d", "ipc_chain_other").seen.contains_key(&key));
        // Negative controls: the subscriber loads without
        // use_intra_process_comms (absent from the map), and `isolated`
        // (the map is empty: each composable is its own process).
        let with = |nodes: HashMap<String, String>, tag: &str| {
            let (re, tmp) = trace_engine(view(), tag);
            let re = re.with_intra_process(nodes);
            let _ = std::fs::remove_dir_all(&tmp);
            re
        };
        let one_end = HashMap::from([("/p".to_string(), "/c".to_string())]);
        assert!(!with(one_end, "ipc_chain_one_end").seen.contains_key(&key));
        assert!(
            !with(HashMap::new(), "ipc_chain_isolated")
                .seen
                .contains_key(&key)
        );
    }

    /// #364 W2: a subscription fed in process that rclcpp's tracepoints bind
    /// is judged on its intra-process deliveries: deliveries within its
    /// `max_outage` report nothing, and a silence past it is an outage.
    /// Never bound (tracetools silent), it is unverified after the bind
    /// wait and never an outage.
    #[test]
    fn an_intra_process_subscription_is_judged_once_its_tracepoints_bind_it() {
        use crate::interception::EventKind::{
            EndpointOwner, IntraBind, IntraEnqueue, IntraTake, IntraWithdraw, SubscriptionInit,
        };
        let run = |bind: bool, deliver_until_ms: u64, tag: &str| {
            let v = sub_view(transmission(Some(20.0), Some(50.0)), false);
            let (re, tmp) = trace_engine(v, tag);
            let mut re = re.with_intra_process(HashMap::from([
                ("/p".to_string(), "/c".to_string()),
                ("/s".to_string(), "/c".to_string()),
            ]));
            re.observe(&ev(EndpointOwner, "/s", 9, 0, 0));
            re.observe(&ev(SubscriptionInit, "/t", 9, 0, 0));
            if bind {
                // With its guard condition (`stamp_nanosec` = 1).
                re.observe(&ev(IntraBind, "/t", 9, 0, 1));
            }
            let mut t = 10;
            while t <= deliver_until_ms {
                re.observe(&ev(IntraEnqueue, "/t", 9, t, 0));
                // A re-trigger, withdrawn: not a message.
                re.observe(&ev(IntraEnqueue, "/t", 9, t + 1, 0));
                let mut w = ev(IntraWithdraw, "/t", 9, t + 2, 0);
                let ns = (t + 1) * 1_000_000;
                (w.stamp_sec, w.stamp_nanosec) = ((ns >> 32) as i32, ns as u32);
                re.observe(&w);
                re.observe(&ev(IntraTake, "/t", 9, t + 2, 0));
                re.tick((t + 3) * 1_000_000);
                t += 20;
            }
            re.tick(2_000 * 1_000_000);
            let out = violations(&mut re, &tmp);
            let unverified = re
                .seen
                .keys()
                .any(|(rule, _)| rule == "intra-process-unverified");
            let _ = std::fs::remove_dir_all(&tmp);
            (out, unverified)
        };
        // Bound and delivering throughout: no outage, not unverified.
        let (out, unverified) = run(true, 1_990, "intra_bound_ok");
        assert!(!out.contains("outage-runtime"), "{out}");
        assert!(!unverified);
        // Bound, then silent from 500 ms: an outage (it is judged).
        let (out, _) = run(true, 500, "intra_bound_silent");
        assert!(out.contains("outage-runtime"), "{out}");
        // Bound without its guard condition: said once, and its deliveries
        // still keep it from an outage.
        {
            let v = sub_view(transmission(Some(20.0), Some(50.0)), false);
            let (re, tmp) = trace_engine(v, "intra_no_gc");
            let mut re = re.with_intra_process(HashMap::from([
                ("/p".to_string(), "/c".to_string()),
                ("/s".to_string(), "/c".to_string()),
            ]));
            re.observe(&ev(EndpointOwner, "/s", 9, 0, 0));
            re.observe(&ev(SubscriptionInit, "/t", 9, 0, 0));
            let mut bind = ev(IntraBind, "/t", 9, 0, 0);
            bind.stamp_nanosec = 0;
            re.observe(&bind);
            assert!(
                re.seen
                    .keys()
                    .any(|(rule, _)| rule == "intra-process-handover-unverified")
            );
            for t in (10..1_000).step_by(20) {
                re.observe(&ev(IntraTake, "/t", 9, t, 0));
                re.tick((t + 1) * 1_000_000);
            }
            let out = violations(&mut re, &tmp);
            let _ = std::fs::remove_dir_all(&tmp);
            assert!(!out.contains("outage-runtime"), "{out}");
        }
        // Never bound: unverified, never an outage.
        let (out, unverified) = run(false, 0, "intra_unbound");
        assert!(!out.contains("outage-runtime"), "{out}");
        assert!(unverified, "a dead tracetools is said, never silence");
    }

    /// `depends-on-runtime` (rlm v0.3.48, #259): a node's first delta frame
    /// before any key frame is unusable once key frames exist; before they
    /// exist it is `depends-on-unverified`, a log line.
    #[test]
    fn a_dependent_sample_taken_before_any_of_its_topic_is_reported() {
        use crate::interception::EventKind::{EndpointOwner, Publish, SubscriptionInit, Take};
        let view = || {
            let mut view = ContractView::default();
            for t in ["/key", "/delta"] {
                view.topics.insert(
                    t.into(),
                    view::TopicView {
                        msg_type: "sensor_msgs/msg/CompressedImage".into(),
                        publishers: vec![format!("/cam{t}")],
                        subscribers: vec![format!("/viewer{t}")],
                        lossless: false,
                    },
                );
            }
            view.depends_on.insert("/delta".into(), "/key".into());
            view
        };
        // The viewer's two subscriptions, handles 1 (key) and 2 (delta).
        let viewer = |re: &mut RuleEngine| {
            for (t, h) in [("/key", 1), ("/delta", 2)] {
                re.observe(&ev(EndpointOwner, "/viewer", h, 0, 0));
                re.observe(&ev(SubscriptionInit, t, h, 0, 0));
            }
        };
        let run = |tag: &str, steps: &dyn Fn(&mut RuleEngine)| {
            let (mut re, tmp) = trace_engine(view(), tag);
            viewer(&mut re);
            steps(&mut re);
            let out = violations(&mut re, &tmp);
            let _ = std::fs::remove_dir_all(&tmp);
            (out, re)
        };
        // A key frame is published, and the viewer takes a delta first.
        let (out, _) = run("dep_bad", &|re| {
            re.observe(&ev(Publish, "/key", 10, 5, 0));
            re.observe(&ev(Take, "/delta", 2, 10, 0));
        });
        assert!(out.contains("depends-on-runtime"), "{out}");
        // Negative control: it takes the key frame first.
        let (out, _) = run("dep_ok", &|re| {
            re.observe(&ev(Publish, "/key", 10, 5, 0));
            re.observe(&ev(Take, "/key", 1, 8, 0));
            re.observe(&ev(Take, "/delta", 2, 10, 0));
        });
        assert!(!out.contains("depends-on"), "{out}");
        // No key frame sent yet: unverified, never a violation.
        let (out, re) = run("dep_unverified", &|re| {
            re.observe(&ev(Take, "/delta", 2, 10, 0));
        });
        assert!(!out.contains("depends-on-runtime"), "{out}");
        assert!(
            re.seen
                .contains_key(&("depends-on-unverified".to_string(), "/delta".to_string()))
        );
        // Key frames sent before the viewer's subscriptions exist, then a
        // delta: its key subscription was not there to take them, so this
        // is unverified, never a violation.
        let (mut re, tmp) = trace_engine(view(), "dep_early_key");
        re.observe(&ev(Publish, "/key", 10, 5, 0));
        for (t, h) in [("/key", 1), ("/delta", 2)] {
            re.observe(&ev(EndpointOwner, "/viewer", h, 20, 0));
            re.observe(&ev(SubscriptionInit, t, h, 20, 0));
        }
        re.observe(&ev(Take, "/delta", 2, 30, 0));
        let out = violations(&mut re, &tmp);
        let _ = std::fs::remove_dir_all(&tmp);
        assert!(!out.contains("depends-on-runtime"), "{out}");
        assert!(
            re.seen
                .contains_key(&("depends-on-unverified".to_string(), "/delta".to_string()))
        );
    }

    /// `chain-outage-runtime` (#269): the end keeps taking a stamp the
    /// input sent long ago (a republished cache) while the input sends new
    /// ones: an outage of fresh data, though the end takes on time. Taking
    /// each new stamp is clean.
    #[test]
    fn an_end_taking_only_stale_data_is_a_chain_outage() {
        use crate::interception::EventKind::{EndpointOwner, Publish, SubscriptionInit, Take};
        let view = || {
            let mut view = ContractView::default();
            for (t, p, s) in [
                ("/in", "/src/out", "/mid/in"),
                ("/out", "/mid/out", "/end/in"),
            ] {
                view.topics.insert(
                    t.into(),
                    view::TopicView {
                        msg_type: "std_msgs/msg/Header".into(),
                        publishers: vec![p.into()],
                        subscribers: vec![s.into()],
                        lossless: false,
                    },
                );
            }
            view.sub_transmission.insert(
                "/end/in".into(),
                view::SubTransmission {
                    max_outage_ms: Some(50.0),
                    ..Default::default()
                },
            );
            view.scope_paths.push(view::ScopePathView {
                name: "c".into(),
                input_topics: vec!["/in".into()],
                output_topics: vec!["/out".into()],
                max_latency_ms: None,
                max_jitter_ms: None,
                miss: None,
                earliest: false,
            });
            view
        };
        let run = |tag: &str, fresh: bool| {
            let (mut re, tmp) = trace_engine(view(), tag);
            re.observe(&ev(EndpointOwner, "/end", 9, 0, 0));
            re.observe(&ev(SubscriptionInit, "/out", 9, 0, 0));
            for k in 1..=8u32 {
                let at = k as u64 * 10;
                re.observe(&ev(Publish, "/in", 1, at, k));
                // The end takes the newest stamp, or keeps stamp 1.
                re.observe(&ev(Take, "/out", 9, at + 2, if fresh { k } else { 1 }));
                re.tick((at + 3) * 1_000_000);
            }
            let out = violations(&mut re, &tmp);
            let _ = std::fs::remove_dir_all(&tmp);
            out
        };
        let stale = run("chain_outage_stale", false);
        assert!(stale.contains("chain-outage-runtime"), "{stale}");
        let fresh = run("chain_outage_fresh", true);
        assert!(!fresh.contains("chain-outage"), "{fresh}");
    }

    /// `source-latency-runtime` (rlm v0.3.55): a publish's age from its
    /// stamp, on the wall clock, against the publisher's `source_latency`.
    #[test]
    fn a_publish_older_than_its_source_latency_is_reported() {
        use crate::interception::EventKind::Publish;
        let mut view = sub_view(view::SubTransmission::default(), false);
        view.pub_source_latency_ms.insert("/p/out".into(), 4.0);
        let (mut re, tmp) = trace_engine(view, "srclat");
        // Stamp k is 1 s + k ns; publish at `at` ms. Choose the offset so
        // that a publish's age is exactly `age` ms.
        let set_age = |re: &mut RuleEngine, stamp: u32, at_ms: u64, age_ms: i128| {
            re.realtime_offset_ns =
                1_000_000_000 + stamp as i128 - at_ms as i128 * 1_000_000 + age_ms * 1_000_000;
        };
        set_age(&mut re, 1, 100, 3);
        re.observe(&ev(Publish, "/t", 1, 100, 1));
        assert!(!violations(&mut re, &tmp).contains("source-latency-runtime"));
        set_age(&mut re, 2, 110, 6);
        re.observe(&ev(Publish, "/t", 1, 110, 2));
        let out = violations(&mut re, &tmp);
        assert!(out.contains("source-latency-runtime"), "{out}");
        assert!(out.contains("6.00 ms"), "{out}");
        let _ = std::fs::remove_dir_all(&tmp);

        // A stamp that is not wall-clock time (sim time) is not judged.
        let mut view = sub_view(view::SubTransmission::default(), false);
        view.pub_source_latency_ms.insert("/p/out".into(), 4.0);
        let (mut re, tmp) = trace_engine(view, "srclat_sim");
        re.realtime_offset_ns = 1_800_000_000_000_000_000;
        re.observe(&ev(Publish, "/t", 1, 100, 1));
        assert!(!violations(&mut re, &tmp).contains("source-latency-runtime"));
        assert!(
            re.seen
                .keys()
                .any(|(r, _)| r == "source-latency-unverified")
        );
        let _ = std::fs::remove_dir_all(&tmp);

        // Nor is a message with no stamp.
        let mut view = sub_view(view::SubTransmission::default(), false);
        view.pub_source_latency_ms.insert("/p/out".into(), 4.0);
        let (mut re, tmp) = trace_engine(view, "srclat_nostamp");
        re.observe(&ev(Publish, "/t", 1, 100, 0));
        assert!(!violations(&mut re, &tmp).contains("source-latency-runtime"));
        assert!(
            re.seen
                .keys()
                .any(|(r, _)| r == "source-latency-unverified")
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// `publish-age-runtime` (rlm v0.3.55): a take is judged by its
    /// sample's PUBLISH instant minus its stamp, never by the take's own
    /// time, which also holds `max_latency`'s span. A take read before its
    /// publish waits for it; one whose publish is never read, a message
    /// with no stamp and a stamp that is not wall-clock time are
    /// unverified, never passed and never a violation.
    #[test]
    fn a_take_is_judged_by_the_publish_age_of_its_sample() {
        use crate::interception::EventKind::{Publish, Take};
        let view_with = |ms: f64| {
            let mut view = sub_view(view::SubTransmission::default(), false);
            view.sub_publish_age_ms.insert("/s/in".into(), ms);
            view
        };
        // Stamp k is 1 s + k ns. Publish at `at_ms` with age `age_ms`.
        let set_age = |re: &mut RuleEngine, stamp: u32, at_ms: u64, age_ms: i128| {
            re.realtime_offset_ns =
                1_000_000_000 + stamp as i128 - at_ms as i128 * 1_000_000 + age_ms * 1_000_000;
        };

        // A fresh sample taken late: its publish age (3 ms) is within 4 ms,
        // although the take is 50 ms after the publish.
        let (mut re, tmp) = trace_engine(view_with(4.0), "pubage_fresh");
        set_age(&mut re, 1, 100, 3);
        re.observe(&ev(Publish, "/t", 1, 100, 1));
        re.observe(&ev(Take, "/t", 2, 150, 1));
        re.tick(150 * 1_000_000);
        assert!(!violations(&mut re, &tmp).contains("publish-age-runtime"));
        let _ = std::fs::remove_dir_all(&tmp);

        // A stale sample, its take read before its publish: held, then
        // judged when the publish is read.
        let (mut re, tmp) = trace_engine(view_with(4.0), "pubage_stale");
        set_age(&mut re, 2, 110, 6);
        re.observe(&ev(Take, "/t", 2, 111, 2));
        assert!(!violations(&mut re, &tmp).contains("publish-age-runtime"));
        re.observe(&ev(Publish, "/t", 1, 110, 2));
        let out = violations(&mut re, &tmp);
        assert!(out.contains("publish-age-runtime"), "{out}");
        assert!(out.contains("6.00 ms") && out.contains("/s/in"), "{out}");
        let _ = std::fs::remove_dir_all(&tmp);

        // A take whose publish is never read is counted, not judged: no
        // note until the end of the run.
        let (mut re, tmp) = trace_engine(view_with(4.0), "pubage_unseen_mid");
        re.observe(&ev(Take, "/t", 2, 101, 3));
        re.tick(3_000 * 1_000_000);
        assert!(!re.seen.keys().any(|(r, _)| r == "publish-age-unverified"));
        assert_eq!(re.publish_age.tally["/s/in"].unmatched, 1);
        let _ = std::fs::remove_dir_all(&tmp);

        // The publish map keeps the latest stamps across its capacity: a
        // take of a stamp published just before the 513th still matches.
        let (mut re, tmp) = trace_engine(view_with(4.0), "pubage_evict");
        set_age(&mut re, 512, 100, 1);
        for k in 1..=512u32 {
            re.observe(&ev(Publish, "/t", 1, 100, k));
        }
        re.observe(&ev(Publish, "/t", 1, 100, 513));
        re.observe(&ev(Take, "/t", 2, 101, 512));
        re.finish(3_000 * 1_000_000);
        let t = &re.publish_age.tally["/s/in"];
        assert_eq!((t.judged, t.unmatched), (1, 0));
        let _ = std::fs::remove_dir_all(&tmp);

        // No stamp, and a publish never read: unverified.
        for (tag, stamp, publish) in [("pubage_nostamp", 0, true), ("pubage_unseen", 3, false)] {
            let (mut re, tmp) = trace_engine(view_with(4.0), tag);
            if publish {
                re.observe(&ev(Publish, "/t", 1, 100, stamp));
            }
            re.observe(&ev(Take, "/t", 2, 101, stamp));
            re.finish(3_000 * 1_000_000);
            assert!(
                !violations(&mut re, &tmp).contains("publish-age-runtime"),
                "{tag}"
            );
            assert!(
                re.seen.keys().any(|(r, _)| r == "publish-age-unverified"),
                "{tag}"
            );
            let _ = std::fs::remove_dir_all(&tmp);
        }

        // A stamp that is not wall-clock time (sim time): unverified.
        let (mut re, tmp) = trace_engine(view_with(4.0), "pubage_sim");
        re.realtime_offset_ns = 1_800_000_000_000_000_000;
        re.observe(&ev(Publish, "/t", 1, 100, 4));
        re.observe(&ev(Take, "/t", 2, 101, 4));
        assert!(!violations(&mut re, &tmp).contains("publish-age-runtime"));
        assert!(re.seen.keys().any(|(r, _)| r == "publish-age-unverified"));
        let _ = std::fs::remove_dir_all(&tmp);

        // Every stale take is a violation: the first ten written one by
        // one, the rest counted and summarised at the end.
        let (mut re, tmp) = trace_engine(view_with(4.0), "pubage_cap");
        for k in 1..=15u32 {
            let at = 100 + k as u64 * 10;
            set_age(&mut re, k, at, 9);
            re.observe(&ev(Publish, "/t", 1, at, k));
            re.observe(&ev(Take, "/t", 2, at + 1, k));
        }
        re.finish(1_000 * 1_000_000);
        let out = violations(&mut re, &tmp);
        assert_eq!(out.matches("publish-age-runtime").count(), 11, "{out}");
        assert!(out.contains("5 more sample(s)"), "{out}");
        assert_eq!(re.violation_count, 15);
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// play_launch #148: a violation judged in a monitor sweep carries how
    /// late its report can be and whether that was within the bound; one
    /// judged by an engine driven directly carries neither.
    #[test]
    fn a_violation_carries_its_own_detection_delay() {
        use crate::interception::EventKind::{Publish, Take};
        let stale = |re: &mut RuleEngine, k: u32| {
            let at = 100 + k as u64 * 10;
            re.realtime_offset_ns =
                1_000_000_000 + k as i128 - at as i128 * 1_000_000 + 9 * 1_000_000;
            re.observe(&ev(Publish, "/t", 1, at, k));
            re.observe(&ev(Take, "/t", 2, at + 1, k));
        };
        let lines = |re: &mut RuleEngine, tmp: &std::path::Path| -> Vec<serde_json::Value> {
            violations(re, tmp)
                .lines()
                .map(|l| serde_json::from_str(l).unwrap())
                .collect()
        };
        let mut view = sub_view(view::SubTransmission::default(), false);
        view.sub_publish_age_ms.insert("/s/in".into(), 4.0);

        let (mut re, tmp) = trace_engine(view.clone(), "detect_direct");
        stale(&mut re, 1);
        let v = lines(&mut re, &tmp);
        assert_eq!(v.len(), 1);
        assert!(v[0].get("detection_delay_ms").is_none(), "{:?}", v[0]);
        let _ = std::fs::remove_dir_all(&tmp);

        // Each line is judged against its own `reported_ns`, the instant the
        // engine stamped: the delay is exactly reported minus judged-to, and
        // it is bounded exactly when the monitor is real-time and that delay
        // is within the bound. No wall-clock ceiling: building an engine and
        // writing its trace can take any time on a loaded host (#299).
        let ms = 1_000_000;
        let bound_ns = 50 * ms;
        for (tag, back_ns, real_time) in [
            ("detect_on_time", 0, true),
            ("detect_late", 500 * ms, true),
            ("detect_ordinary", 0, false),
        ] {
            let (mut re, tmp) = trace_engine(view.clone(), tag);
            let judged_to = monotonic_now_ns() - back_ns;
            re.set_sweep(SweepDetection {
                judged_to_ns: judged_to,
                bound_ns,
                real_time,
            });
            stale(&mut re, 1);
            let v = lines(&mut re, &tmp);
            let reported = v[0]["reported_ns"].as_u64().unwrap();
            assert!(reported >= judged_to, "{tag}: {:?}", v[0]);
            let delay_ns = reported - judged_to;
            let delay = v[0]["detection_delay_ms"].as_f64().unwrap();
            assert_eq!(delay, delay_ns as f64 / 1e6, "{tag}: {:?}", v[0]);
            assert_eq!(
                v[0]["detection_bounded"],
                real_time && delay_ns <= bound_ns,
                "{tag}: {:?}",
                v[0]
            );
            // Load only lengthens a delay, so a sweep judged 500 ms back is
            // at least 500 ms late, and never bounded by 50 ms.
            if back_ns > 0 {
                assert!(delay >= 500.0, "{tag}: {delay}");
                assert_eq!(v[0]["detection_bounded"], false, "{tag}: {:?}", v[0]);
            }
            let _ = std::fs::remove_dir_all(&tmp);
        }
    }

    /// The bound arithmetic of a sweep's detection, with no clock (#299): on
    /// time on a real-time monitor is bounded, up to and including the bound;
    /// late is not; a monitor not at its real-time priority never is; a
    /// report stamped before the sweep's horizon counts as no delay.
    #[test]
    fn a_sweeps_detection_is_bounded_only_on_time_and_real_time() {
        let ms = 1_000_000;
        let d = |real_time| SweepDetection {
            judged_to_ns: 1_000 * ms,
            bound_ns: 50 * ms,
            real_time,
        };
        assert_eq!(d(true).of(1_020 * ms), (20.0, true));
        assert_eq!(d(true).of(1_050 * ms), (50.0, true));
        assert_eq!(d(true).of(1_050 * ms + 1), (50.000001, false));
        assert_eq!(d(true).of(1_500 * ms), (500.0, false));
        assert_eq!(d(false).of(1_020 * ms), (20.0, false));
        assert_eq!(d(true).of(999 * ms), (0.0, true));
    }

    /// Service `/x`: server `/s/srv` with `max_response` 5 ms, client
    /// `/c/cli` with `timeout` 10 ms.
    fn call_view() -> ContractView {
        let mut view = ContractView::default();
        view.service_servers
            .insert("/x".into(), vec!["/s/srv".into()]);
        view.service_clients
            .insert("/x".into(), vec!["/c/cli".into()]);
        view.srv_max_response_ms.insert("/s/srv".into(), 5.0);
        view.cli_timeout_ms.insert("/c/cli".into(), 10.0);
        view
    }

    /// A service event: `kind` on service `/x` by endpoint `handle`, request
    /// `seq` from writer `writer`, at `t_ms`.
    fn sev(
        kind: crate::interception::EventKind,
        handle: u64,
        seq: u64,
        writer: u32,
        t_ms: u64,
    ) -> crate::interception::InterceptionEvent {
        crate::interception::InterceptionEvent {
            kind,
            _pad: [0; 3],
            topic_hash: fnv1a(b"/x"),
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle,
            monotonic_ns: t_ms * 1_000_000,
            cpu_ns: seq,
            tid: 0,
            payload_bytes: writer,
        }
    }

    /// play_launch #138: each request a server takes is answered within its
    /// `max_response`, from its take to its response; one answered late
    /// and one never answered are each a violation, the second when the
    /// bound passes.
    #[test]
    fn a_server_answers_each_request_within_its_max_response() {
        use crate::interception::EventKind::{
            ServiceRequestTaken as Take, ServiceResponseSent as Send,
        };
        let (mut re, tmp) = trace_engine(call_view(), "maxresp");
        re.observe(&sev(Take, 9, 1, 1, 100));
        re.observe(&sev(Send, 9, 1, 1, 103));
        re.observe(&sev(Take, 9, 2, 1, 110));
        re.observe(&sev(Send, 9, 2, 1, 118));
        re.observe(&sev(Take, 9, 3, 1, 120));
        re.tick(124 * 1_000_000);
        assert_eq!(
            violations(&mut re, &tmp)
                .matches("max-response-runtime")
                .count(),
            1
        );
        re.tick(126 * 1_000_000);
        let out = violations(&mut re, &tmp);
        assert_eq!(out.matches("max-response-runtime").count(), 2, "{out}");
        assert!(
            out.contains("8.00 ms") && out.contains("had not answered"),
            "{out}"
        );
        assert_eq!(re.calls.tally["/x"].on_time, 1);
        let _ = std::fs::remove_dir_all(&tmp);

        // A response whose take was not seen: unverified, not judged.
        let (mut re, tmp) = trace_engine(call_view(), "maxresp_unv");
        re.observe(&sev(Send, 9, 7, 1, 50));
        assert!(!violations(&mut re, &tmp).contains("max-response-runtime"));
        assert!(re.seen.keys().any(|(r, _)| r == "max-response-unverified"));
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// play_launch #139: a client that gets no response within its
    /// `timeout` is written as an observation naming the server's verdict,
    /// never counted, never failing a strict run, even with warnings
    /// strict; a response taken after the timeout is counted.
    /// K52 on events: a client with two attempts and a 5 ms backoff. A
    /// retry sent after its timeout but inside the backoff is a violation at
    /// its send; one on time, then a last attempt with no reaction to
    /// judge, ends the call quietly; a reaction chain is unverified, noted
    /// once, never passed.
    #[test]
    fn on_timeout_is_judged_from_a_clients_sends() {
        use crate::interception::EventKind::{
            ServiceRequestSent as Sent, ServiceResponseTaken as Got,
        };
        use ros_launch_manifest_check::conformance::CallReaction;
        let view_routed = |reaction: CallReaction, route_ms: Option<f64>| {
            let mut view = call_view();
            view.srv_max_response_ms.clear();
            view.cli_on_timeout.insert(
                "/c/cli".into(),
                call_timeout::OnTimeoutWatch {
                    timeout_ms: 10.0,
                    attempts: 2,
                    backoff_ms: 5.0,
                    reaction,
                    route_ms,
                    outputs: vec!["/stop".into()],
                    epsilon_ms: None,
                },
            );
            view.topics
                .insert("/stop".into(), view::TopicView::default());
            view
        };
        let view_with = |reaction: CallReaction| view_routed(reaction, None);

        // Early: timeout at 110, retry at 112 < 115.
        let (mut re, tmp) = trace_engine(view_with(CallReaction::None), "k52_early");
        re.observe(&sev(Sent, 4, 1, 0, 100));
        re.observe(&sev(Sent, 4, 2, 0, 112));
        re.tick(113 * 1_000_000);
        let out = violations(&mut re, &tmp);
        assert_eq!(out.matches("on-timeout-runtime").count(), 1, "{out}");
        assert!(out.contains("\"breach_ns\":112000000"), "{out}");
        let _ = std::fs::remove_dir_all(&tmp);

        // #346: a retry past the window is late once the client path's
        // release jitter is stated: timeout at 110, window [115, 117], the
        // retry at 120 breaks it at 117. Without ε it is unverified.
        for (eps, violated) in [(Some(2.0), true), (None, false)] {
            let mut view = view_with(CallReaction::None);
            view.cli_on_timeout.get_mut("/c/cli").unwrap().epsilon_ms = eps;
            let (mut re, tmp) = trace_engine(view, "k52_late");
            re.observe(&sev(Sent, 4, 1, 0, 100));
            re.observe(&sev(Sent, 4, 2, 0, 120));
            re.finish(1_000 * 1_000_000);
            let out = violations(&mut re, &tmp);
            assert_eq!(
                out.contains("on-timeout-runtime"),
                violated,
                "{eps:?}: {out}"
            );
            if violated {
                assert!(out.contains("\"breach_ns\":117000000"), "{out}");
            } else {
                assert!(re.seen.keys().any(|(r, _)| r == "on-timeout-unverified"));
            }
            let _ = std::fs::remove_dir_all(&tmp);
        }

        // A send before the timeout is another call, and answered calls hold.
        let (mut re, tmp) = trace_engine(view_with(CallReaction::None), "k52_answered");
        re.observe(&sev(Sent, 4, 1, 0, 100));
        re.observe(&sev(Sent, 4, 2, 0, 105));
        re.observe(&sev(Got, 4, 1, 0, 106));
        re.observe(&sev(Got, 4, 2, 0, 108));
        re.finish(1_000 * 1_000_000);
        assert!(!violations(&mut re, &tmp).contains("on-timeout"));
        assert!(!re.seen.keys().any(|(r, _)| r == "on-timeout-unverified"));
        let _ = std::fs::remove_dir_all(&tmp);

        // Both attempts time out; the reaction chain cannot be judged.
        let (mut re, tmp) =
            trace_engine(view_with(CallReaction::Chain("stop".into())), "k52_chain");
        re.observe(&sev(Sent, 4, 1, 0, 100));
        re.observe(&sev(Sent, 4, 2, 0, 116));
        re.finish(1_000 * 1_000_000);
        assert!(!violations(&mut re, &tmp).contains("on-timeout-runtime"));
        assert!(
            re.seen
                .keys()
                .any(|(r, c)| r == "on-timeout-unverified" && c == "/c/cli")
        );
        let _ = std::fs::remove_dir_all(&tmp);

        // #187: with R = 30 ms in the model, a chain that publishes nothing
        // on its outputs within [126, 156] is violated at 156.
        let stop_at = |t_ms: u64| {
            let mut e = sev(crate::interception::EventKind::Publish, 7, 0, 0, t_ms);
            e.topic_hash = fnv1a(b"/stop");
            e
        };
        let routed = || view_routed(CallReaction::Chain("stop".into()), Some(30.0));
        let (mut re, tmp) = trace_engine(routed(), "k52_chain_silent");
        re.observe(&sev(Sent, 4, 1, 0, 100));
        re.observe(&sev(Sent, 4, 2, 0, 116));
        re.observe(&stop_at(120)); // before the last timeout: not its output
        re.tick(150 * 1_000_000);
        assert!(!violations(&mut re, &tmp).contains("on-timeout-runtime"));
        re.tick(160 * 1_000_000);
        let out = violations(&mut re, &tmp);
        assert_eq!(out.matches("on-timeout-runtime").count(), 1, "{out}");
        assert!(out.contains("\"breach_ns\":156000000"), "{out}");
        let _ = std::fs::remove_dir_all(&tmp);

        // An output within R does not make it hold: nothing links it back
        // to the timeout, so it is unverified, naming why.
        let (mut re, tmp) = trace_engine(routed(), "k52_chain_published");
        re.observe(&sev(Sent, 4, 1, 0, 100));
        re.observe(&sev(Sent, 4, 2, 0, 116));
        re.observe(&stop_at(140));
        re.finish(1_000 * 1_000_000);
        assert!(!violations(&mut re, &tmp).contains("on-timeout-runtime"));
        assert!(
            re.seen
                .keys()
                .any(|(r, c)| r == "on-timeout-unverified" && c == "/c/cli")
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn a_client_timeout_is_an_observation_not_a_violation() {
        use crate::interception::EventKind::{
            ServiceRequestSent as Sent, ServiceRequestTaken as Take, ServiceResponseTaken as Got,
        };
        let tmp =
            std::env::temp_dir().join(format!("play_launch_f4_calltimeout_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let mut re = RuleEngine::new(Arc::new(call_view()), EnforceMode::Strict, &tmp)
            .with_strict_threshold(Severity::Warning);
        re.observe(&sev(Sent, 4, 1, 0, 100));
        re.observe(&sev(Got, 4, 1, 0, 105));
        re.observe(&sev(Sent, 4, 2, 0, 200));
        re.observe(&sev(Take, 9, 2, 1, 201));
        re.tick(212 * 1_000_000);
        re.observe(&sev(Got, 4, 2, 0, 230));
        let out = violations(&mut re, &tmp);
        assert_eq!(out.matches("call-timeout").count(), 1, "{out}");
        assert!(
            out.contains("client '/c/cli' gave up on '/x' after 10.00 ms"),
            "{out}"
        );
        assert!(out.contains("unanswered"), "names the server's miss: {out}");
        assert_eq!(re.calls.late_takes["/c/cli"], 1);
        // The server's own miss is a violation; the timeout is not.
        assert_eq!(re.violation_count, 1);
        assert_eq!(out.matches("max-response-runtime").count(), 1, "{out}");
        let _ = std::fs::remove_dir_all(&tmp);

        // Alone, a timeout trips nothing, even under strict with warnings.
        let tmp = std::env::temp_dir().join(format!(
            "play_launch_f4_calltimeout2_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).unwrap();
        let mut view = call_view();
        view.srv_max_response_ms.clear();
        let mut re = RuleEngine::new(Arc::new(view), EnforceMode::Strict, &tmp)
            .with_strict_threshold(Severity::Warning);
        re.observe(&sev(Sent, 4, 1, 0, 100));
        re.tick(120 * 1_000_000);
        assert!(violations(&mut re, &tmp).contains("call-timeout"));
        assert_eq!(re.violation_count, 0);
        assert!(!re.strict_violated_handle().load(Ordering::Acquire));
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// A node `/n` with path `/n/p` (input `/n/in` on `/i`, output
    /// `/n/out` on `/o`) and timer path `/n/tick` (output `/n/beat` on
    /// `/b`), each with `max_latency` 5 ms.
    fn path_view() -> ContractView {
        let mut view = ContractView::default();
        for (t, publishers, subscribers) in [
            ("/i", vec![], vec!["/n/in".to_string()]),
            ("/o", vec!["/n/out".to_string()], vec![]),
            ("/b", vec!["/n/beat".to_string()], vec![]),
        ] {
            view.topics.insert(
                t.into(),
                view::TopicView {
                    msg_type: "std_msgs/msg/Header".into(),
                    publishers,
                    subscribers,
                    lossless: false,
                },
            );
        }
        view.path_latency = vec![
            view::PathLatencyWatch {
                key: "/n/p".into(),
                inputs: vec!["/n/in".into()],
                outputs: vec!["/n/out".into()],
                max_latency_ms: 5.0,
                miss: None,
            },
            view::PathLatencyWatch {
                key: "/n/tick".into(),
                inputs: vec![],
                outputs: vec!["/n/beat".into()],
                max_latency_ms: 5.0,
                miss: None,
            },
        ];
        view
    }

    /// An event on thread `tid` (`ev` gives every event thread 0).
    fn tev(
        kind: crate::interception::EventKind,
        topic: &str,
        tid: u32,
        t_us: u64,
        stamp: u32,
    ) -> crate::interception::InterceptionEvent {
        let mut e = ev(kind, topic, 1, 0, stamp);
        e.tid = tid;
        e.monotonic_ns = t_us * 1_000;
        e
    }

    /// #201: events whose `topic_hash` is no topic (a callback's elapsed
    /// time, a lock site, a field index) make no topic state. They used to
    /// make one entry per distinct value, so on a real run, with one
    /// `JobEnd` per callback, every tick walked a map as long as the run
    /// had callbacks, and the monitor's cost grew from 2% to 45% of a core
    /// in 20 minutes at a constant event rate. The cost of a tick must not
    /// grow with the number of events seen.
    #[test]
    fn events_that_name_no_topic_make_no_topic_state() {
        use crate::interception::EventKind::{FieldValue, LockHolds, LockSite};
        let (mut re, tmp) = trace_engine(path_view(), "no_topic_state");
        let tick_cost = |re: &mut RuleEngine, at: u64| {
            (0..5)
                .map(|k| {
                    let t0 = std::time::Instant::now();
                    for n in 0..100 {
                        re.tick(at + (k * 100 + n) * 10_000_000);
                    }
                    t0.elapsed()
                })
                .min()
                .unwrap()
        };
        let before_len = re.state.len();
        let before = tick_cost(&mut re, 1_000_000_000);
        for k in 0..100_000u64 {
            re.observe(&job_end(9, 42, 1_000 + k, 10_000_000 + k * 20));
            let mut other = job_end(9, 0, 0, 10_000_000 + k * 20);
            for kind in [FieldValue, LockHolds, LockSite] {
                other.kind = kind;
                other.topic_hash = 7_000_000 + k;
                re.observe(&other);
            }
        }
        assert_eq!(
            re.state.len(),
            before_len,
            "topic state for non-topic events"
        );
        let after = tick_cost(&mut re, 100_000_000_000);
        assert!(
            after < before * 5 + std::time::Duration::from_millis(2),
            "a tick cost {before:?} before 400000 such events and {after:?} after"
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// A timer callback `id` on `tid`, `elapsed_us` long, ending at `end_us`.
    fn job_end(
        tid: u32,
        id: u64,
        elapsed_us: u64,
        end_us: u64,
    ) -> crate::interception::InterceptionEvent {
        crate::interception::InterceptionEvent {
            kind: crate::interception::EventKind::JobEnd,
            _pad: [crate::interception::measure::TIMER_TRIGGER, 0, 0],
            topic_hash: elapsed_us * 1_000,
            stamp_sec: 0,
            stamp_nanosec: 0,
            handle: id,
            monotonic_ns: end_us * 1_000,
            cpu_ns: 0,
            tid,
            payload_bytes: 0,
        }
    }

    /// play_launch #140: an input path's job runs from the take of an input
    /// to the publish, on the same thread, of an output carrying its stamp;
    /// a timer path's job is a timer callback that published its output, to
    /// that publish; each over `max_latency` is a violation.
    #[test]
    fn each_job_of_a_path_is_judged_against_its_max_latency() {
        use crate::interception::EventKind::{Publish, Take};
        let (mut re, tmp) = trace_engine(path_view(), "pathlat");
        // Within: 3 ms from take to publish.
        re.observe(&tev(Take, "/i", 7, 1_000, 1));
        re.observe(&tev(Publish, "/o", 7, 4_000, 1));
        // Past: 8 ms.
        re.observe(&tev(Take, "/i", 7, 10_000, 2));
        re.observe(&tev(Publish, "/o", 7, 18_000, 2));
        // A timer callback 9 ms long that published its output 7 ms in: the
        // job ends at the publish (#202).
        re.observe(&tev(Publish, "/b", 9, 26_000, 0));
        re.observe(&job_end(9, 42, 9_000, 28_000));
        // A later callback of it that published nothing: not judged.
        re.observe(&job_end(9, 42, 20_000, 60_000));
        // The timer job is held for its output to settle; the end of the run
        // judges it.
        re.finish(100 * 1_000_000);
        let out = violations(&mut re, &tmp);
        assert_eq!(out.matches("path-latency-runtime").count(), 2, "{out}");
        assert!(
            out.contains("path '/n/p'") && out.contains("8.00 ms"),
            "{out}"
        );
        assert!(
            out.contains("path '/n/tick'") && out.contains("7.00 ms"),
            "{out}"
        );
        assert!(!re.seen.keys().any(|(r, _)| r == "path-latency-unverified"));
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// #278: with `miss { max: 1, in: 4 }` stated on `/n/p`, a late job is a
    /// counted miss, not path-latency-runtime; two late jobs in four are
    /// path-miss-window-runtime; and with `max_consecutive: 1`, two late
    /// jobs in a row are path-miss-consecutive-runtime. One late job in
    /// four stays quiet (the negative control).
    #[test]
    fn a_stated_miss_judges_a_paths_late_jobs_by_its_window() {
        use crate::interception::EventKind::{Publish, Take};
        let run = |bound: drop::DropBound, late: &[bool], tag: &str| {
            let mut view = path_view();
            view.path_latency[0].miss = Some(bound);
            let (mut re, tmp) = trace_engine(view, tag);
            for (k, l) in late.iter().enumerate() {
                let t = 10_000 * k as u64 + 1_000;
                let stamp = k as u32 + 1;
                re.observe(&tev(Take, "/i", 7, t, stamp));
                re.observe(&tev(
                    Publish,
                    "/o",
                    7,
                    t + if *l { 8_000 } else { 3_000 },
                    stamp,
                ));
            }
            re.finish(100 * 1_000_000);
            let out = violations(&mut re, &tmp);
            let partial = re
                .seen
                .keys()
                .any(|(r, c)| r == "path-miss-partial" && c == "/n/p");
            let _ = std::fs::remove_dir_all(&tmp);
            (out, partial)
        };
        let window = drop::DropBound {
            window: Some((1, 4)),
            max_consecutive: None,
        };
        let (one, partial) = run(window, &[false, true, false, false], "pathmiss_one");
        assert!(!one.contains("path-latency-runtime"), "{one}");
        assert!(!one.contains("path-miss-"), "{one}");
        assert!(partial, "the window says it is a lower bound");
        let (two, _) = run(window, &[false, true, false, true], "pathmiss_two");
        assert_eq!(two.matches("path-miss-window-runtime").count(), 1, "{two}");
        assert!(!two.contains("path-latency-runtime"), "{two}");
        let run_bound = drop::DropBound {
            window: None,
            max_consecutive: Some(1),
        };
        let (row, _) = run(run_bound, &[true, false, true, true], "pathmiss_row");
        assert_eq!(
            row.matches("path-miss-consecutive-runtime").count(),
            1,
            "{row}"
        );
    }

    /// A path whose outputs no job explains is unverified at the end of the
    /// run, never judged and never passed: unstamped outputs, a timer whose
    /// callbacks are not recorded.
    #[test]
    fn a_path_no_job_explains_is_unverified() {
        use crate::interception::EventKind::{Publish, Take};
        let (mut re, tmp) = trace_engine(path_view(), "pathlat_unv");
        re.observe(&tev(Take, "/i", 7, 1_000, 1));
        re.observe(&tev(Publish, "/o", 7, 90_000, 0));
        for k in 0..20u64 {
            re.observe(&tev(Publish, "/b", 9, 100_000 + k, 0));
        }
        assert!(
            !re.seen.keys().any(|(r, _)| r == "path-latency-unverified"),
            "judged at the end, never latched mid-run (#186)"
        );
        re.finish(200_000 * 1_000_000);
        assert!(!violations(&mut re, &tmp).contains("path-latency-runtime"));
        let unverified: Vec<&String> = re
            .seen
            .keys()
            .filter(|(r, _)| r == "path-latency-unverified")
            .map(|(_, k)| k)
            .collect();
        assert_eq!(unverified.len(), 2, "{unverified:?}");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// The cost per job, for the issue's "overhead per job is stated": a
    /// take and a publish through the whole engine. Run with
    /// `cargo test -p play_launch path_latency_cost -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn path_latency_cost() {
        use crate::interception::EventKind::{Publish, Take};
        let n = 200_000u32;
        let events: Vec<_> = (1..=n)
            .flat_map(|k| {
                let t = k as u64 * 100;
                [tev(Take, "/i", 7, t, k), tev(Publish, "/o", 7, t + 10, k)]
            })
            .collect();
        let run = |view: ContractView| {
            let (mut re, tmp) = trace_engine(view, "pathlat_cost");
            let start = std::time::Instant::now();
            for e in &events {
                re.observe(e);
            }
            let ns = start.elapsed().as_nanos() as f64 / n as f64;
            let _ = std::fs::remove_dir_all(&tmp);
            ns
        };
        let mut without = path_view();
        without.path_latency.clear();
        let base = run(without);
        let with = run(path_view());
        println!(
            "per job (a take and a publish): {with:.0} ns with the monitor, {base:.0} ns without, \
             {:.0} ns for path-latency-runtime",
            with - base
        );
    }

    /// With `ε` stated (rlm v0.3.66, #108), a take whose sample is older
    /// than `source_latency + max_latency + ε` is a violation; a fresher
    /// one is not.
    #[test]
    fn an_external_producers_source_latency_is_judged_at_the_take() {
        use crate::interception::EventKind::Take;
        let mut t = transmission(Some(10.0), None);
        t.clock_offset_ms = Some(1.0);
        let mut view = sub_view(t, false);
        view.topics.get_mut("/t").unwrap().publishers.clear();
        view.external_source_latency_ms.insert("/t".into(), 5.0);
        let (mut re, tmp) = trace_engine(view, "extsrclat_judged");
        // Stamp k is 1 s + k ns; the take at 100 ms is `age` ms after it.
        let set_age = |re: &mut RuleEngine, stamp: u32, at_ms: u64, age_ms: i128| {
            re.realtime_offset_ns =
                1_000_000_000 + stamp as i128 - at_ms as i128 * 1_000_000 + age_ms * 1_000_000;
        };
        set_age(&mut re, 1, 100, 16);
        re.observe(&ev(Take, "/t", 9, 100, 1));
        assert!(!violations(&mut re, &tmp).contains("source-latency-external-runtime"));
        set_age(&mut re, 2, 200, 17);
        re.observe(&ev(Take, "/t", 9, 200, 2));
        let out = violations(&mut re, &tmp);
        let _ = std::fs::remove_dir_all(&tmp);
        assert!(out.contains("source-latency-external-runtime"), "{out}");
        assert!(out.contains("17.00 ms"), "{out}");
    }

    /// An external producer's `source_latency` (issue #36) with no `ε`
    /// stated for the subscriber's link: unverified once per subscription,
    /// never judged, however old the sample.
    #[test]
    fn an_external_producers_source_latency_is_unverified_and_never_judged() {
        use crate::interception::EventKind::Take;
        let mut view = sub_view(transmission(Some(10.0), None), false);
        view.topics.get_mut("/t").unwrap().publishers.clear();
        view.external_source_latency_ms.insert("/t".into(), 5.0);
        let (mut re, tmp) = trace_engine(view, "extsrclat");
        // A wall-clock stamp, 60 s old: far past 5 ms + 10 ms, still not a
        // violation.
        re.realtime_offset_ns = 1_000_000_000 + 60_000_000_000 - 100_000_000;
        re.observe(&ev(Take, "/t", 9, 100, 1));
        re.observe(&ev(Take, "/t", 9, 200, 2));
        assert!(!violations(&mut re, &tmp).contains("source-latency"));
        let notes: Vec<_> = re
            .seen
            .keys()
            .filter(|(r, _)| r == "source-latency-unverified")
            .collect();
        assert_eq!(notes.len(), 1, "once per subscription: {notes:?}");
        let _ = std::fs::remove_dir_all(&tmp);

        // A topic whose producer is in the tree is not this check's.
        let view = sub_view(transmission(Some(10.0), None), false);
        let (mut re, tmp) = trace_engine(view, "extsrclat_none");
        re.observe(&ev(Take, "/t", 9, 100, 1));
        assert!(
            !re.seen
                .keys()
                .any(|(r, _)| r == "source-latency-unverified")
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn an_external_take_names_the_first_reason_it_is_not_judged() {
        let now = 100_000 * 1_000_000_000i128;
        let why =
            |sec, nsec, ml, eps| external_unverified(sec, nsec, now, ml, eps).unwrap_or_default();
        assert!(why(0, 0, true, true).contains("no header.stamp"));
        assert!(
            why(1, 0, true, true).contains("not wall-clock time"),
            "sim time"
        );
        assert!(why(99_999, 0, false, true).contains("no max_latency"));
        assert!(why(99_999, 0, true, false).contains("clock_offset"));
        assert_eq!(external_unverified(99_999, 0, now, true, true), None);
    }

    /// Feed one subscription (handle 9, created at 0) a publish each
    /// `(at, latency)`, taken `latency` later when `Some`, then tick to
    /// `end_ms`.
    fn run_sub(
        view: ContractView,
        samples: &[(u64, Option<u64>)],
        end_ms: u64,
        tag: &str,
    ) -> String {
        use crate::interception::EventKind::{Publish, SubscriptionInit, Take};
        let (mut re, tmp) = trace_engine(view, tag);
        re.observe(&ev(SubscriptionInit, "/t", 9, 0, 0));
        for (k, &(at, latency)) in samples.iter().enumerate() {
            let stamp = k as u32 + 1;
            re.observe(&ev(Publish, "/t", 1, at, stamp));
            if let Some(l) = latency {
                re.observe(&ev(Take, "/t", 9, at + l, stamp));
            }
        }
        re.tick(end_ms * 1_000_000);
        let out = violations(&mut re, &tmp);
        let _ = std::fs::remove_dir_all(&tmp);
        out
    }

    // ── register K36: how often an endpoint is created ──────────────────

    /// `/s/in` on `/t` with `count`/`created`, through the engine: the
    /// node's creations (an `EndpointOwner` before each init), its first
    /// spin, and what a run of takes on each instance gives.
    fn k36_engine(count: u32, deferred: bool, tag: &str) -> (RuleEngine, std::path::PathBuf) {
        let mut v = sub_view(transmission(None, Some(50.0)), false);
        v.creation
            .insert("/s/in".into(), view::Creation { count, deferred });
        trace_engine(v, tag)
    }

    fn k36_create(re: &mut RuleEngine, handle: u64, t_ms: u64) {
        use crate::interception::EventKind::{EndpointOwner, SubscriptionInit};
        let mut owner = ev(EndpointOwner, "/s", handle, t_ms, 0);
        owner.topic_hash = fnv1a(b"/s");
        re.observe(&owner);
        re.observe(&ev(SubscriptionInit, "/t", handle, t_ms, 0));
    }

    fn k36_spin(re: &mut RuleEngine, node: &str, t_ms: u64) {
        let mut spin = ev(crate::interception::EventKind::FirstSpin, node, 0, t_ms, 0);
        spin.topic_hash = fnv1a(node.as_bytes());
        re.observe(&spin);
    }

    #[test]
    fn k36_count_instances_before_the_first_spin_pass() {
        let (mut re, tmp) = k36_engine(2, false, "k36a");
        k36_create(&mut re, 9, 0);
        k36_create(&mut re, 10, 1);
        k36_spin(&mut re, "/s", 2);
        re.judge_unspun(3_000_000);
        let out = violations(&mut re, &tmp);
        assert!(!out.contains("endpoint-count-runtime"), "{out}");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn k36_an_over_count_and_an_init_under_count_are_refused() {
        let (mut re, tmp) = k36_engine(1, false, "k36b");
        k36_create(&mut re, 9, 0);
        k36_create(&mut re, 10, 1);
        let out = violations(&mut re, &tmp);
        assert!(
            out.contains("endpoint-count-runtime") && out.contains("2 times"),
            "{out}"
        );
        let _ = std::fs::remove_dir_all(&tmp);

        let (mut re, tmp) = k36_engine(3, false, "k36c");
        k36_create(&mut re, 9, 0);
        k36_spin(&mut re, "/s", 1);
        let out = violations(&mut re, &tmp);
        assert!(out.contains("created 1 of `count: 3`"), "{out}");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// A tf listener's node spinning on its own thread while `/s` is still
    /// being built is no first spin of `/s`.
    #[test]
    fn k36_a_background_nodes_spin_is_not_the_nodes_own() {
        let (mut re, tmp) = k36_engine(3, false, "k36d");
        k36_spin(&mut re, "/s/transform_listener_impl_5f2a", 0);
        for h in 9..12 {
            k36_create(&mut re, h, 1);
        }
        k36_spin(&mut re, "/s", 2);
        let out = violations(&mut re, &tmp);
        assert!(!out.contains("endpoint-count-runtime"), "{out}");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Each instance is judged on its own takes: a silent one is reported,
    /// by its index, while the other takes on time.
    #[test]
    fn k36_a_silent_instance_is_not_hidden_by_a_live_one() {
        use crate::interception::EventKind::{Publish, Take};
        let (mut re, tmp) = k36_engine(2, false, "k36e");
        k36_create(&mut re, 9, 0);
        k36_create(&mut re, 10, 0);
        k36_spin(&mut re, "/s", 1);
        for k in 0..6u64 {
            let stamp = k as u32 + 1;
            re.observe(&ev(Publish, "/t", 1, k * 20, stamp));
            re.observe(&ev(Take, "/t", 9, k * 20 + 1, stamp));
        }
        re.tick(120 * 1_000_000);
        let out = violations(&mut re, &tmp);
        assert!(out.contains("outage-runtime"), "{out}");
        assert!(out.contains("/s/in (instance 1)"), "{out}");
        assert!(!out.contains("/s/in (instance 0)"), "{out}");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn k36_a_node_never_seen_to_spin_is_unverified_not_a_violation() {
        let (mut re, tmp) = k36_engine(1, false, "k36f");
        k36_create(&mut re, 9, 0);
        re.judge_unspun(1_000_000);
        let out = violations(&mut re, &tmp);
        assert!(!out.contains("endpoint-count-runtime"), "{out}");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// max_outage 50 ms: takes 40 ms apart hold; a 70 ms gap does not.
    #[test]
    fn outage_runtime_judges_the_gap_between_on_time_takes() {
        let v = || sub_view(transmission(None, Some(50.0)), false);
        let steady: Vec<_> = (0..5).map(|k| (k * 40, Some(1))).collect();
        assert!(!run_sub(v(), &steady, 200, "o1").contains("outage-runtime"));
        let gap = [(0, Some(1)), (40, Some(1)), (110, Some(1))];
        assert!(run_sub(v(), &gap, 120, "o2").contains("outage-runtime"));
    }

    /// play_launch #112: a second outage, after an on-time take ended
    /// the first, is reported too, not hidden behind the first.
    #[test]
    fn outage_runtime_reports_each_separate_outage() {
        let v = sub_view(transmission(None, Some(50.0)), false);
        let two = [
            (0, Some(1)),
            (40, Some(1)),
            (110, Some(1)),
            (150, Some(1)),
            (230, Some(1)),
        ];
        let out = run_sub(v, &two, 240, "o6");
        assert_eq!(out.matches("\"outage-runtime\"").count(), 2, "{out}");
    }

    /// play_launch #119: a flapping subscription writes its first
    /// OUTAGE_EPISODES_WRITTEN episodes one by one, and the rest as one
    /// summary at the end of the run that counts them and names the longest;
    /// the run's total counts every episode.
    #[test]
    fn outage_runtime_caps_the_episodes_it_writes_one_by_one() {
        use crate::interception::EventKind::{Publish, SubscriptionInit, Take};
        let v = sub_view(transmission(None, Some(50.0)), false);
        let (mut re, tmp) = trace_engine(v, "o7");
        re.observe(&ev(SubscriptionInit, "/t", 9, 0, 0));
        // An on-time take, then a 70 ms gap past the 50 ms max_outage, the
        // last one 90 ms: OUTAGE_EPISODES_WRITTEN + 3 episodes.
        let episodes = OUTAGE_EPISODES_WRITTEN + 3;
        let (mut at, mut stamp) = (0u64, 0u32);
        for k in 0..=episodes {
            stamp += 1;
            re.observe(&ev(Publish, "/t", 1, at, stamp));
            re.observe(&ev(Take, "/t", 9, at, stamp));
            if k < episodes {
                at += if k + 1 == episodes { 90 } else { 70 };
            }
        }
        // The run ends at the last on-time take, so no episode is open.
        re.finish(at * 1_000_000);
        let total = re.violation_count;
        let out = violations(&mut re, &tmp);
        let _ = std::fs::remove_dir_all(&tmp);
        assert_eq!(
            out.matches("\"outage-runtime\"").count(),
            OUTAGE_EPISODES_WRITTEN + 1,
            "{out}"
        );
        assert!(
            out.contains(&format!(
                "had 3 more outage episode(s) past its max_outage after the first \
                 {OUTAGE_EPISODES_WRITTEN} written one by one, the longest that ended lasting \
                 90.00 ms"
            )),
            "{out}"
        );
        assert_eq!(total, episodes as u64, "{out}");
    }

    /// The clock starts at the subscription's creation, not its first take.
    #[test]
    fn outage_runtime_charges_a_missing_first_sample() {
        let v = sub_view(transmission(None, Some(50.0)), false);
        assert!(run_sub(v, &[], 100, "o3").contains("outage-runtime"));
    }

    /// A take later than max_latency is not on time, so it does not end
    /// the outage it falls in.
    #[test]
    fn outage_runtime_a_late_take_does_not_end_an_outage() {
        let v = || sub_view(transmission(Some(5.0), Some(50.0)), false);
        let late = [(0, Some(1)), (30, Some(20)), (70, Some(1))];
        assert!(run_sub(v(), &late, 75, "o4").contains("outage-runtime"));
        let on_time = [(0, Some(1)), (30, Some(2)), (70, Some(1))];
        assert!(!run_sub(v(), &on_time, 75, "o5").contains("outage-runtime"));
    }

    /// lossless: one sample never taken, or taken past max_latency, is a
    /// violation; all taken on time is not.
    #[test]
    fn lossless_runtime_counts_never_and_late_takes() {
        let v = || sub_view(transmission(Some(5.0), None), true);
        let all: Vec<_> = (0..5).map(|k| (k * 10, Some(1))).collect();
        assert!(!run_sub(v(), &all, 5_000, "l1").contains("lossless-runtime"));
        let one = [(0, Some(1)), (10, None), (20, Some(1))];
        assert!(run_sub(v(), &one, 5_000, "l2").contains("lossless-runtime"));
        let late = [(0, Some(1)), (10, Some(9)), (20, Some(1))];
        assert!(run_sub(v(), &late, 5_000, "l3").contains("lossless-runtime"));
    }

    /// The end of a run is judged (#81). A lossless sample published 95 ms
    /// before the end and never taken is lost once its 5 ms `max_latency`
    /// has passed; one published 2 ms before the end is not decided by it.
    /// A tick at the end alone (what the monitor did not even do before)
    /// still waits a second for a take on its way, so it reports nothing.
    #[test]
    fn the_end_of_a_run_settles_what_it_decides() {
        use crate::interception::EventKind::{Publish, SubscriptionInit, Take};
        let run = |finish: bool, tag: &str| {
            let v = sub_view(transmission(Some(5.0), Some(50.0)), true);
            let (mut re, tmp) = trace_engine(v, tag);
            re.observe(&ev(SubscriptionInit, "/t", 9, 0, 0));
            re.observe(&ev(Publish, "/t", 1, 0, 1));
            re.observe(&ev(Take, "/t", 9, 1, 1));
            re.observe(&ev(Publish, "/t", 1, 5, 2));
            re.observe(&ev(Take, "/t", 9, 6, 2));
            re.observe(&ev(Publish, "/t", 1, 30, 3));
            re.observe(&ev(Take, "/t", 9, 31, 3));
            re.observe(&ev(Publish, "/t", 1, 98, 4));
            if finish {
                re.finish(100 * 1_000_000);
            } else {
                re.tick(100 * 1_000_000);
            }
            let out = violations(&mut re, &tmp);
            let _ = std::fs::remove_dir_all(&tmp);
            out
        };
        let ticked = run(false, "end_tick");
        assert!(!ticked.contains("lossless-runtime"), "{ticked}");
        let finished = run(true, "end_finish");
        // Silence from the take at 31 ms past 50 ms, up to the end at 100.
        assert!(finished.contains("outage-runtime"), "{finished}");
        // Stamp 4 at 98 ms: its 5 ms run past the end, so it is not lost.
        assert!(!finished.contains("lossless-runtime"), "{finished}");
    }

    /// A lost sample is reported one sweep after its breach, not after the
    /// 1 s ring-drain allowance (#33): a tick says every ring was read up to
    /// its instant, so a take that has not been seen by publish plus
    /// `max_latency` is late at best, which counts as lost.
    #[test]
    fn a_lossless_loss_is_reported_one_sweep_after_its_breach() {
        use crate::interception::EventKind::{Publish, SubscriptionInit, Take};
        let v = sub_view(transmission(Some(5.0), None), true);
        let (mut re, tmp) = trace_engine(v, "loss_one_sweep");
        re.observe(&ev(SubscriptionInit, "/t", 9, 0, 0));
        re.observe(&ev(Publish, "/t", 1, 0, 1));
        re.observe(&ev(Take, "/t", 9, 1, 1));
        re.observe(&ev(Publish, "/t", 1, 5, 2)); // never taken; breach at 10 ms
        re.tick(9 * 1_000_000);
        assert!(!violations(&mut re, &tmp).contains("lossless-runtime"));
        re.tick(20 * 1_000_000);
        let out = violations(&mut re, &tmp);
        let _ = std::fs::remove_dir_all(&tmp);
        assert!(out.contains("lossless-runtime"), "{out}");
        assert!(out.contains("\"breach_ns\":10000000"), "{out}");
    }

    /// A take whose publish was never read by the end counts as on time, and
    /// the silence after it is judged. While held, it stops the outage
    /// monitor at its own time, so a tick at the end alone sees no outage.
    #[test]
    fn a_take_held_for_its_publish_is_released_at_the_end() {
        use crate::interception::EventKind::{SubscriptionInit, Take};
        let run = |finish: bool, tag: &str| {
            let v = sub_view(transmission(Some(5.0), Some(50.0)), false);
            let (mut re, tmp) = trace_engine(v, tag);
            re.observe(&ev(SubscriptionInit, "/t", 9, 0, 0));
            // Takes whose publishes were never read: each is held.
            re.observe(&ev(Take, "/t", 9, 10, 1));
            re.observe(&ev(Take, "/t", 9, 40, 2));
            let end = 200 * 1_000_000;
            if finish {
                re.finish(end);
            } else {
                re.tick(end);
            }
            let out = violations(&mut re, &tmp);
            let _ = std::fs::remove_dir_all(&tmp);
            out
        };
        let ticked = run(false, "held_tick");
        assert!(!ticked.contains("outage-runtime"), "{ticked}");
        // 40 ms to 200 ms with no take: past 50 ms.
        let finished = run(true, "held_finish");
        assert!(finished.contains("outage-runtime"), "{finished}");
    }

    /// A lossless subscriber with no `max_latency` is not judged: a sample
    /// it never took is `lossless-unverified`, said once, not a loss
    /// against a constant (4.3, rlm fd90ff0). The old monitor settled it as
    /// never taken after 1 s.
    #[test]
    fn a_lossless_subscriber_with_no_max_latency_is_unverified() {
        use crate::interception::EventKind::{Publish, SubscriptionInit, Take};
        let (mut re, tmp) = trace_engine(sub_view(transmission(None, None), true), "lu");
        re.observe(&ev(SubscriptionInit, "/t", 9, 0, 0));
        re.observe(&ev(Publish, "/t", 1, 0, 1));
        re.observe(&ev(Publish, "/t", 1, 10, 2));
        re.observe(&ev(Take, "/t", 9, 20, 2));
        re.tick(3 * drop::SETTLE_NS);
        let out = violations(&mut re, &tmp);
        let _ = std::fs::remove_dir_all(&tmp);
        assert!(!out.contains("lossless-runtime"), "{out}");
        assert!(
            re.seen
                .keys()
                .any(|(rule, at)| rule == "lossless-unverified" && at == "/s/in")
        );
    }

    fn rate_view(tolerance_ms: Option<f64>) -> ContractView {
        let mut view = ContractView::default();
        view.topics.insert(
            "/r".into(),
            view::TopicView {
                msg_type: "std_msgs/msg/Header".into(),
                publishers: vec!["/p/out".into()],
                subscribers: vec![],
                lossless: false,
            },
        );
        view.pub_min_rate.insert("/p/out".into(), 10.0);
        if let Some(t) = tolerance_ms {
            view.pub_rate_tolerance_ms.insert("/p/out".into(), t);
        }
        view
    }

    fn run_rate(view: ContractView, times_ms: &[u64], tag: &str) -> String {
        let (mut re, tmp) = trace_engine(view, tag);
        for &t in times_ms {
            re.observe(&ev(crate::interception::EventKind::Publish, "/r", 1, t, 0));
        }
        let out = violations(&mut re, &tmp);
        let _ = std::fs::remove_dir_all(&tmp);
        out
    }

    /// min_rate 10 Hz with 5 ms jitter: every window of 105 ms holds a
    /// publish. A 104 ms gap is within it; a 106 ms gap is not.
    #[test]
    fn f4_min_rate_gap_bound() {
        assert!(
            !run_rate(rate_view(Some(5.0)), &[0, 100, 204, 300], "r1")
                .contains("rate-hierarchy-runtime")
        );
        assert!(
            run_rate(rate_view(Some(5.0)), &[0, 100, 206, 300], "r2")
                .contains("rate-hierarchy-runtime")
        );
    }

    /// Each violation says when the trace decided it, apart from when the
    /// monitor judged it and when it was reported (#84). `timestamp_ns` used
    /// to be the breach for an outage and the judging instant for everything
    /// else.
    #[test]
    fn a_violation_carries_its_breach_judged_and_reported_instants() {
        use crate::interception::EventKind::{Publish, SubscriptionInit, Take};
        let ms = 1_000_000u64;
        let rows = |out: &str| -> Vec<serde_json::Value> {
            out.lines()
                .map(|l| serde_json::from_str(l).unwrap())
                .collect()
        };
        let one = |out: &str, rule: &str| -> serde_json::Value {
            rows(out)
                .into_iter()
                .find(|v| v["rule_id"] == rule)
                .unwrap_or_else(|| panic!("no {rule} in {out}"))
        };
        // A publish gap of 106 ms against 100 ms + 5 ms: breached 105 ms
        // after the publish at 100, judged at the late publish at 206.
        let out = run_rate(rate_view(Some(5.0)), &[0, 100, 206], "times_rate");
        let v = one(&out, "rate-hierarchy-runtime");
        assert_eq!(v["breach_ns"], 205 * ms, "{v}");
        assert_eq!(v["judged_ns"], 206 * ms, "{v}");
        assert_eq!(v["timestamp_ns"], v["judged_ns"], "{v}");
        assert!(v["reported_ns"].as_u64().unwrap() > 0, "{v}");

        // max_outage 50 ms: the take at 10, then silence; judged on the tick
        // at 200, breached at 60.
        let (mut re, tmp) = trace_engine(
            sub_view(transmission(Some(5.0), Some(50.0)), true),
            "times_outage",
        );
        re.observe(&ev(SubscriptionInit, "/t", 9, 0, 0));
        re.observe(&ev(Publish, "/t", 1, 9, 1));
        re.observe(&ev(Take, "/t", 9, 10, 1));
        // Never taken: lossless breached at 30 + 5.
        re.observe(&ev(Publish, "/t", 1, 30, 2));
        re.tick(200 * ms);
        re.finish(2_000 * ms);
        let out = violations(&mut re, &tmp);
        let _ = std::fs::remove_dir_all(&tmp);
        let v = one(&out, "outage-runtime");
        assert_eq!(v["breach_ns"], 60 * ms, "{v}");
        assert_eq!(v["judged_ns"], 200 * ms, "{v}");
        let v = one(&out, "lossless-runtime");
        assert_eq!(v["breach_ns"], 35 * ms, "{v}");
    }

    /// `max_rate` (4.3, rlm f7354ef): at most `1 + f·Δ` publishes in any
    /// interval Δ, so publishes 100 ms apart meet 10 Hz, one 99 ms after
    /// the last does not, and two at one instant do not.
    #[test]
    fn a_publisher_faster_than_its_max_rate_is_reported() {
        use crate::interception::EventKind::Publish;
        let run = |times: &[u64], tag: &str| {
            let mut view = rate_view(None);
            view.pub_max_rate.insert("/p/out".into(), 10.0);
            let (mut re, tmp) = trace_engine(view, tag);
            for &t in times {
                re.observe(&ev(Publish, "/r", 1, t, 0));
            }
            let out = violations(&mut re, &tmp);
            let _ = std::fs::remove_dir_all(&tmp);
            out
        };
        assert!(!run(&[0, 100, 200, 300], "mx1").contains("max-rate-runtime"));
        assert!(run(&[0, 100, 199], "mx2").contains("max-rate-runtime"));
        assert!(run(&[0, 100, 100], "mx3").contains("max-rate-runtime"));
    }

    /// A `min_rate` gap accrues only while a mode publishes the topic (4.3,
    /// rlm 7a41e50): 50 ms expected, 250 ms not, 50 ms expected is a 100 ms
    /// gap, within 10 Hz plus 5 ms. Time spent not expected hides no expected
    /// time: 100 + 110 ms is past the bound.
    #[test]
    fn a_min_rate_gap_accrues_only_while_the_topic_is_expected() {
        use crate::interception::EventKind::Publish;
        let run = |pause: (u64, u64), next: u64, tag: &str| {
            let (mut re, tmp) = trace_engine(rate_view(Some(5.0)), tag);
            re.observe(&ev(Publish, "/r", 1, 0, 0));
            re.set_expected("/r", false, pause.0 * 1_000_000);
            re.set_expected("/r", true, pause.1 * 1_000_000);
            re.observe(&ev(Publish, "/r", 1, next, 0));
            re.tick(next * 1_000_000);
            let out = violations(&mut re, &tmp);
            let _ = std::fs::remove_dir_all(&tmp);
            out
        };
        assert!(!run((50, 300), 350, "re1").contains("rate-hierarchy-runtime"));
        assert!(run((100, 200), 310, "re2").contains("rate-hierarchy-runtime"));
    }

    /// The old mean-rate rule missed a late stall that earlier traffic
    /// outweighed (register K9): fifty on-time publishes, then one
    /// 400 ms gap, then more. The mean stays above 10 Hz; the gap does not.
    #[test]
    fn f4_min_rate_catches_a_late_stall_the_mean_hides() {
        let mut t: Vec<u64> = (0..50).map(|i| i * 50).collect();
        t.push(2_850);
        t.extend((1..20).map(|i| 2_850 + i * 50));
        assert!(run_rate(rate_view(Some(5.0)), &t, "r3").contains("rate-hierarchy-runtime"));
    }

    /// No tolerance fact: the bound is unverified, never judged with a
    /// constant, and never a violation (2.3 rule 3).
    #[test]
    fn f4_min_rate_without_jitter_is_unverified_not_violated() {
        assert!(
            !run_rate(rate_view(None), &[0, 1_000, 2_000], "r4").contains("rate-hierarchy-runtime")
        );
    }

    /// Feed one rlm run-time trace (rlm v0.3.48, register K35) to the engine
    /// as subscription `/s/in` (handle 9) of `/t`, created at 0: each publish,
    /// its take `latency` later, and the times the publisher is expected to
    /// send, in time order. An outage or availability case ticks to the
    /// trace's end; a lossless case ticks past the settle so every sample is
    /// judged.
    fn run_sub_trace(
        t: &ros_launch_manifest_check::conformance::SubTrace,
        availability: Option<(f64, f64)>,
        lossless: bool,
        tag: &str,
    ) -> String {
        run_sub_trace_with(t, availability, None, lossless, tag)
    }

    /// [`run_sub_trace`] with `outages`: (`max`, `in` ms, the nominal gap).
    fn run_sub_trace_with(
        t: &ros_launch_manifest_check::conformance::SubTrace,
        availability: Option<(f64, f64)>,
        outages: Option<(u32, f64, Option<f64>)>,
        lossless: bool,
        tag: &str,
    ) -> String {
        sub_trace_played(t, availability, outages, lossless, tag, None).out
    }

    /// One action of a replayed trace, at its instant.
    enum Act {
        Observe(crate::interception::InterceptionEvent),
        /// `set_expected` on the topic.
        Expect(&'static str, bool),
    }

    /// What a replay left: the violations file, and each violation with the
    /// instant the monitor knew it (a sweep's start; `close_ns` for one
    /// found when the run was closed).
    struct Played {
        out: String,
        known: Vec<(serde_json::Value, u64)>,
        close_ns: u64,
    }

    /// How a replay ends: [`RuleEngine::finish`] (the end of a run, every
    /// ring drained) or one last [`RuleEngine::tick`].
    enum Close {
        Finish(u64),
        Tick(u64),
    }

    /// Replay `acts` (sorted by instant) into `re`. With no cadence every
    /// action goes in at once and the run is closed, as the verdict checks
    /// have always run. With `cadence` (ns) the trace is replayed as the
    /// monitor thread sees it (`interception::monitor::Monitor::sweep`):
    /// a sweep starts every `cadence`, reads every event up to its start,
    /// then ticks at its start; a violation is known at the start of the
    /// sweep that wrote it (the sweep's own length is `D`'s `SweepMax`).
    fn play(
        re: &mut RuleEngine,
        tmp: &std::path::Path,
        acts: Vec<(u64, Act)>,
        close: Close,
        cadence: Option<u64>,
    ) -> Played {
        let apply = |re: &mut RuleEngine, act: &Act, at: u64| match act {
            Act::Observe(e) => re.observe(e),
            Act::Expect(topic, on) => re.set_expected(topic, *on, at),
        };
        let close_ns = match close {
            Close::Finish(n) | Close::Tick(n) => n,
        };
        let mut known = Vec::new();
        let read_new = |re: &mut RuleEngine, known: &mut Vec<(serde_json::Value, u64)>, at: u64| {
            re.flush();
            let all =
                std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap_or_default();
            for line in all.lines().skip(known.len()) {
                known.push((serde_json::from_str(line).unwrap_or_default(), at));
            }
        };
        let mut pending = acts.into_iter().peekable();
        if let Some(period) = cadence {
            let mut sweep = period;
            while sweep <= close_ns {
                while let Some((at, _)) = pending.peek() {
                    if *at > sweep {
                        break;
                    }
                    let (at, act) = pending.next().unwrap();
                    apply(re, &act, at);
                }
                re.tick(sweep);
                read_new(re, &mut known, sweep);
                sweep += period;
            }
        }
        for (at, act) in pending {
            apply(re, &act, at);
        }
        match close {
            Close::Finish(n) => re.finish(n),
            Close::Tick(n) => re.tick(n),
        }
        read_new(re, &mut known, close_ns);
        let out = violations(re, tmp);
        Played {
            out,
            known,
            close_ns,
        }
    }

    /// A [`SubTrace`](ros_launch_manifest_check::conformance::SubTrace)
    /// replayed into a subscriber's monitors.
    fn sub_trace_played(
        t: &ros_launch_manifest_check::conformance::SubTrace,
        availability: Option<(f64, f64)>,
        outages: Option<(u32, f64, Option<f64>)>,
        lossless: bool,
        tag: &str,
        cadence: Option<u64>,
    ) -> Played {
        use crate::interception::EventKind::{Publish, SubscriptionInit, Take};
        let mut view = sub_view(
            view::SubTransmission {
                max_latency_ms: t.max_latency_ms,
                max_outage_ms: t.max_outage_ms,
                availability,
                outages: outages.map(|(max, in_ms, _)| (max, in_ms)),
                nominal_gap_ms: outages.and_then(|(_, _, gap)| gap),
                synced: t.synced,
                clock_offset_ms: t.clock_offset_ms,
            },
            lossless,
        );
        view.discovery_allowance_ms = t.allowance_ms;
        let (mut re, tmp) = trace_engine(view, tag);
        re.observe(&ev(SubscriptionInit, "/t", 9, 0, 0));
        // (time, order within a time, action): a transition before the
        // publish and take at the same instant.
        let mut steps: Vec<(u64, u8, Act)> = Vec::new();
        let active_at = |x: u64| t.active_ms.iter().any(|&(a, b)| a <= x && x < b);
        if !active_at(0) {
            steps.push((0, 0, Act::Expect("/t", false)));
        }
        for &(a, b) in &t.active_ms {
            steps.push((a, 0, Act::Expect("/t", true)));
            steps.push((b, 0, Act::Expect("/t", false)));
        }
        for (k, (&p, l)) in t.publish_at_ms.iter().zip(&t.latency_ms).enumerate() {
            let stamp = k as u32 + 1;
            steps.push((p, 1, Act::Observe(ev(Publish, "/t", 1, p, stamp))));
            if let Some(l) = l
                && p + l <= t.end_ms
            {
                steps.push((p + l, 2, Act::Observe(ev(Take, "/t", 9, p + l, stamp))));
            }
        }
        steps.sort_by_key(|(at, order, _)| (*at, *order));
        let acts = steps
            .into_iter()
            .map(|(at, _, act)| (at * 1_000_000, act))
            .collect();
        let end = if lossless {
            t.end_ms * 1_000_000
                + 2 * drop::SETTLE_NS
                + t.max_latency_ms.map_or(0, |ms| (ms * 1e6) as u64)
        } else {
            t.end_ms * 1_000_000
        };
        let mut played = play(&mut re, &tmp, acts, Close::Finish(end), cadence);
        for rule in [
            "outages-unverified",
            "lossless-unverified",
            "outage-unverified",
            "availability-unverified",
        ] {
            if re.seen.keys().any(|(r, _)| r == rule) {
                played.out.push('\n');
                played.out.push_str(rule);
            }
        }
        let _ = std::fs::remove_dir_all(&tmp);
        played
    }

    /// A publisher's `min_rate` trace, replayed; and whether it was
    /// unverified.
    fn min_rate_played(
        min_rate_hz: f64,
        tolerance_ms: Option<f64>,
        publish_at_ms: &[u64],
        end_ms: u64,
        tag: &str,
        cadence: Option<u64>,
    ) -> (Played, bool) {
        let mut view = rate_view(tolerance_ms);
        view.pub_min_rate.insert("/p/out".into(), min_rate_hz);
        let (mut re, tmp) = trace_engine(view, tag);
        let acts = publish_at_ms
            .iter()
            .map(|&t| {
                (
                    t * 1_000_000,
                    Act::Observe(ev(crate::interception::EventKind::Publish, "/r", 1, t, 0)),
                )
            })
            .collect();
        let played = play(
            &mut re,
            &tmp,
            acts,
            Close::Tick(end_ms * 1_000_000),
            cadence,
        );
        let unverified = re
            .seen
            .contains_key(&("rate-unverified".to_string(), "/r".to_string()));
        let _ = std::fs::remove_dir_all(&tmp);
        (played, unverified)
    }

    /// A subscriber's `min_rate` trace, replayed; and whether it was
    /// unverified. rlm resolved the tolerance to one number; it is carried
    /// as the publisher's jitter over a link measured at 0 ms.
    fn sub_min_rate_played(
        min_rate_hz: f64,
        tolerance_ms: Option<f64>,
        take_at_ms: &[u64],
        end_ms: u64,
        tag: &str,
        cadence: Option<u64>,
    ) -> (Played, bool) {
        let mut view = sub_view(view::SubTransmission::default(), false);
        view.sub_min_rate.insert("/s/in".into(), min_rate_hz);
        if let Some(t) = tolerance_ms {
            view.pub_rate_tolerance_ms.insert("/p/out".into(), t);
            view.sub_link_measured_ms.insert("/s/in".into(), 0.0);
        }
        let (mut re, tmp) = trace_engine(view, tag);
        let acts = take_at_ms
            .iter()
            .enumerate()
            .map(|(k, &t)| {
                (
                    t * 1_000_000,
                    Act::Observe(ev(
                        crate::interception::EventKind::Take,
                        "/t",
                        9,
                        t,
                        k as u32 + 1,
                    )),
                )
            })
            .collect();
        let played = play(
            &mut re,
            &tmp,
            acts,
            Close::Tick(end_ms * 1_000_000),
            cadence,
        );
        let unverified = re
            .seen
            .contains_key(&("sub-rate-unverified".to_string(), "/t".to_string()));
        let _ = std::fs::remove_dir_all(&tmp);
        (played, unverified)
    }

    /// An event chain's `miss` trace (activation i an input publish at
    /// i·100 ms, its output `latency_ms[i]` later or never), replayed.
    fn miss_played(
        max_latency_ms: f64,
        window: Option<(u32, u32)>,
        max_consecutive: Option<u32>,
        latency_ms: &[Option<u64>],
        tag: &str,
        cadence: Option<u64>,
    ) -> Played {
        use crate::interception::EventKind::Publish;
        let mut view = ContractView::default();
        for t in ["/in", "/out"] {
            view.topics.insert(
                t.into(),
                view::TopicView {
                    msg_type: "std_msgs/msg/Header".into(),
                    ..Default::default()
                },
            );
        }
        view.scope_paths.push(view::ScopePathView {
            earliest: false,
            name: "e2e".into(),
            input_topics: vec!["/in".into()],
            output_topics: vec!["/out".into()],
            max_latency_ms: Some(max_latency_ms),
            max_jitter_ms: None,
            miss: Some(drop::DropBound {
                window,
                max_consecutive,
            }),
        });
        let (mut re, tmp) = trace_engine(view, tag);
        let mut acts = Vec::new();
        for (k, lat) in latency_ms.iter().enumerate() {
            let stamp = k as u32 + 1;
            let t = u64::from(stamp) * 100;
            acts.push((t * 1_000_000, Act::Observe(ev(Publish, "/in", 1, t, stamp))));
            if let Some(lat) = lat {
                acts.push((
                    (t + lat) * 1_000_000,
                    Act::Observe(ev(Publish, "/out", 2, t + lat, stamp)),
                ));
            }
        }
        acts.sort_by_key(|(at, _)| *at);
        let close = (latency_ms.len() as u64 + 10) * 100 * 1_000_000;
        let played = play(&mut re, &tmp, acts, Close::Tick(close), cadence);
        let _ = std::fs::remove_dir_all(&tmp);
        played
    }

    /// A K36 creations trace (rlm `TraceCheck::Creations`), replayed:
    /// `created_at_ms` creations of the subscriber `/s/in`, and its node's
    /// first spin. Returns whether the count was left unverified.
    fn creations_played(
        count: u32,
        deferred: bool,
        created_at_ms: &[u64],
        first_spin_ms: Option<u64>,
        tag: &str,
        cadence: Option<u64>,
    ) -> (Played, bool) {
        use crate::interception::EventKind::{EndpointOwner, FirstSpin, SubscriptionInit};
        let mut v = sub_view(transmission(None, None), false);
        v.creation
            .insert("/s/in".into(), view::Creation { count, deferred });
        let (mut re, tmp) = trace_engine(v, tag);
        let mut acts = Vec::new();
        for (k, &t) in created_at_ms.iter().enumerate() {
            let handle = 9 + k as u64;
            let mut owner = ev(EndpointOwner, "/s", handle, t, 0);
            owner.topic_hash = fnv1a(b"/s");
            acts.push((t * 1_000_000, Act::Observe(owner)));
            acts.push((
                t * 1_000_000,
                Act::Observe(ev(SubscriptionInit, "/t", handle, t, 0)),
            ));
        }
        if let Some(t) = first_spin_ms {
            let mut spin = ev(FirstSpin, "/s", 0, t, 0);
            spin.topic_hash = fnv1a(b"/s");
            acts.push((t * 1_000_000, Act::Observe(spin)));
        }
        acts.sort_by_key(|(at, _)| *at);
        let last = created_at_ms
            .iter()
            .copied()
            .chain(first_spin_ms)
            .max()
            .unwrap_or(0);
        let end = (last + 100) * 1_000_000;
        let mut played = play(&mut re, &tmp, acts, Close::Finish(end), cadence);
        re.judge_unspun(end);
        let before = played.known.len();
        re.flush();
        let all = std::fs::read_to_string(tmp.join("runtime_violations.jsonl")).unwrap_or_default();
        for line in all.lines().skip(before) {
            played
                .known
                .push((serde_json::from_str(line).unwrap_or_default(), end));
        }
        played.out = all;
        let unverified = re
            .seen
            .keys()
            .any(|(r, _)| r == "endpoint-count-unverified");
        let _ = std::fs::remove_dir_all(&tmp);
        (played, unverified)
    }

    /// A K52 call trace (rlm `TraceCheck::CallTimeout`) replayed through the
    /// engine's `on-timeout-runtime`: the client's sends and the responses
    /// it takes (each paired with the latest send before it), and the
    /// reaction chain's output publishes on `/stop`. `None` where the trace
    /// needs what the engine does not take from a trace: outputs that carry
    /// provenance (`traced_ms`).
    #[allow(clippy::too_many_arguments)]
    fn call_timeout_played(
        timeout_ms: f64,
        attempts: u32,
        backoff_ms: f64,
        reaction: &ros_launch_manifest_check::conformance::CallReaction,
        route_ms: Option<f64>,
        epsilon_ms: Option<f64>,
        sends_ms: &[u64],
        responses_ms: &[u64],
        outputs_ms: &[u64],
        traced_ms: &[u64],
        end_ms: u64,
        tag: &str,
        cadence: Option<u64>,
    ) -> Option<Played> {
        use crate::interception::EventKind::{
            Publish, ServiceRequestSent as Sent, ServiceResponseTaken as Got,
        };
        if !traced_ms.is_empty() {
            return None;
        }
        let mut view = call_view();
        view.srv_max_response_ms.clear();
        view.cli_on_timeout.insert(
            "/c/cli".into(),
            call_timeout::OnTimeoutWatch {
                timeout_ms,
                attempts,
                backoff_ms,
                reaction: reaction.clone(),
                route_ms,
                outputs: vec!["/stop".into()],
                epsilon_ms,
            },
        );
        view.topics
            .insert("/stop".into(), view::TopicView::default());
        let (mut re, tmp) = trace_engine(view, tag);
        let mut acts = Vec::new();
        for (k, &t) in sends_ms.iter().enumerate() {
            acts.push((
                t * 1_000_000,
                Act::Observe(sev(Sent, 4, k as u64 + 1, 0, t)),
            ));
        }
        for &t in responses_ms {
            let seq = sends_ms.iter().filter(|&&s| s <= t).count() as u64;
            acts.push((t * 1_000_000, Act::Observe(sev(Got, 4, seq, 0, t))));
        }
        for &t in outputs_ms {
            let mut e = sev(Publish, 7, 0, 0, t);
            e.topic_hash = fnv1a(b"/stop");
            acts.push((t * 1_000_000, Act::Observe(e)));
        }
        acts.sort_by_key(|(at, _)| *at);
        let played = play(
            &mut re,
            &tmp,
            acts,
            Close::Finish(end_ms * 1_000_000),
            cadence,
        );
        let _ = std::fs::remove_dir_all(&tmp);
        Some(played)
    }

    /// The shared trace table's point 3 (play_launch #32,
    /// `docs/design/runtime-check-definitions.md` section 4): each rlm case
    /// that states its breach, replayed at a sweep every `cadence` ns, is
    /// known by the monitor within the rule's stated `D`
    /// (`detection::ROWS`, code terms; a replay has no host terms). Returns
    /// the failures, the cases checked, and the cases with a breach this
    /// replay does not cover yet, by family.
    fn detection_delays(cadence: u64) -> (Vec<String>, usize, Vec<String>) {
        use ros_launch_manifest_check::conformance::{TraceCheck, trace_cases};
        // Cases the engine does not yet judge as rlm does, each with its
        // issue. Such a case must still fail; once it passes, its entry goes.
        const KNOWN_GAPS: &[(&str, u32)] = &[];
        let mut failures = Vec::new();
        let mut checked = 0;
        let mut not_checked = Vec::new();
        for (i, case) in trace_cases().unwrap().iter().enumerate() {
            let Some(want_ms) = case.breach_ms else {
                continue;
            };
            // The cadence in the tag: the point-3 test and its negative
            // control run this in parallel, and `trace_engine` keys its work
            // dir by tag and pid.
            let tag = format!("dd{cadence}_{i}");
            let (rule, played) = match &case.check {
                TraceCheck::Outage(t) => (
                    "outage-runtime",
                    sub_trace_played(t, None, None, false, &tag, Some(cadence)),
                ),
                TraceCheck::Availability {
                    trace,
                    min,
                    over_ms,
                } => (
                    "availability-runtime",
                    sub_trace_played(
                        trace,
                        Some((*min, *over_ms)),
                        None,
                        false,
                        &tag,
                        Some(cadence),
                    ),
                ),
                TraceCheck::Outages {
                    trace,
                    max,
                    in_ms,
                    nominal_gap_ms,
                } => (
                    "outages-runtime",
                    sub_trace_played(
                        trace,
                        None,
                        Some((*max, *in_ms, *nominal_gap_ms)),
                        false,
                        &tag,
                        Some(cadence),
                    ),
                ),
                TraceCheck::Lossless(t) => (
                    "lossless-runtime",
                    sub_trace_played(t, None, None, true, &tag, Some(cadence)),
                ),
                TraceCheck::MinRate {
                    min_rate_hz,
                    tolerance_ms,
                    publish_at_ms,
                    end_ms,
                    ..
                } => (
                    "rate-hierarchy-runtime",
                    min_rate_played(
                        *min_rate_hz,
                        *tolerance_ms,
                        publish_at_ms,
                        *end_ms,
                        &tag,
                        Some(cadence),
                    )
                    .0,
                ),
                TraceCheck::SubMinRate {
                    min_rate_hz,
                    tolerance_ms,
                    take_at_ms,
                    end_ms,
                    ..
                } => (
                    "sub-rate-runtime",
                    sub_min_rate_played(
                        *min_rate_hz,
                        *tolerance_ms,
                        take_at_ms,
                        *end_ms,
                        &tag,
                        Some(cadence),
                    )
                    .0,
                ),
                TraceCheck::Miss {
                    max_latency_ms,
                    window,
                    max_consecutive,
                    latency_ms,
                    ..
                } => (
                    "miss-",
                    miss_played(
                        *max_latency_ms,
                        *window,
                        *max_consecutive,
                        latency_ms,
                        &tag,
                        Some(cadence),
                    ),
                ),
                TraceCheck::Creations {
                    count,
                    deferred,
                    created_at_ms,
                    first_spin_ms,
                    ..
                } => (
                    "endpoint-count-runtime",
                    creations_played(
                        *count,
                        *deferred,
                        created_at_ms,
                        *first_spin_ms,
                        &tag,
                        Some(cadence),
                    )
                    .0,
                ),
                TraceCheck::CallTimeout {
                    timeout_ms,
                    attempts,
                    backoff_ms,
                    reaction,
                    sends_ms,
                    responses_ms,
                    outputs_ms,
                    traced_ms,
                    route_ms,
                    epsilon_ms,
                    end_ms,
                    ..
                } => match call_timeout_played(
                    *timeout_ms,
                    *attempts,
                    *backoff_ms,
                    reaction,
                    *route_ms,
                    *epsilon_ms,
                    sends_ms,
                    responses_ms,
                    outputs_ms,
                    traced_ms,
                    *end_ms,
                    &tag,
                    Some(cadence),
                ) {
                    Some(p) => ("on-timeout-runtime", p),
                    None => {
                        not_checked.push(format!(
                            "{} (CallTimeout with traced outputs)",
                            case.dir.file_name().unwrap_or_default().display()
                        ));
                        continue;
                    }
                },
                other => {
                    let family = format!("{other:?}");
                    not_checked.push(format!(
                        "{} ({})",
                        case.dir.file_name().unwrap_or_default().display(),
                        family.split([' ', '(', '{']).next().unwrap_or("?")
                    ));
                    continue;
                }
            };
            let want_ns = (want_ms * 1e6).round() as u64;
            // The first violation of the rule carrying rlm's breach.
            let first = played.known.iter().find(|(v, _)| {
                v["rule_id"].as_str().is_some_and(|r| r.starts_with(rule))
                    && v["breach_ns"].as_u64() == Some(want_ns)
            });
            let name = case.dir.file_name().unwrap_or_default().to_string_lossy();
            if let Some((_, issue)) = KNOWN_GAPS.iter().find(|(n, _)| *n == name) {
                if first.is_some() {
                    failures.push(format!(
                        "{name} now gives rlm's breach: #{issue} is fixed, so remove its \
                         KNOWN_GAPS entry"
                    ));
                } else {
                    not_checked.push(format!("{name} (engine gap #{issue})"));
                }
                continue;
            }
            let Some((v, known_ns)) = first else {
                failures.push(format!(
                    "[{}] {}: no {rule} carries rlm's breach at {want_ms} ms (the breach \
                     check of rlm_trace_conformance says more)",
                    case.register,
                    case.dir.display()
                ));
                continue;
            };
            let id = v["rule_id"].as_str().unwrap();
            let Some(d) = detection::delay(id) else {
                failures.push(format!("{id} has no row in detection::ROWS"));
                continue;
            };
            checked += 1;
            let bound = d.code_bound().as_nanos() as u64;
            let delay = known_ns.saturating_sub(want_ns);
            if *known_ns == played.close_ns && delay > bound {
                // Found only when the run was closed: the trace ends
                // before a sweep could see it, so no sweep's delay is
                // measured.
                checked -= 1;
                not_checked.push(format!(
                    "{} (found at the close)",
                    case.dir.file_name().unwrap_or_default().display()
                ));
                continue;
            }
            if delay > bound {
                failures.push(format!(
                    "[{}] {}: {id} breached at {want_ms} ms, known by the sweep at {} ms: \
                     {} ms after, past its stated D of {} ms (sweeps every {} ms)",
                    case.register,
                    case.dir.display(),
                    *known_ns as f64 / 1e6,
                    delay as f64 / 1e6,
                    bound as f64 / 1e6,
                    cadence as f64 / 1e6
                ));
            }
        }
        (failures, checked, not_checked)
    }

    /// Point 3 at the monitor's own cadence: every case with a breach is
    /// known within its rule's `D`.
    #[test]
    fn rlm_cases_are_known_within_the_stated_detection_delay() {
        let period = crate::interception::monitor::PERIOD.as_nanos() as u64;
        let (failures, checked, not_checked) = detection_delays(period);
        eprintln!("detection delay checked on {checked} cases; not here yet: {not_checked:#?}");
        assert!(failures.is_empty(), "{}", failures.join("\n"));
        assert!(checked > 0, "no case with a breach was checked");
    }

    /// Negative control: a monitor that swept less often than its stated
    /// `D` allows fails point 3, naming the case and both delays.
    #[test]
    fn a_sweep_slower_than_the_stated_delay_fails_point_three() {
        let d = crate::interception::monitor::PERIOD + crate::interception::monitor::CPU_LIMIT;
        let (failures, checked, _) = detection_delays(4 * d.as_nanos() as u64);
        assert!(checked > 0, "no case with a breach was checked");
        assert!(
            failures
                .iter()
                .any(|f| f.contains("past its stated D of 12 ms (sweeps every 48 ms)")),
            "{failures:#?}"
        );
    }

    /// rlm's run-time conformance cases (contract-semantics.md 5.2), at the
    /// pinned tag: each trace goes through this engine, and what it reports
    /// must be the verdict rlm's definition gives. rlm resolves each bound
    /// and its tolerance (the target's measured timers folded in), so this
    /// tests the monitor, not a second reading of the contract.
    #[test]
    fn rlm_trace_conformance() {
        use ros_launch_manifest_check::conformance::{TraceCheck, Verdict, trace_cases};
        let cases = trace_cases().unwrap();
        assert!(!cases.is_empty(), "rlm ships no run-time case");
        let mut failures = Vec::new();
        let mut breaches = Vec::new();
        let mut not_realized = Vec::new();
        for (i, case) in cases.iter().enumerate() {
            let tag = format!("conf{i}");
            LAST_VIOLATIONS.with(|l| l.borrow_mut().clear());
            let got = match &case.check {
                TraceCheck::Creations {
                    count,
                    deferred,
                    created_at_ms,
                    first_spin_ms,
                    ..
                } => {
                    let (played, unverified) = creations_played(
                        *count,
                        *deferred,
                        created_at_ms,
                        *first_spin_ms,
                        &tag,
                        None,
                    );
                    LAST_VIOLATIONS.with(|l| l.borrow_mut().clone_from(&played.out));
                    if played.out.contains("endpoint-count-runtime") {
                        Verdict::Violated
                    } else if unverified {
                        Verdict::Unverified
                    } else {
                        Verdict::Holds
                    }
                }
                TraceCheck::SourceLatencyExternal {
                    source_latency_ms,
                    max_latency_ms,
                    clock_offset_ms,
                    stamp_age_ms,
                    ..
                } => {
                    let mut t = transmission(*max_latency_ms, None);
                    t.clock_offset_ms = *clock_offset_ms;
                    let mut view = sub_view(t, false);
                    view.topics.get_mut("/t").unwrap().publishers.clear();
                    view.external_source_latency_ms
                        .insert("/t".into(), *source_latency_ms);
                    let (mut re, tmp) = trace_engine(view, &tag);
                    for (k, age) in stamp_age_ms.iter().enumerate() {
                        let at_ms = 100 * (k as u64 + 1);
                        let stamp = k as u32 + 1;
                        match age {
                            Some(age) => {
                                re.realtime_offset_ns = 1_000_000_000 + stamp as i128
                                    - at_ms as i128 * 1_000_000
                                    + *age as i128 * 1_000_000;
                                re.observe(&ev(
                                    crate::interception::EventKind::Take,
                                    "/t",
                                    9,
                                    at_ms,
                                    stamp,
                                ));
                            }
                            None => re.observe(&ev(
                                crate::interception::EventKind::Take,
                                "/t",
                                9,
                                at_ms,
                                0,
                            )),
                        }
                    }
                    let out = violations(&mut re, &tmp);
                    let unverified = re
                        .seen
                        .keys()
                        .any(|(r, _)| r == "source-latency-unverified");
                    let _ = std::fs::remove_dir_all(&tmp);
                    if out.contains("source-latency-external-runtime") {
                        Verdict::Violated
                    } else if unverified {
                        Verdict::Unverified
                    } else {
                        Verdict::Holds
                    }
                }
                // K52: the engine's judging of one call. play_launch's
                // timeout is computed at send + timeout, so a trace that
                // records it elsewhere cannot arise here.
                TraceCheck::CallTimeout {
                    timeout_ms,
                    attempts,
                    backoff_ms,
                    reaction,
                    sends_ms,
                    responses_ms,
                    timeouts_ms,
                    outputs_ms,
                    traced_ms,
                    route_ms,
                    epsilon_ms,
                    end_ms,
                    ..
                } => {
                    let computed = timeouts_ms
                        .iter()
                        .zip(sends_ms)
                        .all(|(t, s)| *t as f64 == *s as f64 + timeout_ms);
                    if !computed {
                        not_realized.push(case.dir.display().to_string());
                        continue;
                    }
                    let ns = |v: &[u64]| v.iter().map(|m| m * 1_000_000).collect::<Vec<_>>();
                    let w = call_timeout::OnTimeoutWatch {
                        timeout_ms: *timeout_ms,
                        attempts: *attempts,
                        backoff_ms: *backoff_ms,
                        reaction: reaction.clone(),
                        route_ms: *route_ms,
                        outputs: Vec::new(),
                        epsilon_ms: *epsilon_ms,
                    };
                    let t = call_timeout::Track {
                        sends: ns(sends_ms),
                        seqs: (0..sends_ms.len() as i64).collect(),
                        responses: ns(responses_ms),
                    };
                    let e = call_timeout::Evidence {
                        outputs: ns(outputs_ms),
                        traced: ns(traced_ms),
                        route_ms: *route_ms,
                        epsilon_ms: *epsilon_ms,
                    };
                    let (v, breach) = t.judge(&w, &e, end_ms * 1_000_000);
                    if let (Some(want), Some(got)) = (case.breach_ms, breach)
                        && (want * 1e6) as u64 != got
                    {
                        breaches.push(format!(
                            "[{}] {}: rlm breaches at {want} ms, this monitor at {} ms",
                            case.register,
                            case.dir.display(),
                            got as f64 / 1e6
                        ));
                    }
                    v
                }
                TraceCheck::Outage(t) => {
                    let out = run_sub_trace(t, None, false, &tag);
                    if out.contains("outage-runtime") {
                        Verdict::Violated
                    } else if out.contains("outage-unverified") {
                        Verdict::Unverified
                    } else {
                        Verdict::Holds
                    }
                }
                TraceCheck::Availability {
                    trace,
                    min,
                    over_ms,
                } => {
                    let out = run_sub_trace(trace, Some((*min, *over_ms)), false, &tag);
                    if out.contains("availability-runtime") {
                        Verdict::Violated
                    } else if out.contains("availability-unverified") {
                        Verdict::Unverified
                    } else {
                        Verdict::Holds
                    }
                }
                TraceCheck::Outages {
                    trace,
                    max,
                    in_ms,
                    nominal_gap_ms,
                } => {
                    let out = run_sub_trace_with(
                        trace,
                        None,
                        Some((*max, *in_ms, *nominal_gap_ms)),
                        false,
                        &tag,
                    );
                    if out.contains("outages-runtime") {
                        Verdict::Violated
                    } else if out.contains("outages-unverified") {
                        Verdict::Unverified
                    } else {
                        Verdict::Holds
                    }
                }
                TraceCheck::Lossless(t) => {
                    let out = run_sub_trace(t, None, true, &tag);
                    // rlm v0.3.65: a subscriber with no `max_latency` has
                    // no instant at which a sample is settled, so it is
                    // unverified, not violated, even with a sample never
                    // taken.
                    if out.contains("lossless-runtime") {
                        Verdict::Violated
                    } else if out.contains("lossless-unverified") {
                        Verdict::Unverified
                    } else {
                        Verdict::Holds
                    }
                }
                TraceCheck::MinRate {
                    min_rate_hz,
                    tolerance_ms,
                    publish_at_ms,
                    end_ms,
                    ..
                } => {
                    let (played, unverified) = min_rate_played(
                        *min_rate_hz,
                        *tolerance_ms,
                        publish_at_ms,
                        *end_ms,
                        &tag,
                        None,
                    );
                    if played.out.contains("rate-hierarchy-runtime") {
                        Verdict::Violated
                    } else if unverified {
                        Verdict::Unverified
                    } else {
                        Verdict::Holds
                    }
                }
                TraceCheck::SubMinRate {
                    min_rate_hz,
                    tolerance_ms,
                    take_at_ms,
                    end_ms,
                    ..
                } => {
                    let (played, unverified) = sub_min_rate_played(
                        *min_rate_hz,
                        *tolerance_ms,
                        take_at_ms,
                        *end_ms,
                        &tag,
                        None,
                    );
                    if played.out.contains("sub-rate-runtime") {
                        Verdict::Violated
                    } else if unverified {
                        Verdict::Unverified
                    } else {
                        Verdict::Holds
                    }
                }
                TraceCheck::Miss {
                    max_latency_ms,
                    window,
                    max_consecutive,
                    latency_ms,
                    ..
                } => {
                    let played = miss_played(
                        *max_latency_ms,
                        *window,
                        *max_consecutive,
                        latency_ms,
                        &tag,
                        None,
                    );
                    let out = played.out;
                    // A late output under a stated miss is a counted miss,
                    // never a violation of its own (#278): any error
                    // breaks a `holds` verdict.
                    if out.contains("miss-window-runtime")
                        || out.contains("miss-consecutive-runtime")
                    {
                        Verdict::Violated
                    } else if out.contains("max-latency-runtime") {
                        Verdict::Unverified
                    } else {
                        Verdict::Holds
                    }
                }
            };
            if got != case.verdict {
                failures.push(format!(
                    "[{}] {}: rlm says {:?}, this monitor gives {got:?}",
                    case.register,
                    case.dir.display(),
                    case.verdict
                ));
            }
            // The first breach instant (rlm v0.3.66, #32): where the case
            // states one, the monitor's violation carries it (#84).
            let rule = match &case.check {
                TraceCheck::Outage(_) => "outage-runtime",
                TraceCheck::Availability { .. } => "availability-runtime",
                TraceCheck::Outages { .. } => "outages-runtime",
                TraceCheck::Lossless(_) => "lossless-runtime",
                TraceCheck::MinRate { .. } => "rate-hierarchy-runtime",
                TraceCheck::SubMinRate { .. } => "sub-rate-runtime",
                TraceCheck::Miss { .. } => "miss-",
                TraceCheck::Creations { .. } => "endpoint-count-runtime",
                _ => continue,
            };
            if let Some(want) = case.breach_ms {
                let out = LAST_VIOLATIONS.with(|l| l.borrow().clone());
                let have = first_breach_ns(&out, rule);
                if have != Some((want * 1e6).round() as u64) {
                    breaches.push(format!(
                        "[{}] {}: rlm's first breach is at {want} ms, this monitor's {rule} \
                         says {:?} ms",
                        case.register,
                        case.dir.display(),
                        have.map(|n| n as f64 / 1e6)
                    ));
                }
            }
        }
        eprintln!("not realized here yet: {not_realized:#?}");
        assert!(failures.is_empty(), "{}", failures.join("\n"));
        assert!(breaches.is_empty(), "{}", breaches.join("\n"));
    }

    /// `min_interarrival` at a subscriber (register K13): two takes 5 ms
    /// apart break a 10 ms bound; 10 ms apart do not.
    #[test]
    fn f4_min_interarrival_at_the_subscriber() {
        use crate::interception::EventKind::Take;
        let view = || {
            let mut v = sub_view(view::SubTransmission::default(), false);
            v.sub_arrival.insert(
                "/s/in".into(),
                timing::ArrivalCurve {
                    rate_hz: None,
                    burst: None,
                    min_interarrival_ns: Some(10_000_000),
                },
            );
            v
        };
        for (gap, fires, tag) in [(10u64, false, "ia1"), (5, true, "ia2")] {
            let (mut re, tmp) = trace_engine(view(), tag);
            re.observe(&ev(Take, "/t", 9, 100, 1));
            re.observe(&ev(Take, "/t", 9, 100 + gap, 2));
            let out = violations(&mut re, &tmp);
            assert_eq!(
                out.contains("arrival-curve-runtime"),
                fires,
                "gap {gap}: {out}"
            );
            let _ = std::fs::remove_dir_all(&tmp);
        }
    }

    /// A feedback loop (rlm docs/design/feedback-loops.md): every publish
    /// on its topic is both an input and an output, so the stamp-based chain
    /// monitors are kept off it (`ScopePathView::is_loop`) and its latency is
    /// judged on the data-age tracker's loop samples alone. Restamped
    /// publishes on the topic judge nothing by stamp. Measured on carried
    /// stamps, a traversal over the bound is a violation; attributed through
    /// a sampled hop, it is logged unverified and judges nothing.
    #[test]
    fn a_feedback_loop_is_judged_on_its_loop_samples() {
        use crate::interception::{EventKind::Publish, chains::TopicLoop};
        let view = || {
            let mut view = ContractView::default();
            view.topics.insert(
                "/x".into(),
                view::TopicView {
                    msg_type: "std_msgs/msg/Header".into(),
                    ..Default::default()
                },
            );
            view.scope_paths.push(view::ScopePathView {
                earliest: false,
                name: "x.loop".into(),
                input_topics: vec!["/x".into()],
                output_topics: vec!["/x".into()],
                max_latency_ms: Some(50.0),
                max_jitter_ms: Some(1.0),
                miss: Some(drop::DropBound {
                    window: None,
                    max_consecutive: Some(0),
                }),
            });
            view
        };
        let sample = |max: f64, estimated: f64| TopicLoop {
            topic: "/x".into(),
            samples: 30,
            p50_ms: Some(max),
            p99_ms: Some(max),
            max_ms: Some(max),
            recent_p50_ms: Some(max),
            estimated_share: estimated,
        };

        // Restamped publishes on the loop's topic: nothing fires by stamp,
        // and a sample within the bound is clean.
        let (mut re, tmp) = trace_engine(view(), "loop-a");
        for k in 1..=30u32 {
            re.observe(&ev(Publish, "/x", 1, u64::from(k) * 100, k));
        }
        re.tick(10_000 * 1_000_000);
        re.judge_loops(&[sample(40.0, 0.0)], 10_000 * 1_000_000);
        let out = violations(&mut re, &tmp);
        for rule in [
            "max-latency-runtime",
            "max-jitter-runtime",
            "miss-",
            "loop-latency-runtime",
        ] {
            assert!(!out.contains(rule), "{rule}: {out}");
        }
        let _ = std::fs::remove_dir_all(&tmp);

        // Measured over the bound: a violation.
        let (mut re, tmp) = trace_engine(view(), "loop-b");
        re.judge_loops(&[sample(80.0, 0.0)], 1);
        assert!(violations(&mut re, &tmp).contains("loop-latency-runtime"));
        let _ = std::fs::remove_dir_all(&tmp);

        // Attributed over the bound: unverified, not a violation.
        let (mut re, tmp) = trace_engine(view(), "loop-c");
        re.judge_loops(&[sample(80.0, 1.0)], 1);
        assert!(!violations(&mut re, &tmp).contains("loop-latency-runtime"));
        assert!(
            re.seen
                .contains_key(&("latency-unverified".to_string(), "x.loop".to_string()))
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// `max_jitter` on an event chain (register K13): latencies 10 ms and
    /// 14 ms span 4 ms, within 5; a third at 17 ms spans 7, past it.
    #[test]
    fn f4_max_jitter_on_an_event_chain() {
        use crate::interception::EventKind::Publish;
        let mut view = ContractView::default();
        for t in ["/in", "/out"] {
            view.topics.insert(
                t.into(),
                view::TopicView {
                    msg_type: "std_msgs/msg/Header".into(),
                    ..Default::default()
                },
            );
        }
        view.scope_paths.push(view::ScopePathView {
            earliest: false,
            name: "c".into(),
            input_topics: vec!["/in".into()],
            output_topics: vec!["/out".into()],
            max_latency_ms: None,
            max_jitter_ms: Some(5.0),
            miss: None,
        });
        let (mut re, tmp) = trace_engine(view, "mj");
        for (k, lat) in [(1u32, 10u64), (2, 14)] {
            re.observe(&ev(Publish, "/in", 1, u64::from(k) * 100, k));
            re.observe(&ev(Publish, "/out", 2, u64::from(k) * 100 + lat, k));
        }
        assert!(!violations(&mut re, &tmp).contains("max-jitter-runtime"));
        re.observe(&ev(Publish, "/in", 1, 300, 3));
        re.observe(&ev(Publish, "/out", 2, 317, 3));
        assert!(violations(&mut re, &tmp).contains("max-jitter-runtime"));
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// The order the rings are read is not a fact of the trace (#82): an
    /// output read before the input publish carrying its stamp is judged
    /// when the input is read. Late by 30 ms against 20 is a violation in
    /// either order, and 10 ms is not; the miss monitor counts neither as a
    /// miss when on time.
    #[test]
    fn a_chain_output_read_before_its_input_is_judged_when_the_input_is_read() {
        use crate::interception::EventKind::Publish;
        let view = || {
            let mut view = ContractView::default();
            for t in ["/in", "/out"] {
                view.topics.insert(
                    t.into(),
                    view::TopicView {
                        msg_type: "std_msgs/msg/Header".into(),
                        ..Default::default()
                    },
                );
            }
            view.scope_paths.push(view::ScopePathView {
                earliest: false,
                name: "c".into(),
                input_topics: vec!["/in".into()],
                output_topics: vec!["/out".into()],
                max_latency_ms: Some(20.0),
                max_jitter_ms: None,
                miss: Some(drop::DropBound {
                    window: None,
                    max_consecutive: Some(0),
                }),
            });
            view
        };
        let run = |out_first: bool, latency: u64, tag: &str| {
            let (mut re, tmp) = trace_engine(view(), tag);
            for k in 1..=3u32 {
                let t_in = u64::from(k) * 100;
                let input = ev(Publish, "/in", 1, t_in, k);
                let output = ev(Publish, "/out", 2, t_in + latency, k);
                if out_first {
                    re.observe(&output);
                    re.observe(&input);
                } else {
                    re.observe(&input);
                    re.observe(&output);
                }
            }
            re.tick(1_000 * 1_000_000);
            let out = violations(&mut re, &tmp);
            let _ = std::fs::remove_dir_all(&tmp);
            out
        };
        for out_first in [false, true] {
            // A miss is stated, so a late output is judged by the window
            // (#278), not as max-latency-runtime.
            let late = run(out_first, 30, &format!("ro_late_{out_first}"));
            assert!(
                late.contains("miss-consecutive-runtime"),
                "{out_first}: {late}"
            );
            assert!(!late.contains("max-latency-runtime"), "{out_first}: {late}");
            let on_time = run(out_first, 10, &format!("ro_ok_{out_first}"));
            assert!(
                !on_time.contains("max-latency-runtime"),
                "{out_first}: {on_time}"
            );
            assert!(!on_time.contains("miss-"), "{out_first}: {on_time}");
        }
    }

    /// A missing output is a violation at the input's deadline, once the
    /// chain has carried a stamp at all (#83). Before the first matched
    /// instance nothing is judged, since a chain that does not carry stamps
    /// would read as missing every time.
    #[test]
    fn a_missing_chain_output_is_reported_at_its_deadline() {
        use crate::interception::EventKind::Publish;
        let mut view = ContractView::default();
        for t in ["/in", "/out"] {
            view.topics.insert(
                t.into(),
                view::TopicView {
                    msg_type: "std_msgs/msg/Header".into(),
                    ..Default::default()
                },
            );
        }
        view.scope_paths.push(view::ScopePathView {
            earliest: false,
            name: "c".into(),
            input_topics: vec!["/in".into()],
            output_topics: vec!["/out".into()],
            max_latency_ms: Some(20.0),
            max_jitter_ms: None,
            miss: None,
        });
        let ms = 1_000_000;
        let (mut re, tmp) = trace_engine(view.clone(), "missing_unarmed");
        // Not armed: inputs with no output at all are not judged.
        re.observe(&ev(Publish, "/in", 1, 100, 1));
        re.tick(500 * ms);
        assert!(!violations(&mut re, &tmp).contains("max-latency-runtime"));
        let _ = std::fs::remove_dir_all(&tmp);

        let (mut re, tmp) = trace_engine(view, "missing_armed");
        re.observe(&ev(Publish, "/in", 1, 100, 1));
        re.observe(&ev(Publish, "/out", 2, 110, 1));
        re.observe(&ev(Publish, "/in", 1, 200, 2));
        // Before the deadline (220 ms): nothing yet.
        re.tick(215 * ms);
        assert!(!violations(&mut re, &tmp).contains("max-latency-runtime"));
        // After it, with no output: a violation, though none ever comes.
        re.tick(225 * ms);
        let out = violations(&mut re, &tmp);
        let _ = std::fs::remove_dir_all(&tmp);
        assert!(out.contains("max-latency-runtime"), "{out}");
        assert!(out.contains("no output carried the stamp"), "{out}");
    }

    /// #363 (autoware-contract #155, the shape of run M4): an input topic
    /// publishes one stamp three times, and the chain's first output carries
    /// it. The output answers every publish of the stamp and must meet the
    /// first, so its latency runs from the first: 700 ms against a 500 ms
    /// bound, a violation. Timed from the last publish it read 100 ms and
    /// passed, and with no earlier output the deadline monitor was not armed
    /// to catch it. Once answered, a later publish of the stamp is a new
    /// instance, timed from itself.
    #[test]
    fn a_chain_output_is_timed_from_the_first_publish_of_its_stamp() {
        use crate::interception::EventKind::Publish;
        let view = |max_ms: f64| {
            let mut view = ContractView::default();
            for t in ["/in", "/out"] {
                view.topics.insert(
                    t.into(),
                    view::TopicView {
                        msg_type: "std_msgs/msg/Header".into(),
                        ..Default::default()
                    },
                );
            }
            view.scope_paths.push(view::ScopePathView {
                earliest: false,
                name: "c".into(),
                input_topics: vec!["/in".into()],
                output_topics: vec!["/out".into()],
                max_latency_ms: Some(max_ms),
                max_jitter_ms: None,
                miss: None,
            });
            view
        };
        let (mut re, tmp) = trace_engine(view(500.0), "first_pub_m4");
        for t in [100, 600, 700] {
            re.observe(&ev(Publish, "/in", 1, t, 1));
        }
        re.observe(&ev(Publish, "/out", 2, 800, 1));
        let out = violations(&mut re, &tmp);
        let _ = std::fs::remove_dir_all(&tmp);
        assert!(out.contains("max-latency-runtime"), "{out}");
        assert!(out.contains("observed latency 700.00 ms"), "{out}");

        // Answered at 150 (50 ms); the stamp's next publish, at 1000, is
        // answered at 1020: 20 ms, not 920 ms from the first.
        let (mut re, tmp) = trace_engine(view(100.0), "first_pub_new_instance");
        re.observe(&ev(Publish, "/in", 1, 100, 1));
        re.observe(&ev(Publish, "/out", 2, 150, 1));
        re.observe(&ev(Publish, "/in", 1, 1000, 1));
        re.observe(&ev(Publish, "/out", 2, 1020, 1));
        let out = violations(&mut re, &tmp);
        let _ = std::fs::remove_dir_all(&tmp);
        assert!(!out.contains("max-latency-runtime"), "{out}");

        // A fan-in: the output carries the stamp of one input, and is timed
        // from that input's first unanswered publish of it, as a single
        // input's is.
        let mut fan_in = view(500.0);
        fan_in.topics.insert(
            "/b".into(),
            view::TopicView {
                msg_type: "std_msgs/msg/Header".into(),
                ..Default::default()
            },
        );
        fan_in.scope_paths[0].input_topics.push("/b".into());
        let (mut re, tmp) = trace_engine(fan_in, "first_pub_fan_in");
        for t in [100, 600, 700] {
            re.observe(&ev(Publish, "/in", 1, t, 1));
            re.observe(&ev(Publish, "/b", 3, t, 50 + t as u32));
        }
        re.observe(&ev(Publish, "/out", 2, 800, 1));
        let out = violations(&mut re, &tmp);
        let _ = std::fs::remove_dir_all(&tmp);
        assert!(out.contains("observed latency 700.00 ms"), "{out}");
    }

    /// #363 (review): an output whose stamp lost its first publish, evicted
    /// past `StampTimes::CAPACITY` unanswered stamps and published again,
    /// is not timed from the later publish, which would read low: it is
    /// latency-unverified, said once, and no violation.
    #[test]
    fn an_output_whose_stamp_lost_its_first_publish_is_unverified() {
        use crate::interception::EventKind::Publish;
        let mut view = ContractView::default();
        for t in ["/in", "/out"] {
            view.topics.insert(
                t.into(),
                view::TopicView {
                    msg_type: "std_msgs/msg/Header".into(),
                    ..Default::default()
                },
            );
        }
        view.scope_paths.push(view::ScopePathView {
            earliest: false,
            name: "c".into(),
            input_topics: vec!["/in".into()],
            output_topics: vec!["/out".into()],
            max_latency_ms: Some(500.0),
            max_jitter_ms: None,
            miss: None,
        });
        let (mut re, tmp) = trace_engine(view, "first_pub_lost");
        // Stamp 1 at 100 ms, then more unanswered stamps than are held.
        re.observe(&ev(Publish, "/in", 1, 100, 1));
        for k in 0..StampTimes::CAPACITY as u32 {
            re.observe(&ev(Publish, "/in", 1, 101 + u64::from(k) / 100, 2 + k));
        }
        // Stamp 1 again, and its output 100 ms later: 900 ms from the first.
        re.observe(&ev(Publish, "/in", 1, 900, 1));
        re.observe(&ev(Publish, "/out", 2, 1000, 1));
        let out = violations(&mut re, &tmp);
        let _ = std::fs::remove_dir_all(&tmp);
        assert!(!out.contains("max-latency-runtime"), "{out}");
        assert!(
            re.seen.contains_key(&(
                "latency-unverified".to_string(),
                "c (first publish)".to_string()
            )),
            "{:?}",
            re.seen.keys().collect::<Vec<_>>()
        );
    }

    /// `route: earliest` (rlm v0.3.54): an event chain judged on the first
    /// output reflecting an input. The first output carrying stamp 1 comes
    /// 10 ms after the input, a second (a slower route) 50 ms after it: an
    /// earliest chain with a 20 ms bound judges only the first; a latest one
    /// judges both, and the second violates.
    #[test]
    fn an_earliest_chain_judges_only_the_first_output_per_stamp() {
        use crate::interception::EventKind::Publish;
        let view = |earliest: bool| {
            let mut view = ContractView::default();
            for t in ["/in", "/out"] {
                view.topics.insert(
                    t.into(),
                    view::TopicView {
                        msg_type: "std_msgs/msg/Header".into(),
                        ..Default::default()
                    },
                );
            }
            view.scope_paths.push(view::ScopePathView {
                earliest,
                name: "c".into(),
                input_topics: vec!["/in".into()],
                output_topics: vec!["/out".into()],
                max_latency_ms: Some(20.0),
                max_jitter_ms: None,
                miss: None,
            });
            view
        };
        for (earliest, tag) in [(true, "er-e"), (false, "er-l")] {
            let (mut re, tmp) = trace_engine(view(earliest), tag);
            re.observe(&ev(Publish, "/in", 1, 100, 1));
            re.observe(&ev(Publish, "/out", 2, 110, 1));
            re.observe(&ev(Publish, "/out", 2, 150, 1));
            assert_eq!(
                violations(&mut re, &tmp).contains("max-latency-runtime"),
                !earliest,
                "earliest = {earliest}"
            );
            let _ = std::fs::remove_dir_all(&tmp);
        }
    }

    /// Register K23: a chain whose output never carries an input's stamp
    /// is said unverified once; one whose output does is not.
    #[test]
    fn k23_a_chain_without_carried_stamps_is_unverified() {
        use crate::interception::EventKind::Publish;
        let view = || {
            let mut view = ContractView::default();
            for t in ["/in", "/out"] {
                view.topics.insert(
                    t.into(),
                    view::TopicView {
                        msg_type: "std_msgs/msg/Header".into(),
                        ..Default::default()
                    },
                );
            }
            view.scope_paths.push(view::ScopePathView {
                earliest: false,
                name: "c".into(),
                input_topics: vec!["/in".into()],
                output_topics: vec!["/out".into()],
                max_latency_ms: Some(50.0),
                max_jitter_ms: None,
                miss: None,
            });
            view
        };
        let key = ("latency-unverified".to_string(), "c".to_string());
        for (restamp, tag) in [(true, "k23a"), (false, "k23b")] {
            let (mut re, tmp) = trace_engine(view(), tag);
            for k in 1..=25u32 {
                let t = u64::from(k) * 100;
                re.observe(&ev(Publish, "/in", 1, t, k));
                let out_stamp = if restamp { k + 1000 } else { k };
                re.observe(&ev(Publish, "/out", 2, t + 5, out_stamp));
            }
            assert_eq!(re.seen.contains_key(&key), restamp, "restamp {restamp}");
            let _ = std::fs::remove_dir_all(&tmp);
        }
    }

    /// Register K28: a guard with no stated detector is never judged
    /// silent by a constant; the detection is said unverified instead.
    /// With a stated detector the same silence is detected.
    #[test]
    fn k28_silence_without_a_detector_is_unverified() {
        use crate::interception::EventKind::Publish;
        for (silence_ms, tag) in [(None, "k28a"), (Some(100.0), "k28b")] {
            let mut view = ContractView::default();
            view.topics.insert(
                "/scan".into(),
                view::TopicView {
                    msg_type: "std_msgs/msg/Header".into(),
                    ..Default::default()
                },
            );
            view.hazards.push(view::HazardWatch {
                key: "s/blind".into(),
                guards: vec!["/scan".into()],
                sinks: vec![],
                ftti_ms: None,
                settle_ms: None,
                silence_ms,
                via_diagnostics: false,
                detectors: vec![],
                off_host_sinks: vec![],
            });
            let (mut re, tmp) = trace_engine(view, tag);
            for k in 1..=6u32 {
                re.observe(&ev(Publish, "/scan", 1, u64::from(k) * 10, k));
            }
            re.tick(10_000 * 1_000_000);
            let out = violations(&mut re, &tmp);
            let unverified = re.seen.contains_key(&(
                "detection-unverified".to_string(),
                "s/blind /scan".to_string(),
            ));
            assert_eq!(
                out.contains("hazard-detected"),
                silence_ms.is_some(),
                "{out}"
            );
            assert_eq!(unverified, silence_ms.is_none());
            let _ = std::fs::remove_dir_all(&tmp);
        }
    }

    /// Register K15: each publisher is judged by its own `min_rate`. A
    /// 100 Hz publisher `/fast` that stalls for 200 ms beside a 1 Hz
    /// publisher `/slow` on the same topic is a violation (the old reading
    /// judged it against 1 Hz); a third, undeclared publisher `/other` that
    /// goes quiet is judged by nothing. Each handle's owner arrives as
    /// `EndpointOwner` before its init, as the interceptor sends it.
    #[test]
    fn k15_each_publisher_is_judged_by_its_own_min_rate() {
        use crate::interception::EventKind::{EndpointOwner, Publish, PublisherInit};
        let mut view = ContractView::default();
        view.topics.insert(
            "/r".into(),
            view::TopicView {
                msg_type: "std_msgs/msg/Header".into(),
                publishers: vec!["/fast/out".into(), "/slow/out".into()],
                subscribers: vec![],
                lossless: false,
            },
        );
        for (p, hz) in [("/fast/out", 100.0), ("/slow/out", 1.0)] {
            view.pub_min_rate.insert(p.into(), hz);
            view.pub_rate_tolerance_ms.insert(p.into(), 1.0);
        }
        let owned = |re: &mut RuleEngine, node: &str, handle: u64| {
            let mut o = ev(EndpointOwner, "/r", handle, 0, 0);
            o.topic_hash = fnv1a(node.as_bytes());
            re.observe(&o);
            re.observe(&ev(PublisherInit, "/r", handle, 0, 0));
        };
        // `/fast` stalls (200 ms) past its own 11 ms bound.
        let (mut re, tmp) = trace_engine(view.clone(), "k15a");
        owned(&mut re, "/fast", 1);
        owned(&mut re, "/slow", 2);
        for t in [0u64, 10, 20, 220] {
            re.observe(&ev(Publish, "/r", 1, t, 0));
        }
        re.observe(&ev(Publish, "/r", 2, 0, 0));
        re.observe(&ev(Publish, "/r", 2, 220, 0));
        let out = violations(&mut re, &tmp);
        assert!(
            out.contains("rate-hierarchy-runtime"),
            "the fast stall: {out}"
        );
        let _ = std::fs::remove_dir_all(&tmp);
        // An undeclared publisher's silence is not a violation, and neither
        // is `/slow` publishing within its own 1 Hz.
        let (mut re, tmp) = trace_engine(view, "k15b");
        owned(&mut re, "/slow", 2);
        owned(&mut re, "/other", 3);
        for t in [0u64, 900] {
            re.observe(&ev(Publish, "/r", 2, t, 0));
        }
        re.observe(&ev(Publish, "/r", 3, 0, 0));
        re.observe(&ev(Publish, "/r", 3, 900, 0));
        re.tick(950 * 1_000_000);
        let out = violations(&mut re, &tmp);
        assert!(!out.contains("rate-hierarchy-runtime"), "{out}");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Register K15: a subscription is judged by its own `max_outage`, not
    /// by another subscriber's tighter one on the same topic.
    #[test]
    fn k15_a_subscription_is_judged_by_its_own_max_outage() {
        use crate::interception::EventKind::{EndpointOwner, SubscriptionInit, Take};
        let mut view = ContractView::default();
        view.topics.insert(
            "/t".into(),
            view::TopicView {
                msg_type: "std_msgs/msg/Header".into(),
                publishers: vec![],
                subscribers: vec!["/tight/in".into(), "/loose/in".into()],
                lossless: false,
            },
        );
        view.sub_transmission
            .insert("/tight/in".into(), transmission(None, Some(1.0)));
        view.sub_transmission
            .insert("/loose/in".into(), transmission(None, Some(1e9)));
        let (mut re, tmp) = trace_engine(view, "k15c");
        let mut o = ev(EndpointOwner, "/t", 5, 0, 0);
        o.topic_hash = fnv1a(b"/loose");
        re.observe(&o);
        re.observe(&ev(SubscriptionInit, "/t", 5, 0, 0));
        // 100 ms between takes: past the tight bound, within the loose one
        // this subscription declares.
        re.observe(&ev(Take, "/t", 5, 10, 1));
        re.observe(&ev(Take, "/t", 5, 110, 2));
        re.tick(120 * 1_000_000);
        let out = violations(&mut re, &tmp);
        assert!(!out.contains("outage-runtime"), "{out}");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// #141: `transport-runtime` times each take against its link's
    /// `max_transport` (5 ms), widened by ε (2 ms) where the target states
    /// one; a take read before its publish waits for it. An untimed link
    /// and an unstamped topic are unverified, said once, never passed.
    #[test]
    fn transport_runtime_times_each_take_against_its_links_bound() {
        use crate::interception::EventKind::{Publish, SubscriptionInit, Take};
        let view_with = |synced: bool, eps: Option<f64>| {
            let mut view = ContractView::default();
            view.topics.insert(
                "/t".into(),
                view::TopicView {
                    msg_type: "std_msgs/msg/Header".into(),
                    publishers: vec![],
                    subscribers: vec!["/n/in".into()],
                    lossless: false,
                },
            );
            view.sub_transport.insert(
                "/n/in".into(),
                view::SubTransport {
                    link: "hop".into(),
                    max_transport_ms: 5.0,
                    synced,
                    clock_offset_ms: eps,
                },
            );
            view
        };

        // Synced, no ε: 4 ms within; 9 ms over (its take read before its
        // publish); 12 ms over again, counted, not written twice.
        let (mut re, tmp) = trace_engine(view_with(true, None), "t141a");
        re.observe(&ev(SubscriptionInit, "/t", 5, 0, 0));
        re.observe(&ev(Publish, "/t", 1, 100, 1));
        re.observe(&ev(Take, "/t", 5, 104, 1));
        re.observe(&ev(Take, "/t", 5, 209, 2));
        re.observe(&ev(Publish, "/t", 1, 200, 2));
        re.observe(&ev(Publish, "/t", 1, 300, 3));
        re.observe(&ev(Take, "/t", 5, 312, 3));
        // A take whose publish is never read is not judged, and counted.
        re.observe(&ev(Take, "/t", 5, 320, 9));
        re.finish(400 * 1_000_000);
        let out = violations(&mut re, &tmp);
        assert_eq!(out.matches("transport-runtime").count(), 1, "{out}");
        assert!(out.contains("9.00 ms after its publish"), "{out}");
        assert!(out.contains("\"breach_ns\":209000000"), "{out}");
        let t = &re.transport[&(fnv1a(b"/t"), 5)];
        assert_eq!((t.timed, t.over, t.worst_ns), (3, 2, 12_000_000));
        assert_eq!((t.unpaired, t.dropped), (1, 0));
        assert!(
            re.seen
                .contains_key(&("transport-summary".into(), "/n/in".into()))
        );
        let _ = std::fs::remove_dir_all(&tmp);

        // ε = 2 ms: 6 ms is undecided (noted), 8 ms over.
        let (mut re, tmp) = trace_engine(view_with(false, Some(2.0)), "t141b");
        re.observe(&ev(SubscriptionInit, "/t", 5, 0, 0));
        re.observe(&ev(Publish, "/t", 1, 100, 1));
        re.observe(&ev(Take, "/t", 5, 106, 1));
        let out = violations(&mut re, &tmp);
        assert!(!out.contains("transport-runtime"), "{out}");
        assert!(
            re.seen
                .contains_key(&("transport-unverified".into(), "/n/in".into()))
        );
        re.observe(&ev(Publish, "/t", 1, 200, 2));
        re.observe(&ev(Take, "/t", 5, 208, 2));
        assert_eq!(
            violations(&mut re, &tmp)
                .matches("transport-runtime")
                .count(),
            1
        );
        let _ = std::fs::remove_dir_all(&tmp);

        // Not synced and no ε: not judged, whatever the takes.
        let (mut re, tmp) = trace_engine(view_with(false, None), "t141c");
        re.observe(&ev(SubscriptionInit, "/t", 5, 0, 0));
        re.observe(&ev(Publish, "/t", 1, 100, 1));
        re.observe(&ev(Take, "/t", 5, 190, 1));
        re.finish(400 * 1_000_000);
        assert!(!violations(&mut re, &tmp).contains("transport-runtime"));
        assert!(re.transport.is_empty());
        assert!(
            re.seen
                .contains_key(&("transport-unverified".into(), "/n/in".into()))
        );
        let _ = std::fs::remove_dir_all(&tmp);

        // No stamp: a take cannot be matched to its publish.
        let (mut re, tmp) = trace_engine(view_with(true, None), "t141d");
        re.observe(&ev(SubscriptionInit, "/t", 5, 0, 0));
        re.observe(&ev(Publish, "/t", 1, 100, 0));
        re.observe(&ev(Take, "/t", 5, 190, 0));
        re.finish(400 * 1_000_000);
        assert!(!violations(&mut re, &tmp).contains("transport-runtime"));
        assert!(
            re.seen
                .contains_key(&("transport-unverified".into(), "/n/in".into()))
        );
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Register K31: `fault_reaction.within` from the violation (last
    /// guard publish + the 100 ms lease): a reaction 30 ms after it fits a
    /// 50 ms `within`; 80 ms after it, or none at all, is a violation.
    #[test]
    fn k31_fault_reaction_within_is_judged() {
        use crate::interception::EventKind::Publish;
        for (react_at, fires, tag) in [
            (Some(190u64), false, "k31a"),
            (Some(240), true, "k31b"),
            (None, true, "k31c"),
        ] {
            let mut view = ContractView::default();
            for t in ["/scan", "/brake"] {
                view.topics.insert(
                    t.into(),
                    view::TopicView {
                        msg_type: "std_msgs/msg/Header".into(),
                        ..Default::default()
                    },
                );
            }
            view.hazards.push(view::HazardWatch {
                key: "s/blind".into(),
                guards: vec!["/scan".into()],
                sinks: vec!["/brake".into()],
                ftti_ms: None,
                settle_ms: None,
                silence_ms: Some(100.0),
                via_diagnostics: false,
                detectors: vec![view::Detector {
                    guard: "/scan".into(),
                    subscriber: "/ctl/scan".into(),
                    silence_ms: Some(100.0),
                    within_ms: Some(50.0),
                }],
                off_host_sinks: vec![],
            });
            let (mut re, tmp) = trace_engine(view, tag);
            for k in 1..=6u32 {
                re.observe(&ev(Publish, "/scan", 1, u64::from(k) * 10, k));
            }
            // The violation is at 60 + 100 = 160 ms.
            if let Some(t) = react_at {
                re.observe(&ev(Publish, "/brake", 2, t, 1000));
            }
            re.tick(250 * 1_000_000);
            re.tick(400 * 1_000_000);
            let out = violations(&mut re, &tmp);
            assert_eq!(
                out.contains("reaction-within-runtime"),
                fires,
                "reaction at {react_at:?}: {out}"
            );
            let _ = std::fs::remove_dir_all(&tmp);
        }
    }

    /// `fault_reaction.within` is the detecting subscriber's own (4.3, rlm
    /// 21fc9c2). On one guard, `/a` detects at 100 ms with 200 ms to react
    /// and `/b` at 150 ms with 50 ms: `/a`'s bound runs out first, so a
    /// reaction 250 ms after the fault is in time. The old monitor took the
    /// fastest detector with the tightest `within` of any subscriber and
    /// reported it late. A reaction past `/a`'s own deadline still is.
    #[test]
    fn the_subscriber_whose_bound_ran_out_first_decides_within() {
        use crate::interception::EventKind::Publish;
        for (react_at, fires, tag) in [(310u64, false, "k31d1"), (370, true, "k31d2")] {
            let mut view = ContractView::default();
            for t in ["/scan", "/brake"] {
                view.topics.insert(
                    t.into(),
                    view::TopicView {
                        msg_type: "std_msgs/msg/Header".into(),
                        ..Default::default()
                    },
                );
            }
            let detector = |subscriber: &str, silence, within| view::Detector {
                guard: "/scan".into(),
                subscriber: subscriber.into(),
                silence_ms: Some(silence),
                within_ms: Some(within),
            };
            view.hazards.push(view::HazardWatch {
                key: "s/blind".into(),
                guards: vec!["/scan".into()],
                sinks: vec!["/brake".into()],
                ftti_ms: None,
                settle_ms: None,
                silence_ms: Some(100.0),
                via_diagnostics: false,
                detectors: vec![detector("/b", 150.0, 50.0), detector("/a", 100.0, 200.0)],
                off_host_sinks: vec![],
            });
            let (mut re, tmp) = trace_engine(view, tag);
            for k in 1..=6u32 {
                re.observe(&ev(Publish, "/scan", 1, u64::from(k) * 10, k));
            }
            // The fault is the last publish at 60 ms; /a's deadline 360 ms.
            re.observe(&ev(Publish, "/brake", 2, react_at, 1000));
            re.tick(400 * 1_000_000);
            re.tick(500 * 1_000_000);
            let out = violations(&mut re, &tmp);
            assert_eq!(
                out.contains("reaction-within-runtime"),
                fires,
                "reaction at {react_at}: {out}"
            );
            let _ = std::fs::remove_dir_all(&tmp);
        }
    }

    /// rlm K34: a watchdog's timer path reacts at its next tick. Its 10 Hz
    /// period and 5 ms are inside a 110 ms `within`: an output 105 ms after
    /// the violation (a tick just missed) fits, 115 ms does not.
    #[test]
    fn k34_a_polled_reaction_is_judged_with_its_period_inside_within() {
        use crate::interception::EventKind::Publish;
        for (react_at, fires, tag) in [(265u64, false, "k34a"), (275, true, "k34b")] {
            let mut view = ContractView::default();
            for t in ["/hb", "/stop"] {
                view.topics.insert(
                    t.into(),
                    view::TopicView {
                        msg_type: "std_msgs/msg/Header".into(),
                        ..Default::default()
                    },
                );
            }
            view.hazards.push(view::HazardWatch {
                key: "s/hb_lost".into(),
                guards: vec!["/hb".into()],
                sinks: vec!["/stop".into()],
                ftti_ms: None,
                settle_ms: None,
                silence_ms: Some(100.0),
                via_diagnostics: false,
                detectors: vec![view::Detector {
                    guard: "/hb".into(),
                    subscriber: "/wd/hb".into(),
                    silence_ms: Some(100.0),
                    within_ms: Some(110.0),
                }],
                off_host_sinks: vec![],
            });
            let (mut re, tmp) = trace_engine(view, tag);
            for k in 1..=6u32 {
                re.observe(&ev(Publish, "/hb", 1, u64::from(k) * 10, k));
            }
            // The violation is at 60 + 100 = 160 ms.
            re.observe(&ev(Publish, "/stop", 2, react_at, 1000));
            re.tick(300 * 1_000_000);
            re.tick(400 * 1_000_000);
            let out = violations(&mut re, &tmp);
            assert_eq!(
                out.contains("reaction-within-runtime"),
                fires,
                "reaction at {react_at}: {out}"
            );
            let _ = std::fs::remove_dir_all(&tmp);
        }
    }

    /// Register K21: a service server's `min_interarrival`, judged on the
    /// requests it takes and matched to its own declaration through its
    /// node. `/fast` states 10 ms and takes two requests 5 ms apart: a
    /// violation. `/free` serves the same service, states none, and takes
    /// requests 1 ms apart: nothing, since another server's bound is not
    /// its own.
    #[test]
    fn k21_a_servers_min_interarrival_is_judged_per_server() {
        use crate::interception::EventKind::{ServiceRequestTaken, ServiceServerInit};
        for (who, owner, gap, fires, tag) in [
            ("fast", "/fast", 5u64, true, "k21s1"),
            ("fast", "/fast", 15, false, "k21s2"),
            ("free", "/free", 1, false, "k21s3"),
        ] {
            let mut view = ContractView::default();
            view.service_servers.insert(
                "/svc".into(),
                vec!["/fast/serve".into(), "/free/serve".into()],
            );
            view.srv_arrival.insert(
                "/fast/serve".into(),
                timing::ArrivalCurve {
                    min_interarrival_ns: Some(10_000_000),
                    ..Default::default()
                },
            );
            let (mut re, tmp) = trace_engine(view, tag);
            let mut init = ev(ServiceServerInit, "/svc", 9, 0, 0);
            init.cpu_ns = fnv1a(owner.as_bytes());
            re.observe(&init);
            re.observe(&ev(ServiceRequestTaken, "/svc", 9, 100, 0));
            re.observe(&ev(ServiceRequestTaken, "/svc", 9, 100 + gap, 0));
            let out = violations(&mut re, &tmp);
            assert_eq!(
                out.contains("arrival-curve-runtime"),
                fires,
                "{who}, {gap} ms: {out}"
            );
            let _ = std::fs::remove_dir_all(&tmp);
        }
    }
}
