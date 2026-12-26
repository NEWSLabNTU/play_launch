//! Phase 43.2 — the narrow, source-agnostic view of contract data the
//! rule engine actually reads. Two constructors: `from_manifest_index`
//! (legacy replay path, behavior-preserving) and `from_model` (replay
//! `--model`, where the checked SystemModel is the single source).
//!
//! Precomputing the `"node FQN/endpoint"` → contract maps here also
//! removes the per-event manifest-tree rescans the rules used to do.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use ros_launch_manifest_model as model;
use ros_launch_manifest_types::OptBound;

use ros_launch_resolve::ros::manifest_loader::ManifestIndex;

/// What the engine needs of one declared topic.
#[derive(Debug, Clone, Default)]
pub struct TopicView {
    pub msg_type: String,
    /// Endpoint refs (`"<node FQN>/<endpoint>"`).
    pub publishers: Vec<String>,
    pub subscribers: Vec<String>,
    /// `lossless: true` (rlm v0.3.48): no sample may be lost, never taken
    /// or taken past the subscriber's `max_latency`.
    pub lossless: bool,
}

/// A subscriber's transmission bounds (rlm v0.3.48, contract-semantics.md
/// How often and when a node's code creates one endpoint (rlm v0.3.48,
/// register K36).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Creation {
    /// The same (kind, type, name), this many times.
    pub count: u32,
    /// `created: deferred`: at most `count`, any of them after the first
    /// spin. Otherwise exactly `count` by the node's first spin.
    pub deferred: bool,
}

impl Default for Creation {
    fn default() -> Self {
        Creation {
            count: 1,
            deferred: false,
        }
    }
}

/// 4.3).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SubTransmission {
    /// `max_latency`: a take later than this after its publish is not on
    /// time (and, on a `lossless` topic, lost).
    pub max_latency_ms: Option<f64>,
    /// `max_outage`: the longest time with no on-time take.
    pub max_outage_ms: Option<f64>,
    /// `availability`: (`min`, `over` in ms).
    pub availability: Option<(f64, f64)>,
    /// `outages` (rlm v0.3.55, register K39): (`max`, `in` in ms), at most
    /// `max` outage episodes start in any window `in`.
    pub outages: Option<(u32, f64)>,
    /// The topic's nominal gap, ms (rlm `consequence::outage_nominal_gap_ms`:
    /// the fastest producing timer's period plus its release jitter, plus
    /// this subscriber's `max_latency`), the gap an outage episode exceeds.
    /// `None` when a fact it needs is unstated: `outages` is then
    /// unverified, never defaulted.
    pub nominal_gap_ms: Option<f64>,
    /// The link the hop crosses shares one clock at both ends (or names
    /// no link: one host's `CLOCK_MONOTONIC`). Where it does not, only
    /// arrivals can be timed and every take counts as on time.
    pub synced: bool,
    /// ε, ms (rlm v0.3.66, #108): the target's bound on the offset between
    /// this subscriber's clock and the far end of its link
    /// (`measured.<target>.clock_offset.<link>`). With it a take is surely
    /// on time within `max_latency - ε`, surely late past `max_latency + ε`,
    /// and undecided between. The model does not carry it yet, so a run
    /// reads `None` and judges a synced link exactly, as before.
    pub clock_offset_ms: Option<f64>,
}

use ros_launch_manifest_types::consequence::{TimerProducer, outage_nominal_gap_ms};

/// A subscriber's hop across a declared link (play_launch #141).
#[derive(Debug, Clone, PartialEq)]
pub struct SubTransport {
    pub link: String,
    /// The link's `max_transport`, ms.
    pub max_transport_ms: f64,
    /// The link's clocks are synchronised (`clock: synced`).
    pub synced: bool,
    /// ε, ms: the target's bound on the clock offset across the link.
    pub clock_offset_ms: Option<f64>,
}

/// The timers producing the topic subscriber `sub_ref` takes, in the model:
/// every timer path whose output is one of the topic's publishers, with its
/// release jitter (rlm `consequence::topic_timer_producers`, over the whole
/// launch tree rather than one manifest, since the producer is often in
/// another launch file).
fn model_timer_producers(m: &model::SystemModel, sub_ref: &str) -> Vec<TimerProducer> {
    let Some(topic) = m
        .structure
        .topics
        .values()
        .find(|t| t.subscribers.iter().any(|s| s == sub_ref))
    else {
        return Vec::new();
    };
    m.contracts
        .node_paths
        .values()
        .filter(|p| p.output.iter().any(|o| topic.publishers.contains(o)))
        .filter_map(|p| match p.trigger {
            Some(ros_launch_manifest_sched::EffectiveTrigger::Timer { rate_hz }) => {
                Some(TimerProducer {
                    rate_hz,
                    jitter_ms: p.timer_jitter_ms,
                    // rlm K53: the publishing path's response spread, from
                    // its contract latencies (the model carries no measure).
                    spread_ms: ros_launch_manifest_types::consequence::response_spread_ms(
                        p.max_latency_ms,
                        p.min_latency_ms,
                    ),
                })
            }
            _ => None,
        })
        .collect()
}

/// [`model_timer_producers`] over the merged contract index (for
/// `from_manifest_index`, the test reference).
#[allow(dead_code)]
fn index_timer_producers(index: &ManifestIndex, sub_ref: &str) -> Vec<TimerProducer> {
    let Some(topic) = index
        .topics
        .values()
        .find(|t| t.subscribers.iter().any(|s| s == sub_ref))
    else {
        return Vec::new();
    };
    index
        .node_paths
        .iter()
        .filter(|p| {
            p.path
                .output
                .iter()
                .any(|o| topic.publishers.contains(&format!("{}/{o}", p.node_fqn)))
        })
        .filter_map(|p| match &p.path.trigger {
            Some(ros_launch_manifest_types::Trigger::Timer { rate_hz, .. }) => {
                Some(TimerProducer {
                    rate_hz: *rate_hz,
                    jitter_ms: p.path.timer_jitter().and_then(|b| b.ms()),
                    // rlm K53, as `model_timer_producers`.
                    spread_ms: ros_launch_manifest_types::consequence::response_spread_ms(
                        p.path.max_latency.ms(),
                        p.path.min_latency.ms(),
                    ),
                })
            }
            _ => None,
        })
        .collect()
}

/// What the engine needs of one scope path.
#[derive(Debug, Clone, Default)]
pub struct ScopePathView {
    pub name: String,
    pub input_topics: Vec<String>,
    pub output_topics: Vec<String>,
    pub max_latency_ms: Option<f64>,
    /// `max_jitter` (contract-semantics 4.3; register K13).
    pub max_jitter_ms: Option<f64>,
    /// `miss { max, in, max_consecutive }` as a window over the chain's
    /// activations (register K13); judged only with `max_latency`.
    pub miss: Option<super::drop::DropBound>,
    /// `route: earliest` (rlm v0.3.54): the bound is on the FIRST output
    /// reflecting an input, so only the first output carrying an input's
    /// stamp is judged; a later one came by a slower route.
    pub earliest: bool,
}

impl ScopePathView {
    /// A feedback loop: one input topic, which is the one output (rlm
    /// docs/design/feedback-loops.md). Every publish on the topic is both an
    /// input and an output, so the stamp-based chain monitors cannot judge
    /// it; its latency is read off the data-age tracker's loop samples
    /// ([`super::RuleEngine::judge_loops`]).
    pub fn is_loop(&self) -> bool {
        self.input_topics.len() == 1 && self.input_topics == self.output_topics
    }
}

/// The engine's contract input.
/// One node path whose job response is judged at run time
/// (`path-latency-runtime`, play_launch #140).
#[derive(Debug, Clone, PartialEq)]
pub struct PathLatencyWatch {
    /// `<node FQN>/<path>`.
    pub key: String,
    /// Its input subscriptions, `<node FQN>/<endpoint>`; empty for a timer
    /// path.
    pub inputs: Vec<String>,
    /// Its output publishers, `<node FQN>/<endpoint>`.
    pub outputs: Vec<String>,
    pub max_latency_ms: f64,
    /// `miss { max, in, max_consecutive }` (ros-contract 4.3): with it
    /// stated, `max_latency` is a weakly-hard deadline, a late job one
    /// counted miss (#278).
    pub miss: Option<super::drop::DropBound>,
}

#[derive(Debug, Clone, Default)]
pub struct ContractView {
    /// Topic FQN → view.
    pub topics: BTreeMap<String, TopicView>,
    /// Topic FQN -> the topic its samples need first (`depends_on`, rlm
    /// v0.3.48).
    pub depends_on: BTreeMap<String, String>,
    /// Externally-provided topic FQNs (side irrelevant to runtime checks).
    pub externals: BTreeSet<String>,
    /// `"<node FQN>/<endpoint>"` → declared publisher `min_rate_hz`.
    pub pub_min_rate: HashMap<String, f64>,
    /// `"<node FQN>/<endpoint>"` → declared publisher `max_rate`, Hz: at
    /// most `1 + f·Δ` publishes in any interval Δ (4.3, rlm f7354ef).
    pub pub_max_rate: HashMap<String, f64>,
    /// `"<node FQN>/<endpoint>"` → declared subscriber `max_rate`, Hz,
    /// judged on each instance's takes.
    pub sub_max_rate: HashMap<String, f64>,
    /// `"<node FQN>/<endpoint>"` → the tolerance `min_rate` is judged
    /// with, ms: the release jitter of the timer path producing the
    /// endpoint, where a fact states one (contract-semantics.md 4.3). Absent:
    /// the tolerance is unknown and the bound unverified at run time.
    pub pub_rate_tolerance_ms: HashMap<String, f64>,
    /// `"<node FQN>/<endpoint>"` → declared subscriber `min_rate_hz`
    /// (register K13).
    pub sub_min_rate: HashMap<String, f64>,
    /// `"<node FQN>/<endpoint>"` → the target's measured transport across
    /// the link the subscriber's hop crosses, ms; absent when it crosses
    /// none or the target measured none.
    pub sub_link_measured_ms: HashMap<String, f64>,
    /// `"<node FQN>/<endpoint>"` → the link the subscriber's hop crosses and
    /// its `max_transport`, for `transport-runtime` (play_launch #141).
    pub sub_transport: HashMap<String, SubTransport>,
    /// `"<node FQN>/<endpoint>"` -> a subscriber's `arrival_curve` and
    /// `min_interarrival` (register K13).
    pub sub_arrival: HashMap<String, super::timing::ArrivalCurve>,
    /// `"<node FQN>/<endpoint>"` -> a service server's `min_interarrival`,
    /// judged on each request it takes (register K21).
    pub srv_arrival: HashMap<String, super::timing::ArrivalCurve>,
    /// Service FQN -> its declared server endpoints (`"<node>/<ep>"`).
    pub service_servers: BTreeMap<String, Vec<String>>,
    /// Service FQN -> its client endpoint refs.
    pub service_clients: BTreeMap<String, Vec<String>>,
    /// Server ref -> its `max_response`, ms (play_launch #138).
    pub srv_max_response_ms: HashMap<String, f64>,
    /// Client ref -> its `timeout`, ms (play_launch #139).
    pub cli_timeout_ms: HashMap<String, f64>,
    /// Client ref -> its `timeout` and `on_timeout`, for
    /// `on-timeout-runtime` (rlm K52, play_launch #139). Only clients that
    /// state both, with a bounded number of attempts.
    pub cli_on_timeout: HashMap<String, super::call_timeout::OnTimeoutWatch>,
    /// `"<node FQN>/<endpoint>"` → the subscriber's transmission bounds,
    /// for every subscriber that states `max_latency`, `max_outage` or
    /// `availability` (rlm v0.3.48; `max_age` before).
    pub sub_transmission: HashMap<String, SubTransmission>,
    /// `"<node FQN>/<endpoint>"` -> how often and when its node creates it,
    /// for an endpoint whose contract states `count` or `created` (rlm
    /// v0.3.48, register K36). Absent: once, before the first spin.
    pub creation: HashMap<String, Creation>,
    /// `"<node FQN>/<endpoint>"` -> a publisher's `source_latency`, ms (rlm
    /// v0.3.55, register K38): how old its samples may be when published,
    /// from the instant their stamp names.
    pub pub_source_latency_ms: HashMap<String, f64>,
    /// `"<node FQN>/<endpoint>"` -> a subscriber's `max_publish_age`, ms
    /// (rlm v0.3.55): how old a sample it takes may already be when it is
    /// published, from the instant its `header.stamp` names to the publish.
    pub sub_publish_age_ms: HashMap<String, f64>,
    /// Node paths that state a `max_latency`, triggered by an input or a
    /// timer, for `path-latency-runtime` (play_launch #140).
    pub path_latency: Vec<PathLatencyWatch>,
    /// Topic FQN -> its external producer's `source_latency`, ms (rlm
    /// v0.3.55, `topics.<t>.external: { side: pub, source_latency }`). No
    /// in-tree publish times it and rlm defines no check at the take yet
    /// (ros-launch-manifest#108, play_launch#36), so it is only reported as
    /// unverified.
    pub external_source_latency_ms: HashMap<String, f64>,
    /// The target's `discovery.allowance`, ms (rlm v0.3.48): added to the
    /// first interval of every `max_outage`.
    pub discovery_allowance_ms: Option<f64>,
    /// Lifecycle (managed) node FQNs — contract checks gate on Active.
    pub lifecycle_nodes: HashSet<String>,
    pub scope_paths: Vec<ScopePathView>,
    /// Hazards to watch live (phase 73).
    pub hazards: Vec<HazardWatch>,
    /// Modes to derive availability for (phase 75).
    pub modes: Vec<ModeWatch>,
    /// The declared fields the interceptor reads, in the order of
    /// `PLAY_LAUNCH_INTERCEPTION_FIELDS`: a `FieldValue` event's index is a
    /// position here (phase 102 M0b).
    pub fields: Vec<(String, String)>,
    /// Value functions by function key (phase 102 M2).
    pub value_fns: BTreeMap<String, ValueFn>,
    /// Commanded topics whose consumer states what it does on silence (a
    /// subscriber's `max_outage` + `fault_reaction`, or an external side's
    /// `on_silence`): silence there is not `final-element-silent`.
    pub silence_handled: BTreeSet<String>,
    /// Commanded topic -> its external consumer's `on_silence.after`, ms
    /// (register K27): the silence a level's topic is judged against, in
    /// place of ten median gaps.
    pub silence_after_ms: HashMap<String, f64>,
    /// Hazard key to the fault classes its `on:` names explicitly (phase
    /// 102 M2). The three communication classes are judged only where a
    /// contract asks for them: a stamp re-sent at rate is right for a state
    /// topic (phase 88's `stale_stamp`), so an omitted `on:` does not.
    pub hazard_classes: BTreeMap<String, Vec<model::FaultKind>>,
    /// rlm v0.3.18 (#6): per hazard key, the levels it runs that state their
    /// own deadline (`modes.<m>.within`), judged on the first publish on the
    /// level's output after the fault (`level-within`).
    pub level_deadlines: BTreeMap<String, Vec<LevelDeadline>>,
    /// Node FQNs some contract describes: every node of a launch scope that
    /// has a contract (`ScopeInfo.manifest`), plus the owner of any endpoint,
    /// path, concurrency or parameter entry a contract states about a node
    /// in another scope. `graph-deviation-runtime` judges
    /// only these nodes' endpoints. A node no contract describes is under
    /// no claim, so an undeclared topic of its is not a deviation (#0080:
    /// 481 warnings on an Autoware run where 4 of 83 scopes had a contract).
    pub contracted_nodes: BTreeSet<String>,
}

/// The node FQN of a `"<node FQN>/<entry>"` contract key.
fn key_node(key: &str) -> Option<&str> {
    key.rsplit_once('/')
        .map(|(n, _)| n)
        .filter(|n| !n.is_empty())
}

/// One required function of a mode, as the live observer needs it.
#[derive(Debug, Clone, Default)]
pub struct RequiredFn {
    /// Member topic FQNs.
    pub members: Vec<String>,
    /// A redundant group: lost only when fewer than `m` members hold.
    pub all_of: bool,
    /// MooN's M (rlm v0.3.13); `None` is 1.
    pub m: Option<u32>,
    /// The function's key in `ContractView::value_fns` when it is also lost
    /// by value (`of:` + `when:`).
    pub value_fn: Option<String>,
}

impl RequiredFn {
    /// A function that is one or more topics, lost when any member is.
    pub fn topics(members: Vec<String>) -> Self {
        Self {
            members,
            ..Self::default()
        }
    }
}

/// One mode, as the live observer needs it (phase 75): the functions it
/// requires, the ladder it falls to, and (rlm v0.3.13) what it commands.
#[derive(Debug, Clone, Default)]
pub struct ModeWatch {
    pub key: String,
    pub requires: Vec<RequiredFn>,
    /// Fallback levels, in order, by mode key.
    pub fallback: Vec<String>,
    /// rlm v0.3.18 (#4): at least one of these must be lost for this mode
    /// to be selected as a level; empty means no such condition.
    pub requires_lost: Vec<RequiredFn>,
    /// rlm v0.3.18 (#5): an exit that re-enters a level above this one.
    pub exit: Option<ExitWatch>,
    /// Commanded topic FQN to the predicates every message on it satisfies
    /// while this level is active.
    pub commands: BTreeMap<String, Vec<model::PredicateContract>>,
    /// When the invariant starts after the level is entered: the largest
    /// route the checker derived for this level over the hazards that reach
    /// it (`LevelRoute.route_ms`). `None` when no hazard's walk reached it,
    /// and then the invariant is not judged.
    pub bound_ms: Option<f64>,
}

/// A level's own deadline, as the observer judges it (rlm v0.3.18): the
/// first publish on one of `outputs` after the fault, plus the settle of the
/// safe state commanded there, against `within_ms`.
#[derive(Debug, Clone, Default)]
pub struct LevelDeadline {
    pub level: String,
    pub outputs: Vec<String>,
    pub within_ms: f64,
    pub settle_ms: Option<f64>,
}

/// An exit that re-enters a level above (rlm v0.3.18, #5).
#[derive(Debug, Clone, Default)]
pub struct ExitWatch {
    /// The function whose holding takes the exit.
    pub holds: RequiredFn,
    /// The mode key re-entered.
    pub to: String,
}

/// A value function (rlm v0.1.46): lost while its predicate holds on a
/// sample of one of its topics.
#[derive(Debug, Clone)]
pub struct ValueFn {
    pub topics: Vec<String>,
    pub when: model::PredicateContract,
}

/// A hazard as the live observer needs it (phase 73): which topics going
/// silent IS the fault, which topics carry the reaction, and the declared
/// numbers to judge the reaction against.
#[derive(Debug, Clone, Default)]
pub struct HazardWatch {
    pub key: String,
    /// Guard topic FQNs, all groups flattened.
    pub guards: Vec<String>,
    /// Topics the reaction commands the safe state on.
    pub sinks: Vec<String>,
    pub ftti_ms: Option<f64>,
    pub settle_ms: Option<f64>,
    /// The fastest omission detector on a guard's reacting subscribers, in
    /// ms (`detector_silence_ms`): the liveliness lease, the QoS deadline or
    /// an evaluated `max_outage`, whichever is shortest. `None`
    /// means the observer judges silence against the topic's own cadence.
    pub silence_ms: Option<f64>,
    /// A reacting subscriber reports through `/diagnostics`.
    pub via_diagnostics: bool,
    /// The guards' reacting subscribers, each with its own detector bound
    /// and `fault_reaction.within` (contract-semantics.md 4.3, register
    /// K31; per subscriber since rlm 21fc9c2).
    pub detectors: Vec<Detector>,
    /// Sinks whose publisher the contract declares external (phase 83 F2):
    /// no host process publishes them, so the reaction is observed at the
    /// first host take. A sink the observer never sees published is treated
    /// the same way at runtime, declared or not.
    pub off_host_sinks: Vec<String>,
}

/// How long a reacting subscriber lets its guard stay silent before it
/// notices, ms: ros-contract v0.3.69's omission detection time
/// (`consequence::detection_ms`), the same table the static FDTI reads. The
/// shortest of its effective QoS deadline (which bounds the gap between two
/// samples, so `deadline_missed` fires on silence too), its effective
/// liveliness lease, and its `max_outage` only under a `diagnostics` or
/// `application` mechanism: under `qos` nothing in the node evaluates the
/// outage while no sample arrives, so it detects nothing.
fn detector_silence_ms(
    max_outage: Option<f64>,
    lease: Option<f64>,
    deadline: Option<f64>,
    mechanism: ros_launch_manifest_types::DetectMechanism,
) -> Option<f64> {
    use ros_launch_manifest_types::consequence::{Detectors, detection_ms};
    let positive = |v: Option<f64>| v.filter(|v| *v > 0.0);
    detection_ms(
        ros_launch_manifest_types::FaultKind::Omission,
        &Detectors {
            deadline_ms: positive(deadline),
            lease_ms: positive(lease),
            max_outage_ms: positive(max_outage),
            max_latency_ms: None,
            mechanism,
        },
    )
}

/// The model's spelling of a detection mechanism, as ros-contract's types
/// name it.
fn mechanism_of(m: model::DetectMechanism) -> ros_launch_manifest_types::DetectMechanism {
    use ros_launch_manifest_types::DetectMechanism as T;
    match m {
        model::DetectMechanism::Qos => T::Qos,
        model::DetectMechanism::Diagnostics => T::Diagnostics,
        model::DetectMechanism::Application => T::Application,
    }
}

/// A reacting subscriber on a hazard's guard: when its bound runs out it
/// detects the fault, and the reaction must follow by its own `within`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Detector {
    /// The guard topic FQN.
    pub guard: String,
    /// The subscriber, `<node FQN>/<endpoint>`.
    pub subscriber: String,
    /// Its omission detection time, ms (`detector_silence_ms`): the shortest
    /// of its effective QoS deadline, effective lease and, where the node
    /// evaluates it, `max_outage`.
    pub silence_ms: Option<f64>,
    /// Its `fault_reaction.within`, ms.
    pub within_ms: Option<f64>,
}

/// The event chains a hazard's reaction runs, in order (phase 75; the
/// meaning rlm v0.3.15 states, play_launch phase 103 D4).
///
/// A reaction naming an event chain IS that chain, one level. One naming a
/// MODE is the mode the hazard takes away, and its reaction is that mode's
/// `fallback:` sequence: each level by its own `reaction:`. The named mode's
/// own `reaction:` is not part of it. The checker charges each of these
/// levels; the observer and `measure` read the same list, so the first
/// level that answers is the reaction. (Before, they read only the LAST
/// level, so a reaction that a higher level gave in time was not seen.)
pub fn reaction_paths(contracts: &model::Contracts, reaction: &str) -> Vec<String> {
    let Some(mode) = contracts.modes.get(reaction) else {
        return vec![reaction.to_string()];
    };
    mode.fallback
        .iter()
        .filter_map(|level| contracts.modes.get(level).and_then(|m| m.reaction.clone()))
        .collect()
}

/// The levels of a hazard's fallback sequence it runs (rlm v0.3.18), as
/// `(mode key, event chain)`: the checker's `degradation_levels` when it
/// wrote them, which leave out a level the fault removes and a level that
/// `requires_lost` a function the fault does not remove; else every level.
pub fn run_levels(
    contracts: &model::Contracts,
    h: &model::HazardContract,
) -> Vec<(String, String)> {
    let Some(reaction) = h.reaction.as_ref() else {
        return Vec::new();
    };
    let Some(mode) = contracts.modes.get(reaction) else {
        return vec![(reaction.clone(), reaction.clone())];
    };
    let bare = |k: &str| k.rsplit_once('/').map_or(k, |(_, n)| n).to_string();
    mode.fallback
        .iter()
        .filter(|level| {
            h.degradation_levels.is_empty()
                || h.degradation_levels.iter().any(|l| l.level == bare(level))
        })
        .filter_map(|level| {
            contracts
                .modes
                .get(level)
                .and_then(|m| m.reaction.clone())
                .map(|p| (level.clone(), p))
        })
        .collect()
}

/// The levels a hazard runs that state their own deadline (rlm v0.3.18,
/// #6), each with its outputs and the settle of the safe state commanded
/// there (the largest, when several paths command one).
pub fn level_deadlines(m: &model::SystemModel, h: &model::HazardContract) -> Vec<LevelDeadline> {
    let settle_on = |outputs: &[String]| {
        m.contracts
            .node_paths
            .values()
            .filter_map(|p| {
                let ss = p.safe_state.as_ref()?;
                outputs
                    .iter()
                    .any(|t| {
                        m.structure
                            .topics
                            .get(t)
                            .is_some_and(|w| w.publishers.contains(&ss.emits))
                    })
                    .then_some(ss.settle_ms)
                    .flatten()
            })
            .fold(None, |a: Option<f64>, v| Some(a.map_or(v, |x| x.max(v))))
    };
    run_levels(&m.contracts, h)
        .into_iter()
        .filter_map(|(level, path)| {
            let within_ms = m.contracts.modes.get(&level)?.within_ms?;
            let outputs = m.contracts.event_chains.get(&path)?.output.clone();
            Some(LevelDeadline {
                settle_ms: settle_on(&outputs),
                level,
                outputs,
                within_ms,
            })
        })
        .collect()
}

/// The outputs of the event chain a client's `on_timeout` names. The model
/// keys `event_chains` by scope (`<launch file>/<chain>`) and carries the
/// reaction as written (`<chain>`), so the chain is the key equal to the
/// name or the one key ending in `/<name>`. Several scopes with a chain of
/// that name give no answer (empty), never another scope's outputs (#187).
pub fn chain_outputs(contracts: &model::Contracts, chain: &str) -> Vec<String> {
    if let Some(p) = contracts.event_chains.get(chain) {
        return p.output.clone();
    }
    let suffix = format!("/{chain}");
    let mut found = contracts
        .event_chains
        .iter()
        .filter(|(k, _)| k.ends_with(&suffix));
    match (found.next(), found.next()) {
        (Some((_, p)), None) => p.output.clone(),
        _ => Vec::new(),
    }
}

/// The topics a hazard's reaction commands: the outputs of every event
/// chain of the levels it runs ([`run_levels`]), in order, each once.
pub fn hazard_sinks(contracts: &model::Contracts, h: &model::HazardContract) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for (_, path) in run_levels(contracts, h) {
        for t in contracts
            .event_chains
            .get(&path)
            .map(|p| p.output.clone())
            .unwrap_or_default()
        {
            if !out.contains(&t) {
                out.push(t);
            }
        }
    }
    out
}

/// The topics a hazard's reaction commands: the outputs of every event
/// chain in [`reaction_paths`], in order, each once.
pub fn reaction_sinks(contracts: &model::Contracts, reaction: Option<&String>) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for path in reaction
        .map(|r| reaction_paths(contracts, r))
        .unwrap_or_default()
    {
        for t in contracts
            .event_chains
            .get(&path)
            .map(|p| p.output.clone())
            .unwrap_or_default()
        {
            if !out.contains(&t) {
                out.push(t);
            }
        }
    }
    out
}

impl ContractView {
    pub fn is_empty(&self) -> bool {
        self.topics.is_empty() && self.externals.is_empty()
    }

    /// Legacy source: the manifest tree loaded at replay time.
    ///
    /// Phase 47.B3: `replay`'s only remaining contract source is
    /// [`Self::from_model`] (the record-only replay path this fed is
    /// retired), so this is unreachable in a plain (non-test) build. Kept,
    /// not deleted: `from_model_matches_from_manifest_index` below (and
    /// several other unit tests in `runtime_enforcement::mod`) use it as
    /// the independent reference to prove `from_model` agrees with it.
    #[allow(dead_code)]
    pub fn from_manifest_index(index: &ManifestIndex) -> Self {
        let mut view = ContractView::default();

        for (fqn, s) in &index.services {
            view.service_servers.insert(fqn.clone(), s.servers.clone());
            view.service_clients.insert(fqn.clone(), s.clients.clone());
        }
        for (fqn, t) in &index.topics {
            view.topics.insert(
                fqn.clone(),
                TopicView {
                    msg_type: t.msg_type.clone(),
                    publishers: t.publishers.clone(),
                    subscribers: t.subscribers.clone(),
                    lossless: t.lossless,
                },
            );
        }
        view.depends_on = index
            .topics
            .iter()
            .filter_map(|(fqn, t)| Some((fqn.clone(), t.depends_on.clone()?)))
            .collect();
        view.externals = index.externals.keys().cloned().collect();
        view.discovery_allowance_ms = index.discovery_allowance_ms;
        for resolved in index.manifests.values() {
            for (name, decl) in &resolved.manifest.topics {
                let fqn = super::qualify(&resolved.ns, name);
                if let Some(ms) = decl.source_latency.ms()
                    && external_pub(index.externals.get(&fqn).copied())
                {
                    view.external_source_latency_ms.entry(fqn).or_insert(ms);
                }
            }
        }

        for resolved in index.manifests.values() {
            for (node_name, node) in &resolved.manifest.nodes {
                let node_fqn = super::qualify(&resolved.ns, node_name);
                if node.lifecycle.unwrap_or(false) {
                    view.lifecycle_nodes.insert(node_fqn.clone());
                }
                let srv = node.srv.iter().map(|(e, p)| (e, p.count, p.created));
                let rest = node
                    .publishers
                    .iter()
                    .chain(&node.subscribers)
                    .chain(&node.cli)
                    .map(|(e, p)| (e, p.count, p.created));
                for (ep, count, created) in rest.chain(srv) {
                    if count.is_some() || created.is_some() {
                        view.creation.insert(
                            format!("{node_fqn}/{ep}"),
                            Creation {
                                count: count.unwrap_or(1),
                                deferred: created
                                    == Some(ros_launch_manifest_types::Created::Deferred),
                            },
                        );
                    }
                }
                for (ep, props) in &node.publishers {
                    if let Some(min) = props.min_rate_hz.hz() {
                        view.pub_min_rate.insert(format!("{node_fqn}/{ep}"), min);
                    }
                    if let Some(max) = props.max_rate_hz.hz() {
                        view.pub_max_rate.insert(format!("{node_fqn}/{ep}"), max);
                    }
                }
                for (name, path) in &node.paths {
                    let inputs = match path.effective_trigger() {
                        ros_launch_manifest_types::EffectiveTrigger::Input(eps) => {
                            Some(eps.iter().map(|e| format!("{node_fqn}/{e}")).collect())
                        }
                        ros_launch_manifest_types::EffectiveTrigger::Timer { .. } => {
                            Some(Vec::new())
                        }
                        _ => None,
                    };
                    if let (Some(inputs), Some(ms)) =
                        (inputs, path.max_latency.as_ref().and_then(|b| b.ms()))
                        && !path.output.is_empty()
                    {
                        view.path_latency.push(PathLatencyWatch {
                            key: format!("{node_fqn}/{name}"),
                            inputs,
                            outputs: path
                                .output
                                .iter()
                                .map(|e| format!("{node_fqn}/{e}"))
                                .collect(),
                            max_latency_ms: ms,
                            miss: path.miss.as_ref().and_then(|m| {
                                let b = super::drop::DropBound {
                                    window: m.tolerate.count_per().map(|c| (c.n, c.w)),
                                    max_consecutive: m.consecutive.count(),
                                };
                                (b.window.is_some() || b.max_consecutive.is_some()).then_some(b)
                            }),
                        });
                    }
                }
                for path in node.paths.values() {
                    let Some(jitter) = path
                        .timer_jitter()
                        .and_then(ros_launch_manifest_types::Bound::ms)
                    else {
                        continue;
                    };
                    for ep in &path.output {
                        let slot = view
                            .pub_rate_tolerance_ms
                            .entry(format!("{node_fqn}/{ep}"))
                            .or_insert(0.0);
                        *slot = slot.max(jitter);
                    }
                }
                for (ep, props) in &node.cli {
                    if let Some(ms) = props.timeout.as_ref().and_then(|t| t.ms()) {
                        view.cli_timeout_ms.insert(format!("{node_fqn}/{ep}"), ms);
                        if let Some(o) = &props.on_timeout
                            && let Some(attempts) = o.attempts()
                        {
                            use ros_launch_manifest_check::conformance::CallReaction;
                            let reaction = match (&o.reaction, o.enters) {
                                (Some(m), true) => CallReaction::Mode(m.clone()),
                                (Some(c), false) => CallReaction::Chain(c.clone()),
                                (None, _) => CallReaction::None,
                            };
                            view.cli_on_timeout.insert(
                                format!("{node_fqn}/{ep}"),
                                super::call_timeout::OnTimeoutWatch {
                                    timeout_ms: ms,
                                    attempts,
                                    backoff_ms: o.backoff_ms(),
                                    reaction,
                                    // The manifest path has no walk's route.
                                    route_ms: None,
                                    outputs: Vec::new(),
                                    epsilon_ms: super::call_timeout::client_release_jitter_ms(
                                        node.paths
                                            .values()
                                            .filter(|p| p.output.iter().any(|o| o == ep))
                                            .map(|p| {
                                                p.timer_jitter()
                                                    .and_then(ros_launch_manifest_types::Bound::ms)
                                            }),
                                    ),
                                },
                            );
                        }
                    }
                }
                for (ep, props) in &node.srv {
                    if let Some(ms) = props.max_response.as_ref().and_then(|b| b.ms()) {
                        view.srv_max_response_ms
                            .insert(format!("{node_fqn}/{ep}"), ms);
                    }
                    if let Some(d) = props.min_interarrival {
                        view.srv_arrival.insert(
                            format!("{node_fqn}/{ep}"),
                            super::timing::ArrivalCurve {
                                min_interarrival_ns: Some((d.as_millis_f64() * 1e6) as u64),
                                ..Default::default()
                            },
                        );
                    }
                }
                for (ep, props) in &node.publishers {
                    if let Some(ms) = props.source_latency.ms() {
                        view.pub_source_latency_ms
                            .insert(format!("{node_fqn}/{ep}"), ms);
                    }
                }
                for (ep, props) in &node.subscribers {
                    let ep_ref = format!("{node_fqn}/{ep}");
                    if let Some(ms) = props.max_publish_age.ms() {
                        view.sub_publish_age_ms.insert(ep_ref.clone(), ms);
                    }
                    let t = SubTransmission {
                        max_latency_ms: props.max_latency.ms(),
                        max_outage_ms: props.max_outage.ms(),
                        availability: props.availability.map(|a| (a.min, a.over.as_millis_f64())),
                        outages: props.outages.map(|o| (o.max, o.within.as_millis_f64())),
                        nominal_gap_ms: outage_nominal_gap_ms(
                            &index_timer_producers(index, &ep_ref),
                            props.max_latency.ms(),
                        ),
                        synced: props.link.as_deref().is_none_or(|l| {
                            index.manifests.values().all(|m| {
                                m.manifest.links.get(l).is_none_or(|d| {
                                    d.clock == ros_launch_manifest_types::LinkClock::Synced
                                })
                            })
                        }),
                        clock_offset_ms: props.link.as_deref().and_then(|l| {
                            index
                                .measured
                                .as_ref()
                                .zip(index.measured_target.as_ref())
                                .and_then(|(m, t)| m.targets.get(t)?.clock_offset_ms(l))
                        }),
                    };
                    if t.max_latency_ms.is_some()
                        || t.max_outage_ms.is_some()
                        || t.availability.is_some()
                        || t.outages.is_some()
                    {
                        view.sub_transmission.insert(format!("{node_fqn}/{ep}"), t);
                    }
                    if let Some(l) = props.link.as_deref()
                        && let Some(d) = index
                            .manifests
                            .values()
                            .find_map(|m| m.manifest.links.get(l))
                        && let Some(max) = d.max_transport.ms()
                    {
                        view.sub_transport.insert(
                            ep_ref.clone(),
                            SubTransport {
                                link: l.to_string(),
                                max_transport_ms: max,
                                synced: d.clock == ros_launch_manifest_types::LinkClock::Synced,
                                clock_offset_ms: t.clock_offset_ms,
                            },
                        );
                    }
                    if let Some(min) = props.min_rate_hz.hz() {
                        view.sub_min_rate.insert(format!("{node_fqn}/{ep}"), min);
                    }
                    if let Some(max) = props.max_rate_hz.hz() {
                        view.sub_max_rate.insert(format!("{node_fqn}/{ep}"), max);
                    }
                    if let Some(ms) = props
                        .link
                        .as_deref()
                        .and_then(|l| index.measured.as_ref()?.link_max_ms(l))
                    {
                        view.sub_link_measured_ms
                            .insert(format!("{node_fqn}/{ep}"), ms);
                    }
                    let curve = super::timing::ArrivalCurve {
                        rate_hz: props.arrival_curve.map(|c| c.rate_hz),
                        burst: props.arrival_curve.map(|c| c.burst),
                        min_interarrival_ns: props
                            .min_interarrival
                            .map(|d| (d.as_millis_f64() * 1e6) as u64),
                    };
                    if curve.rate_hz.is_some() || curve.min_interarrival_ns.is_some() {
                        view.sub_arrival.insert(format!("{node_fqn}/{ep}"), curve);
                    }
                }
            }
        }

        for sp in &index.scope_paths {
            view.scope_paths.push(ScopePathView {
                name: sp.path_name.clone(),
                input_topics: sp.input_topics.clone(),
                output_topics: sp.output_topics.clone(),
                max_latency_ms: sp.path.max_latency.ms(),
                max_jitter_ms: sp.path.max_jitter.ms(),
                earliest: sp.path.chain_route() == ros_launch_manifest_types::ChainRoute::Earliest,
                miss: sp.path.miss.as_ref().and_then(|m| {
                    let b = super::drop::DropBound {
                        window: m.tolerate.count_per().map(|c| (c.n, c.w)),
                        max_consecutive: m.consecutive.count(),
                    };
                    (b.window.is_some() || b.max_consecutive.is_some()).then_some(b)
                }),
            });
        }
        for h in &index.hazards {
            let guards: Vec<String> = h.guards.iter().flat_map(|g| g.members.clone()).collect();
            let sinks: Vec<String> = h
                .decl
                .reaction
                .as_ref()
                .and_then(|r| {
                    // K48: the hazard's scope, then the enclosing ones.
                    ros_launch_resolve::ros::manifest_loader::reaction_chain(
                        index,
                        &index.scope_paths,
                        h.scope_id,
                        r,
                    )
                })
                .map(|p| p.output_topics.clone())
                .unwrap_or_default();
            let settle_ms = index
                .node_paths
                .iter()
                .filter_map(|p| {
                    let ss = p.path.safe_state.as_ref()?;
                    let emits = format!("{}/{}", p.node_fqn, ss.emits);
                    sinks
                        .iter()
                        .any(|t| {
                            index
                                .topics
                                .get(t)
                                .is_some_and(|tp| tp.publishers.contains(&emits))
                        })
                        .then_some(ss.settle.ms())
                        .flatten()
                })
                .fold(None, |a: Option<f64>, v| Some(a.map_or(v, |x| x.max(v))));
            let (mut silence_ms, mut via_diagnostics) = (None::<f64>, false);
            let mut detectors: Vec<Detector> = Vec::new();
            for g in &guards {
                let Some(t) = index.topics.get(g) else {
                    continue;
                };
                for sub in &t.subscribers {
                    let Some((node, ep)) = sub.rsplit_once('/') else {
                        continue;
                    };
                    let props = index.manifests.values().find_map(|m| {
                        m.manifest.nodes.iter().find_map(|(name, d)| {
                            (super::qualify(&m.ns, name) == node)
                                .then(|| d.subscribers.get(ep))
                                .flatten()
                        })
                    });
                    let Some(ov) = props.and_then(|p| p.on_violation.as_ref()) else {
                        continue;
                    };
                    let qos = ros_launch_manifest_types::QosDecl::effective(
                        index.topics.get(g).and_then(|t| t.qos.as_ref()),
                        props.and_then(|p| p.qos.as_ref()),
                    );
                    let lease = qos.lease_duration.map(|d| d.as_millis_f64());
                    let deadline = qos.deadline.map(|d| d.as_millis_f64());
                    let own = detector_silence_ms(
                        props.and_then(|p| p.max_outage.ms()),
                        lease,
                        deadline,
                        ov.mechanism,
                    );
                    if let Some(a) = own {
                        silence_ms = Some(silence_ms.map_or(a, |s: f64| s.min(a)));
                    }
                    via_diagnostics |=
                        ov.mechanism == ros_launch_manifest_types::DetectMechanism::Diagnostics;
                    detectors.push(Detector {
                        guard: g.clone(),
                        subscriber: sub.clone(),
                        silence_ms: own,
                        within_ms: ov.within.ms(),
                    });
                }
            }
            // Phase 83: a derived settle is the checker's own number, per
            // hazard; the literal scan above is the fallback.
            let settle_ms = index
                .budgets
                .iter()
                .find(|b| {
                    b.hazard == h.name
                        && b.role == ros_launch_resolve::ros::manifest_loader::LevelRole::Mrc
                })
                .and_then(|b| b.settle_ms)
                .or(settle_ms);
            let off_host_sinks = sinks
                .iter()
                .filter(|t| {
                    matches!(
                        index.externals.get(*t),
                        Some(
                            ros_launch_manifest_types::ExternalSide::Pub
                                | ros_launch_manifest_types::ExternalSide::Both
                        )
                    )
                })
                .cloned()
                .collect();
            view.hazards.push(HazardWatch {
                key: h.name.clone(),
                guards,
                sinks,
                ftti_ms: h.decl.ftti.ms(),
                settle_ms,
                silence_ms,
                via_diagnostics,
                detectors,
                off_host_sinks,
            });
        }
        for m in &index.modes {
            let to_fn = |r: &String| {
                index
                    .functions
                    .iter()
                    .find(|f| f.scope_id == m.scope_id && &f.name == r)
                    .map(|f| RequiredFn {
                        members: f.group.members.clone(),
                        all_of: f.group.all_of,
                        m: f.m,
                        value_fn: None,
                    })
                    .unwrap_or_else(|| RequiredFn::topics(vec![super::qualify("", r)]))
            };
            let requires_lost: Vec<RequiredFn> = m.decl.requires_lost.iter().map(to_fn).collect();
            let requires = m
                .decl
                .requires
                .iter()
                .map(|r| {
                    index
                        .functions
                        .iter()
                        .find(|f| f.scope_id == m.scope_id && &f.name == r)
                        .map(|f| RequiredFn {
                            members: f.group.members.clone(),
                            all_of: f.group.all_of,
                            m: f.m,
                            value_fn: None,
                        })
                        .unwrap_or_else(|| RequiredFn::topics(vec![super::qualify("", r)]))
                })
                .collect();
            view.modes.push(ModeWatch {
                key: m.name.clone(),
                requires,
                fallback: m.decl.fallback.clone(),
                requires_lost,
                ..ModeWatch::default()
            });
        }
        view
    }

    /// Does the model carry any contract at all? Not the same as a non-empty
    /// view: the view lists every topic of the launch graph, contract or not,
    /// so it is never empty for a real launch. The contracts section is, when
    /// no contract resolved (it serializes to nothing), and that is what
    /// decides whether the default enforcement mode has anything to enforce.
    pub fn model_has_contracts(m: &model::SystemModel) -> bool {
        fn empty(v: &serde_json::Value) -> bool {
            match v {
                serde_json::Value::Null => true,
                serde_json::Value::Array(a) => a.is_empty(),
                serde_json::Value::Object(o) => o.values().all(empty),
                _ => false,
            }
        }
        match serde_json::to_value(&m.contracts) {
            Ok(v) => !empty(&v),
            // Cannot tell: err toward enforcing, the pre-0.15 behaviour.
            Err(_) => true,
        }
    }

    /// Phase 43.2 source: the checked SystemModel (replay `--model`).
    /// Model keys are already launch-side FQNs (reconciled at resolve
    /// time), so no bare-name fallback is needed here.
    pub fn from_model(m: &model::SystemModel) -> Self {
        let mut view = ContractView::default();
        let m_modes = m.contracts.modes.clone();
        let m_functions = m.contracts.functions.clone();

        for (fqn, w) in &m.structure.services {
            view.service_servers.insert(fqn.clone(), w.server.clone());
            view.service_clients.insert(fqn.clone(), w.client.clone());
        }
        for (ep_ref, c) in &m.contracts.cli_endpoints {
            if let Some(ms) = c.timeout_ms {
                view.cli_timeout_ms.insert(ep_ref.clone(), ms);
                // A retry with no `attempts` has no last attempt to judge.
                if let Some(o) = &c.on_timeout
                    && let Some(attempts) = o.attempts
                {
                    use ros_launch_manifest_check::conformance::CallReaction;
                    // The model writes a mode and an event chain alike; a
                    // name among its modes is a mode.
                    let reaction = match &o.reaction {
                        Some(r) if m.contracts.modes.contains_key(r) => {
                            CallReaction::Mode(r.clone())
                        }
                        Some(r) => CallReaction::Chain(r.clone()),
                        None => CallReaction::None,
                    };
                    // #187: a chain's outputs, judged within R of the
                    // last timeout. The model names the chain as the
                    // contract wrote it (`sys.horn`), while `event_chains`
                    // is keyed by scope (`<launch file>/sys.horn`).
                    let outputs = match &reaction {
                        CallReaction::Chain(c) => chain_outputs(&m.contracts, c),
                        _ => Vec::new(),
                    };
                    // Without the chain's outputs nothing can show the
                    // reaction missing, so it is not judged: with no R the
                    // verdict is unverified, never violated.
                    let route_ms = match &reaction {
                        CallReaction::Chain(_) if outputs.is_empty() => None,
                        _ => o.route_ms,
                    };
                    view.cli_on_timeout.insert(
                        ep_ref.clone(),
                        super::call_timeout::OnTimeoutWatch {
                            timeout_ms: ms,
                            attempts,
                            backoff_ms: o.backoff_ms.unwrap_or(0.0),
                            reaction,
                            route_ms,
                            outputs,
                            epsilon_ms: super::call_timeout::client_release_jitter_ms(
                                m.contracts
                                    .node_paths
                                    .values()
                                    .filter(|p| p.output.iter().any(|o| o == ep_ref))
                                    .map(|p| p.timer_jitter_ms),
                            ),
                        },
                    );
                }
            }
        }
        for (ep_ref, c) in &m.contracts.srv_endpoints {
            if let Some(ms) = c.max_response_ms {
                view.srv_max_response_ms.insert(ep_ref.clone(), ms);
            }
            if let Some(ms) = c.min_interarrival_ms {
                view.srv_arrival.insert(
                    ep_ref.clone(),
                    super::timing::ArrivalCurve {
                        min_interarrival_ns: Some((ms * 1e6) as u64),
                        ..Default::default()
                    },
                );
            }
        }
        for (fqn, w) in &m.structure.topics {
            let contract = m.contracts.topics.get(fqn);
            view.topics.insert(
                fqn.clone(),
                TopicView {
                    msg_type: w.msg_type.clone(),
                    publishers: w.publishers.clone(),
                    subscribers: w.subscribers.clone(),
                    lossless: contract.is_some_and(|c| c.lossless),
                },
            );
        }
        view.depends_on = m
            .contracts
            .topics
            .iter()
            .filter_map(|(fqn, t)| Some((fqn.clone(), t.depends_on.clone()?)))
            .collect();
        view.externals = m.contracts.externals.keys().cloned().collect();
        for (fqn, tc) in &m.contracts.topics {
            if let Some(ms) = tc.source_latency_ms
                && matches!(
                    m.contracts.externals.get(fqn),
                    Some(model::ExternalSide::Pub | model::ExternalSide::Both)
                )
            {
                view.external_source_latency_ms.insert(fqn.clone(), ms);
            }
        }
        let c = &m.contracts;
        let endpoint_keys = c
            .pub_endpoints
            .keys()
            .chain(c.sub_endpoints.keys())
            .chain(c.srv_endpoints.keys())
            .chain(c.cli_endpoints.keys())
            .chain(c.action_cli_endpoints.keys())
            .chain(c.node_paths.keys());
        view.contracted_nodes = endpoint_keys
            .filter_map(|k| key_node(k))
            .map(str::to_string)
            .chain(c.node_concurrency.keys().cloned())
            .chain(c.node_params.keys().cloned())
            .chain(
                m.structure
                    .nodes
                    .iter()
                    .filter(|(_, n)| {
                        m.structure
                            .scopes
                            .get(&n.scope)
                            .is_some_and(|s| s.manifest.is_some())
                    })
                    .map(|(fqn, _)| fqn.clone()),
            )
            .collect();

        let created = |count: Option<u32>, created: Option<model::CreatedContract>| {
            (count.is_some() || created.is_some()).then(|| Creation {
                count: count.unwrap_or(1),
                deferred: created == Some(model::CreatedContract::Deferred),
            })
        };
        for (ep_ref, c) in &m.contracts.pub_endpoints {
            if let Some(k) = created(c.count, c.created) {
                view.creation.insert(ep_ref.clone(), k);
            }
        }
        for (ep_ref, c) in &m.contracts.sub_endpoints {
            if let Some(k) = created(c.count, c.created) {
                view.creation.insert(ep_ref.clone(), k);
            }
        }
        for (ep_ref, c) in &m.contracts.srv_endpoints {
            if let Some(k) = created(c.count, c.created) {
                view.creation.insert(ep_ref.clone(), k);
            }
        }
        for (ep_ref, c) in &m.contracts.cli_endpoints {
            if let Some(k) = created(c.count, c.created) {
                view.creation.insert(ep_ref.clone(), k);
            }
        }
        for (ep_ref, c) in &m.contracts.pub_endpoints {
            if let Some(min) = c.min_rate_hz {
                view.pub_min_rate.insert(ep_ref.clone(), min);
            }
            if let Some(max) = c.max_rate_hz {
                view.pub_max_rate.insert(ep_ref.clone(), max);
            }
        }
        for (key, p) in &m.contracts.node_paths {
            let inputs = match &p.trigger {
                Some(ros_launch_manifest_sched::EffectiveTrigger::Input(_)) => {
                    Some(p.input.clone())
                }
                Some(ros_launch_manifest_sched::EffectiveTrigger::Timer { .. }) => Some(Vec::new()),
                _ => None,
            };
            if let (Some(inputs), Some(ms)) = (inputs, p.max_latency_ms)
                && !p.output.is_empty()
            {
                view.path_latency.push(PathLatencyWatch {
                    key: key.clone(),
                    inputs,
                    outputs: p.output.clone(),
                    max_latency_ms: ms,
                    miss: p.miss.as_ref().and_then(|m| {
                        let b = super::drop::DropBound {
                            window: m.tolerate_n.zip(m.tolerate_w),
                            max_consecutive: m.consecutive,
                        };
                        (b.window.is_some() || b.max_consecutive.is_some()).then_some(b)
                    }),
                });
            }
        }
        for p in m.contracts.node_paths.values() {
            let Some(jitter) = p.timer_jitter_ms else {
                continue;
            };
            for ep_ref in &p.output {
                let slot = view
                    .pub_rate_tolerance_ms
                    .entry(ep_ref.clone())
                    .or_insert(0.0);
                *slot = slot.max(jitter);
            }
        }
        view.discovery_allowance_ms = m.meta.discovery_allowance_ms;
        for (ep_ref, c) in &m.contracts.pub_endpoints {
            if let Some(ms) = c.source_latency_ms {
                view.pub_source_latency_ms.insert(ep_ref.clone(), ms);
            }
        }
        for (ep_ref, c) in &m.contracts.sub_endpoints {
            if let Some(max) = c.max_rate_hz {
                view.sub_max_rate.insert(ep_ref.clone(), max);
            }
            if let Some(ms) = c.max_publish_age_ms {
                view.sub_publish_age_ms.insert(ep_ref.clone(), ms);
            }
            let t = SubTransmission {
                max_latency_ms: c.max_latency_ms,
                max_outage_ms: c.max_outage_ms,
                availability: c.availability.map(|a| (a.min, a.over_ms)),
                outages: c.outages.map(|o| (o.max, o.in_ms)),
                nominal_gap_ms: outage_nominal_gap_ms(
                    &model_timer_producers(m, ep_ref),
                    c.max_latency_ms,
                ),
                synced: c
                    .link
                    .as_ref()
                    .and_then(|l| m.contracts.links.get(l))
                    .is_none_or(|l| l.synced),
                // ε of the subscriber's link on the model's target (#99).
                clock_offset_ms: c
                    .link
                    .as_ref()
                    .and_then(|l| m.contracts.links.get(l)?.clock_offset_ms),
            };
            if t.max_latency_ms.is_some()
                || t.max_outage_ms.is_some()
                || t.availability.is_some()
                || t.outages.is_some()
            {
                view.sub_transmission.insert(ep_ref.clone(), t);
            }
            if let Some(l) = c.link.as_ref()
                && let Some(lc) = m.contracts.links.get(l)
            {
                view.sub_transport.insert(
                    ep_ref.clone(),
                    SubTransport {
                        link: l.clone(),
                        max_transport_ms: lc.max_transport_ms,
                        synced: lc.synced,
                        clock_offset_ms: lc.clock_offset_ms,
                    },
                );
            }
            if let Some(min) = c.min_rate_hz {
                view.sub_min_rate.insert(ep_ref.clone(), min);
            }
            if let Some(ms) = c
                .link
                .as_ref()
                .and_then(|l| m.contracts.links.get(l)?.measured_max_ms)
            {
                view.sub_link_measured_ms.insert(ep_ref.clone(), ms);
            }
            let curve = super::timing::ArrivalCurve {
                rate_hz: c.arrival_curve.map(|a| a.rate_hz),
                burst: c.arrival_curve.map(|a| a.burst),
                min_interarrival_ns: c.min_interarrival_ms.map(|ms| (ms * 1e6) as u64),
            };
            if curve.rate_hz.is_some() || curve.min_interarrival_ns.is_some() {
                view.sub_arrival.insert(ep_ref.clone(), curve);
            }
        }
        for (fqn, n) in &m.structure.nodes {
            if n.lifecycle {
                view.lifecycle_nodes.insert(fqn.clone());
            }
        }
        for (key, p) in &m.contracts.event_chains {
            view.scope_paths.push(ScopePathView {
                name: key.clone(),
                input_topics: p.input.clone(),
                output_topics: p.output.clone(),
                max_latency_ms: p.max_latency_ms,
                max_jitter_ms: p.max_jitter_ms,
                earliest: p.route == Some(ros_launch_manifest_model::ChainRoute::Earliest),
                miss: p.miss.as_ref().and_then(|m| {
                    let b = super::drop::DropBound {
                        window: m.tolerate_n.zip(m.tolerate_w),
                        max_consecutive: m.consecutive,
                    };
                    (b.window.is_some() || b.max_consecutive.is_some()).then_some(b)
                }),
            });
        }
        for (key, h) in &m.contracts.hazards {
            view.hazard_classes.insert(key.clone(), h.classes());
            let guards: Vec<String> = h.monitors.iter().flat_map(|g| g.members.clone()).collect();
            let sinks: Vec<String> = hazard_sinks(&m.contracts, h);
            // rlm v0.3.18 (#6): the levels it runs that state a deadline.
            let deadlines = level_deadlines(m, h);
            if !deadlines.is_empty() {
                view.level_deadlines.insert(key.clone(), deadlines);
            }
            let settle_ms = m
                .contracts
                .node_paths
                .values()
                .filter_map(|p| {
                    let ss = p.safe_state.as_ref()?;
                    let on_sink = sinks.iter().any(|t| {
                        m.structure
                            .topics
                            .get(t)
                            .is_some_and(|w| w.publishers.contains(&ss.emits))
                    });
                    if !on_sink {
                        return None;
                    }
                    // Phase 91 E10: a derived settle (a braking profile's
                    // among them) is a plain number on the model, response
                    // included, the largest over the hazards that end
                    // here. It used to be recomputed here per hazard, from
                    // the profile's parameters, without the response.
                    ss.settle_ms
                })
                .fold(None, |a: Option<f64>, v| Some(a.map_or(v, |x| x.max(v))));
            let (mut silence_ms, mut via_diagnostics) = (None::<f64>, false);
            let mut detectors: Vec<Detector> = Vec::new();
            for g in &guards {
                let Some(w) = m.structure.topics.get(g) else {
                    continue;
                };
                for sub in &w.subscribers {
                    let Some(c) = m.contracts.sub_endpoints.get(sub) else {
                        continue;
                    };
                    let Some(ov) = &c.on_violation else {
                        continue;
                    };
                    let own = detector_silence_ms(
                        c.max_outage_ms,
                        c.qos.as_ref().and_then(|q| q.lease_duration_ms),
                        c.qos.as_ref().and_then(|q| q.deadline_ms),
                        mechanism_of(ov.mechanism),
                    );
                    if let Some(a) = own {
                        silence_ms = Some(silence_ms.map_or(a, |s: f64| s.min(a)));
                    }
                    via_diagnostics |= ov.mechanism == model::DetectMechanism::Diagnostics;
                    detectors.push(Detector {
                        guard: g.clone(),
                        subscriber: sub.clone(),
                        silence_ms: own,
                        within_ms: ov.within_ms,
                    });
                }
            }
            let off_host_sinks = sinks
                .iter()
                .filter(|t| {
                    matches!(
                        m.contracts.externals.get(*t),
                        Some(model::ExternalSide::Pub | model::ExternalSide::Both)
                    )
                })
                .cloned()
                .collect();
            view.hazards.push(HazardWatch {
                key: key.clone(),
                guards,
                sinks,
                ftti_ms: h.ftti_ms,
                settle_ms,
                silence_ms,
                via_diagnostics,
                detectors,
                off_host_sinks,
            });
        }
        // Phase 102 M2: the values the interceptor reads, the functions lost
        // by them, and what each level commands.
        view.fields = crate::interception::fields::declared_fields(m)
            .into_iter()
            .map(|f| (f.topic, f.path))
            .collect();
        // Phase 103 D1: a constant the resolver could not resolve (its
        // `.msg` was not on the ament index when the model was built) cannot
        // be judged. Say so once, naming it, rather than read it as held.
        for (site, p) in unresolved_constants(m) {
            if let model::PredicateValueContract::Read { read } = &p.value {
                tracing::warn!(
                    "{site}: the predicate on '{}' reads `{read}`, which the model carries \
                     unevaluated (the launch tree gave it no value when the model was built); \
                     it is not judged at run time",
                    p.field
                );
                continue;
            }
            tracing::warn!(
                "{site}: the predicate on '{}' names the constant {}, whose value the model \
                 does not carry (its message definition was not found when the model was \
                 built); it is not judged at run time. Resolve with the workspace that \
                 provides the message sourced",
                p.field,
                match &p.value {
                    model::PredicateValueContract::Constant { constant, .. } => constant.as_str(),
                    _ => "?",
                }
            );
        }
        for (key, f) in &m_functions {
            if let Some(when) = &f.when {
                view.value_fns.insert(
                    key.clone(),
                    ValueFn {
                        topics: f.members.clone(),
                        when: when.clone(),
                    },
                );
            }
        }
        for (key, mc) in &m_modes {
            let requires = mc
                .requires
                .iter()
                .map(|r| {
                    m_functions
                        .get(r)
                        .map(|f| RequiredFn {
                            members: f.members.clone(),
                            all_of: f.all_of,
                            m: f.m,
                            value_fn: f.when.as_ref().map(|_| r.clone()),
                        })
                        .unwrap_or_else(|| RequiredFn::topics(vec![r.clone()]))
                })
                .collect();
            // The level's derived route, over every hazard of its scope that
            // reaches it. A mode key is `<scope>/<name>`; a level route names
            // the bare level.
            let (scope, name) = key.rsplit_once('/').unwrap_or(("", key.as_str()));
            let bound_ms = m
                .contracts
                .hazards
                .iter()
                .filter(|(hk, _)| hk.rsplit_once('/').map(|(s, _)| s) == Some(scope))
                .flat_map(|(_, h)| h.degradation_levels.iter())
                .filter(|l| l.level == name)
                .filter_map(|l| l.route_ms)
                .fold(None, |acc: Option<f64>, v| {
                    Some(acc.map_or(v, |a| a.max(v)))
                });
            for topic in mc.commands.keys() {
                if let Some(after) = m
                    .contracts
                    .topics
                    .get(topic)
                    .and_then(|t| t.on_silence_after_ms)
                {
                    view.silence_after_ms.insert(topic.clone(), after);
                }
                let handled = m.structure.topics.get(topic).is_some_and(|w| {
                    w.subscribers.iter().any(|ep| {
                        m.contracts
                            .sub_endpoints
                            .get(ep)
                            .is_some_and(|s| s.max_outage_ms.is_some() && s.on_violation.is_some())
                    })
                });
                if handled {
                    view.silence_handled.insert(topic.clone());
                }
            }
            let required = |r: &String| {
                m_functions
                    .get(r)
                    .map(|f| RequiredFn {
                        members: f.members.clone(),
                        all_of: f.all_of,
                        m: f.m,
                        value_fn: f.when.as_ref().map(|_| r.clone()),
                    })
                    .unwrap_or_else(|| RequiredFn::topics(vec![r.clone()]))
            };
            // rlm v0.3.18 (#5): an exit to a level of a fallback sequence is
            // a re-entry the observer follows.
            let exit = mc.exit.as_ref().and_then(|e| {
                m_modes
                    .values()
                    .any(|x| x.fallback.contains(&e.to))
                    .then(|| ExitWatch {
                        holds: required(&e.on),
                        to: e.to.clone(),
                    })
            });
            view.modes.push(ModeWatch {
                key: key.clone(),
                requires,
                fallback: mc.fallback.clone(),
                requires_lost: mc.requires_lost.iter().map(required).collect(),
                exit,
                commands: mc.commands.clone(),
                bound_ms,
            });
        }
        view
    }
}

/// Every predicate whose constant the model carries without a value (phase
/// 103 D1), with where it is.
pub(crate) fn unresolved_constants(
    m: &model::SystemModel,
) -> Vec<(String, &model::PredicateContract)> {
    let unresolved = |p: &model::PredicateContract| {
        matches!(
            p.value,
            model::PredicateValueContract::Constant { value: None, .. }
                | model::PredicateValueContract::Read { .. }
        )
    };
    let mut out = Vec::new();
    for (k, f) in &m.contracts.functions {
        if let Some(p) = f.when.as_ref().filter(|p| unresolved(p)) {
            out.push((format!("function '{k}'"), p));
        }
    }
    for (k, h) in &m.contracts.hazards {
        if let Some(p) = h.when.as_ref().filter(|p| unresolved(p)) {
            out.push((format!("hazard '{k}'"), p));
        }
    }
    for (k, md) in &m.contracts.modes {
        for (t, ps) in &md.commands {
            for p in ps.iter().filter(|p| unresolved(p)) {
                out.push((format!("mode '{k}' commands on '{t}'"), p));
            }
        }
    }
    out
}

/// The side an external system provides includes the publisher.
fn external_pub(side: Option<ros_launch_manifest_types::ExternalSide>) -> bool {
    matches!(
        side,
        Some(
            ros_launch_manifest_types::ExternalSide::Pub
                | ros_launch_manifest_types::ExternalSide::Both
        )
    )
}

#[cfg(test)]
mod tests {
    /// Phase 103 D4: a hazard that enters mode M reacts by M's fallback
    /// sequence, every level in order by its own `reaction:`. M's own
    /// `reaction:` is not part of it. The observer used to read only the
    /// last level.
    #[test]
    fn a_mode_reaction_is_every_level_of_its_fallback() {
        let mut c = model::Contracts::default();
        let mode = |reaction: Option<&str>, fallback: &[&str]| model::ModeContract {
            reaction: reaction.map(str::to_string),
            fallback: fallback.iter().map(|s| s.to_string()).collect(),
            ..Default::default()
        };
        c.modes
            .insert("engaged".into(), mode(Some("own"), &["tor", "stop"]));
        c.modes.insert("tor".into(), mode(Some("tor_chain"), &[]));
        c.modes.insert("stop".into(), mode(Some("stop_chain"), &[]));
        assert_eq!(
            reaction_paths(&c, "engaged"),
            vec!["tor_chain".to_string(), "stop_chain".to_string()]
        );
        assert_eq!(reaction_paths(&c, "a_chain"), vec!["a_chain".to_string()]);
        for (k, out) in [("tor_chain", "/tor"), ("stop_chain", "/brake")] {
            c.event_chains.insert(
                k.into(),
                model::PathContract {
                    output: vec![out.to_string()],
                    ..Default::default()
                },
            );
        }
        assert_eq!(
            reaction_sinks(&c, Some(&"engaged".to_string())),
            vec!["/tor".to_string(), "/brake".to_string()]
        );
    }

    use super::*;

    /// #187: a client's `on_timeout` names its chain as the contract wrote
    /// it, while the model keys event chains by scope. The one chain of that
    /// name is found; two scopes with one give nothing, never another
    /// scope's outputs.
    #[test]
    fn a_timeout_reactions_chain_is_found_under_its_scope() {
        let chain = |out: &str| ros_launch_manifest_model::PathContract {
            output: vec![out.to_string()],
            ..Default::default()
        };
        let mut c = model::Contracts::default();
        c.event_chains
            .insert("a.launch.xml/sys.horn".into(), chain("/horn_cmd"));
        assert_eq!(chain_outputs(&c, "sys.horn"), vec!["/horn_cmd".to_string()]);
        assert_eq!(chain_outputs(&c, "horn"), Vec::<String>::new());
        c.event_chains
            .insert("b.launch.xml/sys.horn".into(), chain("/other_horn"));
        assert_eq!(chain_outputs(&c, "sys.horn"), Vec::<String>::new());
        c.event_chains.insert("sys.horn".into(), chain("/bare"));
        assert_eq!(chain_outputs(&c, "sys.horn"), vec!["/bare".to_string()]);
    }

    /// K52 (#346): a client's ε is the release jitter its sending timer
    /// path states; a sending path with none, or no sending path, leaves it
    /// unstated.
    #[test]
    fn a_clients_retry_window_reads_its_sending_paths_jitter() {
        let mut m = ros_launch_manifest_model::SystemModel::default();
        m.contracts.cli_endpoints.insert(
            "/c/lookup".into(),
            model::CliContract {
                timeout_ms: Some(10.0),
                on_timeout: Some(model::OnTimeoutContract {
                    attempts: Some(2),
                    backoff_ms: Some(5.0),
                    ..Default::default()
                }),
                ..Default::default()
            },
        );
        let path = |jitter: Option<f64>| model::PathContract {
            output: vec!["/c/lookup".into()],
            timer_jitter_ms: jitter,
            ..Default::default()
        };
        let eps = |m: &ros_launch_manifest_model::SystemModel| {
            ContractView::from_model(m).cli_on_timeout["/c/lookup"].epsilon_ms
        };
        assert_eq!(eps(&m), None, "no sending path: unstated");
        m.contracts
            .node_paths
            .insert("/c/tick".into(), path(Some(2.0)));
        assert_eq!(eps(&m), Some(2.0));
        m.contracts
            .node_paths
            .insert("/c/fast".into(), path(Some(3.0)));
        assert_eq!(eps(&m), Some(3.0), "the largest of the sending paths");
        m.contracts
            .node_paths
            .insert("/c/on_input".into(), path(None));
        assert_eq!(eps(&m), None, "a sending path with no stated jitter");
    }

    /// The two constructors must agree: a model carrying the same facts as
    /// a manifest index yields the same view the engine rules read.
    /// An external producer's `source_latency` reaches the view from both
    /// sources, and only where the external side publishes (issue #36).
    #[test]
    fn an_external_producers_source_latency_reaches_the_view() {
        let manifest = ros_launch_manifest_types::parse::parse_manifest_str(
            "topics:\n  \
               cam: { type: sensor_msgs/msg/Image, external: { side: pub, source_latency: 7ms } }\n  \
               out: { type: std_msgs/msg/Empty, external: { side: sub } }\n",
        )
        .unwrap();
        let mut index = ManifestIndex::default();
        index.externals.insert(
            "/a/cam".into(),
            ros_launch_manifest_types::ExternalSide::Pub,
        );
        index.externals.insert(
            "/a/out".into(),
            ros_launch_manifest_types::ExternalSide::Sub,
        );
        index.manifests.insert(
            0,
            ros_launch_resolve::ros::manifest_loader::ResolvedManifest {
                scope_id: 0,
                pkg: None,
                file: "x.yaml".to_string(),
                ns: "/a".to_string(),
                channel: ros_launch_resolve::ros::manifest_loader::ContractChannel::Provider,
                contract_path: std::path::PathBuf::from("x.yaml"),
                manifest,
                source: String::new(),
                diagnostics: vec![],
            },
        );
        let vi = ContractView::from_manifest_index(&index);

        let mut model = ros_launch_manifest_model::SystemModel::default();
        for (t, ms, side) in [
            ("/a/cam", 7.0, model::ExternalSide::Pub),
            ("/a/out", 3.0, model::ExternalSide::Sub),
        ] {
            model.contracts.topics.insert(
                t.into(),
                ros_launch_manifest_model::TopicContract {
                    source_latency_ms: Some(ms),
                    ..Default::default()
                },
            );
            model.contracts.externals.insert(t.into(), side);
        }
        let vm = ContractView::from_model(&model);

        for v in [&vi, &vm] {
            assert_eq!(v.external_source_latency_ms.get("/a/cam"), Some(&7.0));
            assert!(!v.external_source_latency_ms.contains_key("/a/out"));
        }
    }

    #[test]
    fn a_deadline_alone_is_a_silence_detector() {
        use ros_launch_manifest_types::DetectMechanism as M;
        for m in [M::Qos, M::Diagnostics, M::Application] {
            assert_eq!(detector_silence_ms(None, None, Some(30.0), m), Some(30.0));
            assert_eq!(
                detector_silence_ms(Some(40.0), Some(50.0), Some(30.0), m),
                Some(30.0)
            );
            assert_eq!(detector_silence_ms(None, None, None, m), None);
        }
        // `max_outage` is a silence detector only where the node evaluates
        // it (ros-contract v0.3.69 `detection_ms`); under `qos` the deadline
        // is the first to notice, and alone the outage notices nothing.
        assert_eq!(
            detector_silence_ms(Some(20.0), None, Some(30.0), M::Application),
            Some(20.0)
        );
        assert_eq!(
            detector_silence_ms(Some(20.0), None, Some(30.0), M::Qos),
            Some(30.0)
        );
        assert_eq!(detector_silence_ms(Some(20.0), None, None, M::Qos), None);
        assert_eq!(
            detector_silence_ms(Some(20.0), None, None, M::Diagnostics),
            Some(20.0)
        );
    }

    #[test]
    fn from_model_matches_from_manifest_index() {
        // Manifest-index side.
        let mut index = ManifestIndex::default();
        index.topics.insert(
            "/a/points".to_string(),
            ros_launch_resolve::ros::manifest_loader::ResolvedTopic {
                derived_from_remaps: false,
                fqn: "/a/points".to_string(),
                msg_type: "sensor_msgs/msg/PointCloud2".to_string(),
                qos: None,
                publishers: vec!["/a/sensor/points".to_string()],
                subscribers: vec!["/a/filter/points".to_string()],
                rate_hz: Some(10.0),
                derived_rate_hz: None,
                lossless: true,
                e2e: None,
                depends_on: None,
                scope_ids: vec![0],
                on_silence_after_ms: None,
            },
        );
        let mut manifest = ros_launch_manifest_types::Manifest::default();
        let mut node = ros_launch_manifest_types::NodeDecl {
            lifecycle: Some(true),
            ..Default::default()
        };
        node.publishers.insert(
            "points".to_string(),
            ros_launch_manifest_types::EndpointProps {
                min_rate_hz: Some(ros_launch_manifest_types::spelled(
                    ros_launch_manifest_types::field_table::Context::Endpoint,
                    "min_rate",
                    10.0,
                )),
                ..Default::default()
            },
        );
        manifest.nodes.insert("sensor".to_string(), node);
        let mut sub_node = ros_launch_manifest_types::NodeDecl::default();
        sub_node.subscribers.insert(
            "points".to_string(),
            ros_launch_manifest_types::EndpointProps {
                max_latency: Some(ros_launch_manifest_types::spelled(
                    ros_launch_manifest_types::field_table::Context::Endpoint,
                    "max_latency",
                    ros_launch_manifest_types::duration::Duration::from_millis_f64(5.0),
                )),
                max_outage: Some(ros_launch_manifest_types::spelled(
                    ros_launch_manifest_types::field_table::Context::Endpoint,
                    "max_outage",
                    ros_launch_manifest_types::duration::Duration::from_millis_f64(50.0),
                )),
                max_publish_age: Some(ros_launch_manifest_types::spelled(
                    ros_launch_manifest_types::field_table::Context::Endpoint,
                    "max_publish_age",
                    ros_launch_manifest_types::duration::Duration::from_millis_f64(30.0),
                )),
                link: Some("lan".to_string()),
                ..Default::default()
            },
        );
        sub_node.paths.insert(
            "filter".to_string(),
            ros_launch_manifest_types::PathDecl {
                trigger: Some(ros_launch_manifest_types::Trigger::Input(vec![
                    "points".to_string(),
                ])),
                output: vec!["filtered".to_string()],
                max_latency: Some(ros_launch_manifest_types::spelled(
                    ros_launch_manifest_types::field_table::Context::Path,
                    "max_latency",
                    ros_launch_manifest_types::duration::Duration::from_millis_f64(4.0),
                )),
                ..Default::default()
            },
        );
        manifest.nodes.insert("filter".to_string(), sub_node);
        // The link's clocks agree within 2 ms on the resolve target (#99).
        // #141: its max_transport, 3 ms.
        manifest.links.insert(
            "lan".to_string(),
            ros_launch_manifest_types::parse_manifest_str(
                "links:\n  lan: { max_transport: 3ms, clock: synced }\n",
            )
            .unwrap()
            .links["lan"]
                .clone(),
        );
        index.measured = Some(
            serde_json::from_value(serde_json::json!({
                "robot": { "clock_offset": { "lan": { "max": "2ms", "source": "measured",
                    "n": 86400, "run": "chronyc tracking 24h" } } }
            }))
            .unwrap(),
        );
        index.measured_target = Some("robot".to_string());
        index.manifests.insert(
            0,
            ros_launch_resolve::ros::manifest_loader::ResolvedManifest {
                scope_id: 0,
                pkg: None,
                file: "x.yaml".to_string(),
                ns: "/a".to_string(),
                channel: ros_launch_resolve::ros::manifest_loader::ContractChannel::Provider,
                contract_path: std::path::PathBuf::from("x.yaml"),
                manifest,
                source: String::new(),
                diagnostics: vec![],
            },
        );

        // Model side carrying the same facts.
        let mut model = ros_launch_manifest_model::SystemModel::default();
        model.structure.topics.insert(
            "/a/points".to_string(),
            ros_launch_manifest_model::TopicWiring {
                msg_type: "sensor_msgs/msg/PointCloud2".to_string(),
                publishers: vec!["/a/sensor/points".to_string()],
                subscribers: vec!["/a/filter/points".to_string()],
                ..Default::default()
            },
        );
        model.contracts.topics.insert(
            "/a/points".to_string(),
            ros_launch_manifest_model::TopicContract {
                rate_hz: Some(10.0),
                lossless: true,
                ..Default::default()
            },
        );
        model.contracts.pub_endpoints.insert(
            "/a/sensor/points".to_string(),
            ros_launch_manifest_model::PubContract {
                min_rate_hz: Some(10.0),
                ..Default::default()
            },
        );
        model.contracts.node_paths.insert(
            "/a/filter/filter".to_string(),
            ros_launch_manifest_model::PathContract {
                input: vec!["/a/filter/points".to_string()],
                output: vec!["/a/filter/filtered".to_string()],
                trigger: Some(ros_launch_manifest_sched::EffectiveTrigger::Input(vec![
                    "/a/filter/points".to_string(),
                ])),
                max_latency_ms: Some(4.0),
                ..Default::default()
            },
        );
        model.contracts.sub_endpoints.insert(
            "/a/filter/points".to_string(),
            ros_launch_manifest_model::SubContract {
                max_latency_ms: Some(5.0),
                max_outage_ms: Some(50.0),
                max_publish_age_ms: Some(30.0),
                link: Some("lan".to_string()),
                ..Default::default()
            },
        );
        model.contracts.links.insert(
            "lan".to_string(),
            ros_launch_manifest_model::LinkContract {
                max_transport_ms: 3.0,
                synced: true,
                clock_offset_ms: Some(2.0),
                ..Default::default()
            },
        );
        model.structure.nodes.insert(
            "/a/sensor".to_string(),
            ros_launch_manifest_model::NodeInstance {
                scope: "/a".to_string(),
                lifecycle: true,
                ..Default::default()
            },
        );

        let vi = ContractView::from_manifest_index(&index);
        let vm = ContractView::from_model(&model);

        assert_eq!(
            vi.topics["/a/points"].msg_type,
            vm.topics["/a/points"].msg_type
        );
        assert_eq!(
            vi.topics["/a/points"].publishers,
            vm.topics["/a/points"].publishers
        );
        assert!(vi.topics["/a/points"].lossless && vm.topics["/a/points"].lossless);
        assert_eq!(
            vi.pub_min_rate.get("/a/sensor/points"),
            vm.pub_min_rate.get("/a/sensor/points")
        );
        assert_eq!(
            vi.sub_transmission.get("/a/filter/points"),
            vm.sub_transmission.get("/a/filter/points")
        );
        assert!(vm.sub_transmission.contains_key("/a/filter/points"));
        assert_eq!(
            vm.sub_transmission["/a/filter/points"].clock_offset_ms,
            Some(2.0)
        );
        // #141: the hop's link and bound, the same on both paths.
        assert_eq!(
            vm.sub_transport.get("/a/filter/points"),
            Some(&SubTransport {
                link: "lan".into(),
                max_transport_ms: 3.0,
                synced: true,
                clock_offset_ms: Some(2.0),
            })
        );
        assert_eq!(
            vi.sub_transport.get("/a/filter/points"),
            vm.sub_transport.get("/a/filter/points")
        );
        assert_eq!(vi.sub_publish_age_ms.get("/a/filter/points"), Some(&30.0));
        assert_eq!(vm.sub_publish_age_ms.get("/a/filter/points"), Some(&30.0));
        assert_eq!(vi.path_latency, vm.path_latency);
        assert_eq!(
            vm.path_latency,
            [PathLatencyWatch {
                key: "/a/filter/filter".into(),
                inputs: vec!["/a/filter/points".into()],
                outputs: vec!["/a/filter/filtered".into()],
                max_latency_ms: 4.0,
                miss: None,
            }]
        );
        assert!(vi.lifecycle_nodes.contains("/a/sensor"));
        assert!(vm.lifecycle_nodes.contains("/a/sensor"));
    }
}
