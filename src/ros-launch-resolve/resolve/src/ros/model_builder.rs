//! Build a `SystemModel` (ros-launch-manifest-model) from the resolved
//! pipeline outputs: `LaunchDump` (structure), `ManifestIndex` (contracts),
//! and the derived scheduling plan (execution).
//!
//! This is the mapping half of `ros-launch-resolve resolve` (RFC-0050 /
//! docs/design/system-model.md). The model is early-bound: everything here
//! is post arg-binding, post condition-filtering, post cross-scope merge —
//! no variables or conditions survive into the artifact.

use indexmap::IndexMap;
use std::{
    collections::{BTreeMap, BTreeSet},
    path::{Path, PathBuf},
};

use ros_launch_manifest_model as model;
use ros_launch_manifest_sched::{DEFAULT_TASK, EffectiveTrigger, TaskDef, TaskPlatformSpec};
use ros_launch_manifest_types::{Bound, EndpointProps, OptBound, ParamBinding, QosDecl};
use sha2::{Digest, Sha256};

use crate::ros::{
    launch_dump::{LaunchDump, ParamSource as DumpParamSource, ScopeEntry},
    manifest_loader::ManifestIndex,
    sched_loader::DerivedSchedPlan,
};

/// Scheduling inputs for the execution layer.
pub struct SchedInputs<'a> {
    /// The derived, override-applied, flattened plan. Task definitions are
    /// synthesized from it (the legacy bridge that declared them is gone,
    /// rlm v0.3.0).
    pub derived: &'a DerivedSchedPlan,
}

/// rlm v0.1.63 -- a mode override's target in the model's own keys, keyed
/// exactly as this builder keys each table: an endpoint and a node path by
/// `<node FQN>/<name>` (the node resolved the way `pub_endpoints` resolves
/// it), a scope path by `scope_key`, a topic by its qualified name. `None`
/// for a target naming no declared requirement, which
/// `override-target-missing` reports.
fn resolved_override(
    index: &ManifestIndex,
    nodes: &IndexMap<String, model::NodeInstance>,
    scope_id: usize,
    target: &str,
    scope_key: &dyn Fn(&str) -> String,
) -> Option<model::ResolvedOverride> {
    use super::manifest_loader::{OverrideSite, override_site, qualify_name};
    let (site, field) = override_site(index, scope_id, target)?;
    let ns = index.manifests.get(&scope_id).map_or("", |m| m.ns.as_str());
    let node_key =
        |node: &str, name: &str| format!("{}/{name}", resolve_node_ref(nodes, &fqn(ns, node)));
    let (table, key) = match site {
        OverrideSite::ScopePath { name } => (model::OverrideTable::EventChains, scope_key(name)),
        OverrideSite::Topic { name } => (model::OverrideTable::Topics, qualify_name(ns, name)),
        OverrideSite::NodePath { node, name } => {
            (model::OverrideTable::NodePaths, node_key(node, name))
        }
        OverrideSite::Pub { node, name } => {
            (model::OverrideTable::PubEndpoints, node_key(node, name))
        }
        OverrideSite::Sub { node, name } => {
            (model::OverrideTable::SubEndpoints, node_key(node, name))
        }
    };
    // The field keeps the name the model and its readers use: since rlm
    // v0.3.21 the contract's rate keys lose `_hz`, the model's do not.
    let field = match field {
        "min_rate" => "min_rate_hz",
        "max_rate" => "max_rate_hz",
        "rate" => "rate_hz",
        other => other,
    };
    Some(model::ResolvedOverride {
        table,
        key,
        field: field.to_string(),
    })
}

/// Join a namespace and a name into an FQN (`/ns/name`, root-safe). An
/// absolute name (a contract's `/k36_gate`) is already one: joining it gave
/// `//k36_gate`, a key no endpoint ref of the view matched.
fn fqn(ns: &str, name: &str) -> String {
    if name.starts_with('/') {
        return name.to_string();
    }
    let ns = ns.trim_end_matches('/');
    if ns.is_empty() {
        format!("/{name}")
    } else if ns.starts_with('/') {
        format!("{ns}/{name}")
    } else {
        format!("/{ns}/{name}")
    }
}

/// The key of a scope-scoped contract entry (a scope path, a hazard, a
/// function, a mode): `"<scope id>/<name>"`, the shape the model documents
/// for all four maps and the one `ros-launch-manifest-derive` splits at the
/// last `/` to find the scope. This used to go through [`fqn`], which
/// prepends a slash the scope id does not carry (`/bringup.launch.xml/e2e`
/// for a scope keyed `bringup.launch.xml`), so a reader looking the scope up
/// found nothing and resolved no chain (rlm CHANGELOG v0.1.37, seam 1). A
/// scope id may itself contain `/` (`pkg/file.launch.xml`); a name never
/// does, so the last `/` is always the split.
fn scope_scoped_key(scope: &str, name: &str) -> String {
    format!("{scope}/{name}")
}

/// The nearest enclosing FILE scope for `scope_id`, walking up through any
/// `<group>` scopes. Every scope chains up to a file scope (the root is one),
/// so this returns `Some` for any valid id.
///
/// Phase 48 (namespace/scope detangle): a scope's identity is STRUCTURAL —
/// which launch file it came from — not its namespace. `<group>` scopes are a
/// parser-internal refinement (the Python parser doesn't create them at all;
/// it scopes only `<include>`), so the model folds them into their file scope.
fn nearest_file_scope(dump: &LaunchDump, scope_id: usize) -> Option<usize> {
    let mut cur = Some(scope_id);
    while let Some(id) = cur {
        let s = dump.scopes.iter().find(|s| s.id == id)?;
        if s.is_file_scope() {
            return Some(id);
        }
        cur = s.parent;
    }
    None
}

/// Structural, parser-independent scope label for a FILE scope: its
/// `<pkg>/<file>` origin (or bare file / `<root>` when unknown).
fn file_scope_base(s: &ScopeEntry) -> String {
    match (s.pkg(), s.file()) {
        (Some(pkg), Some(file)) => format!("{pkg}/{file}"),
        (_, Some(file)) => file.to_string(),
        _ => "<root>".to_string(),
    }
}

/// Deterministic, unique scope keys for FILE scopes only — keyed by their
/// `<pkg>/<file>` origin (STRUCTURE, not namespace; Phase 48), disambiguated
/// with `#<id>` when the same file is included more than once. `<group>`
/// scopes get no key of their own; consumers resolve a node/parent scope id to
/// its file scope via [`nearest_file_scope`]. Namespace lives on each node
/// (`node.namespace`, whence FQNs), never on the scope.
fn scope_keys(dump: &LaunchDump) -> BTreeMap<usize, String> {
    let mut count: BTreeMap<String, usize> = BTreeMap::new();
    for s in &dump.scopes {
        if s.is_file_scope() {
            *count.entry(file_scope_base(s)).or_default() += 1;
        }
    }
    let mut keys = BTreeMap::new();
    for s in &dump.scopes {
        if !s.is_file_scope() {
            continue;
        }
        let base = file_scope_base(s);
        let key = if count.get(&base).copied().unwrap_or(0) > 1 {
            format!("{base}#{}", s.id)
        } else {
            base
        };
        keys.insert(s.id, key);
    }
    keys
}

/// The model scope key (`structure.scopes`) of the file scope enclosing the
/// dump's scope `scope_id` — what a node in that scope is keyed under
/// (play_launch #386's unresolved-package report names scopes this way).
pub fn file_scope_key(dump: &LaunchDump, scope_id: usize) -> Option<String> {
    let fid = nearest_file_scope(dump, scope_id)?;
    scope_keys(dump).remove(&fid)
}

/// Model scope key -> the dump's scope id, for the file scopes (phase 106
/// export: an `<include>` needs the dump entry's path, arguments and
/// namespace).
pub fn scope_keys_by_key(dump: &LaunchDump) -> std::collections::HashMap<String, usize> {
    scope_keys(dump)
        .into_iter()
        .map(|(id, k)| (k, id))
        .collect()
}

/// The model key a node takes: its FQN, numbered `-1`, `-2`, ... when it is
/// un-named (always) or its FQN is `taken` already. The one rule for model
/// keys (issues 0001, 0017, 0018); [`dump_model_keys`] replays it.
fn claim_key(node_fqn: &str, unnamed: bool, taken: impl Fn(&str) -> bool) -> String {
    let mut n = 1usize;
    let mut key = if unnamed {
        format!("{node_fqn}-1")
    } else {
        node_fqn.to_string()
    };
    while taken(&key) {
        n += 1;
        key = format!("{node_fqn}-{n}");
    }
    key
}

/// The model key of each dump entry, as [`build_system_model`] assigns them:
/// plain nodes, then containers, then composables, in dump order. For
/// joining a dump entry with what the model (and the member registry, which
/// keys on the model) calls it, where an FQN cannot: an un-named node's key
/// carries an ordinal its FQN does not.
pub struct DumpModelKeys {
    pub node: Vec<String>,
    pub container: Vec<String>,
    pub load_node: Vec<String>,
}

pub fn dump_model_keys(dump: &LaunchDump) -> DumpModelKeys {
    let mut taken = std::collections::HashSet::new();
    let mut claim = |node_fqn: String, unnamed: bool| {
        let key = claim_key(&node_fqn, unnamed, |k| taken.contains(k));
        taken.insert(key.clone());
        key
    };
    let node = dump
        .node
        .iter()
        .map(|n| {
            let name = n
                .name
                .as_deref()
                .or(n.exec_name.as_deref())
                .unwrap_or("unknown");
            claim(
                fqn(n.namespace.as_deref().unwrap_or("/"), name),
                n.name.is_none(),
            )
        })
        .collect();
    let container = dump
        .container
        .iter()
        .map(|c| claim(fqn(&c.namespace, &c.name), false))
        .collect();
    let load_node = dump
        .load_node
        .iter()
        .map(|l| claim(fqn(&l.namespace, &l.node_name), false))
        .collect();
    DumpModelKeys {
        node,
        container,
        load_node,
    }
}

/// Walk the scope parent chain from `scope_id` and return the first scope
/// that has a loaded manifest containing a node declaration named `name`.
fn find_node_decl<'a>(
    index: &'a ManifestIndex,
    dump: &LaunchDump,
    scope_id: Option<usize>,
    name: &str,
) -> Option<&'a ros_launch_manifest_types::NodeDecl> {
    let mut cur = scope_id;
    while let Some(id) = cur {
        if let Some(m) = index.manifests.get(&id)
            && let Some(decl) = m.manifest.nodes.get(name)
        {
            return Some(decl);
        }
        cur = dump
            .scopes
            .iter()
            .find(|s| s.id == id)
            .and_then(|s| s.parent);
    }
    None
}

/// Reconcile a manifest-side node reference (scope-ns-qualified manifest
/// node name, e.g. `/control_node`) with the launch-side node FQNs in
/// `structure.nodes` (e.g. `/control/control_node`). Exact hit wins; else a
/// UNIQUE bare-name (last path segment) match — the same vocabulary the
/// sched crate's assign/override selectors use; else the ref is kept as-is.
fn resolve_node_ref(nodes: &IndexMap<String, model::NodeInstance>, node_ref: &str) -> String {
    if nodes.contains_key(node_ref) {
        return node_ref.to_string();
    }
    let bare = node_ref.rsplit('/').next().unwrap_or(node_ref);
    let mut hits = nodes.keys().filter(|k| k.rsplit('/').next() == Some(bare));
    if let (Some(k), None) = (hits.next(), hits.next()) {
        return k.clone();
    }

    // A node the launch file did not name is keyed here from its EXECUTABLE
    // plus an ordinal (`…/autoware_simple_planning_simulator_node-1`, issue
    // #0017), while the remap-derived graph refers to it by the un-numbered
    // name the launch dump carries. Without this the model's own
    // `structure.topics` names a node absent from its own `structure.nodes`
    // -- measured on Autoware, every endpoint of every un-named node.
    //
    // Ambiguity is refused the same way the bare match refuses it: two
    // ordinals of the same stem mean the ref does not identify one node, and
    // guessing would attach a topic to the wrong process.
    let mut ordinal_hits = nodes.keys().filter(|k| {
        k.rsplit('/')
            .next()
            .and_then(|b| b.strip_prefix(bare))
            .is_some_and(|rest| {
                rest.strip_prefix('-')
                    .is_some_and(|n| !n.is_empty() && n.bytes().all(|c| c.is_ascii_digit()))
            })
    });
    match (ordinal_hits.next(), ordinal_hits.next()) {
        (Some(k), None) => k.clone(),
        _ => node_ref.to_string(),
    }
}

/// Reconcile an endpoint ref (`<node ref>/<endpoint>`).
fn resolve_endpoint_ref(nodes: &IndexMap<String, model::NodeInstance>, ep_ref: &str) -> String {
    match ep_ref.rsplit_once('/') {
        Some((node_ref, ep)) => format!("{}/{ep}", resolve_node_ref(nodes, node_ref)),
        None => ep_ref.to_string(),
    }
}

fn pub_contract(p: &EndpointProps, topic_qos: Option<&QosDecl>) -> Option<model::PubContract> {
    let qos = effective_qos(topic_qos, p.qos.as_ref());
    // Phase 85 D3: `aperiodic` is a statement of its own -- the endpoint
    // promises no rate, so a consumer derives no rate monitor for it.
    let aperiodic = p.aperiodic == Some(true);
    if p.min_rate_hz.is_none()
        && p.max_rate_hz.is_none()
        && qos.is_none()
        && !aperiodic
        && p.count.is_none()
        && p.created.is_none()
        && p.source_latency.is_none()
    {
        return None;
    }
    Some(model::PubContract {
        count: p.count,
        created: p.created.map(created_contract),
        min_rate_hz: p.min_rate_hz.hz(),
        max_rate_hz: p.max_rate_hz.hz(),
        qos,
        aperiodic,
        // rlm v0.3.55: where the age of this publisher's samples starts.
        source_latency_ms: p.source_latency.ms(),
        // rlm v0.3.56: set by the caller, which holds the scope's reads.
        source_latency_unknown: false,
        sources: BTreeMap::new(),
    })
}

/// The endpoint's effective QoS (topic default overlaid with the endpoint's
/// own), lowered — `None` when neither side declares anything. Phase 74:
/// this is what `up` applies to the node and what the live observer reads.
fn effective_qos(
    topic_qos: Option<&QosDecl>,
    endpoint_qos: Option<&QosDecl>,
) -> Option<model::Qos> {
    if topic_qos.is_none() && endpoint_qos.is_none() {
        return None;
    }
    Some(qos_contract(&QosDecl::effective(topic_qos, endpoint_qos)))
}

/// A `when:` predicate, lowered (rlm v0.1.46). A message constant name is
/// carried as `{ constant: NAME }`, never as a string literal, and since
/// rlm v0.3.15 with its value, read from the `.msg` of the first of
/// `topics` whose definition resolves it (play_launch phase 103 D1).
fn predicate_on(
    index: &ManifestIndex,
    topics: &[String],
    p: &ros_launch_manifest_types::ValuePredicate,
) -> model::PredicateContract {
    let mut out = predicate(p);
    if let model::PredicateValueContract::Constant { constant, value } = &mut out.value {
        *value = topics
            .iter()
            .find_map(|t| super::value_rules::constant_value(index, t, &p.field, constant));
    }
    out
}

fn predicate(p: &ros_launch_manifest_types::ValuePredicate) -> model::PredicateContract {
    use ros_launch_manifest_types::{CompareOp as C, PredicateValue as V};
    model::PredicateContract {
        field: p.field.clone(),
        op: match p.op {
            C::Equals => model::CompareOp::Equals,
            C::NotEquals => model::CompareOp::NotEquals,
            C::Lt => model::CompareOp::Lt,
            C::Le => model::CompareOp::Le,
            C::Gt => model::CompareOp::Gt,
            C::Ge => model::CompareOp::Ge,
        },
        value: match &p.value {
            V::Bool(b) => model::PredicateValueContract::Bool(*b),
            V::Int(i) => model::PredicateValueContract::Int(*i),
            V::Float(f) => model::PredicateValueContract::Float(*f),
            V::Constant(c) => model::PredicateValueContract::Constant {
                constant: c.clone(),
                value: None,
            },
            V::Str(s) => model::PredicateValueContract::Str(s.clone()),
            // rlm v0.3.18: a value read from the launch tree that did not
            // evaluate (its error is reported): carried as written, unjudged.
            V::Read(r) => model::PredicateValueContract::Read { read: r.clone() },
        },
    }
}

fn fault_kind(k: ros_launch_manifest_types::FaultKind) -> model::FaultKind {
    use ros_launch_manifest_types::FaultKind as F;
    match k {
        F::Omission => model::FaultKind::Omission,
        F::Late => model::FaultKind::Late,
        F::Loss => model::FaultKind::Loss,
        F::Reported => model::FaultKind::Reported,
        F::Overrun => model::FaultKind::Overrun,
        F::Repetition => model::FaultKind::Repetition,
        F::Resequencing => model::FaultKind::Resequencing,
        F::Insertion => model::FaultKind::Insertion,
    }
}

fn param_type(t: ros_launch_manifest_types::ParamType) -> model::ParamType {
    use ros_launch_manifest_types::ParamType as T;
    match t {
        T::Bool => model::ParamType::Bool,
        T::Integer => model::ParamType::Integer,
        T::Double => model::ParamType::Double,
        T::String => model::ParamType::String,
        T::ByteArray => model::ParamType::ByteArray,
        T::BoolArray => model::ParamType::BoolArray,
        T::IntegerArray => model::ParamType::IntegerArray,
        T::DoubleArray => model::ParamType::DoubleArray,
        T::StringArray => model::ParamType::StringArray,
    }
}

fn on_violation_contract(
    node_fqn: &str,
    ov: &ros_launch_manifest_types::OnViolation,
) -> model::OnViolationContract {
    use ros_launch_manifest_types::DetectMechanism as M;
    model::OnViolationContract {
        on: ov.on.iter().map(|k| fault_kind(*k)).collect(),
        reaction: format!("{node_fqn}/{}", ov.reaction),
        within_ms: ov.within.ms(),
        mechanism: match ov.mechanism {
            M::Qos => model::DetectMechanism::Qos,
            M::Diagnostics => model::DetectMechanism::Diagnostics,
            M::Application => model::DetectMechanism::Application,
        },
    }
}

fn sub_contract(
    node_fqn: &str,
    p: &EndpointProps,
    topic_qos: Option<&QosDecl>,
) -> Option<model::SubContract> {
    let state = p.state.unwrap_or(false);
    let required = p.required.unwrap_or(false);
    let qos = effective_qos(topic_qos, p.qos.as_ref());
    if p.min_rate_hz.is_none()
        && p.max_rate_hz.is_none()
        && p.max_latency.is_none()
        && p.max_outage.is_none()
        && p.max_publish_age.is_none()
        && p.availability.is_none()
        && p.outages.is_none()
        && p.on_violation.is_none()
        && qos.is_none()
        && !state
        && !required
        && p.e2e.is_none()
        && p.buffer.is_none()
        && p.max_transport.is_none()
        && p.link.is_none()
        && p.arrival_curve.is_none()
        && p.min_interarrival.is_none()
        && p.budget.is_none()
        && p.budget_period.is_none()
        && p.count.is_none()
        && p.created.is_none()
    {
        return None;
    }
    Some(model::SubContract {
        // rlm v0.3.63: the subscriber takes only E2E protected samples.
        e2e_required: p.e2e.is_some(),
        count: p.count,
        created: p.created.map(created_contract),
        min_rate_hz: p.min_rate_hz.hz(),
        max_rate_hz: p.max_rate_hz.hz(),
        max_latency_ms: p.max_latency.ms(),
        max_outage_ms: p.max_outage.ms(),
        // rlm v0.3.55: how old a sample may be when published, judged over
        // the whole tree by `derive::publish_ages` (`check`).
        max_publish_age_ms: p.max_publish_age.ms(),
        availability: p.availability.map(|a| model::AvailabilityContract {
            min: a.min,
            over_ms: a.over.as_millis_f64(),
        }),
        // rlm v0.3.55 (rlm #38): how often outage episodes may begin.
        outages: p.outages.map(|o| model::OutagesContract {
            max: o.max,
            in_ms: o.within.as_millis_f64(),
        }),
        state,
        required,
        qos,
        on_violation: p
            .on_violation
            .as_ref()
            .map(|ov| on_violation_contract(node_fqn, ov)),
        // The discipline of a `state: true` subscription (design issue #52):
        // a second toolchain sizes the queue it allocates from this.
        buffer: p.buffer.map(|b| match b {
            ros_launch_manifest_types::Buffer::Latest => model::BufferContract::Latest,
            ros_launch_manifest_types::Buffer::Queue => model::BufferContract::Queue,
        }),
        // Issue #0042: one ROS topic does not have one transport cost —
        // a collocated subscriber pays a pointer handoff where a remote one
        // pays the network. The resolver honoured that (`manifest_graph.rs`)
        // and the model did not, so `derive` charged the topic default on
        // every edge and the two computed different route totals. Carrying
        // it here is what lets `TopicView::transport_ms` apply the same
        // precedence the resolver applies.
        max_transport_ms: p.max_transport.ms(),
        // play_launch phase 97: the link the hop crosses; its number is
        // already in `max_transport_ms` (rlm puts it there at parse).
        link: p.link.clone(),
        // rlm v0.1.64 (nano-ros RFC-0074): what the subscriber is made to
        // absorb. The grammar requires both numbers, so this copies them.
        arrival_curve: p.arrival_curve.map(|i| model::ArrivalCurve {
            rate_hz: i.rate_hz,
            burst: i.burst,
        }),
        // rlm v0.1.68 (nano-ros RFC-0108 D1): what bounds this input's
        // arrivals. The grammar refuses a budget without its period, so the
        // two arrive together or not at all.
        min_interarrival_ms: p.min_interarrival.map(|d| d.as_millis_f64()),
        budget_ms: p.budget.map(|d| d.as_millis_f64()),
        budget_period_ms: p.budget_period.map(|d| d.as_millis_f64()),
        sources: BTreeMap::new(),
    })
}

/// One `links.<name>` as the model carries it (phase 97).
pub(crate) fn link_contract(l: &ros_launch_manifest_types::LinkDecl) -> model::LinkContract {
    // `None`: read from the launch tree and unresolved (rlm v0.3.53), which
    // the value rules already report as an error.
    let source = l.max_transport.as_ref().and_then(|b| b.source.as_ref());
    model::LinkContract {
        max_transport_ms: l.max_transport.as_ref().and_then(|b| b.ms()).unwrap_or(0.0),
        synced: l.clock == ros_launch_manifest_types::LinkClock::Synced,
        source: source.map(|s| s.kind.as_str().to_string()),
        run: source
            .and_then(|s| s.measured.as_ref())
            .and_then(|m| m.run.clone()),
        measured_max_ms: None,
        clock_offset_ms: None,
        loss: l.loss.count_per().map(|c| model::LossContract {
            max: c.n,
            window: c.w,
        }),
    }
}

/// A service server's contract: its response deadline and, since rlm
/// v0.1.68, what bounds its requests (`min_interarrival`, `budget` +
/// `budget_period`). `None` when it states none of them.
fn srv_contract(p: &ros_launch_manifest_types::SrvEndpointProps) -> Option<model::SrvContract> {
    let c = model::SrvContract {
        count: p.count,
        created: p.created.map(created_contract),
        max_response_ms: p.max_response.ms(),
        min_interarrival_ms: p.min_interarrival.map(|d| d.as_millis_f64()),
        budget_ms: p.budget.map(|d| d.as_millis_f64()),
        budget_period_ms: p.budget_period.map(|d| d.as_millis_f64()),
        // rlm v0.2.5 (phase 95): what licenses a retry, and the staleness
        // bound that keeps a request the client gave up on from acting.
        idempotent: p.idempotent,
        stale_after_ms: p.stale_after.map(|d| d.as_millis_f64()),
        sources: BTreeMap::new(),
    };
    (c != model::SrvContract::default()).then_some(c)
}

/// A service client's contract (rlm v0.1.69 `call`, v0.2.5 the wait and
/// its fallbacks). `service_transport` is the request leg its service
/// states, taken when the client states none. `None` when nothing is
/// stated.
fn cli_contract(
    p: &ros_launch_manifest_types::EndpointProps,
    route_ms: Option<f64>,
) -> Option<model::CliContract> {
    let c = model::CliContract {
        count: p.count,
        created: p.created.map(created_contract),
        call: p.call.map(call_mode),
        timeout_ms: p.timeout.as_ref().and_then(|t| t.ms()),
        on_timeout: p.on_timeout.as_ref().map(|o| model::OnTimeoutContract {
            reaction: o.reaction.clone(),
            attempts: o.attempts(),
            backoff_ms: o
                .retry
                .as_ref()
                .and_then(|r| r.backoff)
                .map(|d| d.as_millis_f64()),
            // #187: R, the route the walk charged the reaction (rlm v0.3.68).
            route_ms,
        }),
        on_rejected: p.on_rejected.clone(),
        max_transport_ms: p.max_transport.ms(),
        sources: BTreeMap::new(),
    };
    (c != model::CliContract::default()).then_some(c)
}

/// rlm v0.3.48 (nano-ros #7030): when an endpoint is created, grammar to
/// model.
fn created_contract(c: ros_launch_manifest_types::Created) -> model::CreatedContract {
    match c {
        ros_launch_manifest_types::Created::Init => model::CreatedContract::Init,
        ros_launch_manifest_types::Created::Deferred => model::CreatedContract::Deferred,
    }
}

/// rlm v0.1.69: a client's call mode, grammar to model.
fn call_mode(c: ros_launch_manifest_types::CallMode) -> model::CallMode {
    match c {
        ros_launch_manifest_types::CallMode::Blocking => model::CallMode::Blocking,
        ros_launch_manifest_types::CallMode::Async => model::CallMode::Async,
    }
}

fn qos_contract(q: &QosDecl) -> model::Qos {
    model::Qos {
        reliability: q.reliability.clone(),
        durability: q.durability.clone(),
        history: q.history.clone(),
        depth: q.depth,
        lifespan_ms: q.lifespan.map(|d| d.as_millis_f64() as u64),
        liveliness: q.liveliness.clone(),
        deadline_ms: q.deadline.map(|d| d.as_millis_f64()),
        lease_duration_ms: q.lease_duration.map(|d| d.as_millis_f64()),
    }
}

/// The model field a value read from the launch tree fills, from its
/// contract path below the entry (`max_outage.duration` -> `max_outage_ms`,
/// `trigger.timer.rate_hz` -> `rate_hz`).
fn model_field(rest: &str) -> String {
    const MS: &[&str] = &[
        "max_outage",
        "max_publish_age",
        "source_latency",
        "max_transport",
        "max_latency",
        "min_latency",
        "max_jitter",
        "within",
        "ftti",
        "detection",
        "fdti",
        "max_response",
        "min_interarrival",
        "budget",
        "budget_period",
        "deadline",
        "lease_duration",
        "lifespan",
        "max_interval",
        "timeout",
        "response",
        "stale_after",
    ];
    let rest = rest
        .strip_suffix(".duration")
        .or_else(|| rest.strip_suffix(".value"))
        .unwrap_or(rest);
    match rest {
        "trigger.timer.rate" | "trigger.timer.rate_hz" => return "rate_hz".to_string(),
        // rlm v0.3.21: the contract's rate keys lose `_hz`; the model's keep it.
        "min_rate" => return "min_rate_hz".to_string(),
        "max_rate" => return "max_rate_hz".to_string(),
        "rate" => return "rate_hz".to_string(),
        "arrival_curve.rate" => return "arrival_curve.rate_hz".to_string(),
        // rlm v0.3.48: `availability: { min, over }`, the window in ms.
        "availability.over" => return "availability.over_ms".to_string(),
        // rlm v0.3.55: `outages: { max, in }`, the window in ms.
        "outages.in" => return "outages.in_ms".to_string(),
        // rlm v0.3.56: an external producer's source latency, read from the
        // launch tree; the model keeps it flat on the topic.
        "external.source_latency" => return "source_latency_ms".to_string(),
        "trigger.timer.jitter" => return "timer_jitter_ms".to_string(),
        // rlm v0.3.33 (phase 107 D): `dwell: { min, max }` is `min_dwell`'s
        // new spelling; the model keeps the old field names.
        "dwell" | "dwell.min" => return "min_dwell.duration_ms".to_string(), // terms: allow (model field)
        "dwell.max" => return "min_dwell.max_ms".to_string(), // terms: allow (model field)
        // rlm v0.3.32 (phase 107 B, N2, N5): new contract keys, old model
        // fields.
        "arrival_curve.min_interarrival" => return "min_interarrival_ms".to_string(),
        "fdti" => return "detection_ms".to_string(),
        "fault_reaction.within" => return "on_violation.within_ms".to_string(), // terms: allow (model field)
        "min_dwell" => return "min_dwell.duration_ms".to_string(), // terms: allow (model field)
        // rlm v0.3.18: a dwell range's ends.
        "min_dwell.duration.min" => return "min_dwell.duration_ms".to_string(), // terms: allow (model field)
        "min_dwell.duration.max" => return "min_dwell.max_ms".to_string(), // terms: allow (model field)
        "safe_state.settle" => return "safe_state.settle_ms".to_string(),
        "on_timeout.retry.backoff" => return "on_timeout.backoff_ms".to_string(),
        _ => {}
    }
    let (head, last) = rest.rsplit_once('.').unwrap_or(("", rest));
    let field = if MS.contains(&last) {
        format!("{last}_ms")
    } else {
        last.to_string()
    };
    if head.is_empty() {
        field
    } else {
        format!("{head}.{field}")
    }
}

/// Phase 94: where each value of the contract entry at `prefix` that was
/// read from the launch tree came from, keyed by the model field it fills.
/// Empty for an entry whose numbers are all written.
/// Whether the contract value at `path` (its bare or `.duration` spelling)
/// reads the launch tree and has no value in this scope (rlm v0.3.56).
fn read_without_value(manifest: &ros_launch_manifest_types::Manifest, path: &str) -> bool {
    manifest.value_refs.iter().any(|r| {
        (r.path == path || r.path.strip_suffix(".duration") == Some(path)) && r.resolved.is_none()
    })
}

fn value_sources(
    manifest: &ros_launch_manifest_types::Manifest,
    prefix: &str,
) -> BTreeMap<String, model::ValueSource> {
    use ros_launch_manifest_types::values::ReadKind;
    let mut out = BTreeMap::new();
    for r in &manifest.value_refs {
        let Some(rest) = r
            .path
            .strip_prefix(prefix)
            .and_then(|x| x.strip_prefix('.'))
        else {
            continue;
        };
        let Some(res) = &r.resolved else { continue };
        let reads = res
            .reads
            .iter()
            .map(|x| match &x.kind {
                ReadKind::Param { node, name } => model::ValueRead::Param {
                    node: node.clone(),
                    name: name.clone(),
                    value: x.value.clone(),
                    at: x.at.clone(),
                },
                ReadKind::Var { name } => model::ValueRead::Var {
                    name: name.clone(),
                    value: x.value.clone(),
                    at: x.at.clone(),
                },
                ReadKind::Let { name } => model::ValueRead::Let {
                    name: name.clone(),
                    value: x.value.clone(),
                },
            })
            .collect();
        out.insert(
            model_field(rest),
            model::ValueSource {
                written: r.written.clone(),
                reads,
            },
        );
    }
    out
}

/// An acknowledged finding as `meta.diagnostics` carries it (phase 85 D8):
/// the diagnostic's own line with `acknowledged` for its severity, then the
/// entry and its reason, as `check` prints them. A per-scope finding keeps
/// its launch file prefix, as a warning's does.
pub(crate) fn acknowledged_line(
    index: &super::manifest_loader::ManifestIndex,
    a: &super::acknowledge::Acknowledged,
) -> String {
    let d = &a.diagnostic;
    let file = a
        .contract_path
        .file_name()
        .map(|f| f.to_string_lossy().into_owned())
        .unwrap_or_default();
    let line = format!(
        "[{}] deviated: {} (at {}; deviations[{}] in {file}: {})",
        d.rule_id, d.message, d.path, a.entry, a.reason
    );
    match a.scope_id.and_then(|id| index.manifests.get(&id)) {
        Some(m) => format!("{}: {line}", m.file),
        None => line,
    }
}

/// A derivation record as the model carries it (phase 91 E10).
fn source_of(d: &ros_launch_manifest_types::Derivation) -> model::DerivedSource {
    model::DerivedSource {
        by: d.by.clone(),
        version: d.version.clone(),
        sha256: d.sha256.clone(),
        hazard: None,
        inputs: d.inputs.iter().cloned().collect(),
    }
}

/// The source of a bound an extension derived, `None` for a written one.
fn derived_source(b: Option<&Bound>) -> Option<model::DerivedSource> {
    Some(source_of(b?.source.as_ref()?.derived.as_deref()?))
}

/// A supervision's reaction, by its key in the model (phase 93): a node
/// path's in `contracts.node_paths`, a scope path's in
/// `contracts.event_chains`.
fn reaction_key(
    nodes: &IndexMap<String, model::NodeInstance>,
    reaction: super::supervision::ReactionTarget,
    scope_key: &dyn Fn(Option<usize>) -> String,
) -> String {
    match reaction {
        super::supervision::ReactionTarget::NodePath { node, path } => {
            format!("{}/{path}", resolve_node_ref(nodes, &node))
        }
        super::supervision::ReactionTarget::ScopePath { scope_id, name } => {
            scope_scoped_key(&scope_key(Some(scope_id)), &name)
        }
    }
}

fn model_mechanism(m: ros_launch_manifest_types::SuperviseMechanism) -> model::SuperviseMechanism {
    match m {
        ros_launch_manifest_types::SuperviseMechanism::Executor => {
            model::SuperviseMechanism::Executor
        }
        ros_launch_manifest_types::SuperviseMechanism::Timer => model::SuperviseMechanism::Timer,
    }
}

fn path_contract(
    decl: &ros_launch_manifest_types::PathDecl,
    input: Vec<String>,
    output: Vec<String>,
    // How `safe_state.emits` (an endpoint name on a node path, a topic on a
    // scope path) becomes a model key.
    emits_key: &dyn Fn(&str) -> String,
    // The trigger fact for a node path; `None` for a scope path, which the
    // model documents as carrying none.
    trigger: Option<EffectiveTrigger>,
) -> model::PathContract {
    // Phase 85 D1: a timer's release jitter, beside its trigger. Node paths
    // only, like the trigger.
    let timer_jitter_ms = trigger
        .as_ref()
        .and(decl.timer_jitter())
        .and_then(Bound::ms);
    model::PathContract {
        safe_state: decl.safe_state.as_ref().map(|s| model::SafeStateContract {
            emits: emits_key(&s.emits),
            settle_ms: s.written_settle_ms(),
            // Phase 91 E10: a derived settle is set by the caller from the
            // fault walk, which knows the hazards that reach it.
            settle_derived: None,
            // rlm v0.1.62: set by the caller from the lowering, node paths
            // only.
            supervise: None,
        }),
        input,
        output,
        // Design issue #52, row 1. `input` alone said nothing about what
        // fires a path: a timer, a `once` loader, a `spontaneous` server and
        // an unclassified path all lowered to `input: []`, and a consumer
        // reading "empty = periodic" rebuilt the timer's rate from a
        // publisher's `min_rate_hz` promise. The rate lives here now.
        trigger,
        sync: decl.sync.as_ref().map(|sy| model::SyncContract {
            policy: match sy.policy {
                ros_launch_manifest_types::SyncPolicy::Exact => model::SyncPolicy::Exact,
                ros_launch_manifest_types::SyncPolicy::Approximate => {
                    model::SyncPolicy::Approximate
                }
                ros_launch_manifest_types::SyncPolicy::TimeoutAny => model::SyncPolicy::TimeoutAny,
            },
            max_interval_ms: sy.max_interval.map(|d| d.as_millis_f64()),
            timeout_ms: sy.timeout.map(|d| d.as_millis_f64()),
        }),
        max_latency_ms: decl.max_latency.ms(),
        min_latency_ms: decl.min_latency.ms(),
        // Phase 67 added these to the contract and to the sched crate's
        // `MapperPath`, but not here — and the model is the only thing a
        // second toolchain reads. nano-ros builds its `MapperPath` from the
        // model, so until this line it could not see a declared jitter bound
        // or miss policy at all; the two toolchains were scheduling the same
        // system from different information, which is the seam
        // `contract-axes.md` §5 names.
        max_jitter_ms: decl.max_jitter.ms(),
        // rlm v0.3.54: an event chain's `route:`, which the shared derivation
        // (`resolve_chains`) routes the chain by. Node paths carry none.
        route: decl.route.map(|r| match r {
            ros_launch_manifest_types::ChainRoute::Latest => model::ChainRoute::Latest,
            ros_launch_manifest_types::ChainRoute::Earliest => model::ChainRoute::Earliest,
        }),
        miss: decl.miss.as_ref().map(super::sched_derive::convert_miss),
        timer_jitter_ms,
        // Phase 93: set by the caller from the lowering, node paths only.
        supervise: None,
        // Phase 94: set by the caller, which knows the contract path.
        sources: BTreeMap::new(),
        // Design issue 65: set by the caller for a node path, which knows
        // the node's FQN the endpoint refs are spelled with.
        reads: Vec::new(),
        // rlm #46: `reads: []` written is "reads nothing", not the default.
        reads_stated: decl.reads_stated,
        // rlm K56: set by the caller beside `reads`, node paths only.
        selector_reads: Vec::new(),
    }
}

/// Translate a `types::EffectiveTrigger` into the sched crate's
/// dependency-free mirror (the sched crate has no dependency on
/// `ros_launch_manifest_types`). Moved here from `sched_derive.rs` in
/// phase 78 W1: the model is where the fact is lowered, and the mapper's
/// input is derived from the model (`ros-launch-manifest-derive`), so the
/// conversion belongs to the producer. `sched_derive` keeps calling it
/// until W3 deletes that derivation.
pub(crate) fn convert_trigger(t: ros_launch_manifest_types::EffectiveTrigger) -> EffectiveTrigger {
    use ros_launch_manifest_types::EffectiveTrigger as T;
    match t {
        T::Timer { rate_hz } => EffectiveTrigger::Timer { rate_hz },
        T::Input(eps) => EffectiveTrigger::Input(eps),
        T::Once => EffectiveTrigger::Once,
        T::Aperiodic => EffectiveTrigger::Aperiodic,
        T::Event { kind, endpoints } => EffectiveTrigger::Event { kind, endpoints },
        T::E2eVerdict(v) => EffectiveTrigger::E2eVerdict(v),
        T::Unclassified => EffectiveTrigger::Unclassified,
    }
}

/// sha256 the given files (skipping unreadable ones with a diagnostic).
fn hash_inputs(
    paths: &BTreeSet<PathBuf>,
    base: Option<&Path>,
    diagnostics: &mut Vec<String>,
) -> Vec<model::InputHash> {
    let mut out = Vec::new();
    for p in paths {
        match std::fs::read(p) {
            Ok(bytes) => {
                let digest = Sha256::digest(&bytes);
                out.push(model::InputHash {
                    path: model::input_path_string(p, base),
                    sha256: format!("{digest:x}"),
                });
            }
            Err(e) => diagnostics.push(format!(
                "provenance: could not hash input {}: {e}",
                p.display()
            )),
        }
    }
    out
}

/// Synthesize a `TaskDef` table from the resolved plan when the platform
/// file declared none (mapper-derived plans): one entry per distinct
/// non-default task name, with the placement recorded under the resolve
/// target's platform sub-table.
fn synthesize_tasks(derived: &DerivedSchedPlan) -> BTreeMap<String, TaskDef> {
    let mut tasks = BTreeMap::new();
    for t in &derived.plan.tasks {
        if t.name == DEFAULT_TASK || tasks.contains_key(&t.name) {
            continue;
        }
        // The whole placement, nice, CPUs and clamp included (rlm v0.3.66,
        // #0137): a run reads the model alone.
        let placed = crate::ros::sched_loader::model_placement(t);
        let spec = TaskPlatformSpec {
            priority: t.priority,
            stack_bytes: t.stack_bytes,
            core: placed.core,
            cpus: placed.cpus,
            nice: placed.nice,
            uclamp: placed.uclamp,
            sched_class: t.sched_class.clone(),
            preempt_threshold: t.preempt_threshold,
            deadline: None,
            // rlm 6a8e287 — per-platform sporadic overrides; the legacy
            // derived-task lowering has only task-level budget/period (set
            // on TaskDef below), no sub-table split.
            budget: None,
            period: None,
            time_slice: None,
        };
        let mut def = TaskDef {
            class: t.class.clone(),
            // `t` is play_launch's own task view, which still speaks
            // microseconds; the manifest's TaskDef now carries durations.
            deadline: t
                .deadline_us
                .map(|us| ros_launch_manifest_types::duration::Duration::from_micros(us as i64)),
            period: t
                .period_us
                .map(|us| ros_launch_manifest_types::duration::Duration::from_micros(us as i64)),
            budget: t
                .budget_us
                .map(|us| ros_launch_manifest_types::duration::Duration::from_micros(us as i64)),
            deadline_policy: t.deadline_policy.clone(),
            spin_period: t
                .spin_period_us
                .map(|us| ros_launch_manifest_types::duration::Duration::from_micros(us as i64)),
            ..Default::default()
        };
        match derived.target.as_str() {
            "posix" | "native" => def.posix = Some(spec),
            "freertos" => def.freertos = Some(spec),
            "zephyr" => def.zephyr = Some(spec),
            "threadx" => def.threadx = Some(spec),
            "nuttx" => def.nuttx = Some(spec),
            _ => {}
        }
        tasks.insert(t.name.clone(), def);
    }
    tasks
}

/// Whether `package`/`executable` is one of the component containers
/// `rclcpp_components` installs, the three a launch file can start as a
/// plain `Node` and still load composables into.
fn is_stock_component_container(package: Option<&str>, executable: &str) -> bool {
    package == Some("rclcpp_components")
        && matches!(
            executable,
            "component_container" | "component_container_mt" | "component_container_isolated"
        )
}

/// Map the pipeline outputs into a `SystemModel`.
///
/// `args` is the concrete launch-argument binding; `input_paths` is every
/// file that fed the resolution (launch files, contract files, platform
/// file) — hashed into `meta.inputs` as the provenance/cache key.
pub fn build_system_model(
    dump: &LaunchDump,
    index: &ManifestIndex,
    sched: Option<&SchedInputs>,
    args: BTreeMap<String, String>,
    input_paths: &BTreeSet<PathBuf>,
    // Root that `meta.inputs` paths are recorded relative to — the bringup
    // package. `None` keeps absolute paths (issue 0293).
    input_base: Option<&Path>,
) -> model::SystemModel {
    let keys = scope_keys(dump);
    // Resolve any scope id (file OR group) to its file scope's structural key.
    let scope_key = |id: Option<usize>| -> String {
        id.and_then(|i| nearest_file_scope(dump, i))
            .and_then(|fid| keys.get(&fid).cloned())
            .unwrap_or_else(|| "<root>".to_string())
    };

    let mut diagnostics: Vec<String> = Vec::new();

    // Where each element was written (#220, ros-contract `SourceOrigin`):
    // its file scope's canonical path (`ScopeOrigin.path`), relative to
    // `input_base` as `meta.inputs` records it, and the line the frontend
    // knew. The file comes from the scope table, which both parsers write,
    // so `--parser python` gives the file with no line, as stock `launch`
    // executes a file rather than reading it.
    let scope_file = |id: Option<usize>| -> Option<String> {
        let fid = id.and_then(|i| nearest_file_scope(dump, i))?;
        let path = dump
            .scopes
            .iter()
            .find(|s| s.id == fid)?
            .origin
            .as_ref()?
            .path
            .as_deref()?;
        Some(model::input_path_string(Path::new(path), input_base))
    };
    let origin_at = |id: Option<usize>, line: Option<u32>| {
        scope_file(id).map(|file| model::SourceOrigin {
            file,
            line,
            key: None,
        })
    };

    // --- structure -------------------------------------------------------
    let mut structure = model::Structure::default();

    // structure.scopes is the include (file) tree — group scopes are folded
    // into their file scope (Phase 48). A file scope's parent is the nearest
    // file ancestor of its raw parent (skipping intervening groups).
    for s in &dump.scopes {
        if !s.is_file_scope() {
            continue;
        }
        structure.scopes.insert(
            keys[&s.id].clone(),
            model::ScopeInfo {
                // The `<include>` in the parent file; none for the root.
                origin: s.parent.and_then(|p| origin_at(Some(p), s.include_line)),
                arg_origins: s
                    .parent
                    .map(|p| {
                        s.arg_lines
                            .iter()
                            .filter_map(|(name, line)| {
                                Some((name.clone(), origin_at(Some(p), Some(*line))?))
                            })
                            .collect()
                    })
                    .unwrap_or_default(),
                parent: s
                    .parent
                    .and_then(|p| nearest_file_scope(dump, p))
                    .and_then(|fid| keys.get(&fid).cloned()),
                manifest: index
                    .manifests
                    .get(&s.id)
                    .map(|m| m.contract_path.display().to_string()),
                package: s.pkg().map(str::to_string),
                file: s.file().map(str::to_string),
                // The namespace the file was included under, for the web
                // launch tree off a model (`up <model.yaml>` has no dump).
                ns: Some(s.ns.as_str())
                    .filter(|ns| !ns.is_empty() && *ns != "/")
                    .map(str::to_string),
                // Resolved include args (49.A2) — for `context` launch-tree
                // inspection off the model.
                args: s.args.iter().map(|(k, v)| (k.clone(), v.clone())).collect(),
            },
        );
    }

    let mut contracts = model::Contracts::default();

    // R1-M4 producer side — lower the record's string params into typed
    // ParamValues (bool/int/float sniffed, else string). The embedded
    // consumer reads params from the model (it has no record.json).
    /// Infer a scalar's ROS type from its resolved string form, the same way
    /// `lower_params` does. Shared so the ordered list and the legacy map
    /// cannot disagree about a value's type.
    fn lower_scalar(v: &str) -> model::ParamValue {
        // A YAML single-quoted value is a STRING that would otherwise
        // re-type (`'5'`, `type="str"`); the parser quotes exactly those
        // (`play_launch_parser::param_value`). `True`/`False` is how the
        // parser spells a boolean.
        if let Some(s) = play_launch_parser::param_value::unquote(v) {
            return model::ParamValue::Str(s);
        }
        // An unquoted flow sequence is a list: the parser renders an array
        // that way and single-quotes a string that would read as one, so the
        // two arrive apart and stay apart (#0067, schema 2).
        if let Some(list) = model::ParamValue::list_from_flow(v) {
            return list;
        }
        match v {
            "true" | "True" => model::ParamValue::Bool(true),
            "false" | "False" => model::ParamValue::Bool(false),
            s => {
                if let Ok(i) = s.parse::<i64>() {
                    model::ParamValue::Int(i)
                } else if let Ok(f) = s.parse::<f64>() {
                    model::ParamValue::Float(f)
                } else {
                    model::ParamValue::Str(s.to_string())
                }
            }
        }
    }

    /// phase-54 / issue 0007 — carry the ORDERED parameter-source list into the
    /// model.
    ///
    /// The legacy `params` + `params_files` split cannot express ROS's
    /// ordering: it forces files-then-inline, so an inline `<param>` written
    /// BEFORE a `<param from=>` still wins. Both frontends already build this
    /// list in document order; this is what carries it the rest of the way, so
    /// `node_cmdline`'s ordered emit actually receives it.
    ///
    /// Globals occupy the HEAD, mirroring ROS applying a `SetParameter` scope
    /// before the node's own sources — and mirroring `lower_params_merged`,
    /// which chains them first. Because a non-empty list is AUTHORITATIVE for
    /// consumers, omitting them here would silently drop scope-wide params.
    ///
    /// Globals are written as [`model::ParamSource::Global`], so a consumer can
    /// tell a scope-wide broadcast from a value addressed to the node by name
    /// (`param_check`: a global a node does not declare is ignored by
    /// rclcpp, as a `/**` key is).
    ///
    /// Returns empty when the node has no ordered sources, which keeps the
    /// documented "empty means use the legacy views" contract for records that
    /// predate the ordered list.
    ///
    /// A record with globals but no ordered list (the Python parser writes
    /// none, #381) gets one built from its split views: the globals as
    /// `Global`, then its files, then its inline values, which is the
    /// order ROS applies them in (globals first) and the legacy views'
    /// files-then-inline. Without it a global would read as a by-name value
    /// under one parser and as a global under the other.
    fn lower_param_sources(
        global: Option<&[(String, String)]>,
        sources: &[DumpParamSource],
        params: &[(String, String)],
        params_files: &[String],
    ) -> Vec<model::ParamSource> {
        if sources.is_empty() {
            let global = global.unwrap_or(&[]);
            if global.is_empty() {
                return Vec::new();
            }
            let mut out: Vec<model::ParamSource> = global
                .iter()
                .map(|(name, value)| model::ParamSource::Global {
                    name: name.clone(),
                    value: lower_scalar(value),
                })
                .collect();
            out.extend(params_files.iter().map(|content| model::ParamSource::File {
                content: content.clone(),
            }));
            out.extend(
                params
                    .iter()
                    .map(|(name, value)| model::ParamSource::Inline {
                        name: name.clone(),
                        value: lower_scalar(value),
                    }),
            );
            return out;
        }
        let mut out: Vec<model::ParamSource> = global
            .unwrap_or_default()
            .iter()
            .map(|(name, value)| model::ParamSource::Global {
                name: name.clone(),
                value: lower_scalar(value),
            })
            .collect();
        // The Rust parser already puts the globals at the head of the
        // record's list, as `Inline` (phase 54). They are the `Global`
        // entries above, so that copy is dropped; left in, each global
        // would also read as a value addressed to the node by name.
        let global = global.unwrap_or(&[]);
        let repeated = sources.len() >= global.len()
            && global.iter().zip(sources).all(|((gn, gv), src)| {
                matches!(src, DumpParamSource::Inline { name, value } if name == gn && value == gv)
            });
        let sources = if repeated {
            &sources[global.len()..]
        } else {
            sources
        };
        out.extend(sources.iter().map(|src| match src {
            DumpParamSource::Inline { name, value } => model::ParamSource::Inline {
                name: name.clone(),
                value: lower_scalar(value),
            },
            DumpParamSource::File { content, .. } => model::ParamSource::File {
                content: content.clone(),
            },
        }));
        out
    }

    fn lower_params(
        params: &[(String, String)],
    ) -> std::collections::BTreeMap<String, model::ParamValue> {
        params
            .iter()
            .map(|(k, v)| (k.clone(), lower_scalar(v)))
            .collect()
    }

    // Phase 46.3a (GAP-4) — merge scope-wide `SetParameter`/global params
    // (lower precedence) with node-specific inline `<param>` values (higher
    // precedence) BEFORE lowering into typed `ParamValue`s, matching
    // `node_cmdline.rs`'s `chain!(global, node_specific).collect()` order
    // (later entries win on key collision). `global_params` has no
    // separate model field — it's folded into `NodeInstance::params` here,
    // per that field's Phase 46.3a doc comment.
    fn lower_params_merged(
        global: Option<&[(String, String)]>,
        node_specific: &[(String, String)],
    ) -> std::collections::BTreeMap<String, model::ParamValue> {
        let combined: Vec<(String, String)> = global
            .unwrap_or(&[])
            .iter()
            .cloned()
            .chain(node_specific.iter().cloned())
            .collect();
        lower_params(&combined)
    }

    let mut insert_node =
        |structure: &mut model::Structure, node_fqn: String, inst: model::NodeInstance| {
            // Phase-50 (issue 0001): TRUE duplicates keep BOTH instances —
            // the later one gets an ordinal `-N` key instead of silently
            // overwriting the earlier. `structure.nodes` is the sole spawn
            // source (47.B3), so an overwrite here means a node is never
            // spawned at all. `node_record_from_instance` derives the ROS
            // name from `inst.node_name`, so the suffix never reaches the
            // actual `__node` remap — it only disambiguates the model key,
            // the log dir, and the member id.
            //
            // The ordinal counts collisions of THIS key, not position in the
            // launch tree, and that is the point (issue 0018). The Python
            // parser keys these nodes by `launch`'s console process label
            // (`<exec>-<global process index>`), which renumbers every
            // un-named node downstream of any insertion — measured, 2 of 5
            // identities survived adding one unrelated node at the top of a
            // group, against 5 of 5 here. Python keeps its scheme because it
            // is ported from ROS launch and reflects the original behaviour;
            // the separator matches it so the two at least look alike.
            //
            // `-` is safe as a discriminator for the same reason `#` was:
            // `rclpy.validate_node_name` rejects both, so a synthetic
            // `talker-2` can never collide with a real node named `talker-2`.
            //
            // An UN-NAMED node is always numbered, from `-1`, even when it is
            // the only one: `/probe/talker-1`. The suffix marks the key as
            // executable-derived rather than authored, which is precisely the
            // set whose key is not the node's ROS name (issue 0017) — so the
            // form now says so instead of leaving `/probe/talker` looking like
            // a name somebody chose. A node the launch file DID name keeps its
            // bare key and is only ever suffixed if something else already
            // claimed it.
            let unnamed = inst.node_name.is_none();
            let key = claim_key(&node_fqn, unnamed, |k| structure.nodes.contains_key(k));
            if key != node_fqn && !(unnamed && key == format!("{node_fqn}-1")) {
                diagnostics.push(format!(
                    "structure: duplicate node instance {node_fqn} kept as {key}"
                ));
            }
            structure.nodes.insert(key, inst);
        };

    /// `on_exit_shutdown: Some(true)` in the dump is `on_exit: shutdown` in the
    /// model; anything else is the launch default, absent. The exits that end the launch (#0081, #0090): every exit is
    /// `on_exit: shutdown`, which wins over any code set; a set holding
    /// every code is `on_exit: shutdown` too.
    fn lower_exit(
        on_exit_shutdown: Option<bool>,
        codes: Option<&model::ExitCodes>,
    ) -> (Option<model::OnExit>, Option<model::ExitCodes>) {
        let every = matches!(codes, Some(model::ExitCodes::Except { except }) if except.is_empty());
        if on_exit_shutdown == Some(true) || every {
            return (Some(model::OnExit::Shutdown), None);
        }
        (None, codes.cloned())
    }

    /// play_launch phase 86 — a lifecycle node's `autostart` from the launch
    /// file. Resolved `true` is `Active`: Jazzy `LifecycleNode` requests
    /// configure then activate. Absent and `false` are both "the launch file
    /// did not ask", which is not "configure only", so neither produces
    /// `Configure` — that value is reachable only from another producer.
    /// Active when the launch activates the node (`autostart`, or a
    /// configure and an activate `ChangeState`); Configure when it only
    /// configures it (#0108).
    fn lower_autostart(
        lifecycle_autostart: Option<bool>,
        configure_only: Option<bool>,
    ) -> Option<model::Autostart> {
        if lifecycle_autostart == Some(true) {
            Some(model::Autostart::Active)
        } else if configure_only == Some(true) {
            Some(model::Autostart::Configure)
        } else {
            None
        }
    }

    // Phase 46.2 — lower the LaunchDump record's spawn fields into the
    // model's launch-input fields (`NodeInstance::{remaps,ros_args,respawn,
    // respawn_delay,env}`, Phase 46.1b). play_launch's spawn path derives
    // argv/env from these at spawn time (Phase 46.3); nano-ros ignores them.
    fn lower_remaps(remaps: &[(String, String)]) -> Vec<model::Remap> {
        remaps
            .iter()
            .map(|(from, to)| model::Remap {
                from: from.clone(),
                to: to.clone(),
            })
            .collect()
    }
    fn lower_env(env: Option<&[(String, String)]>) -> Vec<model::EnvVar> {
        env.unwrap_or(&[])
            .iter()
            .map(|(name, value)| model::EnvVar {
                name: name.clone(),
                value: value.clone(),
            })
            .collect()
    }

    for n in &dump.node {
        // GAP-1 (46.3a) — a regular <node> with no declared `name` must NOT
        // be dropped from the model. Mirror the `name.or(exec_name)`
        // fallback `execution/context.rs`/`coordinator/builder.rs` already
        // use for the record-driven spawn path (CLAUDE.md 2026-03-12 note)
        // so the model's `structure.nodes` count matches the record path's
        // spawned-node count. "unknown" is the last-resort fallback only
        // when BOTH `name` and `exec_name` are absent (raw executables with
        // no launch-declared name) — same terminal fallback
        // `prepare_node_contexts` uses.
        let name = n
            .name
            .as_deref()
            .or(n.exec_name.as_deref())
            .unwrap_or("unknown");
        let ns = n.namespace.as_deref().unwrap_or("/");
        let node_fqn = fqn(ns, name);
        let decl = find_node_decl(index, dump, n.scope, name);
        insert_node(
            &mut structure,
            node_fqn,
            model::NodeInstance {
                scope: scope_key(n.scope),
                origin: origin_at(n.scope, n.source_line),
                pkg: n.package.clone(),
                exec: Some(n.executable.clone()),
                plugin: None,
                container: None,
                // A launch-declared lifecycle node (`<lifecycle_node>`,
                // `LifecycleNode`) is one whatever its contract says; a
                // contract can additionally mark a plain `Node` whose
                // executable is managed.
                lifecycle: n.lifecycle == Some(true)
                    || decl.and_then(|d| d.lifecycle).unwrap_or(false),
                lifecycle_autostart: lower_autostart(
                    n.lifecycle_autostart,
                    n.lifecycle_configure_only,
                ),
                // GAP-4: global (scope-wide SetParameter) + node-specific,
                // global first so node-specific overrides on key collision.
                params: lower_params_merged(n.global_params.as_deref(), &n.params),
                criticality: decl.and_then(|d| d.criticality.clone()),
                // regular <node>: LaunchDump::NodeRecord carries all four
                // launch spawn fields.
                remaps: lower_remaps(&n.remaps),
                ros_args: n.ros_args.clone().unwrap_or_default(),
                respawn: n.respawn,
                respawn_delay: n.respawn_delay,
                // `on_exit=Shutdown()`: required, its exit ends the system
                // (#0063). On the model so `up <model.yaml>` sees it too.
                on_exit: lower_exit(n.on_exit_shutdown, n.shutdown_on_exit_codes.as_ref()).0,
                shutdown_on_exit_codes: lower_exit(
                    n.on_exit_shutdown,
                    n.shutdown_on_exit_codes.as_ref(),
                )
                .1,
                // How it is stopped at shutdown (#0084).
                sigterm_timeout: n.sigterm_timeout,
                sigkill_timeout: n.sigkill_timeout,
                // `<timer period="N">` — seconds before the FIRST spawn,
                // accumulated across nested timers by the parser. Unrelated
                // to `respawn_delay` above; a node may carry both.
                start_delay_secs: n.start_delay_secs,
                env: lower_env(n.env.as_deref()),
                // What it starts in and under (#0085, #0087).
                env_unset: n.env_unset.clone(),
                launch_prefix: n.launch_prefix.clone(),
                cwd: n.cwd.clone(),
                // Where its stdout and stderr go (#0112).
                output: n.output.clone(),
                // GAP-2: non-ROS CLI args (prepended before --ros-args).
                args: n.args.clone().unwrap_or_default(),
                // GAP-3: resolved external param YAML content, verbatim.
                params_files: n.params_files.clone(),
                // phase-54 / issue 0007 — carry the ORDERED list. It was
                // previously hard-coded empty here, which meant the parser
                // built the ordering and `node_cmdline`'s ordered emit was
                // never fed: an inline `<param>` written BEFORE a `<param
                // from=>` still won, because the legacy split forces
                // files-then-inline.
                param_sources: lower_param_sources(
                    n.global_params.as_deref(),
                    &n.param_sources,
                    &n.params,
                    &n.params_files,
                ),
                // GAP-5: <executable> tags (no package) carry their raw
                // command line here; real ROS nodes leave this empty.
                raw_cmd: if n.package.is_none() {
                    n.cmd.clone()
                } else {
                    Vec::new()
                },
                extra_args: Default::default(),
                // 46.3b: the DECLARED name (`None` when the launch had
                // `name=None`), distinct from the `name.or(exec_name)` FQN
                // key above — the spawn path emits `-r __node:=<name>` iff
                // this is `Some`, matching the record path's conditional
                // (`af7c524`).
                node_name: n.name.clone(),
                // A plain `Node` that runs a component container IS one:
                // Nav2's `bringup_launch.py` (Humble) starts `nav2_container`
                // as `Node(package='rclcpp_components',
                // executable='component_container_isolated')` and targets it
                // from `LoadComposableNodes` by name, which `ros2 launch`
                // serves through that process's LoadNode service. Decided by
                // what the process RUNS, never by composable references
                // (see `regular_node_colliding_dangling_composable_target_
                // is_not_container`). Only a named one: composables find a
                // container by name.
                is_container: n.name.is_some()
                    && is_stock_component_container(n.package.as_deref(), &n.executable),
            },
        );
    }
    for c in &dump.container {
        let node_fqn = fqn(&c.namespace, &c.name);
        insert_node(
            &mut structure,
            node_fqn,
            model::NodeInstance {
                scope: scope_key(c.scope),
                origin: origin_at(c.scope, c.source_line),
                pkg: Some(c.package.clone()),
                exec: Some(c.executable.clone()),
                plugin: None,
                container: None,
                lifecycle: false,
                lifecycle_autostart: None,
                // GAP-4: same global+node-specific merge as regular nodes —
                // NodeContainerRecord carries both fields too (a container
                // is itself a process with its own scope-inherited globals).
                // Also fixes a pre-existing bug: this previously discarded
                // `c.params` entirely (`Default::default()`), never lowering
                // a container's own inline params into the model at all.
                params: lower_params_merged(c.global_params.as_deref(), &c.params),
                criticality: None,
                // <node_container>: LaunchDump::NodeContainerRecord carries
                // the same four fields as a regular node (it spawns its own
                // process too).
                remaps: lower_remaps(&c.remaps),
                ros_args: c.ros_args.clone().unwrap_or_default(),
                respawn: c.respawn,
                respawn_delay: c.respawn_delay,
                on_exit: lower_exit(c.on_exit_shutdown, c.shutdown_on_exit_codes.as_ref()).0,
                shutdown_on_exit_codes: lower_exit(
                    c.on_exit_shutdown,
                    c.shutdown_on_exit_codes.as_ref(),
                )
                .1,
                sigterm_timeout: c.sigterm_timeout,
                sigkill_timeout: c.sigkill_timeout,
                // A container's own delay. Its composables ride along: they
                // cannot load before the container process exists.
                start_delay_secs: c.start_delay_secs,
                env: lower_env(c.env.as_deref()),
                // A container's prefix stays with its process when
                // play_launch replaces the executable (#0085).
                env_unset: c.env_unset.clone(),
                launch_prefix: c.launch_prefix.clone(),
                cwd: c.cwd.clone(),
                // A composable's output is its container's (#0112).
                output: c.output.clone(),
                args: c.args.clone().unwrap_or_default(),
                params_files: c.params_files.clone(),
                // phase-54 / issue 0007 — see the regular-node site above.
                param_sources: lower_param_sources(
                    c.global_params.as_deref(),
                    &c.param_sources,
                    &c.params,
                    &c.params_files,
                ),
                // Containers always have a package/executable — never raw.
                raw_cmd: Vec::new(),
                extra_args: Default::default(),
                // 46.3b: `NodeContainerRecord.name` is non-optional (a
                // container always has a name); THIS is the bit the spawn
                // path keys the --container-mode override off, so a
                // consumer never has to infer container-ness by
                // reverse-resolving composable `container=` refs.
                node_name: Some(c.name.clone()),
                is_container: true,
            },
        );
    }
    for l in &dump.load_node {
        let node_fqn = fqn(&l.namespace, &l.node_name);
        let decl = find_node_decl(index, dump, l.scope, &l.node_name);
        insert_node(
            &mut structure,
            node_fqn,
            model::NodeInstance {
                scope: scope_key(l.scope),
                origin: origin_at(l.scope, l.source_line),
                pkg: Some(l.package.clone()),
                exec: None,
                plugin: Some(l.plugin.clone()),
                container: Some(l.target_container_name.clone()),
                lifecycle: decl.and_then(|d| d.lifecycle).unwrap_or(false),
                lifecycle_autostart: None,
                // Composable nodes have no `global_params` field on
                // ComposableNodeRecord (no independent process/scope-merge
                // path of their own) — inline params only, as before.
                params: lower_params(&l.params),
                criticality: decl.and_then(|d| d.criticality.clone()),
                // composable node (`load_node`): LaunchDump::ComposableNodeRecord
                // has `remaps` and `env`, but no `ros_args`/`respawn`/
                // `respawn_delay` — a composable node has no CLI process or
                // independent lifecycle of its own (it lives inside its
                // container's process).
                remaps: lower_remaps(&l.remaps),
                ros_args: Vec::new(),
                respawn: None,
                respawn_delay: None,
                // No process of its own, so no `on_exit`: it ends with its
                // container, whose flag is the one that counts.
                on_exit: None,
                shutdown_on_exit_codes: None,
                sigterm_timeout: None,
                sigkill_timeout: None,
                // A composable has no respawn policy, but a `<timer>` CAN
                // enclose one — what it delays there is the LoadNode request,
                // not a process. Carried because the producer knows it; see
                // the `delayed_composables` diagnostic below for what
                // play_launch's runtime does with it today.
                start_delay_secs: l.start_delay_secs,
                env: lower_env(l.env.as_deref()),
                // No process of its own: it starts in its container's.
                env_unset: Vec::new(),
                launch_prefix: None,
                cwd: None,
                output: None,
                // No non-ROS args / params_files / raw_cmd for composables —
                // phase-54 / issue 0007 — NOT carried for composable nodes.
                //
                // `ComposableNodeRecord` has no `param_sources`: the parser
                // never builds one for this path (`actions/container.rs`
                // constructs them with `Vec::new()`), so there is nothing to
                // lower. Regular `<node>` and `<node_container>` above DO
                // carry it.
                //
                // Consequence: a composable node whose `<param from=>` follows
                // an inline `<param>` still gets the legacy files-then-inline
                // order, i.e. the 0007 bug. Fixing it needs the ordered list
                // built in `ComposableNodeAction` and carried through
                // `ComposableNodeRecord` first — parser-side work, tracked
                // separately rather than faked with an empty list here.
                //
                // Except where the node got global parameters it does not
                // set itself: then the list is `params` in order, those
                // entries as `Global`, so a consumer can tell the broadcast
                // from a value addressed to the node (`param_check`).
                param_sources: if l.global_param_names.is_empty() {
                    Vec::new()
                } else {
                    l.params
                        .iter()
                        .map(|(name, value)| {
                            let value = lower_scalar(value);
                            if l.global_param_names.contains(name) {
                                model::ParamSource::Global {
                                    name: name.clone(),
                                    value,
                                }
                            } else {
                                model::ParamSource::Inline {
                                    name: name.clone(),
                                    value,
                                }
                            }
                        })
                        .collect()
                },
                // they have no independent process.
                args: Vec::new(),
                params_files: Vec::new(),
                raw_cmd: Vec::new(),
                // GAP-6: LoadNode extra arguments (⊃ use_intra_process_comms).
                extra_args: l
                    .extra_args
                    .iter()
                    .map(|(k, v)| (k.clone(), v.clone()))
                    .collect(),
                // 46.3b: `ComposableNodeRecord.node_name` is non-optional; a
                // composable is not a container (it's distinguished by
                // `plugin.is_some()` anyway).
                node_name: Some(l.node_name.clone()),
                is_container: false,
            },
        );
    }

    // rlm K55: a non-public name's bounding scope, as its model scope key,
    // and its closure over the merged tree (`super::visibility`).
    let visibility_of = |b: Option<&super::visibility::Bound>| b.map(|b| scope_key(Some(b.scope)));
    let closed_of = |b: Option<&super::visibility::Bound>| b.map(|b| b.closed.clone());
    for (fqn_t, t) in &index.topics {
        structure.topics.insert(
            fqn_t.clone(),
            model::TopicWiring {
                msg_type: t.msg_type.clone(),
                publishers: t
                    .publishers
                    .iter()
                    .map(|e| resolve_endpoint_ref(&structure.nodes, e))
                    .collect(),
                subscribers: t
                    .subscribers
                    .iter()
                    .map(|e| resolve_endpoint_ref(&structure.nodes, e))
                    .collect(),
                visibility: visibility_of(index.visibility.topics.get(fqn_t)),
                closed: closed_of(index.visibility.topics.get(fqn_t)),
            },
        );
        let source_latency_ms = index
            .manifests
            .values()
            .flat_map(|m| {
                m.manifest
                    .topics
                    .iter()
                    .filter(|(k, _)| super::manifest_loader::qualify_name(&m.ns, k) == *fqn_t)
                    .filter_map(|(_, d)| d.source_latency.ms())
                    .collect::<Vec<_>>()
            })
            .next();
        let tc = model::TopicContract {
            rate_hz: t.rate_hz,
            lossless: t.lossless,
            // rlm v0.3.63: the Data ID from the contract, the carrier from
            // the target's platform file (folded in by `fold_realization`).
            e2e: t.e2e.map(|e| model::E2eContract {
                data_id: e.data_id,
                carrier: e.carrier.map(|c| match c {
                    ros_launch_manifest_types::E2eCarrier::Companion => {
                        model::E2eCarrier::Companion
                    }
                    ros_launch_manifest_types::E2eCarrier::Native => model::E2eCarrier::Native,
                }),
            }),
            depends_on: t.depends_on.clone(),
            qos: t.qos.as_ref().map(qos_contract),
            on_silence_after_ms: t.on_silence_after_ms,
            // rlm v0.3.55: an external producer's source latency
            // (`external: { side: pub, source_latency }`), from the first
            // declaring scope that states it; since v0.3.56 a bound that may
            // be read from the launch tree, evaluated in that scope.
            source_latency_ms,
            // rlm v0.3.56: read from the launch tree in a declaring scope and
            // given a value in none: unknown, never 0.
            source_latency_unknown: source_latency_ms.is_none()
                && index.manifests.values().any(|m| {
                    m.manifest.topics.keys().any(|k| {
                        super::manifest_loader::qualify_name(&m.ns, k) == *fqn_t
                            && read_without_value(
                                &m.manifest,
                                &format!("topics.{k}.external.source_latency"),
                            )
                    })
                }),
            // rlm v0.3.57: the launch configurations no launch file sets that
            // left it without a value: no producer in this deployment to
            // give a number, so the publish age is unbounded, naming them.
            source_latency_unset: if source_latency_ms.is_some() {
                Vec::new()
            } else {
                let mut names: Vec<String> = Vec::new();
                for m in index.manifests.values() {
                    for k in m.manifest.topics.keys() {
                        if super::manifest_loader::qualify_name(&m.ns, k) != *fqn_t {
                            continue;
                        }
                        let path = format!("topics.{k}.external.source_latency");
                        for r in m.manifest.value_refs.iter().filter(|r| {
                            r.path == path || r.path.strip_suffix(".duration") == Some(&path)
                        }) {
                            for n in &r.unset {
                                if !names.contains(n) {
                                    names.push(n.clone());
                                }
                            }
                        }
                    }
                }
                names
            },
            sources: index
                .manifests
                .values()
                .flat_map(|m| {
                    m.manifest
                        .topics
                        .keys()
                        .filter(|k| super::manifest_loader::qualify_name(&m.ns, k) == *fqn_t)
                        .flat_map(|k| value_sources(&m.manifest, &format!("topics.{k}")))
                        .collect::<Vec<_>>()
                })
                .collect(),
        };
        if tc != model::TopicContract::default() {
            contracts.topics.insert(fqn_t.clone(), tc);
        }
    }
    for (fqn_s, s) in &index.services {
        structure.services.insert(
            fqn_s.clone(),
            model::ServiceWiring {
                srv_type: s.srv_type.clone(),
                server: s
                    .servers
                    .iter()
                    .map(|e| resolve_endpoint_ref(&structure.nodes, e))
                    .collect(),
                client: s
                    .clients
                    .iter()
                    .map(|e| resolve_endpoint_ref(&structure.nodes, e))
                    .collect(),
                visibility: visibility_of(index.visibility.services.get(fqn_s)),
                closed: closed_of(index.visibility.services.get(fqn_s)),
            },
        );
    }
    for a in index.actions.values() {
        // rlm v0.1.69: an action's `call:` per client endpoint.
        for (client, call) in &a.client_calls {
            contracts.action_cli_endpoints.insert(
                resolve_endpoint_ref(&structure.nodes, client),
                model::CliContract {
                    call: Some(call_mode(*call)),
                    ..Default::default()
                },
            );
        }
    }
    for (fqn_a, a) in &index.actions {
        structure.actions.insert(
            fqn_a.clone(),
            model::ServiceWiring {
                srv_type: a.srv_type.clone(),
                server: a
                    .servers
                    .iter()
                    .map(|e| resolve_endpoint_ref(&structure.nodes, e))
                    .collect(),
                client: a
                    .clients
                    .iter()
                    .map(|e| resolve_endpoint_ref(&structure.nodes, e))
                    .collect(),
                visibility: visibility_of(index.visibility.actions.get(fqn_a)),
                closed: closed_of(index.visibility.actions.get(fqn_a)),
            },
        );
    }

    for (fqn_e, side) in &index.externals {
        use ros_launch_manifest_types::ExternalSide as S;
        let mapped = match side {
            S::Pub => model::ExternalSide::Pub,
            S::Sub => model::ExternalSide::Sub,
            _ => model::ExternalSide::Both,
        };
        contracts.externals.insert(fqn_e.clone(), mapped);
    }

    // --- contracts: endpoints (from each scope's node declarations) -------
    // Endpoint ref → the declared QoS of the topic it is wired to, so the
    // lowered endpoint QoS is the EFFECTIVE one (topic default overlaid with
    // the endpoint's own), the same overlay `qos-match` checks.
    let topic_qos_of: BTreeMap<String, QosDecl> = index
        .topics
        .values()
        .flat_map(|t| {
            t.publishers
                .iter()
                .chain(t.subscribers.iter())
                .filter_map(|r| t.qos.clone().map(|q| (r.clone(), q)))
                .collect::<Vec<_>>()
        })
        .collect();
    for m in index.manifests.values() {
        for (name, decl) in &m.manifest.nodes {
            let node_fqn = resolve_node_ref(&structure.nodes, &fqn(&m.ns, name));
            for (ep, props) in &decl.publishers {
                let ep_ref = format!("{node_fqn}/{ep}");
                // rlm v0.3.56: a `source_latency` read from the launch tree
                // with no value here is unknown, not unstated.
                let sl_unknown = props.source_latency.is_none()
                    && read_without_value(
                        &m.manifest,
                        &format!("nodes.{name}.pub.{ep}.source_latency"),
                    );
                let c = pub_contract(props, topic_qos_of.get(&ep_ref))
                    .or_else(|| sl_unknown.then(model::PubContract::default));
                if let Some(mut c) = c {
                    c.source_latency_unknown = sl_unknown;
                    c.sources = value_sources(&m.manifest, &format!("nodes.{name}.pub.{ep}"));
                    contracts.pub_endpoints.insert(ep_ref, c);
                }
            }
            for (ep, props) in &decl.subscribers {
                let ep_ref = format!("{node_fqn}/{ep}");
                if let Some(mut c) = sub_contract(&node_fqn, props, topic_qos_of.get(&ep_ref)) {
                    c.sources = value_sources(&m.manifest, &format!("nodes.{name}.sub.{ep}"));
                    contracts.sub_endpoints.insert(ep_ref, c);
                }
            }
            for (ep, props) in &decl.cli {
                // rlm v0.1.69 (nano-ros RFC-0108 D8.3): how the client waits;
                // v0.2.5 (phase 95): for how long, and what it does then.
                let ep_ref = format!("{node_fqn}/{ep}");
                let route = index.call_reaction_routes.get(&ep_ref).copied();
                if let Some(mut c) = cli_contract(props, route) {
                    c.sources = value_sources(&m.manifest, &format!("nodes.{name}.cli.{ep}"));
                    contracts.cli_endpoints.insert(ep_ref, c);
                }
            }
            for (ep, props) in &decl.srv {
                if let Some(mut c) = srv_contract(props) {
                    c.sources = value_sources(&m.manifest, &format!("nodes.{name}.srv.{ep}"));
                    contracts
                        .srv_endpoints
                        .insert(format!("{node_fqn}/{ep}"), c);
                }
            }
        }
    }

    for p in &index.node_paths {
        let node_fqn = resolve_node_ref(&structure.nodes, &p.node_fqn);
        // Take the inputs from the EFFECTIVE trigger, not the legacy `input:`
        // field. A path written in Vocabulary v2 (`trigger: { input: [scan] }`)
        // leaves `input:` empty, and reading that field directly lowered such
        // a path into the model as if it were periodic — erasing the only
        // record of what causes its output. `effective_trigger` also covers
        // the legacy form, so this is a superset of the old behaviour.
        //
        // The trigger itself is lowered whole (phase 78 W1): a timer with its
        // rate, `once`, `spontaneous`, `unclassified`. Endpoint names inside
        // an `Input` trigger are qualified the way `input` is, so the two
        // agree on the wire.
        let effective = p.path.effective_trigger();
        let input = match &effective {
            ros_launch_manifest_types::EffectiveTrigger::Input(endpoints) => endpoints
                .iter()
                .map(|e| format!("{node_fqn}/{e}"))
                .collect(),
            _ => Vec::new(),
        };
        let trigger = match effective {
            ros_launch_manifest_types::EffectiveTrigger::Input(_) => {
                EffectiveTrigger::Input(input.clone())
            }
            other => convert_trigger(other),
        };
        let output = p
            .path
            .output
            .iter()
            .map(|e| format!("{node_fqn}/{e}"))
            .collect();
        let mut contract = path_contract(
            &p.path,
            input,
            output,
            &|e| format!("{node_fqn}/{e}"),
            Some(trigger),
        );
        // Phase 93: a supervised route deadline, lowered with the path id
        // its reaction hook receives (a key of this model).
        contract.supervise = super::supervision::lowered_route(index, &p.node_fqn, &p.path_name)
            .map(|(deadline, reaction, mechanism)| model::SuperviseContract {
                route_deadline_ms: deadline,
                reaction: reaction_key(&structure.nodes, reaction, &scope_key),
                mechanism: model_mechanism(mechanism),
            });
        // rlm v0.1.62: a supervised settle, lowered to the standstill
        // deadline the realizer arms where the safe state is commanded.
        if let Some(ss) = contract.safe_state.as_mut()
            && let Some((reaction, mechanism, obs, early)) =
                super::supervision::lowered_settle(index, &p.node_fqn, &p.path_name)
        {
            ss.supervise = Some(model::SettleSuperviseContract {
                response_ms: p.path.safe_state.as_ref().map_or(0.0, |d| d.response_ms()),
                observe_ms: obs.ms,
                observes: format!(
                    "{}/{}",
                    resolve_node_ref(&structure.nodes, &obs.node),
                    obs.endpoint
                ),
                reaction: reaction_key(&structure.nodes, reaction, &scope_key),
                mechanism: model_mechanism(mechanism),
                // rlm v0.3.25: what shows the safe state reached.
                reached: obs
                    .reached
                    .as_ref()
                    .map(|r| predicate_on(index, obs.topic.as_slice(), r)),
                // rlm v0.3.1: the response check, a second due over it.
                early: early.map(|e| model::EarlyCheckContract {
                    within_ms: e.within.as_millis_f64(),
                    decrease: e.decrease_si,
                }),
            });
        }
        // Phase 91 E10: a settle an extension derives is a plain number on
        // the path, the largest over the hazards whose reaction ends here
        // (it differs per hazard: an entry speed is the hazard's), with its
        // source. A hazard that fell back to the written duration counts
        // with that.
        if let Some(ss) = contract.safe_state.as_mut()
            && let Some(top) = index
                .budgets
                .iter()
                .filter(|b| {
                    b.settle_at
                        .as_ref()
                        .is_some_and(|(n, path)| *n == p.node_fqn && *path == p.path_name)
                })
                .filter(|b| b.settle_ms.is_some())
                .max_by(|a, b| a.settle_ms.partial_cmp(&b.settle_ms).expect("finite"))
            && index.budgets.iter().any(|b| {
                b.settle_derivation.is_some()
                    && b.settle_at
                        .as_ref()
                        .is_some_and(|(n, path)| *n == p.node_fqn && *path == p.path_name)
            })
        {
            ss.settle_ms = top.settle_ms;
            ss.settle_derived = top.settle_derivation.as_deref().map(|d| {
                let mut src = source_of(d);
                src.hazard = Some(top.hazard.clone());
                src
            });
        }
        if let Some(m) = index.manifests.get(&p.scope_id)
            && let Some(key) = m.manifest.nodes.keys().find(|k| {
                super::manifest_loader::resolve_node_fqn(index, p.scope_id, &m.ns, k) == p.node_fqn
            })
        {
            contract.sources =
                value_sources(&m.manifest, &format!("nodes.{key}.paths.{}", p.path_name));
        }
        contract.reads = p
            .path
            .reads
            .iter()
            .map(|e| format!("{node_fqn}/{e}"))
            .collect();
        // rlm K56: the reads that select rather than carry.
        contract.selector_reads = p
            .path
            .selects
            .keys()
            .map(|e| format!("{node_fqn}/{e}"))
            .collect();
        contracts
            .node_paths
            .insert(format!("{node_fqn}/{}", p.path_name), contract);
    }
    for p in &index.scope_paths {
        let mut c = path_contract(
            &p.path,
            p.input_topics.clone(),
            p.output_topics.clone(),
            &|t| t.to_string(),
            None,
        );
        if let Some(m) = index.manifests.get(&p.scope_id) {
            // `event_chains.` since rlm v0.3.20; a file still writing
            // `paths:` records its references under the key it wrote.
            c.sources = value_sources(&m.manifest, &format!("event_chains.{}", p.path_name));
            if c.sources.is_empty() {
                c.sources = value_sources(&m.manifest, &format!("paths.{}", p.path_name));
            }
        }
        contracts.event_chains.insert(
            scope_scoped_key(&scope_key(Some(p.scope_id)), &p.path_name),
            c,
        );
    }

    // Phase 74 — the contract's QoS reaches the running node. `rclcpp`
    // accepts `qos_overrides.<topic>.<entity>.<policy>` parameters for the
    // policies a node opted in to (`QosOverridingOptions`); the contract's
    // deadline, liveliness and lease are exactly those policies, so they are
    // written into the node's parameters HERE, on the model, where every
    // spawn path (plain node, composable) already honours them. "Derive
    // always, apply where accepted, report where it cannot be"
    // (`contract-axes.md` §4): the applying is this, the reporting is `up`
    // asking each node afterwards whether it declared them. A launch-file
    // parameter of the same name wins — the author wrote it on purpose.
    let mut derived_overrides = 0usize;
    {
        let topic_of: BTreeMap<&str, &str> = structure
            .topics
            .iter()
            .flat_map(|(t, w)| {
                w.publishers
                    .iter()
                    .chain(w.subscribers.iter())
                    .map(move |r| (r.as_str(), t.as_str()))
            })
            .collect();
        let mut planned: Vec<(String, String, model::ParamValue)> = Vec::new();
        let mut plan = |ep_ref: &str, entity: &str, qos: &model::Qos| {
            let Some(topic) = topic_of.get(ep_ref) else {
                return;
            };
            let Some((node, _)) = ep_ref.rsplit_once('/') else {
                return;
            };
            let key = |policy: &str| format!("qos_overrides.{topic}.{entity}.{policy}");
            if let Some(ms) = qos.deadline_ms {
                planned.push((
                    node.to_string(),
                    key("deadline"),
                    model::ParamValue::Int((ms * 1e6) as i64),
                ));
            }
            if let Some(ms) = qos.lease_duration_ms {
                planned.push((
                    node.to_string(),
                    key("liveliness_lease_duration"),
                    model::ParamValue::Int((ms * 1e6) as i64),
                ));
            }
            if let Some(l) = &qos.liveliness {
                planned.push((
                    node.to_string(),
                    key("liveliness"),
                    model::ParamValue::Str(l.clone()),
                ));
            }
        };
        for (ep_ref, c) in &contracts.pub_endpoints {
            if let Some(q) = &c.qos {
                plan(ep_ref, "publisher", q);
            }
        }
        for (ep_ref, c) in &contracts.sub_endpoints {
            if let Some(q) = &c.qos {
                plan(ep_ref, "subscription", q);
            }
        }
        for (node, key, value) in planned {
            if let Some(inst) = structure.nodes.get_mut(&node)
                && !inst.params.contains_key(&key)
            {
                // Both views: `params` is what readers index, `param_sources`
                // is the ORDERED list a spawn actually renders (phase 54) —
                // an entry in the map alone never reaches the node.
                inst.param_sources.push(model::ParamSource::Inline {
                    name: key.clone(),
                    value: value.clone(),
                });
                inst.params.insert(key, value);
                derived_overrides += 1;
            }
        }
    }
    if derived_overrides > 0 {
        diagnostics.push(format!(
            "{derived_overrides} QoS override parameter(s) derived from contract deadline/liveliness \
             declarations (applied where the node opted in via QosOverridingOptions)"
        ));
    }

    // Functions and modes (phase 75), keyed the way scope paths are.
    for f in &index.functions {
        contracts.functions.insert(
            scope_scoped_key(&scope_key(Some(f.scope_id)), &f.name),
            model::FunctionContract {
                members: f.group.members.clone(),
                all_of: f.group.all_of,
                when: f
                    .when
                    .as_ref()
                    .map(|p| predicate_on(index, &f.group.members, p)),
                m: f.m,
            },
        );
    }
    for m in &index.modes {
        let key = |n: &str| scope_scoped_key(&scope_key(Some(m.scope_id)), n);
        contracts.modes.insert(
            key(&m.name),
            model::ModeContract {
                description: m.decl.description.clone(),
                requires: m.decl.requires.iter().map(|r| key(r)).collect(),
                fallback: m.decl.fallback.iter().map(|r| key(r)).collect(),
                reaction: m.decl.reaction.as_ref().map(|r| key(r)),
                overrides: m
                    .decl
                    .overrides
                    .iter()
                    .map(|o| model::ModeOverrideContract {
                        target: o.target.clone(),
                        value: o.value.clone(),
                        resolved: resolved_override(
                            index,
                            &structure.nodes,
                            m.scope_id,
                            &o.target,
                            &key,
                        ),
                    })
                    .collect(),
                // rlm v0.1.46. The window's parameter is keyed by the node's
                // launch FQN, the same identity `node_params` uses, so a
                // consumer can look the value up without re-resolving.
                min_dwell: m.decl.min_dwell.as_ref().map(|w| model::DwellContract {
                    duration_ms: w.ms().unwrap_or_default(),
                    // rlm v0.3.18: a range's `max`, what the levels below
                    // are charged.
                    max_ms: m.decl.dwell_max.map(|d| d.as_millis_f64()),
                    param: w.param.as_ref().and_then(ParamBinding::as_ref).map(|p| {
                        let ns = index
                            .manifests
                            .get(&m.scope_id)
                            .map(|r| r.ns.as_str())
                            .unwrap_or("");
                        let fqn = super::manifest_loader::resolve_node_fqn(
                            index, m.scope_id, ns, &p.node,
                        );
                        format!("{fqn}.{}", p.name)
                    }),
                }),
                exit: m.decl.exit.as_ref().map(|e| model::ExitContract {
                    on: key(&e.holds),
                    to: key(&e.to),
                }),
                advance: m.decl.advance.as_ref().map(|a| model::AdvanceContract {
                    holds: key(&a.holds),
                }),
                requires_lost: m.decl.requires_lost.iter().map(|r| key(r)).collect(),
                within_ms: m.decl.within.ms(),
                commands: m
                    .commands
                    .iter()
                    .map(|(t, ps)| {
                        let on = std::slice::from_ref(t);
                        (
                            t.clone(),
                            ps.iter().map(|p| predicate_on(index, on, p)).collect(),
                        )
                    })
                    .collect(),
                sources: index
                    .manifests
                    .get(&m.scope_id)
                    .map(|r| value_sources(&r.manifest, &format!("modes.{}", m.name)))
                    .unwrap_or_default(),
            },
        );
    }

    // Independence (rlm v0.3.13): a function stays a function key, a node
    // is its FQN.
    for ind in &index.independence {
        let scope_functions: Vec<&str> = index
            .functions
            .iter()
            .filter(|f| f.scope_id == ind.scope_id)
            .map(|f| f.name.as_str())
            .collect();
        contracts.independence.push(model::IndependenceContract {
            of: ind
                .of
                .iter()
                .map(|n| {
                    if scope_functions.contains(&n.as_str()) {
                        scope_scoped_key(&scope_key(Some(ind.scope_id)), n)
                    } else {
                        n.clone()
                    }
                })
                .collect(),
            not_sharing: ind
                .not_sharing
                .iter()
                .map(|f| match f {
                    ros_launch_manifest_types::SharedFact::Process => model::SharedFact::Process,
                    ros_launch_manifest_types::SharedFact::Container => {
                        model::SharedFact::Container
                    }
                    ros_launch_manifest_types::SharedFact::Cpus => model::SharedFact::Cpus,
                })
                .collect(),
        });
    }

    // Hazards (phase 71): guards already resolved to topic FQNs by the
    // loader; the reaction is keyed the way `scope_paths` is.
    for h in &index.hazards {
        contracts.hazards.insert(
            scope_scoped_key(&scope_key(Some(h.scope_id)), &h.name),
            model::HazardContract {
                integrity: h.decl.integrity.clone(),
                monitors: h
                    .guards
                    .iter()
                    .map(|g| model::MonitorContract {
                        members: g.members.clone(),
                        all_of: g.all_of,
                    })
                    .collect(),
                on: h.decl.on.iter().map(|k| fault_kind(*k)).collect(),
                ftti_ms: h.decl.ftti.ms(),
                // A mode key when the hazard enters a mode, else a scope path
                // key: the model keeps one field (rlm `HazardContract`).
                reaction: h
                    .decl
                    .entry()
                    .map(|r| scope_scoped_key(&scope_key(Some(h.scope_id)), r)),
                when: h.decl.when.as_ref().map(|p| {
                    let on: Vec<String> = h.guards.iter().flat_map(|g| g.members.clone()).collect();
                    predicate_on(index, &on, p)
                }),
                ftti_derived: derived_source(h.decl.ftti.as_ref()),
                detection_ms: h.decl.detection.ms(),
                detection_derived: derived_source(h.decl.detection.as_ref()),
                sources: index
                    .manifests
                    .get(&h.scope_id)
                    .map(|r| value_sources(&r.manifest, &format!("hazards.{}", h.name)))
                    .unwrap_or_default(),
                // Phase 85 D4: the route the checker charged per rung, in
                // ladder order, so an image's route monitor judges the same
                // quantity. Skipped rungs (the fault removes them) and the
                // supervised-overrun rows are not rungs the hazard runs.
                degradation_levels: index
                    .budgets
                    .iter()
                    .filter(|b| b.scope_id == h.scope_id && b.hazard == h.name)
                    .filter_map(|b| {
                        let role = match b.role {
                            super::manifest_loader::LevelRole::Level => model::LevelRole::Level,
                            super::manifest_loader::LevelRole::Dwell => model::LevelRole::Dwell,
                            super::manifest_loader::LevelRole::Mrc => model::LevelRole::Mrc,
                            super::manifest_loader::LevelRole::Skipped
                            | super::manifest_loader::LevelRole::Overrun => return None,
                        };
                        Some(model::LevelRoute {
                            level: b.rung.clone(),
                            role,
                            route_ms: b.route_ms,
                            starts_at: b.route_from.clone(),
                            output: b.route_output.clone(),
                        })
                    })
                    .collect(),
                requirement: h
                    .decl
                    .requirement
                    .as_ref()
                    .map(|r| model::RequirementContract {
                        id: r.id.clone(),
                        source: r.source.clone(),
                    }),
            },
        );
    }

    // The exclusion relation, lowered so a second toolchain can read it.
    // PRESENCE is the declaration: an entry with an empty `exclusive` claims
    // every path may run concurrently, while no entry at all means they all
    // serialise. Those are opposite claims, so this must insert for a declared
    // -but-empty `concurrency:` and insert nothing for an absent one.
    for resolved in index.manifests.values() {
        for (node_name, node) in &resolved.manifest.nodes {
            let Some(decl) = &node.concurrency else {
                continue;
            };
            let node_fqn = super::manifest_loader::resolve_node_fqn(
                index,
                resolved.scope_id,
                &resolved.ns,
                node_name,
            );
            contracts.node_concurrency.insert(
                node_fqn,
                ros_launch_manifest_sched::ConcurrencyContract {
                    exclusive: decl.exclusive.clone(),
                },
            );
        }
    }

    // The EFFECTIVE criticality (design issue #52; phase 72's rule): the
    // hazards decide first, the authored label only where no hazard reaches
    // the node. `NodeInstance.criticality` keeps the raw label for
    // dashboards; this map is what a mapper ranks by, in the sched crate's
    // own `Criticality` so both toolchains read one spelling. A node with a
    // derived entry that buckets to nothing (the scale's no-requirement
    // level) has no criticality fact, label or not -- and rlm's `derive`
    // crate, the one derivation both consumers call since phase 78, takes
    // this map first and the label only where it has no entry.
    for resolved in index.manifests.values() {
        for (node_name, node) in &resolved.manifest.nodes {
            let Some(label) = node.criticality.as_deref() else {
                continue;
            };
            let Some(c) = super::sched_derive::parse_criticality_label(label) else {
                continue;
            };
            let node_fqn = super::manifest_loader::resolve_node_fqn(
                index,
                resolved.scope_id,
                &resolved.ns,
                node_name,
            );
            contracts.node_criticality.insert(node_fqn, c);
        }
    }
    // play_launch phase 97: the links, by name, with their source and
    // monitor, for the realizer (P5) and `--explain`. A subscriber's
    // `link` names one; its number is on the subscriber already.
    for resolved in index.manifests.values() {
        for (name, l) in &resolved.manifest.links {
            contracts.links.entry(name.clone()).or_insert_with(|| {
                let mut c = link_contract(l);
                c.measured_max_ms = index.measured.as_ref().and_then(|m| m.link_max_ms(name));
                // ε on the target the model is resolved for (rlm #108,
                // play_launch #99): `measured.<target>.clock_offset.<link>`.
                c.clock_offset_ms = index
                    .measured
                    .as_ref()
                    .zip(index.measured_target.as_ref())
                    .and_then(|(m, t)| m.targets.get(t)?.clock_offset_ms(name));
                c
            });
        }
    }
    for (node_fqn, d) in &index.derived_criticality {
        match d.bucket() {
            Some(c) => {
                contracts.node_criticality.insert(node_fqn.clone(), c);
            }
            None => {
                contracts.node_criticality.remove(node_fqn);
            }
        }
    }
    // The severity scale those entries were derived on. The loader reads
    // each hazard's scale from its own manifest (a used profile's, else
    // ISO 26262's); the model has one field, so the first declared
    // scale in scope order is carried, and an empty one means every
    // manifest used the ISO 26262 default.
    let mut scoped: Vec<usize> = index.manifests.keys().copied().collect();
    scoped.sort_unstable();
    if let Some(scale) = scoped
        .iter()
        .map(|&scope| super::extensions::integrity_scale(index, scope))
        .find(|s| !s.default)
    {
        contracts.integrity_levels = scale.levels;
    }

    // The declared parameters (nano-ros phase 446), keyed by node FQN the way
    // `node_concurrency` is. Presence is the declaration again: a node with no
    // `params:` gets no entry, and `param_check` leaves its launch values
    // alone -- today's behaviour. `params: {}` (phase 446 F1) is a statement
    // that the node declares none, so it gets an EMPTY entry: a consumer
    // sizing a store from every node's declarations can tell it from a node
    // that stated nothing, and every launch value for it is undeclared.
    for resolved in index.manifests.values() {
        for (node_name, node) in &resolved.manifest.nodes {
            let Some(params) = &node.params else {
                continue;
            };
            let node_fqn = super::manifest_loader::resolve_node_fqn(
                index,
                resolved.scope_id,
                &resolved.ns,
                node_name,
            );
            contracts
                .node_params
                .entry(node_fqn)
                .or_default()
                .extend(params.iter().map(|(name, d)| {
                    (
                        name.clone(),
                        model::ParamContract {
                            ty: param_type(d.ty),
                        },
                    )
                }));
        }
    }

    // --- execution ---------------------------------------------------------
    let mut execution = model::Execution::default();
    if let Some(s) = sched {
        execution.tasks = synthesize_tasks(s.derived);
        for t in &s.derived.plan.tasks {
            if t.name == DEFAULT_TASK {
                continue;
            }
            for m in &t.members {
                execution.bindings.insert(m.clone(), t.name.clone());
            }
        }
        diagnostics.extend(s.derived.warnings.iter().cloned());

        // Phase 45.10 — the resolved sched PLAN is NOT embedded in the model
        // (`model.execution.sched` was removed, rlm f090400: the model is
        // INPUT only; each consumer derives its own realization). The mapper's
        // output IS already reflected in `tasks`/`bindings` above (the applied
        // Linux schedule reads those). Chain structure + provenance that
        // `--explain` and the composable co-location warning used to read back
        // from `execution.sched` are re-derived at the point of use from the
        // in-memory `DerivedSchedPlan`/`LaunchDump` (check, launch, replay).
    }
    // --- embedded checker warnings -----------------------------------------
    // Phase 85 D8: a finding a contract acknowledges stays in the artifact,
    // with its reason, but not as a warning -- `acknowledged` where the
    // severity was, so a reader that keeps the warnings (`] warning:`) sees
    // it as `check` prints it, counted apart. It keeps the place the rule
    // emitted it in, so acknowledging a finding changes one line of the
    // model, not two.
    let interleave = |kept: &[ros_launch_manifest_check::Diagnostic],
                      scope_id: Option<usize>,
                      line: &dyn Fn(&ros_launch_manifest_check::Diagnostic) -> String,
                      diagnostics: &mut Vec<String>| {
        let mut acks: Vec<&crate::ros::acknowledge::Acknowledged> = index
            .acknowledged
            .iter()
            .filter(|a| a.scope_id == scope_id)
            .collect();
        acks.sort_by_key(|a| a.position);
        let mut acks = acks.into_iter().peekable();
        let mut kept = kept.iter();
        let mut position = 0;
        loop {
            if let Some(a) = acks.next_if(|a| a.position <= position) {
                diagnostics.push(acknowledged_line(index, a));
            } else if let Some(d) = kept.next() {
                if !matches!(d.severity, ros_launch_manifest_check::Severity::Error) {
                    diagnostics.push(line(d));
                }
            } else if let Some(a) = acks.next() {
                diagnostics.push(acknowledged_line(index, a));
            } else {
                break;
            }
            position += 1;
        }
    };
    let mut scopes: Vec<_> = index.manifests.values().collect();
    scopes.sort_by_key(|m| m.scope_id);
    for m in scopes {
        interleave(
            &m.diagnostics,
            Some(m.scope_id),
            &|d| format!("{}: {d}", m.file),
            &mut diagnostics,
        );
    }
    interleave(
        &index.merge_diagnostics,
        None,
        &|d| d.to_string(),
        &mut diagnostics,
    );

    // A `<timer>` says nothing here any more. Every delay — node, container
    // and composable alike — reaches the model as
    // `NodeInstance::start_delay_secs` and is honoured by `play_launch up`:
    // a node or a container waits before it is spawned, and a composable,
    // which has no spawn of its own, has its LoadNode request held back by
    // the container actor until the same deadline. The diagnostic that used
    // to name every delayed composable was true for exactly as long as that
    // last case was missing.
    let inputs = hash_inputs(input_paths, input_base, &mut diagnostics);

    model::SystemModel {
        meta: model::Meta {
            version: model::SCHEMA_VERSION,
            middleware_env: super::middleware_env::record(&structure, |v| std::env::var(v).ok()),
            args,
            inputs,
            resolver: Some({
                // Identify the tool that actually produced this model — the
                // field exists precisely so a consumer can tell what built
                // the artifact. That is the BINARY the user ran, announced by
                // its `main` (see `crate::producer`), not this library
                // crate's own `CARGO_PKG_*`: reading the latter stamped
                // the library's own name and version into models written by
                // `play_launch 0.9.0`, naming a developer binary the user was
                // never shipped.
                let (tool, version) = crate::producer::get();
                model::ResolverInfo { tool, version }
            }),
            diagnostics,
            // Register K20: whose `measured:` facts are folded in.
            target: index.measured_target.clone(),
            discovery_allowance_ms: index.discovery_allowance_ms,
        },
        structure,
        contracts,
        execution,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A contract's absolute node key is already an FQN: joining it to the
    /// scope's namespace gave `//k36_gate`, which no view ref matched, so
    /// that endpoint's bounds and counts reached no monitor.
    #[test]
    fn an_absolute_node_name_is_its_own_fqn() {
        assert_eq!(fqn("/", "/k36_gate"), "/k36_gate");
        assert_eq!(fqn("/ns", "/k36_gate"), "/k36_gate");
        assert_eq!(fqn("/", "gate"), "/gate");
        assert_eq!(fqn("/ns/", "gate"), "/ns/gate");
        assert_eq!(fqn("ns", "gate"), "/ns/gate");
    }
    use crate::ros::manifest_loader::{ContractChannel, ResolvedManifest, ResolvedNodePath};
    use ros_launch_manifest_sched::Criticality;
    use ros_launch_manifest_types::{Manifest, duration::Duration};

    /// Phase 95 (rlm v0.2.5): a client's wait and fallbacks reach the model,
    /// with its request leg taken from the link it names (v0.3.24);
    /// a server's `idempotent` and `stale_after` too; and a client stating
    /// nothing still has no entry.
    #[test]
    fn a_clients_wait_and_a_servers_idempotence_reach_the_model() {
        let m = ros_launch_manifest_types::parse_manifest_str(
            "nodes:\n  n:\n    cli:\n\
             \x20     a: { call: blocking, timeout: 10ms, on_timeout: { retry: { attempts: 3, \
             backoff: 5ms }, then: { reaction: stop } }, on_rejected: { reaction: stop } }\n\
             \x20     b: {}\n\
             \x20     c: { link: leg }\n\
             \x20 s:\n    srv:\n      op: { idempotent: true, stale_after: 50ms }\n\
             links:\n  leg: { max_transport: 2ms }\n",
        )
        .unwrap();
        let cli = &m.nodes["n"].cli;
        let a = cli_contract(&cli["a"], None).unwrap();
        assert_eq!(a.call, Some(model::CallMode::Blocking));
        assert_eq!(a.timeout_ms, Some(10.0));
        assert_eq!(
            a.on_timeout,
            Some(model::OnTimeoutContract {
                reaction: Some("stop".into()),
                attempts: Some(3),
                backoff_ms: Some(5.0),
                route_ms: None,
            })
        );
        assert_eq!(a.on_rejected.as_deref(), Some("stop"));
        assert_eq!(a.max_transport_ms, None, "no link, no leg");
        assert_eq!(cli_contract(&cli["b"], None), None);
        assert_eq!(
            cli_contract(&cli["c"], None).unwrap().max_transport_ms,
            Some(2.0),
            "the link's leg"
        );
        let s = srv_contract(&m.nodes["s"].srv["op"]).unwrap();
        assert_eq!((s.idempotent, s.stale_after_ms), (Some(true), Some(50.0)));
        assert_eq!(
            model_field("on_timeout.retry.backoff"),
            "on_timeout.backoff_ms"
        );
        assert_eq!(model_field("timeout"), "timeout_ms");
    }

    /// rlm v0.1.64 (nano-ros RFC-0074) -- a subscriber's `ingress` reaches the
    /// model, and on its own is enough to give the endpoint a contract entry:
    /// before the empty-check named it, a subscriber stating only `ingress`
    /// would have been dropped from the model whole.
    #[test]
    fn a_subscribers_ingress_reaches_the_model() {
        let props = EndpointProps {
            arrival_curve: Some(ros_launch_manifest_types::ArrivalCurveDecl {
                rate_hz: 200.0,
                burst: 4,
            }),
            ..Default::default()
        };
        let c =
            sub_contract("/control/handler", &props, None).expect("an ingress alone is a contract");
        assert_eq!(
            c.arrival_curve,
            Some(model::ArrivalCurve {
                rate_hz: 200.0,
                burst: 4
            })
        );
        assert_eq!(
            sub_contract("/control/handler", &EndpointProps::default(), None),
            None
        );
    }

    /// rlm v0.1.68 (nano-ros RFC-0108 D1) -- an input's release bound
    /// reaches the model on a subscriber and on a service server, each alone
    /// enough to make a contract, in milliseconds.
    #[test]
    fn an_inputs_release_bound_reaches_the_model() {
        use ros_launch_manifest_types::{SrvEndpointProps, duration::Duration};
        let ms = |v: i64| Some(Duration::from_nanos(v * 1_000_000));
        let props = EndpointProps {
            min_interarrival: ms(50),
            ..Default::default()
        };
        let c = sub_contract("/n", &props, None).expect("a min_interarrival alone is a contract");
        assert_eq!(c.min_interarrival_ms, Some(50.0));
        assert_eq!((c.budget_ms, c.budget_period_ms), (None, None));
        let props = EndpointProps {
            budget: ms(2),
            budget_period: ms(100),
            ..Default::default()
        };
        let c = sub_contract("/n", &props, None).expect("a budget alone is a contract");
        assert_eq!((c.budget_ms, c.budget_period_ms), (Some(2.0), Some(100.0)));
        let srv = SrvEndpointProps {
            min_interarrival: ms(100),
            ..Default::default()
        };
        let c = srv_contract(&srv).expect("a server's min_interarrival is a contract");
        assert_eq!(c.min_interarrival_ms, Some(100.0));
        assert_eq!(c.max_response_ms, None);
        assert_eq!(srv_contract(&SrvEndpointProps::default()), None);
    }

    /// rlm v0.1.69 (nano-ros RFC-0108 D8.3) -- a client's `call:` reaches
    /// the model: a service client's in `cli_endpoints`, an action's for
    /// each client it lists in `action_cli_endpoints`. A client that states
    /// none gets no entry ("not stated" is not `async`).
    #[test]
    fn a_clients_call_mode_reaches_the_model() {
        let dump: LaunchDump = serde_json::from_value(serde_json::json!({
            "node": [
                {"executable": "a", "package": "p", "name": "asker",
                 "namespace": "/s", "params_files": [], "cmd": [], "scope": 0}
            ],
            "container": [], "load_node": [], "lifecycle_node": [],
            "file_data": {}, "variables": {},
            "scopes": [{"id": 0, "ns": "/s", "parent": null}]
        }))
        .expect("hand-built dump");
        let manifest = ros_launch_manifest_types::parse_manifest_str(
            "nodes:\n  asker:\n    cli:\n      ask: { call: blocking }\n      \
             poll: { call: async }\n      plain: {}\n",
        )
        .expect("contract parses");
        let mut index = ManifestIndex::default();
        index.manifests.insert(
            0,
            crate::ros::manifest_loader::ResolvedManifest {
                scope_id: 0,
                pkg: None,
                file: "x.launch.xml".to_string(),
                ns: "/s".to_string(),
                channel: crate::ros::manifest_loader::ContractChannel::Provider,
                contract_path: PathBuf::from("x.contract.yaml"),
                manifest,
                source: String::new(),
                diagnostics: vec![],
            },
        );
        index.actions.insert(
            "/s/go".to_string(),
            crate::ros::manifest_loader::ResolvedService {
                fqn: "/s/go".to_string(),
                srv_type: "x/action/Go".to_string(),
                servers: vec![],
                clients: vec!["/s/asker/go".to_string()],
                scope_ids: vec![0],
                client_calls: BTreeMap::from([(
                    "/s/asker/go".to_string(),
                    ros_launch_manifest_types::CallMode::Async,
                )]),
            },
        );
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);
        let c = &model.contracts;
        assert_eq!(
            c.cli_endpoints.keys().collect::<Vec<_>>(),
            ["/s/asker/ask", "/s/asker/poll"]
        );
        assert_eq!(
            c.cli_endpoints["/s/asker/ask"].call,
            Some(model::CallMode::Blocking)
        );
        assert_eq!(
            c.cli_endpoints["/s/asker/poll"].call,
            Some(model::CallMode::Async)
        );
        assert_eq!(
            c.action_cli_endpoints["/s/asker/go"].call,
            Some(model::CallMode::Async)
        );
    }

    /// nano-ros phase 446 W2 -- a contract's `params:` reaches the model per
    /// node FQN, next to the node's other contract facts, and a node whose
    /// contract has none gets no entry.
    #[test]
    fn declared_params_reach_the_model_per_node() {
        let dump: LaunchDump = serde_json::from_value(serde_json::json!({
            "node": [
                {"executable": "mrm_handler_node", "package": "autoware_mrm_handler",
                 "name": "mrm_handler", "namespace": "/system", "params_files": [],
                 "cmd": [], "scope": 0},
                {"executable": "talker", "package": "demo_nodes_cpp", "name": "talker",
                 "namespace": "/system", "params_files": [], "cmd": [], "scope": 0}
            ],
            "container": [], "load_node": [], "lifecycle_node": [],
            "file_data": {}, "variables": {},
            "scopes": [{"id": 0, "ns": "/system", "parent": null}]
        }))
        .expect("hand-built dump");
        let manifest = ros_launch_manifest_types::parse_manifest_str(
            "nodes:\n  mrm_handler:\n    params:\n      update_rate: { type: integer }\n      \
             turning_hazard_on.emergency: { type: bool }\n      \
             timeout_operation_mode_availability: { type: double }\n  \
             talker:\n    pub: [chatter]\n",
        )
        .expect("contract parses");
        let mut index = ManifestIndex::default();
        index.manifests.insert(
            0,
            crate::ros::manifest_loader::ResolvedManifest {
                scope_id: 0,
                pkg: None,
                file: "island.launch.xml".to_string(),
                ns: "/system".to_string(),
                channel: crate::ros::manifest_loader::ContractChannel::Provider,
                contract_path: PathBuf::from("island.contract.yaml"),
                manifest,
                source: String::new(),
                diagnostics: vec![],
            },
        );
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let p = &model.contracts.node_params;
        assert_eq!(p.keys().collect::<Vec<_>>(), ["/system/mrm_handler"]);
        let mrm = &p["/system/mrm_handler"];
        assert_eq!(mrm["update_rate"].ty, model::ParamType::Integer);
        assert_eq!(
            mrm["turning_hazard_on.emergency"].ty,
            model::ParamType::Bool
        );
        assert_eq!(
            mrm["timeout_operation_mode_availability"].ty,
            model::ParamType::Double
        );
        assert_eq!(
            crate::ros::param_check::check_declared_params(&model),
            Default::default()
        );

        let yaml = model.to_yaml_string().expect("serializes");
        assert!(yaml.contains("node_params:"), "{yaml}");
        println!("{yaml}");
    }

    /// nano-ros phase 446 F1 -- `params: {}` says the node declares no
    /// parameters, and that reaches the model as an EMPTY entry, distinct
    /// from a node with no `params:` (no entry). Every launch value for the
    /// empty one is then undeclared.
    #[test]
    fn an_empty_params_reaches_the_model_as_an_empty_entry() {
        let dump: LaunchDump = serde_json::from_value(serde_json::json!({
            "node": [
                {"executable": "mrm_handler_node", "package": "autoware_mrm_handler",
                 "name": "mrm_handler", "namespace": "/system", "params_files": [],
                 "cmd": [], "scope": 0},
                {"executable": "stop_node", "package": "autoware_stop", "name": "stop",
                 "namespace": "/system", "params_files": [], "cmd": [], "scope": 0,
                 "params": [["update_rate", "10"]]},
                {"executable": "talker", "package": "demo_nodes_cpp", "name": "talker",
                 "namespace": "/system", "params_files": [], "cmd": [], "scope": 0}
            ],
            "container": [], "load_node": [], "lifecycle_node": [],
            "file_data": {}, "variables": {},
            "scopes": [{"id": 0, "ns": "/system", "parent": null}]
        }))
        .expect("hand-built dump");
        let manifest = ros_launch_manifest_types::parse_manifest_str(
            "nodes:\n  mrm_handler:\n    params:\n      update_rate: { type: integer }\n  \
             stop:\n    params: {}\n  \
             talker:\n    pub: [chatter]\n",
        )
        .expect("contract parses");
        let mut index = ManifestIndex::default();
        index.manifests.insert(
            0,
            crate::ros::manifest_loader::ResolvedManifest {
                scope_id: 0,
                pkg: None,
                file: "island.launch.xml".to_string(),
                ns: "/system".to_string(),
                channel: crate::ros::manifest_loader::ContractChannel::Provider,
                contract_path: PathBuf::from("island.contract.yaml"),
                manifest,
                source: String::new(),
                diagnostics: vec![],
            },
        );
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let p = &model.contracts.node_params;
        assert_eq!(
            p.keys().collect::<Vec<_>>(),
            ["/system/mrm_handler", "/system/stop"]
        );
        assert_eq!(p.get("/system/stop"), Some(&BTreeMap::new()));
        assert!(!p.contains_key("/system/talker"));

        let yaml = model.to_yaml_string().expect("serializes");
        assert!(yaml.contains("/system/stop: {}"), "{yaml}");
        let back = model::SystemModel::from_yaml_str(&yaml).expect("parses back");
        assert_eq!(back.contracts.node_params, *p);

        // The inline `<param>` on the node that declares none is refused.
        let f = crate::ros::param_check::check_declared_params(&model);
        assert!(f.warnings.is_empty(), "{f:?}");
        assert_eq!(f.errors.len(), 1, "{f:?}");
        assert!(
            f.errors[0].contains("node `/system/stop`")
                && f.errors[0].contains("parameter `update_rate`")
                && f.errors[0].contains("declares no parameters"),
            "{f:?}"
        );
    }

    /// Phase 77 — an endpoint ref must reach a node the model actually has.
    ///
    /// The remap-derived graph names an un-named node by the un-numbered FQN
    /// the launch dump carries, while `structure.nodes` keys it from the
    /// executable plus an ordinal (issue #0017). Before this, `structure
    /// .topics` named nodes absent from `structure.nodes` -- on Autoware,
    /// every endpoint of every un-named node, 26 of them.
    #[test]
    fn an_endpoint_ref_resolves_onto_an_ordinal_suffixed_node_key() {
        let mut nodes: IndexMap<String, model::NodeInstance> = IndexMap::new();
        nodes.insert("/sim/simulator_node-1".to_string(), Default::default());
        nodes.insert("/control/gate".to_string(), Default::default());

        // The un-numbered ref reaches the numbered key.
        assert_eq!(
            resolve_endpoint_ref(&nodes, "/sim/simulator_node/input_cmd"),
            "/sim/simulator_node-1/input_cmd"
        );
        // An exact key is untouched, and so is a plain named node.
        assert_eq!(
            resolve_endpoint_ref(&nodes, "/sim/simulator_node-1/input_cmd"),
            "/sim/simulator_node-1/input_cmd"
        );
        assert_eq!(
            resolve_endpoint_ref(&nodes, "/control/gate/output_cmd"),
            "/control/gate/output_cmd"
        );

        // Two ordinals of the same stem do not identify one node, so the ref
        // is left alone rather than attached to whichever came first.
        nodes.insert("/sim/simulator_node-2".to_string(), Default::default());
        assert_eq!(
            resolve_endpoint_ref(&nodes, "/sim/simulator_node/input_cmd"),
            "/sim/simulator_node/input_cmd"
        );

        // The suffix must be an ordinal, not any trailing text: a genuinely
        // different node whose name merely starts with the ref is not it.
        let mut other: IndexMap<String, model::NodeInstance> = IndexMap::new();
        other.insert("/sim/simulator_node_backup".to_string(), Default::default());
        assert_eq!(
            resolve_endpoint_ref(&other, "/sim/simulator_node/input_cmd"),
            "/sim/simulator_node/input_cmd"
        );
    }

    /// Issue 0018 — the same dump must produce the same keys, every time.
    ///
    /// This is the property everything else rests on, and it is structural
    /// rather than lucky: `dump.node`/`container`/`load_node` are `Vec`s in
    /// parser order and `structure.nodes` is an order-preserving `IndexMap`,
    /// so nothing in the insertion path iterates a `HashMap` — whose iteration
    /// order Rust randomises per process, which would make every ordinal
    /// unstable run to run. This test fails if someone reintroduces one, or
    /// adds a parallel pass over the records.
    #[test]
    fn the_same_dump_always_produces_the_same_keys() {
        let dump = dump_with_unnamed_duplicates(false);
        let first: Vec<String> = build_system_model(
            &dump,
            &ManifestIndex::default(),
            None,
            BTreeMap::new(),
            &BTreeSet::new(),
            None,
        )
        .structure
        .nodes
        .keys()
        .cloned()
        .collect();

        for round in 0..8 {
            let again: Vec<String> = build_system_model(
                &dump,
                &ManifestIndex::default(),
                None,
                BTreeMap::new(),
                &BTreeSet::new(),
                None,
            )
            .structure
            .nodes
            .keys()
            .cloned()
            .collect();
            assert_eq!(again, first, "keys differed on round {round}");
        }
    }

    /// The limit of the scheme, asserted so it is a known property rather than
    /// a surprise: inserting a duplicate of the SAME key does renumber the
    /// ones after it. No positional ordinal can avoid that; the fix available
    /// to an author is `name=`.
    #[test]
    fn inserting_a_same_key_duplicate_does_shift_later_ordinals() {
        let base = build_system_model(
            &dump_with_unnamed_duplicates(false),
            &ManifestIndex::default(),
            None,
            BTreeMap::new(),
            &BTreeSet::new(),
            None,
        );

        // Prepend a fourth talker in the same namespace.
        let mut dump = dump_with_unnamed_duplicates(false);
        let extra = dump.node[0].clone();
        dump.node.insert(0, extra);
        let shifted = build_system_model(
            &dump,
            &ManifestIndex::default(),
            None,
            BTreeMap::new(),
            &BTreeSet::new(),
            None,
        );

        assert_eq!(
            base.structure.nodes.len() + 1,
            shifted.structure.nodes.len()
        );
        assert!(shifted.structure.nodes.contains_key("/probe/talker-4"));
        // The named node and other executables are untouched either way.
        assert!(
            shifted
                .structure
                .nodes
                .contains_key("/probe/explicitly_named")
        );
        assert!(shifted.structure.nodes.contains_key("/probe/listener-1"));
    }

    /// Issue 0018 — un-named duplicates get `-N`, and the ordinal counts
    /// collisions of the key rather than position in the launch tree.
    ///
    /// Three `talker`s and two `listener`s in one namespace, with a named node
    /// interleaved so the interleaving cannot be what drives the numbering.
    fn dump_with_unnamed_duplicates(lead: bool) -> LaunchDump {
        let mut nodes = Vec::new();
        if lead {
            // An unrelated node inserted BEFORE the duplicates. Under a
            // global positional index this shifts everything after it.
            nodes.push(serde_json::json!({
                "executable": "add_two_ints_server", "package": "demo_nodes_cpp",
                "namespace": "/probe", "params_files": [], "cmd": [],
                "exec_name": "add_two_ints_server"
            }));
        }
        for (exec, name) in [
            ("talker", None),
            ("talker", None),
            ("listener", Some("explicitly_named")),
            ("talker", None),
            ("listener", None),
        ] {
            let mut n = serde_json::json!({
                "executable": exec, "package": "demo_nodes_cpp",
                "namespace": "/probe", "params_files": [], "cmd": [],
                "exec_name": exec
            });
            if let Some(nm) = name {
                n["name"] = serde_json::json!(nm);
            }
            nodes.push(n);
        }
        serde_json::from_value(serde_json::json!({
            "node": nodes, "container": [], "load_node": [], "lifecycle_node": [],
            "file_data": {}, "variables": {}, "scopes": []
        }))
        .expect("hand-built dump")
    }

    #[test]
    fn unnamed_duplicates_get_hyphen_ordinals() {
        let model = build_system_model(
            &dump_with_unnamed_duplicates(false),
            &ManifestIndex::default(),
            None,
            BTreeMap::new(),
            &BTreeSet::new(),
            None,
        );
        let keys: Vec<&str> = model.structure.nodes.keys().map(String::as_str).collect();
        assert_eq!(
            keys,
            vec![
                "/probe/talker-1",
                "/probe/talker-2",
                "/probe/explicitly_named",
                "/probe/talker-3",
                "/probe/listener-1",
            ],
            // Key ORDER is launch-traversal order (`structure.nodes` is an
            // IndexMap for exactly this), so the named node sits where the
            // file puts it — third — between `talker-2` and `talker-3`. The
            // ordinal counts collisions, not position, which is why the
            // interleaved named node does not consume a number.
            "un-named nodes are numbered from -1; a named node keeps its bare key"
        );
    }

    #[test]
    fn an_earlier_insertion_does_not_renumber_later_nodes() {
        // The property that decided the scheme (issue 0018). The Python parser
        // keys these by `launch`'s global process label, so the same edit
        // renumbers every un-named node downstream; here only the new node
        // appears and every prior identity survives.
        let before = build_system_model(
            &dump_with_unnamed_duplicates(false),
            &ManifestIndex::default(),
            None,
            BTreeMap::new(),
            &BTreeSet::new(),
            None,
        );
        let after = build_system_model(
            &dump_with_unnamed_duplicates(true),
            &ManifestIndex::default(),
            None,
            BTreeMap::new(),
            &BTreeSet::new(),
            None,
        );

        let before_keys: Vec<String> = before.structure.nodes.keys().cloned().collect();
        let kept = before_keys
            .iter()
            .filter(|k| after.structure.nodes.contains_key(*k))
            .count();
        assert_eq!(
            kept,
            before_keys.len(),
            "every identity must survive an unrelated insertion; kept {kept}/{} \nbefore: {before_keys:?}\nafter:  {:?}",
            before_keys.len(),
            after.structure.nodes.keys().collect::<Vec<_>>()
        );
        assert!(
            after
                .structure
                .nodes
                .contains_key("/probe/add_two_ints_server-1")
        );
    }

    /// `-` discriminates safely for the same reason `#` did: neither is a legal
    /// ROS node name character, so a synthetic `talker-2` cannot be confused
    /// with a node the launch file explicitly named `talker-2`.
    #[test]
    fn an_explicit_name_cannot_collide_with_a_synthetic_ordinal() {
        // Not expressible as a real launch file — `rclpy.validate_node_name`
        // rejects `talker-2` — but a hand-built dump can still assert that the
        // builder keeps both rather than overwriting either.
        let dump: LaunchDump = serde_json::from_value(serde_json::json!({
            "node": [
                {"executable": "talker", "package": "demo_nodes_cpp", "namespace": "/probe",
                 "params_files": [], "cmd": [], "exec_name": "talker"},
                {"executable": "talker", "package": "demo_nodes_cpp", "namespace": "/probe",
                 "params_files": [], "cmd": [], "exec_name": "talker"},
                {"executable": "other", "package": "demo_nodes_cpp", "name": "talker-2",
                 "namespace": "/probe", "params_files": [], "cmd": [], "exec_name": "other"}
            ],
            "container": [], "load_node": [], "lifecycle_node": [],
            "file_data": {}, "variables": {}, "scopes": []
        }))
        .expect("hand-built dump");
        let model = build_system_model(
            &dump,
            &ManifestIndex::default(),
            None,
            BTreeMap::new(),
            &BTreeSet::new(),
            None,
        );
        assert_eq!(model.structure.nodes.len(), 3, "no instance may be dropped");
    }

    /// play_launch phase 86 — the launch file's lifecycle facts reach the
    /// model per node. `autostart` resolved true is `Active`; false and
    /// absent are both no autostart (never `Configure`); a plain node carries
    /// neither the marker nor an autostart.
    #[test]
    fn launch_lifecycle_and_autostart_reach_the_model() {
        let node = |name: &str, extra: serde_json::Value| {
            let mut n = serde_json::json!({
                "executable": "lc", "package": "pkg", "name": name,
                "namespace": "/", "params_files": [], "cmd": []
            });
            n.as_object_mut()
                .unwrap()
                .extend(extra.as_object().unwrap().clone());
            n
        };
        let dump: LaunchDump = serde_json::from_value(serde_json::json!({
            "node": [
                node("active", serde_json::json!({"lifecycle": true, "lifecycle_autostart": true})),
                node("off", serde_json::json!({"lifecycle": true, "lifecycle_autostart": false})),
                node("unsaid", serde_json::json!({"lifecycle": true})),
                node("plain", serde_json::json!({})),
            ],
            "container": [], "load_node": [], "lifecycle_node": [], "file_data": {},
            "scopes": [{"id": 0, "ns": "/", "parent": null}]
        }))
        .expect("valid LaunchDump");
        let model = build_system_model(
            &dump,
            &ManifestIndex::default(),
            None,
            BTreeMap::new(),
            &BTreeSet::new(),
            None,
        );
        let n = |fqn: &str| &model.structure.nodes[fqn];
        assert!(n("/active").lifecycle);
        assert_eq!(
            n("/active").lifecycle_autostart,
            Some(model::Autostart::Active)
        );
        for fqn in ["/off", "/unsaid"] {
            assert!(n(fqn).lifecycle, "{fqn}");
            assert_eq!(n(fqn).lifecycle_autostart, None, "{fqn}");
        }
        assert!(!n("/plain").lifecycle);
        assert_eq!(n("/plain").lifecycle_autostart, None);
    }

    /// Phase 46.2 — a node, a container, and a composable node each carrying
    /// remaps/env, plus respawn/ros_args on the process-having records
    /// (node, container). `resolve`'s golden/integration coverage
    /// (`tests/tests/resolve_multihost.rs`-style) exercises the full CLI
    /// pipeline; this unit test isolates `build_system_model`'s mapping
    /// logic against a hand-built `LaunchDump`, matching the
    /// `sched_loader::tests` convention (`serde_json::json!` avoids
    /// enumerating every field of these large records by hand).
    fn dump_with_launch_fields() -> LaunchDump {
        let json = serde_json::json!({
            "node": [{
                "executable": "detector_node",
                "package": "lidar_centerpoint",
                "name": "detector",
                "namespace": "/perception",
                "params_files": [],
                "cmd": [],
                "remaps": [["/points", "/sensing/lidar/points"]],
                "ros_args": ["--log-level", "detector_node:=debug"],
                "respawn": true,
                "respawn_delay": 2.5,
                "on_exit_shutdown": true,
                "env": [["CUDA_VISIBLE_DEVICES", "0"]],
                "env_unset": ["DISPLAY"],
                "launch_prefix": "nice -n 5",
                "cwd": "/srv/bags",
                "output": "screen",
                "shutdown_on_exit_codes": { "only": [2] }
            }],
            "container": [{
                "executable": "component_container",
                "package": "rclcpp_components",
                "name": "pipeline_container",
                "namespace": "/perception",
                "params_files": [],
                "cmd": [],
                "remaps": [["/tf", "/perception/tf"]],
                "ros_args": ["--log-level", "container:=info"],
                "respawn": false,
                "env": [["OMP_NUM_THREADS", "4"]],
                "env_unset": ["DISPLAY", "LD_PRELOAD"],
                "launch_prefix": "env -u DISPLAY",
                "sigterm_timeout": 90.0,
                "sigkill_timeout": 20.0,
                "shutdown_on_exit_codes": { "only": [2] }
            }],
            "load_node": [{
                "package": "tracker_pkg",
                "plugin": "tracker::TrackerNode",
                "target_container_name": "/perception/pipeline_container",
                "node_name": "tracker",
                "namespace": "/perception",
                "remaps": [["/input", "/perception/objects"]]
            }],
            "lifecycle_node": [],
            "file_data": {},
            "scopes": [
                {"id": 0, "ns": "/", "parent": null}
            ]
        });
        serde_json::from_value(json).expect("valid LaunchDump")
    }

    /// Phase 58 W2. A path written in Vocabulary v2 puts its cause in
    /// `trigger: { input: [...] }` and leaves the legacy `input:` list empty.
    /// The lowering used to read that empty list, so every v2 input-triggered
    /// path reached the model looking periodic — and `PathContract.input` is
    /// where a consumer learns what a path's cost is measured from.
    #[test]
    fn v2_trigger_inputs_reach_the_model() {
        let dump = dump_with_launch_fields();
        let mut index = ManifestIndex::default();
        index
            .node_paths
            .push(crate::ros::manifest_loader::ResolvedNodePath {
                node_fqn: "/perception/detector".to_string(),
                path_name: "detect".to_string(),
                path: ros_launch_manifest_types::PathDecl {
                    trigger: Some(ros_launch_manifest_types::Trigger::Input(vec![
                        "points".to_string(),
                    ])),
                    output: vec!["objects".to_string()],
                    ..Default::default()
                },
                scope_id: 0,
            });
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let path = &model.contracts.node_paths["/perception/detector/detect"];
        assert_eq!(path.input, vec!["/perception/detector/points".to_string()]);
        assert_eq!(
            path.output,
            vec!["/perception/detector/objects".to_string()]
        );
    }

    /// A timer-triggered path has no input, and must not acquire one. Its
    /// RATE reaches the model as the trigger fact (phase 78 W1): before, the
    /// path lowered to `input: []` and nothing else, and a consumer had to
    /// guess the period from a publisher's promise.
    #[test]
    fn timer_trigger_lowers_to_no_inputs() {
        let dump = dump_with_launch_fields();
        let mut index = ManifestIndex::default();
        index
            .node_paths
            .push(crate::ros::manifest_loader::ResolvedNodePath {
                node_fqn: "/perception/detector".to_string(),
                path_name: "sample".to_string(),
                path: ros_launch_manifest_types::PathDecl {
                    trigger: Some(ros_launch_manifest_types::Trigger::Timer {
                        rate_hz: 50.0,
                        jitter: None,
                    }),
                    output: vec!["scan".to_string()],
                    ..Default::default()
                },
                scope_id: 0,
            });
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let path = &model.contracts.node_paths["/perception/detector/sample"];
        assert!(path.input.is_empty());
        assert_eq!(
            path.trigger,
            Some(EffectiveTrigger::Timer { rate_hz: 50.0 })
        );
    }

    /// #0085, #0087: what a process starts in and under reaches the model,
    /// so `up <model.yaml>` applies it as `launch` does. A composable has no
    /// process of its own and carries none of it.
    #[test]
    fn processes_carry_env_unset_launch_prefix_and_cwd() {
        let dump = dump_with_launch_fields();
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);
        let node = &model.structure.nodes["/perception/detector"];
        assert_eq!(node.env_unset, vec!["DISPLAY".to_string()]);
        assert_eq!(node.launch_prefix.as_deref(), Some("nice -n 5"));
        assert_eq!(node.cwd.as_deref(), Some("/srv/bags"));
        let c = &model.structure.nodes["/perception/pipeline_container"];
        assert_eq!(
            c.env_unset,
            vec!["DISPLAY".to_string(), "LD_PRELOAD".to_string()]
        );
        assert_eq!(c.launch_prefix.as_deref(), Some("env -u DISPLAY"));
        assert_eq!(c.cwd, None);
        let t = &model.structure.nodes["/perception/tracker"];
        assert!(t.env_unset.is_empty() && t.launch_prefix.is_none() && t.cwd.is_none());
    }

    /// #0112: a process's `output` reaches the model, so `up <model.yaml>`
    /// routes its streams to the screen as `launch` does; absent is launch's
    /// `log`, and a composable has none (its container's is its own).
    #[test]
    fn processes_carry_output() {
        let dump = dump_with_launch_fields();
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);
        let nodes = &model.structure.nodes;
        assert_eq!(
            nodes["/perception/detector"].output.as_deref(),
            Some("screen")
        );
        assert_eq!(nodes["/perception/pipeline_container"].output, None);
        assert_eq!(nodes["/perception/tracker"].output, None);
    }

    /// #0084, #0090: how a process stops and which exits end the launch
    /// reach the model; `on_exit: shutdown` (every exit) wins over a code
    /// set, and a composable carries neither.
    #[test]
    fn processes_carry_stop_timeouts_and_exit_codes() {
        let dump = dump_with_launch_fields();
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);
        let node = &model.structure.nodes["/perception/detector"];
        assert_eq!(node.on_exit, Some(model::OnExit::Shutdown));
        assert_eq!(node.shutdown_on_exit_codes, None);
        assert_eq!((node.sigterm_timeout, node.sigkill_timeout), (None, None));
        let c = &model.structure.nodes["/perception/pipeline_container"];
        assert_eq!(c.on_exit, None);
        assert_eq!(
            c.shutdown_on_exit_codes,
            Some(model::ExitCodes::Only { only: vec![2] })
        );
        assert_eq!(
            (c.sigterm_timeout, c.sigkill_timeout),
            (Some(90.0), Some(20.0))
        );
        let t = &model.structure.nodes["/perception/tracker"];
        assert!(t.shutdown_on_exit_codes.is_none() && t.sigterm_timeout.is_none());
    }

    #[test]
    fn node_carries_remaps_ros_args_respawn_env() {
        let dump = dump_with_launch_fields();
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let node = &model.structure.nodes["/perception/detector"];
        assert_eq!(
            node.remaps,
            vec![model::Remap {
                from: "/points".to_string(),
                to: "/sensing/lidar/points".to_string(),
            }]
        );
        assert_eq!(
            node.ros_args,
            vec![
                "--log-level".to_string(),
                "detector_node:=debug".to_string()
            ]
        );
        assert_eq!(node.respawn, Some(true));
        assert_eq!(node.respawn_delay, Some(2.5));
        // #0063: the flag reaches the model, so `up <model.yaml>` can read it.
        assert_eq!(node.on_exit, Some(model::OnExit::Shutdown));
        assert_eq!(
            node.env,
            vec![model::EnvVar {
                name: "CUDA_VISIBLE_DEVICES".to_string(),
                value: "0".to_string(),
            }]
        );
    }

    #[test]
    fn container_carries_remaps_ros_args_respawn_env() {
        let dump = dump_with_launch_fields();
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let container = &model.structure.nodes["/perception/pipeline_container"];
        assert_eq!(
            container.remaps,
            vec![model::Remap {
                from: "/tf".to_string(),
                to: "/perception/tf".to_string(),
            }]
        );
        assert_eq!(
            container.ros_args,
            vec!["--log-level".to_string(), "container:=info".to_string()]
        );
        assert_eq!(container.respawn, Some(false));
        assert_eq!(container.respawn_delay, None);
        // Not declared on this container: absent, not `false`.
        assert_eq!(container.on_exit, None);
        assert_eq!(
            container.env,
            vec![model::EnvVar {
                name: "OMP_NUM_THREADS".to_string(),
                value: "4".to_string(),
            }]
        );
    }

    /// Composable nodes carry `remaps` (and would carry `env` if the parser
    /// ever populated `ComposableNodeRecord::env` — it currently doesn't)
    /// but never `ros_args`/`respawn`/`respawn_delay`: they have no CLI
    /// process or lifecycle independent of their container.
    #[test]
    fn composable_node_carries_remaps_only() {
        let dump = dump_with_launch_fields();
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let composable = &model.structure.nodes["/perception/tracker"];
        assert_eq!(
            composable.remaps,
            vec![model::Remap {
                from: "/input".to_string(),
                to: "/perception/objects".to_string(),
            }]
        );
        assert!(composable.ros_args.is_empty());
        assert_eq!(composable.respawn, None);
        assert_eq!(composable.respawn_delay, None);
        assert!(composable.env.is_empty());
    }

    /// A `<timer period="N">` reaches `NodeInstance::start_delay_secs` for a
    /// node, a container and a composable alike — the field `up` waits on.
    /// Before it existed the value had nowhere to go and every delayed member
    /// spawned at once, which is the whole point of the field.
    ///
    /// And the model says nothing about any of them: all three kinds are
    /// honoured at runtime now, so a diagnostic would be noise. The composable
    /// used to be named here because its load could not be deferred; the
    /// container actor defers it.
    #[test]
    fn a_timer_delay_reaches_the_model() {
        let mut dump = dump_with_launch_fields();
        dump.node[0].start_delay_secs = Some(6.0);
        // nested timers: the parser accumulates before we ever see it.
        dump.container[0].start_delay_secs = Some(11.0);
        dump.load_node[0].start_delay_secs = Some(20.0);

        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let node = &model.structure.nodes["/perception/detector"];
        assert_eq!(node.start_delay_secs, Some(6.0));
        // ... and it is NOT the respawn delay, which this node also carries.
        assert_eq!(node.respawn_delay, Some(2.5));
        assert_eq!(
            model.structure.nodes["/perception/pipeline_container"].start_delay_secs,
            Some(11.0)
        );
        assert_eq!(
            model.structure.nodes["/perception/tracker"].start_delay_secs,
            Some(20.0)
        );

        // Nothing is reported: the value is carried AND acted on for every
        // one of the three, so there is nothing a consumer needs warning of.
        let said: Vec<&String> = model
            .meta
            .diagnostics
            .iter()
            .filter(|d| d.contains("<timer>"))
            .collect();
        assert!(said.is_empty(), "diagnostics: {:?}", model.meta.diagnostics);
    }

    /// An undelayed launch says nothing about timers, and leaves the field
    /// unset rather than writing `0`.
    #[test]
    fn no_timer_means_no_delay_and_no_diagnostic() {
        let dump = dump_with_launch_fields();
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        for (fqn, inst) in &model.structure.nodes {
            assert_eq!(inst.start_delay_secs, None, "{fqn}");
        }
        assert!(
            !model.meta.diagnostics.iter().any(|d| d.contains("<timer>")),
            "{:?}",
            model.meta.diagnostics
        );
    }

    /// Phase 46.3a — a `LaunchDump` exercising all six spawn-completeness
    /// gaps found by the W3 analysis (`.superpowers/sdd/p46-w3-analysis.md`):
    /// a `name=None` node (GAP-1), external `params_files` content + scope
    /// `global_params` (GAP-3/GAP-4), non-ROS `args` (GAP-2), a raw
    /// `<executable>` (no `package`, GAP-5), and a composable node with
    /// `extra_args` (GAP-6).
    fn dump_with_gap_fields() -> LaunchDump {
        let json = serde_json::json!({
            "node": [
                {
                    "executable": "detector_node",
                    "package": "lidar_centerpoint",
                    "name": null,
                    "exec_name": "detector_node",
                    "namespace": "/perception",
                    "params": [["max_range", "50.0"]],
                    "params_files": ["/**:\n  ros__parameters:\n    voxel_size: 0.2\n"],
                    "cmd": [],
                    "args": ["--verbose", "--config", "a.yaml"],
                    "global_params": [["use_sim_time", "true"], ["max_range", "10.0"]],
                    "remaps": []
                },
                {
                    "executable": "carla-server",
                    "package": null,
                    "name": null,
                    "namespace": null,
                    "params_files": [],
                    "cmd": ["/usr/bin/carla-server -quality-level=Low", "-nosound"],
                    "remaps": []
                }
            ],
            "container": [],
            "load_node": [{
                "package": "tracker_pkg",
                "plugin": "tracker::TrackerNode",
                "target_container_name": "/perception/pipeline_container",
                "node_name": "tracker",
                "namespace": "/perception",
                "remaps": [],
                "extra_args": {"use_intra_process_comms": "True"}
            }],
            "lifecycle_node": [],
            "file_data": {},
            "scopes": [
                {"id": 0, "ns": "/", "parent": null}
            ]
        });
        serde_json::from_value(json).expect("valid LaunchDump")
    }

    /// GAP-1 — a regular `<node>` with `name=None` must NOT vanish from
    /// `structure.nodes`; it's keyed by `exec_name` instead (mirroring the
    /// record-path `name.or(exec_name)` fallback, CLAUDE.md 2026-03-12).
    #[test]
    fn name_none_node_falls_back_to_exec_name_key() {
        let dump = dump_with_gap_fields();
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        assert!(
            model
                .structure
                .nodes
                .contains_key("/perception/detector_node-1"),
            "name=None node is keyed by exec_name plus the `-1` ordinal that marks \
             the key as executable-derived (issue 0018), got keys: {:?}",
            model.structure.nodes.keys().collect::<Vec<_>>()
        );
    }

    /// GAP-3 — external `params_files` content (already `$(var …)`-resolved
    /// by the parser) must land in `NodeInstance::params_files` verbatim,
    /// not be dropped.
    #[test]
    fn params_files_content_lands_verbatim() {
        let dump = dump_with_gap_fields();
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let node = &model.structure.nodes["/perception/detector_node-1"];
        assert_eq!(
            node.params_files,
            vec!["/**:\n  ros__parameters:\n    voxel_size: 0.2\n".to_string()]
        );
    }

    /// GAP-4 — scope-wide `global_params` are merged into `params` with
    /// node-specific values taking precedence on key collision
    /// (`max_range`: global says 10.0, node-specific says 50.0 — 50.0 wins,
    /// matching `node_cmdline.rs`'s `chain!(global, node_specific)` order),
    /// while a global-only key (`use_sim_time`) still comes through.
    #[test]
    fn global_params_merge_with_node_specific_precedence() {
        let dump = dump_with_gap_fields();
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let node = &model.structure.nodes["/perception/detector_node-1"];
        assert_eq!(
            node.params.get("max_range"),
            Some(&model::ParamValue::Float(50.0)),
            "node-specific param must override global on collision"
        );
        assert_eq!(
            node.params.get("use_sim_time"),
            Some(&model::ParamValue::Bool(true)),
            "global-only param must still be present"
        );
    }

    /// #381: a plain node's globals are `Global` once, from either parser.
    /// The Rust parser's record repeats them at the head of its list as
    /// `Inline`; that copy is dropped. The Python parser's record has no list;
    /// one is built from its split views, globals first.
    #[test]
    fn a_plain_nodes_globals_are_global_once_from_either_parser() {
        let node = |name: &str, sources: serde_json::Value| {
            serde_json::json!({
                "executable": "x", "package": "p", "name": name, "namespace": "/",
                "cmd": [], "remaps": [],
                "params": [["topic", "/t"]],
                "params_files": ["/**:\n  ros__parameters:\n    rate: 1\n"],
                "global_params": [["wheel_base", "2.79"]],
                "param_sources": sources
            })
        };
        let json = serde_json::json!({
            "node": [
                node("rust", serde_json::json!([
                    {"kind": "inline", "name": "wheel_base", "value": "2.79"},
                    {"kind": "inline", "name": "topic", "value": "/t"}
                ])),
                node("python", serde_json::json!([])),
            ],
            "container": [], "load_node": [], "lifecycle_node": [],
            "file_data": {},
            "scopes": [{"id": 0, "ns": "/", "parent": null}]
        });
        let dump: LaunchDump = serde_json::from_value(json).expect("valid LaunchDump");
        let model = build_system_model(
            &dump,
            &ManifestIndex::default(),
            None,
            BTreeMap::new(),
            &BTreeSet::new(),
            None,
        );
        for fqn in ["/rust", "/python"] {
            let src = &model.structure.nodes[fqn].param_sources;
            let globals: Vec<_> = src
                .iter()
                .filter_map(|s| match s {
                    model::ParamSource::Global { name, .. } => Some(name.as_str()),
                    _ => None,
                })
                .collect();
            assert_eq!(globals, ["wheel_base"], "{fqn}: {src:?}");
            assert!(
                !src.iter().any(
                    |s| matches!(s, model::ParamSource::Inline { name, .. } if name == "wheel_base")
                ),
                "{fqn}: the global also reads as by name: {src:?}"
            );
            assert!(
                src.iter().any(
                    |s| matches!(s, model::ParamSource::Inline { name, .. } if name == "topic")
                ),
                "{fqn}: {src:?}"
            );
        }
    }

    /// A composable node's globals (`SetParameter`) that it does not set
    /// itself reach the model as `ParamSource::Global`, its own values as
    /// `Inline`, so `param_check` can tell a broadcast from a value
    /// addressed to the node. One it sets itself is its own. Without
    /// globals the list stays empty (legacy views).
    #[test]
    fn a_composables_global_parameters_are_marked_global() {
        let json = serde_json::json!({
            "node": [], "container": [], "lifecycle_node": [],
            "load_node": [{
                "package": "p", "plugin": "p::P",
                "target_container_name": "/c",
                "node_name": "monitor", "namespace": "/",
                "remaps": [],
                "params": [["wheel_base", "2.79"], ["timeout", "1.0"], ["topic", "/x"]],
                "global_param_names": ["wheel_base"]
            }, {
                "package": "p", "plugin": "p::P",
                "target_container_name": "/c",
                "node_name": "plain", "namespace": "/",
                "remaps": [],
                "params": [["topic", "/x"]]
            }],
            "file_data": {},
            "scopes": [{"id": 0, "ns": "/", "parent": null}]
        });
        let dump: LaunchDump = serde_json::from_value(json).expect("valid LaunchDump");
        let model = build_system_model(
            &dump,
            &ManifestIndex::default(),
            None,
            BTreeMap::new(),
            &BTreeSet::new(),
            None,
        );
        let src = &model.structure.nodes["/monitor"].param_sources;
        assert_eq!(src.len(), 3, "{src:?}");
        assert!(
            matches!(&src[0], model::ParamSource::Global { name, .. } if name == "wheel_base"),
            "{src:?}"
        );
        assert!(
            src[1..]
                .iter()
                .all(|s| matches!(s, model::ParamSource::Inline { .. })),
            "{src:?}"
        );
        assert!(model.structure.nodes["/plain"].param_sources.is_empty());
    }

    /// GAP-2 — non-ROS CLI `args` (distinct from `ros_args`) must be
    /// carried through.
    #[test]
    fn non_ros_args_are_carried() {
        let dump = dump_with_gap_fields();
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let node = &model.structure.nodes["/perception/detector_node-1"];
        assert_eq!(
            node.args,
            vec![
                "--verbose".to_string(),
                "--config".to_string(),
                "a.yaml".to_string(),
            ]
        );
    }

    /// GAP-5 — a raw `<executable>` record (`package: None`) must be
    /// represented in the model via `raw_cmd`, keyed by "unknown" (no
    /// `name`/`exec_name` at all — the terminal fallback), not silently
    /// dropped and not treated as a ROS node.
    #[test]
    fn raw_executable_carries_raw_cmd() {
        let dump = dump_with_gap_fields();
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        // A raw `<executable>` has no name either, so it is numbered like any
        // other un-named entry.
        let node = &model.structure.nodes["/unknown-1"];
        assert!(node.pkg.is_none());
        assert_eq!(
            node.raw_cmd,
            vec![
                "/usr/bin/carla-server -quality-level=Low".to_string(),
                "-nosound".to_string(),
            ]
        );
    }

    /// GAP-6 — composable-node `extra_args` (⊃ `use_intra_process_comms`)
    /// must be carried through to the model.
    #[test]
    fn composable_extra_args_are_carried() {
        let dump = dump_with_gap_fields();
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let composable = &model.structure.nodes["/perception/tracker"];
        assert_eq!(
            composable.extra_args.get("use_intra_process_comms"),
            Some(&"True".to_string())
        );
    }

    /// 46.3b — `node_name` carries the DECLARED name distinctly, `None`
    /// for a `name=None` node (so the spawn path can withhold `__node`),
    /// `Some` for a declared node, container, and composable.
    #[test]
    fn node_name_carries_declared_name_none_when_unnamed() {
        let dump = dump_with_gap_fields();
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        // name=None regular node → node_name None.
        assert_eq!(
            model.structure.nodes["/perception/detector_node-1"].node_name,
            None
        );
        // composable → node_name Some (ComposableNodeRecord.node_name is
        // non-optional).
        assert_eq!(
            model.structure.nodes["/perception/tracker"]
                .node_name
                .as_deref(),
            Some("tracker")
        );
    }

    /// 46.3b — the classification bit is populated from the record's actual
    /// node kind, NOT inferred by reverse-resolving composable `container=`
    /// references. A regular node whose name collides with a DANGLING
    /// composable target (no such container exists) must NOT be classified
    /// as a container — the pre-46.3b `resolve_node_ref` bare-name-suffix
    /// heuristic would have misclassified it and then corrupted its
    /// executable via the `--container-mode` override.
    #[test]
    fn regular_node_colliding_dangling_composable_target_is_not_container() {
        let json = serde_json::json!({
            "node": [{
                "executable": "widget_node",
                "package": "widget_pkg",
                "name": "widget",
                "exec_name": "widget_node",
                "namespace": "/tools",
                "params_files": [],
                "cmd": [],
                "remaps": []
            }],
            "container": [{
                "executable": "component_container",
                "package": "rclcpp_components",
                "name": "real_container",
                "namespace": "/perception",
                "params_files": [],
                "cmd": [],
                "remaps": []
            }],
            "load_node": [{
                "package": "some_pkg",
                "plugin": "some::Plugin",
                // Dangling/ambiguous relative target that bare-name-matches
                // the REGULAR node `widget`, not the real container.
                "target_container_name": "widget",
                "node_name": "some_node",
                "namespace": "/perception",
                "remaps": []
            }],
            "lifecycle_node": [],
            "file_data": {},
            "scopes": [{"id": 0, "ns": "/", "parent": null}]
        });
        let dump: LaunchDump = serde_json::from_value(json).expect("valid LaunchDump");
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        // The regular node is NOT a container despite the dangling
        // composable target colliding on its bare name.
        assert!(
            !model.structure.nodes["/tools/widget"].is_container,
            "regular node must not be misclassified as a container"
        );
        // The genuine container IS flagged.
        assert!(model.structure.nodes["/perception/real_container"].is_container);
        // The composable is not a container.
        assert!(!model.structure.nodes["/perception/some_node"].is_container);
    }

    /// Nav2's `bringup_launch.py` on Humble starts its container as a plain
    /// `Node` running `component_container_isolated`. `ros2 launch` loads
    /// composables into it by name; the model must call it a container, or
    /// every composable is blocked waiting for a container that never
    /// registers. Decided by the executable: a named plain node running
    /// something else stays a node, and so does an unnamed container
    /// executable.
    #[test]
    fn plain_node_running_a_component_container_is_a_container() {
        let node = |name: Option<&str>, pkg: &str, exec: &str| {
            serde_json::json!({
                "executable": exec,
                "package": pkg,
                "name": name,
                "exec_name": exec,
                "namespace": "/",
                "params_files": [],
                "cmd": [],
                "remaps": []
            })
        };
        let json = serde_json::json!({
            "node": [
                node(Some("nav2_container"), "rclcpp_components", "component_container_isolated"),
                node(Some("mt"), "rclcpp_components", "component_container_mt"),
                node(Some("other"), "some_pkg", "component_container"),
                node(None, "rclcpp_components", "component_container"),
            ],
            "container": [],
            "load_node": [{
                "package": "nav2_amcl",
                "plugin": "nav2_amcl::AmclNode",
                "target_container_name": "nav2_container",
                "node_name": "amcl",
                "namespace": "/",
                "remaps": []
            }],
            "lifecycle_node": [],
            "file_data": {},
            "scopes": [{"id": 0, "ns": "/", "parent": null}]
        });
        let dump: LaunchDump = serde_json::from_value(json).expect("valid LaunchDump");
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let nodes = &model.structure.nodes;
        assert!(nodes["/nav2_container"].is_container);
        assert!(nodes["/mt"].is_container);
        assert!(
            !nodes["/other"].is_container,
            "only rclcpp_components' executables"
        );
        let unnamed: Vec<_> = nodes
            .iter()
            .filter(|(_, n)| n.node_name.is_none() && n.plugin.is_none())
            .collect();
        assert_eq!(unnamed.len(), 1);
        assert!(
            !unnamed[0].1.is_container,
            "an unnamed one cannot be targeted"
        );
        assert!(!nodes["/amcl"].is_container);
    }

    /// Phase 48 — a scope's model identity is its launch FILE, not its
    /// namespace. `<group>` scopes fold into their file scope: a node in a
    /// group reports the group's file as its scope, and `structure.scopes` is
    /// the include tree (no group entries).
    #[test]
    fn scope_is_structural_and_groups_fold_into_file() {
        // scope 0: root file; scope 1: a <group ns="robot"> inside it (no
        // origin); scope 2: a file <include>d from within that group.
        let json = serde_json::json!({
            "node": [
                {
                    "executable": "a_node", "exec_name": "a_node",
                    "package": "p", "name": "a", "namespace": "/robot",
                    "cmd": ["/bin/a"], "params_files": [], "scope": 1
                },
                {
                    "executable": "b_node", "exec_name": "b_node",
                    "package": "p", "name": "b", "namespace": "/robot",
                    "cmd": ["/bin/b"], "params_files": [], "scope": 2
                }
            ],
            "load_node": [], "container": [], "lifecycle_node": [], "file_data": {},
            "scopes": [
                {"id": 0, "ns": "/", "parent": null,
                 "origin": {"pkg": "root_pkg", "file": "root.launch.xml"}},
                {"id": 1, "ns": "/robot", "parent": 0},
                {"id": 2, "ns": "/robot", "parent": 1,
                 "origin": {"pkg": "dep_pkg", "file": "child.launch.xml"}}
            ]
        });
        let dump: LaunchDump = serde_json::from_value(json).expect("valid LaunchDump");
        let index = ManifestIndex::default();
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        // Node in the group folds to the group's FILE scope, not "/robot".
        assert_eq!(
            model.structure.nodes["/robot/a"].scope,
            "root_pkg/root.launch.xml"
        );
        // Node in the included child file reports that file.
        assert_eq!(
            model.structure.nodes["/robot/b"].scope,
            "dep_pkg/child.launch.xml"
        );

        // structure.scopes is the include tree: only the two FILE scopes, and
        // the child's parent is the root file (the group is folded away).
        let scopes = &model.structure.scopes;
        assert_eq!(scopes.len(), 2, "group scope folded out: {scopes:?}");
        assert!(scopes.contains_key("root_pkg/root.launch.xml"));
        let child = &scopes["dep_pkg/child.launch.xml"];
        assert_eq!(child.parent.as_deref(), Some("root_pkg/root.launch.xml"));
        assert_eq!(child.package.as_deref(), Some("dep_pkg"));
        assert_eq!(child.file.as_deref(), Some("child.launch.xml"));
    }

    fn node_path(name: &str, path: ros_launch_manifest_types::PathDecl) -> ResolvedNodePath {
        ResolvedNodePath {
            node_fqn: "/perception/detector".to_string(),
            path_name: name.to_string(),
            path,
            scope_id: 0,
        }
    }

    fn resolved_manifest(scope_id: usize, ns: &str, manifest: Manifest) -> ResolvedManifest {
        ResolvedManifest {
            scope_id,
            pkg: None,
            file: "bringup.launch.xml".to_string(),
            ns: ns.to_string(),
            channel: ContractChannel::Provider,
            contract_path: std::path::PathBuf::new(),
            manifest,
            source: String::new(),
            diagnostics: vec![],
        }
    }

    /// Design issue #52, row 1. Every kind of trigger reaches the model as
    /// itself: a `once` map loader and a `spontaneous` server used to lower
    /// to the same `input: []` as a timer, and a consumer reading "empty =
    /// periodic" made timers of both. `Input` carries the qualified endpoint
    /// refs, the same strings `input` carries.
    #[test]
    fn every_trigger_kind_reaches_the_model() {
        use ros_launch_manifest_types::{PathDecl, Trigger};
        let dump = dump_with_launch_fields();
        let mut index = ManifestIndex::default();
        let out = || vec!["objects".to_string()];
        index.node_paths.push(node_path(
            "tick",
            PathDecl {
                trigger: Some(Trigger::Timer {
                    rate_hz: 10.0,
                    jitter: None,
                }),
                output: out(),
                ..Default::default()
            },
        ));
        index.node_paths.push(node_path(
            "load",
            PathDecl {
                trigger: Some(Trigger::Once),
                output: out(),
                ..Default::default()
            },
        ));
        index.node_paths.push(node_path(
            "serve",
            PathDecl {
                trigger: Some(Trigger::Aperiodic),
                output: out(),
                ..Default::default()
            },
        ));
        index.node_paths.push(node_path(
            "mystery",
            PathDecl {
                output: out(),
                ..Default::default()
            },
        ));
        index.node_paths.push(node_path(
            "fuse",
            PathDecl {
                trigger: Some(Trigger::Input(vec![
                    "points".to_string(),
                    "image".to_string(),
                ])),
                output: out(),
                ..Default::default()
            },
        ));
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let paths = &model.contracts.node_paths;
        let trigger = |n: &str| paths[&format!("/perception/detector/{n}")].trigger.clone();
        assert_eq!(
            trigger("tick"),
            Some(EffectiveTrigger::Timer { rate_hz: 10.0 })
        );
        assert_eq!(trigger("load"), Some(EffectiveTrigger::Once));
        assert_eq!(trigger("serve"), Some(EffectiveTrigger::Aperiodic));
        assert_eq!(trigger("mystery"), Some(EffectiveTrigger::Unclassified));
        let fuse = &paths["/perception/detector/fuse"];
        assert_eq!(
            fuse.trigger,
            Some(EffectiveTrigger::Input(vec![
                "/perception/detector/points".to_string(),
                "/perception/detector/image".to_string(),
            ]))
        );
        assert_eq!(
            fuse.input,
            vec![
                "/perception/detector/points".to_string(),
                "/perception/detector/image".to_string(),
            ]
        );
        // None of the non-input kinds acquires an input.
        for n in ["tick", "load", "serve", "mystery"] {
            assert!(
                paths[&format!("/perception/detector/{n}")].input.is_empty(),
                "{n}"
            );
        }
        // The model's own reader agrees with what was written.
        assert_eq!(
            paths["/perception/detector/tick"].effective_trigger(),
            EffectiveTrigger::Timer { rate_hz: 10.0 }
        );
    }

    /// The wire form is the adjacent `kind`/`value` shape the sched crate
    /// serializes, which is what Gates 3 of phase 78 reads off the island's
    /// model: `trigger: { kind: timer, value: { rate_hz: 10.0 } }`.
    #[test]
    fn a_timer_trigger_serializes_as_kind_and_value() {
        use ros_launch_manifest_types::{PathDecl, Trigger};
        let dump = dump_with_launch_fields();
        let mut index = ManifestIndex::default();
        index.node_paths.push(node_path(
            "tick",
            PathDecl {
                trigger: Some(Trigger::Timer {
                    rate_hz: 10.0,
                    jitter: None,
                }),
                output: vec!["objects".to_string()],
                ..Default::default()
            },
        ));
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);
        let yaml = model.to_yaml_string().expect("serialize");
        let doc: serde_yaml_ng::Value = serde_yaml_ng::from_str(&yaml).expect("parse");
        let t = &doc["contracts"]["node_paths"]["/perception/detector/tick"]["trigger"];
        assert_eq!(t["kind"].as_str(), Some("timer"), "{yaml}");
        assert_eq!(t["value"]["rate_hz"].as_f64(), Some(10.0), "{yaml}");
    }

    /// `sync` and `min_latency` were declared, checked, and lowered nowhere
    /// (design issue #52, "not lowered at all").
    #[test]
    fn sync_and_min_latency_reach_the_model() {
        use ros_launch_manifest_types::{PathDecl, Sync, SyncPolicy, Trigger};
        let dump = dump_with_launch_fields();
        let mut index = ManifestIndex::default();
        index.node_paths.push(node_path(
            "fuse",
            PathDecl {
                trigger: Some(Trigger::Input(vec![
                    "points".to_string(),
                    "image".to_string(),
                ])),
                output: vec!["objects".to_string()],
                sync: Some(Sync {
                    policy: SyncPolicy::Approximate,
                    max_interval: Some(Duration::from_millis_f64(20.0)),
                    timeout: None,
                }),
                min_latency: Some(ros_launch_manifest_types::spelled(
                    ros_launch_manifest_types::field_table::Context::Path,
                    "min_latency",
                    Duration::from_millis_f64(2.5),
                )),
                max_latency: Some(ros_launch_manifest_types::spelled(
                    ros_launch_manifest_types::field_table::Context::Path,
                    "max_latency",
                    Duration::from_millis_f64(15.0),
                )),
                ..Default::default()
            },
        ));
        index.node_paths.push(node_path(
            "plain",
            PathDecl {
                trigger: Some(Trigger::Input(vec!["points".to_string()])),
                output: vec!["objects".to_string()],
                ..Default::default()
            },
        ));
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let fuse = &model.contracts.node_paths["/perception/detector/fuse"];
        assert_eq!(
            fuse.sync,
            Some(model::SyncContract {
                policy: model::SyncPolicy::Approximate,
                max_interval_ms: Some(20.0),
                timeout_ms: None,
            })
        );
        assert_eq!(fuse.min_latency_ms, Some(2.5));
        assert_eq!(fuse.max_latency_ms, Some(15.0));
        let plain = &model.contracts.node_paths["/perception/detector/plain"];
        assert_eq!(plain.sync, None);
        assert_eq!(plain.min_latency_ms, None);
    }

    /// A `state: true` subscription's buffering discipline reaches the
    /// model; a second toolchain sizes the queue it allocates from it.
    #[test]
    fn a_state_subscription_carries_its_buffer() {
        use ros_launch_manifest_types::{Buffer, EndpointProps, NodeDecl};
        let dump = dump_with_launch_fields();
        let mut index = ManifestIndex::default();
        let mut node = NodeDecl::default();
        node.subscribers.insert(
            "map".to_string(),
            EndpointProps {
                state: Some(true),
                buffer: Some(Buffer::Queue),
                ..Default::default()
            },
        );
        node.subscribers.insert(
            "points".to_string(),
            EndpointProps {
                state: Some(true),
                ..Default::default()
            },
        );
        let mut manifest = Manifest::default();
        manifest.nodes.insert("detector".to_string(), node);
        index
            .manifests
            .insert(0, resolved_manifest(0, "/perception", manifest));
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let subs = &model.contracts.sub_endpoints;
        assert_eq!(
            subs["/perception/detector/map"].buffer,
            Some(model::BufferContract::Queue)
        );
        assert!(subs["/perception/detector/map"].state);
        assert_eq!(subs["/perception/detector/points"].buffer, None);
    }

    /// `Contracts.node_criticality` is the EFFECTIVE value (phase 72's rule,
    /// the one rlm's `derive` crate reads through `mapper_input_via_model`):
    /// the hazards decide first, the label only where none reaches; a derived
    /// entry that buckets to nothing removes the label's claim.
    /// `NodeInstance.criticality` keeps the raw label either way.
    #[test]
    fn node_criticality_is_the_effective_value() {
        use crate::ros::manifest_loader::DerivedCriticality;
        use ros_launch_manifest_types::NodeDecl;
        let dump = dump_with_launch_fields();
        let mut index = ManifestIndex::default();
        let mut manifest = Manifest::default();
        manifest.nodes.insert(
            "detector".to_string(),
            NodeDecl {
                criticality: Some("Medium".to_string()),
                ..Default::default()
            },
        );
        manifest.nodes.insert(
            "tracker".to_string(),
            NodeDecl {
                criticality: Some("low".to_string()),
                ..Default::default()
            },
        );
        manifest.nodes.insert(
            "pipeline_container".to_string(),
            NodeDecl {
                criticality: Some("high".to_string()),
                ..Default::default()
            },
        );
        index
            .manifests
            .insert(0, resolved_manifest(0, "/perception", manifest));
        let derived = |level: &str, rank: usize| DerivedCriticality {
            level: level.to_string(),
            rank,
            scale_len: 5,
            hazard: "h".to_string(),
            role: "reacts to",
            criticality: ros_launch_manifest_sched::Criticality::from_integrity(rank, 5),
        };
        // The top of ISO 26262's scale: High, overriding `low`.
        index
            .derived_criticality
            .insert("/perception/tracker".to_string(), derived("ASIL_D", 4));
        // The no-requirement level: no fact at all, overriding `high`.
        index.derived_criticality.insert(
            "/perception/pipeline_container".to_string(),
            derived("QM", 0),
        );
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let c = &model.contracts.node_criticality;
        assert_eq!(c.get("/perception/detector"), Some(&Criticality::Medium));
        assert_eq!(c.get("/perception/tracker"), Some(&Criticality::High));
        assert_eq!(c.get("/perception/pipeline_container"), None);
        assert_eq!(c.len(), 2, "{c:?}");
    }

    /// Every scope-scoped key -- scope path, hazard, function, mode -- and
    /// every reference between them is `"<scope id>/<name>"` with no leading
    /// slash, the shape the model documents and `ros-launch-manifest-derive`
    /// splits at the last `/`. The reaction of a hazard is a key of
    /// `scope_paths`, so a consumer's `scope_paths.get(&reaction)` finds it.
    #[test]
    fn scope_scoped_keys_carry_no_leading_slash() {
        use crate::ros::manifest_loader::{ResolvedHazard, ResolvedScopePath};
        use ros_launch_manifest_types::{HazardDecl, PathDecl};
        let json = serde_json::json!({
            "node": [{
                "executable": "a_node", "exec_name": "a_node",
                "package": "p", "name": "a", "namespace": "/robot",
                "cmd": ["/bin/a"], "params_files": [], "scope": 0
            }],
            "load_node": [], "container": [], "lifecycle_node": [], "file_data": {},
            "scopes": [
                {"id": 0, "ns": "/", "parent": null,
                 "origin": {"pkg": "root_pkg", "file": "bringup.launch.xml"}}
            ]
        });
        let dump: LaunchDump = serde_json::from_value(json).expect("valid LaunchDump");
        let mut index = ManifestIndex::default();
        index.scope_paths.push(ResolvedScopePath {
            scope_id: 0,
            path_name: "points_to_cmd".to_string(),
            input_topics: vec!["/perception/points_raw".to_string()],
            output_topics: vec!["/control/cmd".to_string()],
            path: PathDecl {
                max_latency: Some(ros_launch_manifest_types::spelled(
                    ros_launch_manifest_types::field_table::Context::Path,
                    "max_latency",
                    Duration::from_millis_f64(30.0),
                )),
                ..Default::default()
            },
        });
        index.hazards.push(ResolvedHazard {
            scope_id: 0,
            name: "lost_points".to_string(),
            guards: vec![],
            decl: HazardDecl {
                reaction: Some("points_to_cmd".to_string()),
                ..Default::default()
            },
        });
        let model =
            build_system_model(&dump, &index, None, BTreeMap::new(), &BTreeSet::new(), None);

        let key = "root_pkg/bringup.launch.xml/points_to_cmd";
        assert!(
            model
                .structure
                .scopes
                .contains_key("root_pkg/bringup.launch.xml")
        );
        let sp = model.contracts.event_chains.get(key).unwrap_or_else(|| {
            panic!(
                "event chain keyed {key}: {:?}",
                model.contracts.event_chains
            )
        });
        // A scope path carries no trigger fact; the model documents `None`.
        assert_eq!(sp.trigger, None);
        assert_eq!(sp.max_latency_ms, Some(30.0));
        let (scope, name) = key.rsplit_once('/').expect("split");
        assert_eq!(
            (scope, name),
            ("root_pkg/bringup.launch.xml", "points_to_cmd")
        );
        let hazard = &model.contracts.hazards["root_pkg/bringup.launch.xml/lost_points"];
        assert_eq!(hazard.reaction.as_deref(), Some(key));
        assert!(
            model
                .contracts
                .event_chains
                .contains_key(hazard.reaction.as_ref().unwrap())
        );
    }

    /// A model written by a resolver before the trigger fact existed (0.11.0
    /// and earlier) still loads with the new fields absent, and its paths
    /// read as `Unclassified` -- never as a timer.
    #[test]
    fn a_model_written_before_the_trigger_fact_still_loads() {
        let yaml = r#"
meta:
  version: 1
  resolver:
    tool: play_launch
    version: 0.11.0
structure:
  nodes:
    /perception/detector:
      scope: bringup.launch.xml
      package: p
      executable: detector
contracts:
  node_paths:
    /perception/detector/tick:
      output:
      - /perception/detector/objects
      max_latency_ms: 15.0
  scope_paths:
    /bringup.launch.xml/e2e:
      input:
      - /sensing/points
      output:
      - /perception/objects
      max_latency_ms: 80.0
  sub_endpoints:
    /perception/detector/map:
      state: true
"#;
        let model = model::SystemModel::from_yaml_str(yaml).expect("an 0.11.0 model loads");
        let tick = &model.contracts.node_paths["/perception/detector/tick"];
        assert_eq!(tick.trigger, None);
        assert_eq!(tick.effective_trigger(), EffectiveTrigger::Unclassified);
        assert_eq!(tick.sync, None);
        assert_eq!(tick.min_latency_ms, None);
        assert_eq!(
            model.contracts.sub_endpoints["/perception/detector/map"].buffer,
            None
        );
        assert!(model.contracts.node_criticality.is_empty());
        assert!(model.contracts.integrity_levels.is_empty());
        assert!(
            model
                .contracts
                .event_chains
                .contains_key("/bringup.launch.xml/e2e")
        );
    }
}
