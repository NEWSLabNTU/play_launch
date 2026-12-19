//! The ROS graph for the web UI (phase 108, `docs/roadmap/phase-108-graph-view-v2.md`).
//!
//! One read of the graph through play_launch's own node ([`read_graph`]),
//! then a pure assembly ([`assemble`]) that matches each ROS node to the
//! member that started it, reassembles actions from their parts, flags hidden
//! and infrastructure names, and joins the interceptor's traffic per
//! endpoint. The graph view, the node Topics tab and
//! `/api/nodes/<id>/topics` all read the result, so they cannot disagree.
//!
//! Nothing is dropped here. `ros2 node info` hides any name with a segment
//! starting with `_` unless `--include-hidden`; the snapshot carries such
//! names with `hidden: true`, and the page filters, so its "show hidden"
//! view is the CLI's `--include-hidden`.

use rclrs::{
    Node, QoSDurabilityPolicy, QoSDuration, QoSHistoryPolicy, QoSLivelinessPolicy, QoSProfile,
    QoSReliabilityPolicy,
};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

/// `GraphSnapshot::version`. 1 was phase 25's topic-only shape.
pub const GRAPH_VERSION: u32 = 2;

/// Topics every node has, or that the page hides by default.
const INFRA_TOPICS: [&str; 6] = [
    "/rosout",
    "/parameter_events",
    "/tf",
    "/tf_static",
    "/clock",
    "/diagnostics",
];

// ===== Serializable types =====

/// The whole graph, node-centred.
#[derive(Debug, Clone, Serialize)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct GraphSnapshot {
    pub version: u32,
    /// Interceptor traffic is joined in. `false` when interception is off:
    /// no endpoint has `traffic`, and that means "not measured", not silent.
    pub traffic: bool,
    pub nodes: Vec<GraphNode>,
    pub topics: Vec<TopicGraph>,
    pub services: Vec<ServiceGraph>,
    pub actions: Vec<ActionGraph>,
}

/// One ROS node as `ros2 node list` names it.
#[derive(Debug, Clone, Serialize, PartialEq)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct GraphNode {
    pub fqn: String,
    /// The play_launch member that started it, when one did.
    pub member_id: Option<String>,
    pub matched_by: MatchedBy,
    pub role: NodeRole,
    /// A composable's container, by the container's ROS name.
    pub container: Option<String>,
    /// More than one node on the graph has this name; their endpoints are
    /// merged, since rmw cannot tell them apart.
    pub duplicate: bool,
    pub endpoints: NodeEndpoints,
}

/// How a node was matched to its member.
#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
#[serde(rename_all = "snake_case")]
pub enum MatchedBy {
    /// The launch named it (or it is a container or a loaded composable).
    Name,
    /// The interceptor saw the member's process create it (#0017).
    Interception,
    /// The only unnamed member and the only unclaimed node in a namespace.
    Namespace,
    None,
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
#[serde(rename_all = "snake_case")]
pub enum NodeRole {
    Process,
    Container,
    Composable,
    /// play_launch's own node.
    Own,
    /// A node a member's process created beside its own, such as tf2_ros's
    /// `transform_listener_impl_<address>`; `member_id` is that member.
    Helper,
    /// On the domain, not started by this run.
    Foreign,
}

/// A node's endpoints, by name; the entries are in the snapshot's lists.
#[derive(Debug, Clone, Default, Serialize, PartialEq)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct NodeEndpoints {
    pub publishers: Vec<String>,
    pub subscribers: Vec<String>,
    pub servers: Vec<String>,
    pub clients: Vec<String>,
    pub action_servers: Vec<String>,
    pub action_clients: Vec<String>,
}

#[derive(Debug, Clone, Serialize)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct TopicGraph {
    pub name: String,
    pub types: Vec<String>,
    pub hidden: bool,
    pub infra: bool,
    pub publishers: Vec<Endpoint>,
    pub subscribers: Vec<Endpoint>,
    /// Absent when no endpoint of the topic was measured.
    pub traffic: Option<TopicTraffic>,
}

/// One node's side of a topic.
#[derive(Debug, Clone, Serialize)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct Endpoint {
    pub node: String,
    pub qos: Option<QosSummary>,
    pub traffic: Option<EndpointTraffic>,
}

/// What the interceptor measured on one endpoint (the Entities page's row).
#[derive(Debug, Clone, Serialize, PartialEq)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct EndpointTraffic {
    /// Over the last 10 s.
    pub rate_hz: f64,
    pub messages: u64,
    pub since_last_s: Option<f64>,
    /// Subscriptions: publish-to-take latency p95, when stamped.
    pub latency_p95_ms: Option<f64>,
    pub flags: Vec<TrafficFlag>,
}

#[derive(Debug, Clone, Serialize, PartialEq)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct TrafficFlag {
    /// `incompatible`, `confirmed`, `advisory`, `silent`, `stale`.
    pub kind: String,
    pub code: String,
    pub message: String,
}

#[derive(Debug, Clone, Serialize, PartialEq)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct TopicTraffic {
    pub status: TrafficStatus,
    /// Summed over the measured publishers, last 10 s.
    pub publish_rate_hz: f64,
    /// Endpoints of this topic the interceptor measured, of all listed.
    pub measured: usize,
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
#[serde(rename_all = "snake_case")]
pub enum TrafficStatus {
    Flowing,
    Silent,
    Warning,
    Incompatible,
}

/// Human-readable QoS summary — all fields are strings for easy JSON display.
#[derive(Debug, Clone, Serialize, PartialEq)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct QosSummary {
    pub reliability: String,
    pub durability: String,
    pub history: String,
    pub deadline_ms: String,
    pub lifespan_ms: String,
    pub liveliness: String,
}

#[derive(Debug, Clone, Serialize)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct ServiceGraph {
    pub name: String,
    pub types: Vec<String>,
    pub hidden: bool,
    /// A parameter service (`rcl_interfaces/srv/*`), which every node has.
    pub infra: bool,
    pub servers: Vec<String>,
    pub clients: Vec<String>,
}

/// An action, reassembled from its `_action/*` services as `ros2 node info`
/// reports it.
#[derive(Debug, Clone, Serialize)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct ActionGraph {
    pub name: String,
    pub types: Vec<String>,
    pub hidden: bool,
    pub servers: Vec<String>,
    pub clients: Vec<String>,
}

/// One node's slice of the snapshot: `/api/nodes/<id>/topics`.
#[derive(Debug, Clone, Serialize)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct NodeGraph {
    pub traffic: bool,
    pub nodes: Vec<GraphNode>,
    pub topics: Vec<TopicGraph>,
    pub services: Vec<ServiceGraph>,
    pub actions: Vec<ActionGraph>,
}

// ===== Inputs =====

/// The graph as rcl reports it.
#[derive(Debug, Clone, Default)]
pub struct RawGraph {
    /// Every node FQN, once per node: a name listed twice is two nodes.
    pub nodes: Vec<String>,
    pub topics: Vec<RawTopic>,
    /// Per node FQN, its service servers and clients with their types.
    pub services: HashMap<String, RawNodeServices>,
}

#[derive(Debug, Clone, Default)]
pub struct RawTopic {
    pub name: String,
    pub types: Vec<String>,
    pub pubs: Vec<(String, Option<QosSummary>)>,
    pub subs: Vec<(String, Option<QosSummary>)>,
}

#[derive(Debug, Clone, Default)]
pub struct RawNodeServices {
    pub servers: Vec<(String, Vec<String>)>,
    pub clients: Vec<(String, Vec<String>)>,
}

/// A member, as the graph needs it.
#[derive(Debug, Clone)]
pub struct MemberRef {
    pub id: String,
    /// `Process`, `Container` or `Composable`.
    pub role: NodeRole,
    /// The ROS name when the run knows it (the FQN map): named nodes,
    /// containers, loaded composables.
    pub fqn: Option<String>,
    /// The key the interceptor reports the member's process by (its model
    /// FQN, `/gc/talker-1`), for a member whose ROS name the run cannot know.
    pub model_fqn: String,
    pub namespace: String,
    /// The launch did not name it, so `fqn` is absent until matched.
    pub unnamed: bool,
    /// A composable's container, by the container's ROS name.
    pub container_fqn: Option<String>,
}

/// One measured endpoint (an Entities row, reduced).
#[derive(Debug, Clone)]
pub struct TrafficRow {
    pub node: Option<String>,
    /// The process's model FQN (`LiveRow::member`).
    pub member: String,
    pub topic: Option<String>,
    pub publisher: bool,
    pub rate_hz: f64,
    pub messages: u64,
    pub since_last_s: Option<f64>,
    pub latency_p95_ms: Option<f64>,
    pub flags: Vec<TrafficFlag>,
}

impl TrafficRow {
    pub fn from_entities(snap: &crate::interception::EntitySnapshot) -> Vec<TrafficRow> {
        snap.rows
            .iter()
            .map(|r| TrafficRow {
                node: r.node.clone(),
                member: r.member.clone(),
                topic: r.topic.clone(),
                publisher: matches!(
                    r.direction,
                    crate::interception::endpoint_stats::Direction::Pub
                ),
                rate_hz: r.rate_10s,
                messages: r.messages,
                since_last_s: r.since_last_message_s,
                latency_p95_ms: r.latency.as_ref().and_then(|l| l.p95_ms),
                flags: r
                    .flags
                    .iter()
                    .map(|f| TrafficFlag {
                        kind: f.kind.to_string(),
                        code: f.code.to_string(),
                        message: f.message.clone(),
                    })
                    .collect(),
            })
            .collect()
    }
}

// ===== QoS conversion =====

/// Convert an rclrs QoSProfile to a human-readable summary.
pub fn qos_summary(p: &QoSProfile) -> QosSummary {
    QosSummary {
        reliability: match p.reliability {
            QoSReliabilityPolicy::Reliable => "reliable".into(),
            QoSReliabilityPolicy::BestEffort => "best_effort".into(),
            _ => "system_default".into(),
        },
        durability: match p.durability {
            QoSDurabilityPolicy::TransientLocal => "transient_local".into(),
            QoSDurabilityPolicy::Volatile => "volatile".into(),
            _ => "system_default".into(),
        },
        history: match p.history {
            QoSHistoryPolicy::KeepLast { depth } => format!("keep_last({})", depth),
            QoSHistoryPolicy::KeepAll => "keep_all".into(),
            QoSHistoryPolicy::SystemDefault { depth } => format!("system_default({})", depth),
            // DDS discovery does not carry another participant's history policy.
            QoSHistoryPolicy::Unknown { .. } => "unknown".into(),
        },
        deadline_ms: duration_str(&p.deadline),
        lifespan_ms: duration_str(&p.lifespan),
        liveliness: match p.liveliness {
            QoSLivelinessPolicy::Automatic => "automatic".into(),
            QoSLivelinessPolicy::ManualByTopic => "manual_by_topic".into(),
            _ => "system_default".into(),
        },
    }
}

fn duration_str(d: &QoSDuration) -> String {
    match d {
        QoSDuration::Infinite => "infinite".into(),
        QoSDuration::SystemDefault => "default".into(),
        QoSDuration::Custom(dur) => format!("{}", dur.as_millis()),
    }
}

// ===== Reading the graph =====

/// Read the graph through play_launch's own node. Blocking rcl work.
pub fn read_graph(ros_node: &Node) -> eyre::Result<RawGraph> {
    let _cost = crate::util::self_cost::section(crate::util::self_cost::Subsystem::Graph);
    let nodes: Vec<String> = ros_node
        .get_node_names()?
        .into_iter()
        .map(|n| make_fqn(&n.namespace, &n.name))
        .collect();

    let mut topics = Vec::new();
    for (name, types) in ros_node.get_topic_names_and_types()? {
        let side = |infos: Vec<rclrs::TopicEndpointInfo>| -> Vec<(String, Option<QosSummary>)> {
            infos
                .iter()
                .map(|i| {
                    (
                        make_fqn(&i.node_namespace, &i.node_name),
                        Some(qos_summary(&i.qos_profile)),
                    )
                })
                .collect()
        };
        let pubs = side(
            ros_node
                .get_publishers_info_by_topic(&name)
                .unwrap_or_default(),
        );
        let subs = side(
            ros_node
                .get_subscriptions_info_by_topic(&name)
                .unwrap_or_default(),
        );
        topics.push(RawTopic {
            name,
            types,
            pubs,
            subs,
        });
    }

    // Humble's rcl has no by-service endpoint query, so services are read
    // per node, as `ros2 node info` does.
    let mut services = HashMap::new();
    let unique: BTreeSet<&String> = nodes.iter().collect();
    for fqn in unique {
        let (name, ns) = split_fqn(fqn);
        let pairs = |m: HashMap<String, Vec<String>>| {
            let mut v: Vec<_> = m.into_iter().collect();
            v.sort();
            v
        };
        let servers = ros_node
            .get_service_names_and_types_by_node(&name, &ns)
            .map(pairs)
            .unwrap_or_default();
        let clients = ros_node
            .get_client_names_and_types_by_node(&name, &ns)
            .map(pairs)
            .unwrap_or_default();
        services.insert(fqn.clone(), RawNodeServices { servers, clients });
    }

    Ok(RawGraph {
        nodes,
        topics,
        services,
    })
}

// ===== Assembly =====

/// rclpy's `topic_or_service_is_hidden`: a segment that starts with `_`.
pub fn is_hidden(name: &str) -> bool {
    name.split('/').any(|s| s.starts_with('_'))
}

fn topic_is_infra(name: &str) -> bool {
    INFRA_TOPICS
        .iter()
        .any(|p| name == *p || name.starts_with(&format!("{p}/")))
}

fn service_is_infra(types: &[String]) -> bool {
    types.iter().any(|t| t.starts_with("rcl_interfaces/srv/"))
}

/// `<a>/_action/send_goal` of type `<pkg>/action/<T>_SendGoal` is action `<a>`
/// of type `<pkg>/action/<T>`.
fn action_of(service: &str, types: &[String]) -> Option<(String, Vec<String>)> {
    let base = service.strip_suffix("/_action/send_goal")?;
    let types = types
        .iter()
        .map(|t| t.strip_suffix("_SendGoal").unwrap_or(t).to_string())
        .collect();
    Some((base.to_string(), types))
}

/// Match graph nodes to members. Returns node FQN → (member id, how).
///
/// In order: the FQN map; the interceptor's (process, node) pairs for an
/// unnamed member, when its process created exactly one unclaimed node;
/// then per namespace, exactly one unnamed member left and exactly one
/// unclaimed node left. Anything less certain is left unmatched.
pub fn match_members(
    graph_nodes: &[String],
    members: &[MemberRef],
    traffic: &[TrafficRow],
    own_prefix: &str,
) -> HashMap<String, (String, MatchedBy)> {
    let on_graph: HashSet<&str> = graph_nodes.iter().map(String::as_str).collect();
    let mut matched: HashMap<String, (String, MatchedBy)> = HashMap::new();

    for m in members {
        if let Some(fqn) = &m.fqn
            && on_graph.contains(fqn.as_str())
        {
            matched
                .entry(fqn.clone())
                .or_insert((m.id.clone(), MatchedBy::Name));
        }
    }
    let member_matched = |matched: &HashMap<String, (String, MatchedBy)>, id: &str| -> bool {
        matched.values().any(|(m, _)| m == id)
    };

    // Interceptor: process model FQN -> the nodes it created.
    let mut created: HashMap<&str, BTreeSet<&str>> = HashMap::new();
    for row in traffic {
        if let Some(node) = &row.node {
            created
                .entry(row.member.as_str())
                .or_default()
                .insert(node.as_str());
        }
    }
    for m in members.iter().filter(|m| m.unnamed && m.fqn.is_none()) {
        if member_matched(&matched, &m.id) {
            continue;
        }
        let Some(nodes) = created.get(m.model_fqn.as_str()) else {
            continue;
        };
        // A helper node is never the member's own.
        let free: Vec<&str> = nodes
            .iter()
            .copied()
            .filter(|n| on_graph.contains(n) && !matched.contains_key(*n) && !is_helper(n))
            .collect();
        if let [only] = free.as_slice() {
            matched.insert(only.to_string(), (m.id.clone(), MatchedBy::Interception));
        }
    }

    // Namespace: one unnamed member and one unclaimed node.
    let mut waiting: HashMap<&str, Vec<&MemberRef>> = HashMap::new();
    for m in members.iter().filter(|m| m.unnamed && m.fqn.is_none()) {
        if !member_matched(&matched, &m.id) {
            waiting.entry(m.namespace.as_str()).or_default().push(m);
        }
    }
    let mut free_by_ns: HashMap<String, Vec<&str>> = HashMap::new();
    for n in graph_nodes.iter().collect::<BTreeSet<_>>() {
        if matched.contains_key(n) || n.starts_with(own_prefix) || is_helper(n) {
            continue;
        }
        free_by_ns.entry(namespace_of(n)).or_default().push(n);
    }
    for (ns, ms) in waiting {
        if let ([m], Some([n])) = (ms.as_slice(), free_by_ns.get(ns).map(Vec::as_slice)) {
            matched.insert(n.to_string(), (m.id.clone(), MatchedBy::Namespace));
        }
    }
    matched
}

/// The ROS name of an unnamed member's node, from the interceptor: the one
/// node its process created. `None` when it created none or several.
pub fn interception_fqn(rows: &[TrafficRow], model_fqn: &str) -> Option<String> {
    let nodes: BTreeSet<&str> = rows
        .iter()
        .filter(|r| r.member == model_fqn)
        .filter_map(|r| r.node.as_deref())
        .filter(|n| !is_helper(n))
        .collect();
    match nodes.into_iter().collect::<Vec<_>>().as_slice() {
        [only] => Some(only.to_string()),
        _ => None,
    }
}

/// tf2_ros's `TransformListener` spins a node of its own,
/// `transform_listener_impl_<address>`, in the process that uses it.
pub fn is_helper(fqn: &str) -> bool {
    let leaf = fqn.rsplit('/').next().unwrap_or(fqn);
    leaf.strip_prefix("transform_listener_impl_")
        .is_some_and(|hex| !hex.is_empty() && hex.bytes().all(|b| b.is_ascii_hexdigit()))
}

/// Helper nodes the interceptor saw a member's process create:
/// node FQN -> member id. The process is a node member or a container (whose
/// composables share it).
fn helper_owners(
    graph_nodes: &[String],
    members: &[MemberRef],
    traffic: &[TrafficRow],
) -> HashMap<String, String> {
    let process_of: HashMap<&str, &str> = members
        .iter()
        .filter(|m| matches!(m.role, NodeRole::Process | NodeRole::Container))
        .map(|m| (m.model_fqn.as_str(), m.id.as_str()))
        .collect();
    let on_graph: HashSet<&str> = graph_nodes.iter().map(String::as_str).collect();
    let mut out = HashMap::new();
    for r in traffic {
        if let Some(node) = &r.node
            && is_helper(node)
            && on_graph.contains(node.as_str())
            && let Some(id) = process_of.get(r.member.as_str())
        {
            out.insert(node.clone(), id.to_string());
        }
    }
    out
}

fn aggregate(rows: &[&TrafficRow]) -> Option<EndpointTraffic> {
    let first = rows.first()?;
    let mut t = EndpointTraffic {
        rate_hz: 0.0,
        messages: 0,
        since_last_s: first.since_last_s,
        latency_p95_ms: None,
        flags: Vec::new(),
    };
    for r in rows {
        t.rate_hz += r.rate_hz;
        t.messages += r.messages;
        t.since_last_s = match (t.since_last_s, r.since_last_s) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        };
        t.latency_p95_ms = match (t.latency_p95_ms, r.latency_p95_ms) {
            (Some(a), Some(b)) => Some(a.max(b)),
            (a, b) => a.or(b),
        };
        for f in &r.flags {
            if !t.flags.contains(f) {
                t.flags.push(f.clone());
            }
        }
    }
    Some(t)
}

fn topic_traffic(t: &TopicGraph) -> Option<TopicTraffic> {
    let measured: Vec<&EndpointTraffic> = t
        .publishers
        .iter()
        .chain(&t.subscribers)
        .filter_map(|e| e.traffic.as_ref())
        .collect();
    if measured.is_empty() {
        return None;
    }
    let publish_rate_hz = t
        .publishers
        .iter()
        .filter_map(|e| e.traffic.as_ref())
        .map(|x| x.rate_hz)
        // `sum()` of no f64 is -0.0.
        .fold(0.0, |a, b| a + b);
    // A take deficit does not colour a topic: on a big system it is mostly a
    // depth-1 subscriber polling the latest value. The flag stays listed.
    let kinds: HashSet<&str> = measured
        .iter()
        .flat_map(|x| x.flags.iter())
        .filter(|f| f.code != "take_deficit")
        .map(|f| f.kind.as_str())
        .collect();
    let any_pub_measured = t.publishers.iter().any(|e| e.traffic.is_some());
    let status = if kinds.contains("incompatible") || kinds.contains("confirmed") {
        TrafficStatus::Incompatible
    } else if kinds.contains("advisory") || kinds.contains("stale") {
        TrafficStatus::Warning
    } else if any_pub_measured && publish_rate_hz > 0.0 {
        TrafficStatus::Flowing
    } else if !any_pub_measured && measured.iter().any(|x| x.rate_hz > 0.0) {
        // Only the subscribers were measured, and they take messages.
        TrafficStatus::Flowing
    } else {
        TrafficStatus::Silent
    };
    Some(TopicTraffic {
        status,
        publish_rate_hz,
        measured: measured.len(),
    })
}

/// Build the snapshot from one graph read. Pure.
pub fn assemble(
    raw: RawGraph,
    members: &[MemberRef],
    traffic: Option<&[TrafficRow]>,
    own_prefix: &str,
) -> GraphSnapshot {
    let rows = traffic.unwrap_or(&[]);
    let matched = match_members(&raw.nodes, members, rows, own_prefix);
    let helpers = helper_owners(&raw.nodes, members, rows);
    let by_id: HashMap<&str, &MemberRef> = members.iter().map(|m| (m.id.as_str(), m)).collect();

    // Traffic by (node, topic, publisher?).
    let mut measured: HashMap<(&str, &str, bool), Vec<&TrafficRow>> = HashMap::new();
    for r in rows {
        if let (Some(node), Some(topic)) = (&r.node, &r.topic) {
            measured
                .entry((node.as_str(), topic.as_str(), r.publisher))
                .or_default()
                .push(r);
        }
    }

    let mut counts: BTreeMap<&str, usize> = BTreeMap::new();
    for n in &raw.nodes {
        *counts.entry(n.as_str()).or_default() += 1;
    }
    let mut nodes: BTreeMap<String, GraphNode> = counts
        .iter()
        .map(|(fqn, count)| {
            let (member_id, matched_by) = match (matched.get(*fqn), helpers.get(*fqn)) {
                (Some((id, how)), _) => (Some(id.clone()), *how),
                (None, Some(id)) => (Some(id.clone()), MatchedBy::Interception),
                (None, None) => (None, MatchedBy::None),
            };
            let member = member_id.as_deref().and_then(|id| by_id.get(id));
            let role = match member {
                Some(_) if helpers.contains_key(*fqn) && !matched.contains_key(*fqn) => {
                    NodeRole::Helper
                }
                Some(m) => m.role,
                None if fqn.starts_with(own_prefix) => NodeRole::Own,
                None => NodeRole::Foreign,
            };
            let node = GraphNode {
                fqn: fqn.to_string(),
                member_id,
                matched_by,
                role,
                container: member
                    .filter(|_| role == NodeRole::Composable)
                    .and_then(|m| m.container_fqn.clone()),
                duplicate: *count > 1,
                endpoints: NodeEndpoints::default(),
            };
            (fqn.to_string(), node)
        })
        .collect();
    // An endpoint can name a node the node list missed (discovery is not
    // atomic); give it a vertex rather than an edge to nowhere.
    let ensure = |nodes: &mut BTreeMap<String, GraphNode>, fqn: &str| {
        if !nodes.contains_key(fqn) {
            let role = if fqn.starts_with(own_prefix) {
                NodeRole::Own
            } else {
                NodeRole::Foreign
            };
            nodes.insert(
                fqn.to_string(),
                GraphNode {
                    fqn: fqn.to_string(),
                    member_id: None,
                    matched_by: MatchedBy::None,
                    role,
                    container: None,
                    duplicate: false,
                    endpoints: NodeEndpoints::default(),
                },
            );
        }
    };

    let mut topics = Vec::with_capacity(raw.topics.len());
    for t in raw.topics {
        let endpoints = |side: Vec<(String, Option<QosSummary>)>, publisher: bool| {
            side.into_iter()
                .map(|(node, qos)| {
                    let traffic = measured
                        .get(&(node.as_str(), t.name.as_str(), publisher))
                        .and_then(|rows| aggregate(rows));
                    Endpoint { node, qos, traffic }
                })
                .collect::<Vec<_>>()
        };
        let publishers = endpoints(t.pubs, true);
        let subscribers = endpoints(t.subs, false);
        for (side, publish) in [(&publishers, true), (&subscribers, false)] {
            for e in side {
                ensure(&mut nodes, &e.node);
                let list = &mut nodes.get_mut(&e.node).expect("ensured").endpoints;
                let list = if publish {
                    &mut list.publishers
                } else {
                    &mut list.subscribers
                };
                if !list.contains(&t.name) {
                    list.push(t.name.clone());
                }
            }
        }
        let mut topic = TopicGraph {
            hidden: is_hidden(&t.name),
            infra: topic_is_infra(&t.name),
            name: t.name,
            types: t.types,
            publishers,
            subscribers,
            traffic: None,
        };
        topic.traffic = topic_traffic(&topic);
        topics.push(topic);
    }
    topics.sort_by(|a, b| a.name.cmp(&b.name));

    let mut services: BTreeMap<String, ServiceGraph> = BTreeMap::new();
    let mut actions: BTreeMap<String, ActionGraph> = BTreeMap::new();
    let mut node_services: Vec<(&String, &RawNodeServices)> = raw.services.iter().collect();
    node_services.sort_by_key(|(fqn, _)| *fqn);
    for (fqn, s) in node_services {
        ensure(&mut nodes, fqn);
        for (server, list) in [(true, &s.servers), (false, &s.clients)] {
            for (name, types) in list {
                let entry = services
                    .entry(name.clone())
                    .or_insert_with(|| ServiceGraph {
                        name: name.clone(),
                        types: types.clone(),
                        hidden: is_hidden(name),
                        infra: service_is_infra(types),
                        servers: Vec::new(),
                        clients: Vec::new(),
                    });
                let side = if server {
                    &mut entry.servers
                } else {
                    &mut entry.clients
                };
                if !side.contains(fqn) {
                    side.push(fqn.clone());
                }
                let ep = &mut nodes.get_mut(fqn).expect("ensured").endpoints;
                let list = if server {
                    &mut ep.servers
                } else {
                    &mut ep.clients
                };
                if !list.contains(name) {
                    list.push(name.clone());
                }
                if let Some((action, action_types)) = action_of(name, types) {
                    let a = actions
                        .entry(action.clone())
                        .or_insert_with(|| ActionGraph {
                            hidden: is_hidden(&action),
                            name: action.clone(),
                            types: action_types,
                            servers: Vec::new(),
                            clients: Vec::new(),
                        });
                    let side = if server {
                        &mut a.servers
                    } else {
                        &mut a.clients
                    };
                    if !side.contains(fqn) {
                        side.push(fqn.clone());
                    }
                    let list = if server {
                        &mut ep.action_servers
                    } else {
                        &mut ep.action_clients
                    };
                    if !list.contains(&action) {
                        list.push(action);
                    }
                }
            }
        }
    }

    let mut nodes: Vec<GraphNode> = nodes.into_values().collect();
    for n in &mut nodes {
        let e = &mut n.endpoints;
        for list in [
            &mut e.publishers,
            &mut e.subscribers,
            &mut e.servers,
            &mut e.clients,
            &mut e.action_servers,
            &mut e.action_clients,
        ] {
            list.sort();
        }
    }

    GraphSnapshot {
        version: GRAPH_VERSION,
        traffic: traffic.is_some(),
        nodes,
        topics,
        services: services.into_values().collect(),
        actions: actions.into_values().collect(),
    }
}

impl GraphSnapshot {
    /// The nodes a member is, and the entries they name.
    pub fn node_slice(&self, member_id: &str) -> Option<NodeGraph> {
        let nodes: Vec<GraphNode> = self
            .nodes
            .iter()
            .filter(|n| n.member_id.as_deref() == Some(member_id) && n.role != NodeRole::Helper)
            .cloned()
            .collect();
        if nodes.is_empty() {
            return None;
        }
        let names = |pick: fn(&NodeEndpoints) -> [&Vec<String>; 2]| -> HashSet<String> {
            nodes
                .iter()
                .flat_map(|n| pick(&n.endpoints).into_iter().flatten().cloned())
                .collect()
        };
        let topic_names = names(|e| [&e.publishers, &e.subscribers]);
        let service_names = names(|e| [&e.servers, &e.clients]);
        let action_names = names(|e| [&e.action_servers, &e.action_clients]);
        Some(NodeGraph {
            traffic: self.traffic,
            topics: self
                .topics
                .iter()
                .filter(|t| topic_names.contains(&t.name))
                .cloned()
                .collect(),
            services: self
                .services
                .iter()
                .filter(|s| service_names.contains(&s.name))
                .cloned()
                .collect(),
            actions: self
                .actions
                .iter()
                .filter(|a| action_names.contains(&a.name))
                .cloned()
                .collect(),
            nodes,
        })
    }
}

// ===== Helpers =====

/// Construct a fully-qualified node name from namespace and name.
pub fn make_fqn(namespace: &str, name: &str) -> String {
    if namespace == "/" || namespace.is_empty() {
        format!("/{}", name)
    } else if namespace.ends_with('/') {
        format!("{}{}", namespace, name)
    } else {
        format!("{}/{}", namespace, name)
    }
}

/// Split a fully-qualified node name into (name, namespace).
/// E.g. "/ns1/ns2/node" → ("node", "/ns1/ns2")
///      "/node"          → ("node", "/")
pub fn split_fqn(fqn: &str) -> (String, String) {
    let fqn = fqn.strip_prefix('/').unwrap_or(fqn);
    match fqn.rsplit_once('/') {
        Some((ns, name)) => (name.to_string(), format!("/{}", ns)),
        None => (fqn.to_string(), "/".to_string()),
    }
}

fn namespace_of(fqn: &str) -> String {
    split_fqn(fqn).1
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_split_fqn() {
        assert_eq!(split_fqn("/node"), ("node".into(), "/".into()));
        assert_eq!(split_fqn("/ns/node"), ("node".into(), "/ns".into()));
        assert_eq!(split_fqn("/a/b/c"), ("c".into(), "/a/b".into()));
    }

    #[test]
    fn test_make_fqn() {
        assert_eq!(make_fqn("/", "node"), "/node");
        assert_eq!(make_fqn("/ns", "node"), "/ns/node");
    }

    fn member(id: &str, role: NodeRole, fqn: Option<&str>, model: &str, ns: &str) -> MemberRef {
        MemberRef {
            id: id.into(),
            role,
            fqn: fqn.map(Into::into),
            model_fqn: model.into(),
            namespace: ns.into(),
            unnamed: fqn.is_none() && role == NodeRole::Process,
            container_fqn: None,
        }
    }

    fn row(node: &str, member: &str, topic: &str, publisher: bool, rate: f64) -> TrafficRow {
        TrafficRow {
            node: Some(node.into()),
            member: member.into(),
            topic: Some(topic.into()),
            publisher,
            rate_hz: rate,
            messages: (rate * 10.0) as u64,
            since_last_s: Some(0.1),
            latency_p95_ms: None,
            flags: Vec::new(),
        }
    }

    fn topic(name: &str, pubs: &[&str], subs: &[&str]) -> RawTopic {
        RawTopic {
            name: name.into(),
            types: vec!["std_msgs/msg/String".into()],
            pubs: pubs.iter().map(|p| (p.to_string(), None)).collect(),
            subs: subs.iter().map(|s| (s.to_string(), None)).collect(),
        }
    }

    #[test]
    fn hidden_is_any_segment_starting_with_an_underscore() {
        assert!(is_hidden("/gc/fibonacci/_action/feedback"));
        assert!(is_hidden("/_private"));
        assert!(!is_hidden("/gc/chatter"));
        assert!(!is_hidden("/gc/my_topic"));
    }

    #[test]
    fn an_action_is_reassembled_from_its_send_goal_service() {
        let mut raw = RawGraph {
            nodes: vec!["/gc/fib_server".into(), "/gc/fib_client".into()],
            ..Default::default()
        };
        let parts = |suffix: &str, t: &str| {
            (
                format!("/gc/fibonacci/_action/{suffix}"),
                vec![format!("action_tutorials_interfaces/action/Fibonacci_{t}")],
            )
        };
        raw.services.insert(
            "/gc/fib_server".into(),
            RawNodeServices {
                servers: vec![
                    parts("send_goal", "SendGoal"),
                    parts("cancel_goal", "CancelGoal"),
                    parts("get_result", "GetResult"),
                ],
                clients: vec![],
            },
        );
        raw.services.insert(
            "/gc/fib_client".into(),
            RawNodeServices {
                servers: vec![],
                clients: vec![parts("send_goal", "SendGoal")],
            },
        );
        let snap = assemble(raw, &[], None, "/play_launch_1");
        assert_eq!(snap.actions.len(), 1);
        let a = &snap.actions[0];
        assert_eq!(a.name, "/gc/fibonacci");
        assert_eq!(
            a.types,
            vec!["action_tutorials_interfaces/action/Fibonacci"]
        );
        assert_eq!(a.servers, vec!["/gc/fib_server"]);
        assert_eq!(a.clients, vec!["/gc/fib_client"]);
        assert!(!a.hidden);
        let server = snap
            .nodes
            .iter()
            .find(|n| n.fqn == "/gc/fib_server")
            .unwrap();
        assert_eq!(server.endpoints.action_servers, vec!["/gc/fibonacci"]);
        assert!(
            snap.services.iter().all(|s| s.hidden),
            "the parts are hidden"
        );
    }

    #[test]
    fn services_carry_their_servers_and_clients() {
        let mut raw = RawGraph {
            nodes: vec!["/gc/adder".into(), "/gc/caller".into()],
            ..Default::default()
        };
        raw.services.insert(
            "/gc/adder".into(),
            RawNodeServices {
                servers: vec![
                    (
                        "/gc/add_two_ints".into(),
                        vec!["example_interfaces/srv/AddTwoInts".into()],
                    ),
                    (
                        "/gc/adder/get_parameters".into(),
                        vec!["rcl_interfaces/srv/GetParameters".into()],
                    ),
                ],
                clients: vec![],
            },
        );
        raw.services.insert(
            "/gc/caller".into(),
            RawNodeServices {
                servers: vec![],
                clients: vec![(
                    "/gc/add_two_ints".into(),
                    vec!["example_interfaces/srv/AddTwoInts".into()],
                )],
            },
        );
        let snap = assemble(raw, &[], None, "/play_launch_1");
        let add = snap
            .services
            .iter()
            .find(|s| s.name == "/gc/add_two_ints")
            .unwrap();
        assert_eq!(add.servers, vec!["/gc/adder"]);
        assert_eq!(add.clients, vec!["/gc/caller"]);
        assert!(!add.infra);
        let params = snap
            .services
            .iter()
            .find(|s| s.name == "/gc/adder/get_parameters")
            .unwrap();
        assert!(params.infra, "kept, and marked");
    }

    #[test]
    fn an_unnamed_node_is_matched_by_the_interceptor_else_by_its_namespace() {
        let graph = vec![
            "/gc/talker".to_string(),
            "/gc/named".to_string(),
            "/ns2/mystery".to_string(),
            "/ns3/a".to_string(),
            "/ns3/b".to_string(),
            "/play_launch_7".to_string(),
        ];
        let members = vec![
            member(
                "node:/gc/named",
                NodeRole::Process,
                Some("/gc/named"),
                "/gc/named",
                "/gc",
            ),
            member(
                "node:/gc/talker-1",
                NodeRole::Process,
                None,
                "/gc/talker-1",
                "/gc",
            ),
            member(
                "node:/ns2/thing-1",
                NodeRole::Process,
                None,
                "/ns2/thing-1",
                "/ns2",
            ),
            member("node:/ns3/x-1", NodeRole::Process, None, "/ns3/x-1", "/ns3"),
        ];
        let rows = vec![row("/gc/talker", "/gc/talker-1", "/gc/chatter", true, 1.0)];
        let m = match_members(&graph, &members, &rows, "/play_launch_7");
        assert_eq!(m["/gc/named"], ("node:/gc/named".into(), MatchedBy::Name));
        assert_eq!(
            m["/gc/talker"],
            ("node:/gc/talker-1".into(), MatchedBy::Interception)
        );
        assert_eq!(
            m["/ns2/mystery"],
            ("node:/ns2/thing-1".into(), MatchedBy::Namespace)
        );
        assert!(
            !m.contains_key("/ns3/a") && !m.contains_key("/ns3/b"),
            "two candidates are not guessed between"
        );
        assert!(!m.contains_key("/play_launch_7"));
    }

    #[test]
    fn a_tf_helper_node_is_its_process_s_and_does_not_block_the_match() {
        let graph = vec![
            "/sim/simple_planning_simulator".to_string(),
            "/sim/transform_listener_impl_5c0ffee".to_string(),
            "/sim/transform_listener_impl_deadbeef".to_string(),
        ];
        let members = vec![member(
            "node:/sim/simulator-1",
            NodeRole::Process,
            None,
            "/sim/simulator-1",
            "/sim",
        )];
        let rows = vec![
            row(
                "/sim/simple_planning_simulator",
                "/sim/simulator-1",
                "/odom",
                true,
                30.0,
            ),
            row(
                "/sim/transform_listener_impl_5c0ffee",
                "/sim/simulator-1",
                "/tf",
                false,
                0.0,
            ),
            row(
                "/sim/transform_listener_impl_deadbeef",
                "/sim/simulator-1",
                "/tf",
                false,
                0.0,
            ),
        ];
        let raw = RawGraph {
            nodes: graph,
            ..Default::default()
        };
        let snap = assemble(raw, &members, Some(&rows), "/play_launch_1");
        let n = |f: &str| snap.nodes.iter().find(|n| n.fqn == f).unwrap();
        let main = n("/sim/simple_planning_simulator");
        assert_eq!(main.member_id.as_deref(), Some("node:/sim/simulator-1"));
        assert_eq!(main.matched_by, MatchedBy::Interception);
        assert_eq!(main.role, NodeRole::Process);
        let helper = n("/sim/transform_listener_impl_5c0ffee");
        assert_eq!(helper.role, NodeRole::Helper);
        assert_eq!(helper.member_id.as_deref(), Some("node:/sim/simulator-1"));
        let slice = snap.node_slice("node:/sim/simulator-1").unwrap();
        assert_eq!(slice.nodes.len(), 1, "the helper is not the member's node");
        assert!(is_helper("/a/transform_listener_impl_7f00aa"));
        assert!(!is_helper("/a/transform_listener_impl_"));
        assert!(!is_helper("/a/transform_listener"));
    }

    #[test]
    fn traffic_is_joined_per_endpoint_and_judged_per_topic() {
        let raw = RawGraph {
            nodes: vec!["/a".into(), "/b".into(), "/c".into()],
            topics: vec![
                topic("/flowing", &["/a"], &["/b"]),
                topic("/quiet", &["/a"], &["/c"]),
                topic("/foreign", &["/c"], &["/b"]),
            ],
            ..Default::default()
        };
        let mut warn = row("/b", "/b", "/flowing", false, 10.0);
        warn.flags.push(TrafficFlag {
            kind: "advisory".into(),
            code: "delivery_latency".into(),
            message: "p95 400 ms".into(),
        });
        let mut deficit = row("/c", "/c", "/quiet", false, 0.0);
        deficit.flags.push(TrafficFlag {
            kind: "advisory".into(),
            code: "take_deficit".into(),
            message: "takes 50%".into(),
        });
        let rows = vec![
            row("/a", "/a", "/flowing", true, 20.0),
            warn,
            row("/a", "/a", "/quiet", true, 0.0),
            deficit,
        ];
        let snap = assemble(raw, &[], Some(&rows), "/play_launch_1");
        let t = |n: &str| snap.topics.iter().find(|t| t.name == n).unwrap();
        let flowing = t("/flowing").traffic.clone().unwrap();
        assert_eq!(flowing.status, TrafficStatus::Warning);
        assert_eq!(flowing.publish_rate_hz, 20.0);
        assert_eq!(
            t("/quiet").traffic.as_ref().unwrap().status,
            TrafficStatus::Silent,
            "a take deficit does not make a topic a warning"
        );
        assert!(t("/foreign").traffic.is_none(), "unmeasured is not silent");
        assert!(snap.traffic);
        assert_eq!(
            t("/flowing").publishers[0]
                .traffic
                .as_ref()
                .unwrap()
                .rate_hz,
            20.0
        );
    }

    #[test]
    fn a_composable_names_its_container_and_a_duplicate_name_is_flagged() {
        let raw = RawGraph {
            nodes: vec![
                "/gc/container".into(),
                "/gc/talker".into(),
                "/twin".into(),
                "/twin".into(),
            ],
            topics: vec![topic("/gc/chatter", &["/gc/talker"], &[])],
            ..Default::default()
        };
        let mut talker = member(
            "composable:/gc/talker",
            NodeRole::Composable,
            Some("/gc/talker"),
            "/gc/talker",
            "/gc",
        );
        talker.container_fqn = Some("/gc/container".into());
        let members = vec![
            member(
                "container:/gc/container",
                NodeRole::Container,
                Some("/gc/container"),
                "/gc/container",
                "/gc",
            ),
            talker,
        ];
        let snap = assemble(raw, &members, None, "/play_launch_1");
        let n = |f: &str| snap.nodes.iter().find(|n| n.fqn == f).unwrap();
        assert_eq!(n("/gc/talker").role, NodeRole::Composable);
        assert_eq!(n("/gc/talker").container.as_deref(), Some("/gc/container"));
        assert_eq!(n("/gc/talker").endpoints.publishers, vec!["/gc/chatter"]);
        assert_eq!(n("/gc/container").role, NodeRole::Container);
        assert!(n("/twin").duplicate);
        assert_eq!(n("/twin").role, NodeRole::Foreign);
        assert_eq!(snap.nodes.iter().filter(|n| n.fqn == "/twin").count(), 1);
        assert!(!snap.traffic);

        let slice = snap.node_slice("composable:/gc/talker").unwrap();
        assert_eq!(slice.topics.len(), 1);
        assert!(snap.node_slice("node:/nobody").is_none());
    }
}
