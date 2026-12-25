//! Global dataflow graph built from a merged `ManifestIndex`.
//!
//! Phase 35.1–35.3 deliverable. The graph spans all scopes in the
//! manifest tree and is used for:
//! - Critical-path latency computation (replaces the old per-manifest
//!   sum check, which was incorrect for parallel topologies)
//! - Scope path verification — finding the actual dataflow between
//!   resolved input and output topics within a scope's subtree
//!
//! Built from:
//! - `index.topics` (merged topic FQN → publishers/subscribers)
//! - `index.manifests` (per-scope NodeDecl with paths and endpoint props)

use super::manifest_loader::ManifestIndex;
// The shared transport precedence, and the only reason this graph knows the
// manifest crate's `derive` layer at all — see `build_global_graph`.
use ros_launch_manifest_derive::TopicView;
use ros_launch_manifest_types::{ChainRoute, EffectiveTrigger, OptBound, PathDecl};
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

/// A node in the global dataflow graph (one ROS 2 node).
#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct GlobalNode {
    /// Fully-qualified node name (with namespace prefix).
    pub fqn: String,
    /// Scope this node belongs to.
    pub scope_id: usize,
    /// Node-level paths declared in the manifest.
    pub paths: BTreeMap<String, PathDecl>,
    /// Subscriber endpoint properties (`state`, `required`, etc.)
    /// keyed by endpoint name (not FQN).
    pub subscribers: BTreeMap<String, ros_launch_manifest_types::EndpointProps>,
    /// Publisher endpoint properties.
    pub publishers: BTreeMap<String, ros_launch_manifest_types::EndpointProps>,
    /// Service client endpoint properties (phase 95: the wait and its
    /// fallbacks a reaction route through a call is charged).
    pub clients: BTreeMap<String, ros_launch_manifest_types::EndpointProps>,
    /// Service server endpoint properties (phase 95: `idempotent`,
    /// `stale_after`, `max_response`).
    pub servers: BTreeMap<String, ros_launch_manifest_types::SrvEndpointProps>,
    /// Declared exclusion between this node's paths (phase 67). `None` means
    /// the conservative default — see [`GlobalNode::exclusion_groups`].
    pub concurrency: Option<ros_launch_manifest_types::ConcurrencyDecl>,
    /// Subscriptions a declared path triggers or reads, but none that runs
    /// in the chain's modes does ([`GlobalDataflowGraph::running_in`]). In
    /// those executions the node drops or only stores such a message, so a
    /// hop into it carries nothing on: it is no hop, where an input no path
    /// ever names is still entered at node level.
    pub idle_inputs: std::collections::BTreeSet<String>,
}

impl GlobalNode {
    /// Worst-case `max_latency_ms` across this node's paths.
    /// Returns 0.0 if no path declares a budget.
    ///
    /// This is the **fallback** cost, used only when a traversal cannot be
    /// attributed to a specific path (see [`GlobalNode::traversal_latency_ms`]).
    /// Charging it unconditionally is what made a route through a node's cheap
    /// output pay for its expensive one.
    pub fn max_latency_ms(&self) -> f64 {
        self.paths
            .values()
            .filter_map(|p| p.max_latency.ms())
            .fold(0.0_f64, f64::max)
    }

    /// Names of paths whose `output` publishes `endpoint`.
    pub fn paths_producing(&self, endpoint: &str) -> Vec<&str> {
        self.paths
            .iter()
            .filter(|(_, p)| p.output.iter().any(|o| o == endpoint))
            .map(|(name, _)| name.as_str())
            .collect()
    }

    /// Names of paths whose *effective* trigger consumes `endpoint`.
    ///
    /// Reads `effective_trigger()` rather than the legacy `input:` field, so a
    /// path written in Vocabulary v2 (`trigger: { input: [...] }`) is matched.
    /// Timer-, once- and spontaneous-triggered paths consume nothing and so
    /// never match — a route cannot arrive *into* them, which is exactly what
    /// makes them chain boundaries.
    pub fn paths_consuming(&self, endpoint: &str) -> Vec<&str> {
        use ros_launch_manifest_types::EffectiveTrigger;
        self.paths
            .iter()
            .filter(|(_, p)| match p.effective_trigger() {
                EffectiveTrigger::Input(eps) => eps.iter().any(|e| e == endpoint),
                _ => false,
            })
            .map(|(name, _)| name.as_str())
            .collect()
    }

    /// Latency charged for traversing this node by way of `path`.
    ///
    /// `None` means the traversal could not be attributed to any declared
    /// path, in which case the conservative node-wide maximum applies — never
    /// less than the old behaviour, and never more than it either.
    ///
    /// A **timer-triggered** path is a clock boundary and is charged
    /// `period + exec` rather than `exec`: a message arriving at an arbitrary
    /// point in the period waits up to a whole period before the callback that
    /// forwards it runs, and that wait is latency no priority assignment can
    /// remove. Same formula and same one-period-per-boundary bound as
    /// `chain_checks`'s `sampling_cost`, so the chain and scope-path forms of
    /// one system agree. The boundary's own `exec` is included here and must
    /// not also be added elsewhere.
    ///
    /// A timer that declares a release `jitter:` (phase 85 D1) is charged
    /// `period + jitter + exec`: a tick released late makes the wait longer
    /// by exactly that much, as `walk_reaction`'s sampling hop already
    /// charges it.
    pub fn traversal_latency_ms(&self, path: Option<&str>) -> f64 {
        let Some(decl) = path.and_then(|name| self.paths.get(name)) else {
            return self.max_latency_ms();
        };
        let exec = decl.max_latency.ms().unwrap_or(0.0);
        self.sampling_cost_ms(path) + exec
    }

    /// Sets of this node's paths that may not run concurrently.
    ///
    /// **Derived, never authored** — a maximal mutually exclusive set IS a
    /// callback group, so the group is a consequence of the declared exclusion
    /// relation. nano-ros already infers groups this way and treats an explicit
    /// declaration as an override.
    ///
    /// The default is the load-bearing part. An absent `concurrency:` means
    /// every path of the node is in ONE group — which is what both
    /// realizations already do (`rclcpp`'s implicit per-node callback group is
    /// `MutuallyExclusive`, and nano-ros's `default_cbg_type` is the same
    /// string), so an author writes nothing unless claiming MORE concurrency
    /// than the safe answer. An explicit `exclusive: []` is therefore NOT the
    /// same as omitting the section: it says every path may run concurrently.
    ///
    /// Declared sets are merged transitively: `[[a, b], [b, c]]` is one group
    /// `{a, b, c}`, because exclusion is not transitive by intent but a shared
    /// member makes the three mutually serialised in any realization that maps
    /// a group to one thread.
    pub fn exclusion_groups(&self) -> Vec<BTreeSet<String>> {
        let Some(decl) = &self.concurrency else {
            // No declaration: everything serialises.
            return if self.paths.is_empty() {
                Vec::new()
            } else {
                vec![self.paths.keys().cloned().collect()]
            };
        };

        let mut groups: Vec<BTreeSet<String>> = Vec::new();
        for declared in &decl.exclusive {
            let mut merged: BTreeSet<String> = declared.iter().cloned().collect();
            // Absorb any existing group sharing a member.
            groups.retain(|g| {
                if g.is_disjoint(&merged) {
                    true
                } else {
                    merged.extend(g.iter().cloned());
                    false
                }
            });
            if !merged.is_empty() {
                groups.push(merged);
            }
        }
        groups
    }

    /// Paths of this node that must serialise with `path` — its group, minus
    /// itself. Empty when the path may run concurrently with everything.
    pub fn exclusive_siblings_of(&self, path: &str) -> BTreeSet<String> {
        let mut out: BTreeSet<String> = self
            .exclusion_groups()
            .into_iter()
            .find(|g| g.contains(path))
            .unwrap_or_default();
        out.remove(path);
        out
    }

    /// The sampling half of [`GlobalNode::traversal_latency_ms`], reported
    /// separately so a diagnostic can name it.
    ///
    /// Non-zero only for a timer-triggered path. Kept distinct because the
    /// two terms answer different questions — `exec` is work that scheduling
    /// can shorten, a period is a wait that it cannot — which is the whole
    /// reason `chain-sampling-feasibility` exists.
    ///
    /// One period plus the timer's declared release jitter, when it states
    /// one: both are waits on a clock that no priority assignment removes.
    pub fn sampling_cost_ms(&self, path: Option<&str>) -> f64 {
        use ros_launch_manifest_types::EffectiveTrigger;
        match path.and_then(|name| self.paths.get(name)) {
            Some(decl) => match decl.effective_trigger() {
                EffectiveTrigger::Timer { rate_hz } => {
                    ros_launch_manifest_types::consequence::sampling_cost_ms(
                        rate_hz,
                        decl.timer_jitter()
                            .and_then(ros_launch_manifest_types::Bound::ms),
                    )
                }
                _ => 0.0,
            },
            None => 0.0,
        }
    }
}

/// A directed edge in the global dataflow graph.
///
/// Edges go from a publisher node to a subscriber node, carrying the
/// resolved topic FQN. Multiple edges can exist between the same pair
/// of nodes (different topics).
#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct GlobalEdge {
    /// Source node FQN (publisher).
    pub from: String,
    /// Destination node FQN (subscriber).
    pub to: String,
    /// Topic FQN this edge represents.
    pub topic: String,
    /// Publisher endpoint name on the source node.
    ///
    /// The counterpart of `sub_endpoint`, and the half that lets a
    /// traversal be attributed to a *path* rather than to a node: the
    /// path that produced this hop is the one whose `output` names this
    /// endpoint. Without it the graph can only say "some path of `from`
    /// published something", which is why the critical path used to
    /// charge every route the maximum over all of a node's paths.
    pub pub_endpoint: String,
    /// Subscriber endpoint name on the destination node.
    pub sub_endpoint: String,
    /// Worst-case transport latency for this hop (from topic).
    pub max_transport_ms: Option<f64>,
    /// True if the subscriber is `state: true` (polled, non-causal).
    /// State edges don't carry latency through the graph.
    pub is_state: bool,
}

/// One client-server pair: (service FQN, client `(node, endpoint)`, server
/// `(node, endpoint)`).
pub type ServiceLink = (String, (String, String), (String, String));

/// The global dataflow graph spanning all scopes in the merged index.
#[derive(Debug, Default, Clone)]
#[allow(dead_code)]
pub struct GlobalDataflowGraph {
    /// All nodes by FQN.
    pub nodes: HashMap<String, GlobalNode>,
    /// All edges (may have multiple between the same pair).
    pub edges: Vec<GlobalEdge>,
    /// Lookup: node FQN → indices into `edges` for outgoing edges.
    pub out_edges: HashMap<String, Vec<usize>>,
    /// Lookup: node FQN → indices into `edges` for incoming edges.
    pub in_edges: HashMap<String, Vec<usize>>,
    /// Lookup: topic FQN → set of publisher node FQNs.
    pub topic_publishers: HashMap<String, Vec<String>>,
    /// Lookup: topic FQN → set of subscriber node FQNs.
    pub topic_subscribers: HashMap<String, Vec<String>>,
    /// Lookup: topic FQN → `(node FQN, endpoint)` of every publisher (#0116).
    pub topic_pub_endpoints: HashMap<String, Vec<(String, String)>>,
    /// Lookup: topic FQN → `(node FQN, endpoint, sampled)` of every
    /// subscriber (#0116), whether or not the topic has a publisher.
    pub topic_sub_endpoints: HashMap<String, Vec<(String, String, bool)>>,
    /// The rate each topic is read at (design issue 65's read wait): the
    /// derived rate, else the written one (`consequence::effective_topic_rate`),
    /// absent where neither is known.
    pub topic_rate_hz: HashMap<String, f64>,
    /// Topic FQN -> its topic-level `qos:`, which a subscriber's own `qos:`
    /// overrides field by field (rlm `QosDecl::effective`): a QoS event
    /// trigger's detection time is the effective deadline or lease (K54).
    pub topic_qos: HashMap<String, ros_launch_manifest_types::QosDecl>,
    /// Every (service FQN, client `(node, endpoint)`, server `(node,
    /// endpoint)`) pair (rlm K51). Not edges: the route searches lower each
    /// to its path hops through rlm's one definition,
    /// `types::services::service_hops`, in [`build_path_graph_with`], so
    /// the node-level rules (cycles, ancestors) are unchanged.
    pub services: Vec<ServiceLink>,
}

impl GlobalDataflowGraph {
    /// The graph an event chain judged at `modes` routes over (rlm v0.3.59
    /// `in_mode`, autoware-contract #122): a node path that runs only at
    /// another value of a node-internal mode the chain fixes is left out, as
    /// a path that never runs in those executions. A mode the chain does not
    /// fix leaves every path in.
    pub fn running_in(&self, modes: &std::collections::BTreeMap<String, String>) -> Self {
        use ros_launch_manifest_types::EffectiveTrigger;
        let mut g = self.clone();
        for n in g.nodes.values_mut() {
            // Triggered by it or stating it in `reads:`. A timer path's
            // implicit read (no path names the input) is left out: the
            // timer runs in every mode it ran in before, so it never makes
            // an input idle, and counting it would hide one that is.
            let carried = |paths: &BTreeMap<String, PathDecl>, ep: &str| {
                paths.values().any(|p| {
                    p.reads.iter().any(|r| r == ep)
                        || matches!(p.effective_trigger(),
                            EffectiveTrigger::Input(eps) if eps.iter().any(|e| e == ep))
                })
            };
            let named: Vec<String> = n
                .subscribers
                .keys()
                .filter(|ep| carried(&n.paths, ep))
                .cloned()
                .collect();
            n.paths.retain(|_, p| p.runs_in(modes));
            for ep in named {
                if !carried(&n.paths, &ep) {
                    n.idle_inputs.insert(ep);
                }
            }
        }
        g
    }

    /// [`Self::paths_reading`] without the paths whose read of `ep` is a
    /// selector (register K56, `reads: [{ ep, selects }]`): the readers a
    /// route may pass through, since a selector carries none of its own
    /// content to the output (rlm derive's `paths_reading_content`).
    pub fn paths_reading_content(&self, node: &str, ep: &str) -> Vec<String> {
        self.nodes
            .get(node)
            .map(|n| {
                paths_reading_content(&n.paths, ep)
                    .into_iter()
                    .map(str::to_string)
                    .collect()
            })
            .unwrap_or_default()
    }

    /// The effective QoS of `node`'s subscription `ep`: its topic's `qos:`
    /// under its own (rlm `QosDecl::effective`).
    pub fn sub_qos(
        &self,
        node: &str,
        ep: &str,
        own: Option<&ros_launch_manifest_types::QosDecl>,
    ) -> ros_launch_manifest_types::QosDecl {
        let topic = self.topic_sub_endpoints.iter().find_map(|(t, subs)| {
            subs.iter()
                .any(|(n, e, _)| n == node && e == ep)
                .then_some(t)
        });
        ros_launch_manifest_types::QosDecl::effective(
            topic.and_then(|t| self.topic_qos.get(t)),
            own,
        )
    }

    /// The paths of `node` that read its sampled subscription `ep` (rlm
    /// `paths_reading`, design issue 65): the ones whose `reads:` names it,
    /// else the node's timer paths.
    pub fn paths_reading(&self, node: &str, ep: &str) -> Vec<String> {
        self.nodes
            .get(node)
            .map(|n| {
                ros_launch_manifest_types::paths_reading(&n.paths, ep)
                    .into_iter()
                    .map(str::to_string)
                    .collect()
            })
            .unwrap_or_default()
    }

    /// The topic subscriber endpoint `node`/`ep` takes from.
    fn topic_of_sub(&self, node: &str, ep: &str) -> Option<&str> {
        self.topic_sub_endpoints
            .iter()
            .find(|(_, subs)| subs.iter().any(|(n, e, _)| n == node && e == ep))
            .map(|(t, _)| t.as_str())
    }

    /// The largest release jitter among the timer paths that publish
    /// `topic`, `None` where none states one.
    fn producer_jitter_ms(&self, topic: &str) -> Option<f64> {
        self.topic_pub_endpoints
            .get(topic)?
            .iter()
            .filter_map(|(node, ep)| {
                let n = self.nodes.get(node)?;
                n.paths_producing(ep)
                    .into_iter()
                    .filter_map(|p| n.paths.get(p)?.timer_jitter()?.ms())
                    .reduce(f64::max)
            })
            .reduce(f64::max)
    }

    /// The wait a sampled read by `path` of `node` adds to a route (design
    /// issue 65, rlm `consequence::read_wait_ms`): the reader's next
    /// release. A timer reader waits its period plus jitter. An
    /// input-triggered reader waits for its trigger: the triggering
    /// subscription's `max_outage`, else the triggering topic's period plus
    /// its producer's jitter; over several inputs, the longest with `sync:`
    /// (all must arrive) and the shortest without (any releases it). `None`
    /// when the wait is unknown, never zero.
    pub fn read_wait_ms(&self, node: &str, path: &str) -> Option<f64> {
        use ros_launch_manifest_types::consequence::{ReaderRelease, read_wait_ms};
        let n = self.nodes.get(node)?;
        let decl = n.paths.get(path)?;
        match decl.effective_trigger() {
            ros_launch_manifest_types::EffectiveTrigger::Timer { rate_hz } => {
                read_wait_ms(ReaderRelease::Timer {
                    rate_hz,
                    jitter_ms: decl.timer_jitter().and_then(|j| j.ms()),
                })
            }
            ros_launch_manifest_types::EffectiveTrigger::Input(eps) => {
                let gaps: Vec<Option<f64>> = eps
                    .iter()
                    .map(|ep| {
                        let topic = self.topic_of_sub(node, ep);
                        read_wait_ms(ReaderRelease::Input {
                            max_outage_ms: n.subscribers.get(ep).and_then(|s| s.max_outage.ms()),
                            period_ms: topic
                                .and_then(|t| self.topic_rate_hz.get(t))
                                .filter(|hz| **hz > 0.0)
                                .map(|hz| 1000.0 / hz),
                            jitter_ms: topic.and_then(|t| self.producer_jitter_ms(t)),
                        })
                    })
                    .collect();
                if decl.sync.is_some() {
                    gaps.into_iter()
                        .collect::<Option<Vec<f64>>>()?
                        .into_iter()
                        .reduce(f64::max)
                } else {
                    gaps.into_iter().flatten().reduce(f64::min)
                }
            }
            _ => None,
        }
    }
}

/// Build a global dataflow graph from a merged `ManifestIndex`.
pub fn build_global_graph(index: &ManifestIndex) -> GlobalDataflowGraph {
    let mut graph = GlobalDataflowGraph::default();

    // Step 1: collect all nodes from all manifests, computing FQNs.
    //
    // Uses `manifest_loader::resolve_node_fqn` (not a locally re-derived
    // `scope.ns + bare_name`) so this graph's node keys agree with the
    // launch-dump-verified identity every other consumer
    // (`resolve_node_paths`/`resolve_topics`/`resolve_services`,
    // `causal_graph::build_export`) uses — see `ManifestIndex::node_identity`.
    for resolved in index.manifests.values() {
        for (node_name, node_decl) in &resolved.manifest.nodes {
            let fqn = super::manifest_loader::resolve_node_fqn(
                index,
                resolved.scope_id,
                &resolved.ns,
                node_name,
            );
            graph.nodes.insert(
                fqn.clone(),
                GlobalNode {
                    fqn,
                    scope_id: resolved.scope_id,
                    paths: node_decl.paths.clone(),
                    subscribers: node_decl.subscribers.clone(),
                    publishers: node_decl.publishers.clone(),
                    clients: node_decl.cli.clone(),
                    servers: node_decl.srv.clone(),
                    concurrency: node_decl.concurrency.clone(),
                    idle_inputs: Default::default(),
                },
            );
        }
    }

    // Step 1b: seed the vertices a contract never named (phase 76 + phase 77).
    //
    // The remap-derived graph supplies edges between nodes no manifest
    // declares. Without a vertex for them the edge is built and then dropped
    // by every consumer that asks `graph.nodes` whether the endpoint exists:
    // measured on Autoware with no contracts, 114 edges between 0 vertices.
    //
    // A derived vertex carries STRUCTURE ONLY -- no paths, no subscriber or
    // publisher properties, no concurrency -- so the rules that need a
    // declared cost still find nothing and report incomplete evidence, while
    // the rules that need only reachability (`causal-dag-global`, the
    // ancestor and route walks) finally have something to walk. A manifest
    // declaration always wins: this fills gaps, it never overwrites.
    for (fqn, scope_id) in &index.derived_nodes {
        graph
            .nodes
            .entry(fqn.clone())
            .or_insert_with(|| GlobalNode {
                fqn: fqn.clone(),
                scope_id: *scope_id,
                paths: Default::default(),
                subscribers: Default::default(),
                publishers: Default::default(),
                clients: Default::default(),
                servers: Default::default(),
                concurrency: None,
                idle_inputs: Default::default(),
            });
    }

    // Step 1c: the client-server pairs a route can cross (rlm K51).
    for (fqn, svc) in &index.services {
        for cli in &svc.clients {
            let Some(c) = split_endpoint_ref(cli) else {
                continue;
            };
            for srv in &svc.servers {
                if let Some(s) = split_endpoint_ref(srv) {
                    graph.services.push((fqn.clone(), c.clone(), s));
                }
            }
        }
    }

    // Step 2: build edges from merged topics.
    // Each topic has publishers and subscribers as endpoint FQNs
    // (e.g. "/perception/cropbox/output"). Extract the node FQN by
    // dropping the last segment (the endpoint name).
    for (topic_fqn, topic) in &index.topics {
        let pub_node_eps: Vec<(String, String)> = topic
            .publishers
            .iter()
            .filter_map(|ep_ref| split_endpoint_ref(ep_ref))
            .collect();
        // The endpoint REF is kept beside the split halves: it is the key
        // `TopicView::transport_ms` asks by, and reconstructing it from the
        // halves per edge would be an allocation for something we already
        // have.
        let sub_node_eps: Vec<(&str, String, String)> = topic
            .subscribers
            .iter()
            .filter_map(|ep_ref| {
                split_endpoint_ref(ep_ref).map(|(node, ep)| (ep_ref.as_str(), node, ep))
            })
            .collect();

        // The transport precedence -- a subscriber's own `max_transport`
        // first, the topic's as the fallback -- is the manifest crate's
        // `TopicView::transport_ms`, and this builds the view it is a method
        // on (play_launch issues #0042 and #0052). The resolver used to
        // compute the same precedence inline, which made one rule two
        // copies that agreed by discipline; the view needs no `SystemModel`
        // (it is four declared facts), so a graph built at LOAD time from a
        // `ManifestIndex` can call the same code the model-side derivation
        // does. Gate: `tests/tests/endpoint_transport.rs`.
        let topic_view = TopicView {
            publishers: topic.publishers.clone(),
            subscribers: topic.subscribers.clone(),
            sub_max_transport_ms: sub_node_eps
                .iter()
                .filter_map(|(ep_ref, sub_node, sub_ep)| {
                    let ms = graph
                        .nodes
                        .get(sub_node)?
                        .subscribers
                        .get(sub_ep)?
                        .max_transport
                        .ms()?;
                    Some((ep_ref.to_string(), ms))
                })
                .collect(),
        };

        // Index publishers/subscribers by topic for quick lookups.
        graph
            .topic_publishers
            .entry(topic_fqn.clone())
            .or_default()
            .extend(pub_node_eps.iter().map(|(n, _)| n.clone()));
        graph
            .topic_subscribers
            .entry(topic_fqn.clone())
            .or_default()
            .extend(sub_node_eps.iter().map(|(_, n, _)| n.clone()));
        graph
            .topic_pub_endpoints
            .entry(topic_fqn.clone())
            .or_default()
            .extend(pub_node_eps.iter().cloned());
        let sub_eps: Vec<(String, String, bool)> = sub_node_eps
            .iter()
            .map(|(_, n, ep)| {
                let sampled = graph
                    .nodes
                    .get(n)
                    .and_then(|node| node.subscribers.get(ep))
                    .and_then(|p| p.state)
                    .unwrap_or(false);
                (n.clone(), ep.clone(), sampled)
            })
            .collect();
        graph
            .topic_sub_endpoints
            .entry(topic_fqn.clone())
            .or_default()
            .extend(sub_eps);

        // Create one edge per (pub, sub) pair.
        for (pub_node, pub_ep) in &pub_node_eps {
            for (sub_ref, sub_node, sub_ep) in &sub_node_eps {
                let sub_props = graph
                    .nodes
                    .get(sub_node)
                    .and_then(|n| n.subscribers.get(sub_ep));
                let is_state = sub_props.and_then(|p| p.state).unwrap_or(false);
                // Issue #44's per-subscriber transport, applied by the one
                // implementation of it (see `topic_view` above): the same
                // ROS topic can have heterogeneous transport across
                // subscribers (intra-process ~0ms vs cross-network ~10ms),
                // so the subscriber's own value wins where it declared one
                // and the topic's applies otherwise; an undeclared hop
                // contributes 0 downstream.
                let max_transport_ms = topic_view.transport_ms(sub_ref);

                let edge = GlobalEdge {
                    from: pub_node.clone(),
                    to: sub_node.clone(),
                    topic: topic_fqn.clone(),
                    pub_endpoint: pub_ep.clone(),
                    sub_endpoint: sub_ep.clone(),
                    max_transport_ms,
                    is_state,
                };
                let idx = graph.edges.len();
                graph
                    .out_edges
                    .entry(pub_node.clone())
                    .or_default()
                    .push(idx);
                graph
                    .in_edges
                    .entry(sub_node.clone())
                    .or_default()
                    .push(idx);
                graph.edges.push(edge);
            }
        }
    }

    // The rate each topic is read at, for a sampled read's wait (design
    // issue 65). Derived over the graph just built, the written rate only
    // where nothing derives one.
    let derived = derive_topic_rates(index, &graph);
    graph.topic_rate_hz = index
        .topics
        .iter()
        .filter_map(|(fqn, t)| {
            ros_launch_manifest_types::consequence::effective_topic_rate(
                derived.get(fqn),
                t.rate_hz,
            )
            .map(|hz| (fqn.clone(), hz))
        })
        .collect();
    graph.topic_qos = index
        .topics
        .iter()
        .filter_map(|(fqn, t)| Some((fqn.clone(), t.qos.clone()?)))
        .collect();

    graph
}

/// rlm's `paths_reading` over `paths`, less the paths whose read of `ep` is
/// a selector (register K56): a route passes only through a read that
/// carries content.
pub fn paths_reading_content<'a>(paths: &'a BTreeMap<String, PathDecl>, ep: &str) -> Vec<&'a str> {
    ros_launch_manifest_types::paths_reading(paths, ep)
        .into_iter()
        .filter(|n| !paths[*n].selects.contains_key(ep))
        .collect()
}

/// Split an endpoint FQN like `/ns/node/endpoint` into `(node_fqn, endpoint_name)`.
/// Returns `None` if the ref has no `/` separator.
fn split_endpoint_ref(ep_ref: &str) -> Option<(String, String)> {
    let pos = ep_ref.rfind('/')?;
    let node = &ep_ref[..pos];
    let ep = &ep_ref[pos + 1..];
    if node.is_empty() || ep.is_empty() {
        return None;
    }
    Some((node.to_string(), ep.to_string()))
}

// ── Phase 35.2: subgraph extraction ──

/// A view of the global graph restricted to a scope subtree.
#[derive(Debug)]
#[allow(dead_code)]
pub struct ScopeSubgraph<'a> {
    pub graph: &'a GlobalDataflowGraph,
    /// Set of scope IDs in the subtree (the scope itself + all descendants).
    pub scope_subtree: HashSet<usize>,
    /// Source node FQNs (publishers of the path's input topics
    /// that are in the subtree).
    pub sources: Vec<String>,
    /// Sink node FQNs (subscribers of the path's output topics
    /// that are in the subtree).
    pub sinks: Vec<String>,
    /// The PATHS of the source nodes a route may start at (#0116): the ones
    /// that publish an input topic, the ones it triggers, and, for an input
    /// a node samples, that node's timer paths (rlm's `sampled`: "the node
    /// caches the message and a timer path reads it"). `None`: every path
    /// of a source node, the node-level reading.
    pub source_paths: Option<HashSet<(String, Option<String>)>>,
    /// The PATHS of the sink nodes a route may end at (#0116): the ones that
    /// publish an output topic. `None`: every path of a sink node.
    pub sink_paths: Option<HashSet<(String, Option<String>)>>,
    /// The paths that publish an input topic inside the subtree
    /// (autoware-contract #86). An event chain runs from the publication of
    /// its input, so such a path is the chain's stimulus: the route starts
    /// at its output and it is charged nothing, neither its period nor its
    /// execution, which both come before the stimulus. Empty: no path is
    /// a stimulus, and a source is charged its traversal.
    pub stimulus_paths: HashSet<(String, Option<String>)>,
    /// Input-triggered paths that read a sampled chain input (design issue
    /// 65): a route starting there waits for the path's next release first,
    /// `GlobalDataflowGraph::read_wait_ms`. `None`: the wait is unknown.
    pub start_wait: HashMap<(String, Option<String>), Option<f64>>,
    /// What a route that starts at one of `source_paths` has already spent:
    /// the transport of an input published inside the subtree, where the
    /// chain starts at the publication and this path's hop from it is not an
    /// edge (a cached input). 0 where absent (rlm v0.3.65, play_launch issue
    /// 0140).
    pub source_delay: HashMap<(String, Option<String>), f64>,
    /// The chain states a feedback loop: its one input topic is its one
    /// output (rlm docs/design/feedback-loops.md). Routed by [`loop_route`].
    pub is_loop: bool,
}

#[allow(dead_code)]
impl<'a> ScopeSubgraph<'a> {
    /// Returns true if the node is in the scope subtree.
    pub fn contains_node(&self, node_fqn: &str) -> bool {
        self.graph
            .nodes
            .get(node_fqn)
            .map(|n| self.scope_subtree.contains(&n.scope_id))
            .unwrap_or(false)
    }

    /// Returns the outgoing edges from a node that stay within the
    /// scope subtree (and are not state-only edges).
    pub fn out_causal_edges(&self, node_fqn: &str) -> Vec<&GlobalEdge> {
        self.graph
            .out_edges
            .get(node_fqn)
            .map(|indices| {
                indices
                    .iter()
                    .map(|i| &self.graph.edges[*i])
                    .filter(|e| !e.is_state && self.contains_node(&e.to))
                    .collect()
            })
            .unwrap_or_default()
    }
}

/// Compute the set of all scopes in `root_scope_id`'s subtree (root + descendants).
/// Uses `index.scope_parents` (which maps each scope to its parent).
pub fn subtree_scope_ids(index: &ManifestIndex, root_scope_id: usize) -> HashSet<usize> {
    // Build a child→parent index, then walk descendants.
    let mut subtree = HashSet::new();
    subtree.insert(root_scope_id);

    // Repeatedly add scopes whose parent is already in the set, until fixed point.
    // O(n^2) but n is small (hundreds at most).
    loop {
        let before = subtree.len();
        for (scope_id, parent) in &index.scope_parents {
            if let Some(parent_id) = parent
                && subtree.contains(parent_id)
            {
                subtree.insert(*scope_id);
            }
        }
        if subtree.len() == before {
            break;
        }
    }
    subtree
}

/// Extract the subgraph relevant to a scope path, identifying source
/// and sink nodes from the path's resolved input and output topics.
pub fn subgraph_for_scope_path<'a>(
    graph: &'a GlobalDataflowGraph,
    scope_subtree: HashSet<usize>,
    input_topics: &[String],
    output_topics: &[String],
) -> ScopeSubgraph<'a> {
    let in_subtree = |node_fqn: &str| -> bool {
        graph
            .nodes
            .get(node_fqn)
            .map(|n| scope_subtree.contains(&n.scope_id))
            .unwrap_or(false)
    };

    let mut sources = Vec::new();
    for topic in input_topics {
        if let Some(pubs) = graph.topic_publishers.get(topic) {
            for pub_node in pubs {
                if in_subtree(pub_node) && !sources.contains(pub_node) {
                    sources.push(pub_node.clone());
                }
            }
        }
        // Also include subscribers of the input topic — they're the
        // first nodes inside the scope to receive the data.
        if let Some(subs) = graph.topic_subscribers.get(topic) {
            for sub_node in subs {
                if in_subtree(sub_node) && !sources.contains(sub_node) {
                    sources.push(sub_node.clone());
                }
            }
        }
    }

    let mut sinks = Vec::new();
    for topic in output_topics {
        if let Some(pubs) = graph.topic_publishers.get(topic) {
            for pub_node in pubs {
                if in_subtree(pub_node) && !sinks.contains(pub_node) {
                    sinks.push(pub_node.clone());
                }
            }
        }
    }

    // #0116: the ends are PATHS. The DP below runs over paths, and a node
    // that is a source or a sink also has paths that neither read the input
    // nor publish the output: vehicle_cmd_gate's 10 Hz status timer is
    // neither, and as both ends of the odometry-to-command chain it charged
    // the chain 200 ms for a route that does not exist. A node a hop reaches
    // through no declared path keeps its fallback vertex, `None`, as
    // `build_path_graph_with` does.
    let paths_or_fallback = |node: &str, matching: &dyn Fn(&str, &PathDecl) -> bool| {
        let Some(n) = graph.nodes.get(node) else {
            return Vec::new();
        };
        let hit: Vec<(String, Option<String>)> = n
            .paths
            .iter()
            .filter(|(name, p)| matching(name, p))
            .map(|(name, _)| (node.to_string(), Some(name.clone())))
            .collect();
        // rlm v0.3.45 (`derive/src/graph.rs`, the same rule): the fallback
        // vertex is an end too, and where no declared path accounts for the
        // end every path of the node may be it, the node-level reading.
        let mut ends = if hit.is_empty() {
            n.paths
                .keys()
                .map(|name| (node.to_string(), Some(name.clone())))
                .collect()
        } else {
            hit
        };
        ends.push((node.to_string(), None));
        ends
    };
    let produces = |ep: &str| {
        let ep = ep.to_string();
        move |_: &str, p: &PathDecl| p.output.contains(&ep)
    };
    let mut source_paths: HashSet<(String, Option<String>)> = HashSet::new();
    let mut stimulus_paths: HashSet<(String, Option<String>)> = HashSet::new();
    let mut start_wait: HashMap<(String, Option<String>), Option<f64>> = HashMap::new();
    let mut source_delay: HashMap<(String, Option<String>), f64> = HashMap::new();
    for topic in input_topics {
        // An input published inside the subtree starts the chain at that
        // publication. A subscriber it triggers is then reached over its
        // link, not a second start: as one, it let an earliest chain skip
        // the link (issue 0140, rlm v0.3.65). A cached input is still a
        // start, since its read is no edge of the triggered search, and
        // begins with its link's transport.
        let published_inside = graph
            .topic_pub_endpoints
            .get(topic)
            .into_iter()
            .flatten()
            .any(|(node, _)| in_subtree(node));
        for (node, ep) in graph.topic_pub_endpoints.get(topic).into_iter().flatten() {
            if in_subtree(node) {
                let ends = paths_or_fallback(node, &produces(ep));
                stimulus_paths.extend(ends.iter().cloned());
                source_paths.extend(ends);
            }
        }
        for (node, ep, sampled) in graph.topic_sub_endpoints.get(topic).into_iter().flatten() {
            if !in_subtree(node) {
                continue;
            }
            // A subscription no path running in the chain's modes carries
            // starts nothing in those executions.
            if graph
                .nodes
                .get(node)
                .is_some_and(|n| n.idle_inputs.contains(ep))
            {
                continue;
            }
            let triggered = graph
                .nodes
                .get(node)
                .is_some_and(|n| !n.paths_consuming(ep).is_empty());
            if published_inside && !*sampled && triggered {
                continue;
            }
            // A sampled input starts at the paths that read it (design
            // issue 65: `reads:`, else the node's timer paths), and an
            // input-triggered reader is reached only at its next release.
            let readers = if *sampled {
                graph.paths_reading_content(node, ep)
            } else {
                Vec::new()
            };
            // A path the input triggers is a start too, sampled or not: a
            // storing callback is an ordinary triggered path (RFC-0155 D3).
            let reads = |name: &str, p: &PathDecl| match p.effective_trigger() {
                EffectiveTrigger::Input(eps) if eps.iter().any(|e| e == ep) => true,
                _ => *sampled && readers.iter().any(|r| r == name),
            };
            let ends = paths_or_fallback(node, &reads);
            if *sampled {
                for v in &ends {
                    if let Some(path) = &v.1
                        && graph
                            .nodes
                            .get(node)
                            .and_then(|n| n.paths.get(path))
                            .is_some_and(|p| {
                                // A reader released by another input waits
                                // for that input; a path this input
                                // triggers does not wait.
                                matches!(
                                    p.effective_trigger(),
                                    EffectiveTrigger::Input(ref eps) if !eps.iter().any(|e| e == ep)
                                )
                            })
                    {
                        start_wait.insert(v.clone(), graph.read_wait_ms(node, path));
                    }
                }
            }
            if published_inside {
                let delay = graph
                    .edges
                    .iter()
                    .filter(|e| e.topic == *topic && e.to == *node && e.sub_endpoint == *ep)
                    .filter_map(|e| e.max_transport_ms)
                    .fold(0.0_f64, f64::max);
                for v in &ends {
                    let d = source_delay.entry(v.clone()).or_insert(delay);
                    *d = d.max(delay);
                }
            }
            source_paths.extend(ends);
        }
    }
    let mut sink_paths: HashSet<(String, Option<String>)> = HashSet::new();
    for topic in output_topics {
        for (node, ep) in graph.topic_pub_endpoints.get(topic).into_iter().flatten() {
            if in_subtree(node) {
                sink_paths.extend(paths_or_fallback(node, &produces(ep)));
            }
        }
    }

    ScopeSubgraph {
        graph,
        scope_subtree,
        sources,
        sinks,
        source_paths: Some(source_paths),
        sink_paths: Some(sink_paths),
        stimulus_paths,
        start_wait,
        source_delay,
        is_loop: input_topics.len() == 1 && input_topics == output_topics,
    }
}

// ── Phase 35.3: critical-path latency computation ──

/// A critical path through the dataflow subgraph from a source to a sink.
#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct CriticalPath {
    /// Total worst-case latency (ms) along the path.
    pub total_ms: f64,
    /// Node FQNs visited in order, source first, sink last.
    pub nodes: Vec<String>,
    /// The `(node, path)` pairs the route actually traverses, source first.
    ///
    /// `nodes` collapses these to node names for the diagnostic text; rules
    /// that need to know WHICH path was crossed — exclusion blocking, per-path
    /// cost attribution — read this.
    pub vertices: Vec<(String, Option<String>)>,
    /// The sampling each of `vertices` charged, in ms, same order: its own
    /// clock boundary (a timer path's period and release jitter) plus a
    /// sampled read's wait on the hop into it. Sums to `sampling_cost_ms`.
    /// Display only: [`CriticalPath::route_label`] names it per step, so a
    /// reported route says where its sampling term was charged (#224).
    pub vertex_sampling_ms: Vec<f64>,
    /// The part of `total_ms` contributed by clock boundaries on this route —
    /// one period per timer-triggered path crossed.
    ///
    /// Reported separately because it is the part **no scheduling assignment
    /// can remove**: `exec` is work that a higher priority can shorten, a
    /// sampling period is a wait that it cannot. Same split
    /// `chain-sampling-feasibility` makes for chains.
    pub sampling_cost_ms: f64,
    /// Input-triggered paths on the route that read a sampled input and
    /// whose wait for their trigger is unknown (design issue 65): no
    /// `max_outage` on the trigger and no rate for its topic. Charged
    /// nothing in `total_ms`, and named, since absent is not zero.
    pub unknown_reads: Vec<String>,
    /// Everything `total_ms` was decided over, the losing branches included.
    pub decided: Decided,
}

impl CriticalPath {
    /// The route as the chain diagnostics print it: every `node/path` the
    /// route traverses, source first, each with the sampling it charged
    /// (`(+X.XXms sampling)`), joined by ` → `. A vertex no declared path
    /// accounts for prints as its node alone. Several vertices of one node
    /// are each named, since each is charged (#224): `nodes` collapses them
    /// and dropped the steps a reader needs to audit the total.
    pub fn route_label(&self) -> String {
        self.vertices
            .iter()
            .enumerate()
            .map(|(i, (node, path))| {
                let step = match path {
                    Some(p) => format!("{node}/{p}"),
                    None => node.clone(),
                };
                match self.vertex_sampling_ms.get(i) {
                    Some(ms) if *ms > 0.0 => format!("{step} (+{ms:.2}ms sampling)"),
                    _ => step,
                }
            })
            .collect::<Vec<_>>()
            .join(" → ")
    }
}

/// What a route's total depends on. A step with an unstated cost is read as
/// 0 by the search, so it can lose to a stated one and still be the longer:
/// whoever calls the total a bound must look here, not only at the route.
#[derive(Debug, Clone, Default)]
pub struct Decided {
    pub vertices: Vec<(String, Option<String>)>,
    /// `(from, to)` node FQNs of each hop.
    pub hops: Vec<(String, String)>,
    /// As [`CriticalPath::unknown_reads`], on every branch.
    pub unknown_reads: Vec<String>,
}

/// Which of a vertex's two instants an arrival comes through (rlm derive's
/// `longest_or_first`, v0.3.65): the FIRST output that reflects the input,
/// or the LAST, after which every output does.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Which {
    First = 0,
    Last = 1,
}

/// A vertex's arrival, and the vertex it came from, through that one's first
/// output or its last.
#[derive(Clone, Copy, Debug)]
struct Arrival {
    ms: f64,
    from: Option<(usize, Which)>,
}

/// How a vertex's FIRST instant was reached, for [`Decided`]: from a start,
/// over one edge, or through a cache, where every writer of that
/// subscription counts.
#[derive(Clone, Debug)]
enum Way {
    Start,
    Edge(usize),
    Cache(String),
}

fn later(a: Option<Arrival>, b: Arrival) -> Option<Arrival> {
    match a {
        Some(a) if a.ms >= b.ms => Some(a),
        _ => Some(b),
    }
}

/// What [`longest_or_first`] searches over.
struct Search<'a> {
    sg: &'a ScopeSubgraph<'a>,
    route: ChainRoute,
    vertices: &'a [PathVertex],
    edges: &'a [(usize, usize, f64)],
    /// For each edge, the subscription whose cache it reads, `None` for a
    /// triggering hop.
    caches: &'a [Option<String>],
    /// Where a route may start, and what it has spent before the vertex's
    /// own cost: a cached input's link, an input-triggered reader's wait.
    start: &'a [Option<f64>],
    /// A stimulus (or a feedback loop's source copy): both instants are its
    /// start, and nothing before it is the chain's.
    fixed: &'a [bool],
    ends: &'a [usize],
    /// A sampled read's wait for an input-triggered reader, by edge
    /// `(from, to)`; `Some(None)` is a wait that is unknown.
    waits: &'a HashMap<(usize, usize), Option<f64>>,
    /// The same wait at a route's start.
    start_wait: &'a dyn Fn(usize) -> Option<Option<f64>>,
}

/// Why [`longest_or_first`] found no route.
enum RouteError {
    Cycle,
    NoRoute,
}

/// The forward DP every chain is routed by, rlm derive's rule of the same
/// name (rlm #71, v0.3.65). Each vertex has two instants: when it first puts
/// out something that reflects the input, and when everything it puts out
/// from then on does.
///
/// - The last is the largest over every way in, and is all a latest route
///   needs.
/// - The first is the smallest where the ways in are alternatives, and the
///   largest at a `sync:` path, which waits for its matched set.
/// - **A value read from a cache counts from the last instant of what wrote
///   it, not the first.** Until every branch upstream has caught up, one of
///   them can overwrite the new value with one made from an older input, and
///   the reader finds that one. This holds wherever the branches met, also
///   before the cached topic. A hop no declared path accounts for (the
///   fallback vertex) may be such a read, so it is treated as one.
/// - A path that reads two caches uses both values, so the first to be ready
///   counts between two subscriptions, and the last writer within one.
///
/// The last instant is right only if each hop and path keeps the order of
/// what passes through it, and nothing off the route writes the cache; no
/// contract key states either (rlm #72).
fn longest_or_first(s: &Search) -> Result<CriticalPath, RouteError> {
    let n = s.vertices.len();
    let order = topo_sort_paths(n, s.edges).ok_or(RouteError::Cycle)?;
    let mut incoming: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (e, &(_, b, _)) in s.edges.iter().enumerate() {
        incoming[b].push(e);
    }
    let mut out: Vec<[Option<Arrival>; 2]> = vec![[None; 2]; n];
    let mut first_way: Vec<Option<Way>> = vec![None; n];
    for &v in &order {
        let begin = s.start[v].map(|ms| Arrival { ms, from: None });
        if s.fixed[v] {
            out[v] = [begin; 2];
            first_way[v] = begin.map(|_| Way::Start);
            continue;
        }
        let (fqn, path) = &s.vertices[v];
        let cost =
            s.sg.graph
                .nodes
                .get(fqn)
                .map(|node| node.traversal_latency_ms(path.as_deref()))
                .unwrap_or(0.0);
        let sync = synchronises(s.sg, &s.vertices[v]);
        let mut last: Option<Arrival> = None;
        let mut ways: Vec<(Arrival, Way)> = Vec::new();
        let mut cached: std::collections::BTreeMap<String, Option<Arrival>> =
            std::collections::BTreeMap::new();
        for &e in &incoming[v] {
            let (pred, _, transport) = s.edges[e];
            let via = |which: Which| {
                out[pred][which as usize].map(|a| Arrival {
                    ms: a.ms + transport,
                    from: Some((pred, which)),
                })
            };
            let (Some(first_in), Some(last_in)) = (via(Which::First), via(Which::Last)) else {
                continue;
            };
            last = later(last, last_in);
            match (&s.caches[e], path) {
                (Some(sub), _) => {
                    let c = cached.entry(sub.clone()).or_default();
                    *c = later(*c, last_in);
                }
                (None, None) => {
                    let c = cached.entry(String::new()).or_default();
                    *c = later(*c, last_in);
                }
                (None, Some(_)) => ways.push((first_in, Way::Edge(e))),
            }
        }
        ways.extend(
            cached
                .into_iter()
                .filter_map(|(k, a)| a.map(|a| (a, Way::Cache(k)))),
        );
        let mut first: Option<(Arrival, Way)> = None;
        for (a, w) in ways {
            let keep = first
                .as_ref()
                .is_some_and(|(f, _)| if sync { f.ms >= a.ms } else { f.ms <= a.ms });
            if !keep {
                first = Some((a, w));
            }
        }
        // A source may start the route but must not truncate one: when the
        // input also comes from upstream, "nothing upstream" would drop the
        // hop that produced its data. An arrival that adds nothing (from the
        // stimulus, at no transport) still joins the route, so the stimulus
        // stays on it and is ranked.
        if let Some(b) = begin {
            last = Some(match last {
                Some(l) if l.ms >= b.ms => l,
                _ => b,
            });
            let joins = first
                .as_ref()
                .is_some_and(|(f, _)| (sync && f.ms >= b.ms) || (!sync && f.ms <= b.ms));
            if !joins {
                first = Some((b, Way::Start));
            }
        }
        let (first, way) = match first {
            Some((a, w)) => (Some(a), Some(w)),
            None => (None, None),
        };
        first_way[v] = way;
        out[v] = [first, last].map(|a| {
            a.map(|a| Arrival {
                ms: a.ms + cost,
                from: a.from,
            })
        });
    }

    let which = match s.route {
        ChainRoute::Latest => Which::Last,
        ChainRoute::Earliest => Which::First,
    };
    let mut best: Option<(usize, f64)> = None;
    for &v in s.ends {
        let Some(a) = out[v][which as usize] else {
            continue;
        };
        if best.is_none_or(|(_, b)| match s.route {
            ChainRoute::Latest => a.ms > b,
            ChainRoute::Earliest => a.ms < b,
        }) {
            best = Some((v, a.ms));
        }
    }
    let (sink, total_ms) = best.ok_or(RouteError::NoRoute)?;

    // What the total was decided over: every way in where the slowest
    // counts (a last instant, a `sync:` path, every writer of a cache), the
    // chosen one where the first does (it bounds the first arrival whatever
    // the others cost).
    let wait_of = |p: Option<usize>, v: usize| match p {
        Some(p) => s.waits.get(&(p, v)).copied(),
        None => (s.start_wait)(v),
    };
    let mut decided = Decided::default();
    let mut seen = vec![[false; 2]; n];
    let mut named = vec![false; n];
    let mut stack: Vec<(usize, Which)> = match s.route {
        ChainRoute::Latest => s.ends.iter().map(|&v| (v, Which::Last)).collect(),
        ChainRoute::Earliest => vec![(sink, Which::First)],
    };
    while let Some((v, w)) = stack.pop() {
        if out[v][w as usize].is_none() || std::mem::replace(&mut seen[v][w as usize], true) {
            continue;
        }
        if !std::mem::replace(&mut named[v], true) {
            decided.vertices.push(s.vertices[v].clone());
        }
        if s.fixed[v] {
            continue;
        }
        let cache_of = |e: usize| -> Option<String> {
            match (&s.caches[e], &s.vertices[v].1) {
                (Some(sub), _) => Some(sub.clone()),
                (None, None) => Some(String::new()),
                (None, Some(_)) => None,
            }
        };
        let every = |pick: &dyn Fn(usize) -> Option<Which>| -> Vec<(Option<usize>, Which)> {
            let mut from: Vec<(Option<usize>, Which)> = incoming[v]
                .iter()
                .filter_map(|&e| {
                    let p = s.edges[e].0;
                    let which = pick(e)?;
                    out[p][which as usize].map(|_| (Some(p), which))
                })
                .collect();
            if s.start[v].is_some() {
                from.push((None, w));
            }
            from
        };
        let from: Vec<(Option<usize>, Which)> = match w {
            Which::Last => every(&|_| Some(Which::Last)),
            Which::First if synchronises(s.sg, &s.vertices[v]) => every(&|e| {
                Some(if cache_of(e).is_some() {
                    Which::Last
                } else {
                    Which::First
                })
            }),
            Which::First => match &first_way[v] {
                Some(Way::Start) | None => vec![(None, w)],
                Some(Way::Edge(e)) => vec![(Some(s.edges[*e].0), Which::First)],
                Some(Way::Cache(k)) => incoming[v]
                    .iter()
                    .filter(|&&e| cache_of(e).as_deref() == Some(k.as_str()))
                    .filter_map(|&e| {
                        let p = s.edges[e].0;
                        out[p][Which::Last as usize].map(|_| (Some(p), Which::Last))
                    })
                    .collect(),
            },
        };
        for (p, which) in from {
            if wait_of(p, v) == Some(None) {
                let (node, path) = &s.vertices[v];
                decided
                    .unknown_reads
                    .push(format!("{node}/{}", path.as_deref().unwrap_or("?")));
            }
            if let Some(p) = p {
                decided
                    .hops
                    .push((s.vertices[p].0.clone(), s.vertices[v].0.clone()));
                stack.push((p, which));
            }
        }
    }

    // Walk back to the start, reporting NODE names: several consecutive
    // vertices can belong to one node, and the diagnostic speaks in nodes.
    // The sampling term is summed over the same walk, so it is the sampling
    // cost of the winning route alone.
    let mut nodes: Vec<String> = Vec::new();
    let mut traversed: Vec<PathVertex> = Vec::new();
    let mut vertex_sampling_ms: Vec<f64> = Vec::new();
    let mut sampling_cost_ms = 0.0_f64;
    let mut unknown_reads: Vec<String> = Vec::new();
    let mut cur = Some((sink, which));
    while let Some((v, w)) = cur {
        let (name, path_name) = &s.vertices[v];
        traversed.push((name.clone(), path_name.clone()));
        let prev = out[v][w as usize].and_then(|a| a.from);
        let mut here = 0.0_f64;
        // A sampled read's wait for an input-triggered reader: on the edge
        // that reached it, or, at the route's start, before it.
        match wait_of(prev.map(|(p, _)| p), v) {
            Some(Some(ms)) => here += ms,
            Some(None) => {
                unknown_reads.push(format!("{name}/{}", path_name.as_deref().unwrap_or("?")))
            }
            None => {}
        }
        if !s.fixed[v] {
            here +=
                s.sg.graph
                    .nodes
                    .get(name)
                    .map(|node| node.sampling_cost_ms(path_name.as_deref()))
                    .unwrap_or(0.0);
        }
        sampling_cost_ms += here;
        vertex_sampling_ms.push(here);
        if nodes.last() != Some(name) {
            nodes.push(name.clone());
        }
        cur = prev;
    }
    nodes.reverse();
    traversed.reverse();
    vertex_sampling_ms.reverse();
    unknown_reads.reverse();
    Ok(CriticalPath {
        total_ms,
        nodes,
        vertices: traversed,
        vertex_sampling_ms,
        sampling_cost_ms,
        unknown_reads,
        decided,
    })
}

/// A vertex of the PATH-level dataflow graph: one declared path of one node.
///
/// `None` for the path name means "this node, reached by a traversal that no
/// declared path accounts for" — the fallback that preserves the old node-wide
/// cost rather than inventing a cheaper one.
type PathVertex = (String, Option<String>);

/// An edge of the path graph: `(from, to, transport_ms)`.
type PathEdge = (usize, usize, f64);

/// A hop before indexing: its two vertices, transport, the subscription
/// whose cache it reads, and a sampled read's wait.
type RawPathEdge = (
    PathVertex,
    PathVertex,
    f64,
    Option<String>,
    Option<Option<f64>>,
);

/// [`build_path_graph_with`]'s answer: vertices, edges, for each edge the
/// subscription whose cache it reads, and the sampled reads' waits by edge.
type PathGraph = (
    Vec<PathVertex>,
    Vec<PathEdge>,
    Vec<Option<String>>,
    HashMap<(usize, usize), Option<f64>>,
);

/// Lower a node-level subgraph to path granularity.
///
/// The facts a contract declares are per PATH — `trigger`, `output` and
/// `max_latency` all live on `PathDecl` — while the dataflow graph is keyed by
/// node. A node with two causal outputs (one image in, boxes and masks out at
/// different costs) cannot be represented at node granularity at all: there is
/// one vertex and two answers. So the DP runs here instead, where a vertex is a
/// path and an edge joins the path that PUBLISHED a topic to the path whose
/// trigger CONSUMES it.
///
/// Returns the vertex list (deterministically ordered) and the edges as
/// `(from_index, to_index, transport_ms)`.
///
/// With `sampled`, also the hops into a sampled
/// (`state: true`) subscriber: each lands on the timer paths of the node
/// that read it on their tick (#47). The third list names, for those
/// edges, the subscription whose cache is read.
fn build_path_graph_with(sg: &ScopeSubgraph, sampled: bool) -> PathGraph {
    use std::collections::BTreeSet;

    let mut vset: BTreeSet<PathVertex> = BTreeSet::new();
    for (fqn, node) in &sg.graph.nodes {
        if !sg.contains_node(fqn) {
            continue;
        }
        if node.paths.is_empty() {
            vset.insert((fqn.clone(), None));
        } else {
            for name in node.paths.keys() {
                vset.insert((fqn.clone(), Some(name.clone())));
            }
        }
    }

    // Resolve each node-level hop into the path pair(s) it actually connects.
    // The fifth field is a sampled read's wait for an input-triggered
    // reader's next release (a timer reader's period is its own vertex's);
    // `Some(None)` is a wait that is unknown.
    let mut raw: Vec<RawPathEdge> = Vec::new();
    for edge in &sg.graph.edges {
        if !sg.contains_node(&edge.from) || !sg.contains_node(&edge.to) {
            continue;
        }
        let (Some(from_node), Some(to_node)) =
            (sg.graph.nodes.get(&edge.from), sg.graph.nodes.get(&edge.to))
        else {
            continue;
        };

        // A hop no path claims still has to go somewhere: it lands on the
        // node's fallback vertex, which charges the node-wide maximum.
        let producers: Vec<Option<String>> = {
            let p = from_node.paths_producing(&edge.pub_endpoint);
            if p.is_empty() {
                vec![None]
            } else {
                p.into_iter().map(|s| Some(s.to_string())).collect()
            }
        };
        // A sampled subscription's TRIGGERED consumers (a callback that
        // stores the message, and may publish) are ordinary triggering hops,
        // in the nominal route like any (RFC-0155 D3 as amended 2026-12-18;
        // rlm derive's `build_path_graph` does the same). Only the reads
        // through the cache (design issue 65: the paths that `reads:` it,
        // else the node's timer paths) are sampled hops, taken in the
        // sampled search.
        let triggered: Vec<Option<String>> = if edge.is_state {
            to_node
                .paths_consuming(&edge.sub_endpoint)
                .into_iter()
                .map(|s| Some(s.to_string()))
                .collect()
        } else {
            let c = to_node.paths_consuming(&edge.sub_endpoint);
            if c.is_empty() && to_node.idle_inputs.contains(&edge.sub_endpoint) {
                Vec::new()
            } else if c.is_empty() {
                vec![None]
            } else {
                c.into_iter().map(|s| Some(s.to_string())).collect()
            }
        };
        let read: Vec<Option<String>> = if edge.is_state && sampled {
            let c = paths_reading_content(&to_node.paths, &edge.sub_endpoint);
            let c: Vec<Option<String>> = c
                .into_iter()
                .filter(|r| !triggered.iter().any(|t| t.as_deref() == Some(r)))
                .map(|s| Some(s.to_string()))
                .collect();
            // A node whose every reader of the input is a selector (K56)
            // states that nothing carries it on: no hop, where a node that
            // states no reader at all is still entered at node level.
            let selectors_only =
                !ros_launch_manifest_types::paths_reading(&to_node.paths, &edge.sub_endpoint)
                    .is_empty();
            let idle = to_node.idle_inputs.contains(&edge.sub_endpoint);
            if c.is_empty() && triggered.is_empty() && !selectors_only && !idle {
                vec![None]
            } else {
                c
            }
        } else {
            Vec::new()
        };

        let transport = edge.max_transport_ms.unwrap_or(0.0);
        for p in &producers {
            for c in &triggered {
                let a = (edge.from.clone(), p.clone());
                let b = (edge.to.clone(), c.clone());
                vset.insert(a.clone());
                vset.insert(b.clone());
                raw.push((a, b, transport, None, None));
            }
        }
        let consumers = read;
        for p in &producers {
            for c in &consumers {
                let wait = c.as_deref().filter(|_| edge.is_state).and_then(|c| {
                    let input = to_node.paths.get(c).is_some_and(|d| {
                        matches!(
                            d.effective_trigger(),
                            ros_launch_manifest_types::EffectiveTrigger::Input(_)
                        )
                    });
                    input.then(|| sg.graph.read_wait_ms(&edge.to, c))
                });
                let a = (edge.from.clone(), p.clone());
                let b = (edge.to.clone(), c.clone());
                vset.insert(a.clone());
                vset.insert(b.clone());
                raw.push((
                    a,
                    b,
                    transport + wait.flatten().unwrap_or(0.0),
                    edge.is_state.then(|| edge.sub_endpoint.clone()),
                    wait,
                ));
            }
        }
    }

    // A service call is a hop too (rlm K51, rlm derive's
    // `build_path_graph_with`): the path pairs come from the one shared
    // definition. A request no path is triggered by is latched and read
    // like a sampled subscription, a hop of the sampled search only; the
    // response returns to a client path triggered by it.
    for (_, (cn, cep), (sn, sep)) in &sg.graph.services {
        if !sg.contains_node(cn) || !sg.contains_node(sn) {
            continue;
        }
        let (Some(client), Some(server)) = (sg.graph.nodes.get(cn), sg.graph.nodes.get(sn)) else {
            continue;
        };
        let hops = ros_launch_manifest_types::services::service_hops(
            &client.paths_producing(cep),
            &client.paths_consuming(cep),
            &server.paths_consuming(sep),
            &paths_reading_content(&server.paths, sep),
        );
        for (p, c, latched) in hops.request {
            if latched && !sampled {
                continue;
            }
            let a = (cn.clone(), Some(p));
            let b = (sn.clone(), Some(c));
            vset.insert(a.clone());
            vset.insert(b.clone());
            raw.push((a, b, 0.0, latched.then(|| sep.clone()), None));
        }
        for (p, c) in hops.response {
            let a = (sn.clone(), Some(p));
            let b = (cn.clone(), Some(c));
            vset.insert(a.clone());
            vset.insert(b.clone());
            raw.push((a, b, 0.0, None, None));
        }
    }

    let vertices: Vec<PathVertex> = vset.into_iter().collect();
    let index: HashMap<&PathVertex, usize> =
        vertices.iter().enumerate().map(|(i, v)| (v, i)).collect();
    let mut waits: HashMap<(usize, usize), Option<f64>> = HashMap::new();
    let (edges, reads): (Vec<PathEdge>, Vec<Option<String>>) = raw
        .iter()
        .filter_map(|(a, b, t, s, w)| {
            let (ia, ib) = (*index.get(a)?, *index.get(b)?);
            if let Some(w) = w {
                waits.insert((ia, ib), *w);
            }
            Some(((ia, ib, *t), s.clone()))
        })
        .unzip();

    (vertices, edges, reads, waits)
}

/// The edges on the routes from a start to an end that cross the fewest
/// sampled reads (#47): with a cached-state read allowed, every feedback
/// loop of the system offers a longer route through more reads, and the
/// longest of all of them is not the chain. The chain's data takes the
/// most direct route, so the search keeps the routes with the fewest reads
/// and judges the longest of those. A 0-1 breadth-first search from the
/// starts and back from the ends; an edge is kept when a fewest-read route
/// runs through it.
fn fewest_reads(
    n: usize,
    edges: &[(usize, usize, f64)],
    reads: &[Option<String>],
    starts: &[usize],
    ends: &[usize],
) -> Vec<usize> {
    let bfs = |seeds: &[usize], forward: bool| {
        let mut adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n];
        for (i, &(a, b, _)) in edges.iter().enumerate() {
            let w = usize::from(reads[i].is_some());
            if forward {
                adj[a].push((b, w));
            } else {
                adj[b].push((a, w));
            }
        }
        let mut dist = vec![usize::MAX; n];
        let mut dq: std::collections::VecDeque<usize> = std::collections::VecDeque::new();
        for &s in seeds {
            dist[s] = 0;
            dq.push_back(s);
        }
        while let Some(v) = dq.pop_front() {
            for &(w, c) in &adj[v] {
                let d = dist[v] + c;
                if d < dist[w] {
                    dist[w] = d;
                    if c == 0 {
                        dq.push_front(w);
                    } else {
                        dq.push_back(w);
                    }
                }
            }
        }
        dist
    };
    let from = bfs(starts, true);
    let to = bfs(ends, false);
    let Some(best) = ends
        .iter()
        .map(|&v| from[v])
        .min()
        .filter(|d| *d != usize::MAX)
    else {
        return Vec::new();
    };
    edges
        .iter()
        .enumerate()
        .filter(|&(i, &(a, b, _))| {
            from[a] != usize::MAX
                && to[b] != usize::MAX
                && from[a] + usize::from(reads[i].is_some()) + to[b] == best
        })
        .map(|(i, _)| i)
        .collect()
}

/// Kahn's algorithm over the path graph. `None` on a cycle.
fn topo_sort_paths(n: usize, edges: &[(usize, usize, f64)]) -> Option<Vec<usize>> {
    let mut indeg = vec![0usize; n];
    let mut out: Vec<Vec<usize>> = vec![Vec::new(); n];
    for &(a, b, _) in edges {
        indeg[b] += 1;
        out[a].push(b);
    }
    // Ascending seed order keeps the result deterministic for a given graph.
    let mut queue: std::collections::VecDeque<usize> = (0..n).filter(|i| indeg[*i] == 0).collect();
    let mut order = Vec::with_capacity(n);
    while let Some(v) = queue.pop_front() {
        order.push(v);
        for &w in &out[v] {
            indeg[w] -= 1;
            if indeg[w] == 0 {
                queue.push_back(w);
            }
        }
    }
    (order.len() == n).then_some(order)
}

/// The edges of the path graph that lie between a start and an end (#47):
/// both ends of the edge are reached from a start and reach an end. Cycles
/// among them are cut at the edges a depth-first walk from the starts (in
/// vertex order, so deterministically) meets as back edges. Takes and
/// returns indices into `edges`.
fn between_ends(
    n: usize,
    edges: &[(usize, usize, f64)],
    among: &[usize],
    starts: &[usize],
    ends: &[usize],
) -> Vec<usize> {
    let mut out: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut inc: Vec<Vec<usize>> = vec![Vec::new(); n];
    for &e in among {
        let (a, b, _) = edges[e];
        out[a].push(b);
        inc[b].push(a);
    }
    let reach = |seeds: &[usize], next: &Vec<Vec<usize>>| {
        let mut seen = vec![false; n];
        let mut stack = seeds.to_vec();
        while let Some(v) = stack.pop() {
            if std::mem::replace(&mut seen[v], true) {
                continue;
            }
            stack.extend(next[v].iter().copied());
        }
        seen
    };
    let fwd = reach(starts, &out);
    let bwd = reach(ends, &inc);
    let kept: Vec<usize> = among
        .iter()
        .copied()
        .filter(|&e| {
            let (a, b, _) = edges[e];
            fwd[a] && bwd[a] && fwd[b] && bwd[b]
        })
        .collect();
    // Back edges of an iterative depth-first walk over the kept edges.
    let mut adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n];
    for (i, &e) in kept.iter().enumerate() {
        let (a, b, _) = edges[e];
        adj[a].push((b, i));
    }
    // 0 unvisited, 1 on the stack, 2 done.
    let mut state = vec![0u8; n];
    let mut back = vec![false; kept.len()];
    let roots = starts.iter().copied().chain(0..n);
    for root in roots {
        if state[root] != 0 {
            continue;
        }
        let mut stack: Vec<(usize, usize)> = vec![(root, 0)];
        state[root] = 1;
        while let Some(&mut (v, ref mut i)) = stack.last_mut() {
            if let Some(&(w, e)) = adj[v].get(*i) {
                *i += 1;
                match state[w] {
                    0 => {
                        state[w] = 1;
                        stack.push((w, 0));
                    }
                    1 => back[e] = true,
                    _ => {}
                }
            } else {
                state[v] = 2;
                stack.pop();
            }
        }
    }
    kept.into_iter()
        .enumerate()
        .filter(|(i, _)| !back[*i])
        .map(|(_, e)| e)
        .collect()
}

/// Compute the worst-case (longest) latency from any source to any sink
/// in the subgraph using forward DP. Returns `None` if there is no path.
///
/// **Topology semantics:**
/// - Series chains: latencies sum.
/// - Fork-join (multiple incoming edges at a node): the node waits for
///   the slowest incoming branch, so we take the **max** over predecessors.
/// - Parallel branches don't sum at the join; only the slowest counts.
/// - State edges (`state: true`) don't propagate latency.
///
/// **Granularity:** the DP runs over PATHS, not nodes (see
/// [`build_path_graph_with`]). A route through a node is charged the latency of the
/// path that actually produced the traversed topic, so an unrelated sibling
/// output — a second extraction from the same input, say — no longer inflates
/// it. Where a hop matches no declared path the node-wide maximum still
/// applies, so this is never less conservative than charging by node.
///
/// A chain whose data crosses a cached-state read has no route over the
/// triggered hops alone. Then the route is searched again with the sampled
/// reads (a hop into a `state: true` subscriber, charged the reading
/// timer's period), over the routes that cross the fewest of them (#47).
///
/// `route` is the chain's `route:` (rlm v0.3.54): on a latest route (the
/// default) the slowest arrival counts at every join and the latest end is
/// the route's; on an earliest route the first arrival counts where routes
/// are alternatives (a `sync:` path still waits for its slowest input) and
/// the earliest end is the route's. The route SET is the same either way.
#[allow(dead_code)]
pub fn critical_path(subgraph: &ScopeSubgraph, route: ChainRoute) -> Option<CriticalPath> {
    if subgraph.is_loop {
        return loop_route(subgraph, route).ok();
    }
    critical_path_with(subgraph, false, route).or_else(|| critical_path_with(subgraph, true, route))
}

/// Whether a path waits for a matched set of its inputs (`sync:`), so it
/// takes its slowest input whichever route a chain is judged on.
fn synchronises(sg: &ScopeSubgraph, v: &PathVertex) -> bool {
    let (fqn, path) = v;
    path.as_deref().is_some_and(|p| {
        sg.graph
            .nodes
            .get(fqn)
            .and_then(|n| n.paths.get(p))
            .is_some_and(|d| d.sync.is_some())
    })
}

/// Why a feedback loop has no route.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LoopFailure {
    /// The triggering edges among the scope's paths form a cycle that no
    /// sampled read breaks: a release cycle, an algebraic loop. Each entry
    /// is one cycle's `node/path` members.
    Cycle(Vec<Vec<String>>),
    /// No path publishes the loop's topic inside the scope, or no route
    /// leads from one back to one.
    NoRoute,
}

/// The `node/path` members of every cycle among `edges`: each strongly
/// connected component with more than one vertex, or one vertex with an
/// edge to itself. Members sorted, components sorted: the same rule as rlm
/// derive's `cycles`.
fn cycles(vertices: &[PathVertex], edges: &[(usize, usize, f64)]) -> Vec<Vec<String>> {
    let n = vertices.len();
    let mut out: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut inc: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut self_loop = vec![false; n];
    for &(a, b, _) in edges {
        out[a].push(b);
        inc[b].push(a);
        if a == b {
            self_loop[a] = true;
        }
    }
    let mut seen = vec![false; n];
    let mut order = Vec::with_capacity(n);
    for root in 0..n {
        if seen[root] {
            continue;
        }
        seen[root] = true;
        let mut stack = vec![(root, 0usize)];
        while let Some(&mut (v, ref mut i)) = stack.last_mut() {
            if let Some(&w) = out[v].get(*i) {
                *i += 1;
                if !seen[w] {
                    seen[w] = true;
                    stack.push((w, 0));
                }
            } else {
                order.push(v);
                stack.pop();
            }
        }
    }
    let mut comp = vec![usize::MAX; n];
    let mut comps: Vec<Vec<usize>> = Vec::new();
    for &root in order.iter().rev() {
        if comp[root] != usize::MAX {
            continue;
        }
        let id = comps.len();
        let mut members = Vec::new();
        let mut stack = vec![root];
        comp[root] = id;
        while let Some(v) = stack.pop() {
            members.push(v);
            for &w in &inc[v] {
                if comp[w] == usize::MAX {
                    comp[w] = id;
                    stack.push(w);
                }
            }
        }
        comps.push(members);
    }
    let mut named: Vec<Vec<String>> = comps
        .into_iter()
        .filter(|c| c.len() > 1 || self_loop[c[0]])
        .map(|c| {
            let mut names: Vec<String> = c
                .into_iter()
                .map(|v| {
                    let (fqn, path) = &vertices[v];
                    format!("{fqn}/{}", path.as_deref().unwrap_or("?"))
                })
                .collect();
            names.sort();
            names
        })
        .collect();
    named.sort();
    named
}

/// The route of a feedback loop: an event chain whose one input topic X is
/// its one output (rlm docs/design/feedback-loops.md). Each path that
/// publishes X is split into a source copy, the stimulus, charged 0, and a
/// sink copy, charged its traversal, so the route traverses the loop once.
/// The loop crosses at least one sampled read, its delay element, charged
/// as any read is (the reading timer's period on its vertex, an
/// input-triggered reader's wait on the edge); among the routes, the ones
/// with the fewest reads are kept. A loop of triggering hops alone is a
/// release cycle, an algebraic loop, and is refused naming it. The same
/// rule as rlm derive's `loop_path`.
pub fn loop_route(sg: &ScopeSubgraph, route: ChainRoute) -> Result<CriticalPath, LoopFailure> {
    let (release_vertices, release_edges, _, _) = build_path_graph_with(sg, false);
    let found = cycles(&release_vertices, &release_edges);
    if !found.is_empty() {
        return Err(LoopFailure::Cycle(found));
    }
    let (mut vertices, edges, reads, waits) = build_path_graph_with(sg, true);
    let n0 = vertices.len();
    let ends: Vec<usize> = (0..n0)
        .filter(|&v| sg.stimulus_paths.contains(&vertices[v]))
        .collect();
    if ends.is_empty() {
        return Err(LoopFailure::NoRoute);
    }
    let mut copy: HashMap<usize, usize> = HashMap::new();
    for &e in &ends {
        copy.insert(e, vertices.len());
        vertices.push(vertices[e].clone());
    }
    let mut starts: Vec<usize> = copy.values().copied().collect();
    starts.sort_unstable();
    // An edge out of a stimulus path leaves from its source copy; the sink
    // copy (the original index) is terminal.
    let mut split_waits: HashMap<(usize, usize), Option<f64>> = HashMap::new();
    let split: Vec<(usize, usize, f64)> = edges
        .iter()
        .map(|&(a, b, t)| {
            let a2 = copy.get(&a).copied().unwrap_or(a);
            if let Some(w) = waits.get(&(a, b)) {
                split_waits.insert((a2, b), *w);
            }
            (a2, b, t)
        })
        .collect();
    let n = vertices.len();
    let kept = fewest_reads(n, &split, &reads, &starts, &ends);
    let all: Vec<usize> = kept;
    let kept = between_ends(n, &split, &all, &starts, &ends);
    let edges: Vec<(usize, usize, f64)> = kept.iter().map(|&e| split[e]).collect();
    let caches: Vec<Option<String>> = kept.iter().map(|&e| reads[e].clone()).collect();
    let start: Vec<Option<f64>> = (0..n).map(|v| (v >= n0).then_some(0.0)).collect();
    let fixed: Vec<bool> = (0..n).map(|v| v >= n0).collect();
    longest_or_first(&Search {
        sg,
        route,
        vertices: &vertices,
        edges: &edges,
        caches: &caches,
        start: &start,
        fixed: &fixed,
        ends: &ends,
        waits: &split_waits,
        start_wait: &|_| None,
    })
    .map_err(|e| match e {
        RouteError::Cycle => LoopFailure::Cycle(cycles(&vertices, &edges)),
        RouteError::NoRoute => LoopFailure::NoRoute,
    })
}

fn critical_path_with(
    subgraph: &ScopeSubgraph,
    sampled: bool,
    route: ChainRoute,
) -> Option<CriticalPath> {
    if subgraph.sources.is_empty() || subgraph.sinks.is_empty() {
        return None;
    }

    let (vertices, edges, reads, waits) = build_path_graph_with(subgraph, sampled);
    if vertices.is_empty() {
        return None;
    }
    let source_nodes: HashSet<&str> = subgraph.sources.iter().map(|s| s.as_str()).collect();
    let sink_nodes: HashSet<&str> = subgraph.sinks.iter().map(|s| s.as_str()).collect();
    let is_start = |v: &PathVertex| {
        source_nodes.contains(v.0.as_str())
            && subgraph.source_paths.as_ref().is_none_or(|s| s.contains(v))
    };
    let is_end = |v: &PathVertex| {
        sink_nodes.contains(v.0.as_str())
            && subgraph.sink_paths.as_ref().is_none_or(|s| s.contains(v))
    };
    // autoware-contract #47: the route lies between the chain's ends. A
    // scope's graph holds every node of the scope, and a cycle anywhere in
    // it (a state loop of the operation-mode manager, a diagnostics round)
    // used to fail the whole search, after which a fallback strung unrelated
    // timers together. Keep only the paths a start reaches that reach an
    // end, and cut a cycle left among them where a depth-first walk from the
    // starts first meets it.
    let n = vertices.len();
    let starts: Vec<usize> = (0..n).filter(|v| is_start(&vertices[*v])).collect();
    let ends: Vec<usize> = (0..n).filter(|v| is_end(&vertices[*v])).collect();
    let among: Vec<usize> = if sampled {
        fewest_reads(n, &edges, &reads, &starts, &ends)
    } else {
        (0..edges.len()).collect()
    };
    let kept = between_ends(n, &edges, &among, &starts, &ends);
    let caches: Vec<Option<String>> = kept.iter().map(|&e| reads[e].clone()).collect();
    let edges: Vec<(usize, usize, f64)> = kept.iter().map(|&e| edges[e]).collect();
    // autoware-contract #86: a path that publishes the chain's input is its
    // stimulus. The chain starts at that publication, so what the path
    // waited for and ran before it is not the chain's, and nothing upstream
    // of it is either.
    let fixed: Vec<bool> = (0..n)
        .map(|v| subgraph.stimulus_paths.contains(&vertices[v]))
        .collect();
    // A source may start the route. An input-triggered path that reads a
    // sampled chain input starts at its next release (design issue 65), and
    // a cached input published inside the scope after its link (issue 0140).
    let start: Vec<Option<f64>> = (0..n)
        .map(|v| {
            if fixed[v] {
                Some(0.0)
            } else {
                is_start(&vertices[v]).then(|| {
                    subgraph
                        .source_delay
                        .get(&vertices[v])
                        .copied()
                        .unwrap_or(0.0)
                        + subgraph
                            .start_wait
                            .get(&vertices[v])
                            .copied()
                            .flatten()
                            .unwrap_or(0.0)
                })
            }
        })
        .collect();
    longest_or_first(&Search {
        sg: subgraph,
        route,
        vertices: &vertices,
        edges: &edges,
        caches: &caches,
        start: &start,
        fixed: &fixed,
        ends: &ends,
        waits: &waits,
        start_wait: &|v| subgraph.start_wait.get(&vertices[v]).copied(),
    })
    .ok()
}

// ── Rate propagation (phase 68 follow-up) ────────────────────────────────────

/// A topic's publication rate, derived from the timers that ultimately drive
/// it — or the reason it could not be.
///
/// `Unknown` is a first-class answer, not an error and not zero. The same
/// absent-versus-zero distinction phase 60 removed from the chain checker and
/// phase 58 W2 kept in `measure`: a topic whose rate cannot be derived must
/// read as "not derivable, here is why", because reporting 0 Hz would be a
/// claim, and omitting it silently reads as "nothing to say".
pub use ros_launch_manifest_types::consequence::DerivedRate;

/// Derive every topic's publication rate by propagating from the timer paths
/// that start each chain.
///
/// A rate is a CONSEQUENCE: a timer path publishes at its own rate, and an
/// input-triggered path publishes at the rate its inputs arrive. Both facts
/// are already declared, so the number written on `topics.<t>.rate_hz` is a
/// second copy — which is the whole subject of `contract-primitives.md`.
///
/// # The arithmetic, and why each case is what it is
///
/// - **Timer** → its own `rate_hz`. This is the only source; nothing else
///   creates messages.
/// - **Input, no `sync:`** → the **SUM** of its inputs' rates. A subscription
///   callback fires once per message on *each* topic it is registered for, so
///   a path triggered by two 10 Hz topics runs 20 times a second. Taking the
///   min here would be the natural-looking mistake and would understate a
///   fan-in node's load by exactly the factor that matters for scheduling.
/// - **Input, with `sync:`** → the **MIN**. A synchronizer emits one output
///   per matched set, so it is paced by its slowest input.
/// - **Several paths producing one endpoint, or several nodes publishing one
///   topic** → the sum, for the same reason: they publish independently.
/// - **`once` / `spontaneous` / unclassified** → `Unknown`. Nothing in the
///   contract says how often an event-driven or one-shot path fires; that is
///   a genuine absence of information, not a rate of zero.
/// - **A cycle** → `Unknown`. A feedback loop's steady-state rate is not
///   determined by the declarations alone, and guessing one would be worse
///   than saying so.
///
/// Any unknown contributor makes the whole sum unknown: a partial sum would be
/// a lower bound presented as a rate.
pub fn derive_topic_rates(
    index: &ManifestIndex,
    graph: &GlobalDataflowGraph,
) -> HashMap<String, DerivedRate> {
    // One derivation, rlm's (register K4/K10): the per-manifest rules and
    // this merged-graph pass compute the same rate the same way.
    let mut sub_topic: HashMap<(String, String), String> = HashMap::new();
    for (topic_fqn, topic) in &index.topics {
        for ep_ref in &topic.subscribers {
            if let Some((node, ep)) = split_endpoint_ref(ep_ref) {
                sub_topic.insert((node, ep), topic_fqn.clone());
            }
        }
    }
    let rates = MergedRates {
        index,
        graph,
        sub_topic,
    };
    ros_launch_manifest_types::consequence::derive_topic_rates(&rates)
        .into_iter()
        .collect()
}

struct MergedRates<'a> {
    index: &'a ManifestIndex,
    graph: &'a GlobalDataflowGraph,
    sub_topic: HashMap<(String, String), String>,
}

impl ros_launch_manifest_types::consequence::RateGraph for MergedRates<'_> {
    fn topics(&self) -> Vec<String> {
        self.index.topics.keys().cloned().collect()
    }
    fn publishers(&self, topic: &str) -> Option<Vec<(String, String)>> {
        let t = self.index.topics.get(topic)?;
        Some(
            t.publishers
                .iter()
                .filter_map(|r| split_endpoint_ref(r))
                .collect(),
        )
    }
    fn paths_producing(&self, node: &str, endpoint: &str) -> Option<Vec<String>> {
        let n = self.graph.nodes.get(node)?;
        Some(
            n.paths_producing(endpoint)
                .into_iter()
                .map(str::to_string)
                .collect(),
        )
    }
    fn path(
        &self,
        node: &str,
        path: &str,
    ) -> Option<(ros_launch_manifest_types::EffectiveTrigger, bool)> {
        let p = self.graph.nodes.get(node)?.paths.get(path)?;
        Some((p.effective_trigger(), p.sync.is_some()))
    }
    fn sub_topic(&self, node: &str, endpoint: &str) -> Option<String> {
        self.sub_topic
            .get(&(node.to_string(), endpoint.to_string()))
            .cloned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ros_launch_manifest_types::{PathDecl, Trigger, field_table::Context, spelled};

    fn timer_path(rate_hz: f64, out: &[&str], latency_ms: Option<f64>) -> PathDecl {
        PathDecl {
            trigger: Some(Trigger::Timer {
                rate_hz,
                jitter: None,
            }),
            output: out.iter().map(|s| s.to_string()).collect(),
            max_latency: latency_ms.map(|ms| {
                spelled(
                    Context::Path,
                    "max_latency",
                    ros_launch_manifest_types::duration::Duration::from_millis_f64(ms),
                )
            }),
            ..Default::default()
        }
    }

    fn path(trigger_in: &[&str], out: &[&str], latency_ms: Option<f64>) -> PathDecl {
        PathDecl {
            trigger: (!trigger_in.is_empty())
                .then(|| Trigger::Input(trigger_in.iter().map(|s| s.to_string()).collect())),
            output: out.iter().map(|s| s.to_string()).collect(),
            max_latency: latency_ms.map(|ms| {
                spelled(
                    Context::Path,
                    "max_latency",
                    ros_launch_manifest_types::duration::Duration::from_millis_f64(ms),
                )
            }),
            ..Default::default()
        }
    }

    fn node(fqn: &str, paths: &[(&str, PathDecl)]) -> GlobalNode {
        GlobalNode {
            fqn: fqn.to_string(),
            scope_id: 0,
            paths: paths
                .iter()
                .map(|(n, p)| (n.to_string(), p.clone()))
                .collect(),
            subscribers: BTreeMap::new(),
            publishers: BTreeMap::new(),
            clients: BTreeMap::new(),
            servers: BTreeMap::new(),
            concurrency: None,
            idle_inputs: Default::default(),
        }
    }

    fn edge(from: &str, pub_ep: &str, to: &str, sub_ep: &str) -> GlobalEdge {
        GlobalEdge {
            from: from.to_string(),
            to: to.to_string(),
            topic: format!("/{pub_ep}"),
            pub_endpoint: pub_ep.to_string(),
            sub_endpoint: sub_ep.to_string(),
            max_transport_ms: None,
            is_state: false,
        }
    }

    fn assemble(nodes: Vec<GlobalNode>, edges: Vec<GlobalEdge>) -> GlobalDataflowGraph {
        let mut g = GlobalDataflowGraph::default();
        for n in nodes {
            g.nodes.insert(n.fqn.clone(), n);
        }
        for (i, e) in edges.into_iter().enumerate() {
            g.out_edges.entry(e.from.clone()).or_default().push(i);
            g.in_edges.entry(e.to.clone()).or_default().push(i);
            g.edges.push(e);
        }
        g
    }

    /// The motivating topology: ONE node, one input, two distinct causal
    /// outputs with different costs, each feeding a different consumer.
    ///
    ///   /image -> detector -+-(boxes, 20ms)-> tracker   (10ms) -> /tracks
    ///                       +-(masks, Xms) -> segmenter ( 5ms) -> /seg
    fn two_output_graph(masks_ms: f64) -> GlobalDataflowGraph {
        assemble(
            vec![
                node(
                    "/detector",
                    &[
                        ("to_boxes", path(&["image"], &["boxes"], Some(20.0))),
                        ("to_masks", path(&["image"], &["masks"], Some(masks_ms))),
                    ],
                ),
                node(
                    "/tracker",
                    &[("main", path(&["boxes"], &["tracks"], Some(10.0)))],
                ),
                node(
                    "/segmenter",
                    &[("main", path(&["masks"], &["seg"], Some(5.0)))],
                ),
            ],
            vec![
                edge("/detector", "boxes", "/tracker", "boxes"),
                edge("/detector", "masks", "/segmenter", "masks"),
            ],
        )
    }

    fn subgraph<'a>(g: &'a GlobalDataflowGraph, source: &str, sink: &str) -> ScopeSubgraph<'a> {
        ScopeSubgraph {
            graph: g,
            scope_subtree: HashSet::from([0usize]),
            sources: vec![source.to_string()],
            sinks: vec![sink.to_string()],
            source_paths: None,
            sink_paths: None,
            stimulus_paths: HashSet::new(),
            is_loop: false,
            start_wait: HashMap::new(),
            source_delay: HashMap::new(),
        }
    }

    /// A route is charged the path that produced the topic it traverses, not
    /// the node's most expensive output. `/tracks` is reached through `boxes`
    /// (20ms) + tracker (10ms) = 30ms, and must stay 30ms however costly the
    /// unrelated `masks` path becomes.
    ///
    /// Before the path-level DP this returned 45 / 110 / 30 for the three
    /// cases below — tracking an output the route never touches, one for one.
    #[test]
    fn route_is_charged_its_own_path_not_the_node_maximum() {
        for masks_ms in [35.0, 100.0, 12.0] {
            let g = two_output_graph(masks_ms);
            let cp = critical_path(&subgraph(&g, "/detector", "/tracker"), ChainRoute::Latest)
                .expect("a route from detector to tracker exists");
            assert_eq!(
                cp.total_ms, 30.0,
                "to_tracks must cost 20+10=30ms with to_masks at {masks_ms}ms, got {}",
                cp.total_ms
            );
            assert_eq!(cp.nodes, vec!["/detector", "/tracker"]);
        }
    }

    /// The sibling route IS charged the expensive path — the fix must not make
    /// everything cheap, only attribute correctly.
    #[test]
    fn the_other_route_still_pays_its_own_cost() {
        for (masks_ms, expected) in [(35.0, 40.0), (100.0, 105.0), (12.0, 17.0)] {
            let g = two_output_graph(masks_ms);
            let cp = critical_path(&subgraph(&g, "/detector", "/segmenter"), ChainRoute::Latest)
                .expect("a route from detector to segmenter exists");
            assert_eq!(
                cp.total_ms, expected,
                "to_seg must cost {masks_ms}+5={expected}ms, got {}",
                cp.total_ms
            );
        }
    }

    /// Fork-join still takes the max over branches and adds the join, at path
    /// granularity: max(50, 30) + 20 = 70, never the sum 100.
    #[test]
    fn fork_join_takes_max_not_sum() {
        let g = assemble(
            vec![
                node(
                    "/lidar",
                    &[("main", path(&["input"], &["out"], Some(50.0)))],
                ),
                node(
                    "/camera",
                    &[("main", path(&["input"], &["out"], Some(30.0)))],
                ),
                node(
                    "/fusion",
                    &[("main", path(&["lidar", "camera"], &["out"], Some(20.0)))],
                ),
            ],
            vec![
                edge("/lidar", "out", "/fusion", "lidar"),
                edge("/camera", "out", "/fusion", "camera"),
            ],
        );
        let sg = ScopeSubgraph {
            graph: &g,
            scope_subtree: HashSet::from([0usize]),
            sources: vec!["/lidar".to_string(), "/camera".to_string()],
            sinks: vec!["/fusion".to_string()],
            source_paths: None,
            sink_paths: None,
            stimulus_paths: HashSet::new(),
            is_loop: false,
            start_wait: HashMap::new(),
            source_delay: HashMap::new(),
        };
        let cp = critical_path(&sg, ChainRoute::Latest).expect("fork-join has a critical path");
        assert_eq!(cp.total_ms, 70.0, "max(50,30)+20, not the sum 100");
    }

    /// `route: earliest` (rlm v0.3.54): the same fork, judged on the first
    /// output that reflects the input. Without `sync:` the fusion path runs
    /// on either input, so the camera's branch releases it first: 30 + 20.
    /// With `sync:` it waits for its matched set, so the lidar's branch
    /// counts under either reading: 50 + 20.
    #[test]
    fn an_earliest_route_takes_the_first_arrival_unless_the_join_synchronises() {
        let fused = |sync: bool| {
            let mut p = path(&["lidar", "camera"], &["out"], Some(20.0));
            if sync {
                p.sync = Some(ros_launch_manifest_types::Sync {
                    policy: ros_launch_manifest_types::SyncPolicy::Approximate,
                    max_interval: None,
                    timeout: None,
                });
            }
            assemble(
                vec![
                    node(
                        "/lidar",
                        &[("main", path(&["input"], &["out"], Some(50.0)))],
                    ),
                    node(
                        "/camera",
                        &[("main", path(&["input"], &["out"], Some(30.0)))],
                    ),
                    node("/fusion", &[("main", p)]),
                ],
                vec![
                    edge("/lidar", "out", "/fusion", "lidar"),
                    edge("/camera", "out", "/fusion", "camera"),
                ],
            )
        };
        let route = |g: &GlobalDataflowGraph, route: ChainRoute| {
            let sg = ScopeSubgraph {
                graph: g,
                scope_subtree: HashSet::from([0usize]),
                sources: vec!["/lidar".to_string(), "/camera".to_string()],
                sinks: vec!["/fusion".to_string()],
                source_paths: None,
                sink_paths: None,
                stimulus_paths: HashSet::new(),
                is_loop: false,
                start_wait: HashMap::new(),
                source_delay: HashMap::new(),
            };
            critical_path(&sg, route).expect("a route")
        };
        let g = fused(false);
        let earliest = route(&g, ChainRoute::Earliest);
        assert_eq!(earliest.total_ms, 50.0, "min(50,30)+20");
        assert_eq!(earliest.nodes, vec!["/camera", "/fusion"]);
        assert_eq!(route(&g, ChainRoute::Latest).total_ms, 70.0);
        assert_eq!(route(&fused(true), ChainRoute::Earliest).total_ms, 70.0);
    }

    /// A hop no declared path accounts for falls back to the node-wide
    /// maximum, so the change is never less conservative than charging by
    /// node. Here the edge arrives on an endpoint `main` does not consume.
    #[test]
    fn unattributable_hop_falls_back_to_the_node_maximum() {
        let g = assemble(
            vec![
                node("/src", &[("main", path(&["in"], &["out"], Some(7.0)))]),
                node(
                    "/sink",
                    &[
                        ("a", path(&["expected"], &["o"], Some(3.0))),
                        ("b", path(&["other"], &["o"], Some(11.0))),
                    ],
                ),
            ],
            // arrives on `surprise`, which neither path declares
            vec![edge("/src", "out", "/sink", "surprise")],
        );
        let cp = critical_path(&subgraph(&g, "/src", "/sink"), ChainRoute::Latest)
            .expect("route exists");
        assert_eq!(
            cp.total_ms, 18.0,
            "7 + max(3,11) — the conservative fallback, not the cheaper path"
        );
    }

    /// `rt_workspace`'s three-node chain, expressed as a SCOPE PATH rather
    /// than as `chains:` / `segments:`:
    ///
    ///   sensor_node  timer 100Hz -> points_raw       (no declared exec)
    ///   filter       input       -> points_filtered  5ms
    ///   control      input       -> cmd              10ms
    ///
    /// `chain_checks` reports this as `25.00ms = 15.00ms event-segment +
    /// 10.00ms sampling_cost`. The scope-path form must agree, because the
    /// two are descriptions of one system — that agreement is what makes
    /// retiring `segments:` lossless.
    fn rt_workspace_graph() -> GlobalDataflowGraph {
        assemble(
            vec![
                node(
                    "/perception/sensor_node",
                    &[("tick", timer_path(100.0, &["points_raw"], None))],
                ),
                node(
                    "/perception/filter_component",
                    &[(
                        "filter",
                        path(&["points_raw"], &["points_filtered"], Some(5.0)),
                    )],
                ),
                node(
                    "/control/control_node",
                    &[("control", path(&["points_filtered"], &["cmd"], Some(10.0)))],
                ),
            ],
            vec![
                edge(
                    "/perception/sensor_node",
                    "points_raw",
                    "/perception/filter_component",
                    "points_raw",
                ),
                edge(
                    "/perception/filter_component",
                    "points_filtered",
                    "/control/control_node",
                    "points_filtered",
                ),
            ],
        )
    }

    /// The acceptance test for W1.b. Both forms of one system must total
    /// 25ms; against a 20ms budget both must complain.
    #[test]
    fn scope_path_total_matches_the_chain_form() {
        let g = rt_workspace_graph();
        // `subgraph_for_scope_path` seeds sources from BOTH the publishers and
        // the subscribers of the input topic, so the real subgraph for a path
        // whose input is /perception/points_raw has two sources.
        let sg = ScopeSubgraph {
            graph: &g,
            scope_subtree: HashSet::from([0usize]),
            sources: vec![
                "/perception/sensor_node".to_string(),
                "/perception/filter_component".to_string(),
            ],
            sinks: vec!["/control/control_node".to_string()],
            source_paths: None,
            sink_paths: None,
            stimulus_paths: HashSet::new(),
            is_loop: false,
            start_wait: HashMap::new(),
            source_delay: HashMap::new(),
        };
        let cp = critical_path(&sg, ChainRoute::Latest).expect("the chain has a critical path");
        assert_eq!(
            cp.total_ms, 25.0,
            "10ms sampling + 5ms filter + 10ms control, matching chain-budget"
        );
        assert_eq!(
            cp.sampling_cost_ms, 10.0,
            "one period of the 100Hz boundary, reported separately"
        );
        assert_eq!(
            cp.nodes,
            vec![
                "/perception/sensor_node",
                "/perception/filter_component",
                "/control/control_node"
            ],
            "the route must not be truncated at the subscriber-source"
        );
    }

    /// The sampling term tracks the boundary's rate, and is a *period*, not a
    /// deadline: halving the rate doubles it.
    #[test]
    fn sampling_cost_is_one_period_per_boundary() {
        for (rate_hz, expected_sampling) in [(100.0, 10.0), (50.0, 20.0), (10.0, 100.0)] {
            let g = assemble(
                vec![
                    node("/src", &[("tick", timer_path(rate_hz, &["out"], None))]),
                    node("/sink", &[("main", path(&["in"], &["o"], Some(4.0)))]),
                ],
                vec![edge("/src", "out", "/sink", "in")],
            );
            let cp = critical_path(&subgraph(&g, "/src", "/sink"), ChainRoute::Latest)
                .expect("route exists");
            assert_eq!(cp.sampling_cost_ms, expected_sampling);
            assert_eq!(cp.total_ms, expected_sampling + 4.0);
        }
    }

    /// A boundary that declares its own execution budget is charged
    /// `period + exec`, matching `chain_checks` exactly — and that exec must
    /// not then be counted a second time.
    #[test]
    fn a_boundary_with_a_declared_exec_is_charged_period_plus_exec() {
        let g = assemble(
            vec![
                node("/src", &[("tick", timer_path(100.0, &["out"], Some(3.0)))]),
                node("/sink", &[("main", path(&["in"], &["o"], Some(4.0)))]),
            ],
            vec![edge("/src", "out", "/sink", "in")],
        );
        let cp = critical_path(&subgraph(&g, "/src", "/sink"), ChainRoute::Latest)
            .expect("route exists");
        assert_eq!(cp.total_ms, 17.0, "10 period + 3 exec + 4 = 17, not 20");
        assert_eq!(cp.sampling_cost_ms, 10.0, "the period alone");
    }

    /// A boundary whose timer states a release `jitter:` (phase 85 D1) is
    /// charged `period + jitter + exec`: a tick released late is a longer
    /// wait on the clock, and it is reported in the sampling term, not in
    /// the event segment. The island's gate: 100 + 6 + 20.
    #[test]
    fn a_jittered_boundary_is_charged_period_plus_jitter_plus_exec() {
        let mut tick = timer_path(10.0, &["out"], Some(20.0));
        tick.trigger = Some(Trigger::Timer {
            rate_hz: 10.0,
            jitter: Some(spelled(
                Context::TriggerTimer,
                "jitter",
                ros_launch_manifest_types::duration::Duration::from_millis_f64(6.0),
            )),
        });
        let g = assemble(
            vec![
                node("/gate", &[("tick", tick)]),
                node("/sink", &[("main", path(&["in"], &["o"], Some(4.0)))]),
            ],
            vec![edge("/gate", "out", "/sink", "in")],
        );
        let cp = critical_path(&subgraph(&g, "/gate", "/sink"), ChainRoute::Latest)
            .expect("route exists");
        assert_eq!(cp.sampling_cost_ms, 106.0, "the period and the jitter");
        assert_eq!(cp.total_ms, 130.0, "100 + 6 + 20 + 4");
    }

    /// No `jitter:` is no jitter: the boundary stays one period, so every
    /// contract written before phase 85 D1 reads the same totals.
    #[test]
    fn a_timer_without_jitter_still_costs_one_period() {
        let g = assemble(
            vec![
                node("/gate", &[("tick", timer_path(10.0, &["out"], Some(20.0)))]),
                node("/sink", &[("main", path(&["in"], &["o"], Some(4.0)))]),
            ],
            vec![edge("/gate", "out", "/sink", "in")],
        );
        let cp = critical_path(&subgraph(&g, "/gate", "/sink"), ChainRoute::Latest)
            .expect("route exists");
        assert_eq!(cp.sampling_cost_ms, 100.0);
        assert_eq!(cp.total_ms, 124.0);
    }

    /// An event-triggered route has no clock crossing, so nothing is added.
    /// Guards against charging a period to every route.
    #[test]
    fn an_event_only_route_has_no_sampling_cost() {
        let g = assemble(
            vec![
                node("/src", &[("main", path(&["in"], &["out"], Some(6.0)))]),
                node("/sink", &[("main", path(&["out"], &["o"], Some(4.0)))]),
            ],
            vec![edge("/src", "out", "/sink", "out")],
        );
        let cp = critical_path(&subgraph(&g, "/src", "/sink"), ChainRoute::Latest)
            .expect("route exists");
        assert_eq!(cp.sampling_cost_ms, 0.0);
        assert_eq!(cp.total_ms, 10.0);
    }

    fn node_with_concurrency(
        fqn: &str,
        paths: &[(&str, PathDecl)],
        exclusive: Option<Vec<Vec<&str>>>,
    ) -> GlobalNode {
        let mut n = node(fqn, paths);
        n.concurrency = exclusive.map(|groups| ros_launch_manifest_types::ConcurrencyDecl {
            exclusive: groups
                .into_iter()
                .map(|g| g.into_iter().map(|s| s.to_string()).collect())
                .collect(),
        });
        n
    }

    fn p() -> PathDecl {
        path(&["in"], &["out"], Some(1.0))
    }

    /// The default is the load-bearing part: with no `concurrency:` every path
    /// of the node is in ONE group, matching rclcpp's implicit
    /// `MutuallyExclusive` callback group and nano-ros's `default_cbg_type`.
    #[test]
    fn absent_concurrency_puts_every_path_in_one_group() {
        let n = node_with_concurrency("/n", &[("a", p()), ("b", p()), ("c", p())], None);
        let groups = n.exclusion_groups();
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].len(), 3);
        assert_eq!(n.exclusive_siblings_of("a").len(), 2);
    }

    /// An explicit empty list is NOT the same as omitting the section: it says
    /// every path may run concurrently.
    #[test]
    fn an_empty_exclusive_list_means_everything_is_concurrent() {
        let n = node_with_concurrency("/n", &[("a", p()), ("b", p())], Some(vec![]));
        assert!(n.exclusion_groups().is_empty());
        assert!(n.exclusive_siblings_of("a").is_empty());
    }

    /// Declared sets sharing a member merge: `[[a,b],[b,c]]` is one group,
    /// because any realization mapping a group to one thread serialises all
    /// three.
    #[test]
    fn groups_sharing_a_member_merge() {
        let n = node_with_concurrency(
            "/n",
            &[("a", p()), ("b", p()), ("c", p()), ("d", p())],
            Some(vec![vec!["a", "b"], vec!["b", "c"], vec!["d"]]),
        );
        let groups = n.exclusion_groups();
        assert_eq!(groups.len(), 2, "{{a,b,c}} and {{d}}");
        let abc = groups.iter().find(|g| g.len() == 3).expect("merged group");
        assert!(abc.contains("a") && abc.contains("b") && abc.contains("c"));
        assert_eq!(n.exclusive_siblings_of("d").len(), 0);
        assert_eq!(n.exclusive_siblings_of("a").len(), 2);
    }

    /// A partial declaration leaves unnamed paths concurrent — the author
    /// opted them out by not naming them.
    #[test]
    fn paths_outside_a_declared_group_are_concurrent() {
        let n = node_with_concurrency(
            "/n",
            &[("a", p()), ("b", p()), ("health", p())],
            Some(vec![vec!["a", "b"]]),
        );
        assert!(n.exclusive_siblings_of("health").is_empty());
        assert_eq!(n.exclusive_siblings_of("a"), ["b".to_string()].into());
    }

    // ── Rate propagation ────────────────────────────────────────────────────

    /// Build an index whose topics wire `(node, endpoint)` pairs together,
    /// which is what the rate walk reads (the graph's own edges only exist
    /// where a topic has a subscriber).
    fn rate_index(
        topics: &[(&str, &[&str], &[&str])],
    ) -> crate::ros::manifest_loader::ManifestIndex {
        use crate::ros::manifest_loader::{ManifestIndex, ResolvedTopic};
        let mut index = ManifestIndex::default();
        for (fqn, pubs, subs) in topics {
            index.topics.insert(
                fqn.to_string(),
                ResolvedTopic {
                    derived_from_remaps: false,
                    fqn: fqn.to_string(),
                    msg_type: "std_msgs/msg/String".to_string(),
                    qos: None,
                    publishers: pubs.iter().map(|s| s.to_string()).collect(),
                    subscribers: subs.iter().map(|s| s.to_string()).collect(),
                    rate_hz: None,
                    derived_rate_hz: None,
                    lossless: false,
                    e2e: None,
                    depends_on: None,
                    scope_ids: vec![0],
                    on_silence_after_ms: None,
                },
            );
        }
        index
    }

    /// The base case: a timer's rate reaches a topic two hops downstream.
    /// This is what lets `rt_workspace` delete eight of the nine copies of
    /// `100` it used to carry.
    #[test]
    fn a_timer_rate_propagates_along_the_chain() {
        let g = assemble(
            vec![
                node("/a", &[("tick", timer_path(100.0, &["out"], None))]),
                node("/b", &[("relay", path(&["inp"], &["out"], None))]),
            ],
            vec![],
        );
        let index = rate_index(&[("/t1", &["/a/out"], &["/b/inp"]), ("/t2", &["/b/out"], &[])]);
        let rates = derive_topic_rates(&index, &g);
        assert_eq!(rates["/t1"], DerivedRate::Hz(100.0));
        assert_eq!(rates["/t2"], DerivedRate::Hz(100.0));
    }

    /// Two inputs, no `sync:` — the rates ADD.
    ///
    /// A subscription callback fires once per message on *each* topic it is
    /// registered for, so a path triggered by a 10 Hz and a 30 Hz topic runs
    /// 40 times a second. Taking the min (or the max) is the natural-looking
    /// mistake and understates a fan-in node's load by exactly the factor
    /// that decides whether it fits.
    #[test]
    fn fan_in_without_sync_sums_its_input_rates() {
        let g = assemble(
            vec![
                node("/fast", &[("tick", timer_path(30.0, &["out"], None))]),
                node("/slow", &[("tick", timer_path(10.0, &["out"], None))]),
                node("/merge", &[("both", path(&["a", "b"], &["out"], None))]),
            ],
            vec![],
        );
        let index = rate_index(&[
            ("/fast_t", &["/fast/out"], &["/merge/a"]),
            ("/slow_t", &["/slow/out"], &["/merge/b"]),
            ("/merged", &["/merge/out"], &[]),
        ]);
        let rates = derive_topic_rates(&index, &g);
        assert_eq!(rates["/merged"], DerivedRate::Hz(40.0));
    }

    /// The same shape with `sync:` declared — a synchronizer emits one output
    /// per matched set, so it is paced by its SLOWEST input.
    #[test]
    fn fan_in_with_sync_takes_the_slowest_input() {
        use ros_launch_manifest_types::{Sync, SyncPolicy};
        let mut both = path(&["a", "b"], &["out"], None);
        both.sync = Some(Sync {
            policy: SyncPolicy::Approximate,
            max_interval: Some(
                ros_launch_manifest_types::duration::Duration::from_millis_f64(20.0),
            ),
            timeout: None,
        });
        let g = assemble(
            vec![
                node("/fast", &[("tick", timer_path(30.0, &["out"], None))]),
                node("/slow", &[("tick", timer_path(10.0, &["out"], None))]),
                node("/merge", &[("both", both)]),
            ],
            vec![],
        );
        let index = rate_index(&[
            ("/fast_t", &["/fast/out"], &["/merge/a"]),
            ("/slow_t", &["/slow/out"], &["/merge/b"]),
            ("/merged", &["/merge/out"], &[]),
        ]);
        let rates = derive_topic_rates(&index, &g);
        assert_eq!(rates["/merged"], DerivedRate::Hz(10.0));
    }

    /// A cycle is UNKNOWN, not zero and not a hang. A feedback loop's
    /// steady-state rate is not determined by the declarations alone.
    #[test]
    fn a_cycle_is_unknown_rather_than_a_number() {
        let g = assemble(
            vec![
                node("/a", &[("loop", path(&["inp"], &["out"], None))]),
                node("/b", &[("loop", path(&["inp"], &["out"], None))]),
            ],
            vec![],
        );
        let index = rate_index(&[
            ("/ab", &["/a/out"], &["/b/inp"]),
            ("/ba", &["/b/out"], &["/a/inp"]),
        ]);
        let rates = derive_topic_rates(&index, &g);
        assert!(
            matches!(rates["/ab"], DerivedRate::Unknown(_)),
            "got {:?}",
            rates["/ab"]
        );
    }

    /// An unknown ANYWHERE upstream makes the result unknown, rather than a
    /// partial sum presented as a rate. `spontaneous` says the contract does
    /// not know when the path fires, and a downstream rate cannot know better.
    #[test]
    fn an_unknown_upstream_is_not_silently_treated_as_zero() {
        use ros_launch_manifest_types::Trigger;
        let mut spont = PathDecl {
            output: vec!["out".to_string()],
            ..Default::default()
        };
        spont.trigger = Some(Trigger::Aperiodic);
        let g = assemble(
            vec![
                node("/ext", &[("event", spont)]),
                node("/down", &[("relay", path(&["inp"], &["out"], None))]),
            ],
            vec![],
        );
        let index = rate_index(&[
            ("/events", &["/ext/out"], &["/down/inp"]),
            ("/downstream", &["/down/out"], &[]),
        ]);
        let rates = derive_topic_rates(&index, &g);
        match &rates["/downstream"] {
            DerivedRate::Unknown(why) => assert!(why.contains("aperiodic"), "{why}"),
            other => panic!("expected Unknown, got {other:?}"),
        }
    }
}

/// autoware-contract #47: the route search keeps the paths between the
/// chain's ends and cuts a cycle among them, rather than giving up.
#[cfg(test)]
mod between_ends_tests {
    use super::*;

    #[test]
    fn a_cycle_between_the_ends_is_cut_and_one_elsewhere_is_dropped() {
        let v = |n: &str| -> PathVertex { (n.to_string(), None) };
        // s -> a -> b -> e, with b -> a closing a cycle on the way, and
        // x <-> y a cycle off the route.
        let vertices = [v("s"), v("a"), v("b"), v("e"), v("x"), v("y")];
        let edges = vec![
            (0, 1, 0.0),
            (1, 2, 0.0),
            (2, 1, 0.0),
            (2, 3, 0.0),
            (4, 5, 0.0),
            (5, 4, 0.0),
        ];
        let all: Vec<usize> = (0..edges.len()).collect();
        let kept: Vec<(usize, usize, f64)> = between_ends(vertices.len(), &edges, &all, &[0], &[3])
            .into_iter()
            .map(|e| edges[e])
            .collect();
        let pairs: Vec<(usize, usize)> = kept.iter().map(|&(a, b, _)| (a, b)).collect();
        assert_eq!(pairs, vec![(0, 1), (1, 2), (2, 3)]);
        assert!(topo_sort_paths(vertices.len(), &kept).is_some());
    }
}

/// rlm v0.3.65's derive tests (`derive/src/tests.rs`, rlm #71 and issue
/// 0140), on the same graphs and with the same answers: the checker and the
/// scheduler route a chain by one rule (`longest_or_first`).
#[cfg(test)]
mod longest_or_first_tests {
    use super::*;
    use ros_launch_manifest_types::{ChainRoute, PathDecl};

    fn ms(v: f64) -> Option<ros_launch_manifest_types::bound::Bound> {
        Some(ros_launch_manifest_types::bound::spelled(
            ros_launch_manifest_types::field_table::Context::Path,
            "max_latency",
            ros_launch_manifest_types::duration::Duration::from_millis_f64(v),
        ))
    }

    fn input(trigger: &[&str], out: &[&str], latency: f64) -> PathDecl {
        PathDecl {
            trigger: Some(ros_launch_manifest_types::Trigger::Input(
                trigger.iter().map(|s| s.to_string()).collect(),
            )),
            output: out.iter().map(|s| s.to_string()).collect(),
            max_latency: ms(latency),
            ..Default::default()
        }
    }

    fn timer(rate_hz: f64, out: &[&str], latency: f64) -> PathDecl {
        PathDecl {
            trigger: Some(ros_launch_manifest_types::Trigger::Timer {
                rate_hz,
                jitter: None,
            }),
            output: out.iter().map(|s| s.to_string()).collect(),
            max_latency: ms(latency),
            ..Default::default()
        }
    }

    /// A graph built the way `build_global_graph` lays one out: every node
    /// in scope 0, a topic joining each publisher to each subscriber.
    #[derive(Default)]
    struct G(GlobalDataflowGraph);

    impl G {
        fn node(mut self, fqn: &str, paths: &[(&str, PathDecl)]) -> Self {
            self.0.nodes.insert(
                fqn.to_string(),
                GlobalNode {
                    fqn: fqn.to_string(),
                    scope_id: 0,
                    paths: paths
                        .iter()
                        .map(|(n, p)| (n.to_string(), p.clone()))
                        .collect(),
                    subscribers: BTreeMap::new(),
                    publishers: BTreeMap::new(),
                    clients: BTreeMap::new(),
                    servers: BTreeMap::new(),
                    concurrency: None,
                    idle_inputs: Default::default(),
                },
            );
            self
        }

        /// `pubs` and `subs` as `node/endpoint`; a sub `(ref, sampled,
        /// transport)`.
        fn topic(mut self, name: &str, pubs: &[&str], subs: &[(&str, bool, f64)]) -> Self {
            let split = |r: &str| {
                let (n, e) = r.rsplit_once('/').expect("node/endpoint");
                (n.to_string(), e.to_string())
            };
            let g = &mut self.0;
            for p in pubs {
                let (n, e) = split(p);
                g.topic_publishers
                    .entry(name.into())
                    .or_default()
                    .push(n.clone());
                g.topic_pub_endpoints
                    .entry(name.into())
                    .or_default()
                    .push((n, e));
            }
            for (s, sampled, _) in subs {
                let (n, e) = split(s);
                if *sampled {
                    g.nodes
                        .get_mut(&n)
                        .expect("the subscriber's node")
                        .subscribers
                        .insert(
                            e.clone(),
                            ros_launch_manifest_types::EndpointProps {
                                state: Some(true),
                                ..Default::default()
                            },
                        );
                }
                g.topic_subscribers
                    .entry(name.into())
                    .or_default()
                    .push(n.clone());
                g.topic_sub_endpoints
                    .entry(name.into())
                    .or_default()
                    .push((n, e, *sampled));
            }
            for p in pubs {
                let (from, pub_endpoint) = split(p);
                for (s, sampled, transport) in subs {
                    let (to, sub_endpoint) = split(s);
                    let i = g.edges.len();
                    g.out_edges.entry(from.clone()).or_default().push(i);
                    g.in_edges.entry(to.clone()).or_default().push(i);
                    g.edges.push(GlobalEdge {
                        from: from.clone(),
                        to,
                        topic: name.into(),
                        pub_endpoint: pub_endpoint.clone(),
                        sub_endpoint,
                        max_transport_ms: (*transport > 0.0).then_some(*transport),
                        is_state: *sampled,
                    });
                }
            }
            self
        }

        /// A service: one server and one client, each `node/endpoint`.
        fn service(mut self, name: &str, server: &str, client: &str) -> Self {
            let split = |r: &str| {
                let (n, e) = r.rsplit_once('/').expect("node/endpoint");
                (n.to_string(), e.to_string())
            };
            self.0
                .services
                .push((name.to_string(), split(client), split(server)));
            self
        }

        fn try_route(
            &self,
            input: &str,
            output: &str,
            route: ChainRoute,
        ) -> Option<(f64, Vec<String>)> {
            let sg = subgraph_for_scope_path(
                &self.0,
                HashSet::from([0usize]),
                &[input.to_string()],
                &[output.to_string()],
            );
            let cp = critical_path(&sg, route)?;
            let paths = cp
                .vertices
                .into_iter()
                .map(|(n, p)| format!("{n}/{}", p.unwrap_or_else(|| "?".into())))
                .collect();
            Some((cp.total_ms, paths))
        }

        fn route(&self, input: &str, output: &str, route: ChainRoute) -> (f64, Vec<String>) {
            let sg = subgraph_for_scope_path(
                &self.0,
                HashSet::from([0usize]),
                &[input.to_string()],
                &[output.to_string()],
            );
            let cp = critical_path(&sg, route).expect("a route");
            let paths = cp
                .vertices
                .into_iter()
                .map(|(n, p)| format!("{n}/{}", p.unwrap_or_else(|| "?".into())))
                .collect();
            (cp.total_ms, paths)
        }
    }

    /// play_launch #224: the route a chain diagnostic prints names every
    /// path the total charges, in order, with the sampling each charged. A
    /// timer path in the middle (Autoware's emergency-stop operator between
    /// the MRM handler and the gate) used to be charged its period while the
    /// printed route named only the end nodes.
    #[test]
    fn the_printed_route_names_every_charged_step() {
        let g = G::default()
            .node("/src", &[("relay", input(&["x"], &["a"], 1.0))])
            .node("/mid", &[("on_timer", timer(30.0, &["b"], 5.0))])
            .node("/sink", &[("fwd", input(&["b"], &["out"], 1.0))])
            .topic("/x", &[], &[("/src/x", false, 0.0)])
            .topic("/a", &["/src/a"], &[("/mid/a", true, 0.0)])
            .topic("/b", &["/mid/b"], &[("/sink/b", false, 0.0)])
            .topic("/out", &["/sink/out"], &[]);
        for route in [ChainRoute::Latest, ChainRoute::Earliest] {
            let sg = subgraph_for_scope_path(
                &g.0,
                HashSet::from([0usize]),
                &["/x".to_string()],
                &["/out".to_string()],
            );
            let cp = critical_path(&sg, route).expect("a route");
            assert_eq!(
                cp.route_label(),
                "/src/relay → /mid/on_timer (+33.33ms sampling) → /sink/fwd",
                "{route:?}"
            );
            // Display only: the per-step sampling is the route's sampling
            // term, split, and the total is unchanged by naming it.
            let sum: f64 = cp.vertex_sampling_ms.iter().sum();
            assert!((sum - cp.sampling_cost_ms).abs() < 1e-9, "{route:?}");
            assert_eq!(cp.vertex_sampling_ms.len(), cp.vertices.len());
            assert_eq!(cp.nodes, ["/src", "/mid", "/sink"], "{route:?}");
        }
    }

    /// A loop on `/p/x`: a timer path (100 Hz, 2 ms) publishes it and reads
    /// the cached `m`. `/p/x` triggers a fast branch (5 ms) and a slow one
    /// (40 ms).
    fn branches_into_a_cache() -> G {
        G::default()
            .node("/p/fast", &[("main", input(&["x"], &["a"], 5.0))])
            .node("/p/slow", &[("main", input(&["x"], &["a"], 40.0))])
            .node("/p/loop", &[("tick", timer(100.0, &["x"], 2.0))])
            .topic(
                "/p/x",
                &["/p/loop/x"],
                &[("/p/fast/x", false, 0.0), ("/p/slow/x", false, 0.0)],
            )
    }

    /// rlm #71: on an earliest chain the fastest branch does not bound a
    /// value that waits in a cache. The slow branch can overwrite the new
    /// value with one made from an older input, and the reader finds that
    /// one.
    #[test]
    fn an_earliest_chain_takes_the_slowest_branch_into_a_cache() {
        let g = branches_into_a_cache().topic(
            "/p/m",
            &["/p/fast/a", "/p/slow/a"],
            &[("/p/loop/m", true, 0.0)],
        );
        let (ms, paths) = g.route("/p/x", "/p/x", ChainRoute::Earliest);
        assert_eq!(ms, 52.0, "40 + a period of 10 + 2");
        assert_eq!(paths, ["/p/loop/tick", "/p/slow/main", "/p/loop/tick"]);
    }

    /// The branches may meet before the cache: a relay (1 ms) without
    /// `sync:` runs on both, so its late run overwrites its early one.
    #[test]
    fn an_earliest_chain_takes_the_slowest_branch_that_met_before_a_cache() {
        let g = branches_into_a_cache()
            .node("/p/relay", &[("fwd", input(&["a"], &["m"], 1.0))])
            .topic(
                "/p/a",
                &["/p/fast/a", "/p/slow/a"],
                &[("/p/relay/a", false, 0.0)],
            )
            .topic("/p/m", &["/p/relay/m"], &[("/p/loop/m", true, 0.0)]);
        let (ms, paths) = g.route("/p/x", "/p/x", ChainRoute::Earliest);
        assert_eq!(ms, 53.0);
        assert_eq!(
            paths,
            [
                "/p/loop/tick",
                "/p/slow/main",
                "/p/relay/fwd",
                "/p/loop/tick"
            ]
        );
    }

    /// Two caches do not overwrite each other: a tick uses both values, so
    /// the first branch is enough on an earliest chain, and the last counts
    /// on a latest one.
    #[test]
    fn an_earliest_chain_takes_the_fastest_of_two_caches() {
        let g = branches_into_a_cache()
            .topic("/p/m", &["/p/fast/a"], &[("/p/loop/m", true, 0.0)])
            .topic("/p/m2", &["/p/slow/a"], &[("/p/loop/m2", true, 0.0)]);
        assert_eq!(g.route("/p/x", "/p/x", ChainRoute::Earliest).0, 17.0);
        assert_eq!(g.route("/p/x", "/p/x", ChainRoute::Latest).0, 52.0);
    }

    /// A hop no declared path accounts for may be a read through a cache, so
    /// an earliest chain takes the slowest branch there too.
    #[test]
    fn an_earliest_chain_takes_the_slowest_branch_into_an_unattributed_hop() {
        let g = G::default()
            .node("/p/fast", &[("main", input(&["in"], &["a"], 5.0))])
            .node("/p/slow", &[("main", input(&["in"], &["a"], 40.0))])
            .node("/p/sink", &[("tick", timer(100.0, &["out"], 1.0))])
            .topic(
                "/in",
                &[],
                &[("/p/fast/in", false, 0.0), ("/p/slow/in", false, 0.0)],
            )
            .topic(
                "/p/a",
                &["/p/fast/a", "/p/slow/a"],
                &[("/p/sink/a", false, 0.0)],
            )
            .topic("/p/out", &["/p/sink/out"], &[]);
        let (_, paths) = g.route("/in", "/p/out", ChainRoute::Earliest);
        assert_eq!(paths, ["/p/slow/main", "/p/sink/?"]);
    }

    /// Issue 0140: an input published inside the scope starts the chain at
    /// that publication, so its own link (1 ms) is charged on an earliest
    /// chain as on a latest one. The subscriber was a second, free start,
    /// and the earliest chain took it: 11 ms.
    #[test]
    fn an_input_published_in_the_scope_is_charged_its_link_on_either_route() {
        let g = G::default()
            .node("/p/src", &[("tick", timer(100.0, &["in"], 3.0))])
            .node("/p/sink", &[("fwd", input(&["in"], &["out"], 11.0))])
            .topic("/p/in", &["/p/src/in"], &[("/p/sink/in", false, 1.0)])
            .topic("/p/out", &["/p/sink/out"], &[]);
        for route in [ChainRoute::Latest, ChainRoute::Earliest] {
            let (ms, paths) = g.route("/p/in", "/p/out", route);
            assert_eq!(ms, 12.0, "{route:?}");
            assert_eq!(paths, ["/p/src/tick", "/p/sink/fwd"], "{route:?}");
        }
    }

    /// rlm K51's MRM shape (derive's `mrm_shape`): a sensor's fault reaches
    /// a handler, which calls the operator's `operate` service; the operator
    /// publishes `/cmd`. Variants differ in how the operator takes the call.
    fn mrm_shape(operator: &[(&str, PathDecl)]) -> G {
        G::default()
            .node("/sensor", &[("tick", timer(10.0, &["fault"], 1.0))])
            .node(
                "/handler",
                &[("decide", input(&["fault"], &["operate"], 40.0))],
            )
            .node("/operator", operator)
            .topic(
                "/fault",
                &["/sensor/fault"],
                &[("/handler/fault", false, 0.0)],
            )
            .topic("/cmd", &["/operator/cmd"], &[])
            .service("/operate", "/operator/operate", "/handler/operate")
    }

    fn reads(mut p: PathDecl, eps: &[&str]) -> PathDecl {
        p.reads = eps.iter().map(|s| s.to_string()).collect();
        p.reads_stated = true;
        p
    }

    /// derive's `a_selector_read_carries_no_route` (register K56, rlm #130),
    /// Autoware's MRM shape: the gate's `forward_auto` reads `mrm_state`
    /// only to choose its stored emergency command, so with `selects` no
    /// route passes through that read, and the stop goes through the
    /// operate request, the operator's timer and `forward_emergency`.
    #[test]
    fn a_selector_read_carries_no_route() {
        let g = |selector: bool| {
            let mut auto = reads(input(&["auto_cmd"], &["control_cmd"], 1.0), &["mrm_state"]);
            if selector {
                auto.selects
                    .insert("mrm_state".into(), vec!["emergency_cmd".into()]);
            }
            G::default()
                .node("/sensor", &[("tick", timer(10.0, &["fault"], 1.0))])
                .node(
                    "/handler",
                    &[("decide", input(&["fault"], &["operate", "mrm_state"], 40.0))],
                )
                .node(
                    "/operator",
                    &[("on_timer", timer(30.0, &["emergency_cmd"], 5.0))],
                )
                .node("/planner", &[("plan", timer(100.0, &["auto_cmd"], 1.0))])
                .node(
                    "/gate",
                    &[
                        ("forward_auto", auto),
                        (
                            "forward_emergency",
                            input(&["emergency_cmd"], &["control_cmd"], 1.0),
                        ),
                    ],
                )
                .topic(
                    "/fault",
                    &["/sensor/fault"],
                    &[("/handler/fault", false, 0.0)],
                )
                .topic(
                    "/mrm_state",
                    &["/handler/mrm_state"],
                    &[("/gate/mrm_state", true, 0.0)],
                )
                .topic(
                    "/auto",
                    &["/planner/auto_cmd"],
                    &[("/gate/auto_cmd", false, 0.0)],
                )
                .topic(
                    "/emergency",
                    &["/operator/emergency_cmd"],
                    &[("/gate/emergency_cmd", false, 0.0)],
                )
                .topic("/control", &["/gate/control_cmd"], &[])
                .service("/operate", "/operator/operate", "/handler/operate")
        };
        let (_, false_route) = g(false).route("/fault", "/control", ChainRoute::Earliest);
        assert!(
            false_route.iter().any(|p| p == "/gate/forward_auto"),
            "{false_route:?}"
        );
        let (_, route) = g(true).route("/fault", "/control", ChainRoute::Earliest);
        assert_eq!(
            route,
            [
                "/sensor/tick",
                "/handler/decide",
                "/operator/on_timer",
                "/gate/forward_emergency"
            ]
        );
    }

    /// derive's `an_earliest_route_crosses_a_request_to_its_handler`: a
    /// request that triggers a path is a triggering hop, and the route
    /// beats a slower sampled one on an earliest chain.
    #[test]
    fn an_earliest_route_crosses_a_request_to_its_handler() {
        let g = mrm_shape(&[
            ("serve", input(&["operate"], &["cmd"], 5.0)),
            ("slow", timer(1.0, &["cmd"], 5.0)),
        ])
        .topic(
            "/fault",
            &["/sensor/fault"],
            &[("/operator/fault_cache", true, 0.0)],
        );
        let (ms, paths) = g.route("/fault", "/cmd", ChainRoute::Earliest);
        assert_eq!(
            paths,
            ["/sensor/tick", "/handler/decide", "/operator/serve"]
        );
        assert_eq!(ms, 45.0, "the stimulus is free, then 40 + 5");
    }

    /// derive's `a_latched_request_is_read_by_default_and_by_reads`: a
    /// request no path is triggered by is read by the operator's timer path,
    /// by default and when it names the server in `reads:`, alike.
    #[test]
    fn a_latched_request_is_read_by_default_and_by_reads() {
        for on_timer in [
            timer(30.0, &["cmd"], 5.0),
            reads(timer(30.0, &["cmd"], 5.0), &["operate"]),
        ] {
            let g = mrm_shape(&[("on_timer", on_timer)]);
            let (_, paths) = g.route("/fault", "/cmd", ChainRoute::Latest);
            assert_eq!(
                paths,
                ["/sensor/tick", "/handler/decide", "/operator/on_timer"]
            );
        }
    }

    /// derive's `a_latched_request_no_path_reads_is_no_route`.
    #[test]
    fn a_latched_request_no_path_reads_is_no_route() {
        let g = mrm_shape(&[("on_timer", reads(timer(30.0, &["cmd"], 5.0), &[]))]);
        assert!(g.try_route("/fault", "/cmd", ChainRoute::Latest).is_none());
    }

    /// derive's `a_response_returns_only_to_a_waiting_callback`.
    #[test]
    fn a_response_returns_only_to_a_waiting_callback() {
        for waits in [true, false] {
            let done = if waits {
                input(&["operate"], &["ack"], 1.0)
            } else {
                reads(timer(1.0, &["ack"], 1.0), &[])
            };
            let g = mrm_shape(&[("serve", input(&["operate"], &["cmd"], 5.0))])
                .node(
                    "/handler",
                    &[
                        ("decide", input(&["fault"], &["operate"], 40.0)),
                        ("done", done),
                    ],
                )
                .topic("/ack", &["/handler/ack"], &[]);
            let r = g.try_route("/fault", "/ack", ChainRoute::Latest);
            assert_eq!(r.is_some(), waits, "{r:?}");
        }
    }
}
