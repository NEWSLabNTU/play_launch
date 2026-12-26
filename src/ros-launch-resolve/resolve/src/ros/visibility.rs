//! Topic visibility over the MERGED launch tree (rlm K55,
//! `docs/design/visibility-and-exports.md` in ros-launch-manifest; the Linux
//! realizer's side is `docs/design/topic-visibility-linux.md`).
//!
//! rlm judges one contract file with `types::visibility::findings`, and a
//! realizer that merges a launch tree with `findings_merged` over a
//! `MergedView` it builds (rlm #133). This module builds that view and calls
//! rlm; it judges no rule and derives no closure itself.
//!
//! The view's scopes are the launch tree's FILE scopes (group scopes fold
//! into their file, as in the model), named by their model scope keys along
//! the include chain; the launch tree's root file is the view's root. A
//! scope's `exports:` is its contract's root `exports:`. Declarations are
//! every contract's root `topics:`/`services:`/`actions:` entries; uses are
//! every endpoint of the merged wiring, contract-listed or derived from the
//! launch file's remaps, owned by its node's file scope. A scope's
//! `unstated_endpoints` are its launch nodes whose endpoints no contract
//! fully states:
//!
//! - a launch node no contract declares (its wiring, if any, is derived from
//!   remaps: `ManifestIndex::derived_nodes`, or not known at all);
//! - a declared node whose contract states no endpoint and no `topics:`,
//!   `services:` or `actions:` list names it;
//! - a declared node the launch file remaps to a name its contract never
//!   wires it to (the contract omits that endpoint).
//!
//! `findings_merged` gives the diagnostics; `wiring_facts` gives each name's
//! model `visibility` (the deepest restricting scope) and `closed`, which
//! [`super::model_builder`] writes into `TopicWiring`/`ServiceWiring` through
//! `model::Closure`'s conversion.
//!
//! rlm still judges each contract file alone as well (its five rules run per
//! file), and that is the only judgment of inline `includes:` scopes, which
//! this view does not map. Two per-file answers would repeat a merged one
//! and are dropped on one side: `visibility-and-exports` is kept from the
//! per-file rules only, and a root-level `external-not-exported` from the
//! merged view only (see `manifest_loader`).
//!
//! **`closed: { unknown_endpoints }` must never be treated as closed**, by
//! any consumer of the model: play_launch, nano-ros or anything else. Only
//! `closed: true` permits an optimization (dropping the wire side,
//! restricting it to a scope). Unknown means "not proven closed": treat the
//! name as open. rlm's `Closure::is_closed` and `model::locality` already
//! answer that way. Use them instead of matching on the field.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use ros_launch_manifest_check::{Diagnostic, Severity};
use ros_launch_manifest_model::Closure;
use ros_launch_manifest_types::{
    ExternalEndpointSide, ExternalSide,
    visibility::{
        Kind, MergedView, NameDecl, NameUse, ScopeNode, Side, findings_merged, wiring_facts,
    },
};

use super::{
    launch_dump::LaunchDump,
    manifest_loader::{ManifestIndex, resolve_endpoint_ref, resolve_node_fqn},
};

/// A non-public name's model facts: the launch file scope id that bounds it
/// and whether every endpoint the model knows lies inside (rlm's
/// `wiring_facts`).
#[derive(Debug, Clone, PartialEq)]
pub struct Bound {
    pub scope: usize,
    pub closed: Closure,
}

/// [`Bound`] for every non-public topic, service and action, by FQN. A name
/// absent here is public.
#[derive(Debug, Clone, Default)]
pub struct VisibilityFacts {
    pub topics: BTreeMap<String, Bound>,
    pub services: BTreeMap<String, Bound>,
    pub actions: BTreeMap<String, Bound>,
}

fn section(kind: Kind) -> &'static str {
    match kind {
        Kind::Topic => "topics",
        Kind::Service => "services",
        Kind::Action => "actions",
    }
}

fn node_of(endpoint: &str) -> &str {
    endpoint.rsplit_once('/').map_or(endpoint, |(n, _)| n)
}

/// The nearest file scope of a launch scope (itself, if it is one).
fn file_scope(index: &ManifestIndex, mut id: usize) -> Option<usize> {
    loop {
        let s = index.launch_scopes.get(&id)?;
        if s.is_file_scope() {
            return Some(id);
        }
        id = s.parent?;
    }
}

/// The merged view of `index`, and the launch file scope id of each view
/// path.
fn view(dump: &LaunchDump, index: &ManifestIndex) -> (MergedView, HashMap<Vec<String>, usize>) {
    // File scopes, by the include chain of their model keys from the tree's
    // root file (path []).
    let keys: HashMap<usize, String> = super::model_builder::scope_keys_by_key(dump)
        .into_iter()
        .map(|(k, id)| (id, k))
        .collect();
    let mut path_of: HashMap<usize, Vec<String>> = HashMap::new();
    for &id in keys.keys() {
        let mut chain = vec![id];
        let mut cur = index.launch_scopes.get(&id).and_then(|s| s.parent);
        while let Some(p) = cur {
            if let Some(f) = file_scope(index, p) {
                chain.push(f);
                cur = index.launch_scopes.get(&f).and_then(|s| s.parent);
            } else {
                break;
            }
        }
        chain.reverse();
        // The outermost file is the root, path [].
        let path = chain[1..].iter().map(|c| keys[c].clone()).collect();
        path_of.insert(id, path);
    }
    let owner = |scope: Option<usize>| -> Vec<String> {
        scope
            .and_then(|s| file_scope(index, s))
            .and_then(|f| path_of.get(&f).cloned())
            .unwrap_or_default()
    };

    let mut manifests: Vec<_> = index.manifests.values().collect();
    manifests.sort_by_key(|m| m.scope_id);

    // Every launch node with its scope; containers are not endpoints.
    let records = super::sched_loader::scheduled_records_from_dump(dump);
    let containers: HashSet<String> = dump
        .container
        .iter()
        .map(|c| super::sched_loader::fqn_for(dump, Some(c.namespace.as_str()), &c.name, c.scope))
        .collect();
    let mut node_scope: HashMap<String, Option<usize>> = HashMap::new();
    for r in &records {
        node_scope.entry(r.fqn.clone()).or_insert(r.scope_id);
    }

    // Contract nodes, whether their own declaration states endpoints, and
    // the names the contracts wire each node to.
    let mut declared: HashMap<String, bool> = HashMap::new();
    let mut wired: HashMap<String, HashSet<String>> = HashMap::new();
    let mut decls = Vec::new();
    for m in &manifests {
        for (key, decl) in &m.manifest.nodes {
            let fqn = resolve_node_fqn(index, m.scope_id, &m.ns, key);
            node_scope.entry(fqn.clone()).or_insert(Some(m.scope_id));
            let own = !(decl.publishers.is_empty()
                && decl.subscribers.is_empty()
                && decl.srv.is_empty()
                && decl.cli.is_empty());
            *declared.entry(fqn).or_default() |= own;
        }
        let scope = owner(Some(m.scope_id));
        let mut note = |key: &str, refs: [&Vec<String>; 2]| -> String {
            let fqn = super::manifest_loader::qualify_name(&m.ns, key);
            for r in refs.into_iter().flatten() {
                let ep = resolve_endpoint_ref(index, m.scope_id, &m.ns, r);
                wired
                    .entry(node_of(&ep).to_string())
                    .or_default()
                    .insert(fqn.clone());
            }
            fqn
        };
        for (key, t) in &m.manifest.topics {
            let fqn = note(key, [&t.publishers, &t.subscribers]);
            decls.push(NameDecl {
                kind: Kind::Topic,
                at: format!("topics.{fqn}"),
                fqn,
                scope: scope.clone(),
                visibility: t.visibility,
                external: match t.external {
                    Some(ExternalSide::Pub) => vec![Side::Producer],
                    Some(ExternalSide::Sub) => vec![Side::Consumer],
                    Some(ExternalSide::Both) => vec![Side::Producer, Side::Consumer],
                    None => vec![],
                },
            });
        }
        let sides = |e: Option<ExternalEndpointSide>| match e {
            Some(ExternalEndpointSide::Server) => vec![Side::Producer],
            Some(ExternalEndpointSide::Client) => vec![Side::Consumer],
            Some(ExternalEndpointSide::Both) => vec![Side::Producer, Side::Consumer],
            None => vec![],
        };
        let mut entry = |kind: Kind,
                         key: &str,
                         server: &Vec<String>,
                         client: &Vec<String>,
                         ext: Option<ExternalEndpointSide>| {
            let fqn = note(key, [server, client]);
            decls.push(NameDecl {
                kind,
                at: format!("{}.{fqn}", section(kind)),
                fqn,
                scope: scope.clone(),
                visibility: None,
                external: sides(ext),
            });
        };
        for (key, d) in &m.manifest.services {
            entry(Kind::Service, key, &d.server, &d.client, d.external);
        }
        for (key, d) in &m.manifest.actions {
            entry(Kind::Action, key, &d.server, &d.client, d.external);
        }
    }
    // Every endpoint of the merged wiring, contract-listed or derived.
    let mut uses = Vec::new();
    let mut add = |kind: Kind, fqn: &str, side: Side, eps: &[String]| {
        for ep in eps {
            uses.push(NameUse {
                kind,
                fqn: fqn.to_string(),
                side,
                owner: owner(node_scope.get(node_of(ep)).copied().flatten()),
                endpoint: ep.clone(),
                at: format!("{}.{fqn}", section(kind)),
            });
        }
    };
    for (fqn, t) in &index.topics {
        add(Kind::Topic, fqn, Side::Producer, &t.publishers);
        add(Kind::Topic, fqn, Side::Consumer, &t.subscribers);
    }
    for (fqn, s) in &index.services {
        add(Kind::Service, fqn, Side::Producer, &s.servers);
        add(Kind::Service, fqn, Side::Consumer, &s.clients);
    }
    for (fqn, a) in &index.actions {
        add(Kind::Action, fqn, Side::Producer, &a.servers);
        add(Kind::Action, fqn, Side::Consumer, &a.clients);
    }

    // The launch nodes whose endpoints no contract fully states, by scope.
    let mut unstated: HashMap<Vec<String>, BTreeSet<String>> = HashMap::new();
    for r in records.iter().filter(|r| !containers.contains(&r.fqn)) {
        let names = wired.get(&r.fqn);
        let stated = declared.get(&r.fqn).is_some_and(|own| {
            (*own || names.is_some())
                && r.remaps
                    .iter()
                    .filter(|(from, to)| to.starts_with('/') && !from.starts_with("__"))
                    .all(|(_, to)| names.is_some_and(|n| n.contains(to)))
        });
        if !stated {
            unstated
                .entry(owner(r.scope_id))
                .or_default()
                .insert(r.fqn.clone());
        }
    }

    let mut scopes: Vec<(Vec<String>, usize)> =
        path_of.iter().map(|(id, p)| (p.clone(), *id)).collect();
    scopes.sort_by(|a, b| (a.0.len(), &a.0).cmp(&(b.0.len(), &b.0)));
    let ids: HashMap<Vec<String>, usize> = scopes.iter().cloned().collect();
    let scopes = scopes
        .into_iter()
        .map(|(path, id)| {
            let m = index.manifests.get(&id);
            ScopeNode {
                at: if path.is_empty() {
                    String::new()
                } else {
                    format!("{}:", path.join("/"))
                },
                namespace: m.map_or_else(
                    || {
                        index
                            .launch_scopes
                            .get(&id)
                            .map_or("/".to_string(), |s| s.ns.clone())
                    },
                    |m| m.ns.clone(),
                ),
                exports: m.and_then(|m| m.manifest.exports.clone()),
                unresolved: Vec::new(),
                unstated_endpoints: unstated
                    .remove(&path)
                    .map(|s| s.into_iter().collect())
                    .unwrap_or_default(),
                path,
            }
        })
        .collect();
    (
        MergedView {
            scopes,
            decls,
            uses,
        },
        ids,
    )
}

/// Judge the merged tree through rlm (`findings_merged`, `wiring_facts`):
/// set [`ManifestIndex::visibility`] and append the findings to
/// `merge_diagnostics`. Call once every contract is merged and the
/// remap-derived wiring is in.
pub fn judge(dump: &LaunchDump, index: &mut ManifestIndex) {
    let (view, ids) = view(dump, index);
    let mut facts = VisibilityFacts::default();
    for ((kind, fqn), w) in wiring_facts(&view) {
        let (Some(path), Some(closed)) = (w.visibility, w.closed) else {
            continue;
        };
        let Some(&scope) = ids.get(&path) else {
            continue;
        };
        let b = Bound {
            scope,
            closed: closed.into(),
        };
        match kind {
            Kind::Topic => facts.topics.insert(fqn, b),
            Kind::Service => facts.services.insert(fqn, b),
            Kind::Action => facts.actions.insert(fqn, b),
        };
    }
    let diags = findings_merged(&view)
        .into_iter()
        // One declaration's two forms: rlm's per-file rule reports it, for
        // root and inline scopes alike.
        .filter(|f| f.rule != "visibility-and-exports")
        .map(|f| Diagnostic {
            rule_id: f.rule.to_string(),
            severity: match f.rule {
                "closure-unknown" => Severity::Warning,
                "export-unused" => Severity::Info,
                _ => Severity::Error,
            },
            message: format!("{} (merged launch tree)", f.message),
            path: f.at,
            span: None,
        })
        .collect::<Vec<_>>();
    index.visibility = facts;
    index.merge_diagnostics.extend(diags);
}

/// The Linux realizer's grouping of model nodes into processes
/// (`docs/design/topic-visibility-linux.md`, "Grouping"): a composable node
/// shares its container's process, every other node is its own. With
/// `processes` (isolated container mode) each composable is a
/// process of its own too.
///
/// Grouping alone never makes a name local: [`linux_localities`] passes it to
/// rlm's `locality`, which classes a name `open` unless its closure is
/// `true`. A closure that is `Unknown` is never treated as closed.
pub fn linux_grouping(
    model: &ros_launch_manifest_model::SystemModel,
    processes: &crate::ros::composable_processes::ComposableProcesses,
) -> BTreeMap<String, String> {
    let nodes = &model.structure.nodes;
    nodes
        .iter()
        .map(|(key, n)| {
            let group = match (&n.container, processes.own_process(key)) {
                (Some(c), false) => {
                    // The container as a model key: written relative or
                    // absolute in the launch file.
                    let abs = format!("/{}", c.trim_start_matches('/'));
                    if nodes.contains_key(c) {
                        c.clone()
                    } else {
                        abs
                    }
                }
                _ => key.clone(),
            };
            (key.clone(), group)
        })
        .collect()
}

/// Every topic, service and action's locality class on Linux, through rlm's
/// one derivation, `ros_launch_manifest_model::locality` (never computed
/// here). play_launch launches on one host, so every node is placed on it:
/// a closed name is `local` or `host`, never `bounded`, until placement
/// spans hosts.
///
/// A name whose `closed` is `Unknown` is `open`, never `local` or `host`:
/// unknown closure is never treated as closed. A consumer that acts on these
/// classes (an ACL, a partition, an intra-process-only publisher) must not
/// read `Unknown` as closed either.
pub fn linux_localities(
    model: &ros_launch_manifest_model::SystemModel,
    processes: &crate::ros::composable_processes::ComposableProcesses,
) -> ros_launch_manifest_model::Localities {
    let placement: BTreeMap<String, String> = model
        .structure
        .nodes
        .keys()
        .map(|k| (k.clone(), "localhost".to_string()))
        .collect();
    let grouping = linux_grouping(model, processes);
    ros_launch_manifest_model::locality(model, &placement, &grouping)
}

#[cfg(test)]
mod tests {
    use super::*;
    use ros_launch_manifest_model::{Locality, NodeInstance, SystemModel, TopicWiring};

    fn node(container: Option<&str>) -> NodeInstance {
        NodeInstance {
            container: container.map(str::to_string),
            ..Default::default()
        }
    }

    fn topic(
        pubs: &[&str],
        subs: &[&str],
        scope: Option<&str>,
        closed: Option<Closure>,
    ) -> TopicWiring {
        TopicWiring {
            msg_type: "T".into(),
            publishers: pubs.iter().map(|s| s.to_string()).collect(),
            subscribers: subs.iter().map(|s| s.to_string()).collect(),
            visibility: scope.map(str::to_string),
            closed,
        }
    }

    /// The model's visibility and closure, and the container layout, give
    /// rlm's classes: a closed topic inside one container is local, across
    /// processes host; a public one, or one whose closure is unknown, open.
    #[test]
    fn locality_follows_closure_and_containers() {
        let mut m = SystemModel::default();
        let n = &mut m.structure.nodes;
        n.insert("/c".into(), node(None));
        n.insert("/a".into(), node(Some("/c")));
        n.insert("/b".into(), node(Some("c")));
        n.insert("/d".into(), node(None));
        let t = &mut m.structure.topics;
        let yes = Some(Closure::Known(true));
        t.insert(
            "/in_container".into(),
            topic(&["/a/x"], &["/b/x"], Some("s"), yes.clone()),
        );
        t.insert(
            "/across".into(),
            topic(&["/a/x"], &["/d/x"], Some("s"), yes.clone()),
        );
        t.insert("/public".into(), topic(&["/a/x"], &["/b/x"], None, None));
        t.insert(
            "/unknown".into(),
            topic(
                &["/a/x"],
                &["/b/x"],
                Some("s"),
                Some(Closure::Unknown {
                    unknown_endpoints: vec!["/d".into()],
                }),
            ),
        );
        let l = linux_localities(
            &m,
            &crate::ros::composable_processes::ComposableProcesses::None,
        )
        .topics;
        assert_eq!(l["/in_container"], Locality::Local);
        assert_eq!(l["/across"], Locality::Host);
        assert_eq!(l["/public"], Locality::Open);
        assert_eq!(l["/unknown"], Locality::Open);
        // Isolated container mode: every composable its own process.
        let l = linux_localities(
            &m,
            &crate::ros::composable_processes::ComposableProcesses::All,
        )
        .topics;
        assert_eq!(l["/in_container"], Locality::Host);
        // A per-composable policy (#49): /b alone in a process of its own
        // leaves /a and /b in different processes; /a alone shares nothing
        // either; a policy naming neither keeps them together.
        for (own, local) in [("/b", false), ("/a", false), ("/other", true)] {
            let only = crate::ros::composable_processes::ComposableProcesses::Only(
                std::sync::Arc::new(move |n: &str| n == own),
            );
            let l = linux_localities(&m, &only).topics;
            let want = if local {
                Locality::Local
            } else {
                Locality::Host
            };
            assert_eq!(l["/in_container"], want, "{own} in its own process");
        }
    }
}
