//! Topic visibility over the MERGED launch tree (rlm K55,
//! `docs/design/visibility-and-exports.md` in ros-launch-manifest; the Linux
//! realizer's side is `docs/design/topic-visibility-linux.md`).
//!
//! rlm judges one contract file at a time
//! (`types::visibility::findings`, run per file by its five rules) and says
//! "a consumer that merges a launch tree re-judges on its merged view": an
//! endpoint in another file can lie outside a scope the one-file view calls
//! closed. This module is that re-judgment. Its scopes are the launch tree's
//! FILE scopes that have a contract: a contract whose root states `exports:`
//! closes its launch file and every launch scope under it, and a root-level
//! `topics.<t>.visibility: private` bounds `t` to that subtree. A node lies
//! inside a scope when its launch scope is that scope or under it.
//!
//! What stays rlm's per-file judgment, unchanged: inline `includes:` scopes
//! (play_launch does not map them onto launch scopes), `visibility-and-exports`
//! (one declaration, nothing to merge), a `private` topic that is also
//! `external:`, and `closure-unknown` for a `$(...)` name. What is judged
//! here, and only here:
//!
//! - `export-violated` (error): a contract-declared endpoint outside a closed
//!   file scope uses a name inside it that the scope does not export on that
//!   side, or a root-level `private` topic has a declared endpoint outside its
//!   file scope.
//! - `external-not-exported` (error): an `external:` side inside a closed
//!   ENCLOSING file scope (another file) that the enclosing scope does not
//!   export.
//! - `closure-unknown` (warning): a non-public name whose closure is unknown
//!   because a node's endpoints are not all stated (below).
//! - `export-unused` (info): a closed file scope's export that names nothing
//!   inside it, or that no endpoint outside it uses. The launch tree's root
//!   file scope is not judged: its outside is other trees.
//!
//! It also derives each name's model fields, `visibility` (the scope that
//! bounds it) and `closed`, which [`super::model_builder`] writes into
//! `TopicWiring`/`ServiceWiring`. `closed` is unknown, and never closed, when
//! a node that may touch the name has endpoints no contract fully states:
//!
//! - a launch node no contract declares (its wiring, if any, is derived from
//!   remaps: `ManifestIndex::derived_nodes`, or not known at all);
//! - a declared node whose contract states no endpoint and no `topics:`,
//!   `services:` or `actions:` list names it;
//! - a declared node the launch file remaps to a name its contract never
//!   wires it to (the contract omits that endpoint).
//!
//! Such a node makes every non-public name of a scope that holds it unknown
//! (rlm: "for every topic of its scope"), and so does one, anywhere, whose
//! launch remaps name the topic.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use ros_launch_manifest_check::{Diagnostic, Severity};
use ros_launch_manifest_model::Closure;
use ros_launch_manifest_types::{
    ExportsDecl, ExternalEndpointSide, ExternalSide, Visibility,
    visibility::{Kind, Side},
};

use super::{
    launch_dump::LaunchDump,
    manifest_loader::{
        ManifestIndex, ancestor_chain, qualify_name, resolve_endpoint_ref, resolve_node_fqn,
    },
};

/// A non-public name's model facts: the launch scope id that bounds it and
/// whether every endpoint the model knows lies inside.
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

/// One endpoint on a name in the merged wiring.
#[derive(Debug, Clone)]
struct Use {
    kind: Kind,
    fqn: String,
    side: Side,
    node: String,
    endpoint: String,
    /// Listed by a contract, not derived from the launch file's remaps.
    declared: bool,
}

/// One `topics:`/`services:`/`actions:` entry of a contract's root.
#[derive(Debug, Clone)]
struct Decl {
    kind: Kind,
    fqn: String,
    scope: usize,
    private: bool,
    external: Vec<Side>,
}

fn section(kind: Kind) -> &'static str {
    match kind {
        Kind::Topic => "topics",
        Kind::Service => "services",
        Kind::Action => "actions",
    }
}

fn word(kind: Kind) -> &'static str {
    match kind {
        Kind::Topic => "topic",
        Kind::Service => "service",
        Kind::Action => "action",
    }
}

fn side_word(kind: Kind, side: Side) -> &'static str {
    match (kind, side) {
        (Kind::Topic, Side::Producer) => "publisher",
        (Kind::Topic, Side::Consumer) => "subscriber",
        (_, Side::Producer) => "server",
        (_, Side::Consumer) => "client",
    }
}

/// The export list that lets an endpoint OUTSIDE the scope, on `outside`,
/// use a name of `kind` (as rlm's `visibility::export_list`).
fn export_list(e: &ExportsDecl, kind: Kind, outside: Side) -> (&Vec<String>, &'static str) {
    match (kind, outside) {
        (Kind::Topic, Side::Consumer) => (&e.out, "exports.out"),
        (Kind::Topic, Side::Producer) => (&e.inbound, "exports.in"),
        (Kind::Service, Side::Consumer) => (&e.services.server, "exports.services.server"),
        (Kind::Service, Side::Producer) => (&e.services.client, "exports.services.client"),
        (Kind::Action, Side::Consumer) => (&e.actions.server, "exports.actions.server"),
        (Kind::Action, Side::Producer) => (&e.actions.client, "exports.actions.client"),
    }
}

fn node_of(endpoint: &str) -> &str {
    endpoint.rsplit_once('/').map_or(endpoint, |(n, _)| n)
}

/// A closed file scope: its contract's root `exports:`.
struct Closed<'a> {
    scope: usize,
    ns: &'a str,
    exports: &'a ExportsDecl,
    file: String,
}

impl Closed<'_> {
    fn exports(&self, kind: Kind, outside: Side, fqn: &str) -> bool {
        export_list(self.exports, kind, outside)
            .0
            .iter()
            .any(|n| qualify_name(self.ns, n) == fqn)
    }
}

struct Tree<'a> {
    index: &'a ManifestIndex,
    /// Node FQN to its launch scope id.
    node_scope: HashMap<String, usize>,
    /// Nodes whose endpoints no contract fully states, with their launch
    /// scope (if known) and the absolute names their remaps target.
    unstated: BTreeMap<String, (Option<usize>, BTreeSet<String>)>,
    closed: Vec<Closed<'a>>,
    decls: Vec<Decl>,
    uses: Vec<Use>,
}

impl Tree<'_> {
    /// Whether launch scope `inner` is `outer` or lies under it.
    fn within(&self, outer: usize, inner: usize) -> bool {
        inner == outer || ancestor_chain(self.index, inner).contains(&outer)
    }

    fn scope_of(&self, node: &str) -> Option<usize> {
        self.node_scope.get(node).copied()
    }

    /// Whether `u`'s node is known to lie outside `scope`.
    fn outside(&self, scope: usize, u: &Use) -> bool {
        self.scope_of(&u.node)
            .is_some_and(|n| !self.within(scope, n))
    }

    /// rlm's "inside": declared in the scope's subtree, or used by a node
    /// in it.
    fn inside(&self, scope: usize, kind: Kind, fqn: &str) -> bool {
        self.decls
            .iter()
            .any(|d| d.kind == kind && d.fqn == fqn && self.within(scope, d.scope))
            || self.uses.iter().any(|u| {
                u.kind == kind
                    && u.fqn == fqn
                    && self
                        .scope_of(&u.node)
                        .is_some_and(|n| self.within(scope, n))
            })
    }

    fn file(&self, scope: usize) -> String {
        self.index.manifests.get(&scope).map_or_else(
            || format!("scope {scope}"),
            |m| m.contract_path.display().to_string(),
        )
    }
}

fn build<'a>(dump: &LaunchDump, index: &'a ManifestIndex) -> Tree<'a> {
    let mut manifests: Vec<_> = index.manifests.values().collect();
    manifests.sort_by_key(|m| m.scope_id);

    // Every launch node, and the containers among them (a container's own
    // endpoints are its loader's, never a topic of the system).
    let records = super::sched_loader::scheduled_records_from_dump(dump);
    let containers: HashSet<String> = dump
        .container
        .iter()
        .map(|c| super::sched_loader::fqn_for(dump, Some(c.namespace.as_str()), &c.name, c.scope))
        .collect();
    let mut node_scope: HashMap<String, usize> = HashMap::new();
    for r in &records {
        if let Some(s) = r.scope_id {
            node_scope.entry(r.fqn.clone()).or_insert(s);
        }
    }

    // Contract nodes, with whether their own declaration states endpoints.
    let mut declared: HashMap<String, bool> = HashMap::new();
    for m in &manifests {
        for (key, decl) in &m.manifest.nodes {
            let fqn = resolve_node_fqn(index, m.scope_id, &m.ns, key);
            node_scope.entry(fqn.clone()).or_insert(m.scope_id);
            let own = !(decl.publishers.is_empty()
                && decl.subscribers.is_empty()
                && decl.srv.is_empty()
                && decl.cli.is_empty());
            *declared.entry(fqn).or_default() |= own;
        }
    }

    let mut decls = Vec::new();
    // Contract-listed endpoints, and the names each node is wired to.
    let mut listed: HashSet<(Kind, String, String)> = HashSet::new();
    let mut wired: HashMap<String, HashSet<String>> = HashMap::new();
    let mut closed = Vec::new();
    for m in &manifests {
        if let Some(e) = &m.manifest.exports {
            closed.push(Closed {
                scope: m.scope_id,
                ns: &m.ns,
                exports: e,
                file: m.contract_path.display().to_string(),
            });
        }
        let mut note = |kind: Kind, key: &str, refs: [&Vec<String>; 2]| -> String {
            let fqn = qualify_name(&m.ns, key);
            for r in refs.into_iter().flatten() {
                let ep = resolve_endpoint_ref(index, m.scope_id, &m.ns, r);
                wired
                    .entry(node_of(&ep).to_string())
                    .or_default()
                    .insert(fqn.clone());
                listed.insert((kind, fqn.clone(), ep));
            }
            fqn
        };
        for (key, t) in &m.manifest.topics {
            let fqn = note(Kind::Topic, key, [&t.publishers, &t.subscribers]);
            decls.push(Decl {
                kind: Kind::Topic,
                fqn,
                scope: m.scope_id,
                private: t.visibility == Some(Visibility::Private),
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
        for (key, d) in &m.manifest.services {
            let fqn = note(Kind::Service, key, [&d.server, &d.client]);
            decls.push(Decl {
                kind: Kind::Service,
                fqn,
                scope: m.scope_id,
                private: false,
                external: sides(d.external),
            });
        }
        for (key, d) in &m.manifest.actions {
            let fqn = note(Kind::Action, key, [&d.server, &d.client]);
            decls.push(Decl {
                kind: Kind::Action,
                fqn,
                scope: m.scope_id,
                private: false,
                external: sides(d.external),
            });
        }
    }

    // Every endpoint the merged wiring knows, contract-listed or derived.
    let mut uses = Vec::new();
    let mut add = |kind: Kind, fqn: &str, side: Side, eps: &[String]| {
        for ep in eps {
            uses.push(Use {
                kind,
                fqn: fqn.to_string(),
                side,
                node: node_of(ep).to_string(),
                endpoint: ep.clone(),
                declared: listed.contains(&(kind, fqn.to_string(), ep.clone())),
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

    // The launch nodes whose endpoints no contract fully states.
    let mut unstated = BTreeMap::new();
    for r in records.iter().filter(|r| !containers.contains(&r.fqn)) {
        let targets: BTreeSet<String> = r
            .remaps
            .iter()
            .filter(|(from, to)| to.starts_with('/') && !from.starts_with("__"))
            .map(|(_, to)| to.clone())
            .collect();
        let names = wired.get(&r.fqn);
        let stated = match declared.get(&r.fqn) {
            None => false,
            Some(own) => {
                (*own || names.is_some())
                    && targets.iter().all(|t| names.is_some_and(|n| n.contains(t)))
            }
        };
        if !stated {
            unstated.insert(r.fqn.clone(), (r.scope_id, targets));
        }
    }

    Tree {
        index,
        node_scope,
        unstated,
        closed,
        decls,
        uses,
    }
}

/// Every name the tree declares or wires, sorted.
fn names(t: &Tree<'_>) -> Vec<(Kind, String)> {
    let mut out: Vec<(Kind, String)> = t
        .decls
        .iter()
        .map(|d| (d.kind, d.fqn.clone()))
        .chain(t.uses.iter().map(|u| (u.kind, u.fqn.clone())))
        .collect();
    out.sort();
    out.dedup();
    out
}

/// The scope that bounds `(kind, fqn)`, if any: a closed file scope it is
/// inside that exports it on neither side, or the file scope of a root-level
/// `private` declaration. Of several, the innermost: an endpoint can lie no
/// further out than the tightest bound.
fn bound_scope(t: &Tree<'_>, kind: Kind, fqn: &str) -> Option<usize> {
    let closed = t
        .closed
        .iter()
        .filter(|c| {
            t.inside(c.scope, kind, fqn)
                && !c.exports(kind, Side::Producer, fqn)
                && !c.exports(kind, Side::Consumer, fqn)
        })
        .map(|c| c.scope);
    let private = t
        .decls
        .iter()
        .filter(|d| d.kind == kind && d.fqn == fqn && d.private)
        .map(|d| d.scope);
    closed
        .chain(private)
        .max_by_key(|s| (ancestor_chain(t.index, *s).len(), std::cmp::Reverse(*s)))
}

fn closure(t: &Tree<'_>, kind: Kind, fqn: &str, scope: usize) -> Closure {
    let eps: Vec<&Use> = t
        .uses
        .iter()
        .filter(|u| u.kind == kind && u.fqn == fqn)
        .collect();
    if eps.iter().any(|u| t.outside(scope, u)) {
        return Closure::Known(false);
    }
    let mut unknown: BTreeSet<String> = eps
        .iter()
        .filter(|u| t.scope_of(&u.node).is_none())
        .map(|u| u.node.clone())
        .collect();
    for (node, (at, targets)) in &t.unstated {
        if at.is_some_and(|s| t.within(scope, s)) || targets.contains(fqn) {
            unknown.insert(node.clone());
        }
    }
    if unknown.is_empty() {
        Closure::Known(true)
    } else {
        Closure::Unknown {
            unknown_endpoints: unknown.into_iter().collect(),
        }
    }
}

/// Judge the merged tree: set [`ManifestIndex::visibility`] and append the
/// merged-view findings to `merge_diagnostics`. Call once every contract is
/// merged and the remap-derived wiring is in.
pub fn judge(dump: &LaunchDump, index: &mut ManifestIndex) {
    let (facts, diags) = {
        let t = build(dump, index);
        let mut facts = VisibilityFacts::default();
        for (kind, fqn) in names(&t) {
            let Some(scope) = bound_scope(&t, kind, &fqn) else {
                continue;
            };
            let b = Bound {
                scope,
                closed: closure(&t, kind, &fqn, scope),
            };
            match kind {
                Kind::Topic => facts.topics.insert(fqn, b),
                Kind::Service => facts.services.insert(fqn, b),
                Kind::Action => facts.actions.insert(fqn, b),
            };
        }
        let diags = findings(&t, &facts);
        (facts, diags)
    };
    index.visibility = facts;
    index.merge_diagnostics.extend(diags);
}

fn findings(t: &Tree<'_>, facts: &VisibilityFacts) -> Vec<Diagnostic> {
    let mut out: Vec<Diagnostic> = Vec::new();
    let mut push = |rule: &str, severity: Severity, path: String, message: String| {
        out.push(Diagnostic {
            rule_id: rule.to_string(),
            severity,
            message,
            path,
            span: None,
        });
    };
    let all = names(t);

    // Closed file scopes: a declared use from outside is exported on its side.
    for c in &t.closed {
        for (kind, fqn) in all.iter().filter(|(k, f)| t.inside(c.scope, *k, f)) {
            for u in t
                .uses
                .iter()
                .filter(|u| u.declared && u.kind == *kind && &u.fqn == fqn && t.outside(c.scope, u))
            {
                if !c.exports(*kind, u.side, fqn) {
                    let (_, list) = export_list(c.exports, *kind, u.side);
                    push(
                        "export-violated",
                        Severity::Error,
                        format!("{}.{fqn}", section(*kind)),
                        format!(
                            "{} '{}' outside the scope of {} uses {} '{fqn}' declared inside \
                             it, which is closed and does not list it in `{list}` (merged \
                             launch tree): export it there, or move the endpoint inside the \
                             scope",
                            side_word(*kind, u.side),
                            u.endpoint,
                            c.file,
                            word(*kind),
                        ),
                    );
                }
            }
        }
    }
    // A root-level `private` topic: no declared use outside its file scope.
    for d in t.decls.iter().filter(|d| d.private) {
        for u in t
            .uses
            .iter()
            .filter(|u| u.declared && u.kind == d.kind && u.fqn == d.fqn && t.outside(d.scope, u))
        {
            push(
                "export-violated",
                Severity::Error,
                format!("{}.{}", section(d.kind), d.fqn),
                format!(
                    "{} '{}' outside the scope of {} uses topic '{}', which is \
                     `visibility: private` there (merged launch tree): make it public, or \
                     move the endpoint inside the scope",
                    side_word(d.kind, u.side),
                    u.endpoint,
                    t.file(d.scope),
                    d.fqn,
                ),
            );
        }
    }
    // `external:` must be exported by every closed scope of ANOTHER file
    // around it (its own file is rlm's per-file judgment).
    for d in t.decls.iter().filter(|d| !d.external.is_empty()) {
        for c in t
            .closed
            .iter()
            .filter(|c| c.scope != d.scope && t.within(c.scope, d.scope))
        {
            for side in &d.external {
                if !c.exports(d.kind, *side, &d.fqn) {
                    let (_, list) = export_list(c.exports, d.kind, *side);
                    push(
                        "external-not-exported",
                        Severity::Error,
                        format!("{}.{}", section(d.kind), d.fqn),
                        format!(
                            "{} '{}' has an external {} (declared in {}), but the enclosing \
                             scope of {} is closed and does not list it in `{list}`: an \
                             external side lies outside the scope, so the launch tree \
                             contradicts itself. Export it there",
                            word(d.kind),
                            d.fqn,
                            side_word(d.kind, *side),
                            t.file(d.scope),
                            c.file,
                        ),
                    );
                }
            }
        }
    }
    // A non-public name whose closure cannot be said.
    for (kind, map) in [
        (Kind::Topic, &facts.topics),
        (Kind::Service, &facts.services),
        (Kind::Action, &facts.actions),
    ] {
        for (fqn, b) in map {
            let Closure::Unknown { unknown_endpoints } = &b.closed else {
                continue;
            };
            push(
                "closure-unknown",
                Severity::Warning,
                format!("{}.{fqn}", section(kind)),
                format!(
                    "{} '{fqn}' is not public in the scope of {}, but whether every endpoint \
                     lies inside cannot be said: no contract fully states the endpoints of {}. \
                     It is treated as open, never as closed",
                    word(kind),
                    t.file(b.scope),
                    unknown_endpoints.join(", "),
                ),
            );
        }
    }
    // An export nothing outside uses. The launch tree's root file scope is
    // not judged: its outside is other trees.
    for c in &t.closed {
        let enclosed = ancestor_chain(t.index, c.scope).iter().any(|a| {
            t.index
                .launch_scopes
                .get(a)
                .is_some_and(|s| s.is_file_scope())
        });
        if !enclosed {
            continue;
        }
        for kind in [Kind::Topic, Kind::Service, Kind::Action] {
            for side in [Side::Consumer, Side::Producer] {
                let (list, key) = export_list(c.exports, kind, side);
                for n in list {
                    let fqn = qualify_name(c.ns, n);
                    let message = if !t.inside(c.scope, kind, &fqn) {
                        format!(
                            "`{key}` of {} lists '{n}', but no {} '{fqn}' is declared or used \
                             inside its scope",
                            c.file,
                            word(kind)
                        )
                    } else if !t.uses.iter().any(|u| {
                        u.kind == kind && u.fqn == fqn && u.side == side && t.outside(c.scope, u)
                    }) {
                        format!(
                            "`{key}` of {} lists {} '{fqn}', and no {} outside its scope uses \
                             it in this launch tree",
                            c.file,
                            word(kind),
                            side_word(kind, side),
                        )
                    } else {
                        continue;
                    };
                    push("export-unused", Severity::Info, key.to_string(), message);
                }
            }
        }
    }
    out.sort_by(|a, b| (&a.rule_id, &a.path, &a.message).cmp(&(&b.rule_id, &b.path, &b.message)));
    out.dedup_by(|a, b| a.rule_id == b.rule_id && a.path == b.path && a.message == b.message);
    out
}

/// The Linux realizer's grouping of model nodes into processes
/// (`docs/design/topic-visibility-linux.md`, "Grouping"): a composable node
/// shares its container's process, every other node is its own. With
/// `process_per_composable` (isolated container mode) each composable is a
/// process of its own too.
pub fn linux_grouping(
    model: &ros_launch_manifest_model::SystemModel,
    process_per_composable: bool,
) -> BTreeMap<String, String> {
    let nodes = &model.structure.nodes;
    nodes
        .iter()
        .map(|(key, n)| {
            let group = match (&n.container, process_per_composable) {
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
pub fn linux_localities(
    model: &ros_launch_manifest_model::SystemModel,
    process_per_composable: bool,
) -> ros_launch_manifest_model::Localities {
    let placement: BTreeMap<String, String> = model
        .structure
        .nodes
        .keys()
        .map(|k| (k.clone(), "localhost".to_string()))
        .collect();
    let grouping = linux_grouping(model, process_per_composable);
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
        let l = linux_localities(&m, false).topics;
        assert_eq!(l["/in_container"], Locality::Local);
        assert_eq!(l["/across"], Locality::Host);
        assert_eq!(l["/public"], Locality::Open);
        assert_eq!(l["/unknown"], Locality::Open);
        // Isolated container mode: every composable its own process.
        let l = linux_localities(&m, true).topics;
        assert_eq!(l["/in_container"], Locality::Host);
    }
}
