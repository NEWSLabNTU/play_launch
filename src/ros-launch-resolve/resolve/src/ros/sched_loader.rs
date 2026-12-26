//! Load + validate the shared scheduling spec against a parsed launch dump.
//!
//! Linux is "validate now, apply later": we resolve for the `posix` target and
//! report, but do not (yet) apply `sched_setscheduler`/affinity to processes.

use ros_launch_manifest_types::OptBound;
use std::{
    collections::{BTreeMap, BTreeSet, HashMap},
    fmt,
    path::{Path, PathBuf},
};

use eyre::Result;
use ros_launch_manifest_sched::{
    ChainAwareDetail, ChainElement, Contradiction, MapError, MapWarning, MapperInput,
    MapperRegistry, PlatformResources, ResolvedChain, ResolvedTask, ResolvedTaskTable, SchedNode,
    band_violations, deadline_priority_contradictions, parse_platform_file,
    rate_priority_contradictions, types::Priority,
};
use tracing::{debug, info};

use crate::{
    config::SchedApplyMode,
    ros::{
        launch_dump::LaunchDump,
        manifest_loader::{ManifestIndex, contract_stem},
        sched_derive::mapper_input_via_model,
        sched_place, sched_search,
    },
};

/// The mappers `MapperRegistry::with_builtins()` registers — hardcoded here
/// (rather than asking the registry to enumerate itself, which its wave-1 API
/// doesn't expose) purely so an "unknown mapper" error can list the known
/// names.
const KNOWN_MAPPERS: &[&str] = &[
    "manual",
    "rate_monotonic",
    "deadline_monotonic",
    "chain_aware",
    sched_search::NAME,
];

/// One record in the launch dump that is a schedulable unit (regular node,
/// container, or composable/load_node — all of which are separate
/// fork+exec'd processes under isolated container mode), carrying enough
/// identity to build both the resolver's [`SchedNode`] view and the derive
/// pipeline's `MapperNode` view (which additionally needs the scope id to
/// look up contract facts in a [`ManifestIndex`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ScheduledRecord {
    /// Fully-qualified node name.
    pub fqn: String,
    /// Effective namespace (own namespace, falling back to scope namespace).
    pub scope_ns: String,
    /// The record's own scope id (for contract-fact lookup in a
    /// [`ManifestIndex`], which is keyed by the same scope ids). `None` when
    /// the record has no scope (e.g. the synthetic single-node dump built by
    /// `play_launch run`).
    pub scope_id: Option<usize>,
    /// The record's bare (unqualified) name, as declared in the launch file
    /// — matches the key manifests use for `nodes.<name>` contract entries.
    pub bare_name: String,
    /// The launch file's own `(from, to)` remaps for this node (phase 76).
    /// The only statement of wiring a launch file makes, and until now the
    /// only consumer was the spawn path.
    pub remaps: Vec<(String, String)>,
}

/// Effective namespace: the record's own namespace if non-empty, else the scope's ns.
fn effective_ns(own: Option<&str>, scope: Option<usize>, by_id: &HashMap<usize, &str>) -> String {
    let own = own.map(str::trim).filter(|s| !s.is_empty() && *s != "/");
    let ns = own
        .or_else(|| scope.and_then(|id| by_id.get(&id).copied()))
        .unwrap_or("/");
    // normalize to a single leading slash, no trailing slash
    let t = ns.trim_matches('/');
    if t.is_empty() {
        "/".to_string()
    } else {
        format!("/{t}")
    }
}

/// Join a namespace with a bare node name into a fully-qualified name.
pub(crate) fn join_fqn(ns: &str, bare: &str) -> String {
    if bare.starts_with('/') {
        bare.to_string()
    } else if ns == "/" || ns.is_empty() {
        format!("/{bare}")
    } else {
        format!("{}/{bare}", ns.trim_end_matches('/'))
    }
}

/// Core of `fqn_for`, parameterized on an already-built scope-id -> namespace
/// map so repeated calls (e.g. once per record) don't each rebuild it.
fn fqn_with(
    by_id: &HashMap<usize, &str>,
    namespace: Option<&str>,
    bare: &str,
    scope: Option<usize>,
) -> String {
    let ns = effective_ns(namespace, scope, by_id);
    join_fqn(&ns, bare)
}

/// Fully-qualified name for a record, using its own namespace (fallback: scope ns).
///
/// This is the single source of truth for FQN computation: both
/// `sched_nodes_from_dump` (building the resolver's node view) and the
/// actor-wiring build sites (looking up a member's resolved task in
/// `SchedPlan`) must agree on the same FQN for the same record, or lookups
/// silently miss. Callers pass the record's own `namespace` (may be `None`
/// or empty), its bare `name`, and its `scope` id; the scope's namespace is
/// used as a fallback when the record has no namespace of its own.
///
/// Builds the scope-id -> namespace map once per call; callers that need the
/// FQN for many records from the same dump (e.g. `sched_nodes_from_dump`)
/// should build the map once themselves and call `fqn_with` directly instead.
pub fn fqn_for(
    dump: &LaunchDump,
    namespace: Option<&str>,
    bare_name: &str,
    scope: Option<usize>,
) -> String {
    let by_id: HashMap<usize, &str> = dump.scopes.iter().map(|s| (s.id, s.ns.as_str())).collect();
    fqn_with(&by_id, namespace, bare_name, scope)
}

/// Flatten a launch dump into the resolver's dependency-free node view.
/// Regular nodes, containers, and composable nodes are all scheduled units on Linux:
/// under isolated container mode each composable is a fork+exec process.
///
/// Superseded as of the v2 derive pipeline (Phase 41.2) by
/// [`scheduled_records_from_dump`], which carries the extra identity
/// (`scope_id`/`bare_name`) the derive stage needs — kept as a lower-level
/// utility (and exercised directly by this module's own tests) since it's
/// still the simplest `Vec<SchedNode>` view for anything that wants to call
/// `ros_launch_manifest_sched::resolve` directly.
#[allow(dead_code)]
pub fn sched_nodes_from_dump(dump: &LaunchDump) -> Vec<SchedNode> {
    // Build scope-id → namespace map once; avoids O(N*M) per-record lookups.
    let by_id: HashMap<usize, &str> = dump.scopes.iter().map(|s| (s.id, s.ns.as_str())).collect();

    let mut out = Vec::new();

    for n in &dump.node {
        let bare = n
            .name
            .clone()
            .or_else(|| n.exec_name.clone())
            .unwrap_or_default();
        if bare.is_empty() {
            continue;
        }
        let ns = effective_ns(n.namespace.as_deref(), n.scope, &by_id);
        out.push(SchedNode {
            name: fqn_with(&by_id, n.namespace.as_deref(), &bare, n.scope),
            scope: ns,
        });
    }

    for c in &dump.container {
        if c.name.is_empty() {
            continue;
        }
        let ns = effective_ns(Some(c.namespace.as_str()), c.scope, &by_id);
        out.push(SchedNode {
            name: fqn_with(&by_id, Some(c.namespace.as_str()), &c.name, c.scope),
            scope: ns,
        });
    }

    for lc in &dump.load_node {
        if lc.node_name.is_empty() {
            continue;
        }
        // Under isolated container mode each composable is a fork+exec process,
        // so it is a schedulable unit and must be selectable.
        let ns = effective_ns(Some(lc.namespace.as_str()), lc.scope, &by_id);
        out.push(SchedNode {
            name: fqn_with(&by_id, Some(lc.namespace.as_str()), &lc.node_name, lc.scope),
            scope: ns,
        });
    }

    out
}

/// Flatten a launch dump into [`ScheduledRecord`]s — the same schedulable
/// units as [`sched_nodes_from_dump`] (regular nodes, containers, composable
/// nodes), but additionally carrying `scope_id` and `bare_name` so the derive
/// pipeline ([`crate::ros::sched_derive`]) can look up per-node contract
/// facts in a [`ManifestIndex`] (keyed by the same scope ids and declared
/// node names as the launch dump).
pub fn scheduled_records_from_dump(dump: &LaunchDump) -> Vec<ScheduledRecord> {
    let by_id: HashMap<usize, &str> = dump.scopes.iter().map(|s| (s.id, s.ns.as_str())).collect();

    let mut out = Vec::new();

    for n in &dump.node {
        let bare = n
            .name
            .clone()
            .or_else(|| n.exec_name.clone())
            .unwrap_or_default();
        if bare.is_empty() {
            continue;
        }
        let scope_ns = effective_ns(n.namespace.as_deref(), n.scope, &by_id);
        out.push(ScheduledRecord {
            fqn: fqn_with(&by_id, n.namespace.as_deref(), &bare, n.scope),
            scope_ns,
            scope_id: n.scope,
            bare_name: bare,
            remaps: n.remaps.clone(),
        });
    }

    for c in &dump.container {
        if c.name.is_empty() {
            continue;
        }
        let scope_ns = effective_ns(Some(c.namespace.as_str()), c.scope, &by_id);
        out.push(ScheduledRecord {
            fqn: fqn_with(&by_id, Some(c.namespace.as_str()), &c.name, c.scope),
            scope_ns,
            scope_id: c.scope,
            bare_name: c.name.clone(),
            remaps: c.remaps.clone(),
        });
    }

    for lc in &dump.load_node {
        if lc.node_name.is_empty() {
            continue;
        }
        let scope_ns = effective_ns(Some(lc.namespace.as_str()), lc.scope, &by_id);
        out.push(ScheduledRecord {
            fqn: fqn_with(&by_id, Some(lc.namespace.as_str()), &lc.node_name, lc.scope),
            scope_ns,
            scope_id: lc.scope,
            bare_name: lc.node_name.clone(),
            remaps: lc.remaps.clone(),
        });
    }

    out
}

/// FQNs of composable (load_node) records — the units v1 cannot schedule.
///
/// Not yet called outside tests + `sched_plan` (actor wiring is a later
/// phase-38 task); allowed dead in non-consumer builds.
#[allow(dead_code)]
pub fn composable_fqns(dump: &LaunchDump) -> std::collections::HashSet<String> {
    let by_id: HashMap<usize, &str> = dump.scopes.iter().map(|s| (s.id, s.ns.as_str())).collect();

    dump.load_node
        .iter()
        .filter(|lc| !lc.node_name.is_empty())
        .map(|lc| {
            let ns = effective_ns(Some(lc.namespace.as_str()), lc.scope, &by_id);
            join_fqn(&ns, &lc.node_name)
        })
        .collect()
}

/// Each composable node's container, by node FQN (phase 93 S5): the nodes
/// a container's executor runs. A standalone node is its own executor and is
/// absent.
pub(crate) fn composable_containers(dump: &LaunchDump) -> BTreeMap<String, String> {
    let by_id: HashMap<usize, &str> = dump.scopes.iter().map(|s| (s.id, s.ns.as_str())).collect();
    dump.load_node
        .iter()
        .filter(|lc| !lc.node_name.is_empty())
        .map(|lc| {
            let ns = effective_ns(Some(lc.namespace.as_str()), lc.scope, &by_id);
            let c = &lc.target_container_name;
            let container = if c.starts_with('/') {
                c.clone()
            } else {
                join_fqn(&effective_ns(None, lc.scope, &by_id), c)
            };
            (join_fqn(&ns, &lc.node_name), container)
        })
        .collect()
}

/// How a launch's containers run their composables, by container FQN.
#[derive(Debug, Clone, Default)]
pub struct Containers {
    /// One thread for all of them: `component_container`. The other
    /// executables start one or more per composable or several for all.
    pub single_threaded: std::collections::BTreeSet<String>,
    /// Those whose real-time composables run by rank where they have a process
    /// of their own. On the container's own executor they do only where it is
    /// one thread for all ([`Self::run_by_rank`]).
    pub ranked: std::collections::BTreeSet<String>,
}

impl Containers {
    pub fn of(dump: &LaunchDump, stock: bool) -> Self {
        let by_id: HashMap<usize, &str> =
            dump.scopes.iter().map(|s| (s.id, s.ns.as_str())).collect();
        let mut out = Self::default();
        for c in &dump.container {
            let ns = effective_ns(Some(c.namespace.as_str()), c.scope, &by_id);
            let fqn = join_fqn(&ns, &c.name);
            if is_multi_threaded(&c.executable, c.args.as_deref()) {
                continue;
            }
            if c.executable == "component_container" {
                out.single_threaded.insert(fqn.clone());
            }
            if !stock {
                out.ranked.insert(fqn);
            }
        }
        out
    }
}

impl Containers {
    /// Whether `node`, a composable or a container, has play_launch's executor.
    pub fn run_by_rank(&self, node: &str, index: &super::manifest_loader::ManifestIndex) -> bool {
        let container = index.executor_of.get(node);
        let executor = container.map_or(node, String::as_str);
        // A composable with a process of its own runs `component_node`,
        // whose executor is the ranked one wherever its container's would
        // be (play_launch's own, one thread), as on main.
        if container.is_some() && index.composable_processes.own_process(node) {
            return self.ranked.contains(executor);
        }
        // play_launch #49: a container that forks some of its composables
        // runs play_launch's isolated manager, whose executor does not run
        // by rank, so its thread composables are not ranked either.
        let forks = index
            .executor_of
            .iter()
            .any(|(n, c)| c == executor && index.composable_processes.own_process(n));
        // `component_container_isolated` gives each composable an rclcpp
        // executor (`--dedicated-executors`).
        self.ranked.contains(executor) && self.single_threaded.contains(executor) && !forks
    }
}

/// The composables that are threads of a container forking others
/// (play_launch #49), which `Containers::run_by_rank` does not rank.
pub fn threads_of_forking_containers(index: &super::manifest_loader::ManifestIndex) -> Vec<&str> {
    let own = |n: &str| index.composable_processes.own_process(n);
    let forking: std::collections::BTreeSet<&str> = index
        .executor_of
        .iter()
        .filter(|(n, _)| own(n))
        .map(|(_, c)| c.as_str())
        .collect();
    let mut out: Vec<&str> = index
        .executor_of
        .iter()
        .filter(|(n, c)| !own(n) && forking.contains(c.as_str()))
        .map(|(n, _)| n.as_str())
        .collect();
    out.sort_unstable();
    out
}

/// Whether a container runs its composables on several threads each.
pub fn is_multi_threaded(executable: &str, args: Option<&[String]>) -> bool {
    executable == "component_container_mt"
        || args
            .into_iter()
            .flatten()
            .any(|a| a == "--use_multi_threaded_executor")
}

/// `check --explain`'s note on composable tasks (phase 80, issue #0035):
/// every composable the plan gives a non-default task, with its container.
/// Only `--container-mode isolated` gives a composable a process of its own;
/// under `observable` (the default) and `stock` it is a thread pool inside
/// its container and runs at the container's task. `check` has no
/// `--container-mode`, so the note names the default and the modes that
/// cannot apply the task; `up` makes the same decision with the mode in
/// force (`execution::sched_plan::composable_tasks_not_applied`). Empty when
/// no composable carries a task.
pub fn render_composable_task_note(
    derived: &DerivedSchedPlan,
    containers: &BTreeMap<String, String>,
) -> String {
    render_composable_task_note_for(derived, containers, &Default::default())
}

/// The composables that carry a task only a process of their own applies,
/// and are threads under `processes` (play_launch #49): a composable the
/// policy gives a process has its task.
pub fn composables_with_unapplied_task<'a>(
    derived: &'a DerivedSchedPlan,
    containers: &'a BTreeMap<String, String>,
    processes: &crate::ros::composable_processes::ComposableProcesses,
) -> Vec<&'a str> {
    derived
        .plan
        .tasks
        .iter()
        .filter(|t| t.name != ros_launch_manifest_sched::DEFAULT_TASK)
        .filter(|t| t.sched_class.is_some() || t.core.is_some())
        .flat_map(|t| t.members.iter())
        .filter(|m| containers.contains_key(*m) && !processes.own_process(m))
        .map(String::as_str)
        .collect()
}

/// `render_composable_task_note` for the composables that are threads under
/// `processes`.
pub fn render_composable_task_note_for(
    derived: &DerivedSchedPlan,
    containers: &BTreeMap<String, String>,
    processes: &crate::ros::composable_processes::ComposableProcesses,
) -> String {
    use std::fmt::Write as _;

    let mut rows: Vec<(&str, &ResolvedTask, &str)> = derived
        .plan
        .tasks
        .iter()
        .filter(|t| t.name != ros_launch_manifest_sched::DEFAULT_TASK)
        // One that states only an execution time schedules nothing.
        .filter(|t| t.sched_class.is_some() || t.core.is_some())
        .flat_map(|t| {
            t.members
                .iter()
                .filter(|m| !processes.own_process(m))
                .filter_map(move |m| containers.get(m).map(|c| (m.as_str(), t, c.as_str())))
        })
        .collect();
    if rows.is_empty() {
        return String::new();
    }
    rows.sort_by(|a, b| a.0.cmp(b.0));

    let mut out = format!(
        "note: {} composable(s) carry a task only --container-mode isolated applies;\n  \
         under observable (the default) and stock a composable is a thread pool in its\n  \
         container and runs at the container's task:\n",
        rows.len()
    );
    for (fqn, task, container) in rows {
        let class = task.sched_class.as_deref().unwrap_or("SCHED_OTHER");
        let _ = writeln!(
            out,
            "  {fqn}: {} {} {} in {container}",
            task.name, class, task.priority
        );
    }
    out
}

/// Result of the v2 derive→override→validate pipeline (design §5, §6):
/// the final per-node plan (one [`ResolvedTask`] per node, except the
/// synthesized default task which stays grouped — see
/// [`flatten_to_one_task_per_node`]), plus which target/mapper produced it
/// and any non-fatal warnings collected along the way (band clamps,
/// unknown-override names, rate/deadline-vs-priority contradictions).
#[derive(Debug)]
pub struct DerivedSchedPlan {
    pub plan: ResolvedTaskTable,
    pub target: String,
    pub mapper: String,
    pub warnings: Vec<String>,
    /// Facts about the plan that are not defects: each priority tie, which
    /// runs first-come under `SCHED_FIFO` (rlm `proofs/docs/premises.md`).
    /// Shown as information, never counted with `warnings`.
    pub notes: Vec<String>,
    /// Per-node fqn -> why it ended up with its final priority/class (Phase
    /// 41.4, `--explain`). Every member of every task in `plan` has an entry.
    pub provenance: BTreeMap<String, Provenance>,
    /// Every node FQN that participates in at least one resolved `chains:`
    /// declaration (Phase 44.4) — populated straight from
    /// `MapperInput.chains`, independent of which mapper is selected
    /// (`chain_aware` or otherwise; "harmless" per the brief). Consumed at
    /// launch/replay time by the container co-location warning
    /// (`execution::sched_plan::chain_container_colocation_warnings`) —
    /// `derive_sched_plan`/`check` don't know the runtime `--container-mode`
    /// flag, so the warning itself can't be computed here (see that
    /// function's doc comment for the placement decision).
    pub chain_member_nodes: BTreeSet<String>,
    /// Number of raw rate/deadline-vs-priority contradictions
    /// (`ros_launch_manifest_sched::validate::scan_contradictions`) that
    /// [`should_suppress_contradiction`] filtered out as chain-drain-order-
    /// intended or override-derivative noise (45.1b) — surfaced in the
    /// structured summary line (45.1c) so suppression is visible, not silent.
    pub suppressed_contradictions: usize,
    // Phase 45.10 — the 45.4 embedding fields (`chains`/`nodes`/`ranks`/
    // `overrides`) were removed: the resolved plan is no longer embedded in
    // the model (`execution.sched` is gone), so there is nothing to carry
    // through to `model_builder`. `--explain` reads `provenance` above; the
    // co-location warning reads `chain_member_nodes`. Each consumer derives
    // its own realization from the shared `MapperInput`/chain algorithm.
}

/// Why a node ended up with its final scheduling placement (design §7
/// `--explain`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Provenance {
    /// An explicit `overrides.<selector>` entry in the platform file beat
    /// whatever the mapper derived (or promoted the node out of the
    /// non-RT default task). `selector` is the exact key used in the
    /// platform file's `overrides:` map.
    Override { selector: String },
    /// The mapper derived this placement from a timing fact. `fact` is a
    /// human-readable description of the fact and resulting priority, e.g.
    /// `"100 Hz → prio 38"`.
    Derived { mapper: String, fact: String },
    /// The `chain_aware` mapper derived this placement (Phase 44.4): `line`
    /// is the **already-fully-formatted** provenance string from the sched
    /// crate's [`ChainAwareDetail::provenance`] (e.g. `"derived(chain_aware:
    /// sensing_to_actuation segment drain 2/3) -> prio 44"`), optionally
    /// suffixed with `" (max over N paths)"` when the node's final priority
    /// was the max over more than one of its ranked paths (design step 6 —
    /// node projection). Kept as a **separate** variant from `Derived`
    /// rather than reusing it: `ChainAwareDetail::provenance` already
    /// contains its own `derived(chain_aware: ...)` wrapper, so passing it
    /// as `Derived::fact` would double-wrap under this type's `Display`
    /// impl (`derived(chain_aware: derived(chain_aware: ...))`).
    ChainAware { line: String },
    /// No timing fact and no override — landed in the non-RT default task.
    Default,
}

impl fmt::Display for Provenance {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Provenance::Override { selector } => write!(f, "override({selector})"),
            Provenance::Derived { mapper, fact } => write!(f, "derived({mapper}: {fact})"),
            Provenance::ChainAware { line } => write!(f, "{line}"),
            Provenance::Default => write!(f, "default (no timing facts)"),
        }
    }
}

/// `true` if `selector` names `fqn` exactly or matches its bare (last path
/// segment) name — the same vocabulary `[[assign]]`'s `nodes` selector and
/// a platform file's `overrides` keys share (mirrors the private
/// `node_selector_matches` in `ros_launch_manifest_sched::resolve`).
fn selector_matches(selector: &str, fqn: &str) -> bool {
    fqn == selector || fqn.rsplit('/').next() == Some(selector)
}

/// Explode every non-default task into one task per member, preserving all
/// other fields (priority/sched_class/core/class/...). The synthesized
/// default task is left grouped, matching the convention the built-in
/// derived mappers (`rate_monotonic`/`deadline_monotonic`) already use for
/// fact-less nodes.
///
/// This gives `apply_overrides` (and the validation helpers, which key off
/// `task.priority`/`task.members`) a uniform one-node-per-task shape to work
/// against, regardless of whether the plan came from a derived mapper
/// (already one-per-node) or the `manual` mapper (grouped by declared
/// task). Downstream consumers (`execution::sched_plan::SchedPlan::build`)
/// already invert every task's `members` into a per-FQN lookup, so this
/// reshaping is transparent to them — the resulting per-FQN knobs
/// (`priority`/`sched_class`/`core`/`task_name`) are identical either way.
fn flatten_to_one_task_per_node(table: &ResolvedTaskTable) -> ResolvedTaskTable {
    let mut tasks = Vec::with_capacity(table.tasks.len());
    for t in &table.tasks {
        if t.name == ros_launch_manifest_sched::DEFAULT_TASK {
            tasks.push(t.clone());
            continue;
        }
        for m in &t.members {
            tasks.push(ResolvedTask {
                members: vec![m.clone()],
                ..t.clone()
            });
        }
    }
    ResolvedTaskTable { tasks }
}

/// Apply a platform file's explicit `overrides` on top of an
/// already-flattened (one-task-per-node) derived plan — "override beats
/// derived, always" (design §5/§6). A selector matching no node anywhere in
/// the plan (including the default task) is a warning, not an error (the
/// spec may simply be ahead of the launch tree, e.g. authored for a node
/// that was since removed).
/// Scheduling classes for which `sched_setscheduler(2)` requires
/// `sched_priority == 0`. Any other value is not merely ignored — the syscall
/// rejects it with `EINVAL` — so a task carrying both a non-RT class and a
/// non-zero priority describes a state the kernel cannot be in.
///
/// Delegates to the manifest crate's typed policy rather than matching string
/// literals here. Two reasons: the set of non-RT classes is a property of the
/// policy, not of this function, so a second copy would drift; and
/// `PosixPolicyKind::parse` fails closed, whereas the literal match silently
/// answered "no, it is real-time" for anything it did not recognise — so a
/// typo'd class read as RT here and as `SCHED_OTHER` in the apply layer, which
/// is two different wrong answers to the same question.
///
/// An unparseable class is reported as non-RT (the conservative answer: it
/// suppresses the `class: real_time` claim rather than asserting one about a
/// value nobody can interpret). The parse error itself is raised where the
/// override is read, not swallowed here.
fn is_explicitly_non_rt(sched_class: Option<&str>) -> bool {
    match sched_class {
        None => false,
        Some(sc) => ros_launch_manifest_sched::PosixPolicyKind::parse(sc)
            .map(|kind| !kind.is_real_time())
            .unwrap_or(true),
    }
}

fn apply_overrides(
    table: &mut ResolvedTaskTable,
    overrides: &std::collections::BTreeMap<
        String,
        ros_launch_manifest_sched::PlatformOverrideEntry,
    >,
    warnings: &mut Vec<String>,
    overridden: &mut BTreeMap<String, String>,
) {
    use ros_launch_manifest_sched::PlatformOverrideEntry;

    for (selector, entry) in overrides {
        let PlatformOverrideEntry::Posix(posix) = entry else {
            // Raw (non-posix-target) override entries never reach here —
            // this pipeline only ever resolves for `target: posix`.
            continue;
        };

        if let Some(task) = table.tasks.iter_mut().find(|t| {
            t.name != ros_launch_manifest_sched::DEFAULT_TASK
                && t.members
                    .first()
                    .is_some_and(|m| selector_matches(selector, m))
        }) {
            if let Some(p) = posix.priority {
                task.priority = p.into();
            }
            if let Some(c) = posix.core {
                task.core = Some(c);
            }
            if let Some(sc) = &posix.sched_class {
                task.sched_class = Some(sc.clone());
                // Demoting a task out of the RT classes must drop its priority
                // with it. The mapper may already have derived an RT priority
                // for this node from its rate/deadline; leaving that in place
                // produces a task like `SCHED_OTHER 10`, which the kernel
                // cannot represent — `sched_setscheduler(2)` requires priority
                // 0 for SCHED_OTHER/BATCH/IDLE. The apply path ignores the
                // priority for those classes, so the process ends up at 0 and
                // every report saying otherwise is wrong. An explicit
                // `priority:` in the same override still wins, below.
                if is_explicitly_non_rt(Some(sc)) {
                    match posix.priority {
                        None => task.priority = Priority::Default,
                        Some(p) if p != 0 => {
                            warnings.push(format!(
                                "scheduling: override for `{selector}` sets {sc} with priority \
                                 {p}, but the kernel requires priority 0 for {sc} — the priority \
                                 will not take effect"
                            ));
                        }
                        Some(_) => {}
                    }
                }
            }
            // An override marks a task as deliberately managed, which for an
            // RT class means `real_time`. Do NOT apply that label to a task
            // the same override just pinned to SCHED_OTHER/BATCH/IDLE — it
            // reaches the user in `system_model.yaml`'s execution layer, where
            // `class: real_time` next to `sched_class: SCHED_OTHER` reads as a
            // contradiction. Nothing branches on `real_time` (only
            // `time_triggered` is ever tested), so leaving it unset is inert.
            if is_explicitly_non_rt(task.sched_class.as_deref()) {
                // The mapper already labelled this task `real_time` before the
                // override demoted it to SCHED_OTHER/BATCH/IDLE. Leaving the
                // label would ship `class: real_time` beside
                // `sched_class: SCHED_OTHER` in `system_model.yaml`'s execution
                // layer — a self-contradicting pair. Only that one label is
                // cleared: `time_triggered` carries v1 semantics this override
                // does not speak to. Nothing branches on `real_time`, so this
                // is inert beyond the artifact.
                if task.class.as_deref() == Some("real_time") {
                    task.class = None;
                }
            } else if task.class.is_none() {
                task.class = Some("real_time".to_string());
            }
            rebuild_posix_placement(task, posix, selector, warnings);
            if let Some(member) = task.members.first() {
                overridden.insert(member.clone(), selector.clone());
            }
            continue;
        }

        // Not found in any per-node task — check the default (non-RT)
        // task and promote the node out of it if present there.
        let promoted = table
            .tasks
            .iter_mut()
            .find(|t| t.name == ros_launch_manifest_sched::DEFAULT_TASK)
            .and_then(|default_task| {
                let idx = default_task
                    .members
                    .iter()
                    .position(|m| selector_matches(selector, m))?;
                Some(default_task.members.remove(idx))
            });

        if let Some(node_fqn) = promoted {
            // A priority-only override (no explicit sched_class) on a
            // previously non-RT node is assumed to mean "make this RT" —
            // SCHED_FIFO is the crate's own default for derived RT tasks.
            let sched_class = posix
                .sched_class
                .clone()
                .or_else(|| posix.priority.map(|_| "SCHED_FIFO".to_string()));
            overridden.insert(node_fqn.clone(), selector.clone());
            tasks_push_override(
                table,
                node_fqn.clone(),
                posix.priority.unwrap_or(0),
                sched_class,
                posix.core,
            );
            // `nice`, `cpus` and `uclamp` live only in the typed placement.
            if let Some(task) = table.tasks.last_mut() {
                rebuild_posix_placement(task, posix, selector, warnings);
            }
            continue;
        }

        let msg = format!(
            "scheduling: override for unknown node `{selector}` (no matching node in the derived plan)"
        );
        // Collect only — the caller (check_sched / SchedPlan::build) is the
        // single authoritative surfacing point (45.1a: fixes the 2x/3x
        // duplicate-print bug where this fired here AND at every print
        // site that loops `derived.warnings`).
        warnings.push(msg);
    }
}

/// Re-derive a task's typed `posix` placement after an override has been
/// applied, folding in the fields the stringly-typed trio cannot express:
/// `nice`, a multi-CPU `cpus` mask, and `uclamp`.
///
/// Called after `priority`/`core`/`sched_class` have already been merged, so
/// the task's own fields are the source of truth for policy and priority and
/// this only adds what they cannot carry.
fn rebuild_posix_placement(
    task: &mut ResolvedTask,
    ov: &ros_launch_manifest_sched::PosixOverride,
    selector: &str,
    warnings: &mut Vec<String>,
) {
    use ros_launch_manifest_sched::{PosixAffinity, PosixPlacement, PosixPolicyKind, PosixSched};

    let kind = match task.sched_class.as_deref() {
        Some(sc) => match PosixPolicyKind::parse(sc) {
            Ok(k) => k,
            // Unparseable classes are rejected at parse time; if one reaches
            // here the typed placement is simply left alone rather than
            // guessed at.
            Err(_) => return,
        },
        None => PosixPolicyKind::Other,
    };

    let priority = task
        .priority
        .level()
        .unwrap_or(0)
        .clamp(i32::MIN as i64, i32::MAX as i64) as i32;
    let nice = ov.nice.unwrap_or(0);

    let sched = match kind {
        PosixPolicyKind::Fifo => PosixSched::Fifo { priority },
        PosixPolicyKind::Rr => PosixSched::Rr { priority },
        PosixPolicyKind::Other => PosixSched::Other { nice },
        PosixPolicyKind::Batch => PosixSched::Batch { nice },
        PosixPolicyKind::Idle => PosixSched::Idle,
        PosixPolicyKind::Deadline => {
            // A reservation needs a runtime, a deadline and a period. An
            // override can name the policy but cannot conjure those numbers,
            // and inventing them is exactly what this phase removed elsewhere.
            warnings.push(format!(
                "scheduling: override for `{selector}` names SCHED_DEADLINE, but a reservation \
                 needs a declared `budget_us` and `reservations: required` — a policy name alone \
                 cannot produce runtime/deadline/period, so the placement is left as derived"
            ));
            return;
        }
    };

    // uclamp_min on an RT policy does nothing: RT tasks default to 1024/1024
    // and already request the maximum performance point under schedutil. Say
    // so rather than accepting a knob that silently has no effect.
    if ov.uclamp_min.is_some() && sched.is_real_time() {
        warnings.push(format!(
            "scheduling: override for `{selector}` sets `uclamp_min` on {}, where it is a no-op \
             — real-time tasks already default to 1024 and request the maximum performance \
             point. Use `uclamp_max` to run an RT task below it, or the system-wide \
             `sched_util_clamp_min_rt_default`.",
            kind.as_str()
        ));
    }

    let affinity = if !ov.cpus.is_empty() {
        PosixAffinity::Cpus {
            cpus: ov.cpus.clone(),
        }
    } else if let Some(c) = task.core {
        PosixAffinity::Cpus { cpus: vec![c] }
    } else {
        PosixAffinity::Inherit
    };

    let mut placement = PosixPlacement {
        sched,
        affinity,
        uclamp: None,
    };
    if ov.uclamp_min.is_some() || ov.uclamp_max.is_some() {
        placement.uclamp = Some((
            ov.uclamp_min.unwrap_or(0),
            ov.uclamp_max
                .unwrap_or(ros_launch_manifest_sched::UCLAMP_MAX),
        ));
    }

    match placement.validate() {
        Ok(()) => task.posix = Some(placement),
        Err(e) => warnings.push(format!(
            "scheduling: override for `{selector}` produced an invalid posix placement: {e}"
        )),
    }
}

fn tasks_push_override(
    table: &mut ResolvedTaskTable,
    node_fqn: String,
    priority: i64,
    sched_class: Option<String>,
    core: Option<u32>,
) {
    // `real_time` describes a task the override promoted INTO the RT classes.
    // An override that names SCHED_OTHER/BATCH/IDLE is doing the opposite —
    // pinning a node out of them — and labelling that `real_time` ships a
    // self-contradicting pair (`class: real_time` beside
    // `sched_class: SCHED_OTHER`) into `system_model.yaml`'s execution layer.
    let class = (!is_explicitly_non_rt(sched_class.as_deref())).then(|| "real_time".to_string());
    table.tasks.push(ResolvedTask {
        name: node_fqn.clone(),
        priority: priority.into(),
        sched_class,
        class,
        core,
        members: vec![node_fqn],
        ..Default::default()
    });
}

/// Every node FQN that participates in at least one of `chains`' elements
/// (Phase 44.4 membership fact). Shared by two call sites reading the exact
/// same `ResolvedChain`/`ChainElement` shape:
///
/// - [`derive_sched_plan`], walking a freshly-built `MapperInput::chains`;
/// - [`crate::sched::plan::SchedPlan::from_model`] (Phase
///   45.5), walking the model's already-resolved
///   `execution.sched.chains` — the SAME type, embedded verbatim
///   (`docs/design/system-model-sched-ssot.md` "Type sharing"), so no
///   second implementation (and no mapper re-run) is needed to reconstruct
///   membership on the model-reader path.
pub fn chain_member_nodes_from_chains(chains: &[ResolvedChain]) -> BTreeSet<String> {
    chains
        .iter()
        .flat_map(|c| c.elements.iter())
        .flat_map(|e| -> Vec<String> {
            match e {
                ChainElement::Segment {
                    nodes_in_topo_order,
                } => nodes_in_topo_order
                    .iter()
                    .map(|sn| sn.node.clone())
                    .collect(),
                ChainElement::Boundary { node, .. } => vec![node.clone()],
            }
        })
        .collect()
}

/// The v2 derive→override→validate pipeline (design §5, §6). Parses a
/// platform file (`.yaml` v2 schema or legacy `.toml`, dispatched by
/// extension — see `ros_launch_manifest_sched::parse_platform_file`),
/// selects the named mapper, derives a plan from launch+contract facts,
/// applies explicit overrides, then validates:
///
/// - **band violations** (only when `resources.rt_priority_band` is set):
///   `SchedApplyMode::Strict` errors, `Warn`/`Off` clamp-and-warn;
/// - **rate/deadline-vs-priority contradictions**: always reported as
///   warnings, never fatal (a hand override can legitimately diverge from
///   the contract's implied order — the operator should just see it).
///
/// `index` is the resolved contract index (if any manifests were loaded) —
/// `None` means every node gets a bare `MapperNode` (no timing facts), which
/// built-in mappers already default to the non-RT task.
pub fn derive_sched_plan(
    dump: &LaunchDump,
    index: Option<&ManifestIndex>,
    platform_path: &Path,
    requested_target: &str,
    mode: SchedApplyMode,
) -> Result<DerivedSchedPlan> {
    let file = parse_platform_file(platform_path).map_err(|e| {
        eyre::eyre!(
            "failed to parse platform file {}: {e}",
            platform_path.display()
        )
    })?;

    if file.target != requested_target {
        eyre::bail!(
            "platform file {} targets `{}`, but --target requested `{}`",
            platform_path.display(),
            file.target,
            requested_target,
        );
    }

    let registry = MapperRegistry::with_builtins();
    // Handled here and not in the registry: a mapper sees no release structure.
    let searched = file.priority_assignment == sched_search::NAME;
    let rule = if searched {
        sched_search::START
    } else {
        &file.priority_assignment
    };
    let mapper = registry.get(rule).ok_or_else(|| {
        eyre::eyre!(
            "unknown `priority_assignment: {}` in {} (known: {})",
            file.priority_assignment,
            platform_path.display(),
            KNOWN_MAPPERS.join(", "),
        )
    })?;

    // Declared execution costs, keyed by node selector, from the platform
    // file's `posix` overrides. This is the ONLY legitimate source for a cost:
    // before it existed, chain resolution substituted a path's declared
    // deadline, which made every feasibility verdict silently optimistic.
    let costs = Costs::of(&file);
    let budgets = &costs.budgets;
    // One derivation, two consumers (phase 78 W2): the mapper's input is read
    // off the resolved model by `ros-launch-manifest-derive`, the same
    // function nano-ros hands its realizer. The report names what the model
    // could not say; on a model this resolver built in-process every path
    // carries a trigger, and a scope path without a budget is skipped by
    // design, so neither is a warning here.
    let (input, report) = mapper_input_via_model(dump, index, &costs);
    for node in &input.nodes {
        let has: BTreeSet<&str> = node.paths.iter().map(|p| p.name.as_str()).collect();
        for path in costs.own_paths(&node.name) {
            eyre::ensure!(
                has.contains(path.as_str()),
                "{}: `overrides` states `budgets.{path}` for {}, and its contract has no such \
                 path (it has: {})",
                platform_path.display(),
                node.name,
                if has.is_empty() {
                    "none".to_string()
                } else {
                    has.iter().copied().collect::<Vec<_>>().join(", ")
                }
            );
        }
    }
    debug!(
        "sched: derived {} node(s), {} chain(s) from the model; {} path(s) without a trigger, \
         {} event chain(s) without a chain",
        input.nodes.len(),
        input.chains.len(),
        report.paths_without_trigger.len(),
        report.chains_skipped.len()
    );

    // Every node referenced by a resolved `chains:` declaration (44.4) —
    // independent of the selected mapper (only `chain_aware` acts on
    // `input.chains` for ranking, but chain *membership* is a pure data
    // fact, useful to every mapper/consumer — "harmless" per the brief).
    // Phase 45.5: this is the SAME walk `SchedPlan::from_model` now runs
    // over `execution.sched.chains` (the identical `ResolvedChain`/
    // `ChainElement` shape, embedded verbatim) — factored out so there is
    // one implementation for both the fresh-derive and model-reader paths.
    let chain_member_nodes = chain_member_nodes_from_chains(&input.chains);

    // Defensive FQN-consistency check (44.4 review, Important-3): a chain
    // segment resolves node identity from the CONTRACT side
    // (`manifest_loader::qualify_name`: scope namespace + bare name), while
    // the plan's node set comes from the LAUNCH-DUMP side
    // (`scheduled_records_from_dump`: node's own `namespace=` attribute
    // wins over scope namespace). These diverge for nodes using a bare
    // `namespace=` attribute outside a `<group>`/`<include>` boundary —
    // and a chain-resolved FQN missing from the plan's node set means the
    // chain_aware mapper would emit a phantom task no process ever matches
    // (the real node silently falls to the default task). Warn loudly
    // instead of letting that be a silent no-op. Full FQN unification is a
    // tracked follow-up (W4 report, "notes for W5").
    let mut warnings = Vec::new();
    // A chain skipped for a cycle is reported, never dropped in silence
    // (rlm docs/design/feedback-loops.md): the derivation names the cycle,
    // a release cycle with no delay element on it, and the chain is
    // ranked by nothing.
    for skipped in &report.chains_skipped {
        match skipped.reason {
            ros_launch_manifest_derive::ChainSkip::Cycle => warnings.push(format!(
                "scheduling: event chain `{}` is not ranked: its route meets an algebraic \
                 loop, a cycle with no delay element on it ({}). Mark the feedback input \
                 `sampled: true` and name the path that reads it in `reads:`",
                skipped.scope_path,
                skipped
                    .cycles
                    .iter()
                    .map(|c| c.join(" -> "))
                    .collect::<Vec<_>>()
                    .join("; ")
            )),
            ros_launch_manifest_derive::ChainSkip::LoopEnds => warnings.push(format!(
                "scheduling: event chain `{}` is not ranked: its input and output topics \
                 overlap, and only one topic at both ends states a feedback loop",
                skipped.scope_path
            )),
            // play_launch #120 (autoware-contract #144): every chain that is not ranked says
            // so. A reaction route that falls out here leaves its nodes in
            // the non-chain bucket, below every ranked chain, and nothing
            // said why.
            ros_launch_manifest_derive::ChainSkip::NoEndpoints => warnings.push(format!(
                "scheduling: event chain `{}` is not ranked: no publisher or subscriber of \
                 an input topic, or no publisher of an output topic, is inside its scope's \
                 subtree",
                skipped.scope_path
            )),
            ros_launch_manifest_derive::ChainSkip::NoRoute => warnings.push(format!(
                "scheduling: event chain `{}` is not ranked: no causal route of topics joins \
                 its inputs to its outputs (a hop through a service call, or a path that \
                 reads its input rather than being triggered by it, is not a topic route)",
                skipped.scope_path
            )),
            ros_launch_manifest_derive::ChainSkip::NoPathOnRoute => warnings.push(format!(
                "scheduling: event chain `{}` is not ranked: no hop on its route is a \
                 declared path with a trigger",
                skipped.scope_path
            )),
            // A scope path with no budget is not a chain, by design.
            ros_launch_manifest_derive::ChainSkip::NoBudget => {}
        }
    }
    {
        let plan_node_set: BTreeSet<&str> = input.nodes.iter().map(|n| n.name.as_str()).collect();
        for fqn in &chain_member_nodes {
            if !plan_node_set.contains(fqn.as_str()) {
                let msg = format!(
                    "scheduling: chain member `{fqn}` (contract-side FQN) does not match any \
                     schedulable node in the launch tree — its chain-derived priority would \
                     apply to no process (likely a namespace mismatch between the contract \
                     scope and the node's own `namespace=` attribute)"
                );
                // Collect only — see the comment at `apply_overrides`'s
                // unknown-selector warning (45.1a).
                warnings.push(msg);
            }
        }
    }

    // `map_with_diagnostics` (Phase 44.3, defaulted on the trait) works for
    // every mapper: built-ins fall back to `map` + empty diagnostics, only
    // `chain_aware` populates `details`/`warnings`.
    let (derived, diagnostics) = mapper
        .map_with_diagnostics(&input, &file.resources)
        .map_err(|e: MapError| {
            eyre::eyre!(
                "`priority_assignment: {}` failed to derive a plan: {e}",
                file.priority_assignment
            )
        })?;

    let mut plan = flatten_to_one_task_per_node(&derived);
    // Snapshot chain members' derived priorities so an override that lowers
    // one can be called out: "overrides win, always" stands, but a pin that
    // drops a chain member below its derived rank silently defeats the
    // chain's drain-toward-sink ordering — the integrator should hear that.
    let derived_chain_prio: BTreeMap<String, Priority> = plan
        .tasks
        .iter()
        .flat_map(|t| t.members.iter().map(move |m| (m.clone(), t.priority)))
        .filter(|(m, _)| chain_member_nodes.contains(m))
        .collect();
    let mut overridden: BTreeMap<String, String> = BTreeMap::new();
    apply_overrides(&mut plan, &file.overrides, &mut warnings, &mut overridden);

    // Reservations are derived AFTER overrides, so an explicit pin still wins
    // and an operator can opt a node out by naming a fixed policy for it.
    // Containers are exempt by construction — see `derive_reservations`.
    let container_fqns: BTreeSet<String> = {
        let by_id: HashMap<usize, &str> = dump
            .scopes
            .iter()
            .enumerate()
            .map(|(i, sc)| (i, sc.ns.as_str()))
            .collect();
        dump.container
            .iter()
            .filter(|c| !c.name.is_empty())
            .map(|c| fqn_with(&by_id, Some(c.namespace.as_str()), &c.name, c.scope))
            .collect()
    };
    derive_reservations(
        &mut plan,
        &file,
        &input,
        &container_fqns,
        budgets,
        &mut warnings,
    )?;
    // A stated cost rides on a fixed-priority task too, where it schedules
    // nothing: the run compares each callback with it.
    for task in &mut plan.tasks {
        if task.budget_us.is_none()
            && let [node] = &task.members[..]
        {
            // The run knows one figure for a node. One callback may take as long as
            // the longest of them.
            task.budget_us = costs.budget(node).max(costs.longest(node));
        }
    }
    report_jitter_placement(&plan, &input, &mut warnings);
    // Chain members an override pinned below their chain-derived rank
    // (45.1b): every contradiction where this node is the fact-implied
    // "should lead" side is a mechanical, already-explained downstream
    // consequence of THIS warning — see `should_suppress_contradiction`.
    let mut override_pinned_below_chain_rank: BTreeSet<String> = BTreeSet::new();
    for task in &plan.tasks {
        for member in &task.members {
            if let Some(derived_prio) = derived_chain_prio.get(member)
                && overridden.contains_key(member)
                && task.priority < *derived_prio
            {
                let msg = format!(
                    "override pins chain member `{member}` to priority {} (derived {}) — \
                     below its chain-derived rank; drain-toward-sink ordering within its \
                     chain is no longer guaranteed",
                    task.priority, derived_prio
                );
                // Collect only (45.1a) — see `apply_overrides`.
                warnings.push(msg);
                override_pinned_below_chain_rank.insert(member.clone());
            }
        }
    }

    let mut notes = Vec::new();
    let mut moved: BTreeMap<String, sched_search::Moved> = BTreeMap::new();
    if searched {
        match (index, &file.resources) {
            (
                Some(index),
                PlatformResources::Posix(ros_launch_manifest_sched::PosixResources {
                    rt_priority_band: Some(band),
                    isolated_cpus,
                    ..
                }),
            ) => {
                let pinned = overridden
                    .iter()
                    .filter(|(_, selector)| {
                        matches!(
                            file.overrides.get(*selector),
                            Some(ros_launch_manifest_sched::PlatformOverrideEntry::Posix(p))
                                if p.priority.is_some() || p.sched_class.is_some()
                        )
                    })
                    .map(|(node, _)| node.clone())
                    .collect();
                let model = super::sched_derive::pre_sched_model(dump, Some(index));
                let (found, placement) = sched_place::search(
                    &mut plan,
                    &sched_search::Facts {
                        index,
                        target: &file.target,
                        costs: &costs,
                        containers: &Containers::of(dump, index.composable_processes.stock()),
                        ranks: &super::callback_ranks::CallbackRanks::of_model(&model),
                        band: *band,
                        pinned: &pinned,
                        host: &super::host_terms::Host::for_search(&file.target, &file.measured),
                    },
                    &sched_place::Cpus {
                        usable: isolated_cpus,
                        sharing: &super::shm_inversion::domains(
                            &model,
                            &index.composable_processes,
                            |k| std::env::var(k).ok(),
                        ),
                    },
                );
                let (facts, wrong) = placement.describe();
                if let (SchedApplyMode::Strict, [first, ..]) = (mode, wrong.as_slice()) {
                    eyre::bail!("{first}");
                }
                notes.extend(facts);
                warnings.extend(wrong);
                let (facts, wrong) = found.describe();
                notes.extend(facts);
                warnings.extend(wrong);
                moved = found
                    .moved
                    .into_iter()
                    .map(|m| (m.node.clone(), m))
                    .collect();
            }
            _ => warnings.push(format!(
                "scheduling: {} has no contract to take limits from: the plan is {}'s",
                sched_search::NAME,
                sched_search::START
            )),
        }
    }

    // Chain-aware mapper diagnostics (Phase 44.4 §3): `BandTooNarrow` is a
    // real resource-fit problem (the platform's `rt_priority_band` can't
    // hold the ranked classes) — gated by `mode` like `band_violations`
    // below (Strict errors, Warn/Off clamp-and-warn — the mapper itself
    // already clamped, so there's nothing left to *do* here besides
    // surface it). `ChainInfeasible` is never fatal (a chain that consumes
    // its whole budget in sampling cost alone is a modeling fact, not a
    // band-fit violation — its members simply fall through to non-chain
    // ranking, same as the `chain-sampling-feasibility` checker warning at
    // manifest-load time).
    for w in &diagnostics.warnings {
        let msg = describe_map_warning(w);
        match w {
            MapWarning::BandTooNarrow { .. } if mode == SchedApplyMode::Strict => {
                eyre::bail!("{msg}");
            }
            // A tie is a fact about the plan, not a defect (rlm v0.3.66).
            MapWarning::UnmitigatedPriorityTie { .. } => notes.push(msg),
            _ => {
                // Collect only (45.1a) — see `apply_overrides`.
                warnings.push(msg);
            }
        }
    }

    // Band violations — only meaningful with an explicit posix band.
    if let PlatformResources::Posix(res) = &file.resources
        && let Some(band) = res.rt_priority_band
    {
        // `band_violations` compares every task's priority against the band
        // without looking at its scheduling class. `rt_priority_band` is a
        // REAL-TIME priority range, and a SCHED_OTHER task necessarily carries
        // priority 0 — `sched_setscheduler(2)` requires `sched_priority == 0`
        // for SCHED_OTHER/BATCH/IDLE. Passing those to the band check reported
        // every deliberately-best-effort node as a violation and then "clamped"
        // it into the RT band, so `check --explain` printed `SCHED_OTHER 10`:
        // a combination Linux cannot represent, and not what gets applied
        // (`sched::apply_to_tid` ignores priority for SCHED_OTHER, so the
        // kernel ends up at 0). In strict mode the same unfiltered list is
        // fatal, which would reject a valid platform file for pinning
        // best-effort work out of the RT band — exactly what `overrides` are
        // for.
        //
        // Only explicitly non-RT classes are skipped. A task with no
        // `sched_class` keeps its band check: absent an explicit class the
        // intent is unknown, and silently exempting it would hide real
        // violations.
        let violations: Vec<_> = band_violations(&plan, &band)
            .into_iter()
            .filter(|v| {
                plan.tasks
                    .iter()
                    .find(|t| t.name == v.task)
                    .is_none_or(|t| !is_explicitly_non_rt(t.sched_class.as_deref()))
            })
            .collect();
        if !violations.is_empty() {
            match mode {
                SchedApplyMode::Strict => {
                    let detail = violations
                        .iter()
                        .map(|v| {
                            format!(
                                "`{}` priority {} outside [{}, {}]",
                                v.task, v.priority, v.band.min, v.band.max
                            )
                        })
                        .collect::<Vec<_>>()
                        .join("; ");
                    eyre::bail!("scheduling: priority band violation(s): {detail}");
                }
                SchedApplyMode::Warn | SchedApplyMode::Off => {
                    for v in &violations {
                        let clamped = v.priority.clamp(v.band.min, v.band.max);
                        let msg = format!(
                            "scheduling: `{}` priority {} outside band [{}, {}], clamping to {}",
                            v.task, v.priority, v.band.min, v.band.max, clamped
                        );
                        // Collect only (45.1a) — see `apply_overrides`.
                        warnings.push(msg);
                        if let Some(t) = plan.tasks.iter_mut().find(|t| t.name == v.task) {
                            t.priority = clamped.into();
                        }
                    }
                }
            }
        }
    }

    // Rate/deadline-vs-priority contradictions (design §6): always
    // reported, never fatal. Cite the contract file(s) that declared the
    // contradicted facts — BOTH nodes' scopes (deduped when they resolve to
    // the same contract; in a multi-include launch tree they can legitimately
    // differ) — and the platform file that produced the final priority. The
    // sched crate's `Contradiction` type carries no location (it's a pure
    // host-agnostic pairwise scan), so these file references are attached on
    // the play_launch side instead of touching the sched crate (per the
    // brief's "do NOT change the sched crate unless trivial+additive").
    let scope_by_fqn = fqn_to_scope_id(dump);
    let contract_ref_for = |fqn: &str| -> Option<String> {
        let scope_id = scope_by_fqn.get(fqn).copied().flatten()?;
        let rm = index?.manifests.get(&scope_id)?;
        Some(format!("{} [{}]", rm.contract_path.display(), rm.channel))
    };
    // Every node whose final priority was set by an explicit override (45.1b
    // review): clause 2 of `should_suppress_contradiction` must not fold away
    // a contradiction whose winner is independently overridden.
    let overridden_nodes: BTreeSet<String> = overridden.keys().cloned().collect();
    let mut suppressed_contradictions = 0usize;
    // The RATE scan reads the DECLARED facts, not the mapper's `rate_hz` —
    // see `input_with_declared_rates` (issue #0056). The DEADLINE scan keeps
    // reading `input`: `deadline_us` is already the tightest declared
    // `max_latency`/`max_response`, which is a requirement the author wrote,
    // so there is no narrower mapper-side view to correct for.
    let rate_fact_input = input_with_declared_rates(&input, index);
    for c in rate_priority_contradictions(&rate_fact_input, &plan)
        .into_iter()
        .chain(deadline_priority_contradictions(&input, &plan))
    {
        // A searched order was chosen on response times, not on these facts.
        if moved.contains_key(&c.node_a)
            || moved.contains_key(&c.node_b)
            || should_suppress_contradiction(
                &c,
                &chain_member_nodes,
                &override_pinned_below_chain_rank,
                &overridden_nodes,
            )
        {
            suppressed_contradictions += 1;
            continue;
        }
        let ref_a = contract_ref_for(&c.node_a);
        let ref_b = contract_ref_for(&c.node_b);
        let contract_ref = match (ref_a, ref_b) {
            (Some(a), Some(b)) if a == b => a,
            (Some(a), Some(b)) => format!("{a}, {b}"),
            (Some(one), None) | (None, Some(one)) => one,
            (None, None) => "<contract unknown>".to_string(),
        };
        let msg = format!(
            "scheduling: `{}` vs `{}` priority order contradicts their `{}` order \
             (contract: {contract_ref}; platform file: {})",
            c.node_a,
            c.node_b,
            c.kind,
            platform_path.display(),
        );
        // Collect only (45.1a) — see `apply_overrides`.
        warnings.push(msg);
    }

    // A one-CPU set is the task's `core`, as the model states it.
    for task in &mut plan.tasks {
        task.core = model_placement(task).core;
    }

    let mut provenance = build_provenance(&plan, &input, rule, &overridden, &diagnostics.details);
    for (node, m) in moved {
        provenance.insert(
            node,
            Provenance::Derived {
                mapper: sched_search::NAME.to_string(),
                fact: format!("moved from {} -> prio {}", m.from, m.to),
            },
        );
    }

    Ok(DerivedSchedPlan {
        plan,
        target: file.target,
        mapper: file.priority_assignment,
        warnings,
        notes,
        provenance,
        chain_member_nodes,
        suppressed_contradictions,
    })
}

/// `<node_fqn>/<ep_name>` -> `Some(node_fqn)`, mirroring
/// `manifest_loader::split_endpoint_ref_for_check` (private to that module;
/// this is a one-line split, not worth widening its visibility for).
fn endpoint_ref_node_fqn(ep_ref: &str) -> Option<&str> {
    let pos = ep_ref.rfind('/')?;
    if pos == 0 {
        return None;
    }
    Some(&ep_ref[..pos])
}

/// The rate facts the contract AUTHOR declared, keyed by node FQN: every
/// `topics.<t>.rate_hz` on a topic this node publishes, plus every one of the
/// node's own `pub.<ep>.min_rate_hz`. Max wins — the fastest thing the author
/// said this node does.
///
/// # Why this is not `MapperNode.rate_hz`
///
/// Phase 78 narrowed `MapperNode.rate_hz` to the fastest TIMER trigger and
/// nothing else, and that ruling is about **ranking**: a promise is not a
/// period, so `rate_monotonic` must not derive a priority from one.
///
/// A contradiction scan asks a different question — does this hand-written
/// priority table disagree with what the author said they wanted? An author
/// who writes `min_rate_hz: 100` on one node and `10` on another, and then a
/// `system.toml` that inverts them, has written a contradiction whether or not
/// either number is a period the mapper may rank by. Reporting it costs
/// nothing (contradictions are warnings, never fatal) and staying silent loses
/// the only check that compares those two sources at all.
///
/// So the scan gets its own accessor and `MapperNode.rate_hz` is left alone.
/// Widening that field would undo phase 78 by the back door — the mapper would
/// start ranking by promises again, which is exactly what that phase removed.
/// Issue #0056: between `07be64dd` and this, every contract that stated its
/// rates the way the documentation teaches (`pub.<ep>.min_rate_hz` plus a
/// topic-level `rate_hz`, no `paths:` at all) arrived with `rate_hz: None` on
/// every node, so the scan iterated over nothing and reported nothing.
///
/// A topic's `derived_rate_hz` is deliberately NOT read: it is the graph's
/// consequence of a timer rather than something an author declared, and the
/// timer it was propagated from is already in `MapperNode.rate_hz` at its
/// source.
///
/// rlm register K17 records this as a decision, not a deviation from 4.1
/// ("a written consequence is never an input"): the scan's subject is the
/// author's promise itself, compared with an override's priority, and it
/// feeds no derivation. A written rate that disagrees with the graph is
/// judged separately, by `rate-mismatch`.
fn declared_rate_facts(index: Option<&ManifestIndex>) -> BTreeMap<String, f64> {
    use crate::ros::manifest_loader::resolve_node_fqn;

    let mut out: BTreeMap<String, f64> = BTreeMap::new();
    let Some(index) = index else {
        return out;
    };
    let mut consider = |fqn: &str, v: f64| {
        // A zero or negative rate is not a claim about speed (`0.0` would
        // order every node behind it); ignore it, as the old derivation did.
        if v > 0.0 {
            out.entry(fqn.to_string())
                .and_modify(|best| *best = best.max(v))
                .or_insert(v);
        }
    };

    // `topics.<t>.rate_hz`, attributed to every publisher of that topic.
    // `ResolvedTopic::publishers` already carries launch-reconciled endpoint
    // FQNs, so no re-qualification is needed here.
    for topic in index.topics.values() {
        let Some(rate) = topic.rate_hz else {
            continue;
        };
        for ep in &topic.publishers {
            if let Some(node_fqn) = endpoint_ref_node_fqn(ep) {
                consider(node_fqn, rate);
            }
        }
    }

    // `nodes.<n>.pub.<ep>.min_rate_hz`, straight off each manifest's own
    // declarations. A contract names a node by its bare name, so identity goes
    // through `resolve_node_fqn` — the one reconciliation point every consumer
    // uses (a node's own `namespace=` attribute wins over its scope's).
    for (scope_id, rm) in &index.manifests {
        for (bare_name, decl) in &rm.manifest.nodes {
            for props in decl.publishers.values() {
                if let Some(v) = props.min_rate_hz.hz() {
                    let fqn = resolve_node_fqn(index, *scope_id, &rm.ns, bare_name);
                    consider(&fqn, v);
                }
            }
        }
    }

    out
}

/// `input`, with each node's `rate_hz` widened to the max of the mapper's own
/// value (the fastest timer trigger) and the declared rate facts from
/// [`declared_rate_facts`].
///
/// A separate view rather than a mutation of `input`: the mapper has already
/// run on `input`, and everything else downstream (provenance, reservations,
/// the deadline scan) must keep seeing phase 78's narrow value. Only
/// `rate_priority_contradictions` reads this copy.
fn input_with_declared_rates(input: &MapperInput, index: Option<&ManifestIndex>) -> MapperInput {
    let declared = declared_rate_facts(index);
    let mut view = input.clone();
    if declared.is_empty() {
        return view;
    }
    for node in &mut view.nodes {
        if let Some(&d) = declared.get(&node.name) {
            node.rate_hz = Some(node.rate_hz.map_or(d, |r| r.max(d)));
        }
    }
    view
}

/// Turn fixed-priority tasks into `SCHED_DEADLINE` reservations, under
/// `reservations: required`.
///
/// # Why this is all-or-nothing, and why it is scoped
///
/// A deadline thread preempts every fixed-priority thread regardless of RT
/// priority — the kernel gives it a reservation instead of a number. So a band
/// holding both loses the ordering the mapper computed, and the divergence is
/// invisible in `system_model.yaml`. Hence: if any node in the RT band gets a
/// reservation, all of them must.
///
/// The rule is scoped to nodes that carry a **timing fact**, because an
/// inversion is only invisible between nodes that were ranked *against each
/// other*. Two exemptions follow:
///
/// - **Containers.** A component container declares no rate and no deadline —
///   it loads and forks, so it is a supervisor, not a periodic task. Reserving
///   one would spend admission bandwidth on a process that does almost nothing
///   steady-state. It keeps `SCHED_FIFO`. Without this exemption the phase
///   would be unusable: every launch with composable nodes has container
///   processes, whatever `--container-mode` says, so nearly every real system
///   would hit a hard error its author could not fix.
/// - **Nodes the mapper could not rank**, for the same reason.
///
/// # Where the numbers come from
///
/// `runtime` is the declared `budget_us` and nothing else — never a deadline
/// standing in for a cost. `period` is `1 / rate_hz`, propagated along a chain
/// from its source when the node itself declares no rate (a chain has one
/// triggering rate by construction, so inheriting it states a fact rather than
/// inventing one). `deadline` is the node's declared deadline, else the period
/// (the implicit-deadline assumption).
/// A declared `max_jitter` argues against best-effort placement.
///
/// Jitter is a *spread*, and on `SCHED_OTHER` the spread is whatever the run
/// queue happens to be: CFS gives no bound on when a woken task runs, so a
/// stability requirement expressed as jitter cannot be honoured there at all.
///
/// This REPORTS rather than promotes. Moving a node into the real-time band
/// changes what else can preempt it and can starve the band it came from, so
/// it is a decision for whoever owns the platform file — the mapper's job is
/// to make sure the contradiction is visible, not to resolve it silently.
fn report_jitter_placement(
    plan: &ros_launch_manifest_sched::ResolvedTaskTable,
    input: &ros_launch_manifest_sched::MapperInput,
    warnings: &mut Vec<String>,
) {
    let mut offenders: Vec<(String, f64)> = Vec::new();
    for task in &plan.tasks {
        let is_rt = task
            .posix
            .as_ref()
            .map(|p| p.sched.is_real_time())
            .unwrap_or(false);
        if is_rt {
            continue;
        }
        for member in &task.members {
            let tightest = input
                .nodes
                .iter()
                .filter(|n| &n.name == member)
                .flat_map(|n| n.paths.iter())
                .filter_map(|p| p.max_jitter_ms)
                .fold(f64::INFINITY, f64::min);
            if tightest.is_finite() {
                offenders.push((member.clone(), tightest));
            }
        }
    }
    if offenders.is_empty() {
        return;
    }
    offenders.sort_by(|a, b| a.0.cmp(&b.0));
    let listed: Vec<String> = offenders
        .iter()
        .map(|(n, ms)| format!("{n} ({ms:.2}ms)"))
        .collect();
    warnings.push(format!(
        "scheduling: {} node(s) declare a max_jitter but were placed best-effort: {}. \
         SCHED_OTHER puts no bound on when a woken task runs, so a jitter requirement cannot \
         be met there by construction. Raise their criticality or pin them in the platform \
         file's `overrides` — this is not promoted automatically, because moving a node into \
         the real-time band changes what it can preempt and what it starves.",
        offenders.len(),
        listed.join(", ")
    ));
}

fn derive_reservations(
    plan: &mut ResolvedTaskTable,
    file: &ros_launch_manifest_sched::PlatformFile,
    input: &ros_launch_manifest_sched::MapperInput,
    container_fqns: &BTreeSet<String>,
    budgets: &std::collections::BTreeMap<String, u64>,
    warnings: &mut Vec<String>,
) -> Result<()> {
    use ros_launch_manifest_sched::{PosixPlacement, PosixSched, ReservationMode};

    if file.reservations != ReservationMode::Required {
        return Ok(());
    }

    let late_us =
        match super::host_terms::Host::for_search(&file.target, &file.measured).release_latency() {
            ros_launch_rt_engine::Fact::Known(ns) => ns.div_ceil(1_000),
            ros_launch_rt_engine::Fact::Missing(_) => 0,
        };
    let mut eligible: Vec<(usize, u64, u64, u64)> = Vec::new(); // idx, runtime, deadline, period
    let mut missing_budget: Vec<String> = Vec::new();
    let mut exempt_containers: Vec<String> = Vec::new();
    let mut concurrent_nodes: Vec<String> = Vec::new();

    for (idx, task) in plan.tasks.iter().enumerate() {
        if task.name == ros_launch_manifest_sched::DEFAULT_TASK {
            continue;
        }
        // Only fixed-priority tasks are candidates; a best-effort task was
        // never in the RT band to begin with.
        let is_rt = task
            .posix
            .as_ref()
            .map(|p| p.sched.is_real_time())
            .unwrap_or(false);
        if !is_rt {
            continue;
        }

        let Some(node) = task.members.first() else {
            continue;
        };

        if container_fqns.contains(node) {
            exempt_containers.push(node.clone());
            continue;
        }

        // A reservation is PER THREAD. `play_launch` reserves the
        // thread-group leader and leaves siblings on SCHED_FIFO (phase 60 F2),
        // because sweeping one across a ROS node's ~11 threads would turn an
        // 8ms/100ms budget into 88% of a CPU at admission control. That is
        // sound only while the node's callbacks cannot run anywhere but the
        // leader — i.e. while they all serialise.
        //
        // F2 recorded this as "unsound for multi-threaded executors; refused
        // where detectable, documented where not". Phase 67 made it
        // detectable: a node declaring `concurrency.exclusive` that does not
        // put every path in one group is claiming its callbacks may run
        // concurrently, which is exactly the case the leader-only reservation
        // cannot cover.
        if input
            .nodes
            .iter()
            .any(|n| &n.name == node && n.claims_concurrency)
        {
            concurrent_nodes.push(node.clone());
            continue;
        }

        let Some(period_us) = node_period_us(input, node) else {
            // No timing fact — outside the rule's scope entirely.
            continue;
        };

        let Some(runtime_us) = budget_for(budgets, node) else {
            missing_budget.push(node.clone());
            continue;
        };

        // The response runs past the reservation's deadline by the release
        // latency, once for the wake-up and once more for a budget that comes
        // late, since the reservation's period is its timer's (#263). A limit
        // on the response leaves that much less for the reservation. Where
        // the runtime then no longer fits, the limit cannot be met and the
        // deadline is left as it is: `check` reports the response time.
        let deadline_us = match node_deadline_us(input, node) {
            Some(limit) => limit
                .checked_sub(2 * late_us)
                .filter(|&d| d >= runtime_us)
                .unwrap_or(limit),
            None => period_us,
        };
        eligible.push((idx, runtime_us, deadline_us, period_us));
    }

    if !missing_budget.is_empty() {
        missing_budget.sort();
        eyre::bail!(
            "`reservations: required` but {} node(s) in the real-time band carry a timing fact \
             and no declared `budget_us`: {}.\n\
             A reservation's runtime has exactly one legitimate source — a declared cost. \
             Substituting a deadline is the conflation this pipeline removed. Either declare \
             `budget_us` for each node above in the platform file's `overrides`, or set \
             `reservations: off` to keep fixed priorities.\n\
             (Mixing is refused because a SCHED_DEADLINE task preempts every SCHED_FIFO thread \
             regardless of priority, so a band holding both silently loses the order the mapper \
             computed.)",
            missing_budget.len(),
            missing_budget.join(", ")
        );
    }

    if !concurrent_nodes.is_empty() {
        concurrent_nodes.sort();
        warnings.push(format!(
            "scheduling: {} node(s) carry a timing fact but declare that their callbacks may \
             run concurrently, so no SCHED_DEADLINE reservation was derived for them: {}. A \
             reservation is per-thread — play_launch reserves the thread-group leader and \
             leaves siblings on SCHED_FIFO — which cannot cover callbacks that may run on \
             another thread. They keep fixed priority. Remove the `concurrency.exclusive` \
             declaration if the callbacks do in fact serialise.",
            concurrent_nodes.len(),
            concurrent_nodes.join(", ")
        ));
    }

    for (idx, runtime_ns_us, deadline_ns_us, period_ns_us) in eligible {
        let task = &mut plan.tasks[idx];
        // `SCHED_FLAG_DL_OVERRUN` delivers SIGXCPU when the reservation is
        // exceeded. It was wired in phase 60 and always off, because
        // `deadline_policy` is a v1 `[tasks.<name>]` field the v2 schema had
        // no way to author.
        //
        // Phase 67's `miss:` is that missing declaration, and it lives on the
        // CONTRACT rather than the platform file — which is the right home,
        // since how many misses a controller survives is a property of the
        // control law, not of the board. Any form of the declaration implies
        // detection: tolerating n per w means counting them, acting on one
        // means noticing it.
        let node_name = task.members.first().cloned().unwrap_or_default();
        let miss_facts: Vec<&ros_launch_manifest_sched::MapperMiss> = input
            .nodes
            .iter()
            .filter(|n| n.name == node_name)
            .flat_map(|n| n.paths.iter())
            .filter_map(|p| p.miss.as_ref())
            .collect();
        let derived_overrun = miss_facts.iter().any(|m| m.requires_detection());
        let overrun = task.deadline_policy.as_deref() == Some("fault") || derived_overrun;

        // An action Linux cannot deliver is reported, never silently
        // downgraded to what CBS happens to do.
        for m in &miss_facts {
            if let Some(action) = m.action
                && !action.is_enforceable_on_linux()
            {
                warnings.push(format!(
                    "scheduling: `{node_name}` declares miss.action `{}`, which Linux cannot \
                     enforce — CBS throttles an overrunning job to its next replenishment \
                     (that is `continue`), and dropping a release or interrupting a callback \
                     mid-execution needs cooperation from the node, which rclcpp offers no hook \
                     for. SIGXCPU on overrun IS delivered, so the node can implement the action \
                     itself; nothing else about the reservation changes.",
                    match action {
                        ros_launch_manifest_sched::MapperMissAction::SkipNext => "skip_next",
                        ros_launch_manifest_sched::MapperMissAction::Abort => "abort",
                        ros_launch_manifest_sched::MapperMissAction::Continue => "continue",
                    }
                ));
            }
        }
        let sched = PosixSched::Deadline {
            runtime_ns: runtime_ns_us * 1_000,
            deadline_ns: deadline_ns_us * 1_000,
            period_ns: period_ns_us * 1_000,
            overrun,
        };
        let affinity = task
            .posix
            .as_ref()
            .map(|p| p.affinity.clone())
            .unwrap_or_default();
        // A reservation cannot carry a CPU mask — its affinity may not be
        // narrower than its root domain. Placement comes from the cpuset
        // partition the process was started in.
        let affinity = match affinity {
            ros_launch_manifest_sched::PosixAffinity::Cpus { cpus } => {
                warnings.push(format!(
                    "scheduling: `{}` derives a SCHED_DEADLINE reservation, so its CPU pin \
                     ({cpus:?}) is dropped — a deadline thread's affinity may not be narrower \
                     than the root domain it was created on (sched_setattr returns EPERM). Its \
                     CPUs come from the cpuset partition it is launched inside.",
                    task.name
                ));
                ros_launch_manifest_sched::PosixAffinity::Inherit
            }
            other => other,
        };
        // The flag has to survive the MODEL boundary, not just this plan.
        // `up` reads the model and never the platform file, and rebuilds the
        // reservation from the portable task head — where it reads `overrun`
        // back out of `deadline_policy`. Setting only `PosixSched::Deadline`'s
        // flag here would derive a reservation that silently loses its
        // overrun notification the moment it round-trips, which is the same
        // shape as phase 60's defect where the model carried SCHED_DEADLINE
        // with no runtime or period.
        if derived_overrun && task.deadline_policy.is_none() {
            task.deadline_policy = Some("fault".to_string());
        }

        let placement = PosixPlacement {
            sched,
            affinity,
            uclamp: task.posix.as_ref().and_then(|p| p.uclamp),
        };
        placement.validate().map_err(|e| {
            eyre::eyre!(
                "`{}`: derived reservation is invalid: {e} (runtime {runtime_ns_us}us, \
                 deadline {deadline_ns_us}us, period {period_ns_us}us)",
                task.name
            )
        })?;
        task.posix = Some(placement);
        task.sched_class = Some("SCHED_DEADLINE".to_string());
        task.class = Some("real_time".to_string());
        // The portable head carries the reservation so it survives into
        // `system_model.yaml` and back out again. `up` reads the model, not the
        // platform file, so without these three a reserved node would resolve
        // to a policy with no parameters — which the apply layer rightly
        // refuses. The fields already existed for exactly this ("execution-time
        // budget — EDF/sporadic"); nothing populated them on a v2 path.
        task.budget_us = Some(runtime_ns_us);
        task.deadline_us = Some(deadline_ns_us);
        task.period_us = Some(period_ns_us);
    }

    if !exempt_containers.is_empty() {
        exempt_containers.sort();
        warnings.push(format!(
            "scheduling: {} kept SCHED_FIFO under `reservations: required` — a component \
             container loads and forks rather than running periodically, so it declares no rate \
             to build a reservation from and reserving one would spend admission bandwidth on a \
             supervisor",
            exempt_containers.join(", ")
        ));
    }

    Ok(())
}

/// A node's period in microseconds: its own declared rate, else the rate of a
/// chain it belongs to, propagated from that chain's timer boundary.
fn node_period_us(input: &ros_launch_manifest_sched::MapperInput, node: &str) -> Option<u64> {
    if let Some(n) = input.nodes.iter().find(|n| n.name == node)
        && let Some(hz) = n.rate_hz
        && hz > 0.0
    {
        // Down, never up: a reservation period longer than the timer's, 16667
        // us for 60 Hz, gives budgets more slowly than the runs come.
        return Some((1_000_000.0 / hz).floor() as u64);
    }

    // Chain propagation: a chain has ONE triggering rate by construction, so a
    // member that declares none inherits its source's. That is a statement of
    // fact, not an invention — unlike substituting a deadline for a cost.
    for chain in &input.chains {
        let member = chain.elements.iter().any(|e| match e {
            ros_launch_manifest_sched::ChainElement::Boundary { node: n, .. } => n == node,
            ros_launch_manifest_sched::ChainElement::Segment {
                nodes_in_topo_order,
                ..
            } => nodes_in_topo_order.iter().any(|sn| sn.node == node),
        });
        if !member {
            continue;
        }
        if let Some(period_ms) = chain.elements.iter().find_map(|e| match e {
            ros_launch_manifest_sched::ChainElement::Boundary { period_ms, .. } => Some(*period_ms),
            _ => None,
        }) {
            // Down as above, past what the division to milliseconds rounds off.
            return Some((period_ms * 1000.0 + 1e-6).floor() as u64);
        }
    }

    None
}

fn node_deadline_us(input: &ros_launch_manifest_sched::MapperInput, node: &str) -> Option<u64> {
    input
        .nodes
        .iter()
        .find(|n| n.name == node)
        .and_then(|n| n.deadline_us)
}

/// Look up a declared budget by full FQN or bare name, matching how
/// `posix_budgets` keys them.
pub(crate) fn budget_for(
    budgets: &std::collections::BTreeMap<String, u64>,
    node: &str,
) -> Option<u64> {
    stated_for(budgets, node).copied()
}

fn stated_for<'a, T>(stated: &'a BTreeMap<String, T>, node: &str) -> Option<&'a T> {
    stated.get(node).or_else(|| {
        node.rsplit('/')
            .next()
            .filter(|b| !b.is_empty())
            .and_then(|bare| stated.get(bare))
    })
}

/// What the platform file's `overrides:` say a node's executor and callbacks
/// cost, keyed as [`posix_budgets`] keys them.
#[derive(Debug, Clone, Default)]
pub struct Costs {
    /// `budget`, in microseconds.
    pub budgets: std::collections::BTreeMap<String, u64>,
    /// `budgets`, in microseconds: each path's own (#291).
    paths: std::collections::BTreeMap<String, BTreeMap<String, u64>>,
    /// `sleep_setup`, in nanoseconds: 0 where the executor sleeps until a point
    /// in time.
    sleep: std::collections::BTreeMap<String, u64>,
}

#[cfg(test)]
mod run_by_rank_tests {
    use super::*;
    use crate::ros::composable_processes::ComposableProcesses;

    /// Who runs by rank (play_launch #49): a composable with a process of
    /// its own runs `component_node`'s ranked executor wherever its
    /// container's would be ranked; a thread of a container that forks runs
    /// the isolated manager's, which is not ranked; a thread of one that
    /// forks nothing runs the container's.
    #[test]
    fn a_process_of_its_own_is_ranked_and_a_thread_of_a_forking_container_is_not() {
        let containers = Containers {
            single_threaded: ["/box".to_string()].into(),
            ranked: ["/box".to_string()].into(),
        };
        let index = |processes| {
            let mut i = super::super::manifest_loader::ManifestIndex::default();
            i.executor_of.insert("/detect".into(), "/box".into());
            i.executor_of.insert("/brake".into(), "/box".into());
            i.composable_processes = processes;
            i
        };
        let none = index(ComposableProcesses::None);
        assert!(containers.run_by_rank("/detect", &none));
        let all = index(ComposableProcesses::All);
        assert!(
            containers.run_by_rank("/brake", &all),
            "a process of its own"
        );
        let only = index(ComposableProcesses::Only(std::sync::Arc::new(|n: &str| {
            n == "/brake"
        })));
        assert!(
            containers.run_by_rank("/brake", &only),
            "a process of its own"
        );
        assert!(
            !containers.run_by_rank("/detect", &only),
            "a thread of a forking box"
        );
        assert_eq!(threads_of_forking_containers(&only), ["/detect"]);
        assert!(threads_of_forking_containers(&all).is_empty());
        // `component_container_isolated`: an rclcpp executor for each, and
        // play_launch's own only in a process of its own.
        let dedicated = Containers {
            single_threaded: Default::default(),
            ..containers.clone()
        };
        assert!(!dedicated.run_by_rank("/detect", &none));
        assert!(dedicated.run_by_rank("/brake", &all));
        // The manager of a container that forks does not run by rank.
        assert!(containers.run_by_rank("/box", &none));
        assert!(!containers.run_by_rank("/box", &all));
        // A container the plan does not rank ranks nothing.
        let stock = Containers::default();
        assert!(!stock.run_by_rank("/brake", &all));
    }
}

#[cfg(test)]
impl From<BTreeMap<String, u64>> for Costs {
    fn from(budgets: BTreeMap<String, u64>) -> Self {
        Self {
            budgets,
            ..Default::default()
        }
    }
}

impl Costs {
    pub(crate) fn of(file: &ros_launch_manifest_sched::PlatformFile) -> Self {
        let sleep = |ov: &ros_launch_manifest_sched::PosixOverride| {
            ov.sleep_setup.map(|d| d.as_nanos().max(0) as u64)
        };
        Self {
            budgets: posix_budgets(file),
            paths: stated_by_node(file, |ov| {
                let us = |d: &ros_launch_manifest_types::duration::Duration| {
                    (d.as_nanos().max(0) as u64).div_ceil(1_000)
                };
                (!ov.budgets.is_empty())
                    .then(|| ov.budgets.iter().map(|(p, d)| (p.clone(), us(d))).collect())
            }),
            sleep: stated_by_node(file, sleep),
        }
    }

    /// The node's `budget`: what a reservation gets.
    pub(crate) fn budget(&self, node: &str) -> Option<u64> {
        budget_for(&self.budgets, node)
    }

    /// The cost of the callback that `path` runs in: its own, else the node's.
    pub(crate) fn path(&self, node: &str, path: &str) -> Option<u64> {
        let own = stated_for(&self.paths, node).and_then(|p| p.get(path));
        own.copied().or_else(|| self.budget(node))
    }

    /// The cost of a callback that runs `paths`. One that no contract states a
    /// path for has the node's.
    pub(crate) fn callback(&self, node: &str, paths: &[String]) -> Option<u64> {
        if paths.is_empty() {
            return self.budget(node);
        }
        let mut costs = paths.iter().map(|p| self.path(node, p));
        costs.try_fold(0, |most, c| Some(most.max(c?)))
    }

    /// The most that any one callback of the node costs, as far as stated.
    pub(crate) fn longest(&self, node: &str) -> Option<u64> {
        let paths = stated_for(&self.paths, node);
        paths
            .and_then(|p| p.values().copied().max())
            .or_else(|| self.budget(node))
    }

    /// Every cost stated for the node, each once.
    pub(crate) fn all(&self, node: &str) -> BTreeSet<u64> {
        let own = stated_for(&self.paths, node)
            .into_iter()
            .flat_map(|p| p.values());
        own.copied().chain(self.budget(node)).collect()
    }

    /// The paths of `node` that have a cost of their own here.
    pub(crate) fn own_paths(&self, node: &str) -> impl Iterator<Item = &String> {
        stated_for(&self.paths, node)
            .into_iter()
            .flat_map(|p| p.keys())
    }

    pub(crate) fn sleep_setup(&self, node: &str) -> Option<u64> {
        budget_for(&self.sleep, node)
    }

    /// For a test about something else: every node of `nodes` that states no
    /// `sleep_setup` sleeps until a point in time.
    #[cfg(test)]
    pub(crate) fn punctual<'a>(mut self, nodes: impl Iterator<Item = &'a String>) -> Self {
        for n in nodes {
            if self.sleep_setup(n).is_none() {
                self.sleep.insert(n.clone(), 0);
            }
        }
        self
    }
}

/// Collect declared `budget_us` values from a platform file's `posix`
/// overrides, keyed by the override's node selector.
///
/// Selectors may be a full FQN or a bare node name; both are inserted so a
/// chain element can match either way, mirroring how `[[assign]].nodes`
/// selectors have always resolved.
pub(crate) fn posix_budgets(
    file: &ros_launch_manifest_sched::PlatformFile,
) -> std::collections::BTreeMap<String, u64> {
    // Phase 63: the platform file spells this `budget: 8000us`. Microseconds
    // are what the reservation derivation speaks, so convert once here.
    stated_by_node(file, |ov| ov.budget.map(|d| d.as_micros()))
}

fn stated_by_node<T: Clone>(
    file: &ros_launch_manifest_sched::PlatformFile,
    value: impl Fn(&ros_launch_manifest_sched::PosixOverride) -> Option<T>,
) -> std::collections::BTreeMap<String, T> {
    let mut out = std::collections::BTreeMap::new();
    for (selector, entry) in &file.overrides {
        let ros_launch_manifest_sched::PlatformOverrideEntry::Posix(ov) = entry else {
            continue;
        };
        let Some(value) = value(ov) else {
            continue;
        };
        out.insert(selector.clone(), value.clone());
        if !selector.starts_with('/') {
            out.insert(format!("/{selector}"), value);
        } else if let Some(bare) = selector.rsplit('/').next()
            && !bare.is_empty()
        {
            out.insert(bare.to_string(), value);
        }
    }
    out
}

/// Human-readable rendering of a [`MapWarning`] (Phase 44.3's chain-aware
/// mapper diagnostics), matching the style of this pipeline's other
/// `"scheduling: ..."` warnings.
fn describe_map_warning(w: &MapWarning) -> String {
    match w {
        MapWarning::UnmitigatedPriorityTie {
            priority, nodes, ..
        } => {
            // Band compression gives distinct facts distinct priorities and
            // equal facts one; a tie is that, stated. No mapper derives
            // SCHED_RR for it: RR's slice expiry preempts a job in favour of
            // an equal, which the response-time proof does not model.
            format!(
                "scheduling: {} share RT priority {priority} and run first-come under \
                 SCHED_FIFO: a job runs until it finishes or blocks, then the next of them \
                 that is ready. The response-time bound covers this, provided no job \
                 suspends or calls sched_yield partway through (ros-contract proofs/docs/premises.md).",
                nodes.join(", ")
            )
        }
        MapWarning::ChainInfeasible {
            chain,
            sampling_cost_ms,
            budget_ms,
        } => format!(
            "scheduling: chain '{chain}' is infeasible (sampling_cost {sampling_cost_ms:.2}ms \
             meets or exceeds its {budget_ms}ms budget from clock boundaries alone) — excluded \
             from priority shaping; its members keep their local-fact (non-chain) priorities. \
             See the `chain-sampling-feasibility` manifest diagnostic for the per-boundary \
             breakdown."
        ),
        MapWarning::ChainFeasibleWithoutWcet {
            chain,
            boundaries_without_wcet,
        } => {
            let (subject, pronoun) = if boundaries_without_wcet.len() == 1 {
                ("boundary", "it")
            } else {
                ("boundaries", "them")
            };
            format!(
                "scheduling: chain '{chain}' is feasible ON INCOMPLETE EVIDENCE — {subject} {} \
                 carr{} no measured WCET, so the sampling cost counted {pronoun} as ZERO \
                 execution time. The reported slack is an upper bound on what the chain can \
                 afford, not a statement about what it costs; supply a WCET to make the verdict \
                 mean what it says.",
                boundaries_without_wcet.join(", "),
                if boundaries_without_wcet.len() == 1 {
                    "ies"
                } else {
                    "y"
                },
            )
        }
        MapWarning::BandTooNarrow {
            distinct_classes,
            band_width,
            clamped,
        } => {
            let who = if clamped.is_empty() {
                String::new()
            } else {
                format!(" (clamped: {})", clamped.join(", "))
            };
            format!(
                "scheduling: rt_priority_band (width {band_width}) is narrower than the \
                 {distinct_classes} distinct priority classes remaining after every legal \
                 collapse — the lowest classes{who} were clamped into the band minimum \
                 (introduces cross-chain/bucket ties, never inversions)"
            )
        }
    }
}

/// `task`'s typed placement in the model's terms (`TaskPlatformSpec`, rlm
/// v0.3.66): the CPU, or the CPUs when more than one, the nice value of a
/// `SCHED_OTHER`/`SCHED_BATCH` task, and the utilization clamp. A run is built
/// from the model alone, so a field this leaves out is never applied (#0137,
/// GitHub #39).
pub fn model_placement(task: &ResolvedTask) -> ModelPlacement {
    use ros_launch_manifest_sched::{PosixAffinity, PosixSched};
    let mut out = ModelPlacement {
        core: task.core,
        ..Default::default()
    };
    let Some(placement) = &task.posix else {
        return out;
    };
    match placement.sched {
        PosixSched::Other { nice } | PosixSched::Batch { nice } if nice != 0 => {
            out.nice = Some(nice);
        }
        _ => {}
    }
    if let PosixAffinity::Cpus { cpus } = &placement.affinity {
        match cpus.as_slice() {
            [] => {}
            [one] => out.core = Some(*one),
            _ => {
                out.core = None;
                out.cpus = Some(cpus.clone());
            }
        }
    }
    out.uclamp = placement
        .uclamp
        .map(|(min, max)| ros_launch_manifest_sched::types::Uclamp {
            min: (min != 0).then_some(min),
            max: (max != 1024).then_some(max),
        });
    out
}

/// What [`model_placement`] gives.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ModelPlacement {
    pub core: Option<u32>,
    pub cpus: Option<Vec<u32>>,
    pub nice: Option<i32>,
    pub uclamp: Option<ros_launch_manifest_sched::types::Uclamp>,
}

/// The chain-aware contradiction-suppression predicate (45.1b, design study
/// §5.3). `scan_contradictions` (`ros_launch_manifest_sched::validate`) is a
/// generic, mapper- and chain-agnostic pairwise scan: for any two nodes with
/// a known `rate_hz`/`deadline_us` fact, it flags `(node_a, node_b)` when
/// `node_a`'s fact implies it should be prioritized at least as high as
/// `node_b`'s, but the FINAL plan gives `node_a` a strictly lower priority
/// than `node_b` — i.e. `node_b` is always the side that actually "won" the
/// final priority order despite the raw fact saying it shouldn't have.
///
/// The `chain_aware` mapper deliberately ranks its own members by
/// drain-toward-sink chain position, not by raw `rate_hz`/`deadline_us` — so
/// whenever the winning side (`node_b`) is a chain member, the "contradiction"
/// is the mapper doing exactly what it's documented to do, not a defect.
/// Real Autoware data (the 111-line flood this predicate was built against)
/// confirms this covers every false positive: in all 35 unique contradictions
/// produced by that plan, `node_b` was always a chain member — including the
/// 9 that are downstream echoes of the two `override pins chain member`
/// warnings (an override can only ever pin a node that IS a chain member, by
/// construction of that warning), so clause (1) alone happens to subsume
/// clause (2) on that dataset. Clause (2) stays as an explicit, independent
/// rule (not just relying on the coincidence above) for the case clause (1)
/// alone can't catch: an override could in principle pin a chain member so
/// far down that some entirely non-chain node ends up "winning" the pair —
/// that contradiction's `node_b` would NOT be a chain member, but it is
/// still a mechanical, already-explained consequence of the override (named
/// in `override_pinned_below_chain_rank`, built alongside the "override
/// pins" warning above), not new information — so it's folded here too
/// rather than emitted as an independent top-level warning.
///
/// Genuine signal — a contradiction between two nodes where neither is
/// chain-ranked and neither is an override-pinned chain member — is never
/// suppressed by either clause and is reported as before.
///
/// **Clause 2's double-override guard** (W1 review, Important): clause 2 only
/// fires when the winner (`node_b`) is NOT itself explicitly overridden
/// (`!overridden.contains(node_b)`). Clause 1 already handled the case where
/// `node_b` is a chain member, so clause 2 only ever reaches this check when
/// `node_b` is non-chain — and if that non-chain winner's priority is itself
/// the product of a *separate* operator override, the contradiction is a
/// two-override interaction, not a single mechanical consequence of `node_a`'s
/// pin: absent `node_a`'s override, `node_a` would sit at its (higher)
/// chain-derived rank, yet `node_b`'s independent override could still push it
/// above that rank, so the contradiction would persist. Attributing it solely
/// to `node_a`'s pin (and folding it away) would silently drop a genuinely
/// two-cause contradiction — the exact signal-loss this wave fights. So when
/// both sides are independently overridden, the contradiction survives.
fn should_suppress_contradiction(
    c: &Contradiction,
    chain_member_nodes: &BTreeSet<String>,
    override_pinned_below_chain_rank: &BTreeSet<String>,
    overridden: &BTreeSet<String>,
) -> bool {
    // Clause 1: the winner (node_b) is chain-ranked (drain-toward-sink), so
    // the "contradiction" against its raw timing fact is the mapper's own
    // documented design, not a defect.
    if chain_member_nodes.contains(&c.node_b) {
        return true;
    }
    // Clause 2: the loser (node_a) was pinned below its chain-derived rank by
    // a single override already named in an "override pins chain member"
    // warning — AND the winner (node_b) is not itself independently
    // overridden (else the pair is a two-override interaction; see the
    // double-override guard note above).
    override_pinned_below_chain_rank.contains(&c.node_a) && !overridden.contains(&c.node_b)
}

/// Category id for a sched warning message (45.1c) — a `rule_id`-equivalent
/// matching the manifest-checker's convention (`check/src/rules/*.rs`,
/// e.g. `qos-compat`, `state-consistency`) closely enough to `grep`/filter
/// on, without introducing a full `Diagnostic` for warnings that (unlike the
/// manifest checker's) have no source span to render — see
/// `render_sched_warnings_summary`'s doc comment for why
/// `codespan-reporting` isn't used here. Matched by literal prefix/substring
/// against this file's own `format!` templates (`apply_overrides`,
/// `derive_sched_plan`, `describe_map_warning`) — brittle to template wording
/// changes by construction, but every template is defined a few lines above
/// its match arm here, in the same file.
///
/// Covers exactly the warnings [`derive_sched_plan`] can push into
/// [`DerivedSchedPlan::warnings`] — the only warnings this renderer ever
/// sees. The `time_triggered`/`SCHED_DEADLINE not applied` warning is
/// deliberately NOT categorized here: it originates in
/// `execution::sched_plan::SchedPlan::{build,from_model}` (the runtime apply
/// path), lands in a different struct (`SchedPlan::warnings`), and is
/// surfaced there via its own `tracing::warn!` — it never reaches
/// `derive_sched_plan`/`check_sched`, so a branch for it here would be dead.
fn categorize_sched_warning(msg: &str) -> &'static str {
    if msg.starts_with("scheduling: override for unknown node") {
        "sched:override-unknown-node"
    } else if msg.starts_with("scheduling: chain member") {
        "sched:fqn-mismatch"
    } else if msg.starts_with("override pins chain member") {
        "sched:override-inversion"
    } else if msg.contains("is infeasible (sampling_cost") {
        "sched:chain-infeasible"
    } else if msg.starts_with("scheduling: rt_priority_band") {
        "sched:band-too-narrow"
    } else if msg.contains("outside band [") {
        "sched:band-violation-clamp"
    } else if msg.contains("priority order contradicts") {
        "sched:contradiction"
    } else {
        "sched:other"
    }
}

/// Render `warnings` the way the manifest-checker half of `check` already
/// renders its own diagnostics (`check/src/emit/diagnostic.rs`,
/// `codespan-reporting`-based): a per-rule id, deduped identical lines, and
/// a trailing `{errors} error(s), {warnings} warning(s)`-style summary
/// (45.1c). Deliberately does NOT force these through `codespan-reporting`
/// or a full `Diagnostic` — sched warnings have no source span (the
/// contradiction detector, `ros_launch_manifest_sched::validate`, is a pure
/// host-agnostic pairwise scan with no YAML location; the manifest-checker's
/// span rendering has nothing to attach to here) — a structured id +
/// message + dedup + count is the actual goal (brief), not literal reuse of
/// the span-rendering path. `suppressed` is the count of chain-aware/
/// override-derivative contradictions `should_suppress_contradiction`
/// filtered out (45.1b) — surfaced so the suppression itself stays visible
/// instead of silently vanishing 26+ warnings with no trace.
fn render_sched_warnings_summary(warnings: &[String], suppressed: usize) -> String {
    use std::fmt::Write as _;

    let mut seen = std::collections::HashSet::new();
    let mut deduped: Vec<&String> = Vec::new();
    for w in warnings {
        if seen.insert(w.as_str()) {
            deduped.push(w);
        }
    }
    let dupes = warnings.len() - deduped.len();

    let mut out = String::new();
    if deduped.is_empty() && suppressed == 0 {
        return out;
    }
    let _ = write!(out, "{} scheduling warning(s)", deduped.len());
    if suppressed > 0 {
        let _ = write!(out, " ({suppressed} suppressed: chain-intended)");
    }
    if dupes > 0 {
        let _ = write!(out, " ({dupes} duplicate line(s) deduped)");
    }
    let _ = writeln!(out);
    for w in &deduped {
        let _ = writeln!(out, "  warning[{}]: {w}", categorize_sched_warning(w));
    }
    out
}

/// FQN -> scope id, for locating which manifest (if any) declared a node's
/// contract facts — used to cite a contract file in contradiction warnings.
fn fqn_to_scope_id(dump: &LaunchDump) -> HashMap<String, Option<usize>> {
    scheduled_records_from_dump(dump)
        .into_iter()
        .map(|r| (r.fqn, r.scope_id))
        .collect()
}

/// Human-readable description of the timing fact that produced `priority`
/// under `mapper`, for a node's `Provenance::Derived` line (design §7, e.g.
/// `"100 Hz → prio 38"`). The `manual` mapper (and any future mapper that
/// doesn't derive from a single rate/deadline fact) is described by the
/// task that placed the node instead — `Display` already prefixes the
/// mapper name (`derived(<mapper>: <fact>)`), so repeating it here would be
/// redundant (W4 review, Cosmetic #2).
fn describe_derived_fact(
    mapper: &str,
    node: Option<&ros_launch_manifest_sched::MapperNode>,
    task_name: &str,
    priority: Priority,
) -> String {
    let fmt_num = |v: f64| {
        if v.fract() == 0.0 {
            format!("{v:.0}")
        } else {
            format!("{v}")
        }
    };
    match (
        mapper,
        node.and_then(|n| n.rate_hz),
        node.and_then(|n| n.deadline_us),
    ) {
        ("rate_monotonic", Some(rate), _) => format!("{} Hz → prio {priority}", fmt_num(rate)),
        ("deadline_monotonic", _, Some(deadline_us)) => {
            format!("{deadline_us} us deadline → prio {priority}")
        }
        _ => format!("task '{task_name}' → prio {priority}"),
    }
}

/// Build the per-node provenance map (design §7) from the final plan: an
/// override always wins the label; failing that, membership in the
/// synthesized default task means no timing facts; failing that, a node
/// ranked by the `chain_aware` mapper (present in `details`, Phase 44.4 §5)
/// gets its winning path's pre-formatted provenance line; anything else is
/// the generic mapper-derived placement (`rate_monotonic`/`deadline_monotonic`/
/// `manual`).
fn build_provenance(
    plan: &ResolvedTaskTable,
    input: &ros_launch_manifest_sched::MapperInput,
    mapper: &str,
    overridden: &BTreeMap<String, String>,
    details: &[ChainAwareDetail],
) -> BTreeMap<String, Provenance> {
    // Node -> every ChainAwareDetail ranked for one of its paths (Phase
    // 44.4 §5/§6): a node can own >1 ranked path (e.g. two segments of the
    // same chain, or paths in two different chains); the plan's final
    // priority for the node is the mapper's own max-over-paths projection
    // (design step 6) — pick the matching detail (max priority, ties broken
    // by path name for determinism) as the "winning" provenance line, and
    // note the path count when >1 (brief deliverable 5: "(max over N
    // paths)").
    let mut by_node: HashMap<&str, Vec<&ChainAwareDetail>> = HashMap::new();
    for d in details {
        by_node.entry(d.node.as_str()).or_default().push(d);
    }

    let mut out = BTreeMap::new();
    for task in &plan.tasks {
        for member in &task.members {
            let provenance = if let Some(selector) = overridden.get(member) {
                Provenance::Override {
                    selector: selector.clone(),
                }
            } else if task.name == ros_launch_manifest_sched::DEFAULT_TASK {
                Provenance::Default
            } else if let Some(ds) = by_node.get(member.as_str()) {
                let winner = ds
                    .iter()
                    .max_by(|a, b| {
                        a.priority
                            .cmp(&b.priority)
                            .then_with(|| a.path.cmp(&b.path))
                    })
                    .expect("by_node groups are always non-empty");
                let mut line = winner.provenance.clone();
                if ds.len() > 1 {
                    line.push_str(&format!(" (max over {} paths)", ds.len()));
                }
                Provenance::ChainAware { line }
            } else {
                let node = input.nodes.iter().find(|n| &n.name == member);
                Provenance::Derived {
                    mapper: mapper.to_string(),
                    fact: describe_derived_fact(mapper, node, &task.name, task.priority),
                }
            };
            out.insert(member.clone(), provenance);
        }
    }
    out
}

/// Load a scheduling platform file (v2 `.yaml` or legacy `.toml`), derive +
/// override + validate a plan for `target`, and print the resolved table —
/// `ros-launch-resolve check --sched`'s implementation. Reports (never hard-fails
/// on) band violations/contradictions: `check` is a static report, not an
/// apply — `derive_sched_plan` is called with `SchedApplyMode::Warn` so
/// out-of-band priorities are clamped for display rather than aborting the
/// command.
pub fn check_sched(
    dump: &LaunchDump,
    index: Option<&ManifestIndex>,
    sched_path: &Path,
    target: &str,
) -> Result<DerivedSchedPlan> {
    let derived = derive_sched_plan(dump, index, sched_path, target, SchedApplyMode::Warn)?;

    crate::say!(
        "Scheduling ({}, priority_assignment={}): {} task(s)",
        derived.target,
        derived.mapper,
        derived.plan.tasks.len()
    );
    for t in &derived.plan.tasks {
        crate::say!(
            "  task {:<16} prio={:<4} sched_class={:<10} core={:<4} members={}",
            t.name,
            t.priority,
            t.sched_class.as_deref().unwrap_or("-"),
            t.core.map(|c| c.to_string()).unwrap_or_else(|| "-".into()),
            t.members.len(),
        );
        for m in &t.members {
            crate::say!("      {m}");
        }
    }
    // Single authoritative surfacing point for `check` (45.1a): structured,
    // deduped, with a summary line (45.1c) — `render_explain` must NOT
    // re-print these, even under `--explain`.
    crate::say_raw!(
        "{}",
        render_sched_warnings_summary(&derived.warnings, derived.suppressed_contradictions)
    );
    for n in &derived.notes {
        crate::say!("  info: {n}");
    }
    Ok(derived)
}

/// `ros-launch-resolve check --sched ... --explain` (design §7): print the merged
/// logical view — one row per schedulable node with its final
/// class/priority/core and *why* (provenance), followed by footer lines
/// naming the platform file and every per-scope contract that fed the
/// mappers.
///
/// Plain aligned text (brief: "no external table crates") — column widths
/// are computed from the actual data so the table stays readable for both
/// short demo fixtures and long FQNs.
pub fn print_explain(
    derived: &DerivedSchedPlan,
    platform: &ResolvedPlatformFile,
    index: Option<&ManifestIndex>,
) {
    crate::say_raw!("{}", render_explain(derived, platform, index));
}

/// One `--explain` table row (Phase 45.6, design "Consumers become
/// readers" — "same renderer, one code path"): per-node final
/// class/priority/core + provenance, independent of whether the caller
/// derived it fresh ([`explain_rows_from_derived`], the `check` path) or
/// read it back from an already-resolved [`ros_launch_manifest_model::
/// SystemModel`] ([`explain_rows_from_model`], the `resolve`/`replay
/// --model` path). [`render_explain_table`] is the one formatter both
/// converge on.
#[derive(Debug)]
pub(crate) struct ExplainRow {
    fqn: String,
    class: String,
    priority: i64,
    core: Option<u32>,
    provenance: Provenance,
}

/// Build `--explain`'s rows from a freshly-derived [`DerivedSchedPlan`]
/// (the `check` path — `derived.plan`/`derived.provenance` are this
/// invocation's own mapper output, not read back from anywhere).
fn explain_rows_from_derived(derived: &DerivedSchedPlan) -> Vec<ExplainRow> {
    derived
        .plan
        .tasks
        .iter()
        .flat_map(|t| {
            t.members.iter().map(move |m| ExplainRow {
                fqn: m.clone(),
                class: t
                    .sched_class
                    .clone()
                    .unwrap_or_else(|| "SCHED_OTHER".to_string()),
                priority: t.priority.level().unwrap_or(0),
                core: t.core,
                provenance: derived
                    .provenance
                    .get(m)
                    .cloned()
                    .unwrap_or(Provenance::Default),
            })
        })
        .collect()
}

/// Phase 45.6 — build `--explain`'s rows directly from a `SystemModel`'s
/// ALREADY-RESOLVED `execution` layer: `tasks`+`bindings` for every
/// RT-scheduled node's final class/priority/core (the exact representation
/// [`crate::sched::plan::SchedPlan::from_model`] applies at
/// runtime), `structure.nodes` for the full schedulable-node identity set
/// (RT nodes AND non-RT ones — Phase 45.4's `execution.bindings` only ever
/// carries non-default tasks, so a plain binding lookup alone would silently
/// drop every non-RT node the `check` path still lists as `default`),
/// and `execution.sched.ranks` for chain-aware provenance. No mapper
/// re-run: every value here is a field read.
///
/// Provenance reconstruction is best-effort where the model doesn't carry
/// enough to be exact (documented per-branch below); it is EXACT for the
/// two cases the design doc calls out by name — chain-aware rows and the
/// non-RT default — which is what Phase 45.6's parity test exercises:
///
/// - No binding at all → [`Provenance::Default`] (byte-for-byte identical
///   to the `check` path's default-task row).
/// - The FQN is in `execution.sched.overrides` (the exact set of overridden
///   nodes `resolve` embedded, Phase 45.6 review) → [`Provenance::Override`],
///   checked FIRST, unconditionally — the same ordering [`build_provenance`]
///   uses (`if let Some(selector) = overridden.get(member)`), so an override
///   whose applied value coincides with the mapper's own derived priority is
///   still labeled `override(...)`, not silently misclassified as
///   `derived(...)`. The selector STRING is reconstructed as the FQN's bare
///   (last-segment) name — the model carries the overridden *set* but not the
///   verbatim selector text, so the label text remains an approximation
///   (matches every rt_workspace/Autoware fixture, which key overrides by
///   bare node name); the override *category* is now exact.
/// - Else a binding whose FQN carries a `ranks` entry (only the `chain_aware`
///   mapper populates `ranks`): pick the winning (max-priority) rank the
///   same way [`build_provenance`] does → [`Provenance::ChainAware`] with the
///   exact same provenance line (`"(max over N paths)"` suffix under the same
///   condition) `check --explain` would show — the byte-for-byte parity case.
/// - Else (a binding with no `ranks` entry — every non-`chain_aware` mapper):
///   for `deadline_monotonic`, the deadline it derived from is
///   `min(requirements[fqn].paths[].max_latency_ms)`, which IS embedded in
///   the model (`execution.sched.requirements`) — so this reproduces
///   `check`'s `"<deadline_us> us deadline → prio <p>"` exactly (Phase 45.6
///   review, Finding 2). For `rate_monotonic`, the `rate_hz` fact is the
///   fastest timer trigger among the node's paths (phase 78, "Rates");
///   `requirements` carries the per-path `EffectiveTrigger::Timer{rate_hz}`
///   but not that aggregate, and this row does not re-derive it, so it
///   falls back to the same task-name
///   description [`describe_derived_fact`] uses for `manual`
///   (`"task '<name>' → prio <p>"`): honest about the applied outcome without
///   inventing a fact. That `rate_monotonic` fallback is the one genuine
///   provenance-text gap; chain_aware (45.6's target) and now
///   `deadline_monotonic` are exact.
pub(crate) fn explain_rows_from_model(
    model: &ros_launch_manifest_model::SystemModel,
    target: &str,
) -> Vec<ExplainRow> {
    // Phase 45.10 — the resolved sched plan (mapper/ranks/chains/requirements/
    // overrides) is no longer embedded in the model, so a model-only caller
    // (`replay --model`) renders the APPLIED task assignment it still carries:
    // class/priority/core from `tasks`+`bindings`, provenance = "task '<name>'
    // → prio <p>". Full mapper provenance (chain-aware ranks, override
    // classification) needs a fresh derive — `check`/`resolve --explain` show
    // it via `explain_rows_from_derived`.
    let mut rows = Vec::new();
    for fqn in model.structure.nodes.keys() {
        let Some(task_name) = model.execution.bindings.get(fqn) else {
            rows.push(ExplainRow {
                fqn: fqn.clone(),
                class: "SCHED_OTHER".to_string(),
                priority: 0,
                core: None,
                provenance: Provenance::Default,
            });
            continue;
        };
        let Some(task) = model.execution.tasks.get(task_name) else {
            continue;
        };
        let Some(spec) = task.platform(target) else {
            continue;
        };

        rows.push(ExplainRow {
            fqn: fqn.clone(),
            class: spec
                .sched_class
                .clone()
                .unwrap_or_else(|| "SCHED_OTHER".to_string()),
            priority: spec.priority.level().unwrap_or(0),
            core: spec.core,
            provenance: Provenance::Derived {
                mapper: "(applied)".to_string(),
                fact: format!("task '{task_name}' → prio {}", spec.priority),
            },
        });
    }
    rows
}

/// Pure table formatter shared by every `--explain` source (Phase 45.6,
/// design "same renderer, one code path"): sort (priority desc, FQN asc),
/// compute column widths, render the table, append `footer` verbatim.
/// [`render_explain`] (fresh derive) and [`render_explain_from_model`]
/// (embedded model) build `rows` differently but converge here.
fn render_explain_table(mut rows: Vec<ExplainRow>, footer: &str) -> String {
    use std::fmt::Write as _;

    rows.sort_by(|a, b| b.priority.cmp(&a.priority).then_with(|| a.fqn.cmp(&b.fqn)));

    let fqn_w = rows.iter().map(|r| r.fqn.len()).max().unwrap_or(3).max(3);
    let class_w = rows.iter().map(|r| r.class.len()).max().unwrap_or(5).max(5);

    let mut out = String::new();
    let _ = writeln!(
        out,
        "{:fqn_w$}  {:class_w$}  {:>4}  {:>4}  PROVENANCE",
        "FQN", "CLASS", "PRIO", "CORE"
    );
    for r in &rows {
        let core = r.core.map(|c| c.to_string()).unwrap_or_else(|| "-".into());
        let _ = writeln!(
            out,
            "{:fqn_w$}  {:class_w$}  {:>4}  {:>4}  {}",
            r.fqn, r.class, r.priority, core, r.provenance
        );
    }

    // 45.1a: warnings are NOT re-printed here — `check_sched` (the only
    // caller of `render_explain`, via `print_explain`) already surfaced
    // them once before this table renders. Re-looping `derived.warnings`
    // here was site #3 of the original 2x/3x duplicate-print bug (study
    // §4.2).

    out.push_str(footer);
    out
}

/// The `check`/`resolve` footer: "system file: <channel>(<path>)" plus one
/// "contract[scope N, file]: <channel>(<path>)" line per resolved manifest
/// — shared by both callers that have a [`ResolvedPlatformFile`] +
/// [`ManifestIndex`] in hand (`check` always; `resolve` too, since it
/// resolves both before building its model).
pub(crate) fn explain_footer(
    platform: &ResolvedPlatformFile,
    index: Option<&ManifestIndex>,
) -> String {
    use std::fmt::Write as _;

    let mut out = String::new();
    let _ = writeln!(
        out,
        "system file: {}({})",
        platform.channel,
        platform.path.display()
    );
    if let Some(index) = index {
        let mut scopes: Vec<_> = index.manifests.iter().collect();
        scopes.sort_by_key(|(scope_id, _)| **scope_id);
        for (scope_id, resolved) in scopes {
            let filename = if let Some(ref pkg) = resolved.pkg {
                format!("{}/{}", pkg, resolved.file)
            } else {
                resolved.file.clone()
            };
            let _ = writeln!(
                out,
                "contract[scope {scope_id}, {filename}]: {}({})",
                resolved.channel,
                resolved.contract_path.display()
            );
        }
    }
    out
}

/// Footer for a bare-model `--explain` render with no resolved platform
/// file / manifest index in hand (`replay --model` on a host where the
/// scheduling-platform-file channels were never consulted, since the model
/// already carries the applied plan) — names the mapper the model itself
/// recorded (`execution.sched.mapper`) instead of a file path.
pub fn explain_footer_from_model(model: &ros_launch_manifest_model::SystemModel) -> String {
    use std::fmt::Write as _;

    // Phase 45.10 — the resolved sched plan (mapper/ranks/chains) is no longer
    // embedded in the model; a model-only caller (`replay --model`) can only
    // report the applied task assignments it still carries, so the footer is
    // generic. A fresh-derive caller (`resolve`/`check`) uses `explain_footer`
    // with the real platform file instead.
    let mut out = String::new();
    let _ = if model.execution.bindings.is_empty() {
        writeln!(out, "system file: (none — no scheduling applied)")
    } else {
        writeln!(
            out,
            "system file: (applied tasks embedded in model; run `check --sched --explain` \
             for full mapper provenance)"
        )
    };
    out
}

/// Pure string-builder for `--explain`'s output (design §7) — split out from
/// [`print_explain`] so tests can assert on the rendered text directly
/// instead of only smoke-testing that printing doesn't panic. `check`'s own
/// call path: a fresh derive, never re-read from a model.
fn render_explain(
    derived: &DerivedSchedPlan,
    platform: &ResolvedPlatformFile,
    index: Option<&ManifestIndex>,
) -> String {
    let rows = explain_rows_from_derived(derived);
    let footer = explain_footer(platform, index);
    render_explain_table(rows, &footer)
}

/// Phase 45.6 — `--explain` sourced from an already-resolved `SystemModel`
/// instead of a fresh derive: `resolve --explain` (render the model just
/// built) and `replay --model --explain` (render the stored model) both
/// call this. `footer` is caller-supplied so a caller with a fresh
/// `ResolvedPlatformFile`/`ManifestIndex` in hand (`resolve`, which
/// resolves both before building its model) can pass the byte-identical
/// [`explain_footer`] text `check --explain` would show for the same
/// inputs; a caller with only the bare model (`replay --model`, which never
/// consults the platform-file channels once a model is given) passes
/// [`explain_footer_from_model`]'s graceful fallback instead.
pub fn render_explain_from_model(
    model: &ros_launch_manifest_model::SystemModel,
    target: &str,
    footer: &str,
) -> String {
    let rows = explain_rows_from_model(model, target);
    render_explain_table(rows, footer)
}

/// Which channel supplied a resolved platform file (Phase 41.3 design §3.1;
/// mirrors [`crate::ros::manifest_loader::ContractChannel`], plus the
/// explicit-CLI-path channel that contracts don't have — `--contracts` has
/// no equivalent "always wins" per-scope override, but `--sched <path>`
/// does).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlatformFileChannel {
    /// `--sched <path>` given directly — bypasses discovery entirely.
    Explicit,
    /// `<overlay-root>/<pkg>/launch/<stem>.system.<target>.yaml`.
    Overlay,
    /// `<launch-file-dir>/<stem>.system.<target>.yaml`, shipped next to the
    /// launch file.
    Provider,
}

impl fmt::Display for PlatformFileChannel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            PlatformFileChannel::Explicit => "explicit",
            PlatformFileChannel::Overlay => "overlay",
            PlatformFileChannel::Provider => "provider",
        })
    }
}

/// A platform file resolved through the shipping channels, plus which
/// channel supplied it (kept for `check`'s provenance line and, per the
/// W3→W4 handoff, `--explain`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ResolvedPlatformFile {
    pub path: PathBuf,
    pub channel: PlatformFileChannel,
}

/// Resolve the overlay path for a platform file targeting `target`, rooted
/// at the ROOT launch scope (platform files are per-launch, not
/// per-include-scope — unlike contracts, which resolve per file scope).
///
/// Layout: `<overlay_root>/<pkg>/launch/<stem>.system.<target>.yaml`. Falls
/// back to the `_` package-dir convention when the root scope has no pkg
/// (mirrors `manifest_loader::resolve_overlay_path`).
pub fn resolve_platform_overlay_path(
    root_scope: &crate::ros::launch_dump::ScopeEntry,
    overlay_root: &Path,
    target: &str,
) -> Option<PathBuf> {
    let file = root_scope.file()?;
    let stem = contract_stem(file);
    let pkg_dir = root_scope.pkg().unwrap_or("_");
    Some(
        overlay_root
            .join(pkg_dir)
            .join("launch")
            .join(format!("{stem}.system.{target}.yaml")),
    )
}

/// Resolve the provider-sidecar path for a platform file targeting `target`,
/// rooted at the ROOT launch scope. Layout:
/// `<launch-file-dir>/<stem>.system.<target>.yaml`, where the directory
/// comes from the root scope origin's canonicalized launch-file path.
/// Returns `None` when the root scope has no recorded path (older
/// `record.json`, or an origin the parser couldn't resolve to an absolute
/// path) — provider lookup is simply unavailable.
pub fn resolve_platform_provider_path(
    root_scope: &crate::ros::launch_dump::ScopeEntry,
    target: &str,
) -> Option<PathBuf> {
    let origin = root_scope.origin.as_ref()?;
    let launch_path = origin.path.as_deref()?;
    let dir = Path::new(launch_path).parent()?;
    let stem = contract_stem(&origin.file);
    Some(dir.join(format!("{stem}.system.{target}.yaml")))
}

/// Find the ROOT launch scope (the top-level file scope with no parent) —
/// platform-file resolution is per-launch, not per-include-scope, so it
/// always looks here regardless of which scope any given node lives in.
pub fn root_scope(dump: &LaunchDump) -> Option<&crate::ros::launch_dump::ScopeEntry> {
    dump.scopes
        .iter()
        .find(|s| s.parent.is_none() && s.is_file_scope())
        .or_else(|| dump.scopes.first())
}

/// Resolve a scheduling platform file through the shipping channels (Phase
/// 41.3 design §3.1): explicit `--sched <path>` > user overlay
/// (`<overlay_root>/<pkg>/launch/<stem>.system.<target>.yaml`) > provider
/// sidecar shipped next to the launch file
/// (`<launch-file-dir>/<stem>.system.<target>.yaml`). Only `.yaml` v2 files
/// ship via these channels — legacy `.toml` bridge files are explicit-path
/// only (never discovered).
///
/// `overlay_root` should already be the result of
/// [`crate::ros::manifest_loader::discover_overlay_root`] — this function
/// does not itself consult `$PLAY_LAUNCH_CONTRACTS`/XDG/`/etc` so contract
/// and platform-file resolution always agree on which root is in play for a
/// given invocation.
///
/// `provider` gates the provider-sidecar channel: `--no-provider-contracts`
/// disables it for platform files exactly as it does for contracts (W3
/// review Important #2) — pass `ContractSources::provider` so both file
/// kinds honor the same flag.
///
/// Returns `None` when nothing resolves in any channel — the caller's
/// existing "no `--sched`" behavior (scheduling disabled) applies unchanged.
/// Refuse a platform file that resolves for `target`, through any channel,
/// but does not parse. [`platform_supervision`], [`platform_realization`] and
/// [`platform_target`] read such a file as absent, so without this the run
/// went on as if there were none: a contract's E2E topic was refused as
/// `e2e-carrier-unstated`, naming a missing carrier the file did state,
/// before the scheduling check could name the real cause (nros 139). Call it
/// before them.
pub fn platform_file_parses(
    dump: &LaunchDump,
    explicit: Option<&Path>,
    overlay_roots: &[PathBuf],
    provider: bool,
    target: &str,
) -> Result<()> {
    let Some(resolved) = resolve_platform_file(dump, explicit, overlay_roots, provider, target)
    else {
        return Ok(());
    };
    ros_launch_manifest_sched::parse_platform_file(&resolved.path)
        .map(|_| ())
        .map_err(|e| {
            eyre::eyre!(
                "failed to parse platform file {} [{}]: {e}",
                resolved.path.display(),
                resolved.channel
            )
        })
}

/// The platform file's `supervision: { tick, switch }` for `target` (rlm
/// v0.3.22), through the same channels as [`resolve_platform_file`]. `None`
/// when no platform file resolves, states none, or does not parse (callers
/// refuse a file that does not parse first, [`platform_file_parses`]).
pub fn platform_supervision(
    dump: &LaunchDump,
    explicit: Option<&Path>,
    overlay_roots: &[PathBuf],
    provider: bool,
    target: &str,
) -> Option<ros_launch_manifest_types::SupervisionPlatform> {
    let resolved = resolve_platform_file(dump, explicit, overlay_roots, provider, target)?;
    ros_launch_manifest_sched::parse_platform_file(&resolved.path)
        .ok()?
        .supervision
}

/// The platform file's `realization:` for `target` (rlm v0.3.34, phase 107
/// C), through the same channels as [`resolve_platform_file`]. `None` when no
/// platform file resolves, states none, or does not parse (callers refuse a
/// file that does not parse first, [`platform_file_parses`]).
pub fn platform_realization(
    dump: &LaunchDump,
    explicit: Option<&Path>,
    overlay_roots: &[PathBuf],
    provider: bool,
    target: &str,
) -> Option<ros_launch_manifest_types::realization::Realization> {
    let resolved = resolve_platform_file(dump, explicit, overlay_roots, provider, target)?;
    ros_launch_manifest_sched::parse_platform_file(&resolved.path)
        .ok()?
        .realization
}

/// The target and its platform file's `measured:` (rlm v0.3.37), through
/// the same channels as [`resolve_platform_file`]. `measured` is `None` when
/// no platform file resolves or it does not parse.
pub fn platform_target(
    dump: &LaunchDump,
    explicit: Option<&Path>,
    overlay_roots: &[PathBuf],
    provider: bool,
    target: &str,
) -> crate::ros::manifest_loader::TargetFacts {
    let platform = resolve_platform_file(dump, explicit, overlay_roots, provider, target)
        .and_then(|r| ros_launch_manifest_sched::parse_platform_file(&r.path).ok());
    crate::ros::manifest_loader::TargetFacts {
        name: Some(target.to_string()),
        discovery_allowance_ms: platform
            .as_ref()
            .and_then(|p| p.discovery)
            .map(|d| d.allowance.as_millis_f64()),
        measured: platform.map(|p| p.measured),
    }
}

pub fn resolve_platform_file(
    dump: &LaunchDump,
    explicit: Option<&Path>,
    overlay_roots: &[PathBuf],
    provider: bool,
    target: &str,
) -> Option<ResolvedPlatformFile> {
    if let Some(p) = explicit {
        debug!("platform file: explicit --sched {}", p.display());
        return Some(ResolvedPlatformFile {
            path: p.to_path_buf(),
            channel: PlatformFileChannel::Explicit,
        });
    }

    let Some(scope) = root_scope(dump) else {
        debug!("platform file: no root scope in launch dump — cannot resolve");
        return None;
    };

    // The first overlay root (in the order given, autoware-contract #36)
    // that has one.
    for root in overlay_roots {
        if let Some(path) = resolve_platform_overlay_path(scope, root, target)
            && path.exists()
        {
            info!("Scheduling platform file [overlay]: {}", path.display());
            return Some(ResolvedPlatformFile {
                path,
                channel: PlatformFileChannel::Overlay,
            });
        }
    }

    if provider
        && let Some(path) = resolve_platform_provider_path(scope, target)
        && path.exists()
    {
        info!("Scheduling platform file [provider]: {}", path.display());
        return Some(ResolvedPlatformFile {
            path,
            channel: PlatformFileChannel::Provider,
        });
    }

    debug!(
        "platform file: no channel resolved a file for target `{target}` \
         (overlay_roots={overlay_roots:?}, provider={provider}) — scheduling disabled"
    );
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ros::launch_dump::{ComposableNodeRecord, NodeRecord, ScopeEntry};

    // Minimal NodeRecord/ScopeEntry construction: use serde_json to avoid
    // enumerating every field of these large records by hand.
    // NodeRecord requires: executable (String), params_files (Vec), cmd (Vec).
    fn dump_with_one_node() -> LaunchDump {
        let json = serde_json::json!({
            "node": [{
                "executable": "ndt_localizer",
                "name": "ndt_localizer",
                "exec_name": "ndt_localizer",
                "params_files": [],
                "cmd": [],
                "scope": 1
            }],
            "load_node": [],
            "container": [],
            "lifecycle_node": [],
            "file_data": {},
            "scopes": [
                {"id": 0, "ns": "/", "parent": null},
                {"id": 1, "ns": "/localization", "parent": 0}
            ]
        });
        serde_json::from_value(json).expect("valid LaunchDump")
    }

    #[test]
    fn maps_node_scope_to_fqn() {
        let dump = dump_with_one_node();
        let nodes = sched_nodes_from_dump(&dump);
        assert_eq!(nodes.len(), 1);
        assert_eq!(nodes[0].name, "/localization/ndt_localizer");
        assert_eq!(nodes[0].scope, "/localization");
        // Silence unused-import lint in case NodeRecord/ScopeEntry drift.
        let _ = (
            std::any::type_name::<NodeRecord>(),
            std::any::type_name::<ScopeEntry>(),
        );
    }

    #[test]
    fn includes_composable_nodes_and_uses_node_namespace() {
        // Node with an explicit namespace "/explicit" in scope 0 (scope ns = "/"):
        // effective_ns must prefer the node's own namespace over scope ns.
        // load_node entry with namespace "/composed": must appear in result.
        let json = serde_json::json!({
            "node": [{
                "executable": "some_exec",
                "name": "ndt_localizer",
                "exec_name": "ndt_localizer",
                "namespace": "/explicit",
                "params_files": [],
                "cmd": [],
                "scope": 0
            }],
            "load_node": [{
                "package": "my_pkg",
                "plugin": "my_pkg::MyNode",
                "target_container_name": "my_container",
                "node_name": "my_node",
                "namespace": "/composed",
                "scope": 0
            }],
            "container": [],
            "lifecycle_node": [],
            "file_data": {},
            "scopes": [
                {"id": 0, "ns": "/", "parent": null}
            ]
        });
        let dump: LaunchDump = serde_json::from_value(json).expect("valid LaunchDump");
        let nodes = sched_nodes_from_dump(&dump);

        assert_eq!(nodes.len(), 2, "expected node + composable");

        // Node with explicit namespace "/explicit" (scope ns is "/") → own ns wins.
        let n = nodes
            .iter()
            .find(|n| n.name.contains("ndt_localizer"))
            .unwrap();
        assert_eq!(n.name, "/explicit/ndt_localizer");
        assert_eq!(n.scope, "/explicit");

        // Composable node with namespace "/composed".
        let c = nodes.iter().find(|n| n.name.contains("my_node")).unwrap();
        assert_eq!(c.name, "/composed/my_node");
        assert_eq!(c.scope, "/composed");

        // Silence unused-import lint.
        let _ = std::any::type_name::<ComposableNodeRecord>();
    }

    #[test]
    fn composable_fqns_includes_load_node_excludes_regular_node() {
        let json = serde_json::json!({
            "node": [{
                "executable": "some_exec",
                "name": "ndt_localizer",
                "exec_name": "ndt_localizer",
                "namespace": "/explicit",
                "params_files": [],
                "cmd": [],
                "scope": 0
            }],
            "load_node": [{
                "package": "my_pkg",
                "plugin": "my_pkg::MyNode",
                "target_container_name": "my_container",
                "node_name": "my_node",
                "namespace": "/composed",
                "scope": 0
            }],
            "container": [],
            "lifecycle_node": [],
            "file_data": {},
            "scopes": [
                {"id": 0, "ns": "/", "parent": null}
            ]
        });
        let dump: LaunchDump = serde_json::from_value(json).expect("valid LaunchDump");
        let composables = composable_fqns(&dump);

        assert!(composables.contains("/composed/my_node"));
        assert!(!composables.contains("/explicit/ndt_localizer"));
        assert_eq!(composables.len(), 1);
    }

    // ── v2 derive pipeline (Phase 41.2) ──

    /// Two regular nodes in the root scope, no contracts.
    fn dump_two_plain_nodes() -> LaunchDump {
        let json = serde_json::json!({
            "node": [
                {
                    "executable": "fast_node",
                    "name": "fast_node",
                    "exec_name": "fast_node",
                    "params_files": [],
                    "cmd": [],
                    "scope": 0
                },
                {
                    "executable": "slow_node",
                    "name": "slow_node",
                    "exec_name": "slow_node",
                    "params_files": [],
                    "cmd": [],
                    "scope": 0
                }
            ],
            "load_node": [],
            "container": [],
            "lifecycle_node": [],
            "file_data": {},
            "scopes": [
                {"id": 0, "ns": "/", "parent": null}
            ]
        });
        serde_json::from_value(json).expect("valid LaunchDump")
    }

    /// A contract index giving `/fast_node` 100 Hz and `/slow_node` 10 Hz:
    /// a timer path on each (the one rate fact a mapper reads since phase
    /// 78) publishing a topic that promises the same rate (what the
    /// monitors read, and what this fixture used to rate the nodes by).
    fn index_with_rates() -> ManifestIndex {
        use crate::ros::manifest_loader::{
            ContractChannel, ResolvedManifest, ResolvedNodePath, ResolvedTopic,
        };
        let mut index = ManifestIndex::default();
        for (topic, node, rate) in [
            ("/fast_topic", "/fast_node", 100.0),
            ("/slow_topic", "/slow_node", 10.0),
        ] {
            index.node_paths.push(ResolvedNodePath {
                node_fqn: node.to_string(),
                path_name: "tick".to_string(),
                path: ros_launch_manifest_types::PathDecl {
                    trigger: Some(ros_launch_manifest_types::Trigger::Timer {
                        rate_hz: rate,
                        jitter: None,
                    }),
                    output: vec!["out".to_string()],
                    ..Default::default()
                },
                scope_id: 0,
            });
            index.topics.insert(
                topic.to_string(),
                ResolvedTopic {
                    derived_from_remaps: false,
                    fqn: topic.to_string(),
                    msg_type: "std_msgs/msg/String".to_string(),
                    qos: None,
                    publishers: vec![format!("{node}/out")],
                    subscribers: vec![],
                    rate_hz: Some(rate),
                    derived_rate_hz: None,
                    lossless: false,
                    e2e: None,
                    depends_on: None,
                    scope_ids: vec![0],
                    on_silence_after_ms: None,
                },
            );
        }
        // A resolved manifest at scope 0 — exercised by the `--explain`
        // footer tests (contract-file citation) and by
        // `contradiction_warning_cites_contract_and_platform_file` (the
        // contract-file half of a contradiction warning).
        index.manifests.insert(
            0,
            ResolvedManifest {
                scope_id: 0,
                pkg: Some("rate_fixture".to_string()),
                file: "two_nodes.launch.xml".to_string(),
                ns: "/".to_string(),
                channel: ContractChannel::Provider,
                contract_path: PathBuf::from(
                    "/opt/share/rate_fixture/launch/two_nodes.contract.yaml",
                ),
                manifest: Default::default(),
                source: String::new(),
                diagnostics: vec![],
            },
        );
        index
    }

    /// A contract index declaring one scope path (`sensing_chain`):
    /// `/fast_node` has a Timer path (`tick`, 50 Hz — a Boundary) that outputs
    /// `/link_topic`; `/slow_node` has an Input path (`react`, consuming
    /// `/link_topic` and publishing `/sink_topic` — a Segment). The route
    /// between the scope path's two ends is DERIVED, exercising both
    /// `ChainElement` kinds (Phase 44.4) the way phase 68 W4 leaves them.
    fn index_with_chain() -> ManifestIndex {
        use crate::ros::manifest_loader::{
            ContractChannel, ResolvedManifest, ResolvedNodePath, ResolvedScopePath, ResolvedTopic,
        };
        use ros_launch_manifest_types::{Manifest, NodeDecl, PathDecl, Trigger};

        let mut index = ManifestIndex::default();
        index.node_paths.push(ResolvedNodePath {
            node_fqn: "/fast_node".to_string(),
            path_name: "tick".to_string(),
            path: PathDecl {
                trigger: Some(Trigger::Timer {
                    rate_hz: 50.0,
                    jitter: None,
                }),
                output: vec!["tick_out".to_string()],
                // Deliberately the LOOSER deadline of the two paths: the
                // chain_aware mapper ranks the downstream Segment (`react`)
                // above the Boundary (`tick`) regardless of raw per-path
                // deadlines (chain context, not local DM order) — picking
                // `tick`'s own deadline looser than `react`'s here keeps
                // the generic (mapper-agnostic) `deadline-vs-priority`
                // contradiction check agreeing with the chain-aware
                // placement, so this fixture doesn't also (correctly, but
                // distractingly for this test's purpose) trip that
                // unrelated warning.
                max_latency: Some(ros_launch_manifest_types::spelled(
                    ros_launch_manifest_types::field_table::Context::Path,
                    "max_latency",
                    ros_launch_manifest_types::duration::Duration::from_millis_f64(20.0),
                )),
                ..Default::default()
            },
            scope_id: 0,
        });
        index.node_paths.push(ResolvedNodePath {
            node_fqn: "/slow_node".to_string(),
            path_name: "react".to_string(),
            path: PathDecl {
                trigger: Some(Trigger::Input(vec!["react_in".to_string()])),
                output: vec!["react_out".to_string()],
                max_latency: Some(ros_launch_manifest_types::spelled(
                    ros_launch_manifest_types::field_table::Context::Path,
                    "max_latency",
                    ros_launch_manifest_types::duration::Duration::from_millis_f64(1.0),
                )),
                ..Default::default()
            },
            scope_id: 0,
        });
        index.topics.insert(
            "/link_topic".to_string(),
            ResolvedTopic {
                derived_from_remaps: false,
                fqn: "/link_topic".to_string(),
                msg_type: "std_msgs/msg/String".to_string(),
                qos: None,
                publishers: vec!["/fast_node/tick_out".to_string()],
                subscribers: vec!["/slow_node/react_in".to_string()],
                rate_hz: None,
                derived_rate_hz: None,
                lossless: false,
                e2e: None,
                depends_on: None,
                scope_ids: vec![0],
                on_silence_after_ms: None,
            },
        );

        index.topics.insert(
            "/sink_topic".to_string(),
            ResolvedTopic {
                derived_from_remaps: false,
                fqn: "/sink_topic".to_string(),
                msg_type: "std_msgs/msg/String".to_string(),
                qos: None,
                publishers: vec!["/slow_node/react_out".to_string()],
                subscribers: vec![],
                rate_hz: None,
                derived_rate_hz: None,
                lossless: false,
                e2e: None,
                depends_on: None,
                scope_ids: vec![0],
                on_silence_after_ms: None,
            },
        );
        // The scope path: two ends and a budget. Its route is derived.
        index.scope_paths.push(ResolvedScopePath {
            scope_id: 0,
            path_name: "sensing_chain".to_string(),
            input_topics: vec!["/link_topic".to_string()],
            output_topics: vec!["/sink_topic".to_string()],
            path: PathDecl {
                max_latency: Some(ros_launch_manifest_types::spelled(
                    ros_launch_manifest_types::field_table::Context::Path,
                    "max_latency",
                    ros_launch_manifest_types::duration::Duration::from_millis_f64(100.0),
                )),
                ..Default::default()
            },
        });

        let mut nodes = BTreeMap::new();
        nodes.insert(
            "fast_node".to_string(),
            NodeDecl {
                criticality: Some("high".to_string()),
                // The model builder lowers a node's paths from
                // `index.node_paths` and the checker's `build_global_graph`
                // reads them off the manifest's own `NodeDecl`; the loader
                // fills the first from the second, so a fixture declares both.
                paths: BTreeMap::from([(
                    "tick".to_string(),
                    PathDecl {
                        trigger: Some(Trigger::Timer {
                            rate_hz: 50.0,
                            jitter: None,
                        }),
                        output: vec!["tick_out".to_string()],
                        max_latency: Some(ros_launch_manifest_types::spelled(
                            ros_launch_manifest_types::field_table::Context::Path,
                            "max_latency",
                            ros_launch_manifest_types::duration::Duration::from_millis_f64(20.0),
                        )),
                        ..Default::default()
                    },
                )]),
                ..Default::default()
            },
        );
        nodes.insert(
            "slow_node".to_string(),
            NodeDecl {
                paths: BTreeMap::from([(
                    "react".to_string(),
                    PathDecl {
                        trigger: Some(Trigger::Input(vec!["react_in".to_string()])),
                        output: vec!["react_out".to_string()],
                        max_latency: Some(ros_launch_manifest_types::spelled(
                            ros_launch_manifest_types::field_table::Context::Path,
                            "max_latency",
                            ros_launch_manifest_types::duration::Duration::from_millis_f64(1.0),
                        )),
                        ..Default::default()
                    },
                )]),
                ..Default::default()
            },
        );
        let manifest = Manifest {
            version: 1,
            nodes,
            ..Default::default()
        };
        index.manifests.insert(
            0,
            ResolvedManifest {
                scope_id: 0,
                pkg: Some("chain_fixture".to_string()),
                file: "two_nodes.launch.xml".to_string(),
                ns: "/".to_string(),
                channel: ContractChannel::Provider,
                contract_path: PathBuf::from(
                    "/opt/share/chain_fixture/launch/two_nodes.contract.yaml",
                ),
                manifest,
                source: String::new(),
                diagnostics: vec![],
            },
        );
        index
    }

    /// RAII temp-file guard (same pattern as `execution::sched_plan` tests).
    struct TempFileGuard(std::path::PathBuf);
    impl Drop for TempFileGuard {
        fn drop(&mut self) {
            let _ = std::fs::remove_file(&self.0);
        }
    }

    fn with_temp_file<F: FnOnce(&Path)>(ext: &str, contents: &str, f: F) {
        let path = std::env::temp_dir().join(format!(
            "play_launch_sched_loader_test_{}_{}.{ext}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::write(&path, contents).expect("write temp file");
        let guard = TempFileGuard(path);
        f(&guard.0);
    }

    const V2_RM_BAND: &str = "\
target: posix
priority_assignment: rate_monotonic
resources:
  rt_priority_band: { min: 10, max: 40 }
";

    const V2_CHAIN_AWARE_BAND: &str = "\
target: posix
priority_assignment: chain_aware
resources:
  rt_priority_band: { min: 5, max: 45 }
";

    /// Two nodes at one rate share a priority under `SCHED_FIFO` (rlm
    /// v0.3.66). The tie is reported as information, never as a warning,
    /// and says the two run first-come rather than offering `SCHED_RR`.
    #[test]
    fn a_priority_tie_is_information_not_a_warning() {
        let dump = dump_two_plain_nodes();
        let mut index = index_with_rates();
        for np in &mut index.node_paths {
            np.path.trigger = Some(ros_launch_manifest_types::Trigger::Timer {
                rate_hz: 100.0,
                jitter: None,
            });
        }
        for t in index.topics.values_mut() {
            t.rate_hz = Some(100.0);
        }
        with_temp_file("yaml", V2_RM_BAND, |path| {
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("derive");
            let tasks = &derived.plan.tasks;
            assert_eq!(tasks.len(), 2, "{:?}", derived.plan);
            assert_eq!(
                tasks[0].priority, tasks[1].priority,
                "one rate, one priority: {:?}",
                derived.plan
            );
            assert!(
                derived
                    .plan
                    .tasks
                    .iter()
                    .all(|t| t.sched_class.as_deref() == Some("SCHED_FIFO")),
                "a tie runs under SCHED_FIFO: {:?}",
                derived.plan
            );
            assert!(derived.warnings.is_empty(), "{:?}", derived.warnings);
            let [note] = derived.notes.as_slice() else {
                panic!("expected one note, got {:?}", derived.notes);
            };
            assert!(
                note.contains("/fast_node") && note.contains("/slow_node"),
                "{note}"
            );
            assert!(note.contains("first-come under SCHED_FIFO"), "{note}");
            assert!(!note.contains("SCHED_RR"), "{note}");
        });
    }

    /// play_launch #120: an event chain the derivation cannot rank
    /// (here, its output topic has no publisher in its scope's subtree) is
    /// named in the plan's warnings, not dropped in silence.
    #[test]
    fn an_unranked_event_chain_is_named() {
        let dir = tempfile::tempdir().unwrap();
        let launch = dir.path().join("bringup.launch.xml");
        std::fs::write(
            &launch,
            "<launch>\n  <node pkg=\"p\" exec=\"a\" name=\"a\"/>\n</launch>",
        )
        .unwrap();
        std::fs::write(
            dir.path().join("bringup.contract.yaml"),
            "nodes:\n  a:\n    pub: { x: {} }\n    paths:\n      make: { trigger: { timer: { rate: 10Hz } }, output: [x], max_latency: 5ms }\nevent_chains:\n  far: { trigger: { input: [/x] }, output: [/elsewhere], max_latency: 50ms }\ntopics:\n  /x: { type: std_msgs/msg/Header, pub: [a/x] }\n",
        )
        .unwrap();
        let record = crate::verbs::parse_launch_file(&launch, Default::default()).unwrap();
        let dump: LaunchDump =
            serde_json::from_str(&serde_json::to_string(&record).unwrap()).unwrap();
        let index = crate::ros::manifest_loader::load_manifests(
            &dump,
            &crate::ros::manifest_loader::ContractSources {
                target: Default::default(),
                overlays: Vec::new(),
                provider: true,
                lock: Default::default(),
                composable_processes: Default::default(),
                supervision: None,
                realization: None,
            },
        )
        .unwrap();
        with_temp_file("yaml", V2_CHAIN_AWARE_BAND, |path| {
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("derive");
            assert!(
                derived.warnings.iter().any(|w| w.contains("event chain")
                    && w.contains("far")
                    && w.contains("is not ranked")),
                "{:?}",
                derived.warnings
            );
        });
    }

    #[test]
    fn derive_rate_monotonic_orders_by_contract_rate() {
        let dump = dump_two_plain_nodes();
        let index = index_with_rates();
        with_temp_file("yaml", V2_RM_BAND, |path| {
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("derive");
            assert_eq!(derived.mapper, "rate_monotonic");
            assert_eq!(derived.target, "posix");
            let fast = derived
                .plan
                .tasks
                .iter()
                .find(|t| t.members == vec!["/fast_node".to_string()])
                .expect("fast_node task");
            let slow = derived
                .plan
                .tasks
                .iter()
                .find(|t| t.members == vec!["/slow_node".to_string()])
                .expect("slow_node task");
            assert_eq!(fast.priority, 40, "100 Hz → band max");
            assert_eq!(slow.priority, 10, "10 Hz → band min");
            assert!(derived.warnings.is_empty(), "{:?}", derived.warnings);
        });
    }

    #[test]
    fn derive_unknown_mapper_errors_listing_known_names() {
        let dump = dump_two_plain_nodes();
        let yaml = "target: posix\npriority_assignment: bogus_algo\n";
        with_temp_file("yaml", yaml, |path| {
            let err = derive_sched_plan(&dump, None, path, "posix", SchedApplyMode::Warn)
                .expect_err("unknown mapper must error");
            let msg = err.to_string();
            assert!(msg.contains("bogus_algo"), "{msg}");
            assert!(
                msg.contains("manual")
                    && msg.contains("rate_monotonic")
                    && msg.contains("deadline_monotonic"),
                "error must list known mappers: {msg}"
            );
        });
    }

    #[test]
    fn derive_target_mismatch_errors() {
        let dump = dump_two_plain_nodes();
        let yaml = "target: zephyr\npriority_assignment: manual\n";
        with_temp_file("yaml", yaml, |path| {
            let err = derive_sched_plan(&dump, None, path, "posix", SchedApplyMode::Warn)
                .expect_err("target mismatch must error");
            let msg = err.to_string();
            assert!(msg.contains("zephyr") && msg.contains("posix"), "{msg}");
        });
    }

    #[test]
    fn derive_override_beats_derived_and_unknown_override_warns() {
        let dump = dump_two_plain_nodes();
        let index = index_with_rates();
        let yaml = "\
target: posix
priority_assignment: rate_monotonic
resources:
  rt_priority_band: { min: 10, max: 40 }
overrides:
  slow_node: { priority: 39, core: 0 }
  ghost_node: { priority: 12 }
";
        with_temp_file("yaml", yaml, |path| {
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("derive");
            let slow = derived
                .plan
                .tasks
                .iter()
                .find(|t| t.members == vec!["/slow_node".to_string()])
                .expect("slow_node task");
            assert_eq!(slow.priority, 39, "override beats derived (10)");
            assert_eq!(slow.core, Some(0));
            assert!(
                derived.warnings.iter().any(|w| w.contains("ghost_node")),
                "unknown override must warn: {:?}",
                derived.warnings
            );
            // The pinned slow_node (39) now outranks fast_node's derived 40?
            // No — 39 < 40, rate order preserved, so no contradiction.
            assert!(
                !derived.warnings.iter().any(|w| w.contains("contradicts")),
                "{:?}",
                derived.warnings
            );
        });
    }

    #[test]
    fn derive_override_promotes_factless_node_out_of_default_task() {
        let dump = dump_two_plain_nodes();
        // No contract index at all: both nodes are fact-less (default task).
        let yaml = "\
target: posix
priority_assignment: rate_monotonic
resources:
  rt_priority_band: { min: 10, max: 40 }
overrides:
  fast_node: { priority: 20 }
";
        with_temp_file("yaml", yaml, |path| {
            let derived = derive_sched_plan(&dump, None, path, "posix", SchedApplyMode::Warn)
                .expect("derive");
            let fast = derived
                .plan
                .tasks
                .iter()
                .find(|t| t.members == vec!["/fast_node".to_string()])
                .expect("fast_node promoted out of default");
            assert_eq!(fast.priority, 20);
            assert_eq!(fast.sched_class.as_deref(), Some("SCHED_FIFO"));
            let default_task = derived
                .plan
                .tasks
                .iter()
                .find(|t| t.name == ros_launch_manifest_sched::DEFAULT_TASK)
                .expect("default task still present");
            assert_eq!(default_task.members, vec!["/slow_node".to_string()]);
        });
    }

    #[test]
    fn derive_band_violation_warn_clamps_strict_errors() {
        let dump = dump_two_plain_nodes();
        let index = index_with_rates();
        let yaml = "\
target: posix
priority_assignment: rate_monotonic
resources:
  rt_priority_band: { min: 10, max: 40 }
overrides:
  slow_node: { priority: 80 }
";
        with_temp_file("yaml", yaml, |path| {
            // Warn: clamp + warning.
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("warn mode clamps, not errors");
            let slow = derived
                .plan
                .tasks
                .iter()
                .find(|t| t.members == vec!["/slow_node".to_string()])
                .unwrap();
            assert_eq!(slow.priority, 40, "80 clamped to band max");
            assert!(
                derived.warnings.iter().any(|w| w.contains("clamping")),
                "{:?}",
                derived.warnings
            );

            // Strict: hard error.
            let err = derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Strict)
                .expect_err("strict mode must error on band violation");
            assert!(err.to_string().contains("band"), "{err}");
        });
    }

    /// A node pinned to SCHED_OTHER is not a band violation.
    ///
    /// `sched_setscheduler(2)` requires `sched_priority == 0` for
    /// SCHED_OTHER, so such a task always sits below any RT band. Treating
    /// that as a violation clamped it INTO the band, making `check --explain`
    /// print `SCHED_OTHER 10` — a combination Linux cannot represent and not
    /// what gets applied — and made strict mode reject a platform file for
    /// doing exactly what `overrides` exist to do.
    #[test]
    fn derive_sched_other_override_is_not_a_band_violation() {
        let dump = dump_two_plain_nodes();
        let index = index_with_rates();
        let yaml = "\
target: posix
priority_assignment: rate_monotonic
resources:
  rt_priority_band: { min: 10, max: 40 }
overrides:
  slow_node: { sched_class: SCHED_OTHER }
";
        with_temp_file("yaml", yaml, |path| {
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("SCHED_OTHER override must not be a violation");
            let slow = derived
                .plan
                .tasks
                .iter()
                .find(|t| t.members == vec!["/slow_node".to_string()])
                .unwrap();
            // rlm v0.3.66: the scheduler's default policy, which the kernel
            // runs at priority 0, not a level.
            assert_eq!(
                slow.priority,
                Priority::Default,
                "a SCHED_OTHER task has no RT priority — the kernel rejects any for SCHED_OTHER"
            );
            assert!(
                !derived.warnings.iter().any(|w| w.contains("clamping")),
                "no clamp warning expected, got {:?}",
                derived.warnings
            );

            // And strict must not reject it either.
            derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Strict)
                .expect("strict mode must accept a best-effort override");
        });
    }

    #[test]
    fn derive_rate_contradiction_from_override_is_warned() {
        let dump = dump_two_plain_nodes();
        let index = index_with_rates();
        // Pin the SLOW node above the fast one — contradicts the rate order.
        let yaml = "\
target: posix
priority_assignment: rate_monotonic
resources:
  rt_priority_band: { min: 10, max: 40 }
overrides:
  slow_node: { priority: 40 }
  fast_node: { priority: 12 }
";
        with_temp_file("yaml", yaml, |path| {
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("contradictions are warnings, never fatal");
            assert!(
                derived
                    .warnings
                    .iter()
                    .any(|w| w.contains("contradicts") && w.contains("rate_hz")),
                "expected a rate contradiction warning: {:?}",
                derived.warnings
            );
        });
    }

    // --- 45.1b: `should_suppress_contradiction` predicate -----------------

    fn contradiction(node_a: &str, node_b: &str, kind: &'static str) -> Contradiction {
        Contradiction {
            node_a: node_a.to_string(),
            node_b: node_b.to_string(),
            kind,
        }
    }

    #[test]
    fn suppresses_when_winning_side_is_a_chain_member() {
        // A non-chain node's raw deadline_us implies it should outrank the
        // chain member, but the chain member (`node_b`, the side that
        // actually won the final priority order) is ranked by chain
        // drain-position, not the raw fact — this is the mapper doing what
        // it's documented to do, not a defect (design study §5.2, bucket
        // NONCHAIN-vs-CHAIN / CHAIN-INTERNAL).
        let c = contradiction("/nonchain_tight_deadline", "/chain_member", "deadline_us");
        let chain_members = BTreeSet::from(["/chain_member".to_string()]);
        let pinned = BTreeSet::new();
        let overridden = BTreeSet::new();
        assert!(should_suppress_contradiction(
            &c,
            &chain_members,
            &pinned,
            &overridden
        ));
    }

    #[test]
    fn keeps_contradiction_between_two_non_chain_nodes() {
        // Neither side is chain-ranked and neither is an override-pinned
        // chain member — this is genuine signal (design study §5.2: two
        // plain nodes whose raw facts and final priorities actually
        // disagree, with no chain_aware involvement to explain it away).
        let c = contradiction("/nonchain_a", "/nonchain_b", "rate_hz");
        let chain_members = BTreeSet::new();
        let pinned = BTreeSet::new();
        let overridden = BTreeSet::new();
        assert!(!should_suppress_contradiction(
            &c,
            &chain_members,
            &pinned,
            &overridden
        ));
    }

    #[test]
    fn keeps_contradiction_when_losing_side_is_chain_member_but_winner_is_not() {
        // The fact-implied "should lead" side (`node_a`) happens to be a
        // chain member, but the actual winner (`node_b`) is plain and
        // NOT an override-pinned chain member — only `node_b`'s status
        // controls suppression (see `should_suppress_contradiction`'s doc
        // comment); this case is still genuine signal.
        let c = contradiction("/chain_member", "/nonchain_b", "deadline_us");
        let chain_members = BTreeSet::from(["/chain_member".to_string()]);
        let pinned = BTreeSet::new();
        let overridden = BTreeSet::new();
        assert!(!should_suppress_contradiction(
            &c,
            &chain_members,
            &pinned,
            &overridden
        ));
    }

    #[test]
    fn suppresses_override_derivative_contradiction_even_when_winner_is_not_a_chain_member() {
        // `node_a` was pinned below its chain-derived rank by an explicit
        // override (already named in a separate "override pins chain
        // member" warning) — every contradiction this produces against
        // some OTHER, non-chain node is a mechanical downstream echo of
        // that one already-reported decision (design study §5.2, bucket
        // OVERRIDE-DERIVATIVE), not new information, even though `node_b`
        // itself is plain. `node_b` is NOT itself overridden, so clause 2
        // fires.
        let c = contradiction("/pinned_chain_member", "/nonchain_winner", "deadline_us");
        let chain_members = BTreeSet::from(["/pinned_chain_member".to_string()]);
        let pinned = BTreeSet::from(["/pinned_chain_member".to_string()]);
        let overridden = BTreeSet::from(["/pinned_chain_member".to_string()]);
        assert!(should_suppress_contradiction(
            &c,
            &chain_members,
            &pinned,
            &overridden
        ));
    }

    #[test]
    fn keeps_contradiction_when_both_sides_independently_overridden() {
        // Double-override guard (W1 review, Important): `node_a` was pinned
        // below its chain rank by one override, but the winner (`node_b`,
        // non-chain) got its winning priority from a SEPARATE, independent
        // override. The contradiction is then a two-override interaction —
        // absent node_a's pin it would sit at its higher chain-derived rank,
        // yet node_b's own override could still push it above that rank, so
        // the contradiction is not purely a mechanical consequence of
        // node_a's pin. Attributing it solely to node_a's override and
        // folding it away would silently drop genuine two-cause signal — so
        // clause 2 must NOT fire.
        let c = contradiction(
            "/pinned_chain_member",
            "/overridden_nonchain",
            "deadline_us",
        );
        let chain_members = BTreeSet::from(["/pinned_chain_member".to_string()]);
        let pinned = BTreeSet::from(["/pinned_chain_member".to_string()]);
        let overridden = BTreeSet::from([
            "/pinned_chain_member".to_string(),
            "/overridden_nonchain".to_string(),
        ]);
        assert!(!should_suppress_contradiction(
            &c,
            &chain_members,
            &pinned,
            &overridden
        ));
    }

    /// Phase 41.6 (rlm v0.3.0): `manual` is reachable from a v2 file and
    /// derives nothing, so `overrides:` are the only placement; the legacy
    /// `.toml` schema is refused, naming the v2 form.
    #[test]
    fn derive_manual_yaml_places_nodes_by_override_only() {
        let dump = dump_two_plain_nodes();
        let yaml = "target: posix\npriority_assignment: manual\noverrides:\n  fast_node: { priority: 20, sched_class: SCHED_FIFO }\n";
        with_temp_file("yaml", yaml, |path| {
            let derived = derive_sched_plan(&dump, None, path, "posix", SchedApplyMode::Warn)
                .expect("a manual v2 file derives");
            assert_eq!(derived.mapper, "manual");
            let fast = derived
                .plan
                .tasks
                .iter()
                .find(|t| t.members.contains(&"/fast_node".to_string()))
                .expect("fast_node placed");
            assert_eq!(fast.priority, 20);
            assert_eq!(fast.sched_class.as_deref(), Some("SCHED_FIFO"));
            assert!(matches!(
                derived.provenance.get("/fast_node"),
                Some(Provenance::Override { .. })
            ));
            let default_task = derived
                .plan
                .tasks
                .iter()
                .find(|t| t.name == ros_launch_manifest_sched::DEFAULT_TASK)
                .expect("default task");
            assert_eq!(default_task.members, vec!["/slow_node".to_string()]);
        });
        with_temp_file("toml", "[tasks.rt]\n", |path| {
            let err = derive_sched_plan(&dump, None, path, "posix", SchedApplyMode::Warn)
                .expect_err("the legacy schema is refused");
            let msg = format!("{err:#}");
            assert!(msg.contains("removed in rlm v0.3.0"), "{msg}");
            assert!(msg.contains("priority_assignment: manual"), "{msg}");
        });
    }

    // ── Phase 80: a composable task `check` cannot promise ──

    fn derived_of(tasks: Vec<ResolvedTask>) -> DerivedSchedPlan {
        DerivedSchedPlan {
            plan: ResolvedTaskTable { tasks },
            target: "linux".into(),
            mapper: "rate_monotonic".into(),
            warnings: vec![],
            notes: vec![],
            provenance: BTreeMap::new(),
            chain_member_nodes: BTreeSet::new(),
            suppressed_contradictions: 0,
        }
    }

    #[test]
    fn the_composable_task_note_names_each_tasked_composable() {
        let mut default_task = rt_task(ros_launch_manifest_sched::DEFAULT_TASK, 0);
        default_task.sched_class = None;
        default_task.members = vec!["/idle_composable".into()];
        let derived = derived_of(vec![
            rt_task("/cv/detect", 39),
            rt_task("/plain", 38),
            default_task,
        ]);
        let containers = BTreeMap::from([
            ("/cv/detect".to_string(), "/cv/container".to_string()),
            ("/idle_composable".to_string(), "/cv/container".to_string()),
        ]);
        let note = render_composable_task_note(&derived, &containers);
        assert!(note.starts_with("note: 1 composable(s)"), "{note}");
        assert!(
            note.contains("  /cv/detect: /cv/detect SCHED_FIFO 39 in /cv/container"),
            "{note}"
        );
        // A standalone node is its own process, and a default task is
        // nothing to apply.
        assert!(!note.contains("/plain"), "{note}");
        assert!(!note.contains("/idle_composable"), "{note}");
    }

    #[test]
    fn the_composable_task_note_is_empty_without_a_tasked_composable() {
        let derived = derived_of(vec![rt_task("/plain", 38)]);
        let containers = BTreeMap::from([("/c/x".to_string(), "/c/container".to_string())]);
        assert_eq!(render_composable_task_note(&derived, &containers), "");
    }

    // ── Phase 60: SCHED_DEADLINE derivation ──

    fn rt_task(name: &str, priority: i64) -> ResolvedTask {
        ResolvedTask {
            name: name.to_string(),
            priority: priority.into(),
            sched_class: Some("SCHED_FIFO".to_string()),
            class: Some("real_time".to_string()),
            members: vec![name.to_string()],
            posix: Some(ros_launch_manifest_sched::PosixPlacement {
                sched: ros_launch_manifest_sched::PosixSched::Fifo {
                    priority: priority as i32,
                },
                affinity: ros_launch_manifest_sched::PosixAffinity::Inherit,
                uclamp: None,
            }),
            ..Default::default()
        }
    }

    fn mapper_node(name: &str, rate_hz: Option<f64>) -> ros_launch_manifest_sched::MapperNode {
        ros_launch_manifest_sched::MapperNode {
            name: name.to_string(),
            scope: "/".to_string(),
            rate_hz,
            ..Default::default()
        }
    }

    fn platform(
        reservations: ros_launch_manifest_sched::ReservationMode,
    ) -> ros_launch_manifest_sched::PlatformFile {
        ros_launch_manifest_sched::PlatformFile {
            measured: Default::default(),
            requires: Default::default(),
            discovery: None,
            target: "posix".to_string(),
            priority_assignment: "chain_aware".to_string(),
            reservations,
            resources: ros_launch_manifest_sched::PlatformResources::default(),
            overrides: Default::default(),
            supervision: None,
            realization: None,
        }
    }

    #[test]
    fn reservations_off_leaves_every_task_at_fixed_priority() {
        // Budgets are still parsed and carried; they simply do not select a
        // policy. Adding one budget must never change scheduling on its own.
        let mut plan = ResolvedTaskTable {
            tasks: vec![rt_task("/a", 40)],
        };
        let input = ros_launch_manifest_sched::MapperInput {
            nodes: vec![mapper_node("/a", Some(10.0))],
            ..Default::default()
        };
        let budgets = BTreeMap::from([("/a".to_string(), 8_000u64)]);
        derive_reservations(
            &mut plan,
            &platform(ros_launch_manifest_sched::ReservationMode::Off),
            &input,
            &BTreeSet::new(),
            &budgets,
            &mut Vec::new(),
        )
        .expect("off is never an error");
        assert_eq!(plan.tasks[0].sched_class.as_deref(), Some("SCHED_FIFO"));
    }

    /// #263: the response ends after the reservation's deadline by up to twice
    /// the release latency, so a limit leaves the reservation that much less.
    /// A period is never rounded above the timer's.
    #[test]
    fn a_reservation_ends_early_enough_for_the_nodes_limit() {
        let derive = |rate, limit: Option<u64>, latency: Option<&str>| {
            let mut plan = ResolvedTaskTable {
                tasks: vec![rt_task("/a", 40)],
            };
            let mut node = mapper_node("/a", Some(rate));
            node.deadline_us = limit;
            let input = ros_launch_manifest_sched::MapperInput {
                nodes: vec![node],
                ..Default::default()
            };
            let mut file = platform(ros_launch_manifest_sched::ReservationMode::Required);
            if let Some(max) = latency {
                file.measured = serde_yaml_ng::from_str(&format!(
                    "posix: {{ kernel_release_latency: {{ max: {max}, source: measured, n: 1000, \
                     run: timerlat }} }}"
                ))
                .unwrap();
            }
            derive_reservations(
                &mut plan,
                &file,
                &input,
                &BTreeSet::new(),
                &BTreeMap::from([("/a".to_string(), 8_000u64)]),
                &mut Vec::new(),
            )
            .unwrap();
            (plan.tasks[0].deadline_us, plan.tasks[0].period_us)
        };
        assert_eq!(
            derive(60.0, Some(10_000), None),
            (Some(10_000), Some(16_666))
        );
        assert_eq!(
            derive(50.0, Some(10_000), Some("34us")),
            (Some(9_932), Some(20_000))
        );
        // No limit: the period, which nothing has to end before.
        assert_eq!(
            derive(50.0, None, Some("34us")),
            (Some(20_000), Some(20_000))
        );
        // A runtime that would no longer fit leaves the limit.
        assert_eq!(
            derive(50.0, Some(8_060), Some("34us")),
            (Some(8_060), Some(20_000))
        );
    }

    #[test]
    fn a_declared_budget_and_rate_become_a_reservation() {
        let mut plan = ResolvedTaskTable {
            tasks: vec![rt_task("/a", 40)],
        };
        let input = ros_launch_manifest_sched::MapperInput {
            nodes: vec![mapper_node("/a", Some(10.0))],
            ..Default::default()
        };
        let budgets = BTreeMap::from([("/a".to_string(), 8_000u64)]);
        derive_reservations(
            &mut plan,
            &platform(ros_launch_manifest_sched::ReservationMode::Required),
            &input,
            &BTreeSet::new(),
            &budgets,
            &mut Vec::new(),
        )
        .expect("a budget plus a rate is everything a reservation needs");

        let posix = plan.tasks[0].posix.as_ref().expect("typed placement");
        let ros_launch_manifest_sched::PosixSched::Deadline {
            runtime_ns,
            deadline_ns,
            period_ns,
            overrun,
        } = posix.sched
        else {
            panic!("expected a reservation, got {:?}", posix.sched);
        };
        assert_eq!(runtime_ns, 8_000_000, "8000us declared cost");
        assert_eq!(period_ns, 100_000_000, "10Hz -> 100ms");
        // Implicit deadline: none declared, so the period stands in.
        assert_eq!(deadline_ns, period_ns);
        // v2 has no way to author `deadline_policy`, so SIGXCPU stays off.
        assert!(!overrun);
        assert_eq!(plan.tasks[0].sched_class.as_deref(), Some("SCHED_DEADLINE"));
        // The priority the mapper derived survives — the apply layer gives it
        // to the node's sibling threads, since only the leader is reserved.
        assert_eq!(plan.tasks[0].priority, 40);
    }

    #[test]
    fn a_missing_budget_is_refused_naming_every_node() {
        // All-or-nothing: a band holding both a reservation and a fixed
        // priority loses the order the mapper computed, invisibly.
        let mut plan = ResolvedTaskTable {
            tasks: vec![rt_task("/a", 40), rt_task("/b", 30)],
        };
        let input = ros_launch_manifest_sched::MapperInput {
            nodes: vec![mapper_node("/a", Some(10.0)), mapper_node("/b", Some(20.0))],
            ..Default::default()
        };
        let budgets = BTreeMap::from([("/a".to_string(), 8_000u64)]);
        let err = derive_reservations(
            &mut plan,
            &platform(ros_launch_manifest_sched::ReservationMode::Required),
            &input,
            &BTreeSet::new(),
            &budgets,
            &mut Vec::new(),
        )
        .expect_err("a partially-budgeted band must be refused");
        let msg = err.to_string();
        assert!(
            msg.contains("/b"),
            "must name the node without a budget: {msg}"
        );
        assert!(
            !msg.contains("/a"),
            "must not blame the budgeted node: {msg}"
        );
        assert!(
            msg.contains("reservations: off"),
            "must offer the way out: {msg}"
        );
    }

    #[test]
    fn a_container_is_exempt_and_keeps_fixed_priority() {
        // Without this, every launch with composable nodes (and so a container
        // process, in any `--container-mode`) would be a hard error its author
        // could not fix.
        let mut plan = ResolvedTaskTable {
            tasks: vec![rt_task("/a", 40), rt_task("/container", 30)],
        };
        let input = ros_launch_manifest_sched::MapperInput {
            nodes: vec![
                mapper_node("/a", Some(10.0)),
                mapper_node("/container", Some(10.0)),
            ],
            ..Default::default()
        };
        let budgets = BTreeMap::from([("/a".to_string(), 8_000u64)]);
        let containers = BTreeSet::from(["/container".to_string()]);
        let mut warnings = Vec::new();
        derive_reservations(
            &mut plan,
            &platform(ros_launch_manifest_sched::ReservationMode::Required),
            &input,
            &containers,
            &budgets,
            &mut warnings,
        )
        .expect("a container needs no budget");

        let by_name = |n: &str| plan.tasks.iter().find(|t| t.name == n).unwrap();
        assert_eq!(by_name("/a").sched_class.as_deref(), Some("SCHED_DEADLINE"));
        assert_eq!(
            by_name("/container").sched_class.as_deref(),
            Some("SCHED_FIFO")
        );
        assert_eq!(warnings.len(), 1);
        assert!(warnings[0].contains("/container"), "{}", warnings[0]);
        assert!(warnings[0].contains("supervisor"), "{}", warnings[0]);
    }

    #[test]
    fn a_node_with_no_timing_fact_is_outside_the_rule() {
        // Nothing to build a period from, so it is not a candidate and its
        // missing budget is not a violation.
        let mut plan = ResolvedTaskTable {
            tasks: vec![rt_task("/a", 40)],
        };
        let input = ros_launch_manifest_sched::MapperInput {
            nodes: vec![mapper_node("/a", None)],
            ..Default::default()
        };
        derive_reservations(
            &mut plan,
            &platform(ros_launch_manifest_sched::ReservationMode::Required),
            &input,
            &BTreeSet::new(),
            &BTreeMap::new(),
            &mut Vec::new(),
        )
        .expect("no timing fact means no reservation and no violation");
        assert_eq!(plan.tasks[0].sched_class.as_deref(), Some("SCHED_FIFO"));
    }

    #[test]
    fn a_reservation_drops_an_explicit_cpu_pin_and_says_so() {
        // A deadline thread's affinity may not be narrower than its root
        // domain, so a pin is not merely ignored - it would make the apply
        // fail with EPERM.
        let mut plan = ResolvedTaskTable {
            tasks: vec![ResolvedTask {
                posix: Some(ros_launch_manifest_sched::PosixPlacement {
                    sched: ros_launch_manifest_sched::PosixSched::Fifo { priority: 40 },
                    affinity: ros_launch_manifest_sched::PosixAffinity::Cpus { cpus: vec![3] },
                    uclamp: None,
                }),
                ..rt_task("/a", 40)
            }],
        };
        let input = ros_launch_manifest_sched::MapperInput {
            nodes: vec![mapper_node("/a", Some(10.0))],
            ..Default::default()
        };
        let budgets = BTreeMap::from([("/a".to_string(), 8_000u64)]);
        let mut warnings = Vec::new();
        derive_reservations(
            &mut plan,
            &platform(ros_launch_manifest_sched::ReservationMode::Required),
            &input,
            &BTreeSet::new(),
            &budgets,
            &mut warnings,
        )
        .expect("derives");
        assert_eq!(
            plan.tasks[0].posix.as_ref().unwrap().affinity,
            ros_launch_manifest_sched::PosixAffinity::Inherit
        );
        assert_eq!(warnings.len(), 1);
        assert!(warnings[0].contains("EPERM"), "{}", warnings[0]);
    }

    // ── Phase 60: the posix override vocabulary ──

    /// Build a one-node plan and apply a single override to it, returning the
    /// resulting task and any warnings.
    fn apply_one_override(
        derived_class: Option<&str>,
        derived_priority: i64,
        yaml_body: &str,
    ) -> (ResolvedTask, Vec<String>) {
        let mut table = ResolvedTaskTable {
            tasks: vec![ResolvedTask {
                name: "/n".to_string(),
                priority: derived_priority.into(),
                sched_class: derived_class.map(str::to_string),
                class: Some("real_time".to_string()),
                members: vec!["/n".to_string()],
                ..Default::default()
            }],
        };
        let src =
            format!("target: posix\npriority_assignment: manual\noverrides:\n  /n:\n{yaml_body}");
        let file =
            ros_launch_manifest_sched::parse_platform_file_yaml(&src).expect("override must parse");
        let mut warnings = Vec::new();
        let mut overridden = BTreeMap::new();
        apply_overrides(&mut table, &file.overrides, &mut warnings, &mut overridden);
        (table.tasks.remove(0), warnings)
    }

    #[test]
    fn a_batch_override_reaches_the_typed_placement_with_its_nice_value() {
        let (task, warnings) = apply_one_override(
            Some("SCHED_FIFO"),
            40,
            "    sched_class: SCHED_BATCH\n    nice: 10\n",
        );
        assert_eq!(
            task.posix.as_ref().map(|p| p.sched),
            Some(ros_launch_manifest_sched::PosixSched::Batch { nice: 10 })
        );
        // Demoted out of RT, so the contradictory `class: real_time` label
        // must be gone too.
        assert_eq!(task.class, None);
        assert!(warnings.is_empty(), "{warnings:?}");
    }

    /// Issue #0137 (GitHub #39): what the platform file states reaches the
    /// model's terms, where it used to be named and dropped.
    #[test]
    fn the_whole_placement_reaches_the_model() {
        use ros_launch_manifest_sched::types::Uclamp;
        let placed = |class: &str, over: &str| {
            let (task, _) = apply_one_override(Some(class), 40, over);
            model_placement(&task)
        };
        assert_eq!(placed("SCHED_FIFO", "    cpus: [2]\n").core, Some(2));
        let p = placed("SCHED_FIFO", "    cpus: [2, 3]\n    uclamp_max: 512\n");
        assert_eq!((p.core, p.cpus), (None, Some(vec![2, 3])));
        assert_eq!(
            p.uclamp,
            Some(Uclamp {
                min: None,
                max: Some(512)
            })
        );
        let p = placed("SCHED_FIFO", "    sched_class: SCHED_BATCH\n    nice: 10\n");
        assert_eq!(p.nice, Some(10));
        assert_eq!(
            placed("SCHED_FIFO", "    priority: 30\n"),
            ModelPlacement::default()
        );
    }

    #[test]
    fn a_cpus_override_produces_a_multi_cpu_mask() {
        let (task, warnings) = apply_one_override(Some("SCHED_FIFO"), 40, "    cpus: [2, 3]\n");
        assert_eq!(
            task.posix.as_ref().map(|p| p.affinity.clone()),
            Some(ros_launch_manifest_sched::PosixAffinity::Cpus { cpus: vec![2, 3] })
        );
        assert!(warnings.is_empty(), "{warnings:?}");
    }

    #[test]
    fn uclamp_min_on_an_rt_policy_warns_that_it_does_nothing() {
        let (task, warnings) = apply_one_override(Some("SCHED_FIFO"), 40, "    uclamp_min: 512\n");
        assert_eq!(warnings.len(), 1, "{warnings:?}");
        assert!(warnings[0].contains("no-op"), "{}", warnings[0]);
        assert!(
            warnings[0].contains("sched_util_clamp_min_rt_default"),
            "the warning should name the system-wide alternative: {}",
            warnings[0]
        );
        // Still applied — warned about, not silently dropped.
        assert_eq!(
            task.posix.as_ref().and_then(|p| p.uclamp),
            Some((512, 1024))
        );
    }

    #[test]
    fn uclamp_min_on_a_best_effort_policy_is_silent() {
        let (_, warnings) = apply_one_override(
            Some("SCHED_FIFO"),
            40,
            "    sched_class: SCHED_OTHER\n    uclamp_min: 512\n",
        );
        assert!(
            warnings.is_empty(),
            "meaningful on CFS, so no warning: {warnings:?}"
        );
    }

    #[test]
    fn a_deadline_override_without_a_budget_is_refused_with_a_reason() {
        let (task, warnings) =
            apply_one_override(Some("SCHED_FIFO"), 40, "    sched_class: SCHED_DEADLINE\n");
        assert_eq!(warnings.len(), 1, "{warnings:?}");
        assert!(warnings[0].contains("budget_us"), "{}", warnings[0]);
        // Left as derived rather than half-built from invented numbers.
        assert!(task.posix.is_none() || task.posix.as_ref().unwrap().sched.priority().is_some());
    }

    // ── Phase 44.4: chain_aware pipeline wiring ──

    #[test]
    fn derive_chain_aware_ranks_boundary_and_segment_with_chain_aware_provenance() {
        let dump = dump_two_plain_nodes();
        let index = index_with_chain();
        with_temp_file("yaml", V2_CHAIN_AWARE_BAND, |path| {
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("derive");
            assert_eq!(derived.mapper, "chain_aware");
            // No warnings, and for the right reason now. This once passed
            // because chain resolution read the path's `max_latency_ms` as
            // its cost; with that removed the boundary's cost is absent, and
            // until ros-launch-manifest#18 that read as "feasible ON
            // INCOMPLETE EVIDENCE". /fast_node/tick publishes the chain's
            // input, /link_topic: it is the chain's stimulus, whose cost is
            // not the chain's, so no evidence is missing.
            assert!(derived.warnings.is_empty(), "{:?}", derived.warnings);
            assert_eq!(
                derived.chain_member_nodes,
                std::collections::BTreeSet::from([
                    "/fast_node".to_string(),
                    "/slow_node".to_string()
                ])
            );

            // Sink-first: the Segment (react, chain-adjacent to nothing
            // downstream — it IS the sink) outranks the Boundary (tick).
            let fast = derived
                .plan
                .tasks
                .iter()
                .find(|t| t.members == vec!["/fast_node".to_string()])
                .expect("fast_node task");
            let slow = derived
                .plan
                .tasks
                .iter()
                .find(|t| t.members == vec!["/slow_node".to_string()])
                .expect("slow_node task");
            assert!(
                slow.priority > fast.priority,
                "segment (sink) must outrank boundary: slow={} fast={}",
                slow.priority,
                fast.priority
            );

            match derived.provenance.get("/fast_node").expect("fast_node") {
                Provenance::ChainAware { line } => {
                    assert!(line.contains("derived(chain_aware:"), "{line}");
                    assert!(line.contains("boundary"), "{line}");
                    assert!(
                        line.contains(&format!("-> prio {}", fast.priority)),
                        "{line}"
                    );
                }
                other => panic!("expected ChainAware provenance, got {other:?}"),
            }
            match derived.provenance.get("/slow_node").expect("slow_node") {
                Provenance::ChainAware { line } => {
                    assert!(line.contains("derived(chain_aware:"), "{line}");
                    assert!(line.contains("segment"), "{line}");
                }
                other => panic!("expected ChainAware provenance, got {other:?}"),
            }
        });
    }

    /// Two INDEPENDENT single-boundary chains (`chain_a` over `/fast_node`,
    /// `chain_b` over `/slow_node`) — no `via` linking them at all. Distinct
    /// chains never collapse into each other under band compression (design
    /// step 7: "never across the chain/non-chain divide or a criticality
    /// bucket [or a different chain]"), so a width-1 band is guaranteed to
    /// overflow with exactly 2 irreducible classes — unlike
    /// `index_with_chain`'s single 2-element chain, where both elements
    /// share one `coarse_group` and DO legally collapse together under
    /// scarcity.
    fn index_with_two_independent_chains() -> ManifestIndex {
        use crate::ros::manifest_loader::{
            ContractChannel, ResolvedManifest, ResolvedNodePath, ResolvedScopePath, ResolvedTopic,
        };
        use ros_launch_manifest_types::{Manifest, NodeDecl, PathDecl, Trigger};

        let mut index = ManifestIndex::default();
        let mut nodes = BTreeMap::new();

        for (node, path_name, rate, endpoint, topic, chain) in [
            (
                "fast_node",
                "tick",
                50.0,
                "fast_out",
                "/fast_topic",
                "chain_a",
            ),
            (
                "slow_node",
                "tick2",
                10.0,
                "slow_out",
                "/slow_topic",
                "chain_b",
            ),
        ] {
            let decl = PathDecl {
                trigger: Some(Trigger::Timer {
                    rate_hz: rate,
                    jitter: None,
                }),
                output: vec![endpoint.to_string()],
                ..Default::default()
            };
            index.node_paths.push(ResolvedNodePath {
                node_fqn: format!("/{node}"),
                path_name: path_name.to_string(),
                path: decl.clone(),
                scope_id: 0,
            });
            nodes.insert(
                node.to_string(),
                NodeDecl {
                    paths: BTreeMap::from([(path_name.to_string(), decl)]),
                    // The chain's input: a cache the timer path reads.
                    subscribers: BTreeMap::from([(
                        "cfg".to_string(),
                        ros_launch_manifest_types::EndpointProps {
                            state: Some(true),
                            ..Default::default()
                        },
                    )]),
                    ..Default::default()
                },
            );
            let input_topic = format!("{topic}_cfg");
            index.topics.insert(
                input_topic.clone(),
                ResolvedTopic {
                    derived_from_remaps: false,
                    fqn: input_topic.clone(),
                    msg_type: "std_msgs/msg/String".to_string(),
                    qos: None,
                    publishers: vec![],
                    subscribers: vec![format!("/{node}/cfg")],
                    rate_hz: None,
                    derived_rate_hz: None,
                    lossless: false,
                    e2e: None,
                    depends_on: None,
                    scope_ids: vec![0],
                    on_silence_after_ms: None,
                },
            );
            index.topics.insert(
                topic.to_string(),
                ResolvedTopic {
                    derived_from_remaps: false,
                    fqn: topic.to_string(),
                    msg_type: "std_msgs/msg/String".to_string(),
                    qos: None,
                    publishers: vec![format!("/{node}/{endpoint}")],
                    subscribers: vec![],
                    rate_hz: None,
                    derived_rate_hz: None,
                    lossless: false,
                    e2e: None,
                    depends_on: None,
                    scope_ids: vec![0],
                    on_silence_after_ms: None,
                },
            );
            // A single-boundary route: a cache the timer path reads, to the
            // topic it publishes. (The two ends used to be the same topic,
            // which states a feedback loop since rlm v0.3.52.)
            index.scope_paths.push(ResolvedScopePath {
                scope_id: 0,
                path_name: chain.to_string(),
                input_topics: vec![input_topic],
                output_topics: vec![topic.to_string()],
                path: PathDecl {
                    max_latency: Some(ros_launch_manifest_types::spelled(
                        ros_launch_manifest_types::field_table::Context::Path,
                        "max_latency",
                        ros_launch_manifest_types::duration::Duration::from_millis_f64(1000.0),
                    )),
                    ..Default::default()
                },
            });
        }

        let manifest = Manifest {
            version: 1,
            nodes,
            ..Default::default()
        };
        index.manifests.insert(
            0,
            ResolvedManifest {
                scope_id: 0,
                pkg: Some("two_chain_fixture".to_string()),
                file: "two_nodes.launch.xml".to_string(),
                ns: "/".to_string(),
                channel: ContractChannel::Provider,
                contract_path: PathBuf::from(
                    "/opt/share/two_chain_fixture/launch/two_nodes.contract.yaml",
                ),
                manifest,
                source: String::new(),
                diagnostics: vec![],
            },
        );
        index
    }

    #[test]
    fn derive_chain_aware_band_too_narrow_warns_in_warn_mode_errors_in_strict() {
        let dump = dump_two_plain_nodes();
        let index = index_with_two_independent_chains();
        // Guard against the vacuous pass this test spent a while in: when
        // authored `chains:` stopped reaching the mapper, ZERO chains reached
        // it here and the assertions below still passed, because two distinct
        // NON-chain nodes also refuse to collapse. The warning was right for
        // the wrong reason, which is no test at all.
        let (reaching, _) = crate::ros::sched_derive::mapper_input_via_model(
            &dump,
            Some(&index),
            &Costs::default(),
        );
        assert_eq!(
            reaching.chains.len(),
            2,
            "this test is about two DISTINCT chains not collapsing; without two \
             chains reaching the mapper it proves nothing: {:?}",
            reaching.chains.iter().map(|c| &c.name).collect::<Vec<_>>()
        );
        // A single-priority band: two DIFFERENT chains' items never
        // collapse into each other (design step 7), so 2 irreducible
        // classes can't fit into width 1 — guaranteed `BandTooNarrow`.
        let narrow_yaml = "\
target: posix
priority_assignment: chain_aware
resources:
  rt_priority_band: { min: 45, max: 45 }
";
        with_temp_file("yaml", narrow_yaml, |path| {
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("warn mode clamps, does not error");
            assert!(
                derived
                    .warnings
                    .iter()
                    .any(|w| w.contains("rt_priority_band") && w.contains("narrower")),
                "{:?}",
                derived.warnings
            );
        });
        with_temp_file("yaml", narrow_yaml, |path| {
            let err = derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Strict)
                .expect_err("strict mode must refuse a too-narrow band");
            let msg = err.to_string();
            assert!(msg.contains("narrower"), "{msg}");
        });
    }

    // ── Phase 45.5: chain_member_nodes_from_chains (shared by derive + from_model) ──

    #[test]
    fn chain_member_nodes_from_chains_walks_segments_and_boundaries() {
        use ros_launch_manifest_sched::{
            ChainSemantics as SchedChainSemantics, Criticality, SegmentNode,
        };

        let chains = vec![ResolvedChain {
            name: "c".to_string(),
            criticality: Criticality::Medium,
            max_latency_ms: 10.0,
            semantics: SchedChainSemantics::Reaction,
            elements: vec![
                ChainElement::Boundary {
                    node: "/a".to_string(),
                    path: "tick".to_string(),
                    period_ms: 10.0,
                    exec_ms: None,
                    role: None,
                },
                ChainElement::Segment {
                    nodes_in_topo_order: vec![
                        SegmentNode {
                            node: "/b".to_string(),
                            path: "x".to_string(),
                        },
                        SegmentNode {
                            node: "/c".to_string(),
                            path: "y".to_string(),
                        },
                    ],
                },
            ],
        }];
        assert_eq!(
            chain_member_nodes_from_chains(&chains),
            BTreeSet::from(["/a".to_string(), "/b".to_string(), "/c".to_string()])
        );
    }

    #[test]
    fn chain_member_nodes_from_chains_empty_for_no_chains() {
        assert!(chain_member_nodes_from_chains(&[]).is_empty());
    }

    // ── Phase 41.4: provenance + `--explain` ──

    #[test]
    fn provenance_marks_override_derived_and_default() {
        let dump = dump_two_plain_nodes();
        let index = index_with_rates();
        // fast_node/slow_node both have rate facts (derived); pin slow_node
        // via an override; a third fact-less node lands in the default task.
        let yaml = "\
target: posix
priority_assignment: rate_monotonic
resources:
  rt_priority_band: { min: 10, max: 40 }
overrides:
  slow_node: { priority: 39, core: 0 }
";
        with_temp_file("yaml", yaml, |path| {
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("derive");

            match derived.provenance.get("/fast_node").expect("fast_node") {
                Provenance::Derived { mapper, fact } => {
                    assert_eq!(mapper, "rate_monotonic");
                    assert!(fact.contains("100"), "{fact}");
                    assert!(fact.contains("prio 40"), "{fact}");
                }
                other => panic!("expected Derived, got {other:?}"),
            }

            match derived.provenance.get("/slow_node").expect("slow_node") {
                Provenance::Override { selector } => assert_eq!(selector, "slow_node"),
                other => panic!("expected Override, got {other:?}"),
            }
        });
    }

    #[test]
    fn provenance_default_for_factless_node() {
        let dump = dump_two_plain_nodes();
        // No contract index: both nodes are fact-less.
        let yaml = "\
target: posix
priority_assignment: rate_monotonic
resources:
  rt_priority_band: { min: 10, max: 40 }
";
        with_temp_file("yaml", yaml, |path| {
            let derived = derive_sched_plan(&dump, None, path, "posix", SchedApplyMode::Warn)
                .expect("derive");
            assert_eq!(
                derived.provenance.get("/fast_node"),
                Some(&Provenance::Default)
            );
            assert_eq!(
                derived.provenance.get("/slow_node"),
                Some(&Provenance::Default)
            );
        });
    }

    #[test]
    fn provenance_promoted_factless_node_is_override_not_default() {
        let dump = dump_two_plain_nodes();
        let yaml = "\
target: posix
priority_assignment: rate_monotonic
resources:
  rt_priority_band: { min: 10, max: 40 }
overrides:
  fast_node: { priority: 20 }
";
        with_temp_file("yaml", yaml, |path| {
            let derived = derive_sched_plan(&dump, None, path, "posix", SchedApplyMode::Warn)
                .expect("derive");
            match derived.provenance.get("/fast_node").expect("fast_node") {
                Provenance::Override { selector } => assert_eq!(selector, "fast_node"),
                other => panic!("expected Override, got {other:?}"),
            }
            assert_eq!(
                derived.provenance.get("/slow_node"),
                Some(&Provenance::Default)
            );
        });
    }

    #[test]
    fn provenance_display_matches_design_format() {
        assert_eq!(
            Provenance::Override {
                selector: "sensor_node".to_string()
            }
            .to_string(),
            "override(sensor_node)"
        );
        assert_eq!(
            Provenance::Derived {
                mapper: "rate_monotonic".to_string(),
                fact: "100 Hz → prio 38".to_string(),
            }
            .to_string(),
            "derived(rate_monotonic: 100 Hz → prio 38)"
        );
        assert_eq!(Provenance::Default.to_string(), "default (no timing facts)");
    }

    /// Two nodes in DIFFERENT scopes, each scope with its own contract file
    /// (distinct paths) — for the dual-scope contradiction-citation test
    /// (W4 review Important #1).
    fn dump_two_nodes_two_scopes() -> LaunchDump {
        let json = serde_json::json!({
            "node": [
                {
                    "executable": "fast_node",
                    "name": "fast_node",
                    "exec_name": "fast_node",
                    "params_files": [],
                    "cmd": [],
                    "scope": 0
                },
                {
                    "executable": "slow_node",
                    "name": "slow_node",
                    "exec_name": "slow_node",
                    "params_files": [],
                    "cmd": [],
                    "scope": 1
                }
            ],
            "load_node": [],
            "container": [],
            "lifecycle_node": [],
            "file_data": {},
            "scopes": [
                {"id": 0, "ns": "/", "parent": null},
                {"id": 1, "ns": "/", "parent": 0}
            ]
        });
        serde_json::from_value(json).expect("valid LaunchDump")
    }

    /// `index_with_rates` across two scopes: a timer path per node, and the
    /// topic promise beside it.
    fn index_with_rates_two_scopes() -> ManifestIndex {
        use crate::ros::manifest_loader::{
            ContractChannel, ResolvedManifest, ResolvedNodePath, ResolvedTopic,
        };
        let mut index = ManifestIndex::default();
        for (topic, node, rate, scope_id) in [
            ("/fast_topic", "/fast_node", 100.0, 0usize),
            ("/slow_topic", "/slow_node", 10.0, 1usize),
        ] {
            index.node_paths.push(ResolvedNodePath {
                node_fqn: node.to_string(),
                path_name: "tick".to_string(),
                path: ros_launch_manifest_types::PathDecl {
                    trigger: Some(ros_launch_manifest_types::Trigger::Timer {
                        rate_hz: rate,
                        jitter: None,
                    }),
                    output: vec!["out".to_string()],
                    ..Default::default()
                },
                scope_id,
            });
            index.topics.insert(
                topic.to_string(),
                ResolvedTopic {
                    derived_from_remaps: false,
                    fqn: topic.to_string(),
                    msg_type: "std_msgs/msg/String".to_string(),
                    qos: None,
                    publishers: vec![format!("{node}/out")],
                    subscribers: vec![],
                    rate_hz: Some(rate),
                    derived_rate_hz: None,
                    lossless: false,
                    e2e: None,
                    depends_on: None,
                    scope_ids: vec![scope_id],
                    on_silence_after_ms: None,
                },
            );
            index.manifests.insert(
                scope_id,
                ResolvedManifest {
                    scope_id,
                    pkg: Some(format!("pkg{scope_id}")),
                    file: format!("scope{scope_id}.launch.xml"),
                    ns: "/".to_string(),
                    channel: ContractChannel::Provider,
                    contract_path: PathBuf::from(format!(
                        "/opt/share/pkg{scope_id}/launch/scope{scope_id}.contract.yaml"
                    )),
                    manifest: Default::default(),
                    source: String::new(),
                    diagnostics: vec![],
                },
            );
        }
        index
    }

    #[test]
    fn contradiction_warning_cites_both_scopes_contracts() {
        let dump = dump_two_nodes_two_scopes();
        let index = index_with_rates_two_scopes();
        // Invert the rate order: slow (scope 1) pinned above fast (scope 0).
        let yaml = "\
target: posix
priority_assignment: rate_monotonic
resources:
  rt_priority_band: { min: 10, max: 40 }
overrides:
  slow_node: { priority: 40 }
  fast_node: { priority: 12 }
";
        with_temp_file("yaml", yaml, |path| {
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("contradictions are warnings, never fatal");
            let msg = derived
                .warnings
                .iter()
                .find(|w| w.contains("contradicts"))
                .expect("expected a contradiction warning");
            // BOTH scopes' contract files must be cited (W4 review
            // Important #1) — a multi-include tree can put the two nodes
            // of a contradicting pair in different contracts.
            assert!(msg.contains("scope0.contract.yaml"), "{msg}");
            assert!(msg.contains("scope1.contract.yaml"), "{msg}");
        });
    }

    #[test]
    fn contradiction_warning_dedupes_identical_contract_citation() {
        // Same-scope pair (both nodes in scope 0, one shared contract):
        // the contract path must appear exactly once, not twice.
        let dump = dump_two_plain_nodes();
        let index = index_with_rates();
        let yaml = "\
target: posix
priority_assignment: rate_monotonic
resources:
  rt_priority_band: { min: 10, max: 40 }
overrides:
  slow_node: { priority: 40 }
  fast_node: { priority: 12 }
";
        with_temp_file("yaml", yaml, |path| {
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("derive");
            let msg = derived
                .warnings
                .iter()
                .find(|w| w.contains("contradicts"))
                .expect("expected a contradiction warning");
            assert_eq!(
                msg.matches("two_nodes.contract.yaml").count(),
                1,
                "identical contract citation must be deduped: {msg}"
            );
        });
    }

    #[test]
    fn contradiction_warning_cites_contract_and_platform_file() {
        let dump = dump_two_plain_nodes();
        let index = index_with_rates();
        // Pin the SLOW node above the fast one — contradicts the rate order
        // (reuses `derive_rate_contradiction_from_override_is_warned`'s
        // scenario, but this test asserts the file-citation wording added
        // in Phase 41.4).
        let yaml = "\
target: posix
priority_assignment: rate_monotonic
resources:
  rt_priority_band: { min: 10, max: 40 }
overrides:
  slow_node: { priority: 40 }
  fast_node: { priority: 12 }
";
        with_temp_file("yaml", yaml, |path| {
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("contradictions are warnings, never fatal");
            let msg = derived
                .warnings
                .iter()
                .find(|w| w.contains("contradicts"))
                .expect("expected a contradiction warning");
            assert!(msg.contains("platform file:"), "{msg}");
            assert!(msg.contains(&path.display().to_string()), "{msg}");
        });
    }

    #[test]
    fn render_explain_shows_override_derived_default_and_footer() {
        let dump = dump_two_plain_nodes();
        let index = index_with_rates();
        let yaml = "\
target: posix
priority_assignment: rate_monotonic
resources:
  rt_priority_band: { min: 10, max: 40 }
overrides:
  slow_node: { priority: 39, core: 0 }
";
        with_temp_file("yaml", yaml, |path| {
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("derive");
            let resolved = ResolvedPlatformFile {
                path: path.to_path_buf(),
                channel: PlatformFileChannel::Explicit,
            };
            let text = render_explain(&derived, &resolved, Some(&index));

            // Header + per-node rows.
            assert!(text.contains("PROVENANCE"), "{text}");
            assert!(
                text.contains("/fast_node") && text.contains("derived(rate_monotonic: 100 Hz"),
                "{text}"
            );
            assert!(
                text.contains("/slow_node") && text.contains("override(slow_node)"),
                "{text}"
            );

            // Footer: platform file + per-scope contract, channel-tagged.
            assert!(
                text.contains(&format!("system file: explicit({})", path.display())),
                "{text}"
            );
            assert!(text.contains("contract[scope 0,"), "{text}");
            assert!(text.contains("provider("), "{text}");
        });
    }

    #[test]
    fn render_explain_shows_chain_aware_provenance_and_max_over_paths_note() {
        let dump = dump_two_plain_nodes();
        let index = index_with_chain();
        with_temp_file("yaml", V2_CHAIN_AWARE_BAND, |path| {
            let derived =
                derive_sched_plan(&dump, Some(&index), path, "posix", SchedApplyMode::Warn)
                    .expect("derive");
            let resolved = ResolvedPlatformFile {
                path: path.to_path_buf(),
                channel: PlatformFileChannel::Explicit,
            };
            let text = render_explain(&derived, &resolved, Some(&index));
            eprintln!("--- chain_aware --explain output ---\n{text}");

            // Both nodes show a `derived(chain_aware: ...)` line, matching
            // the design's `--explain` provenance format (§8):
            // `derived(chain_aware: <chain> ... ) -> prio <N>`. Neither has
            // >1 ranked path here, so no "(max over N paths)" note.
            assert!(text.contains("derived(chain_aware:"), "{text}");
            assert!(text.contains("sensing_chain"), "{text}");
            assert!(!text.contains("max over"), "{text}");
            assert!(text.contains("system file: explicit("), "{text}");
            assert!(text.contains("contract[scope 0,"), "{text}");
        });
    }

    #[test]
    fn render_explain_default_node_has_no_provenance_entry_falls_back() {
        let dump = dump_two_plain_nodes();
        let yaml = "\
target: posix
priority_assignment: rate_monotonic
resources:
  rt_priority_band: { min: 10, max: 40 }
";
        with_temp_file("yaml", yaml, |path| {
            let derived = derive_sched_plan(&dump, None, path, "posix", SchedApplyMode::Warn)
                .expect("derive");
            let resolved = ResolvedPlatformFile {
                path: path.to_path_buf(),
                channel: PlatformFileChannel::Provider,
            };
            let text = render_explain(&derived, &resolved, None);
            assert!(text.contains("default (no timing facts)"), "{text}");
            assert!(text.contains("system file: provider("), "{text}");
        });
    }

    /// Backward-compat (45.5/45.6): a model with no `execution.sched` and no
    /// bindings at all (no platform file resolved) — `--explain` must not
    /// panic and must render something graceful (every node falls back to
    /// `Provenance::Default`, matching the `check` path's own "no timing
    /// facts" rows).
    #[test]
    fn model_sourced_explain_graceful_when_sched_less() {
        let model = ros_launch_manifest_model::SystemModel::default();
        let rows = explain_rows_from_model(&model, "posix");
        assert!(
            rows.is_empty(),
            "an empty model (no structure.nodes) has nothing to show: {rows:?}"
        );
        let text = render_explain_from_model(&model, "posix", "system file: (none)\n");
        assert!(text.contains("PROVENANCE"));
        assert!(text.contains("system file: (none)"));
    }

    // ── Phase 41.3: platform-file shipping channels ──

    /// Builds a dump whose only scope is the ROOT launch scope (no parent,
    /// `origin: Some(...)`) — platform-file resolution only ever looks here.
    fn dump_with_root_scope(pkg: Option<&str>, file: &str, path: Option<&Path>) -> LaunchDump {
        let mut origin = serde_json::json!({"file": file});
        if let Some(p) = pkg {
            origin["pkg"] = serde_json::json!(p);
        }
        if let Some(p) = path {
            origin["path"] = serde_json::json!(p.to_string_lossy());
        }
        let json = serde_json::json!({
            "node": [],
            "load_node": [],
            "container": [],
            "lifecycle_node": [],
            "file_data": {},
            "scopes": [
                {"id": 0, "ns": "/", "parent": null, "origin": origin}
            ]
        });
        serde_json::from_value(json).expect("valid LaunchDump")
    }

    #[test]
    fn resolve_platform_file_explicit_bypasses_discovery() {
        let tmp = tempfile::TempDir::new().unwrap();
        let dump = dump_with_root_scope(Some("mypkg"), "bringup.launch.xml", None);

        // Even with an overlay dir present, an explicit path always wins and
        // is returned even though it doesn't exist on disk.
        let overlay_root = tmp.path().join("overlay");
        std::fs::create_dir_all(&overlay_root).unwrap();
        let explicit = tmp.path().join("explicit.system.posix.yaml");

        let resolved = resolve_platform_file(
            &dump,
            Some(&explicit),
            std::slice::from_ref(&overlay_root),
            true,
            "posix",
        )
        .expect("explicit path always resolves");
        assert_eq!(resolved.channel, PlatformFileChannel::Explicit);
        assert_eq!(resolved.path, explicit);
    }

    #[test]
    fn resolve_platform_file_overlay_beats_provider() {
        let tmp = tempfile::TempDir::new().unwrap();
        let root = tmp.path();

        let launch_dir = root.join("install/mypkg/share/mypkg/launch");
        std::fs::create_dir_all(&launch_dir).unwrap();
        let launch_file = launch_dir.join("bringup.launch.xml");
        std::fs::write(&launch_file, "<launch/>").unwrap();
        std::fs::write(
            launch_dir.join("bringup.system.posix.yaml"),
            "target: posix\npriority_assignment: manual\nprovider_marker: true\n",
        )
        .unwrap();

        let overlay_root = root.join("overlay");
        std::fs::create_dir_all(overlay_root.join("mypkg/launch")).unwrap();
        std::fs::write(
            overlay_root.join("mypkg/launch/bringup.system.posix.yaml"),
            "target: posix\npriority_assignment: manual\noverlay_marker: true\n",
        )
        .unwrap();

        let dump = dump_with_root_scope(Some("mypkg"), "bringup.launch.xml", Some(&launch_file));

        let resolved = resolve_platform_file(
            &dump,
            None,
            std::slice::from_ref(&overlay_root),
            true,
            "posix",
        )
        .expect("overlay file present");
        assert_eq!(resolved.channel, PlatformFileChannel::Overlay);
        assert_eq!(
            resolved.path,
            overlay_root.join("mypkg/launch/bringup.system.posix.yaml")
        );
    }

    #[test]
    fn resolve_platform_file_provider_sidecar_only_works() {
        let tmp = tempfile::TempDir::new().unwrap();
        let root = tmp.path();

        let launch_dir = root.join("install/mypkg/share/mypkg/launch");
        std::fs::create_dir_all(&launch_dir).unwrap();
        let launch_file = launch_dir.join("bringup.launch.xml");
        std::fs::write(&launch_file, "<launch/>").unwrap();
        std::fs::write(
            launch_dir.join("bringup.system.posix.yaml"),
            "target: posix\npriority_assignment: manual\n",
        )
        .unwrap();

        let dump = dump_with_root_scope(Some("mypkg"), "bringup.launch.xml", Some(&launch_file));

        // No overlay root at all — provider sidecar is the only channel.
        let resolved = resolve_platform_file(&dump, None, &[], true, "posix")
            .expect("provider sidecar present");
        assert_eq!(resolved.channel, PlatformFileChannel::Provider);
        assert_eq!(resolved.path, launch_dir.join("bringup.system.posix.yaml"));
    }

    /// A platform file that resolves but does not parse is refused naming
    /// its parse error, in every channel. It used to read as absent, so a
    /// contract's E2E topic was refused as `e2e-carrier-unstated` although
    /// the file stated the carrier (nros 139: the file lacked
    /// `priority_assignment:`).
    #[test]
    fn a_platform_file_that_does_not_parse_is_refused_naming_why() {
        let tmp = tempfile::TempDir::new().unwrap();
        let launch_dir = tmp.path().join("install/mypkg/share/mypkg/launch");
        std::fs::create_dir_all(&launch_dir).unwrap();
        let launch_file = launch_dir.join("bringup.launch.xml");
        std::fs::write(&launch_file, "<launch/>").unwrap();
        let sidecar = launch_dir.join("bringup.system.posix.yaml");
        let broken = "target: posix\nrealization:\n  topics:\n    /chatter: { e2e: { carrier: companion } }\n";
        std::fs::write(&sidecar, broken).unwrap();
        let dump = dump_with_root_scope(Some("mypkg"), "bringup.launch.xml", Some(&launch_file));

        for explicit in [Some(sidecar.as_path()), None] {
            let err = platform_file_parses(&dump, explicit, &[], true, "posix")
                .expect_err("a file that does not parse is refused")
                .to_string();
            assert!(err.contains("priority_assignment"), "{err}");
            assert!(err.contains(&sidecar.display().to_string()), "{err}");
        }
        // The provider channel off: nothing resolves, nothing to refuse.
        assert!(platform_file_parses(&dump, None, &[], false, "posix").is_ok());

        std::fs::write(&sidecar, format!("{broken}priority_assignment: manual\n")).unwrap();
        assert!(platform_file_parses(&dump, None, &[], true, "posix").is_ok());
        assert!(platform_realization(&dump, None, &[], true, "posix").is_some());
    }

    #[test]
    fn resolve_platform_file_no_provider_contracts_disables_provider_channel() {
        // W3 review Important #2: `--no-provider-contracts` (provider:
        // false) must gate the platform-file provider channel exactly as it
        // gates contracts — a sidecar that exists on disk is NOT resolved.
        let tmp = tempfile::TempDir::new().unwrap();
        let root = tmp.path();

        let launch_dir = root.join("install/mypkg/share/mypkg/launch");
        std::fs::create_dir_all(&launch_dir).unwrap();
        let launch_file = launch_dir.join("bringup.launch.xml");
        std::fs::write(&launch_file, "<launch/>").unwrap();
        std::fs::write(
            launch_dir.join("bringup.system.posix.yaml"),
            "target: posix\npriority_assignment: manual\n",
        )
        .unwrap();

        let dump = dump_with_root_scope(Some("mypkg"), "bringup.launch.xml", Some(&launch_file));

        // provider: false — the existing sidecar must be ignored.
        assert!(resolve_platform_file(&dump, None, &[], false, "posix").is_none());

        // But the overlay channel is unaffected by the provider gate.
        let overlay_root = root.join("overlay");
        std::fs::create_dir_all(overlay_root.join("mypkg/launch")).unwrap();
        std::fs::write(
            overlay_root.join("mypkg/launch/bringup.system.posix.yaml"),
            "target: posix\npriority_assignment: manual\n",
        )
        .unwrap();
        let resolved = resolve_platform_file(
            &dump,
            None,
            std::slice::from_ref(&overlay_root),
            false,
            "posix",
        )
        .expect("overlay resolves regardless of the provider gate");
        assert_eq!(resolved.channel, PlatformFileChannel::Overlay);
    }

    #[test]
    fn resolve_platform_file_wrong_target_is_ignored() {
        let tmp = tempfile::TempDir::new().unwrap();
        let root = tmp.path();

        let launch_dir = root.join("install/mypkg/share/mypkg/launch");
        std::fs::create_dir_all(&launch_dir).unwrap();
        let launch_file = launch_dir.join("bringup.launch.xml");
        std::fs::write(&launch_file, "<launch/>").unwrap();
        // Only a posix file is shipped — a zephyr request must not match it.
        std::fs::write(
            launch_dir.join("bringup.system.posix.yaml"),
            "target: posix\npriority_assignment: manual\n",
        )
        .unwrap();

        let dump = dump_with_root_scope(Some("mypkg"), "bringup.launch.xml", Some(&launch_file));

        assert!(resolve_platform_file(&dump, None, &[], true, "zephyr").is_none());
    }

    #[test]
    fn resolve_platform_file_none_when_nothing_resolves() {
        let tmp = tempfile::TempDir::new().unwrap();
        let launch_dir = tmp.path().join("install/mypkg/share/mypkg/launch");
        std::fs::create_dir_all(&launch_dir).unwrap();
        let launch_file = launch_dir.join("bringup.launch.xml");
        std::fs::write(&launch_file, "<launch/>").unwrap();
        // No .system.<target>.yaml file anywhere (overlay or provider).

        let dump = dump_with_root_scope(Some("mypkg"), "bringup.launch.xml", Some(&launch_file));
        let overlay_root = tmp.path().join("overlay");

        assert!(
            resolve_platform_file(
                &dump,
                None,
                std::slice::from_ref(&overlay_root),
                true,
                "posix"
            )
            .is_none()
        );
        assert!(resolve_platform_file(&dump, None, &[], true, "posix").is_none());
    }

    #[test]
    fn resolve_platform_file_none_when_root_scope_has_no_origin_path() {
        // Root scope with an origin but no recorded `path` (old record.json,
        // or unresolved origin) — provider lookup can't determine a
        // directory; overlay still works if configured, but here it isn't.
        let dump = dump_with_root_scope(Some("mypkg"), "bringup.launch.xml", None);
        assert!(resolve_platform_file(&dump, None, &[], true, "posix").is_none());
    }
}
