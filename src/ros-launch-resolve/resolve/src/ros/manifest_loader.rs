//! Manifest loading and resolution using the scope table from record.json.
//!
//! For each file scope in the launch tree, resolves a contract YAML file via
//! the overlay/provider channels (see `ContractSources`), parses it, runs
//! static checks, and builds a resolved index with fully-qualified
//! topic/node names.

use super::{
    launch_dump::{LaunchDump, ScopeEntry},
    sched_loader::scheduled_records_from_dump,
};
use ros_launch_manifest_check::{Diagnostic, Severity, run_checks_with_spans};
use ros_launch_manifest_types::{
    ChainRoute, EffectiveTrigger, Manifest, OptBound, ParamBinding, field_table::Context,
    filter_manifest, resolve_args, substitute_manifest,
};
use std::{
    collections::{BTreeMap, BTreeSet, HashMap, HashSet},
    fmt,
    path::{Path, PathBuf},
};
use tracing::{debug, info, warn};

/// Which of the two resolution channels supplied a scope's contract.
///
/// Resolution order (first hit wins): overlay > provider. See
/// `docs/superpowers/specs/2026-07-15-contract-shipping-design.md` §Resolution.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContractChannel {
    /// `<overlay-root>/<pkg>/launch/<stem>.contract.yaml` (`--contracts <dir>`).
    Overlay,
    /// `<launch-file-dir>/<stem>.contract.yaml`, shipped next to the launch
    /// file (on by default; disable with `--no-provider-contracts`).
    Provider,
}

impl fmt::Display for ContractChannel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            ContractChannel::Overlay => "overlay",
            ContractChannel::Provider => "provider",
        })
    }
}

/// Configuration for the two-step contract resolution.
///
/// For every file scope, `load_manifests` tries each configured channel in
/// order (overlay, then provider) and uses the first file that exists on
/// disk.
#[derive(Debug, Clone, Default)]
pub struct ContractSources {
    /// Overlay roots (`--contracts <dir>`, repeatable since
    /// autoware-contract #36), searched in order: the first that has a
    /// contract or platform file for a scope supplies it. Empty disables the
    /// overlay channel.
    pub overlays: Vec<PathBuf>,
    /// Whether the provider-sidecar channel is enabled (on by default;
    /// `--no-provider-contracts` sets this to `false`).
    pub provider: bool,
    /// How extension resolution treats `rlm.lock` (phase 91 E7).
    pub lock: super::rlm_lock::LockMode,
    /// The system runs every composable in a process of its own
    /// (`--container-mode isolated`), so composables in one container share
    /// no process (`independence`'s `process`, phase 102 M2). `false`, the
    /// default, assumes the shared case of `observable` and `stock`.
    pub composable_processes: crate::ros::composable_processes::ComposableProcesses,
    /// The platform file's `supervision: { tick, switch }` (rlm v0.3.22),
    /// resolved for the target being checked: the terms of a supervised
    /// budget's detection delay. `None`: no platform file states them, and a
    /// contract's deprecated root `supervision:` is read instead.
    pub supervision: Option<ros_launch_manifest_types::SupervisionPlatform>,
    /// The platform file's `realization:` (rlm v0.3.34, phase 107 C): which
    /// mechanism detects a fault, how a run-time monitor is tuned and what the
    /// executor does on a deadline miss, for the target being checked. Folded
    /// into each contract before any rule reads them; a contract's own value
    /// is used only where this states none. `None`: no platform file resolves
    /// or it states no `realization:`.
    pub realization: Option<ros_launch_manifest_types::realization::Realization>,
    /// The target being checked and what its platform file measured
    /// (contract-semantics.md 2.3 rule 6: every verdict is per target).
    pub target: TargetFacts,
}

/// The target a check judges the contracts for, and its measured facts.
#[derive(Debug, Clone, Default)]
pub struct TargetFacts {
    /// The target's name (`posix`, a board); `None` when the caller did not
    /// say, read as `posix`.
    pub name: Option<String>,
    /// The platform file's `measured:`; `None` when no platform file
    /// resolves, so every fact-dependent finding is unverified.
    pub measured: Option<ros_launch_manifest_types::measured::Measured>,
    /// The platform file's `discovery: { allowance }` (rlm v0.3.48), ms:
    /// added to the FIRST interval of every subscriber's `max_outage`.
    /// `None`: none stated, and the first interval is judged from creation.
    pub discovery_allowance_ms: Option<f64>,
}

impl TargetFacts {
    pub fn name(&self) -> &str {
        self.name.as_deref().unwrap_or("posix")
    }
}

/// Fold the target's measured timer jitter into each timer path (register
/// K12): the platform file's measurement replaces a contract's own
/// (deprecated) `jitter`, so every reader -- the sampling cost, the model's
/// `timer_jitter_ms`, the run-time `min_rate` tolerance -- reads the
/// target's fact.
fn fold_measured(manifest: &mut Manifest, ns: &str, target: &TargetFacts) {
    if let Some(measured) = &target.measured {
        measured.fold_timers(manifest, ns);
        // Register K19: the target's measured best case is the path's
        // `min_latency` for `jitter-range`.
        measured.fold_paths(manifest, ns);
    }
}

/// Discover the overlay root shared by contracts and platform files (Phase
/// 41.3 design §3.2).
///
/// First existing of, in order (no cross-root merging):
/// 1. `explicit` (the `--contracts <dir>` flag) — when given, the rest are
///    not consulted. It MUST exist: naming a directory that is not there is
///    a user error, and the previous behaviour of accepting it silently
///    meant a typo produced "0 overlay, 1 provider" and exit 0, so a CI gate
///    reported success having validated against the vendor's provider
///    contract rather than the overlay it was told to use. `--sched`
///    already errors on a missing explicit path; this matches it.
/// 2. `$PLAY_LAUNCH_CONTRACTS` — skipped when it does not name a directory.
///    Deliberately lenient, unlike `--contracts`: it is often exported
///    globally in a shell profile, so a machine without that directory must
///    not fail every invocation. The flag is per-command and unambiguous;
///    the variable is ambient.
/// 3. `$XDG_CONFIG_HOME/play_launch/contracts` (default
///    `~/.config/play_launch/contracts`, when `XDG_CONFIG_HOME` is unset)
/// 4. `/etc/play_launch/contracts`
///
/// Candidates 3-4 are ambient discovery: they are skipped when absent, which
/// is the point of them. Returns `Ok(None)` when nothing resolves — both the
/// contract and platform-file overlay channels are then disabled.
pub fn discover_overlay_root(explicit: Option<&Path>) -> eyre::Result<Option<PathBuf>> {
    if let Some(p) = explicit {
        if !p.is_dir() {
            return Err(eyre::eyre!(
                "--contracts {} is not a directory.\n\
                 \n\
                 The overlay root must exist. Create it, or drop --contracts to \
                 use the provider contracts shipped next to the launch file.",
                p.display()
            ));
        }
        debug!("overlay root: explicit --contracts {}", p.display());
        return Ok(Some(p.to_path_buf()));
    }

    if let Ok(v) = std::env::var("PLAY_LAUNCH_CONTRACTS") {
        let p = PathBuf::from(v);
        if p.is_dir() {
            debug!("overlay root: $PLAY_LAUNCH_CONTRACTS {}", p.display());
            return Ok(Some(p));
        }
    }

    // Per the XDG Base Directory spec, an empty $XDG_CONFIG_HOME must be
    // treated as unset (fall back to ~/.config).
    let xdg_base = std::env::var("XDG_CONFIG_HOME")
        .ok()
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .or_else(|| {
            std::env::var("HOME")
                .ok()
                .map(|h| PathBuf::from(h).join(".config"))
        });
    if let Some(base) = xdg_base {
        let p = base.join("play_launch").join("contracts");
        if p.is_dir() {
            debug!("overlay root: XDG_CONFIG_HOME {}", p.display());
            return Ok(Some(p));
        }
    }

    let etc = PathBuf::from("/etc/play_launch/contracts");
    if etc.is_dir() {
        debug!("overlay root: /etc {}", etc.display());
        return Ok(Some(etc));
    }

    debug!("overlay root: none of the standard locations exist (no overlay)");
    Ok(None)
}

/// The overlay roots for `--contracts` given `explicit` times (repeatable,
/// autoware-contract #36): each must be a directory, and they are kept in
/// the order given, the first that has a file for a scope supplying it. With
/// none given, the one root [`discover_overlay_root`] finds, if any.
pub fn discover_overlay_roots(explicit: &[PathBuf]) -> eyre::Result<Vec<PathBuf>> {
    if explicit.is_empty() {
        return Ok(discover_overlay_root(None)?.into_iter().collect());
    }
    let mut out: Vec<PathBuf> = Vec::new();
    for p in explicit {
        if let Some(root) = discover_overlay_root(Some(p))?
            && !out.contains(&root)
        {
            out.push(root);
        }
    }
    Ok(out)
}

/// A loaded and resolved manifest bound to a specific scope.
#[derive(Debug, Clone)]
#[allow(dead_code)] // Fields used by 31.5 runtime monitors and 31.6 audit
pub struct ResolvedManifest {
    /// Scope ID this manifest is bound to.
    pub scope_id: usize,
    /// Package name (from scope origin).
    pub pkg: Option<String>,
    /// Launch file name (from scope origin).
    pub file: String,
    /// Namespace prefix applied to relative names.
    pub ns: String,
    /// Which resolution channel supplied this scope's contract file.
    pub channel: ContractChannel,
    /// The actual contract file resolved for this scope (whichever channel
    /// supplied it).
    pub contract_path: PathBuf,
    /// The raw parsed manifest.
    pub manifest: Manifest,
    /// Original YAML source text (for codespan-reporting).
    pub source: String,
    /// Static check diagnostics.
    pub diagnostics: Vec<Diagnostic>,
}

/// Resolved topic entry with fully-qualified names.
///
/// A topic may be declared in multiple scopes across the manifest tree
/// (e.g., the publisher's manifest declares it with full contract, and
/// each subscriber's manifest declares the type for standalone checking).
/// The checker merges declarations: contract fields (`type`, `rate_hz`,
/// `qos`) must agree, while endpoint lists are combined.
#[derive(Debug, Clone)]
#[allow(dead_code)] // Fields used by 31.5 runtime monitors and 31.6 audit
pub struct ResolvedTopic {
    /// Fully-qualified topic name (with namespace prefix).
    pub fqn: String,
    /// Wiring inferred from launch REMAPS rather than declared in a contract
    /// (phase 76). An inferred topic's counterpart side may simply be a
    /// remap whose direction could not be read, so its absence is not a
    /// finding — `dangling-entity` skips these.
    pub derived_from_remaps: bool,
    /// Message type (must agree across all declaring scopes).
    pub msg_type: String,
    /// QoS declaration (must agree across all declaring scopes if declared).
    pub qos: Option<ros_launch_manifest_types::QosDecl>,
    /// Publisher endpoint FQNs (merged from all declaring scopes).
    pub publishers: Vec<String>,
    /// Subscriber endpoint FQNs (merged from all declaring scopes).
    pub subscribers: Vec<String>,
    /// Expected rate (Hz, must agree across all declaring scopes if declared).
    pub rate_hz: Option<f64>,
    /// Rate DERIVED by propagating from the timers that drive this topic —
    /// kept beside `rate_hz` rather than overwriting it, so a consumer can
    /// always tell an author's claim from the graph's consequence. `None`
    /// when the rate is not derivable (`once`, `spontaneous`, an external
    /// publisher, a cycle) — never zero, which would be a claim.
    pub derived_rate_hz: Option<f64>,
    /// `lossless: true` (rlm v0.3.48): no sample of this topic may be lost.
    pub lossless: bool,
    /// `e2e: { data_id }` (rlm v0.3.63), with the carrier the target's
    /// platform file states; must agree across declaring scopes.
    pub e2e: Option<ros_launch_manifest_types::E2eDecl>,
    /// `depends_on` (rlm v0.3.48), resolved to an FQN in the declaring
    /// scope: this topic's samples are usable only after the latest sample
    /// of that one.
    pub depends_on: Option<String>,
    /// All scope IDs that declared this topic.
    pub scope_ids: Vec<usize>,
    /// An external consumer's silence behaviour (rlm v0.3.13): it is in its
    /// safe state after this long without a message.
    pub on_silence_after_ms: Option<f64>,
}

/// Resolved service entry with fully-qualified names.
#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct ResolvedService {
    /// Fully-qualified service name (with namespace prefix).
    pub fqn: String,
    /// Service type (must agree across all declaring scopes).
    pub srv_type: String,
    /// Server endpoint FQNs (merged).
    pub servers: Vec<String>,
    /// Client endpoint FQNs (merged).
    pub clients: Vec<String>,
    /// All scope IDs that declared this service.
    pub scope_ids: Vec<usize>,
    /// Actions only (rlm v0.1.69): the declaring scope's `call:`, per client
    /// endpoint FQN it lists. A client whose scope stated none has no entry.
    pub client_calls: BTreeMap<String, ros_launch_manifest_types::CallMode>,
}

/// Resolved node path entry.
#[derive(Debug, Clone)]
#[allow(dead_code)] // Fields used by 31.5 runtime monitors
pub struct ResolvedNodePath {
    /// Fully-qualified node name.
    pub node_fqn: String,
    /// Path name.
    pub path_name: String,
    /// The path declaration.
    pub path: ros_launch_manifest_types::PathDecl,
    /// Scope ID.
    pub scope_id: usize,
}

/// Resolved scope-level path with topic names as input/output.
///
/// Scope paths declare an end-to-end timing budget across the scope's
/// subtree. Input and output are topic names (relative or absolute);
/// the checker resolves them using the scope's namespace.
#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct ResolvedScopePath {
    /// Scope ID this path belongs to.
    pub scope_id: usize,
    /// Path name (local to the scope).
    pub path_name: String,
    /// Resolved input topic FQNs (entry points).
    pub input_topics: Vec<String>,
    /// Resolved output topic FQNs (exit points).
    pub output_topics: Vec<String>,
    /// The original path declaration (latency, drops, sync, etc.).
    pub path: ros_launch_manifest_types::PathDecl,
}

/// A mode with its references resolved (phase 75).
#[derive(Debug, Clone)]
pub struct ResolvedMode {
    pub scope_id: usize,
    pub name: String,
    pub decl: ros_launch_manifest_types::ModeDecl,
    /// `decl.commands` with each topic qualified by the scope namespace
    /// (rlm v0.3.13): topic FQN to its predicates.
    pub commands: BTreeMap<String, Vec<ros_launch_manifest_types::ValuePredicate>>,
}

/// One `independence:` entry with its names qualified (rlm v0.3.13).
#[derive(Debug, Clone)]
pub struct ResolvedIndependence {
    pub scope_id: usize,
    /// Position in the scope's `independence:` list, for the diagnostic path.
    pub index: usize,
    /// Node FQNs or function names (a function stays a bare name, resolved
    /// against the scope's functions by the rule).
    pub of: Vec<String>,
    pub not_sharing: Vec<ros_launch_manifest_types::SharedFact>,
}

/// A named guard group (phase 75), members qualified by the scope namespace.
#[derive(Debug, Clone)]
pub struct ResolvedFunction {
    pub scope_id: usize,
    pub name: String,
    pub group: ros_launch_manifest_types::MonitorGroup,
    /// The predicate that loses the function by value (`of:` + `when:`,
    /// rlm v0.1.46). `None` for a function lost only by silence.
    pub when: Option<ros_launch_manifest_types::ValuePredicate>,
    /// A redundant group's count (rlm v0.3.13); `None` is 1.
    pub m: Option<u32>,
}

/// A hazard with its guard topics resolved to FQNs (phase 71).
#[derive(Debug, Clone)]
pub struct ResolvedHazard {
    pub scope_id: usize,
    pub name: String,
    /// Guard groups with members qualified by the scope namespace.
    pub guards: Vec<ros_launch_manifest_types::MonitorGroup>,
    pub decl: ros_launch_manifest_types::HazardDecl,
}

/// A node's criticality, derived from the hazards that reach it (phase 72).
#[derive(Debug, Clone, PartialEq)]
pub struct DerivedCriticality {
    /// The integrity level, verbatim from the hazard.
    pub level: String,
    /// Position in the scale (0 = the no-requirement entry).
    pub rank: usize,
    /// Number of entries in the scale.
    pub scale_len: usize,
    /// The hazard that set it, and how the node relates to it.
    pub hazard: String,
    pub role: &'static str,
    /// The criticality the level derives, by the scale's map: a profile's
    /// as stated (phase 91 E6), else the grammar's split into thirds.
    pub criticality: Option<ros_launch_manifest_sched::Criticality>,
}

impl DerivedCriticality {
    /// The mapper's bucket for this level: the scale's map, applied when
    /// the derivation ran (`extensions::integrity_scale`). On the default
    /// five-level scale: QM none, A Low, B Medium, C and D High.
    pub fn bucket(&self) -> Option<ros_launch_manifest_sched::Criticality> {
        self.criticality
    }
}

/// Where a degradation level stands in a hazard's reaction (phase 83).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LevelRole {
    /// A degradation level, checked in its own right
    /// (`degradation-level-time`).
    #[default]
    Level,
    /// A level with a `dwell`, transitional: charged to every level
    /// below it.
    Dwell,
    /// A level this hazard's fault removes (F1): neither checked nor charged.
    Skipped,
    /// The minimal risk condition (the fallback sequence's last level),
    /// measured by `fault-reaction-time`.
    Mrc,
    /// A supervised budget on the level above overruns (phase 93): the time
    /// before it + the budget + the detection delay + the supervision's
    /// reaction and settle, against the interval (`supervised-fit`).
    Overrun,
}

/// One (hazard, rung) row of the fault-reaction arithmetic, kept so
/// `check --explain` can print the terms the verdicts were computed from
/// (phase 83). Every number is the checker's own.
#[derive(Debug, Clone, Default)]
pub struct LevelBudget {
    pub hazard: String,
    pub rung: String,
    pub role: LevelRole,
    pub fdti_ms: Option<f64>,
    /// The windowed rungs passed on the way, route + window each, summed.
    pub windows_ms: f64,
    pub route_ms: Option<f64>,
    /// A windowed rung's own window.
    pub window_ms: Option<f64>,
    pub settle_ms: Option<f64>,
    /// `derived` | `literal` | `none`.
    pub settle_how: &'static str,
    /// The written response delay inside `settle_ms` (phase 10 B2).
    pub settle_response_ms: Option<f64>,
    /// The node path whose `safe_state` the settle is, `(node FQN, path)`,
    /// and the extension that derived it (phase 91 E10): the model carries
    /// a derived settle as a number on that path.
    pub settle_at: Option<(String, String)>,
    pub settle_derivation: Option<Box<ros_launch_manifest_types::Derivation>>,
    /// The stated budgets the row's numbers contain (phase 10 B7): each a
    /// contract key, so `--explain` can say where each comes from.
    pub terms: Vec<TermKey>,
    pub total_ms: Option<f64>,
    pub ftti_ms: Option<f64>,
    pub note: String,
    /// How ROUTE divides into the guard edge's link and the path hops, when
    /// a link is charged (phase 85 I1). Empty when none is.
    pub route_note: String,
    /// The node whose detection starts ROUTE (the walk's first hop), and the
    /// topics it ends on (the rung's reaction scope path's outputs), so the
    /// model can say what a runtime route monitor stamps (phase 85 D4).
    pub route_from: Option<String>,
    /// Every node on ROUTE, in order.
    pub route_nodes: Vec<String>,
    pub route_output: Vec<String>,
    /// The hazard's scope, so the model files the row under the right
    /// hazard when two contracts name one alike.
    pub scope_id: usize,
    /// The level's own deadline, `modes.<m>.within` (rlm v0.3.18), judged
    /// against `total_ms` beside `ftti_ms` (`level-within`).
    pub within_ms: Option<f64>,
}

/// A stated budget in a contract (phase 10 B7): the scope whose manifest
/// states it, and its dotted contract path (`nodes.h.paths.p.max_latency`).
pub type TermKey = (usize, String);

/// A detector interval, why, and the stated budgets inside it (phase 10 B7).
type Detection = (f64, String, Vec<TermKey>);

/// The key `rel` (`paths.p.max_latency`, `sub.e.max_age`) of the contract
/// node whose launch FQN is `fqn`, when a contract declares it.
fn node_term(index: &ManifestIndex, fqn: &str, rel: &str) -> Option<TermKey> {
    super::value_rules::contract_node(index, fqn)
        .map(|(scope, name, _)| (scope, format!("nodes.{name}.{rel}")))
}

/// The stated budgets a reaction walk charges (phase 10 B7), in the order
/// charged and with the value each is charged (phase 93): the guard edge's
/// `max_transport` unless a window's deadline starts the route, each hop's
/// timer `jitter` when it was a sampling hop and its `max_latency`, and the
/// settle's written duration (a literal settle) and response.
pub(crate) fn walk_terms(
    index: &ManifestIndex,
    w: &ReactionWalk,
    after_deadline: bool,
) -> Vec<(TermKey, f64)> {
    let mut out: Vec<(TermKey, f64)> = Vec::new();
    if let Some(l) = w.link.as_ref().filter(|_| !after_deadline) {
        let key = split_endpoint_ref_for_check(&l.sub_ref)
            .and_then(|(n, ep)| node_term(index, &n, &format!("sub.{ep}.max_transport")));
        out.extend(key.map(|k| (k, l.ms)));
    }
    // Phase 95: the request leg of each call on the route (twice on a
    // blocking call's branch that continues at the client: there and back).
    for c in w
        .calls
        .iter()
        .filter(|c| c.on_route && c.transport_ms > 0.0)
    {
        let key = match c.transport_from {
            "cli" => node_term(index, &c.node, &format!("cli.{}.max_transport", c.ep)),
            _ => None,
        };
        let legs = if c.continues { 2.0 } else { 1.0 };
        out.extend(key.map(|k| (k, c.transport_ms * legs)));
    }
    for hop in &w.hops {
        if let Some(j) = hop.jitter_ms {
            out.extend(
                node_term(
                    index,
                    &hop.node,
                    &format!("paths.{}.trigger.timer.jitter", hop.path),
                )
                .map(|k| (k, j)),
            );
        }
        let declared = index
            .node_paths
            .iter()
            .find(|p| p.node_fqn == hop.node && p.path_name == hop.path)
            .and_then(|p| p.path.max_latency.ms());
        if let Some(ms) = declared {
            out.extend(
                node_term(index, &hop.node, &format!("paths.{}.max_latency", hop.path))
                    .map(|k| (k, ms)),
            );
        }
    }
    if let Some(at) = &w.settle {
        // Phase 90 G6: the map form keys its duration `settle.duration`;
        // the response is the settle's, charged beside a written duration
        // as beside a profile.
        let base = format!("paths.{}.safe_state.settle", at.path);
        if at.ss.settle_ext.is_empty()
            && let Some(ms) = at.ss.settle.ms()
        {
            let key = if at.ss.settle_map {
                format!("{base}.duration")
            } else {
                base.clone()
            };
            out.extend(node_term(index, &at.node, &key).map(|k| (k, ms)));
        }
        if let Some(ms) = at.ss.settle_response.ms() {
            out.extend(node_term(index, &at.node, &format!("{base}.response")).map(|k| (k, ms)));
        }
    }
    out
}

/// The keys of [`walk_terms`], in order.
fn walk_keys(index: &ManifestIndex, w: &ReactionWalk, after_deadline: bool) -> Vec<TermKey> {
    walk_terms(index, w, after_deadline)
        .into_iter()
        .map(|(k, _)| k)
        .collect()
}

/// The complete resolved manifest index for the launch tree.
#[derive(Debug, Default, Clone)]
pub struct ManifestIndex {
    /// Copied from [`ContractSources::composable_processes`].
    pub composable_processes: crate::ros::composable_processes::ComposableProcesses,
    /// Copied from [`ContractSources::supervision`].
    pub platform_supervision: Option<ros_launch_manifest_types::SupervisionPlatform>,
    /// Every node's resolved launch parameter values, keyed by node FQN
    /// (phase 83): what `dwell-param` and a braking-profile settle read.
    pub launch_params: HashMap<String, BTreeMap<String, super::value_rules::LaunchParam>>,
    /// The launch tree's scopes by id, and its launch configurations at the
    /// end of the run (phase 94): what a `$(var)` in a contract reads, kept
    /// for the readers that run after loading (extension keys).
    pub launch_scopes: BTreeMap<usize, ScopeEntry>,
    pub launch_variables: HashMap<String, String>,
    /// The launch configuration log (phase 94 W2), and each member's
    /// position in it by FQN. Empty from the Python dumper.
    pub launch_config_log: Vec<super::launch_dump::ConfigEvent>,
    pub launch_config_seq: HashMap<String, usize>,
    /// The fault-reaction arithmetic per (hazard, rung), for `--explain`
    /// (phase 83).
    pub budgets: Vec<LevelBudget>,
    /// R per service client, keyed `<node FQN>/<endpoint>`: the route the
    /// walk charged the reaction its `on_timeout` falls to, the largest over
    /// the hazards whose walk crosses it (play_launch #187). It reaches the
    /// model as `OnTimeoutContract::route_ms`; a client no walk reached has
    /// no entry, which is unknown, never 0.
    pub call_reaction_routes: BTreeMap<String, f64>,
    /// `(scope, event chain)` with no route in the merged graph
    /// (`chain-unrouted`, autoware-contract #46): nothing judged its
    /// `max_latency`, which the bounds table says.
    pub unrouted_chains: BTreeSet<(usize, String)>,
    /// The extensions each scope's contract uses (phase 91 E4), by scope.
    pub extensions: BTreeMap<usize, Vec<super::extensions::LoadedExt>>,
    /// The profile each scope's contract uses, if any (phase 91 E6).
    pub profiles: BTreeMap<usize, super::extensions::LoadedProfile>,
    /// How extension resolution treats `rlm.lock` (phase 91 E7), copied
    /// from [`ContractSources::lock`].
    pub lock_mode: super::rlm_lock::LockMode,
    /// Every stated budget with its source and what checks it, for
    /// `--explain` and `declared-not-charged` (phase 10 B7, B8).
    pub stated: Vec<super::budget_book::StatedBudget>,
    /// Every timer's feasible period range (phase 93 S5), for `--explain`
    /// and `period-range`.
    pub period_ranges: Vec<super::period_range::PeriodRange>,
    /// A composable node's container, by node FQN (phase 93 S5): the nodes
    /// one executor runs. A node absent here is its own executor.
    pub executor_of: BTreeMap<String, String>,
    /// The `max_transport` declarations some reaction route charged on its
    /// guard edge (phase 85 I1): a subscriber endpoint FQN for a sub-level
    /// declaration, a topic FQN for a topic-level one. What
    /// `declared-not-charged` leaves out.
    pub charged_transport: BTreeSet<String>,
    /// Hazards, one entry per declaration (phase 71).
    pub hazards: Vec<ResolvedHazard>,
    /// Named guard groups (phase 75).
    pub functions: Vec<ResolvedFunction>,
    /// Operational modes (phase 75).
    pub modes: Vec<ResolvedMode>,
    /// Independence requirements (rlm v0.3.13).
    pub independence: Vec<ResolvedIndependence>,
    /// Node FQN → criticality derived from hazards (phase 72). Absent means
    /// no hazard reaches the node, and its declared label — if any — stands.
    pub derived_criticality: BTreeMap<String, DerivedCriticality>,
    /// Manifests by scope ID.
    pub manifests: HashMap<usize, ResolvedManifest>,
    /// All resolved topics (FQN → topic info, merged across scopes).
    pub topics: BTreeMap<String, ResolvedTopic>,
    /// All resolved services (FQN → service info, merged across scopes).
    pub services: BTreeMap<String, ResolvedService>,
    /// R1-P2 — all resolved actions (FQN → info, merged across scopes;
    /// same shape as services: type must agree, endpoint lists union).
    /// Previously the loader silently dropped `actions:` — the model's
    /// `structure.actions` was always empty.
    pub actions: BTreeMap<String, ResolvedService>,
    /// Nodes that appear ONLY in the remap-derived graph (phase 76): FQN to
    /// the launch scope the node was declared in. No manifest names them, so
    /// they carry structure and nothing else -- no paths, no costs, no
    /// concurrency.
    ///
    /// They are vertices all the same. `build_global_graph` used to take its
    /// vertex set from the manifests only, so on a tree with no contracts it
    /// built 114 edges between ZERO nodes and every graph rule -- including
    /// `causal-dag-global`, which needs no requirement to have an opinion --
    /// iterated an empty set and reported clean.
    pub derived_nodes: BTreeMap<String, usize>,
    /// All resolved node paths.
    pub node_paths: Vec<ResolvedNodePath>,
    /// Resolved scope-level paths (input/output as resolved topic FQNs).
    pub scope_paths: Vec<ResolvedScopePath>,
    /// Parent scope ID for each scope (from launch tree). None for root.
    pub scope_parents: HashMap<usize, Option<usize>>,
    /// Externally-provided topics, keyed by FQN. Built from every
    /// manifest's `external_topics:` block plus per-topic `external:`
    /// flags. Each entry records which side of the topic is provided
    /// by an external system. `dangling-entity` skips that side.
    pub externals: BTreeMap<String, ros_launch_manifest_types::ExternalSide>,
    /// Externally-provided SERVICES and ACTIONS, keyed by FQN. Built from
    /// per-service and per-action `external:` marks. Each entry records which
    /// side is provided by an external system, and `dangling-entity` skips
    /// that side.
    ///
    /// Separate from `externals` rather than folded into it: the two carry
    /// different vocabularies (`pub`/`sub` against `server`/`client`), and a
    /// service and a topic can legitimately share an FQN, so one map keyed by
    /// name would make them collide.
    pub endpoint_externals: BTreeMap<String, ros_launch_manifest_types::ExternalEndpointSide>,
    /// The target's `measured:` facts (register K11-K13), copied from
    /// [`ContractSources::target`] so the model can carry a link's
    /// measured transport for the run-time `sub.min_rate` tolerance.
    pub measured: Option<ros_launch_manifest_types::measured::Measured>,
    /// The target whose platform file's `measured:` was folded in, `None`
    /// when no platform file resolved. Written into the model's
    /// `meta.target` (register K20).
    pub measured_target: Option<String>,
    /// The target's discovery allowance (rlm v0.3.48), copied from
    /// [`ContractSources::target`] into the model's `meta`.
    pub discovery_allowance_ms: Option<f64>,
    /// Cross-scope consistency diagnostics (collected after merge).
    pub merge_diagnostics: Vec<Diagnostic>,
    /// Diagnostics from LOADING a contract, before any rule runs: a file
    /// that could not be parsed, or whose args could not be resolved.
    ///
    /// Kept apart from [`Self::merge_diagnostics`] because these are not
    /// cross-scope findings and because the file they name is ABSENT from
    /// [`Self::manifests`] — every per-manifest tally would otherwise count
    /// it as clean. Until phase 69 a parse failure was a bare `warn!` that
    /// dropped the file and left the exit code at 0, so one stray key
    /// silently stopped every contract in that file from being checked.
    pub load_diagnostics: Vec<Diagnostic>,
    /// Warnings and infos an `acknowledged:` entry matched (phase 85 D8),
    /// moved here out of `diagnostics` / `merge_diagnostics` by
    /// [`super::acknowledge::apply`]. Empty until `check` or the model path calls it.
    pub acknowledged: Vec<super::acknowledge::Acknowledged>,
    /// Total errors across all manifests.
    pub total_errors: usize,
    /// Total warnings across all manifests.
    pub total_warnings: usize,
    /// Bare node identity -> launch-dump-verified FQN, keyed by
    /// `(scope_id, bare_node_name)`.
    ///
    /// Contracts only ever declare a node by its bare name
    /// (`nodes.<name>`) — they carry no `namespace=` attribute, since
    /// that's a launch-file-only concept. Naively qualifying a contract
    /// node as `scope.ns + bare_name` silently diverges from the node's
    /// *real* fully-qualified name whenever the launch file gives the node
    /// its own `namespace=` attribute that overrides the declaring scope's
    /// namespace (see `sched_loader::fqn_for`'s precedence rule: own
    /// namespace wins over scope). That divergence used to mean a chain's
    /// derived priorities (and any other contract-identity-keyed fact)
    /// would silently attach to a name no real process ever answers to.
    ///
    /// Built once per [`load_manifests`] call from the real launch dump's
    /// [`super::sched_loader::ScheduledRecord`]s (the same identity the
    /// apply layer keys on) and consulted by [`resolve_node_fqn`] /
    /// [`resolve_endpoint_ref`] — the single reconciliation point every
    /// consumer (`resolve_node_paths`/`resolve_topics`/`resolve_services`
    /// here, `manifest_graph::build_global_graph`, `causal_graph::build_export`)
    /// goes through, so they can never disagree about a node's identity.
    /// Falls back to naive `scope.ns + bare_name` qualification when the
    /// dump has no matching record (no launch dump available, or the
    /// contract names a node the dump doesn't contain).
    pub node_identity: HashMap<(usize, String), String>,
    /// The platform file's `realization:` entries some contract used (rlm
    /// v0.3.34, phase 107 C), so the entries nothing used are reported once
    /// every contract is loaded.
    pub realization_matched: BTreeSet<String>,
    /// Each non-public topic, service and action's bounding scope and
    /// closure over the merged tree (rlm K55), from
    /// [`super::visibility::judge`]: what the model's `visibility` and
    /// `closed` are written from.
    pub visibility: super::visibility::VisibilityFacts,
}

/// Walk from `scope_id` up through `parent` links until a file scope
/// (`origin: Some(...)`) is found (inclusive — if `scope_id` itself is
/// already a file scope, it's returned unchanged). Returns `None` if the
/// chain runs out (root reached with no file scope, or a dangling/unknown
/// scope id) — the caller then indexes the record only under its own
/// immediate scope id.
///
/// This is the walk Fix B (W6 report §4c) needs: a node stamped with a
/// bare `<group>`'s scope id must reconcile under the *file* scope's id
/// too, since contract resolution (`resolve_node_paths` -> `resolve_node_fqn`)
/// only ever queries `node_identity` keyed by the manifest's own file scope
/// id, never by an intervening group's id.
fn nearest_file_scope_id(
    scopes_by_id: &HashMap<usize, &ScopeEntry>,
    scope_id: usize,
) -> Option<usize> {
    let mut current = scope_id;
    loop {
        let scope = scopes_by_id.get(&current)?;
        if scope.is_file_scope() {
            return Some(current);
        }
        current = scope.parent?;
    }
}

/// Set by a caller that renders [`ManifestIndex::load_diagnostics`] and
/// `merge_diagnostics` itself (`check`, phase 85 I5): the loader then logs
/// them at DEBUG instead of WARN, so a parse failure is printed once.
static DIAGNOSTICS_RENDERED: std::sync::atomic::AtomicBool =
    std::sync::atomic::AtomicBool::new(false);

/// See [`DIAGNOSTICS_RENDERED`].
pub fn set_diagnostics_rendered(on: bool) {
    DIAGNOSTICS_RENDERED.store(on, std::sync::atomic::Ordering::Relaxed);
}

/// Load manifests for all file scopes in the launch tree.
///
/// For each scope with a known `(pkg, file)` origin, resolves the contract
/// file via the two-step channel order (overlay > provider, see
/// `ContractSources`) and loads the first one found. Scopes without a
/// matching contract file in any enabled channel are silently skipped.
pub fn load_manifests(
    launch_dump: &LaunchDump,
    sources: &ContractSources,
) -> eyre::Result<ManifestIndex> {
    let mut index = ManifestIndex {
        lock_mode: sources.lock,
        composable_processes: sources.composable_processes.clone(),
        platform_supervision: sources.supervision.clone(),
        measured: sources.target.measured.clone(),
        measured_target: sources
            .target
            .measured
            .as_ref()
            .map(|_| sources.target.name().to_string()),
        discovery_allowance_ms: sources.target.discovery_allowance_ms,
        ..ManifestIndex::default()
    };
    let mut loaded = 0usize;
    let mut skipped = 0usize;
    let mut overlay_loaded = 0usize;
    let mut provider_loaded = 0usize;

    index.launch_params = super::value_rules::launch_param_values(launch_dump);
    index.launch_scopes = launch_dump
        .scopes
        .iter()
        .map(|s| (s.id, s.clone()))
        .collect();
    index.launch_variables = launch_dump.variables.clone();
    index.launch_config_log = launch_dump.config_log.clone();
    index.launch_config_seq = super::value_rules::launch_config_seqs(launch_dump);
    index.executor_of = super::sched_loader::composable_containers(launch_dump);

    // Snapshot scope tree (parent links) for cross-scope checks.
    // Includes all scopes (file and group), not just those with manifests.
    for scope in &launch_dump.scopes {
        index.scope_parents.insert(scope.id, scope.parent);
    }

    // Map every scope id to its `ScopeEntry` (for `is_file_scope()`/`parent`
    // walks below) — group-nesting reconciliation needs to know which
    // ancestor scope ids are file scopes, not just their parent links.
    let scopes_by_id: HashMap<usize, &ScopeEntry> =
        launch_dump.scopes.iter().map(|s| (s.id, s)).collect();

    // Build the contract-identity -> launch-dump-FQN reconciliation map
    // (see `ManifestIndex::node_identity` doc) before any node/topic/
    // service/path resolution below, so every resolution in this function
    // (and every downstream consumer that reads `index.node_identity`)
    // agrees on the same node identity.
    //
    // A record's own `scope_id` is its *immediate* enclosing scope, which
    // may be a bare (non-`<include>`) `<group>` — the parser stamps those
    // with their own distinct scope id, one level deeper than the file
    // scope contract resolution (`resolve_node_fqn`) actually looks up
    // under. Index the record under BOTH its immediate scope id (for any
    // consumer that happens to have that id in hand) AND its nearest
    // ancestor FILE scope id (what `resolve_node_paths`/`resolve_node_fqn`
    // actually query) — see W6 report §4c / Fix B.
    for record in scheduled_records_from_dump(launch_dump) {
        let Some(scope_id) = record.scope_id else {
            continue;
        };
        let mut keys = vec![scope_id];
        if let Some(file_scope_id) = nearest_file_scope_id(&scopes_by_id, scope_id)
            && file_scope_id != scope_id
        {
            keys.push(file_scope_id);
        }
        for key_scope_id in keys {
            if let Some(prev) = index
                .node_identity
                .insert((key_scope_id, record.bare_name.clone()), record.fqn.clone())
                && prev != record.fqn
            {
                warn!(
                    "ambiguous node identity: two schedulable records named `{}` in scope {} \
                     ({prev} vs {}); contract facts for this name may be misattributed",
                    record.bare_name, key_scope_id, record.fqn
                );
            }
        }
    }

    // Phase 94: how many scopes each contract file is bound to, so a
    // diagnostic about a value read in one instance names the instance.
    let mut instances: HashMap<PathBuf, usize> = HashMap::new();
    for scope in launch_dump.scopes.iter().filter(|s| s.is_file_scope()) {
        if let Some((path, _)) = resolve_contract_path(scope, sources) {
            *instances.entry(path).or_default() += 1;
        }
    }

    for scope in &launch_dump.scopes {
        if !scope.is_file_scope() {
            continue;
        }

        let Some((path, channel)) = resolve_contract_path(scope, sources) else {
            debug!(
                "No manifest for scope {} ({}/{}): no channel matched",
                scope.id,
                scope.pkg().unwrap_or("?"),
                scope.file().unwrap_or("?"),
            );
            skipped += 1;
            continue;
        };

        debug!(
            "Loading manifest for scope {} ({}/{}) via {channel}: {}",
            scope.id,
            scope.pkg().unwrap_or("?"),
            scope.file().unwrap_or("?"),
            path.display()
        );

        // Phase 94: values read from the launch tree are evaluated for THIS
        // scope instance before any rule reads the contract.
        let contract_file = path
            .file_name()
            .map(|f| f.to_string_lossy().into_owned())
            .unwrap_or_default();
        let parsed = std::fs::read_to_string(&path)
            .map_err(ros_launch_manifest_types::parse::ParseError::from)
            .and_then(|source| {
                super::contract_values::parse_scope_instance(
                    &source,
                    &contract_file,
                    scope,
                    instances.get(&path).copied().unwrap_or(1),
                    &index,
                    launch_dump,
                )
            });
        let parsed = match parsed {
            Ok((p, _, value_diags)) => {
                index.merge_diagnostics.extend(value_diags);
                p
            }
            Err(e) => {
                // Phase 83: name the line too, when the error names a key the
                // span index can find -- a closed grammar refuses a file for
                // one key, and the key is what the author has to look for.
                let line = match &e {
                    ros_launch_manifest_types::parse::ParseError::Field { path: key, .. } => {
                        std::fs::read_to_string(&path)
                            .ok()
                            .and_then(|src| contract_line(&src, key))
                    }
                    _ => None,
                };
                // Phase 85 I3: a key this grammar does not know may be a key
                // a newer grammar does. Name the checker, so an old binary
                // does not read as the author's typo.
                let checker_line = match &e {
                    ros_launch_manifest_types::parse::ParseError::Field { .. } => format!(
                        "\n  this checker: {}; the contract's grammar may be newer than \
                         this binary",
                        crate::producer::checker()
                    ),
                    _ => String::new(),
                };
                index.load_diagnostics.push(Diagnostic {
                    rule_id: "manifest-parse".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "could not parse contract {}{}: {e}. Every contract in this \
                         file is now UNCHECKED — the file is dropped, not partially read\
                         {checker_line}",
                        path.display(),
                        line.map_or(String::new(), |l| format!(":{l}"))
                    ),
                    path: path.display().to_string(),
                    span: None,
                });
                continue;
            }
        };

        let source = parsed.source;

        // Resolve args: merge scope args over manifest defaults, then substitute $(var ...)
        //
        // A failure here drops the contract, as a parse error does, so it is
        // reported the same way: an error naming the file and line (issue
        // #0083 -- a QoS enum's `$(var <arg>)` that evaluates outside the
        // ROS 2 set used to be a `warn!` and a silently unchecked file).
        let args_refused = |index: &mut ManifestIndex,
                            what: &str,
                            e: &dyn std::fmt::Display,
                            key: Option<&str>| {
            let line = key.and_then(|k| contract_line(&source, k));
            index.load_diagnostics.push(Diagnostic {
                rule_id: "manifest-args".to_string(),
                severity: Severity::Error,
                message: format!(
                    "could not {what} contract {}{} for scope {} ({}/{}): {e}. Every \
                     contract in this file is now UNCHECKED -- the file is dropped, not \
                     partially read",
                    path.display(),
                    line.map_or(String::new(), |l| format!(":{l}")),
                    scope.id,
                    scope.pkg().unwrap_or("?"),
                    scope.file().unwrap_or("?"),
                ),
                path: path.display().to_string(),
                span: None,
            });
        };
        let manifest = if parsed.manifest.args.is_empty() {
            parsed.manifest
        } else {
            let resolved_args = match resolve_args(&parsed.manifest.args, &scope.args) {
                Ok(a) => a,
                Err(e) => {
                    args_refused(&mut index, "resolve the args of", &e, None);
                    continue;
                }
            };
            match substitute_manifest(&parsed.manifest, &resolved_args) {
                Ok(m) => m,
                Err(e) => {
                    args_refused(&mut index, "substitute the args of", &e, e.path());
                    continue;
                }
            }
        };

        // Filter entities by if:/unless: conditions (after substitution). A
        // condition that still holds a substitution has no truth value (rlm
        // K47); evaluated, `$(var main)` read as false and dropped its entity
        // in silence (#114), so the file is refused like any args failure.
        let mut manifest = manifest;
        if let Err(e) = filter_manifest(&mut manifest) {
            let ros_launch_manifest_types::CondError::Unsubstituted { conditions } = &e;
            let key = conditions
                .first()
                .map(|(p, _)| p.as_str())
                .filter(|p| !p.is_empty());
            args_refused(&mut index, "evaluate the conditions of", &e, key);
            continue;
        }

        // Phase 107 C (rlm v0.3.34): fold the target's realization in
        // before any rule reads a mechanism, an `early`, a `resume` or a
        // miss's action.
        let realization_diags = fold_realization(&mut manifest, scope, sources, &mut index);
        fold_measured(&mut manifest, &scope.ns, &sources.target);

        // Run static checks with span resolution.
        // Drop per-manifest `dangling-entity`, `service-wiring` and
        // `sync-feasibility` diagnostics — when running in cross-scope mode
        // (load_manifests), the cross-scope index is the authoritative
        // source for those checks. Per-manifest emission produces O(n)
        // duplicate warnings for legitimate sub-only / pub-only /
        // cross-scope-served entries, and a manifest's own rate derivation
        // cannot see a publisher another scope adds to its topic.
        let mut check_result = run_checks_with_spans(&manifest, parsed.spans);
        // `depends-on-unknown` / `depends-on-cycle` (rlm v0.3.48) likewise:
        // a `depends_on` may name a topic another contract of the tree
        // declares, which one manifest cannot see (`check_depends_on`). So do
        // the E2E rules (rlm v0.3.63): a subscriber's topic may be protected
        // in the contract that publishes it, and a Data ID is unique over the
        // whole launch (`check_cross_scope_e2e`).
        check_result.diagnostics.retain(|d| {
            d.rule_id != "dangling-entity"
                && d.rule_id != "service-wiring"
                && d.rule_id != "sync-feasibility"
                && d.rule_id != "depends-on-unknown"
                && d.rule_id != "depends-on-cycle"
                && d.rule_id != "e2e-required-undeclared"
                && d.rule_id != "e2e-data-id-duplicate"
                // rlm K55: an `external:` side of the contract's ROOT is
                // judged on the merged tree (`super::visibility`), against
                // this file's exports and every closed file around it; an
                // inline include's stays here, the merged view not mapping
                // inline scopes.
                && !(d.rule_id == "external-not-exported" && !d.path.starts_with("includes."))
        });
        check_result.diagnostics.extend(realization_diags);
        // Links are judged per target (register K11): the designed bound is
        // the contract's, the measurement the platform file's.
        check_result
            .diagnostics
            .extend(ros_launch_manifest_check::judge_links_on_target(
                &manifest,
                sources.target.name(),
                sources
                    .target
                    .measured
                    .as_ref()
                    .unwrap_or(&Default::default()),
            ));
        // A measured path response or data age over its designed bound
        // (register K33).
        check_result
            .diagnostics
            .extend(ros_launch_manifest_check::judge_measured_on_target(
                &manifest,
                sources.target.name(),
                sources
                    .target
                    .measured
                    .as_ref()
                    .unwrap_or(&Default::default()),
                &scope.ns,
            ));
        // A subscriber's measured time to match over the target's
        // discovery allowance (ros-contract v0.3.70, #264). The measurement
        // is `play_launch measure`'s upper bound.
        check_result
            .diagnostics
            .extend(ros_launch_manifest_check::judge_discovery_on_target(
                &manifest,
                sources.target.name(),
                sources
                    .target
                    .measured
                    .as_ref()
                    .unwrap_or(&Default::default()),
                sources.target.discovery_allowance_ms,
                &scope.ns,
            ));

        // Log diagnostics
        for diag in &check_result.diagnostics {
            let scope_label = format!(
                "[scope {} {}/{}]",
                scope.id,
                scope.pkg().unwrap_or("?"),
                scope.file().unwrap_or("?")
            );
            match diag.severity {
                // `check` renders these itself (phase 85 I5): print once.
                Severity::Error
                    if DIAGNOSTICS_RENDERED.load(std::sync::atomic::Ordering::Relaxed) =>
                {
                    debug!("{scope_label} {diag}")
                }
                Severity::Error => warn!("{scope_label} {diag}"),
                Severity::Warning => debug!("{scope_label} {diag}"),
                Severity::Info => debug!("{scope_label} {diag}"),
            }
        }

        let errors = check_result
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .count();
        let warnings = check_result
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Warning)
            .count();
        index.total_errors += errors;
        index.total_warnings += warnings;

        // Issue #0048 — does the launch file have the nodes this contract
        // describes? Runs BEFORE the resolutions below, because those are
        // what silently qualify an unknown key against the scope namespace;
        // the finding belongs next to the contract, not to the phantom FQN
        // it produced.
        let identity_diags = check_contract_node_identity(&manifest, scope, &index);
        index.merge_diagnostics.extend(identity_diags);

        // Resolve names with namespace prefix and merge across scopes
        resolve_topics(&manifest, scope, &mut index);
        resolve_services(&manifest, scope, &mut index);
        resolve_actions(&manifest, scope, &mut index);
        resolve_node_paths(&manifest, scope, &mut index);
        resolve_scope_paths(&manifest, scope, &mut index);
        resolve_hazards(&manifest, scope, &mut index);

        index.manifests.insert(
            scope.id,
            ResolvedManifest {
                scope_id: scope.id,
                pkg: scope.pkg().map(String::from),
                file: scope.file().unwrap_or("").to_string(),
                ns: scope.ns.clone(),
                channel,
                contract_path: path.clone(),
                manifest,
                source,
                diagnostics: check_result.diagnostics,
            },
        );

        match channel {
            ContractChannel::Overlay => overlay_loaded += 1,
            ContractChannel::Provider => provider_loaded += 1,
        }
        loaded += 1;
    }

    // Phase 107 C: a realization entry no contract of the tree used names
    // a node, a subscriber or a bound that is not there.
    if let Some(real) = sources.realization.as_ref() {
        for entry in real.unmatched(&index.realization_matched) {
            index.merge_diagnostics.push(Diagnostic {
                rule_id: "realization-unmatched".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "the platform file's `{entry}` matches nothing in this launch tree: no \
                     contract has that node, subscriber or bound. Correct the key (a node by \
                     its FQN or contract key, a bound by its path below the node) or delete \
                     the entry"
                ),
                path: entry,
                span: None,
            });
        }
    }

    // Phase 76 — the wiring the launch file already states. Runs after every
    // contract is merged, so a declared topic always wins.
    derive_topics_from_remaps(launch_dump, &mut index);

    // Cross-scope post-merge checks
    run_cross_scope_checks(&mut index);
    // rlm K55: visibility re-judged on the merged tree, after the derived
    // wiring, which can put an endpoint outside a closed scope.
    super::visibility::judge(launch_dump, &mut index);

    // A contract that could not be loaded is an ERROR, not a warning: the
    // file is dropped whole, so every contract in it silently stops being
    // checked. Folded first so the tally below includes it.
    let rendered = DIAGNOSTICS_RENDERED.load(std::sync::atomic::Ordering::Relaxed);
    for diag in &index.load_diagnostics {
        index.total_errors += 1;
        if rendered {
            debug!("[load] {diag}");
        } else {
            warn!("[load] {diag}");
        }
    }

    // Fold merge diagnostics into the total counts and log them
    for diag in &index.merge_diagnostics {
        match diag.severity {
            Severity::Error => {
                index.total_errors += 1;
                if rendered {
                    debug!("[cross-scope] {diag}");
                } else {
                    warn!("[cross-scope] {diag}");
                }
            }
            Severity::Warning => {
                index.total_warnings += 1;
                debug!("[cross-scope] {diag}");
            }
            Severity::Info => debug!("[cross-scope] {diag}"),
        }
    }

    // No counts here: this is not the verdict. `check` re-grades
    // (`--strict`), adds (`--against`) and moves what a contract
    // acknowledges (phase 85 D8) after loading, and its summary line is the
    // count; a tally here disagreed with it.
    if loaded > 0 {
        info!(
            "Loaded {loaded} manifest(s) [{overlay_loaded} overlay, {provider_loaded} provider] \
             ({skipped} scopes without manifests)"
        );
    } else {
        debug!(
            "No manifests found (overlays={:?}, provider={})",
            sources.overlays, sources.provider
        );
    }

    // Phase 100 F3: every finding about a hazard names its requirement.
    super::hazard_sentence::tag_requirements(&mut index);

    Ok(index)
}

/// Fold the platform file's `realization:` into one contract (rlm v0.3.34,
/// phase 107 C) and say what the fold found. The platform file's value wins;
/// a contract's own is used where the platform file states none (and is a
/// `deprecated-spelling` already). A supervision whose mechanism neither
/// states is an error: its detection delay cannot be judged without one.
/// Called with no platform file too, so an unstated mechanism is caught.
fn fold_realization(
    manifest: &mut Manifest,
    scope: &ScopeEntry,
    sources: &ContractSources,
    index: &mut ManifestIndex,
) -> Vec<Diagnostic> {
    use ros_launch_manifest_types::realization::{Realization, RealizationNote};
    let empty = Realization::default();
    let real = sources.realization.as_ref().unwrap_or(&empty);
    let idx: &ManifestIndex = index;
    let fqn_of = |key: &str| Some(resolve_node_fqn(idx, scope.id, &scope.ns, key));
    let report = manifest.apply_realization(real, &fqn_of);
    index.realization_matched.extend(report.matched);
    let file = scope.file().unwrap_or("?");
    report
        .notes
        .into_iter()
        .map(|n| match n {
            RealizationNote::Unstated { at } => Diagnostic {
                rule_id: "realization-unstated".to_string(),
                severity: Severity::Error,
                message: format!(
                    "{file}: `{at}` is supervised, and neither the contract nor the target's \
                     platform file states its mechanism, so its detection delay cannot be \
                     judged. State it in the platform file: `realization: {{ nodes: {{ <node>: \
                     {{ supervise: {{ <bound path below the node>: {{ mechanism: executor | timer \
                     }} }} }} }} }}`"
                ),
                path: format!("{at}.supervise.mechanism"),
                span: None,
            },
            RealizationNote::Overridden { at, key } => Diagnostic {
                rule_id: "realization-overridden".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "{file}: the contract states `{at}` and the target's platform file states \
                     its `{key}` too; the platform file's is used. Delete the contract's"
                ),
                path: at,
                span: None,
            },
            RealizationNote::Unusable { entry, reason } => Diagnostic {
                rule_id: "realization-unusable".to_string(),
                severity: Severity::Error,
                message: format!("the platform file's `{entry}` cannot apply to {file}: {reason}"),
                path: entry,
                span: None,
            },
            // rlm v0.3.63: a protected topic this target cannot carry yet.
            RealizationNote::CarrierUnstated { at } => Diagnostic {
                rule_id: "e2e-carrier-unstated".to_string(),
                severity: Severity::Error,
                message: format!(
                    "{file}: `{at}` is E2E protected, and the target's platform file states no \
                     carrier for it, so no realizer knows how to send or check the \
                     protection. State it in the platform file: `realization: {{ topics: {{ \
                     <topic>: {{ e2e: {{ carrier: companion | native }} }} }} }}` (play_launch \
                     carries `companion`)"
                ),
                path: format!("{at}.carrier"),
                span: None,
            },
        })
        .collect()
}

/// Run validation checks that require the merged cross-scope view.
///
/// After all manifests are loaded and merged, this checks for:
/// - Topics with 0 publishers across the entire tree (dangling sub)
/// - Services with 0 servers across the entire tree (dangling client)
/// - Actions with 0 servers across the entire tree (dangling client)
/// - Cross-scope path latency-bound-overflow (parent vs child paths matched
///   by resolved (input, output) topics)
/// - Critical-path latency for each scope path (Phase 35.3/35.4):
///   builds the global dataflow graph, traces actual paths between
///   scope-path input and output topics within the scope subtree,
///   and reports if declared latency is less than the critical path.
/// - Rate hierarchy on merged topics (Phase 35.5): publisher
///   `min_rate_hz` from one scope vs subscriber `min_rate_hz` in another.
///
/// `depends-on-unknown` and `depends-on-cycle` (rlm v0.3.48) on the merged
/// index: a topic's `depends_on` must name a topic some contract of the tree
/// declares, and following `depends_on` must not lead back to the topic.
/// rlm's per-manifest rules of the same ids see one manifest, so a topic
/// declared in another contract read as unknown; `load_manifests` drops
/// theirs and this is the authoritative copy. `depends-on-unread` (#259) is
/// this repository's: a subscriber of the topic that does not subscribe the
/// one it depends on.
fn check_depends_on(index: &mut ManifestIndex) {
    let mut out = Vec::new();
    for (fqn, t) in &index.topics {
        let Some(dep) = &t.depends_on else {
            continue;
        };
        if !index.topics.contains_key(dep) {
            out.push(Diagnostic {
                rule_id: "depends-on-unknown".to_string(),
                severity: Severity::Error,
                message: format!(
                    "topic '{fqn}' depends on '{dep}', which no contract of the launch tree \
                     declares: declare it under `topics:`"
                ),
                path: format!("topics.{fqn}.depends_on"),
                span: None,
            });
            continue;
        }
        // A node that takes this topic and not the one it depends on can
        // never hold that one's latest sample (#259).
        let node_of = |r: &str| {
            r.rsplit_once('/')
                .map_or(r.to_string(), |(n, _)| n.to_string())
        };
        let reads_dep: std::collections::BTreeSet<String> = index.topics[dep]
            .subscribers
            .iter()
            .map(|r| node_of(r))
            .collect();
        let mut unread: Vec<String> = t
            .subscribers
            .iter()
            .map(|r| node_of(r))
            .filter(|n| !reads_dep.contains(n))
            .collect();
        unread.dedup();
        for node in unread {
            out.push(Diagnostic {
                rule_id: "depends-on-unread".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "node '{node}' subscribes '{fqn}', whose samples are usable only after the \
                     latest sample of '{dep}' (depends_on), and does not subscribe '{dep}': it \
                     can never use what it takes"
                ),
                path: format!("topics.{fqn}.depends_on"),
                span: None,
            });
        }
        let mut seen = std::collections::BTreeSet::from([fqn.as_str()]);
        let mut at = dep.as_str();
        loop {
            if !seen.insert(at) {
                if at == fqn {
                    out.push(Diagnostic {
                        rule_id: "depends-on-cycle".to_string(),
                        severity: Severity::Error,
                        message: format!(
                            "topic '{fqn}' depends on '{dep}', and following `depends_on` \
                             from there leads back to '{fqn}': no sample of either is ever \
                             usable"
                        ),
                        path: format!("topics.{fqn}.depends_on"),
                        span: None,
                    });
                }
                break;
            }
            match index.topics.get(at).and_then(|t| t.depends_on.as_deref()) {
                Some(next) => at = next,
                None => break,
            }
        }
    }
    index.merge_diagnostics.extend(out);
}

fn run_cross_scope_checks(index: &mut ManifestIndex) {
    check_depends_on(index);
    // Phase 91 E4: load the extensions each contract uses, check the keys
    // written for them, and derive the hazard-level bounds FIRST, so every
    // rule below reads a derived `ftti` or `fdti` as a written one.
    super::extensions::prepare(index);
    // Phase 94: an extension key read through a reference is listed and
    // carried with its provenance like a core key's.
    super::extensions::record_ext_reads(index);
    use super::manifest_graph::build_global_graph;
    use ros_launch_manifest_types::ExternalSide;

    // Build the merged externals map from every loaded manifest's
    // top-level `external_topics:` block plus any per-topic `external:`
    // flag on individual topic decls. Keys are resolved FQNs (qualified
    // by the declaring scope's namespace).
    collect_externals(index);

    // Cross-check external_topics type against internal topic type.
    // When both an `external_topics:` entry and a `topics:` entry of
    // the same FQN exist with `type:` set, they must agree.

    // Dangling topic: 0 publishers across the merged tree
    for (fqn, topic) in &index.topics {
        // Phase 76 — a derived topic's missing side is a gap in the
        // inference (a remap whose direction could not be read), not a
        // system with nothing on that end.
        if topic.derived_from_remaps {
            continue;
        }
        let ext = index.externals.get(fqn).copied();
        if topic.publishers.is_empty() && !topic.subscribers.is_empty() {
            if matches!(ext, Some(ExternalSide::Pub | ExternalSide::Both)) {
                continue;
            }
            index.merge_diagnostics.push(Diagnostic {
                rule_id: "dangling-entity".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "topic '{}' has 0 publishers across the manifest tree (declared in {} scope(s)) — \
                     may be published by an external system",
                    fqn,
                    topic.scope_ids.len()
                ),
                path: format!("topics.{fqn}"),
                span: None,
            });
        }
        if !topic.publishers.is_empty() && topic.subscribers.is_empty() {
            if matches!(ext, Some(ExternalSide::Sub | ExternalSide::Both)) {
                continue;
            }
            index.merge_diagnostics.push(Diagnostic {
                rule_id: "dangling-entity".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "topic '{}' has 0 subscribers across the manifest tree (declared in {} scope(s)) — \
                     may be consumed by an external system",
                    fqn,
                    topic.scope_ids.len()
                ),
                path: format!("topics.{fqn}"),
                span: None,
            });
        }
    }

    // Dangling service: 0 servers across the merged tree.
    //
    // Skipped when the author declared the SERVER side external -- a client
    // and its server are routinely two images, and the launch tree a contract
    // describes is a subset of the running system. `external: client` does NOT
    // skip it: that says nothing about the server.
    for (fqn, service) in &index.services {
        let server_external = matches!(
            index.endpoint_externals.get(fqn).copied(),
            Some(
                ros_launch_manifest_types::ExternalEndpointSide::Server
                    | ros_launch_manifest_types::ExternalEndpointSide::Both
            )
        );
        if service.servers.is_empty() && !service.clients.is_empty() && !server_external {
            index.merge_diagnostics.push(Diagnostic {
                rule_id: "dangling-entity".to_string(),
                severity: Severity::Error,
                message: format!(
                    "service '{}' has 0 servers across the manifest tree (declared in {} scope(s))",
                    fqn,
                    service.scope_ids.len()
                ),
                path: format!("services.{fqn}"),
                span: None,
            });
        }
    }

    // Dangling action: 0 servers across the merged tree.
    //
    // Same question as a service's, same vocabulary, same severity -- an
    // action client whose server exists nowhere in the tree sends goals that
    // can never be processed. `external: server` skips it for the reason the
    // service loop gives.
    //
    // This loop is the whole reason `index.actions` is checked at all.
    // `load_manifests` drops every per-manifest `dangling-entity` diagnostic
    // (and `service-wiring`) on the grounds that the cross-scope index is
    // authoritative for them -- but the replacement covered topics and
    // services only, and rlm's own rule DOES check actions (an Error:
    // "action 'X' has no server (goals can't be processed)"). So for actions
    // alone the suppression removed a real check and nothing re-emitted it:
    // `check` on a contract whose action nobody serves printed
    // "1 clean, 0 with errors" and exited 0. Fixture
    // `tests/fixtures/contract_action_unserved`.
    for (fqn, action) in &index.actions {
        let server_external = matches!(
            index.endpoint_externals.get(fqn).copied(),
            Some(
                ros_launch_manifest_types::ExternalEndpointSide::Server
                    | ros_launch_manifest_types::ExternalEndpointSide::Both
            )
        );
        if action.servers.is_empty() && !action.clients.is_empty() && !server_external {
            index.merge_diagnostics.push(Diagnostic {
                rule_id: "dangling-entity".to_string(),
                severity: Severity::Error,
                message: format!(
                    "action '{}' has 0 servers across the manifest tree (declared in {} scope(s)) \
                     -- goals can't be processed",
                    fqn,
                    action.scope_ids.len()
                ),
                path: format!("actions.{fqn}"),
                span: None,
            });
        }
        // Phase 103 D7: an action's endpoint is not a service's. Written
        // under a node's `srv:`/`cli:` it parsed, and the walk and the image's
        // pool sizing then read an action as a service.
        for (side, refs, key) in [
            ("server", &action.servers, "srv"),
            ("client", &action.clients, "cli"),
        ] {
            for r in refs {
                let Some((node, ep)) = split_endpoint_ref_for_check(r) else {
                    continue;
                };
                let Some((_, name, decl)) = super::value_rules::contract_node(index, &node) else {
                    continue;
                };
                let declared = if key == "srv" {
                    decl.srv.contains_key(&ep)
                } else {
                    decl.cli.contains_key(&ep)
                };
                if declared {
                    index.merge_diagnostics.push(Diagnostic {
                        rule_id: "action-as-service".to_string(),
                        severity: Severity::Error,
                        message: format!(
                            "action '{fqn}' names {side} '{r}', which node '{name}' declares under \
                             `{key}:` -- a service endpoint. An action is three services and two \
                             topics, and its endpoint is named only in `actions.<a>.{side}`. Fix: \
                             delete `{key}.{ep}` from the node"
                        ),
                        path: format!("nodes.{name}.{key}.{ep}"),
                        span: None,
                    });
                }
            }
        }
    }

    // Cross-scope path latency-bound-overflow: when a child scope and an ancestor
    // scope declare paths with the same resolved (input, output) topics,
    // the child's max_latency_ms must not exceed the ancestor's.
    check_path_budget_overflow(index);
    check_concurrency_declaration(index);
    check_sync_window_budget(index);

    // Build the global dataflow graph once and reuse it for the
    // critical-path and rate-hierarchy checks.
    let graph = build_global_graph(index);

    // Cross-scope causal-DAG check (Phase 42 finding): a cycle spanning
    // multiple contract files is invisible to the per-manifest `causal-dag`
    // rule, which only sees one manifest's own `DataflowGraph` at a time.
    // Advisory (warning), not error — see `causal_dag_global` module docs.
    super::causal_dag_global::check_causal_dag_global(index, &graph);

    // Critical-path latency check via the global dataflow graph.
    check_scope_path_critical_path(index, &graph);
    check_scope_path_outage_tightness(index, &graph);
    check_route_exclusion_blocking(index, &graph);
    check_lifespan_against_age(index, &graph);

    check_cross_scope_on_demand(index, &graph);

    // Cross-scope QoS pub/sub compatibility: every (pub, sub) edge in
    // the merged graph runs through the DDS offered ≥ requested matrix
    // (Issue #45). Per-endpoint QoS overrides are overlaid on the
    // topic-level default before comparison.
    check_cross_scope_qos_match(index, &graph);

    // Rate propagation: derive every topic's rate from the timers that drive
    // it, record it, and report a declared `rate_hz` that the graph already
    // implies.
    derive_and_check_topic_rates(index, &graph);
    derive_and_check_endpoint_rates(index, &graph);
    check_sync_feasibility_on_derived_rates(index);
    // Cross-scope rate hierarchy: publisher rate vs subscriber demand even
    // when pub and sub live in different manifests. After the derivation:
    // it judges a written rate only where nothing derives one (K10).
    check_cross_scope_rate_hierarchy(index, &graph);
    check_cross_scope_e2e(index);

    // Phase 71: fault detection and reaction. Derives FDTI from the guards'
    // detectors and FRTI from the reaction's route, and checks their sum
    // against the hazard's FTTI.
    check_fault_reaction(index, &graph);
    // Phase 91 E4: extension checks and reports read `reaction_total`, the
    // floor's total the walk just computed.
    super::extensions::run_checks(index);

    // Phase 75 W3's second half: the requirement checks again, once per
    // mode that pins different values. LAST, and outside `check_fault_reaction`
    // — it re-runs that function on a probe, and calling it from inside would
    // recurse until the stack ran out.
    check_each_mode(index);

    // Phase 72: criticality is a consequence of the hazards that reach a
    // node. Derived here; `sched_derive` reads it before any label.
    derive_criticality_from_hazards(index, &graph);
    // rlm v0.3.13: freedom from interference reads the derived levels.
    super::independence::check_interference(index);

    // A service server's promised response time, against the blocking its own
    // declarations imply.
    check_response_against_blocking(index);

    // Phase 85 I7: a stated key the fault arithmetic does not read.
    // Phase 10 B7/B8: every stated budget, where it comes from and what
    // checks it -- before `declared-not-charged`, which reads it.
    index.stated = super::budget_book::stated_budgets(index, &graph);
    note_declared_not_charged(index);
    // Phase 93: a supervised budget no monitor reads; a measured one nothing
    // supervises.
    super::supervision::check(index);

    // Phase 93 S5: each timer's feasible period, from the rows above and the
    // executor's utilization. After `stated`; it re-runs the checks a period
    // reaches on probes, as `check_each_mode` does.
    super::period_range::check_period_ranges(index);

    // Phase 85 I8: an endpoint no topic wires.
    check_endpoint_unwired(index);
}

/// `endpoint-unwired` (phase 85 I8, the cheap half of D6): a warning per
/// endpoint under a node's `sub:`/`pub:` that no topic wires -- no `topics:`
/// entry in any scope lists it, and no topic derived from the launch
/// file's remaps carries it.
///
/// Such an endpoint was dropped from the graph and from every count with no
/// diagnostic, so an author could not tell a typo in a `topics:` list from
/// an endpoint the graph knows. An endpoint a path names as `input:` or
/// `output:` is the `wiring` rule's (it already warns), so it is skipped
/// here rather than reported twice.
fn check_endpoint_unwired(index: &mut ManifestIndex) {
    let mut wired_pub: HashSet<&str> = HashSet::new();
    let mut wired_sub: HashSet<&str> = HashSet::new();
    for t in index.topics.values() {
        wired_pub.extend(t.publishers.iter().map(String::as_str));
        wired_sub.extend(t.subscribers.iter().map(String::as_str));
    }
    let mut out: Vec<Diagnostic> = Vec::new();
    let mut manifests: Vec<&ResolvedManifest> = index.manifests.values().collect();
    manifests.sort_by_key(|m| m.scope_id);
    for m in manifests {
        for (node, decl) in &m.manifest.nodes {
            // A path's inputs in either spelling (`trigger: { input }` or the
            // legacy `input:`), as the `wiring` rule reads them.
            let in_paths: HashSet<String> = decl
                .paths
                .values()
                .flat_map(|p| {
                    let inputs = match p.effective_trigger() {
                        ros_launch_manifest_types::EffectiveTrigger::Input(v) => v,
                        _ => Vec::new(),
                    };
                    inputs.into_iter().chain(p.output.iter().cloned())
                })
                .collect();
            for (side, eps, wired, list) in [
                ("sub", &decl.subscribers, &wired_sub, "sub"),
                ("pub", &decl.publishers, &wired_pub, "pub"),
            ] {
                for ep in eps.keys() {
                    if in_paths.contains(ep.as_str()) {
                        continue;
                    }
                    let fqn =
                        resolve_endpoint_ref(index, m.scope_id, &m.ns, &format!("{node}/{ep}"));
                    if wired.contains(fqn.as_str()) {
                        continue;
                    }
                    let key = format!("nodes.{node}.{side}.{ep}");
                    out.push(Diagnostic {
                        rule_id: "endpoint-unwired".to_string(),
                        severity: Severity::Warning,
                        message: format!(
                            "{}: node '{}' declares `{side}: {ep}` ('{fqn}'), and no topic \
                             wires it -- no `topics.<name>.{list}:` list names \
                             '{node}/{ep}' -- so it is in no graph edge and no count. \
                             Wire it under `topics:`, or drop the declaration",
                            super::value_rules::site(index, m.scope_id, &key),
                            resolve_node_fqn(index, m.scope_id, &m.ns, node),
                        ),
                        path: key,
                        span: None,
                    });
                }
            }
        }
    }
    index.merge_diagnostics.extend(out);
}

/// `declared-not-charged` (phase 85 I7): an info per `max_transport`
/// declaration (a subscriber's, through its link; a client's; a service's)
/// that the fault-reaction arithmetic does not charge.
///
/// Phase 85 I1 charges the key on a reaction route's GUARD EDGE (the hop
/// into the subscriber that detects the fault) and nowhere else in the
/// fault arithmetic, so a declaration on any other subscriber changes no
/// hazard's numbers. Before I1 that was every declaration: the island
/// contract's `--explain` output was byte-identical with and without
/// `max_transport: 57ms`, and nothing said so. Path and chain latencies
/// (`chain-latency`, the shared chain derivation) charge every declaration;
/// the notice names the fault arithmetic only.
fn note_declared_not_charged(index: &mut ManifestIndex) {
    let mut out: Vec<Diagnostic> = Vec::new();
    let mut manifests: Vec<&ResolvedManifest> = index.manifests.values().collect();
    manifests.sort_by_key(|m| m.scope_id);
    let tail = "is not charged by the fault-reaction arithmetic: no hazard's reaction route \
                enters through it (a route is charged `max_transport` on its guard edge only, \
                the hop into the subscriber that detects the fault), so hazard detection and \
                reaction routes (the `--explain` budgets) do not include it";
    // Phase 10 B8: what does check it, from the same table `--explain`
    // prints.
    let others = |scope_id: usize, key: &str| -> String {
        let by: Vec<String> = index
            .stated
            .iter()
            .find(|b| b.scope_id == scope_id && b.key == key)
            .map(|b| b.checked_by.clone())
            .unwrap_or_default();
        if by.is_empty() {
            "; nothing else checks it either (`--explain` lists what checks each stated budget)"
                .to_string()
        } else {
            format!("; it is checked by {}", by.join(", "))
        }
    };
    // Phase 95: a request leg is charged on a reaction route's success
    // branch through the call, and nowhere else in the fault arithmetic.
    let call_tail = "is not charged by the fault-reaction arithmetic: no hazard's reaction route \
                     crosses this call (a request leg is charged on the success branch of a \
                     call a reaction route crosses), so the `--explain` budgets do not include \
                     it";
    for m in &manifests {
        for (node, decl) in &m.manifest.nodes {
            for (ep, props) in &decl.cli {
                let Some(t) = props.max_transport.duration() else {
                    continue;
                };
                let key = format!("nodes.{node}.cli.{ep}.max_transport");
                let fqn = format!("{}/{ep}", resolve_node_fqn(index, m.scope_id, &m.ns, node));
                if index.charged_transport.contains(&format!("cli:{fqn}")) {
                    continue;
                }
                out.push(Diagnostic {
                    rule_id: "declared-not-charged".to_string(),
                    severity: Severity::Info,
                    message: format!(
                        "{}: `{key}: {}ms` on '{fqn}' {call_tail}{}",
                        super::value_rules::site(index, m.scope_id, &key),
                        fmt_ms(t.as_millis_f64()),
                        others(m.scope_id, &key)
                    ),
                    path: key,
                    span: None,
                });
            }
        }
    }
    for m in manifests {
        for (node, decl) in &m.manifest.nodes {
            for (side, eps) in [("sub", &decl.subscribers), ("pub", &decl.publishers)] {
                for (ep, props) in eps {
                    let Some(t) = props.max_transport.duration() else {
                        continue;
                    };
                    let key = format!("nodes.{node}.{side}.{ep}.max_transport");
                    let fqn =
                        resolve_endpoint_ref(index, m.scope_id, &m.ns, &format!("{node}/{ep}"));
                    if side == "sub" && index.charged_transport.contains(&fqn) {
                        continue;
                    }
                    // A subscriber's transport is its link's (rlm v0.3.17
                    // refuses one written on the subscriber): the term keeps
                    // the subscriber's key (the `--explain` budget table and
                    // the fault arithmetic key it so), the site and the text
                    // name the link the author wrote.
                    let (site_key, on) = match &props.link {
                        Some(l) => (
                            format!("links.{l}.max_transport"),
                            format!("'{fqn}' (link '{l}')"),
                        ),
                        None => (key.clone(), format!("'{fqn}'")),
                    };
                    out.push(Diagnostic {
                        rule_id: "declared-not-charged".to_string(),
                        severity: Severity::Info,
                        message: format!(
                            "{}: `{key}: {}ms` on {on} {tail}{}",
                            super::value_rules::site(index, m.scope_id, &site_key),
                            fmt_ms(t.as_millis_f64()),
                            others(m.scope_id, &key)
                        ),
                        path: key,
                        span: None,
                    });
                }
            }
        }
    }
    index.merge_diagnostics.extend(out);
}

/// A millisecond figure as an author writes it: `57`, not `57.00`.
fn fmt_ms(v: f64) -> String {
    if v.fract() == 0.0 {
        format!("{v:.0}")
    } else {
        format!("{v}")
    }
}

/// `response-blocking`: a service server promising a response faster than its
/// own longest callback can finish.
///
/// This is a one-line blocking argument, not a response-time analysis (which
/// `contract-axes.md` deliberately leaves out of scope). Both `rclcpp`'s
/// implicit callback group and nano-ros's `default_cbg_type` are **mutually
/// exclusive**, so a request arriving just after a 20 ms callback starts waits
/// for that callback to finish before the service handler runs at all. A node
/// that declares `max_response: 5ms` alongside a 20 ms path has therefore
/// promised something its own declarations rule out — no priority assignment
/// helps, because the blocking is on the same thread.
///
/// Skipped when the node claims concurrency (phase 67's `concurrency:`),
/// which is exactly what that vocabulary is for: an author who says these
/// paths may run at once is saying the exclusive-group premise does not hold.
/// Skipped, too, when nothing is comparable — a server with no declared path
/// budgets gets no verdict rather than a favourable one.
fn check_response_against_blocking(index: &mut ManifestIndex) {
    let mut findings: Vec<(String, String, f64, String, f64)> = Vec::new();

    for resolved in index.manifests.values() {
        for (node_name, node) in &resolved.manifest.nodes {
            if node.concurrency.is_some() {
                continue;
            }
            let longest = node
                .paths
                .iter()
                .filter_map(|(name, p)| p.max_latency.ms().map(|ms| (name.clone(), ms)))
                .fold(None, |acc: Option<(String, f64)>, v| match acc {
                    Some(a) if a.1 >= v.1 => Some(a),
                    _ => Some(v),
                });
            let Some((slow_path, slow_ms)) = longest else {
                continue;
            };
            for (srv_name, props) in &node.srv {
                let Some(max_response) = props.max_response.ms() else {
                    continue;
                };
                if slow_ms >= max_response {
                    findings.push((
                        node_name.clone(),
                        srv_name.clone(),
                        max_response,
                        slow_path.clone(),
                        slow_ms,
                    ));
                }
            }
        }
    }

    findings.sort_by(|a, b| (&a.0, &a.1).cmp(&(&b.0, &b.1)));
    for (node, srv, max_response, slow_path, slow_ms) in findings {
        index.merge_diagnostics.push(Diagnostic {
            rule_id: "response-blocking".to_string(),
            severity: Severity::Warning,
            message: format!(
                "node '{node}' promises service '{srv}' a response within {max_response}ms, but \
                 its own path '{slow_path}' declares {slow_ms}ms. Callbacks default to a \
                 MUTUALLY EXCLUSIVE group in both rclcpp and nano-ros, so a request arriving \
                 just after '{slow_path}' starts waits for it to finish — the promise is ruled \
                 out by the node's own declarations, and no priority assignment changes it. \
                 Declare `concurrency:` if these really can run at once"
            ),
            path: format!("nodes.{node}.srv.{srv}.max_response"),
            span: None,
        });
    }
}

/// Propagate rates from timer boundaries, store the result on each topic, and
/// report a hand-written `rate_hz` the graph already accounts for.
///
/// A rate is a consequence, not a fact: a timer path publishes at its own
/// rate and an input-triggered path publishes at the rate its inputs arrive,
/// so the number on `topics.<t>.rate_hz` is a second copy of something the
/// declarations already determine. Measured on `rt_workspace`, where the
/// number 100 appears nine times: three of those copies are this field.
///
/// Two diagnostics, and the difference between them is the entire argument for
/// deriving rather than declaring:
///
/// - **`rate-mismatch`** (warning) — the author's number and the derived one
///   DISAGREE. One of them is wrong and nothing else in the toolchain would
///   have noticed.
/// - **`derivable-rate`** (info) — they agree, so the declaration is
///   redundant and can be deleted.
///
/// A topic whose rate cannot be derived gets NEITHER, and its declared value
/// stands: `once`, `spontaneous`, an externally-driven publisher and a
/// feedback cycle are all genuine absences of information, and a contract is
/// the only place that number can come from. That is why the derivation
/// returns a reason rather than a zero.
fn derive_and_check_topic_rates(
    index: &mut ManifestIndex,
    graph: &super::manifest_graph::GlobalDataflowGraph,
) {
    use super::manifest_graph::{DerivedRate, derive_topic_rates};

    let derived = derive_topic_rates(index, graph);
    let mut findings: Vec<(String, f64, Option<f64>)> = Vec::new();

    for (fqn, rate) in &derived {
        let DerivedRate::Hz(hz) = rate else {
            continue;
        };
        if let Some(topic) = index.topics.get_mut(fqn) {
            topic.derived_rate_hz = Some(*hz);
            findings.push((fqn.clone(), *hz, topic.rate_hz));
        }
    }

    findings.sort_by(|a, b| a.0.cmp(&b.0));
    for (fqn, hz, declared) in findings {
        let Some(declared) = declared else {
            continue;
        };
        // A relative tolerance, because a derived rate is a quotient
        // (`1000.0 / period`) and an authored one is a round number: 29.97 and
        // 30 disagreeing to the seventh decimal is not a finding.
        let differs = (declared - hz).abs() > (declared.abs().max(hz.abs()) * 1e-6);
        if differs {
            index.merge_diagnostics.push(Diagnostic {
                rule_id: "rate-mismatch".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "topic '{fqn}' declares rate {declared} Hz but the graph derives \
                     {hz:.4} Hz from the timers that drive it. One of the two is wrong, \
                     and nothing else checks this — a declared rate is a second copy of \
                     something the `trigger:`/`output:` facts already determine"
                ),
                path: format!("topics.{fqn}.rate"),
                span: None,
            });
        } else {
            index.merge_diagnostics.push(Diagnostic {
                rule_id: "derivable-rate".to_string(),
                severity: Severity::Info,
                message: format!(
                    "topic '{fqn}' declares rate {declared} Hz, which the graph already \
                     derives from the timers that drive it. The declaration is redundant \
                     and can be deleted"
                ),
                path: format!("topics.{fqn}.rate"),
                span: None,
            });
        }
    }
}

/// `sync-feasibility` over the merged graph, the authoritative copy of the
/// rule (the per-manifest one is dropped in `load_manifests`).
///
/// Each input's rate is the derived one; a declared rate is read only where
/// nothing derives one (`consequence::effective_topic_rate`, register K10:
/// a written consequence is never an input). Reading the declared copy
/// first is how deleting it, as `derivable-rate` advises, once silenced the
/// rule on `contract_w1d`.
fn check_sync_feasibility_on_derived_rates(index: &mut ManifestIndex) {
    use ros_launch_manifest_types::{EffectiveTrigger, SyncPolicy};

    // Subscriber endpoint ref -> (topic fqn, declared rate, derived rate).
    let mut sub_topic: HashMap<String, (String, Option<f64>, Option<f64>)> = HashMap::new();
    for (fqn, t) in &index.topics {
        for sub_ref in &t.subscribers {
            sub_topic.insert(sub_ref.clone(), (fqn.clone(), t.rate_hz, t.derived_rate_hz));
        }
    }

    let mut diags: Vec<Diagnostic> = Vec::new();
    for np in &index.node_paths {
        let Some(sync) = &np.path.sync else {
            continue;
        };
        let EffectiveTrigger::Input(endpoints) = np.path.effective_trigger() else {
            continue;
        };
        // rlm v0.3.61 (register K43, autoware-contract #124): an exact join
        // matches equal stamps only, so no window applies. It is feasible
        // where its inputs carry one source message's stamp; judged here as
        // a common upstream topic, and only where every input's ancestry is
        // known to its timers (one that reaches a producer outside the tree,
        // a camera publishing an image and its camera_info, may share that
        // producer's stamp, which the tree cannot show).
        if sync.policy == SyncPolicy::Exact {
            let inputs: Vec<String> = endpoints
                .iter()
                .filter_map(|ep| {
                    sub_topic
                        .get(&format!("{}/{ep}", np.node_fqn))
                        .map(|(t, ..)| t.clone())
                })
                .collect();
            if inputs.len() == endpoints.len()
                && inputs.len() >= 2
                && let Some(ancestries) = inputs
                    .iter()
                    .map(|t| upstream_topics(index, &sub_topic, t))
                    .collect::<Option<Vec<_>>>()
            {
                let common = ancestries
                    .iter()
                    .skip(1)
                    .fold(ancestries[0].clone(), |acc, a| {
                        acc.intersection(a).cloned().collect()
                    });
                if common.is_empty() {
                    diags.push(Diagnostic {
                        rule_id: "sync-feasibility".to_string(),
                        severity: Severity::Warning,
                        message: format!(
                            "path '{}' on {} is an exact join (`sync.policy: exact`) of {}, \
                             which have no common upstream topic: an exact join matches equal \
                             stamps only, and inputs that do not carry one source message's \
                             stamp never match",
                            np.path_name,
                            np.node_fqn,
                            inputs.join(", "),
                        ),
                        path: format!("nodes.{}.paths.{}.sync", np.node_fqn, np.path_name),
                        span: None,
                    });
                }
            }
            continue;
        }
        let mut rates: Vec<f64> = Vec::new();
        for ep in &endpoints {
            let Some((_, declared, derived)) = sub_topic.get(&format!("{}/{ep}", np.node_fqn))
            else {
                continue;
            };
            if let Some(r) = derived.or(*declared) {
                rates.push(r);
            }
        }
        let Some(slowest) = rates.iter().cloned().reduce(f64::min) else {
            continue;
        };
        if slowest <= 0.0 {
            continue;
        }
        let period_ms = 1000.0 / slowest;
        let (field, window) = match sync.policy {
            SyncPolicy::Exact => continue,
            SyncPolicy::Approximate => {
                let Some(w) = sync.max_interval.map(|d| d.as_millis_f64()) else {
                    continue;
                };
                ("sync.max_interval", w)
            }
            SyncPolicy::TimeoutAny => {
                let Some(w) = sync.timeout.map(|d| d.as_millis_f64()) else {
                    continue;
                };
                ("sync.timeout", w)
            }
        };
        if window < period_ms {
            diags.push(Diagnostic {
                rule_id: "sync-feasibility".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "path '{}' on {} declares {field} ({window:.2}ms) below the slowest \
                     input's period ({period_ms:.2}ms, from its rate of {slowest:.4} Hz) — \
                     the window can never span that input",
                    np.path_name, np.node_fqn,
                ),
                path: format!("nodes.{}.paths.{}.sync", np.node_fqn, np.path_name),
                span: None,
            });
        }
    }
    diags.sort_by(|a, b| a.path.cmp(&b.path));
    index.merge_diagnostics.extend(diags);
}

/// The sources whose stamp can reach `topic` (rlm v0.3.61, register K43):
/// `topic` itself and, through every path that publishes it, the topics
/// that trigger that path, transitively. A path no input triggers (a timer)
/// starts a stamp of its own and ends the walk there; it is a source too,
/// written `<node>/<path>@release`, so two outputs of one release (a
/// simulator's camera step publishing an image and its camera_info) share
/// it. `None` when the walk meets a topic whose stamp the tree cannot trace:
/// one with no publisher in the tree (an external producer) or a publisher
/// no path names as an output.
fn upstream_topics(
    index: &ManifestIndex,
    sub_topic: &HashMap<String, (String, Option<f64>, Option<f64>)>,
    topic: &str,
) -> Option<BTreeSet<String>> {
    use ros_launch_manifest_types::EffectiveTrigger;
    let mut seen: BTreeSet<String> = BTreeSet::new();
    let mut todo: Vec<String> = vec![topic.to_string()];
    while let Some(t) = todo.pop() {
        if !seen.insert(t.clone()) {
            continue;
        }
        let rt = index.topics.get(&t)?;
        if rt.publishers.is_empty() {
            return None;
        }
        for pub_ref in &rt.publishers {
            let (node, ep) = split_endpoint_ref_for_check(pub_ref)?;
            let producers: Vec<&ResolvedNodePath> = index
                .node_paths
                .iter()
                .filter(|p| p.node_fqn == node && p.path.output.contains(&ep))
                .collect();
            if producers.is_empty() {
                return None;
            }
            for p in producers {
                if let EffectiveTrigger::Input(eps) = p.path.effective_trigger() {
                    for e in eps {
                        if let Some((up, ..)) = sub_topic.get(&format!("{node}/{e}")) {
                            todo.push(up.clone());
                        } else {
                            return None;
                        }
                    }
                } else {
                    seen.insert(format!("{node}/{}@release", p.path_name));
                }
            }
        }
    }
    Some(seen)
}

// ---------------------------------------------------------------------------
// Phase 71 — fault detection and reaction
// ---------------------------------------------------------------------------

/// The interval, in ms, at which a subscriber would notice ONE fault class
/// (phase 82), from the detectors it declares that count for that class --
/// or `None` if none does. The subscriber notices when ANY of those fires, so
/// this is the minimum over them. A hazard claiming several classes takes the
/// MAX of this over its classes (`hazard_fault_kinds`,
/// `check_fault_reaction`): its interval must cover whichever fault occurs.
///
/// Which mechanism counts for which class:
///
/// - `omission`: the effective QoS `lease_duration` and `deadline` (rlm
///   v0.3.69, 1d27bf4: the requested deadline bounds the gap between two
///   samples, so `deadline_missed` fires when the topic goes silent, one
///   deadline after the last sample at the latest); and `max_outage`, but
///   only under a `diagnostics` or `application` fault-reaction mechanism,
///   where the node evaluates the age of its newest sample on its own clock
///   and so notices when samples stop. Under `qos`, the default, only DDS
///   liveliness and deadline events fire, and nothing evaluates an age limit
///   while no message arrives (#0046). The two QoS events are not gated on
///   the mechanism: the caller counts only subscribers that state a
///   `fault_reaction`, which is the contract saying the node acts on them
///   (rclcpp takes a QoS event only where a callback is registered).
/// - `late`: the effective QoS `deadline` and `max_latency` (a sample later
///   than it counts as lost, judged on arrival).
/// - `loss`: `max_outage`, under the same condition as `omission` (rlm
///   v0.3.48 states loss in time: no on-time sample for `max_outage`).
/// - `reported` is accounted on the detector's OUTPUT topic by the caller,
///   so it is `None` here.
///
/// `min_rate_hz` counts for nothing: it is a requirement, not a detector.
/// Nothing fires when a period passes unless a QoS deadline or an
/// application watchdog is declared; counting the period made a 50 Hz floor
/// "detect" a dead lidar in 20ms while the real lease was 100ms.
fn detector_interval_ms(
    props: &ros_launch_manifest_types::EndpointProps,
    topic_qos: Option<&ros_launch_manifest_types::QosDecl>,
    kind: ros_launch_manifest_types::FaultKind,
) -> Option<f64> {
    use ros_launch_manifest_types::{
        FaultKind as F, QosDecl,
        consequence::{Detectors, detection_ms},
    };
    let qos = QosDecl::effective(topic_qos, props.qos.as_ref());
    let ms = |d: Option<ros_launch_manifest_types::duration::Duration>| {
        d.map(|d| d.as_millis_f64()).filter(|v| *v > 0.0)
    };
    match kind {
        // ros-contract's one table (`consequence::detection_ms`), so this
        // FDTI and the reaction hop's wait (`reaction_facts`) read the same
        // detectors. Since v0.3.70 it counts `max_outage` for `loss` only
        // where the node evaluates it, as for `omission` (ros-contract
        // 065c638), the gate this resolver used to apply itself.
        F::Omission | F::Late | F::Loss => detection_ms(
            kind,
            &Detectors {
                deadline_ms: ms(qos.deadline),
                lease_ms: ms(qos.lease_duration),
                max_outage_ms: ms(props.max_outage.duration()),
                max_latency_ms: ms(props.max_latency.duration()),
                mechanism: props
                    .on_violation
                    .as_ref()
                    .map(|v| v.mechanism)
                    .unwrap_or_default(),
            },
        ),
        // A supervision's verdict (phase 93), never a subscriber's class:
        // the parser refuses it in an `on:` list.
        F::Reported | F::Overrun => None,
        // rlm v0.3.13: a repeated, reordered or inserted message is the
        // fault itself, so a node that checks each message it takes
        // (`mechanism: application`) notices it on that message.
        F::Repetition | F::Resequencing | F::Insertion => props
            .on_violation
            .as_ref()
            .filter(|v| v.mechanism == ros_launch_manifest_types::DetectMechanism::Application)
            .map(|_| 0.0),
    }
}

/// Phase 82 W3: whether something in the node evaluates this subscriber's
/// `max_outage` (rlm v0.3.48; `max_age` before) on its own clock.
/// `diagnostics` and `application` mean the node does (a `diagnostic_updater`
/// or its own watchdog reads the time since its newest sample periodically);
/// `qos`, the default, means only middleware events fire, and a bound
/// checked on arrival never fires while nothing arrives. play_launch's own
/// run-time monitor judges `max_outage` either way; this is about whether the
/// NODE detects, which is what a fault reaction starts from.
fn max_outage_evaluated(props: &ros_launch_manifest_types::EndpointProps) -> bool {
    use ros_launch_manifest_types::DetectMechanism as M;
    matches!(
        props.on_violation.as_ref().map(|ov| ov.mechanism),
        Some(M::Diagnostics | M::Application)
    )
}

/// The fault classes a hazard's FDTI must cover (phase 82), and whether the
/// contract named them. An explicit `on:` is a claim about each class it
/// names, so a class no detector counts for is `hazard-unguarded`. An
/// omitted `on:` claims rlm's default classes (`FaultKind::DEFAULT`, since
/// v0.3.15: omission, late, loss, reported, overrun; play_launch phase 103
/// D5), and the interval is the max over those that some detector covers,
/// so omitting the key is never more lenient than naming the slowest of
/// them, and a class no detector covers is not claimed.
fn hazard_fault_kinds(
    on: &[ros_launch_manifest_types::FaultKind],
) -> (Vec<ros_launch_manifest_types::FaultKind>, bool) {
    use ros_launch_manifest_types::FaultKind as F;
    if on.is_empty() {
        (F::DEFAULT.to_vec(), false)
    } else {
        (on.to_vec(), true)
    }
}

/// A guard member's detection interval from its per-class intervals (phase
/// 82): the MAX over the classes the hazard claims, because the interval must
/// cover whichever fault occurs. With an explicit `on:`, a class with no
/// interval is unguarded, and `Err` names every such class. With `on:`
/// omitted the classes are those the detectors can observe, a class none
/// covers is not claimed, and only an all-`None` set is unguarded.
fn interval_over_kinds(
    per_kind: &[(ros_launch_manifest_types::FaultKind, Option<f64>)],
    explicit: bool,
) -> Result<(ros_launch_manifest_types::FaultKind, f64), Vec<ros_launch_manifest_types::FaultKind>>
{
    let missing: Vec<_> = per_kind
        .iter()
        .filter(|(_, v)| v.is_none())
        .map(|(k, _)| *k)
        .collect();
    let slowest = per_kind
        .iter()
        .filter_map(|(k, v)| v.map(|v| (*k, v)))
        .reduce(|a, b| if b.1 > a.1 { b } else { a });
    match slowest {
        Some(s) if !explicit || missing.is_empty() => Ok(s),
        _ => Err(missing),
    }
}

fn fault_kind_name(kind: ros_launch_manifest_types::FaultKind) -> &'static str {
    use ros_launch_manifest_types::FaultKind as F;
    match kind {
        F::Omission => "omission",
        F::Late => "late",
        F::Loss => "loss",
        F::Reported => "reported",
        F::Overrun => "overrun",
        F::Repetition => "repetition",
        F::Resequencing => "resequencing",
        F::Insertion => "insertion",
    }
}

/// What a contract can declare so that `kind` is detected on a guard, for
/// the `hazard-unguarded` message (phase 82 W2). Only mechanisms that COUNT
/// for this class are named, and `min_rate_hz` never is.
fn detectors_that_count(kind: ros_launch_manifest_types::FaultKind) -> &'static str {
    use ros_launch_manifest_types::FaultKind as F;
    match kind {
        F::Omission => {
            "a QoS `lease_duration` or `deadline` on the subscriber or the topic, or `max_outage` on a subscriber whose fault-reaction mechanism is `diagnostics` or `application`"
        }
        F::Late => "a QoS `deadline`, or `max_latency` on the subscriber",
        F::Loss => {
            "`max_outage` on a subscriber whose fault-reaction mechanism is `diagnostics` or `application`"
        }
        F::Reported => "a publisher of the guard topic whose rate is known",
        F::Overrun => "a `supervise:` on the budget (not a guard's class)",
        F::Repetition | F::Resequencing | F::Insertion => {
            "a `fault_reaction` on the subscriber whose mechanism is `application` (the node checks each message's stamp and publisher itself)"
        }
    }
}

/// The detectors a subscriber DOES declare that cannot count for `kind`, one
/// clause each, for the `hazard-unguarded` message (phase 82 W2): the reader
/// sees that the contract says something, and why it does not help here.
fn declared_detectors_not_counting(
    sub_ref: &str,
    props: &ros_launch_manifest_types::EndpointProps,
    topic_qos: Option<&ros_launch_manifest_types::QosDecl>,
    kind: ros_launch_manifest_types::FaultKind,
) -> Vec<String> {
    use ros_launch_manifest_types::{FaultKind as F, QosDecl};
    let qos = QosDecl::effective(topic_qos, props.qos.as_ref());
    let ms = |d: ros_launch_manifest_types::duration::Duration| d.as_millis_f64();
    let mut out = Vec::new();
    if kind != F::Omission
        && let Some(d) = qos.lease_duration
    {
        out.push(format!(
            "`lease_duration: {}ms` is declared on '{sub_ref}' but counts only for `on: omission`",
            ms(d)
        ));
    }
    if !matches!(kind, F::Omission | F::Late)
        && let Some(d) = qos.deadline
    {
        out.push(format!(
            "`deadline: {}ms` is declared on '{sub_ref}' but counts only for `on: omission` \
             and `on: late`",
            ms(d)
        ));
    }
    if let Some(d) = props.max_outage.duration() {
        match kind {
            F::Omission | F::Loss if max_outage_evaluated(props) => {}
            F::Omission | F::Loss => out.push(format!(
                "`max_outage: {}ms` is declared on '{sub_ref}' but under a `qos` fault-reaction \
                 mechanism nothing in the node evaluates it while no message arrives",
                ms(d)
            )),
            _ => out.push(format!(
                "`max_outage: {}ms` is declared on '{sub_ref}' but counts only for `on: omission` \
                 and `on: loss`",
                ms(d)
            )),
        }
    }
    if kind != F::Late
        && let Some(d) = props.max_latency.duration()
    {
        out.push(format!(
            "`max_latency: {}ms` is declared on '{sub_ref}' but counts only for `on: late`",
            ms(d)
        ));
    }
    out
}

/// `hazard-unguarded` for one guard member (phase 82 W2). With no reacting
/// subscriber at all there is one diagnostic, since every class fails for
/// the same reason; otherwise one per class nothing counts for. Each names
/// only the mechanisms that count for ITS class, then every detector the
/// subscribers do declare that this hazard cannot use, and why.
#[allow(clippy::too_many_arguments)]
fn hazard_unguarded(
    hazard: &str,
    member: &str,
    missing: &[ros_launch_manifest_types::FaultKind],
    explicit: bool,
    reacting: bool,
    subs: &[(&String, &ros_launch_manifest_types::EndpointProps)],
    topic_qos: Option<&ros_launch_manifest_types::QosDecl>,
    path: &str,
) -> Vec<Diagnostic> {
    use ros_launch_manifest_types::QosDecl;
    let on = |kinds: &[ros_launch_manifest_types::FaultKind]| {
        let names: Vec<&str> = kinds.iter().map(|k| fault_kind_name(*k)).collect();
        match names.as_slice() {
            [one] => format!("`on: {one}`"),
            many => format!("`on: [{}]`", many.join(", ")),
        }
    };
    let counts = |kinds: &[ros_launch_manifest_types::FaultKind]| {
        kinds
            .iter()
            .map(|k| format!("for {}, {}", fault_kind_name(*k), detectors_that_count(*k)))
            .collect::<Vec<_>>()
            .join("; ")
    };
    let diag = |message: String| Diagnostic {
        rule_id: "hazard-unguarded".to_string(),
        severity: Severity::Error,
        message,
        path: path.to_string(),
        span: None,
    };
    if !reacting {
        // Detectors declared by subscribers that do not react: they notice
        // and do nothing.
        let idle: Vec<String> = subs
            .iter()
            .filter_map(|(sub_ref, props)| {
                let qos = QosDecl::effective(topic_qos, props.qos.as_ref());
                let mut d = Vec::new();
                if let Some(v) = qos.lease_duration {
                    d.push(format!("`lease_duration: {}ms`", v.as_millis_f64()));
                }
                if let Some(v) = qos.deadline {
                    d.push(format!("`deadline: {}ms`", v.as_millis_f64()));
                }
                if let Some(v) = props.max_outage.duration() {
                    d.push(format!("`max_outage: {}ms`", v.as_millis_f64()));
                }
                if let Some(v) = props.max_latency.duration() {
                    d.push(format!("`max_latency: {}ms`", v.as_millis_f64()));
                }
                (!d.is_empty()).then(|| {
                    format!(
                        "'{sub_ref}' declares {} but no `fault_reaction`, so it would notice and \
                         do nothing",
                        d.join(" and ")
                    )
                })
            })
            .collect();
        let claim = if explicit {
            format!(" {}", on(missing))
        } else {
            String::new()
        };
        let mut message = format!(
            "hazard '{hazard}' guards '{member}'{claim}, but no subscriber of it declares a \
             `fault_reaction` reaction -- nothing would ever notice. A reacting subscriber needs \
             a detector that counts: {}",
            counts(missing)
        );
        if !idle.is_empty() {
            message.push_str(&format!(". {}", idle.join("; ")));
        }
        return vec![diag(message)];
    }
    missing
        .iter()
        .map(|&kind| {
            let notes: Vec<String> = subs
                .iter()
                .filter(|(_, p)| p.on_violation.is_some())
                .flat_map(|(sub_ref, props)| {
                    declared_detectors_not_counting(sub_ref, props, topic_qos, kind)
                })
                .collect();
            let claim = if explicit {
                on(&[kind])
            } else {
                "with `on:` omitted".to_string()
            };
            let mut message = format!(
                "hazard '{hazard}' guards '{member}' {claim}, but no subscriber of it that \
                 declares a `fault_reaction` reaction has a detector that counts for {} -- \
                 nothing would notice. What counts: {}",
                fault_kind_name(kind),
                detectors_that_count(kind)
            );
            if !notes.is_empty() {
                message.push_str(&format!(". {}", notes.join("; ")));
            }
            diag(message)
        })
        .collect()
}

/// The reaction route a hazard actually runs (phase 71).
#[derive(Clone)]
pub(crate) struct ReactionWalk {
    /// Longest-branch sum of the reaction paths' `max_latency`.
    pub(crate) route_ms: f64,
    /// The `safe_state` whose settle the route is charged: the one declared
    /// at the sink, or else (phase 83) the nearest one upstream on the same
    /// branch -- a node that commands the safe state through a downstream
    /// hop (the comfortable-stop operator's velocity limit, carried to the
    /// actuator by the planner) still owns the plant's share of it.
    pub(crate) settle: Option<SettleAt>,
    /// The hops on the longest branch, for the message and for the
    /// criticality derivation.
    pub(crate) hops: Vec<ReactionHop>,
    /// The guard edge's link, already included in `route_ms` (phase 85 I1).
    pub(crate) link: Option<GuardLink>,
    /// Every service call the route crosses, on any branch that reaches the
    /// sink (phase 95). The success branch is already in `route_ms`; the
    /// failure branch and the rules are the rung's (`judge_calls`).
    pub(crate) calls: Vec<CallCross>,
    /// The cycles the walk met and did not follow round (#23), each as the
    /// paths of one lap, `node/path -> ... -> node/path`, smallest first.
    pub(crate) cycles: BTreeSet<String>,
}

fn route_nodes(walk: Option<&ReactionWalk>) -> Vec<String> {
    walk.map(|w| w.hops.iter().map(|hop| hop.node.clone()).collect())
        .unwrap_or_default()
}

/// A service call a reaction route crosses (phase 95): the client path whose
/// output names a `cli:` endpoint, the service it calls, and what the
/// success branch was charged for it.
#[derive(Clone, Debug)]
pub(crate) struct CallCross {
    /// The client's node FQN, its endpoint, and the path that sends.
    pub(crate) node: String,
    pub(crate) ep: String,
    pub(crate) path: String,
    /// The service's FQN.
    pub(crate) service: String,
    /// The request leg charged on the success branch, and where it is stated
    /// (`cli`, the link the client names, or `none`).
    pub(crate) transport_ms: f64,
    pub(crate) transport_from: &'static str,
    /// `call: blocking`.
    pub(crate) blocking: bool,
    /// The route continues AT THE CLIENT after the response: a blocking
    /// call's path publishes onward only once the response is taken. The
    /// branch was charged `wait_ms` (request leg + the server's response +
    /// the response leg).
    pub(crate) continues: bool,
    pub(crate) wait_ms: f64,
    /// On the longest branch, whose number `route_ms` is. A call kept from
    /// a shorter branch is judged, but its charges are not in the route.
    pub(crate) on_route: bool,
}

impl CallCross {
    pub(crate) fn client_ref(&self) -> String {
        format!("{}/{}", self.node, self.ep)
    }
}

/// Keep the longer of `best` and `cand` (fork-join: the worst branch), and
/// the calls of both: every branch that reaches the sink runs, so a call on
/// the shorter one is still crossed (phase 95).
fn keep_longest(best: &mut Option<ReactionWalk>, cand: ReactionWalk) {
    keep_by(best, cand, false)
}

impl ReactionWalk {
    /// The sampled hops on the route: the cached-state reads it crosses.
    fn reads(&self) -> usize {
        self.hops.iter().filter(|h| h.sampling_ms.is_some()).count()
    }
}

/// [`keep_longest`], and with `fewest_reads` the route crossing the fewest
/// sampled hops first, the longest of those (autoware-contract #47): an
/// event chain's data takes its most direct route, and every feedback loop
/// of the system offers a longer one through more cached state.
fn keep_by(best: &mut Option<ReactionWalk>, mut cand: ReactionWalk, fewest_reads: bool) {
    let wins = |b: &ReactionWalk, c: &ReactionWalk| {
        if fewest_reads && c.reads() != b.reads() {
            c.reads() < b.reads()
        } else {
            c.route_ms > b.route_ms
        }
    };
    match best {
        None => *best = Some(cand),
        Some(b) => {
            // A cycle met on either branch was met (#23).
            let cycles: BTreeSet<String> = b.cycles.union(&cand.cycles).cloned().collect();
            b.cycles = cycles.clone();
            cand.cycles = cycles;
            let cand_wins = wins(b, &cand);
            let (mut winner, loser) = if cand_wins {
                (
                    std::mem::take(&mut cand.calls),
                    std::mem::take(&mut b.calls),
                )
            } else {
                (
                    std::mem::take(&mut b.calls),
                    std::mem::take(&mut cand.calls),
                )
            };
            for mut c in loser {
                c.on_route = false;
                if !winner
                    .iter()
                    .any(|w| w.client_ref() == c.client_ref() && w.continues == c.continues)
                {
                    winner.push(c);
                }
            }
            if cand_wins {
                cand.calls = winner;
                *best = Some(cand);
            } else {
                b.calls = winner;
            }
        }
    }
}

/// The transport a reaction route is charged on its GUARD EDGE: the hop from
/// the guard topic's publisher into the detecting subscriber (phase 85 I1).
/// The subscriber's own `max_transport`, else its topic's.
///
/// The edge is charged once, in the route, whatever the fault class: an
/// omission is noticed up to one link after the last sample left (the lease
/// runs from the last take), and a report reaches the subscriber one link
/// after it is published. A reported fault's detection is the publisher's
/// period plus its path latency and stops at the publish, so charging the
/// link there as well would count it twice.
#[derive(Clone)]
pub(crate) struct GuardLink {
    /// The detecting subscriber, `node/endpoint`.
    pub(crate) sub_ref: String,
    pub(crate) ms: f64,
    /// `sub` when the subscriber states it, `topic` when it inherits it.
    pub(crate) from: &'static str,
    /// The guard topic's FQN.
    pub(crate) topic: String,
    /// The named link the hop crosses (phase 97), when the subscriber names
    /// one.
    pub(crate) named: Option<String>,
    /// The source kind of the charged number (`measured`, ...), when stated.
    pub(crate) source: Option<String>,
}

impl GuardLink {
    /// How `--explain` names the charged number: where it is stated, then
    /// (phase 97) the named link and the number's source, when there are.
    /// The leading `max_transport into '<sub>'` is kept as it was: tools
    /// read the guard edge from it.
    fn what(&self) -> String {
        let mut out = format!("max_transport into '{}', {}-level", self.sub_ref, self.from);
        if let Some(n) = &self.named {
            out.push_str(&format!("; link '{n}'"));
        }
        if let Some(src) = &self.source {
            out.push_str(&format!("; {src}"));
        }
        out
    }

    /// The declaration charged: the subscriber's, or its topic's.
    fn declared_on(&self) -> String {
        if self.from == "sub" {
            self.sub_ref.clone()
        } else {
            self.topic.clone()
        }
    }
}

impl ReactionWalk {
    /// The route charged after a window's DEADLINE (phase 85 I1): the window's
    /// owner reads the deadline on its own clock, so nothing crosses the
    /// guard edge there and its link is not charged.
    fn route_after_deadline_ms(&self) -> f64 {
        self.route_ms - self.link.as_ref().map_or(0.0, |l| l.ms)
    }

    /// The route as charged, and how it divides when a link is part of it.
    pub(crate) fn charged(&self, after_deadline: bool) -> (f64, String) {
        match (&self.link, after_deadline) {
            (Some(l), false) => (
                self.route_ms,
                format!(
                    "route = link {:.2}ms ({}) + path {:.2}ms",
                    l.ms,
                    l.what(),
                    self.route_ms - l.ms
                ),
            ),
            (Some(l), true) => (
                self.route_after_deadline_ms(),
                format!(
                    "route = path {:.2}ms; the guard edge's link ({:.2}ms into '{}') is not \
                     charged after a dwell's deadline, which its owner reads on its own clock",
                    self.route_after_deadline_ms(),
                    l.ms,
                    l.sub_ref
                ),
            ),
            (None, _) => (self.route_ms, String::new()),
        }
    }
}

/// Where a reaction's settle is declared: the node, its path, and the
/// `safe_state` there. The number is derived by the caller, per hazard,
/// because a braking profile needs the hazard's entry speed.
#[derive(Clone)]
pub(crate) struct SettleAt {
    pub(crate) node: String,
    pub(crate) path: String,
    pub(crate) ss: ros_launch_manifest_types::SafeState,
}

/// One `node/path` hop of a reaction route.
#[derive(Clone)]
pub(crate) struct ReactionHop {
    pub(crate) node: String,
    pub(crate) path: String,
    /// One timer period, charged when the reaction reached this node as
    /// something a timer path READS rather than as that path's trigger (a
    /// request the server latches, a `state: true` subscriber): the quantity
    /// `ros-launch-manifest`'s `NodeView::sampling_cost_ms` defines. Already
    /// included in the walk's `route_ms`; carried here so the route names the
    /// clock it waited for.
    pub(crate) sampling_ms: Option<f64>,
    /// The timer's release jitter (phase 85 D1), already inside
    /// `sampling_ms`: a sampling hop waits up to one period plus this.
    pub(crate) jitter_ms: Option<f64>,
    /// What this hop is charged in the route: its `max_latency` plus the
    /// sampling period above. `dwell-expiry` reads the first hop's, because
    /// after a window that hop is the node noticing the deadline (phase 84).
    pub(crate) ms: f64,
}

impl std::fmt::Display for ReactionHop {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}/{}", self.node, self.path)?;
        match (self.sampling_ms, self.jitter_ms) {
            (Some(ms), Some(j)) => write!(f, " (+{:.2}ms sampling + {j:.2}ms jitter)", ms - j)?,
            (Some(ms), None) => write!(f, " (+{ms:.2}ms sampling)")?,
            _ => {}
        }
        Ok(())
    }
}

/// Walk the reaction from the guard topics to a sink topic.
///
/// At the guard, only a subscriber with a `fault_reaction` moves: the nominal
/// path there is waiting for a message that will not come. From the first
/// reaction onward the walk follows `fault_reaction` where one is declared and
/// otherwise the ORDINARY input-triggered paths, because a reaction is a
/// real message and downstream nodes forward it the way they forward
/// anything — Autoware's chain is one reaction edge (`mrm_handler` on the
/// availability timeout) followed by two nominal hops (the stop operator,
/// the command gate). A path that declares a `safe_state` passes the
/// reaction on through its `emits` alone (#0115). A path with a `safe_state` whose `emits` publishes
/// onto a sink ends the walk; failing that, any path publishing onto a sink
/// ends it with no settle. Fork-join takes the longest branch. A path
/// already on the branch closes a cycle, which is cut there and reported
/// (#23); each state is walked once per walk (autoware-contract #78).
///
/// Once a path on the branch commands its safe state, what travels on is
/// that command, so the walk takes only the hops it triggers: a node that
/// SAMPLES the command (a monitor's timer, a gate's tick reading a status)
/// is not carrying it (#78). A ladder's level is walked with the other
/// levels' outputs excluded ([`walk_level_at`]).
///
/// A reaction crosses a SERVICE the same way. A path whose `output` names a
/// `cli:` endpoint hands the reaction to that service's servers, and a
/// server's path triggered by its `srv:` endpoint carries it onward: a
/// request is a message, and the walk's reason for leaving the nominal
/// dataflow graph (the guard's publisher is dead, so its clock boundary will
/// never tick again) says nothing about services. Enumerating only `topics:`
/// put the node that ACTS on a service-mediated reaction outside the route
/// and outside the criticality derivation with it, which is backwards for
/// every MRM chain shaped like Autoware's: the handler that NOTICES got the
/// hazard's ASIL and the operator that STOPS the vehicle got nothing.
///
/// A reaction that waits for a CLOCK is walked too, as a SAMPLING HOP. A
/// server with no path its request triggers, or a `state: true` subscriber
/// no path is triggered by, hands the reaction to whatever the node's timer
/// does next: the request is latched, the message is cached, and the next
/// tick acts on it. Autoware's `mrm_emergency_stop_operator` is exactly this
/// (the `OperateMrm` callback sets `OPERATING` and publishes nothing; the
/// 30 Hz `onTimer` publishes the braking command). Stopping the walk there
/// charged up to one period to nothing and left the operator outside the
/// criticality derivation, so the walk instead continues through the node's
/// timer paths that lead on toward the sink and charges each its period on
/// top of its `max_latency`, which is the `period + exec` the nominal
/// traversal of a timer path already costs. The guard itself is still never
/// sampled: there the publisher is dead and the reaction has to be declared.
fn walk_reaction(
    guards: &[String],
    sinks: &HashSet<&str>,
    topics: &BTreeMap<String, ResolvedTopic>,
    services: &BTreeMap<String, ResolvedService>,
    node_paths: &[ResolvedNodePath],
    graph: &super::manifest_graph::GlobalDataflowGraph,
) -> Option<ReactionWalk> {
    walk_reaction_at(
        WalkStart::Guards(guards),
        sinks,
        topics,
        services,
        node_paths,
        graph,
    )
}

/// Where a reaction walk starts (phase 93).
pub(crate) enum WalkStart<'a> {
    /// At the guard topics: only a subscriber with a `fault_reaction` moves.
    Guards(&'a [String]),
    /// At topics past the guard: the ordinary input-triggered paths carry
    /// the reaction on (a scope path's entry topics).
    Topics(&'a [String]),
    /// At a node path, `(node FQN, path)`: a supervision's reaction.
    Path(&'a str, &'a str),
}

/// The outputs a reaction continues on from `path` (#0115). A path that
/// declares a `safe_state` commands it on `emits`, so the reaction goes on
/// from there and from nowhere else: its other outputs (a status, a
/// heartbeat, a diagnostic) are what it also publishes, not the safe state,
/// and following them let the walk charge the longest route through any
/// subscriber of a status topic. Every output otherwise, and every output
/// when `emits` names none of them (`safe_state`'s own rules report that).
fn reaction_outputs(path: &ros_launch_manifest_types::PathDecl) -> Vec<&String> {
    match path.safe_state.as_ref() {
        Some(ss) if path.output.contains(&ss.emits) => {
            path.output.iter().filter(|o| **o == ss.emits).collect()
        }
        _ => path.output.iter().collect(),
    }
}

/// [`walk_reaction`] from any [`WalkStart`] (phase 93), by the same rules.
pub(crate) fn walk_reaction_at(
    start: WalkStart<'_>,
    sinks: &HashSet<&str>,
    topics: &BTreeMap<String, ResolvedTopic>,
    services: &BTreeMap<String, ResolvedService>,
    node_paths: &[ResolvedNodePath],
    graph: &super::manifest_graph::GlobalDataflowGraph,
) -> Option<ReactionWalk> {
    walk_level_at(
        start,
        sinks,
        &HashSet::new(),
        topics,
        services,
        node_paths,
        graph,
    )
}

/// What one reaction walk reads, fixed for the whole walk.
struct WalkCtx<'a> {
    sinks: &'a HashSet<&'a str>,
    /// The topics (or services) the walk starts at: an event chain's input.
    starts: &'a [String],
    /// The other degradation levels' outputs (autoware-contract #78): a path
    /// whose `safe_state` commands one of them is that level's reaction, not
    /// this one's, so the walk does not pass through it.
    foreign: &'a HashSet<&'a str>,
    /// Route an event chain rather than a hazard's reaction: keep the route
    /// with the fewest sampled hops ([`keep_by`]).
    fewest_reads: bool,
    topics: &'a BTreeMap<String, ResolvedTopic>,
    services: &'a BTreeMap<String, ResolvedService>,
    node_paths: &'a [ResolvedNodePath],
    graph: &'a super::manifest_graph::GlobalDataflowGraph,
}

/// [`walk_reaction_at`] for one level of a hazard's ladder: `foreign` is
/// the outputs of the ladder's other levels (autoware-contract #78). A
/// level's reaction is the safe state it commands; a branch that reaches
/// this level's sink only by way of another level's safe state (the
/// comfortable-stop operator's velocity limit, carried through planning and
/// control to the command the emergency stop also commands) is the other
/// level's route, and charging it here charged the emergency stop the whole
/// planning stack.
pub(crate) fn walk_level_at(
    start: WalkStart<'_>,
    sinks: &HashSet<&str>,
    foreign: &HashSet<&str>,
    topics: &BTreeMap<String, ResolvedTopic>,
    services: &BTreeMap<String, ResolvedService>,
    node_paths: &[ResolvedNodePath],
    graph: &super::manifest_graph::GlobalDataflowGraph,
) -> Option<ReactionWalk> {
    walk_with(
        start, sinks, foreign, false, topics, services, node_paths, graph,
    )
}

/// The route of an event chain the nominal graph cannot route (it crosses a
/// service call): the walk from the chain's inputs, keeping the route with
/// the fewest sampled hops (autoware-contract #47).
fn walk_chain(
    inputs: &[String],
    sinks: &HashSet<&str>,
    topics: &BTreeMap<String, ResolvedTopic>,
    services: &BTreeMap<String, ResolvedService>,
    node_paths: &[ResolvedNodePath],
    graph: &super::manifest_graph::GlobalDataflowGraph,
) -> Option<ReactionWalk> {
    walk_with(
        WalkStart::Topics(inputs),
        sinks,
        &HashSet::new(),
        true,
        topics,
        services,
        node_paths,
        graph,
    )
}

#[allow(clippy::too_many_arguments)]
fn walk_with(
    start: WalkStart<'_>,
    sinks: &HashSet<&str>,
    foreign: &HashSet<&str>,
    fewest_reads: bool,
    topics: &BTreeMap<String, ResolvedTopic>,
    services: &BTreeMap<String, ResolvedService>,
    node_paths: &[ResolvedNodePath],
    graph: &super::manifest_graph::GlobalDataflowGraph,
) -> Option<ReactionWalk> {
    /// Carry the reaction onward through `hop_paths`, the paths of
    /// `node_fqn` that the endpoint just reached triggers. Shared by both
    /// halves of the walk, because what a hop costs and where it goes next
    /// does not depend on whether the reaction arrived as a message or as a
    /// request.
    ///
    /// `sampled` says the reaction reached the node as something these
    /// (timer) paths read on their tick rather than as their trigger, so each
    /// hop also costs one period of its timer.
    fn advance(
        node_fqn: &str,
        hop_paths: Vec<&ResolvedNodePath>,
        sampled: bool,
        commanded: bool,
        cx: &WalkCtx<'_>,
        lap: &mut Lap,
    ) -> Option<ReactionWalk> {
        let mut best: Option<ReactionWalk> = None;
        for path in hop_paths {
            // #23: a path already on this branch closes a cycle (a state
            // edge or a latched request lets one through `causal-dag`).
            // Going round again only adds the same hops, and the walk used
            // to do so until its depth limit, charging each lap. Record the
            // cycle and leave this branch here.
            if lap.meets(node_fqn, &path.path_name) {
                continue;
            }
            // #78: each (node, path, sampled) state is walked once per walk;
            // what it reaches does not depend on how the walk got there.
            let key = (
                node_fqn.to_string(),
                path.path_name.clone(),
                sampled,
                commanded,
            );
            let candidate = match lap.paths.get(&key) {
                Some(done) => done.clone(),
                None => {
                    let c = path_onward(node_fqn, path, sampled, commanded, cx, lap);
                    lap.paths.insert(key, c.clone());
                    c
                }
            };
            if let Some(c) = candidate {
                keep_by(&mut best, c, cx.fewest_reads);
            }
        }
        best
    }

    /// The route from one path of `node_fqn` to a sink, or `None` when it
    /// reaches none.
    fn path_onward(
        node_fqn: &str,
        path: &ResolvedNodePath,
        sampled: bool,
        commanded: bool,
        cx: &WalkCtx<'_>,
        lap: &mut Lap,
    ) -> Option<ReactionWalk> {
        let topics = cx.topics;
        let services = cx.services;
        let publishes_onto = |ep_name: &str, set: &HashSet<&str>| {
            let r = format!("{node_fqn}/{ep_name}");
            set.iter()
                .any(|t| topics.get(*t).is_some_and(|tp| tp.publishers.contains(&r)))
        };
        // #78: another level's safe state is that level's reaction.
        if let Some(ss) = path.path.safe_state.as_ref()
            && publishes_onto(&ss.emits, cx.foreign)
            && !publishes_onto(&ss.emits, cx.sinks)
        {
            return None;
        }
        // Phase 85 D1: a sampling hop waits one period plus the timer's
        // release jitter, when the timer states one.
        let (sampling_ms, jitter_ms) = match path.path.effective_trigger() {
            ros_launch_manifest_types::EffectiveTrigger::Timer { rate_hz }
                if sampled && rate_hz > 0.0 =>
            {
                let jitter = path
                    .path
                    .timer_jitter()
                    .and_then(ros_launch_manifest_types::Bound::ms)
                    .filter(|j| *j > 0.0);
                (Some(1000.0 / rate_hz + jitter.unwrap_or(0.0)), jitter)
            }
            // Design issue 65: an input-triggered path that reads the cache
            // (`reads:`) takes it at its next release, the trigger's gap.
            ros_launch_manifest_types::EffectiveTrigger::Input(_) if sampled => {
                (cx.graph.read_wait_ms(node_fqn, &path.path_name), None)
            }
            _ => (None, None),
        };
        let hop_ms = path.path.max_latency.ms().unwrap_or(0.0) + sampling_ms.unwrap_or(0.0);
        let hop = ReactionHop {
            node: node_fqn.to_string(),
            path: path.path_name.clone(),
            sampling_ms,
            jitter_ms,
            ms: hop_ms,
        };
        // Does this path command the safe state on a sink — or, failing a
        // declared safe_state, simply publish onto one?
        let here = |ss: &ros_launch_manifest_types::SafeState| SettleAt {
            node: node_fqn.to_string(),
            path: path.path_name.clone(),
            ss: ss.clone(),
        };
        let emits_sink = match path.path.safe_state.as_ref() {
            Some(ss) if publishes_onto(&ss.emits, cx.sinks) => Some(Some(here(ss))),
            _ if path.path.output.iter().any(|o| publishes_onto(o, cx.sinks)) => Some(None),
            _ => None,
        };
        // Phase 95: the calls this path makes. A blocking one holds the
        // path's other outputs until its response is taken, so a branch
        // that continues at the client is charged the wait.
        let calls: Vec<CallCross> = path
            .path
            .output
            .iter()
            .flat_map(|out_ep| {
                let out_ref = format!("{node_fqn}/{out_ep}");
                services
                    .iter()
                    .filter(move |(_, s)| s.clients.contains(&out_ref))
                    .map(|(s_fqn, s)| {
                        call_cross(node_fqn, &path.path_name, out_ep, s_fqn, s, cx.graph)
                    })
                    .collect::<Vec<_>>()
            })
            .collect();
        let continuing = |w: &mut ReactionWalk| {
            for c in calls.iter().filter(|c| c.blocking) {
                let mut c = c.clone();
                c.continues = true;
                w.route_ms += c.wait_ms;
                w.calls.insert(0, c);
            }
        };
        if let Some(settle) = emits_sink {
            let mut w = ReactionWalk {
                route_ms: hop_ms,
                settle,
                hops: vec![hop],
                link: None,
                calls: Vec::new(),
                cycles: BTreeSet::new(),
            };
            continuing(&mut w);
            return Some(w);
        }
        // Continue from every topic this reaction publishes onto and every
        // service it calls. Once a path on the branch commands its safe
        // state, what goes on is that command (#78).
        let commanded = commanded || path.path.safe_state.is_some();
        let mut longest: Option<ReactionWalk> = None;
        lap.branch
            .push((node_fqn.to_string(), path.path_name.clone()));
        for out_ep in reaction_outputs(&path.path) {
            let out_ref = format!("{node_fqn}/{out_ep}");
            for (t_fqn, t) in topics {
                if !t.publishers.contains(&out_ref) {
                    continue;
                }
                if let Some(mut w) = from_topic(t_fqn, false, commanded, cx, lap) {
                    continuing(&mut w);
                    w.route_ms += hop_ms;
                    w.hops.insert(0, hop.clone());
                    keep_by(&mut longest, w, cx.fewest_reads);
                }
            }
            // A request is a message too: the client endpoint on this
            // path's output hands the reaction to the server. Phase 95: the
            // success branch is charged the request leg.
            for (s_fqn, s) in services {
                if !s.clients.contains(&out_ref) {
                    continue;
                }
                if let Some(mut w) = from_service(s_fqn, commanded, cx, lap) {
                    let c = call_cross(node_fqn, &path.path_name, out_ep, s_fqn, s, cx.graph);
                    w.route_ms += hop_ms + c.transport_ms;
                    w.calls.insert(0, c);
                    w.hops.insert(0, hop.clone());
                    keep_by(&mut longest, w, cx.fewest_reads);
                }
            }
        }
        lap.branch.pop();
        // A safe state commanded HERE and carried to the sink by the hops
        // below: the settle is this path's unless a hop nearer the sink
        // declares its own.
        if let Some(w) = longest.as_mut()
            && w.settle.is_none()
            && let Some(ss) = path.path.safe_state.as_ref()
        {
            w.settle = Some(here(ss));
        }
        longest
    }

    /// What crossing the call `node_fqn/ep -> service` charges on the
    /// success branch (phase 95): the request leg, the client's own
    /// `max_transport` else the service's; and, for a blocking call, the
    /// wait a branch continuing at the client pays: request leg + the
    /// server's response (its `max_response`, else its request-triggered
    /// path's `max_latency`) + the response leg.
    fn call_cross(
        node_fqn: &str,
        path_name: &str,
        ep: &str,
        service_fqn: &str,
        service: &ResolvedService,
        graph: &super::manifest_graph::GlobalDataflowGraph,
    ) -> CallCross {
        let props = graph.nodes.get(node_fqn).and_then(|n| n.clients.get(ep));
        let (transport_ms, transport_from) = match props.and_then(|p| p.max_transport.ms()) {
            Some(ms) => (ms, "cli"),
            None => (0.0, "none"),
        };
        let blocking =
            props.and_then(|p| p.call) == Some(ros_launch_manifest_types::CallMode::Blocking);
        let response_ms = service
            .servers
            .iter()
            .filter_map(|r| {
                let (n, e) = split_endpoint_ref_for_check(r)?;
                let node = graph.nodes.get(&n)?;
                node.servers
                    .get(&e)
                    .and_then(|p| p.max_response.ms())
                    .or_else(|| {
                        node.paths
                            .values()
                            .filter(|p| {
                                matches!(
                                    p.effective_trigger(),
                                    ros_launch_manifest_types::EffectiveTrigger::Input(ref eps)
                                        if eps.contains(&e)
                                )
                            })
                            .filter_map(|p| p.max_latency.ms())
                            .reduce(f64::max)
                    })
            })
            .fold(0.0_f64, f64::max);
        CallCross {
            node: node_fqn.to_string(),
            ep: ep.to_string(),
            path: path_name.to_string(),
            service: service_fqn.to_string(),
            transport_ms,
            transport_from,
            blocking,
            continues: false,
            on_route: true,
            wait_ms: if blocking {
                2.0 * transport_ms + response_ms
            } else {
                0.0
            },
        }
    }

    /// The paths of `node_fqn` that read its sampled subscription `ep`
    /// (design issue 65): where a reaction that reached the node as a READ,
    /// not as a trigger, goes next. The ones whose `reads:` names it, else
    /// the node's timer paths.
    fn reading_paths<'a>(node_fqn: &str, ep: &str, cx: &WalkCtx<'a>) -> Vec<&'a ResolvedNodePath> {
        // A selector read carries no content, so no reaction goes on
        // through it (register K56).
        let names = cx.graph.paths_reading_content(node_fqn, ep);
        cx.node_paths
            .iter()
            .filter(|p| p.node_fqn == node_fqn && names.contains(&p.path_name))
            .collect()
    }

    /// The paths of `node_fqn` that run on its own clock: where a request
    /// the server latches goes next.
    fn timer_paths<'a>(
        node_fqn: &str,
        node_paths: &'a [ResolvedNodePath],
    ) -> Vec<&'a ResolvedNodePath> {
        node_paths
            .iter()
            .filter(|p| {
                p.node_fqn == node_fqn
                    && matches!(
                        p.path.effective_trigger(),
                        ros_launch_manifest_types::EffectiveTrigger::Timer { .. }
                    )
            })
            .collect()
    }

    /// The topic half of the walk. `at_guard` is the walk's first step,
    /// where only a subscriber with a `fault_reaction` moves.
    fn from_topic(
        topic_fqn: &str,
        at_guard: bool,
        commanded: bool,
        cx: &WalkCtx<'_>,
        lap: &mut Lap,
    ) -> Option<ReactionWalk> {
        let key = (topic_fqn.to_string(), at_guard, commanded);
        if let Some(done) = lap.topics.get(&key) {
            return done.clone();
        }
        let w = from_topic_walk(topic_fqn, at_guard, commanded, cx, lap);
        lap.topics.insert(key, w.clone());
        w
    }

    fn from_topic_walk(
        topic_fqn: &str,
        at_guard: bool,
        commanded: bool,
        cx: &WalkCtx<'_>,
        lap: &mut Lap,
    ) -> Option<ReactionWalk> {
        let node_paths = cx.node_paths;
        let topic = cx.topics.get(topic_fqn)?;
        let mut best: Option<ReactionWalk> = None;
        for sub_ref in &topic.subscribers {
            let Some((node_fqn, ep)) = split_endpoint_ref_for_check(sub_ref) else {
                continue;
            };
            let props = cx
                .graph
                .nodes
                .get(&node_fqn)
                .and_then(|n| n.subscribers.get(&ep));
            // Which paths of this node carry the reaction onward?
            // An event chain's walk (`fewest_reads`) honours a subscriber's
            // `fault_reaction` only at the chain's own input: a chain that
            // starts at a guarded topic is that guard's reaction (the MRM
            // levels' chains). Further on, a `fault_reaction` is the branch a
            // fault takes, and the chain's data goes on by the ordinary rules,
            // through the paths the message triggers or the cache it fills
            // (autoware-contract #121: the MRM request reaches the handler's
            // state publisher through its sampled availability, whose fault
            // reaction is the decision path).
            let ov = props.and_then(|p| p.on_violation.as_ref()).filter(|_| {
                at_guard || !cx.fewest_reads || cx.starts.iter().any(|s| s == topic_fqn)
            });
            let at_reaction_start =
                at_guard || (cx.fewest_reads && cx.starts.iter().any(|s| s == topic_fqn));
            // Where the fault is on this input, a named reaction that no
            // fault starts (`reaction-unreachable`, rlm K34/K46) is no route:
            // charged as an ordinary hop it would print a reaction time
            // beside the error that nothing realizes. Past the guard a
            // message does arrive, so only how the path starts matters.
            let facts = ov.zip(props).map(|(ov, props)| {
                let mut f = reaction_facts(cx.graph, &node_fqn, &ep, props, ov);
                if !at_reaction_start {
                    f.silent = false;
                }
                f
            });
            let hop_paths: Vec<&ResolvedNodePath> = match ov {
                Some(ov) => node_paths
                    .iter()
                    .filter(|p| p.node_fqn == node_fqn && p.path_name == ov.reaction)
                    .filter(|p| {
                        !at_reaction_start
                            || facts.is_none_or(|f| {
                            ros_launch_manifest_types::consequence::reaction_start(&p.path, &ep, f)
                                != ros_launch_manifest_types::consequence::ReactionStart::Unreachable
                        })
                    })
                    .collect(),
                None if !at_guard => node_paths
                    .iter()
                    .filter(|p| {
                        p.node_fqn == node_fqn
                            && matches!(
                                p.path.effective_trigger(),
                                ros_launch_manifest_types::EffectiveTrigger::Input(ref eps)
                                    if eps.contains(&ep)
                            )
                    })
                    .collect(),
                None => Vec::new(),
            };
            // A `state: true` subscriber past the guard triggers nothing: the
            // node caches the message and its timer reads it. That is a
            // sampling hop, the same one a latched request makes.
            //
            // At the guard, a reaction that is a timer path (a watchdog,
            // rlm K34) is released by its next tick, not by the message:
            // the first hop is a sampling hop too, charged its period and
            // jitter (`consequence::reaction_start`'s `Polled`). A reaction
            // that reads the input (rlm v0.3.61, K42, autoware-contract
            // #123) is released by its own trigger: the hop is charged the
            // reader's read wait (`path_onward` on a sampled input path).
            //
            // An event chain that starts at a guarded topic is that guard's
            // reaction, so its first hop is charged the same way
            // (autoware-contract #33: `system.gate_heartbeat_stop` was judged
            // on the heartbeat timer's 100 ms latency alone, without the tick
            // it waits for).
            // Past the guard too: the message arrives, and a timer path
            // named as the reaction takes it on at its next tick, which is
            // a sampling hop (it used to be charged its `max_latency` alone).
            let polled_reaction = ov.is_some()
                && !hop_paths.is_empty()
                && hop_paths.iter().all(|p| {
                    matches!(
                        ros_launch_manifest_types::consequence::reaction_start(
                            &p.path,
                            &ep,
                            facts.expect("a reaction is named"),
                        ),
                        ros_launch_manifest_types::consequence::ReactionStart::Polled { .. }
                            | ros_launch_manifest_types::consequence::ReactionStart::Read
                    )
                });
            let cached = !at_guard
                && !commanded
                && ov.is_none()
                && props.is_some_and(|p| p.state == Some(true));
            // A sampled subscription that also triggers a path (an rclcpp
            // callback that stores the message, `sampled-triggering`): the
            // triggered path runs once per message, and the paths that read
            // the cache it fills take the data on at their next release.
            // Both are routes; the triggered one alone used to be walked.
            if cached && !hop_paths.is_empty() {
                let readers: Vec<&ResolvedNodePath> = reading_paths(&node_fqn, &ep, cx)
                    .into_iter()
                    .filter(|r| !hop_paths.iter().any(|h| h.path_name == r.path_name))
                    .collect();
                if let Some(read) = advance(&node_fqn, readers, true, commanded, cx, lap) {
                    keep_by(&mut best, read, cx.fewest_reads);
                }
            }
            let (hop_paths, sampled) = if hop_paths.is_empty() && cached {
                (reading_paths(&node_fqn, &ep, cx), true)
            } else {
                (hop_paths, polled_reaction)
            };
            let Some(mut candidate) = advance(&node_fqn, hop_paths, sampled, commanded, cx, lap)
            else {
                continue;
            };
            // Phase 85 I1: the guard edge. Only at the guard: past it the
            // walk charges path latencies and clocks, as before.
            if at_guard {
                // The subscriber's own transport (its link's, when it names
                // one): since rlm v0.3.15 the only place a transport is
                // stated.
                let own = props.and_then(|p| p.max_transport.ms());
                if let Some(ms) = own.filter(|ms| *ms > 0.0) {
                    let from = "sub";
                    candidate.route_ms += ms;
                    candidate.link = Some(GuardLink {
                        sub_ref: sub_ref.clone(),
                        ms,
                        from,
                        topic: topic_fqn.to_string(),
                        named: props.and_then(|p| p.link.clone()),
                        source: props
                            .and_then(|p| p.max_transport.as_ref())
                            .and_then(|b| b.source.as_ref())
                            .map(|s| s.kind.as_str().to_string()),
                    });
                }
            }
            keep_by(&mut best, candidate, cx.fewest_reads);
        }
        best
    }

    /// The service half of the walk: the servers of a called service take the
    /// reaction on through whichever of their paths the request triggers.
    ///
    /// A server declares no `fault_reaction` (`srv:` takes `max_response` and
    /// nothing else), so the rule is the one the topic side applies past the
    /// guard: a path whose trigger names this endpoint. A server with no such
    /// path latches the request and acts on its own timer, so the walk goes
    /// on through that timer as a sampling hop, exactly as it does past a
    /// `state: true` subscriber: in both cases the reaction stops being a
    /// message and starts waiting for a clock, and the wait is one period.
    fn from_service(
        service_fqn: &str,
        commanded: bool,
        cx: &WalkCtx<'_>,
        lap: &mut Lap,
    ) -> Option<ReactionWalk> {
        let key = (service_fqn.to_string(), commanded);
        if let Some(done) = lap.services.get(&key) {
            return done.clone();
        }
        let service = cx.services.get(service_fqn)?;
        let mut best: Option<ReactionWalk> = None;
        for server_ref in &service.servers {
            let Some((node_fqn, ep)) = split_endpoint_ref_for_check(server_ref) else {
                continue;
            };
            let hop_paths: Vec<&ResolvedNodePath> = cx
                .node_paths
                .iter()
                .filter(|p| {
                    p.node_fqn == node_fqn
                        && matches!(
                            p.path.effective_trigger(),
                            ros_launch_manifest_types::EffectiveTrigger::Input(ref eps)
                                if eps.contains(&ep)
                        )
                })
                .collect();
            let (hop_paths, sampled) = if hop_paths.is_empty() && !commanded {
                (timer_paths(&node_fqn, cx.node_paths), true)
            } else {
                (hop_paths, false)
            };
            if let Some(candidate) = advance(&node_fqn, hop_paths, sampled, commanded, cx, lap) {
                keep_by(&mut best, candidate, cx.fewest_reads);
            }
        }
        lap.services.insert(key, best.clone());
        best
    }

    let start_names: &[String] = match &start {
        WalkStart::Guards(g) | WalkStart::Topics(g) => g,
        WalkStart::Path(..) => &[],
    };
    let cx = WalkCtx {
        sinks,
        foreign,
        starts: start_names,
        fewest_reads,
        topics,
        services,
        node_paths,
        graph,
    };
    let mut lap = Lap::default();
    let (starts, at_guard) = match start {
        WalkStart::Guards(g) => (g, true),
        WalkStart::Topics(t) => (t, false),
        WalkStart::Path(node, path) => {
            let hop_paths: Vec<&ResolvedNodePath> = node_paths
                .iter()
                .filter(|p| p.node_fqn == node && p.path_name == path)
                .collect();
            let best = advance(node, hop_paths, false, false, &cx, &mut lap);
            return best.map(|w| lap.onto(w));
        }
    };
    let mut best: Option<ReactionWalk> = None;
    for g in starts {
        // An event chain whose input names a service (rlm v0.3.59,
        // autoware-contract #121) starts at the server's take of the
        // request: the walk goes on from the paths the request triggers, as
        // a reaction that crosses the call does, and charges no request leg.
        let w = if !at_guard && !topics.contains_key(g) && services.contains_key(g) {
            from_service(g, false, &cx, &mut lap)
        } else {
            from_topic(g, at_guard, false, &cx, &mut lap)
        };
        if let Some(w) = w {
            keep_by(&mut best, w, cx.fewest_reads);
        }
    }
    best.map(|w| lap.onto(w))
}

/// `reaction-cycle` (info, #23): a reaction route the checker charged met a
/// cycle, which the walk followed once and did not go round again. Info, not
/// a warning: a loop closed by a state edge or a latched request is legal
/// (`causal-dag` accepts it), and with the walk cut the route charged is a
/// route some fault can take, so nothing is wrong with the number. It is
/// said because the loop lengthens the route by up to one lap, and the
/// author may not mean the reaction to depend on its own output. Reported
/// once per cycle, at its first path: the message names no hazard, so the
/// diagnostics' de-duplication folds every walk that meets it.
fn note_reaction_cycles(walk: Option<&ReactionWalk>, diags: &mut Vec<Diagnostic>) {
    for c in walk.into_iter().flat_map(|w| w.cycles.iter()) {
        let first = c.split(" -> ").next().unwrap_or_default();
        let path = match first.rsplit_once('/') {
            Some((node, p)) => format!("nodes.{node}.paths.{p}"),
            None => String::new(),
        };
        diags.push(Diagnostic {
            rule_id: "reaction-cycle".to_string(),
            severity: Severity::Info,
            message: format!(
                "a reaction route meets a cycle, {c}: a state edge or a latched request lets \
                 the reaction reach a path already on its way. The walk takes each path once \
                 on a branch, so the route holds at most one lap of it; if no reaction should \
                 run round this loop, break it (the path that closes it need not read the \
                 output it leads back to)"
            ),
            path,
            span: None,
        });
    }
}

/// The paths on the reaction walk's current branch, and the cycles it met
/// (#23).
///
/// It also holds what the walk has already found from each state
/// (autoware-contract #78): a route was enumerated once per way of reaching
/// it, so a ladder of K diamonds cost 2^K. A state is walked once; a cycle
/// is cut where the walk first meets it, so a state reached first inside a
/// cycle keeps the routes found from there.
#[derive(Default)]
struct Lap {
    branch: Vec<(String, String)>,
    cycles: BTreeSet<String>,
    /// `(node, path, sampled, commanded)` to the route onward from that
    /// path.
    paths: HashMap<(String, String, bool, bool), Option<ReactionWalk>>,
    /// `(topic, at the guard, commanded)` to the route onward from it.
    topics: HashMap<(String, bool, bool), Option<ReactionWalk>>,
    /// `(service, commanded)` to the route onward from its servers.
    services: HashMap<(String, bool), Option<ReactionWalk>>,
}

impl Lap {
    /// Is `node/path` already on this branch? If so, record the lap from
    /// its first visit, rotated to start at its smallest path so the same
    /// cycle entered elsewhere reads the same.
    fn meets(&mut self, node: &str, path: &str) -> bool {
        let Some(i) = self.branch.iter().position(|(n, p)| n == node && p == path) else {
            return false;
        };
        let mut ring: Vec<String> = self.branch[i..]
            .iter()
            .map(|(n, p)| format!("{n}/{p}"))
            .collect();
        let start = ring
            .iter()
            .enumerate()
            .min_by(|a, b| a.1.cmp(b.1))
            .map_or(0, |(j, _)| j);
        ring.rotate_left(start);
        ring.push(ring[0].clone());
        self.cycles.insert(ring.join(" -> "));
        true
    }

    /// The walk, carrying every cycle met on any branch.
    fn onto(self, mut w: ReactionWalk) -> ReactionWalk {
        w.cycles.extend(self.cycles);
        w
    }
}

/// What the calls a rung's route crosses make of its route (phase 95).
pub(crate) struct CallVerdict {
    /// The route: the success branch (the walk's) or the worst failure
    /// branch, whichever is longer.
    pub(crate) route_ms: f64,
    /// How the calls were charged, for `--explain`; empty when the route
    /// crosses none.
    pub(crate) note: String,
    /// The stated budgets the failure branch that governs contains.
    pub(crate) terms: Vec<TermKey>,
    /// The failure branch, when it governs: `2000.00 ms timeout
    /// (cli.operate) + 188.33 ms emergency_stop route`.
    pub(crate) governing: Option<String>,
    /// Each judged client's reaction route after its last attempt, as
    /// (`<node FQN>/<endpoint>`, ms), for [`ManifestIndex::call_reaction_routes`].
    pub(crate) reaction_routes: Vec<(String, f64)>,
}

/// The rung a call's route is judged on, for [`judge_calls`].
pub(crate) struct CallRung<'a> {
    pub(crate) h: &'a ResolvedHazard,
    pub(crate) rung: &'a str,
    /// The hazard's ladder, top first, and this rung's place in it.
    pub(crate) rungs: &'a [(String, String)],
    pub(crate) idx: usize,
    pub(crate) after_deadline: bool,
}

/// The rung of a hazard's route that a call's failure falls to (phase 95):
/// a mode of the hazard's scope (its `reaction:` scope path), or a scope
/// path. Its route is walked from the guards, as the rung's own is, so the
/// failure branch is `wait + that route` and the prefix to the client is
/// counted once.
fn fallback_route(
    index: &ManifestIndex,
    graph: &super::manifest_graph::GlobalDataflowGraph,
    h: &ResolvedHazard,
    target: &str,
    after_deadline: bool,
) -> Option<(f64, Vec<TermKey>)> {
    let path_name = index
        .modes
        .iter()
        .find(|m| m.scope_id == h.scope_id && m.name == target)
        .map_or(Some(target.to_string()), |m| m.decl.reaction.clone())?;
    let sp = reaction_chain(index, &index.scope_paths, h.scope_id, &path_name)?;
    let guards: Vec<String> = h.guards.iter().flat_map(|g| g.members.clone()).collect();
    let sinks: HashSet<&str> = sp.output_topics.iter().map(String::as_str).collect();
    match walk_reaction(
        &guards,
        &sinks,
        &index.topics,
        &index.services,
        &index.node_paths,
        graph,
    ) {
        Some(w) => Some((
            w.charged(after_deadline).0,
            walk_keys(index, &w, after_deadline),
        )),
        None => sp.path.max_latency.ms().map(|ms| {
            (
                ms,
                vec![(sp.scope_id, format!("event_chains.{path_name}.max_latency"))],
            )
        }),
    }
}

/// The supervised budget on `w` that bounds the effect of `call` (phase
/// 95), when there is one: the settle of the safe state the route reaches,
/// or a node path's `max_latency` at or after the client's hop. A
/// supervised budget BEFORE the call watches the request go out, not its
/// effect.
fn supervised_effect(index: &ManifestIndex, w: &ReactionWalk, call: &CallCross) -> Option<String> {
    if let Some(at) = &w.settle
        && at.ss.settle_supervise.is_some()
    {
        return Some(format!("{}/{} safe_state.settle", at.node, at.path));
    }
    let start = w
        .hops
        .iter()
        .position(|hop| hop.node == call.node && hop.path == call.path)?;
    let from = if call.continues { start } else { start + 1 };
    w.hops.iter().skip(from).find_map(|hop| {
        index
            .node_paths
            .iter()
            .find(|p| p.node_fqn == hop.node && p.path_name == hop.path)
            .filter(|p| p.path.max_latency.supervise().is_some())
            .map(|_| format!("{}/{} max_latency", hop.node, hop.path))
    })
}

/// Phase 95: judge every call a rung's route crosses, and charge the route
/// the worse of each call's success and failure branches.
///
/// - success: the walk's own number (the request leg, and for a blocking
///   call whose route continues at the client the wait);
/// - failure: `timeout x attempts + backoff x (attempts - 1)` + the route of
///   the rung `on_timeout` falls to, walked from the guards;
/// - a rung whose effect is supervised takes no failure branch at the call:
///   its failure case is the supervisor's, which `supervised-fit` computes.
///
/// The rules (`call-unbounded`, `call-unbounded-mrc`, `call-retry-not-idempotent`,
/// `call-retry-unbounded`, `call-late-effect`, `call-rejected-unhandled`,
/// `call-deadlock`) judge only calls on a reaction route: a startup call, a
/// parameter client or a map loader is never walked, so never judged.
pub(crate) fn judge_calls(
    index: &ManifestIndex,
    graph: &super::manifest_graph::GlobalDataflowGraph,
    r: &CallRung<'_>,
    w: &ReactionWalk,
    success_ms: f64,
    diags: &mut Vec<Diagnostic>,
    charged: &mut BTreeSet<String>,
) -> CallVerdict {
    let mut verdict = CallVerdict {
        route_ms: success_ms,
        note: String::new(),
        terms: Vec::new(),
        governing: None,
        reaction_routes: Vec::new(),
    };
    if w.calls.is_empty() {
        return verdict;
    }
    // One judgement per client: a blocking call reached on both its service
    // branch and a branch continuing at the client is one call.
    let mut calls: Vec<CallCross> = Vec::new();
    for c in &w.calls {
        match calls.iter_mut().find(|x| x.client_ref() == c.client_ref()) {
            Some(x) => {
                x.continues |= c.continues;
                x.on_route |= c.on_route;
            }
            None => calls.push(c.clone()),
        }
    }
    let h = r.h;
    let mut notes: Vec<String> = Vec::new();
    let mut worst_failure: Option<(f64, Vec<TermKey>, String)> = None;
    for c in &calls {
        if c.on_route && c.transport_from == "cli" {
            charged.insert(format!("cli:{}", c.client_ref()));
        }
        let cnode = super::value_rules::contract_node(index, &c.node);
        let (key, site_) = match cnode {
            Some((scope, name, _)) => {
                let k = format!("nodes.{name}.cli.{}", c.ep);
                let s = super::value_rules::site(index, scope, &k);
                (k, s)
            }
            None => (
                format!("services.{}", c.service),
                super::value_rules::site(index, h.scope_id, &format!("hazards.{}", h.name)),
            ),
        };
        let label = match cnode {
            Some((_, name, _)) => format!("{name}.cli.{}", c.ep),
            None => c.client_ref(),
        };
        let props = graph.nodes.get(&c.node).and_then(|n| n.clients.get(&c.ep));
        let timeout = props.and_then(|p| p.timeout.as_ref());
        let on_timeout = props.and_then(|p| p.on_timeout.as_ref());
        let on_rejected = props.and_then(|p| p.on_rejected.as_deref());
        let servers: Vec<(String, Option<&ros_launch_manifest_types::SrvEndpointProps>)> = index
            .services
            .get(&c.service)
            .map(|s| {
                s.servers
                    .iter()
                    .map(|sr| {
                        let p = split_endpoint_ref_for_check(sr).and_then(|(n, e)| {
                            graph.nodes.get(&n).and_then(|nn| nn.servers.get(&e))
                        });
                        (sr.clone(), p)
                    })
                    .collect()
            })
            .unwrap_or_default();
        let supervised = supervised_effect(index, w, c);
        let head = format!(
            "{site_}: hazard '{}', degradation level '{}': the reaction route crosses {} ({label})",
            h.name, r.rung, c.service
        );
        let mut push = |rule: &str, severity: Severity, message: String| {
            diags.push(Diagnostic {
                rule_id: rule.to_string(),
                severity,
                message,
                path: key.clone(),
                span: None,
            });
        };
        // The retry is judged wherever the call is walked: a retry that is
        // unsound stays unsound under a supervisor.
        let mut retry_bounded = true;
        if let Some(ot) = on_timeout
            && let Some(retry) = &ot.retry
        {
            if retry.attempts.is_none() || ot.reaction.is_none() {
                retry_bounded = false;
                let missing = match (retry.attempts.is_none(), ot.reaction.is_none()) {
                    (true, true) => "no `attempts` and no `then:`",
                    (true, false) => "no `attempts`",
                    _ => "no `then:`",
                };
                push(
                    "call-retry-unbounded",
                    Severity::Error,
                    format!(
                        "{head}, whose `on_timeout.retry` states {missing}: the client may ask \
                         again forever, so the failure branch never ends. State the tries in \
                         all (`attempts`) and what the code does after the last one (`then: {{ \
                         reaction }}`)"
                    ),
                );
            }
            let unlicensed: Vec<&str> = servers
                .iter()
                .filter(|(_, p)| p.and_then(|p| p.idempotent) != Some(true))
                .map(|(r, _)| r.as_str())
                .collect();
            if servers.is_empty() || !unlicensed.is_empty() {
                let who = if servers.is_empty() {
                    "no server of it is declared".to_string()
                } else {
                    format!(
                        "its server {} does not declare `idempotent: true`",
                        unlicensed.join(", ")
                    )
                };
                push(
                    "call-retry-not-idempotent",
                    Severity::Error,
                    format!(
                        "{head}, and its `on_timeout` retries, but {who}: a retry after a lost \
                         RESPONSE runs the operation twice. Declare the server `idempotent: \
                         true` if a repeated request has the effect of one, or do not retry"
                    ),
                );
            }
        }
        if let Some(ot) = on_timeout
            && let Some(target) = ot.reaction.as_deref()
        {
            let lower = r
                .rungs
                .iter()
                .skip(r.idx + 1)
                .any(|(m, p)| m == target || p == target);
            let stale = servers
                .iter()
                .any(|(_, p)| p.is_some_and(|p| p.stale_after.is_some()));
            if !lower && !stale {
                push(
                    "call-late-effect",
                    Severity::Warning,
                    format!(
                        "{head}, whose `on_timeout` falls to '{target}', which is not a lower \
                         level of this hazard's fallback sequence, and no server declares \
                         `stale_after:`: a request the client gave up on may still act after the \
                         fallback has started, and two reactions then act at once. Fall to a \
                         level below \
                         this one (a stronger reaction supersedes a late weaker one), or have \
                         the server refuse stale requests (`srv.<e>.stale_after`)"
                    ),
                );
            }
        }
        if c.blocking
            && graph
                .nodes
                .get(&c.node)
                .is_some_and(|n| n.concurrency.is_none())
        {
            push(
                "call-deadlock",
                Severity::Warning,
                format!(
                    "{head}, a blocking call from {}/{} on a node that declares no \
                     `concurrency:`: every callback of the node then serialises, so the \
                     response can only be taken by the callback that is waiting for it -- a \
                     deadlock, unless the wait spins an executor of its own, which the contract \
                     cannot see. A multi-threaded executor does not prevent it: the default \
                     callback group is mutually exclusive. Declare `concurrency:` putting the \
                     client's callback in a group of its own, or make the call `async`",
                    c.node, c.path
                ),
            );
        }
        if let Some(sv) = &supervised {
            notes.push(format!(
                "call {} -> {}: no failure branch, the level's effect is supervised ({sv})",
                c.client_ref(),
                c.service
            ));
            continue;
        }
        if c.blocking && c.continues && on_rejected.is_none() {
            push(
                "call-rejected-unhandled",
                Severity::Warning,
                format!(
                    "{head}, a blocking call after which the route continues at the client, \
                     and no `on_rejected:`: a server that answers `success: false` leaves the \
                     client carrying on with no effect behind it. State what the code does on \
                     a refusal (`on_rejected: {{ reaction }}`), or supervise the level's effect"
                ),
            );
        }
        let (Some(t), Some(ot)) = (timeout, on_timeout) else {
            let missing = match (timeout.is_none(), on_timeout.is_none()) {
                (true, true) => "no `timeout:` and no `on_timeout:`",
                (true, false) => "no `timeout:`",
                _ => "no `on_timeout:`",
            };
            // Phase 95 decision 5: an error where a stated wait can bound
            // the call, because the rung has a lower rung for `on_timeout:`
            // to fall to. On the floor nothing lower exists, so no timeout
            // bounds it: a warning that names the two fixes that can
            // (a supervised effect, a guard on the floor's output), which a
            // contract may acknowledge. `--strict` leaves the floor's a
            // warning for that reason.
            let floor = r.idx + 1 >= r.rungs.len();
            if floor {
                push(
                    "call-unbounded-mrc",
                    Severity::Warning,
                    format!(
                        "{head} with {missing}, and no supervised effect. This is the minimal \
                         risk condition: it has no lower level, so `on_timeout:` has nothing to \
                         fall to and no timeout can bound the call. Supervise its effect \
                         (`safe_state.settle: {{ ..., supervise }}`), or guard the minimal risk \
                         condition's output so a stalled call is detected"
                    ),
                );
            } else {
                push(
                    "call-unbounded",
                    Severity::Error,
                    format!(
                        "{head} with {missing}, and no supervised level: a call in stock ROS 2 \
                         can wait forever (no server, a server that dies, a lost request or \
                         response), so this route is a number the system may never meet. \
                         State how long the client waits and what it does then (`timeout:` + \
                         `on_timeout:` falling to a lower level), or supervise the level's \
                         effect (`safe_state.settle: {{ ..., supervise }}`)"
                    ),
                );
            }
            notes.push(format!(
                "call {} -> {}: UNBOUNDED ({missing}, not supervised)",
                c.client_ref(),
                c.service
            ));
            continue;
        };
        let Some(timeout_ms) = t.ms() else {
            notes.push(format!(
                "call {} -> {}: failure branch unknown (`timeout: {}` has no value)",
                c.client_ref(),
                c.service,
                t.read.as_deref().unwrap_or("?")
            ));
            continue;
        };
        let (Some(attempts), Some(target), true) =
            (ot.attempts(), ot.reaction.as_deref(), retry_bounded)
        else {
            notes.push(format!(
                "call {} -> {}: failure branch unbounded (the retry has no bound)",
                c.client_ref(),
                c.service
            ));
            continue;
        };
        let backoff = ot
            .retry
            .as_ref()
            .and_then(|r| r.backoff)
            .map_or(0.0, |d| d.as_millis_f64());
        let wait = timeout_ms * f64::from(attempts) + backoff * f64::from(attempts - 1);
        let Some((fallback_ms, fallback_terms)) =
            fallback_route(index, graph, h, target, r.after_deadline)
        else {
            push(
                "reaction-unreachable",
                Severity::Error,
                format!(
                    "{head}, whose `on_timeout` falls to '{target}', which is neither a mode \
                     nor an event chain of the hazard's scope with a route: the failure branch \
                     reaches no safe state"
                ),
            );
            continue;
        };
        verdict
            .reaction_routes
            .push((format!("{}/{}", c.node, c.ep), fallback_ms));
        let failure = wait + fallback_ms;
        let retries = if attempts > 1 {
            format!(
                " x {attempts} attempts{}",
                if backoff > 0.0 {
                    format!(" + {:.2} ms backoff x {}", backoff, attempts - 1)
                } else {
                    String::new()
                }
            )
        } else {
            String::new()
        };
        let terms_text = format!(
            "{timeout_ms:.2} ms timeout (cli.{}){retries} + {fallback_ms:.2} ms {target} route",
            c.ep
        );
        notes.push(format!(
            "call {} -> {}: failure = {terms_text} = {failure:.2} ms",
            c.client_ref(),
            c.service,
        ));
        if worst_failure.as_ref().is_none_or(|(f, _, _)| failure > *f) {
            worst_failure = Some((failure, fallback_terms, terms_text));
        }
    }
    if let Some((failure, terms, text)) = worst_failure
        && failure > verdict.route_ms
    {
        verdict.governing = Some(text);
        notes.push(format!(
            "route = the failure branch {failure:.2} ms (success {:.2} ms)",
            verdict.route_ms
        ));
        verdict.route_ms = failure;
        verdict.terms = terms;
    }
    verdict.note = notes.join("; ");
    verdict
}

/// `level-within` (rlm v0.3.18, #6): a level's row past its own deadline.
fn level_within(
    diags: &mut Vec<Diagnostic>,
    site: &str,
    hazard: &str,
    level: &str,
    total: f64,
    within: f64,
    path: &str,
) {
    if total > within {
        diags.push(Diagnostic {
            rule_id: "level-within".to_string(),
            severity: Severity::Error,
            message: format!(
                "{site}: hazard '{hazard}': level '{level}' is entered {total:.2}ms after the \
                 fault (detection + the levels waited above + its route + its settle), past \
                 its own deadline `within: {within:.2}ms` by {:.2}ms",
                total - within
            ),
            path: path.to_string(),
            span: None,
        });
    }
}

/// Resolve a hazard's `reaction:` to the ladder of `(mode, scope path)`
/// rungs it selects, ending at the terminal one (phase 75).
///
/// A reaction naming a scope path is a ONE-RUNG ladder — phase 71's form,
/// unchanged. A reaction naming a mode walks its `fallback` in order; every
/// rung must carry its own `reaction:` path, and the last must require
/// nothing the hazard can take away, or there is no floor.
#[allow(clippy::type_complexity)]
fn resolve_ladder(
    h: &ResolvedHazard,
    reaction_name: &str,
    modes: &[ResolvedMode],
    removed: &std::collections::BTreeSet<String>,
    diags: &mut Vec<Diagnostic>,
    at: &str,
) -> Option<(Vec<(String, String)>, String)> {
    let mode_of = |name: &str| {
        modes
            .iter()
            .find(|m| m.scope_id == h.scope_id && m.name == name)
    };
    let rk = h.decl.entry_key();
    let Some(top) = mode_of(reaction_name) else {
        // `leaves:` naming no mode is `leaves-unknown-mode` (reported once,
        // by `check_spellings`); it is never read as a path.
        if h.decl.enters.is_some() {
            return None;
        }
        // Not a mode: the reaction is a scope path, one rung.
        return Some((
            vec![(reaction_name.to_string(), reaction_name.to_string())],
            reaction_name.to_string(),
        ));
    };
    let mut rungs: Vec<(String, String)> = Vec::new();
    let mut last_requires: Vec<String> = Vec::new();
    for name in &top.decl.fallback {
        let Some(m) = mode_of(name) else {
            diags.push(Diagnostic {
                rule_id: "reaction-unreachable".to_string(),
                severity: Severity::Error,
                message: format!(
                    "hazard '{}': mode '{reaction_name}' falls back to '{name}', which is not a \
                     mode in its scope",
                    h.name
                ),
                path: format!("{at}.{rk}"),
                span: None,
            });
            return None;
        };
        let Some(path) = &m.decl.reaction else {
            diags.push(Diagnostic {
                rule_id: "reaction-unreachable".to_string(),
                severity: Severity::Error,
                message: format!(
                    "hazard '{}': fallback level '{name}' declares no `reaction:` path, so falling \
                     to it reaches no safe state",
                    h.name
                ),
                path: format!("{at}.{rk}"),
                span: None,
            });
            return None;
        };
        rungs.push((name.clone(), path.clone()));
        last_requires = m.decl.requires.clone();
    }
    let Some((_, terminal)) = rungs.last().cloned() else {
        diags.push(Diagnostic {
            rule_id: "fallback-without-mrc".to_string(),
            severity: Severity::Error,
            message: format!(
                "hazard '{}': mode '{reaction_name}' has no `fallback:` sequence, so losing it \
                 reaches no safe state",
                h.name
            ),
            path: format!("{at}.{rk}"),
            span: None,
        });
        return None;
    };
    // The minimal risk condition must survive the fault. A last level that
    // requires anything this hazard guards is not one: losing the guard
    // takes the whole fallback sequence with it.
    let guarded: HashSet<&str> = h
        .guards
        .iter()
        .flat_map(|g| g.members.iter().map(String::as_str))
        .collect();
    let named: HashSet<&str> = h
        .decl
        .monitors
        .iter()
        .flat_map(|g| g.members.iter().map(String::as_str))
        .collect();
    // Phase 83: or a function the fault removes by its class -- a value
    // function on the guard topic is gone under `reported` as well as under
    // silence, and a plain one under silence.
    let doomed: Vec<&str> = last_requires
        .iter()
        .map(String::as_str)
        .filter(|r| guarded.contains(r) || named.contains(r) || removed.contains(*r))
        .collect();
    if !doomed.is_empty() {
        diags.push(Diagnostic {
            rule_id: "fallback-without-mrc".to_string(),
            severity: Severity::Error,
            message: format!(
                "hazard '{}': the last fallback level requires {doomed:?}, which this hazard's \
                 own guards can take away — there is no minimal risk condition. The last level \
                 of a fallback sequence must require nothing the fault can remove",
                h.name
            ),
            path: format!("{at}.{rk}"),
            span: None,
        });
    }
    Some((rungs, terminal))
}

/// Phase 71 rules. Everything numeric here is DERIVED from facts the contract
/// already carries; the only authored number is the hazard's `ftti`.
/// A windowed rung a hazard waits out on its way down the ladder (phase 83),
/// and who notices its deadline (phase 84).
struct WaitedWindow {
    rung: String,
    /// The rung's own route to its output: the request goes on after it.
    route_ms: f64,
    window_ms: f64,
    /// The least time (a dwell range's `min`, rlm v0.3.18); `window_ms` is
    /// what is charged (its `max`).
    least_ms: f64,
    /// The node the window's `param:` names: the one that enforces it.
    owner: Option<String>,
    /// The owner's slowest timer path that publishes the rung's output,
    /// `(path, period)`: the clock the owner reads the deadline on.
    notice: Option<Notice>,
    /// The window's row in `budgets`, so its note can name where the notice
    /// is charged once a rung below is walked.
    row: usize,
    noted: bool,
    /// The stated budgets inside `route_ms + window_ms` (phase 10 B7).
    terms: Vec<TermKey>,
    /// The rung's site and output topics, for the warning that its owner's
    /// notice is undeclared: given once a rung below is walked, because a
    /// timer path of the owner that reaches the rung below declares it
    /// (#20).
    site: String,
    outputs: Vec<String>,
}

/// The clock a window's owner reads the deadline on (phase 84): its timer
/// path, the period, and the timer's release jitter (phase 85 D1). The
/// deadline is noticed up to `period + jitter` after it passes.
#[derive(Clone)]
struct Notice {
    path: String,
    period_ms: f64,
    jitter_ms: f64,
}

impl Notice {
    fn ms(&self) -> f64 {
        self.period_ms + self.jitter_ms
    }
}

impl std::fmt::Display for Notice {
    /// `its 100.00ms timer ('on_timer')`, plus `released up to 18.00ms late`
    /// when the timer states a jitter.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "its {:.2}ms timer ('{}')", self.period_ms, self.path)?;
        if self.jitter_ms > 0.0 {
            write!(f, " released up to {:.2}ms late", self.jitter_ms)?;
        }
        Ok(())
    }
}

/// The owner's slowest timer path that publishes one of `outputs` (phase
/// 84), slowest by period + release jitter (phase 85 D1). A node that holds
/// a rung on its tick publishes the rung's output there, and reads the
/// deadline on the same tick.
fn owner_notice(
    owner: &str,
    outputs: &[String],
    topics: &BTreeMap<String, ResolvedTopic>,
    node_paths: &[ResolvedNodePath],
) -> Option<Notice> {
    node_paths
        .iter()
        .filter(|p| p.node_fqn == owner)
        .filter_map(|p| match p.path.effective_trigger() {
            ros_launch_manifest_types::EffectiveTrigger::Timer { rate_hz } if rate_hz > 0.0 => {
                let publishes = p.path.output.iter().any(|ep| {
                    let r = format!("{owner}/{ep}");
                    outputs
                        .iter()
                        .any(|t| topics.get(t).is_some_and(|tp| tp.publishers.contains(&r)))
                });
                publishes.then(|| Notice {
                    path: p.path_name.clone(),
                    period_ms: 1000.0 / rate_hz,
                    jitter_ms: p
                        .path
                        .timer_jitter()
                        .and_then(ros_launch_manifest_types::Bound::ms)
                        .unwrap_or(0.0),
                })
            }
            _ => None,
        })
        .fold(None, |acc: Option<Notice>, n| match acc {
            Some(a) if a.ms() >= n.ms() => Some(a),
            _ => Some(n),
        })
}

/// The outputs of a hazard's other degradation levels (autoware-contract
/// #78): every level's output less this level's own.
fn other_levels<'a>(hazard_sinks: &'a HashSet<String>, sinks: &HashSet<&str>) -> HashSet<&'a str> {
    hazard_sinks
        .iter()
        .map(String::as_str)
        .filter(|t| !sinks.contains(t))
        .collect()
}

/// The route below a dwell from its owner's tick (#20): the owner's timer
/// paths that reach `sinks`, each charged one period plus its release
/// jitter on its first hop (the owner reads the deadline on that tick, as
/// on a sampling hop), the longest kept. `None` when no timer path of the
/// owner reaches the sinks.
fn owner_tick_walk(
    owner: &str,
    sinks: &HashSet<&str>,
    foreign: &HashSet<&str>,
    topics: &BTreeMap<String, ResolvedTopic>,
    services: &BTreeMap<String, ResolvedService>,
    node_paths: &[ResolvedNodePath],
    graph: &super::manifest_graph::GlobalDataflowGraph,
) -> Option<ReactionWalk> {
    let mut best: Option<ReactionWalk> = None;
    for p in node_paths.iter().filter(|p| p.node_fqn == owner) {
        let ros_launch_manifest_types::EffectiveTrigger::Timer { rate_hz } =
            p.path.effective_trigger()
        else {
            continue;
        };
        if rate_hz <= 0.0 {
            continue;
        }
        let jitter = p
            .path
            .timer_jitter()
            .and_then(ros_launch_manifest_types::Bound::ms)
            .filter(|j| *j > 0.0);
        let tick = 1000.0 / rate_hz + jitter.unwrap_or(0.0);
        let Some(mut w) = walk_level_at(
            WalkStart::Path(owner, &p.path_name),
            sinks,
            foreign,
            topics,
            services,
            node_paths,
            graph,
        ) else {
            continue;
        };
        let Some(first) = w.hops.first_mut() else {
            continue;
        };
        first.sampling_ms = Some(tick);
        first.jitter_ms = jitter;
        first.ms += tick;
        w.route_ms += tick;
        keep_longest(&mut best, w);
    }
    best
}

/// The route charged to a degradation level below a dwell (#20). The walk
/// from the guards stands when its first hop is the owner of the dwell just
/// above and holds the owner's notice of the deadline (phase 84). Otherwise
/// the level starts where the owner notices the deadline: its tick, then the
/// route from there ([`owner_tick_walk`]), whichever node detected the
/// fault. The flag says the owner's tick route was taken.
#[allow(clippy::too_many_arguments)]
fn route_below_dwell(
    windows: &[WaitedWindow],
    walk: Option<ReactionWalk>,
    sinks: &HashSet<&str>,
    foreign: &HashSet<&str>,
    topics: &BTreeMap<String, ResolvedTopic>,
    services: &BTreeMap<String, ResolvedService>,
    node_paths: &[ResolvedNodePath],
    graph: &super::manifest_graph::GlobalDataflowGraph,
) -> (Option<ReactionWalk>, bool) {
    let Some(owner) = windows
        .last()
        .and_then(|w| w.owner.as_ref().map(|o| (o, w)))
    else {
        return (walk, false);
    };
    let (owner, w) = owner;
    let held = walk.as_ref().and_then(|x| x.hops.first()).is_some_and(|f| {
        &f.node == owner && w.notice.as_ref().is_some_and(|n| f.ms + 1e-9 >= n.ms())
    });
    if held {
        return (walk, false);
    }
    match owner_tick_walk(owner, sinks, foreign, topics, services, node_paths, graph) {
        Some(t) => (Some(t), true),
        None => (walk, false),
    }
}

/// `dwell-expiry` (phase 84): a window is charged up to its DEADLINE, and
/// the rung below is charged its route from there. That is sound only if
/// the route's first hop is the node that enforces the window, charged at
/// least the period of the clock it reads the deadline on -- otherwise the
/// late notice of the deadline is charged nowhere. The check is necessary,
/// not sufficient: the checker sees the hop's latency, not how it divides
/// between the wait for the tick and the call that follows.
///
/// #20: the route below may start at the owner's tick instead
/// ([`route_below_dwell`], `ticked`), whichever node detected the fault;
/// that route charges the tick on its first hop. The error is kept for a
/// route that neither starts at the owner nor can be taken from a timer path
/// of it. The warning that the owner's notice is undeclared is given here,
/// once per window, only when no timer path of the owner publishes the
/// rung's output and none reaches the rung below.
#[allow(clippy::too_many_arguments)]
fn check_window_expiry(
    windows: &mut [WaitedWindow],
    walk: Option<&ReactionWalk>,
    ticked: bool,
    hazard: &str,
    rung: &str,
    site: &str,
    sinks: &[String],
    scope_id: usize,
    warned: &mut HashSet<(usize, String)>,
    budgets: &mut [LevelBudget],
    diags: &mut Vec<Diagnostic>,
) {
    let first = walk.and_then(|w| w.hops.first());
    for w in windows.iter_mut() {
        let Some(owner) = &w.owner else {
            continue;
        };
        let by_tick = ticked && first.is_some_and(|f| &f.node == owner);
        if w.notice.is_none() && !by_tick && warned.insert((scope_id, w.rung.clone())) {
            diags.push(Diagnostic {
                rule_id: "dwell-expiry".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "{}: mode '{}' waits {:.2}ms, enforced by {owner}, but no timer path of \
                     {owner} publishes {}, so when {owner} notices the deadline is not \
                     declared. The level below is charged from the deadline as if it were \
                     noticed at once, and no timer path of {owner} reaches '{rung}' ({}) either",
                    w.site,
                    w.rung,
                    w.window_ms,
                    w.outputs.join(", "),
                    sinks.join(", ")
                ),
                path: format!("modes.{}.dwell", w.rung),
                span: None,
            });
        }
        let Some(first) = first else {
            continue;
        };
        let problem = if by_tick {
            None
        } else if &first.node != owner {
            Some(format!(
                "its route starts at {first}, not at {owner}, which enforces the dwell, and no \
                 timer path of {owner} reaches {} -- nothing charges {owner} noticing the \
                 deadline",
                sinks.join(", ")
            ))
        } else {
            match &w.notice {
                Some(n) if first.ms + 1e-9 < n.ms() => Some(format!(
                    "{owner} reads the deadline on {n}, but the route charges {first} only \
                     {:.2}ms, so up to {:.2}ms of the late notice is charged nowhere. Hold the \
                     tick in that hop's latency, or arm a one-shot timer at the deadline",
                    first.ms,
                    n.ms() - first.ms
                )),
                _ => None,
            }
        };
        if let Some(problem) = problem {
            diags.push(Diagnostic {
                rule_id: "dwell-expiry".to_string(),
                severity: Severity::Error,
                message: format!(
                    "{site}: hazard '{hazard}': degradation level '{rung}' is charged from the \
                     deadline of \
                     '{}' ({:.2}ms), and {problem}",
                    w.rung, w.window_ms
                ),
                path: format!("modes.{}.dwell", w.rung),
                span: None,
            });
            continue;
        }
        if w.noted {
            continue;
        }
        w.noted = true;
        let d = w.window_ms;
        let lasts = if w.least_ms + 1e-9 < d {
            format!("lasts at least {:.2}ms and at most {d:.2}ms", w.least_ms)
        } else {
            format!("lasts at least {d:.2}ms")
        };
        let note = match (&w.notice, by_tick) {
            (_, true) => format!(
                "{lasts} once on, and ends within {:.2}ms: {owner} reads the \
                 deadline on its timer path '{}', charged {:.2}ms as the first hop of the \
                 route below ({first})",
                d + first.ms,
                first.path,
                first.ms
            ),
            (Some(n), false) => format!(
                "{lasts} once on, and ends within {:.2}ms: {owner} reads the \
                 deadline on {n}, charged inside {first} {:.2}ms, the first hop of the route \
                 below",
                d + first.ms,
                first.ms
            ),
            (None, false) => format!(
                "{lasts} once on; when {owner} notices the deadline is not \
                 declared, and the route below ({first} {:.2}ms) is charged from the deadline",
                first.ms
            ),
        };
        if let Some(row) = budgets.get_mut(w.row) {
            row.note = note;
        }
    }
}

fn check_fault_reaction(
    index: &mut ManifestIndex,
    graph: &super::manifest_graph::GlobalDataflowGraph,
) {
    use ros_launch_manifest_types::FaultKind;

    let mut diags: Vec<Diagnostic> = Vec::new();
    let mut budgets: Vec<LevelBudget> = Vec::new();
    // `dwell-expiry`'s warning is about the declaration, once per window
    // however many hazards wait it out (phase 84).
    let mut expiry_warned: HashSet<(usize, String)> = HashSet::new();
    // Phase 85 I1: the guard edges some route charged a link on.
    let mut charged_links: BTreeSet<String> = BTreeSet::new();
    // #187: R per client, the largest over the walks that cross it.
    let mut reaction_routes: BTreeMap<String, f64> = BTreeMap::new();
    let mut note_routes = |v: &CallVerdict| {
        for (client, ms) in &v.reaction_routes {
            let r = reaction_routes.entry(client.clone()).or_insert(*ms);
            *r = r.max(*ms);
        }
    };
    let hazards = index.hazards.clone();
    let topics = index.topics.clone();
    let services = index.services.clone();
    let node_paths = index.node_paths.clone();
    let scope_paths = index.scope_paths.clone();
    let modes = index.modes.clone();

    // --- per-subscriber: the reaction edge must name a real path that the
    //     subscription triggers, and its budget must fit `within`.
    for (fqn_t, topic) in &topics {
        for sub_ref in &topic.subscribers {
            let Some((node_fqn, ep)) = split_endpoint_ref_for_check(sub_ref) else {
                continue;
            };
            let Some(props) = graph
                .nodes
                .get(&node_fqn)
                .and_then(|n| n.subscribers.get(&ep))
            else {
                continue;
            };
            let Some(ov) = &props.on_violation else {
                continue;
            };
            let at = format!("nodes.{node_fqn}.sub.{ep}.fault_reaction");
            let reaction = node_paths
                .iter()
                .find(|p| p.node_fqn == node_fqn && p.path_name == ov.reaction);
            let Some(reaction) = reaction else {
                diags.push(Diagnostic {
                    rule_id: "reaction-unreachable".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "subscriber '{sub_ref}' declares reaction '{}' but node {node_fqn} \
                         has no path of that name",
                        ov.reaction
                    ),
                    path: format!("{at}.reaction"),
                    span: None,
                });
                continue;
            };
            // rlm K34 (v0.3.44, design issue 60): a reaction is a path the
            // subscription triggers, or a timer path that polls it (a
            // watchdog); since v0.3.61 (K42, autoware-contract #123) also an
            // input-triggered path that reads it. Only a path that is none of
            // these is unreachable.
            use ros_launch_manifest_types::consequence::{
                ReactionStart, reaction_hop_reading_ms, reaction_start,
            };
            let facts = reaction_facts(graph, &node_fqn, &ep, props, ov);
            let start = reaction_start(&reaction.path, &ep, facts);
            if start == ReactionStart::Unreachable {
                diags.push(Diagnostic {
                    rule_id: "reaction-unreachable".to_string(),
                    severity: Severity::Error,
                    message: unreachable_why(sub_ref, &ep, &ov.reaction, &reaction.path, facts),
                    path: format!("{at}.reaction"),
                    span: None,
                });
            }
            // The hop `within` bounds: max_latency, plus one period and the
            // timer's jitter for a polled reaction, plus the read wait (its
            // trigger's next release) for a reading one.
            let read_wait = match start {
                ReactionStart::Read => graph.read_wait_ms(&node_fqn, &reaction.path_name),
                _ => None,
            };
            if let (Some(within), Some(hop)) = (
                ov.within.ms(),
                reaction_hop_reading_ms(&reaction.path, &ep, facts, read_wait),
            ) && hop > within
            {
                let polled = match (start, read_wait) {
                    (ReactionStart::Polled { sampling_ms }, _) => format!(
                        " (max_latency {:.2}ms + {sampling_ms:.2}ms waiting for its timer's \
                         next tick)",
                        hop - sampling_ms
                    ),
                    (ReactionStart::Read, Some(wait)) => format!(
                        " (max_latency {:.2}ms + {wait:.2}ms waiting for its trigger's next \
                         release, which reads '{ep}')",
                        hop - wait
                    ),
                    _ => String::new(),
                };
                diags.push(Diagnostic {
                    rule_id: "reaction-within".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "subscriber '{sub_ref}' promises to react within {within:.2}ms, but its \
                         reaction path '{}' takes {hop:.2}ms{polled}",
                        ov.reaction
                    ),
                    path: format!("{at}.within"),
                    span: None,
                });
            }
            let _ = fqn_t;
        }
    }

    // --- per hazard
    for h in &hazards {
        let at = format!("hazards.{}", h.name);
        // Phase 91 E1: a hazard's requirement is a time (`ftti`), a check
        // (`deadline_by`), or both. A check is an extension's, and this
        // checker does not evaluate extension checks yet (E4), so it says
        // so on every run rather than reporting the hazard as met.
        match (&h.decl.ftti, &h.decl.deadline_by) {
            (None, None) => diags.push(Diagnostic {
                rule_id: "hazard-no-requirement".to_string(),
                severity: Severity::Error,
                message: format!(
                    "hazard '{}' states no requirement: write `ftti:` (the time from the fault \
                     to the hazardous event) or `deadline_by: <extension>/<check>` (a check \
                     that is the requirement), or both",
                    h.name
                ),
                path: at.clone(),
                span: None,
            }),
            // Phase 91 E4: the check is evaluated after the walk
            // (`extensions::run_checks`); here only that it can be.
            (_, Some(_)) => {
                if let Err(why) = super::extensions::resolves_deadline(index, h) {
                    diags.push(Diagnostic {
                        rule_id: "deadline-unresolved".to_string(),
                        severity: Severity::Error,
                        message: format!("hazard '{}': {why}", h.name),
                        path: format!("{at}.deadline_by"),
                        span: None,
                    });
                }
            }
            (Some(_), None) => {}
        }
        // Phase 82: the FDTI covers EVERY fault class the hazard claims --
        // max over its classes of (min over that class's detectors).
        let (kinds, kinds_explicit) = hazard_fault_kinds(&h.decl.on);

        // FDTI per guard group. A group is one fault; the hazard's budget
        // must hold for whichever group faults, so the worst group governs.
        let mut fdti_worst: Option<Detection> = None;
        for g in &h.guards {
            let mut member_intervals: Vec<Detection> = Vec::new();
            for member in &g.members {
                let Some(topic) = topics.get(member) else {
                    diags.push(Diagnostic {
                        rule_id: "hazard-unguarded".to_string(),
                        severity: Severity::Error,
                        message: format!(
                            "hazard '{}' guards '{member}', which no manifest in the tree declares",
                            h.name
                        ),
                        path: format!("{at}.guards"),
                        span: None,
                    });
                    continue;
                };
                let period_ms = topic
                    .derived_rate_hz
                    .or(topic.rate_hz)
                    .filter(|r| *r > 0.0)
                    .map(|r| 1000.0 / r);
                // Every subscriber's props, reacting or not: the reacting
                // ones detect, and the rest are named when the hazard is
                // unguarded.
                let subs: Vec<(&String, &ros_launch_manifest_types::EndpointProps)> = topic
                    .subscribers
                    .iter()
                    .filter_map(|sub_ref| {
                        let (node_fqn, ep) = split_endpoint_ref_for_check(sub_ref)?;
                        let props = graph.nodes.get(&node_fqn)?.subscribers.get(&ep)?;
                        Some((sub_ref, props))
                    })
                    .collect();
                // Only a subscriber that REACTS counts as a detector: one
                // that notices and does nothing has not detected anything the
                // system can use.
                let reacting = subs.iter().any(|(_, p)| p.on_violation.is_some());
                let mut per_kind: Vec<(FaultKind, Option<Detection>)> = Vec::new();
                for &kind in &kinds {
                    let mut best: Option<Detection> = None;
                    if kind == FaultKind::Reported {
                        // The guard IS a detector's output. Detection = its
                        // input period + its own path latency, both derived,
                        // + the release jitter of the timer that publishes it
                        // when that timer states one: a verdict published on
                        // a tick released late reaches the guard that much
                        // later, the same wait the walk's sampling hop
                        // charges (phase 85 D1).
                        for pub_ref in &topic.publishers {
                            let Some((node_fqn, ep)) = split_endpoint_ref_for_check(pub_ref) else {
                                continue;
                            };
                            let publishing = || {
                                node_paths.iter().filter(|p| {
                                    p.node_fqn == node_fqn && p.path.output.contains(&ep)
                                })
                            };
                            let lat = publishing()
                                .filter_map(|p| p.path.max_latency.ms())
                                .fold(0.0, f64::max);
                            let jitter = publishing()
                                .filter(|p| {
                                    matches!(
                                        p.path.effective_trigger(),
                                        ros_launch_manifest_types::EffectiveTrigger::Timer { .. }
                                    )
                                })
                                .filter_map(|p| {
                                    p.path
                                        .timer_jitter()
                                        .and_then(ros_launch_manifest_types::Bound::ms)
                                })
                                .fold(0.0, f64::max);
                            if let Some(period) = period_ms {
                                let v = period + jitter + lat;
                                if best.as_ref().is_none_or(|(b, _, _)| v < *b) {
                                    // Phase 10 B7: the stated keys inside it.
                                    let mut keys: Vec<TermKey> = Vec::new();
                                    for p in publishing() {
                                        if p.path.max_latency.is_some() {
                                            keys.extend(node_term(
                                                index,
                                                &node_fqn,
                                                &format!("paths.{}.max_latency", p.path_name),
                                            ));
                                        }
                                        if jitter > 0.0 && p.path.timer_jitter().is_some() {
                                            keys.extend(node_term(
                                                index,
                                                &node_fqn,
                                                &format!(
                                                    "paths.{}.trigger.timer.jitter",
                                                    p.path_name
                                                ),
                                            ));
                                        }
                                    }
                                    let why = if jitter > 0.0 {
                                        format!(
                                            "{pub_ref} reports every {period:.2}ms + \
                                             {jitter:.2}ms jitter + {lat:.2}ms"
                                        )
                                    } else {
                                        format!(
                                            "{pub_ref} reports every {period:.2}ms + {lat:.2}ms"
                                        )
                                    };
                                    best = Some((v, why, keys));
                                }
                            }
                        }
                    } else {
                        for (sub_ref, props) in &subs {
                            if props.on_violation.is_none() {
                                continue;
                            }
                            if let Some(v) = detector_interval_ms(props, topic.qos.as_ref(), kind)
                                && best.as_ref().is_none_or(|(b, _, _)| v < *b)
                            {
                                // Phase 10 B7: the stated key, when the
                                // interval is the subscriber's `max_outage`
                                // or `max_latency` (rlm v0.3.48).
                                let stated = [
                                    ("max_outage", props.max_outage.ms()),
                                    ("max_latency", props.max_latency.ms()),
                                ]
                                .into_iter()
                                .find(|(_, a)| a.is_some_and(|a| (a - v).abs() < 1e-9))
                                .map(|(key, _)| key);
                                let keys: Vec<TermKey> = stated
                                    .and_then(|key| {
                                        let (n, ep) = split_endpoint_ref_for_check(sub_ref)?;
                                        node_term(index, &n, &format!("sub.{ep}.{key}"))
                                    })
                                    .into_iter()
                                    .collect();
                                best =
                                    Some((v, format!("{sub_ref} detects within {v:.2}ms"), keys));
                            }
                        }
                    }
                    per_kind.push((kind, best));
                }
                let intervals: Vec<(FaultKind, Option<f64>)> = per_kind
                    .iter()
                    .map(|(k, b)| (*k, b.as_ref().map(|(v, _, _)| *v)))
                    .collect();
                let kind = match interval_over_kinds(&intervals, kinds_explicit) {
                    Ok((kind, _)) => kind,
                    Err(missing) => {
                        diags.extend(hazard_unguarded(
                            &h.name,
                            member,
                            &missing,
                            kinds_explicit,
                            reacting,
                            &subs,
                            topic.qos.as_ref(),
                            &format!("{at}.guards"),
                        ));
                        continue;
                    }
                };
                // The slowest class governs, and is named when there was
                // more than one to choose from.
                let covered: Vec<(FaultKind, f64)> = intervals
                    .iter()
                    .filter_map(|(k, v)| v.map(|v| (*k, v)))
                    .collect();
                let (v, why, keys) = per_kind
                    .iter()
                    .find(|(k, _)| *k == kind)
                    .and_then(|(_, b)| b.clone())
                    .expect("the governing class has an interval");
                let why = if covered.len() > 1 {
                    let each = covered
                        .iter()
                        .map(|(k, v)| format!("{} {v:.2}ms", fault_kind_name(*k)))
                        .collect::<Vec<_>>()
                        .join(", ");
                    format!(
                        "{why} on {}, the slowest of [{each}]",
                        fault_kind_name(kind)
                    )
                } else {
                    why
                };
                member_intervals.push((v, why, keys));
            }
            if member_intervals.is_empty() {
                continue;
            }
            // all_of: the fault is the loss of EVERY member, detected when the
            // last one is noticed gone — the slowest member. A bare topic is
            // the same formula over one member.
            let (v, why, keys) = member_intervals
                .into_iter()
                .fold(None, |acc: Option<Detection>, (v, why, keys)| match acc {
                    Some((a, w, k)) if a >= v => Some((a, w, k)),
                    _ => Some((v, why, keys)),
                })
                .unwrap();
            if fdti_worst.as_ref().is_none_or(|(w, _, _)| v > *w) {
                fdti_worst = Some((v, why, keys));
            }
        }

        // Phase 91 E1: a stated detection (physics: the fault building up
        // before anything can see it) comes BEFORE what the detectors take
        // to notice, so it is added to the derived interval, never in
        // place of it. Stating it never buys slack.
        if let Some(stated) = h.decl.detection.ms() {
            let key = (h.scope_id, format!("{at}.fdti"));
            fdti_worst = Some(match fdti_worst.take() {
                Some((v, why, mut keys)) => {
                    keys.insert(0, key);
                    (
                        stated + v,
                        format!("stated detection {stated:.2}ms + {why}"),
                        keys,
                    )
                }
                None => (stated, format!("stated detection {stated:.2}ms"), vec![key]),
            });
        }

        // FRTI: the reaction's derived route + the sink's settle.
        let rk = h.decl.entry_key();
        let Some(reaction_name) = h.decl.entry() else {
            if h.decl.ftti.is_some() {
                diags.push(Diagnostic {
                    rule_id: "reaction-unreachable".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "hazard '{}' declares an ftti but neither `leaves:` a mode nor a \
                         `reaction:` path — there is nothing to fit inside it",
                        h.name
                    ),
                    path: at.clone(),
                    span: None,
                });
            }
            continue;
        };
        // Phase 75 — the reaction may name a MODE, and then the ladder is
        // the reaction. Every rung is checked in its own right
        // (`degradation-level-time`); the LAST rung is what
        // `fault-reaction-time` measures, because it is the floor the
        // system is guaranteed to reach. Phase 71's single-path form is the
        // one-rung case, unchanged.
        // Phase 83 F1: the rungs THIS fault leaves standing. A rung that
        // requires a function the fault removes is not a place the hazard
        // can land, so it is neither checked nor charged -- the same test
        // `fallback-without-mrc` applies to the floor.
        let removed = super::value_rules::removed_by(h, index);
        let Some((rungs, terminal)) =
            resolve_ladder(h, reaction_name, &modes, &removed, &mut diags, &at)
        else {
            continue;
        };
        let mode_of = |name: &str| {
            modes
                .iter()
                .find(|m| m.scope_id == h.scope_id && m.name == name)
        };
        let ftti_ms = h.decl.ftti.ms();
        let fdti_ms = fdti_worst.as_ref().map(|(v, _, _)| *v);
        // Phase 93: where a supervision's node-path reaction may land.
        let hazard_sinks: HashSet<String> = rungs
            .iter()
            .filter_map(|(_, p)| reaction_chain(index, &scope_paths, h.scope_id, p))
            .flat_map(|sp| sp.output_topics.iter().cloned())
            .collect();
        // Phase 10 B7: the stated keys inside DETECT.
        let fdti_keys: Vec<TermKey> = fdti_worst
            .as_ref()
            .map(|(_, _, k)| k.clone())
            .unwrap_or_default();
        let guard_topics: Vec<String> = h.guards.iter().flat_map(|g| g.members.clone()).collect();
        // Phase 83: windowed rungs the hazard passes through on the way to a
        // later rung. Each is charged to every rung below it: the system
        // waits the window out before it moves on. Phase 84: the charge ends
        // at the window's DEADLINE, and noticing it belongs to the route
        // below (`dwell-expiry`).
        let mut windows: Vec<WaitedWindow> = Vec::new();
        let windows_ms = |w: &[WaitedWindow]| {
            w.iter()
                .fold(0.0_f64, |acc, x| acc + x.route_ms + x.window_ms)
        };
        let windows_note = |w: &[WaitedWindow]| {
            w.iter()
                .map(|x| {
                    format!(
                        " + '{}' reaction {:.2}ms + dwell {:.2}ms",
                        x.rung, x.route_ms, x.window_ms
                    )
                })
                .collect::<String>()
        };
        let rung_site = |rung: &str| {
            if mode_of(rung).is_some() {
                super::value_rules::site(index, h.scope_id, &format!("modes.{rung}"))
            } else {
                super::value_rules::site(index, h.scope_id, &format!("{at}.{rk}"))
            }
        };
        let settle_of = |w: &ReactionWalk, rung: &str, diags: &mut Vec<Diagnostic>| match &w.settle
        {
            Some(at_) => {
                super::value_rules::settle_for(index, h, rung, &at_.node, &at_.path, &at_.ss, diags)
            }
            None => super::value_rules::Settle {
                how: "none",
                ..Default::default()
            },
        };
        for (rung_idx, (rung_name, rung_path)) in
            rungs.iter().take(rungs.len().saturating_sub(1)).enumerate()
        {
            let mode = mode_of(rung_name);
            // rlm v0.3.18 (`ros_launch_manifest_derive::levels::skip`): a
            // level whose `requires` the fault removes, or whose
            // `requires_lost` it removes none of, is not run.
            if let Some(m) = mode
                && let Some(why) = ros_launch_manifest_derive::levels::skip(
                    &m.decl.requires,
                    &m.decl.requires_lost,
                    &removed,
                )
            {
                use ros_launch_manifest_derive::levels::Skip;
                budgets.push(LevelBudget {
                    hazard: h.name.clone(),
                    rung: rung_name.clone(),
                    role: LevelRole::Skipped,
                    ftti_ms,
                    note: match why {
                        Skip::Removes(lost) => {
                            format!("requires {}, which this fault removes", lost.join(", "))
                        }
                        Skip::NotLost(need) => format!(
                            "available only after the loss of one of {}, which this fault \
                             does not remove",
                            need.join(", ")
                        ),
                    },
                    scope_id: h.scope_id,
                    ..Default::default()
                });
                continue;
            }
            let Some(rp) = reaction_chain(index, &scope_paths, h.scope_id, rung_path) else {
                continue;
            };
            let sinks: HashSet<&str> = rp.output_topics.iter().map(String::as_str).collect();
            let foreign = other_levels(&hazard_sinks, &sinks);
            let walk = walk_level_at(
                WalkStart::Guards(&guard_topics),
                &sinks,
                &foreign,
                &topics,
                &services,
                &node_paths,
                graph,
            );
            // #20: below a dwell, the level starts where the dwell's owner
            // notices the deadline, which need not be the detector.
            let (walk, ticked) = route_below_dwell(
                &windows,
                walk,
                &sinks,
                &foreign,
                &topics,
                &services,
                &node_paths,
                graph,
            );
            note_reaction_cycles(walk.as_ref(), &mut diags);
            // Phase 85 I1: the guard edge's link is charged unless a window's
            // deadline is what starts this rung.
            let after_deadline = !windows.is_empty();
            let (route_ms, route_note) = match &walk {
                Some(w) => {
                    let (ms, note) = w.charged(after_deadline);
                    if let Some(l) = w.link.as_ref().filter(|_| !after_deadline) {
                        charged_links.insert(l.declared_on());
                    }
                    (Some(ms), note)
                }
                None => (rp.path.max_latency.ms(), String::new()),
            };
            // Phase 10 B7: the stated budgets ROUTE (and SETTLE) contain.
            let mut route_terms: Vec<TermKey> = match &walk {
                Some(w) => walk_keys(index, w, after_deadline),
                None => rp
                    .path
                    .max_latency
                    .as_ref()
                    .map(|_| (rp.scope_id, format!("event_chains.{rung_path}.max_latency")))
                    .into_iter()
                    .collect(),
            };
            // Phase 95: the calls the route crosses, and the failure branch
            // when it is the longer.
            let mut governing: Option<String> = None;
            let (route_ms, route_note) = match (&walk, route_ms) {
                (Some(w), Some(ms)) => {
                    let v = judge_calls(
                        index,
                        graph,
                        &CallRung {
                            h,
                            rung: rung_name,
                            rungs: &rungs,
                            idx: rung_idx,
                            after_deadline,
                        },
                        w,
                        ms,
                        &mut diags,
                        &mut charged_links,
                    );
                    note_routes(&v);
                    if v.governing.is_some() {
                        route_terms = v.terms.clone();
                    }
                    governing = v.governing;
                    let note = match (route_note.is_empty(), v.note.is_empty()) {
                        (_, true) => route_note,
                        (true, false) => v.note,
                        (false, false) => format!("{route_note}; {}", v.note),
                    };
                    (Some(v.route_ms), note)
                }
                _ => (route_ms, route_note),
            };
            let waited_terms: Vec<TermKey> = windows
                .iter()
                .flat_map(|w| w.terms.iter().cloned())
                .collect();
            // A windowed rung is transitional: its sink is a notification,
            // not a safe state, so it has no settle and is not a promise of
            // its own -- which is also why it is exempt from
            // `reaction-unbudgeted`. What it costs is charged below it.
            if let Some(win) = mode.and_then(|m| m.decl.min_dwell.as_ref()) {
                // rlm v0.3.18: a range's `max` is what the levels below are
                // charged; its `min` is the promise.
                let d = mode
                    .and_then(|m| m.decl.dwell_charged_ms())
                    .unwrap_or_default();
                let least = win.ms().unwrap_or_default();
                let r = route_ms.unwrap_or(0.0);
                // rlm v0.3.18 (#6): the dwelling level's own row, judged
                // against its `within` only: detection + the levels waited
                // above + its route + the settle of the constraint its route
                // commands, when it commands one.
                let within_ms = mode.and_then(|m| m.decl.within.ms());
                let dwell_settle = match &walk {
                    Some(w) if w.settle.is_some() => settle_of(w, rung_name, &mut diags),
                    _ => super::value_rules::Settle::default(),
                };
                let dwell_total =
                    fdti_ms.map(|f| f + windows_ms(&windows) + r + dwell_settle.ms.unwrap_or(0.0));
                // Phase 84: who enforces the window, and on what clock it
                // notices the deadline.
                let owner = win.param.as_ref().and_then(ParamBinding::as_ref).map(|p| {
                    let ns = index
                        .manifests
                        .get(&h.scope_id)
                        .map(|r| r.ns.clone())
                        .unwrap_or_default();
                    resolve_node_fqn(index, h.scope_id, &ns, &p.node)
                });
                let notice = owner
                    .as_deref()
                    .and_then(|o| owner_notice(o, &rp.output_topics, &topics, &node_paths));
                let mut rung_terms = route_terms.clone();
                rung_terms.push((h.scope_id, format!("modes.{rung_name}.dwell")));
                let row = budgets.len();
                budgets.push(LevelBudget {
                    route_from: walk
                        .as_ref()
                        .and_then(|w| w.hops.first())
                        .map(|hop| hop.node.clone()),
                    route_nodes: route_nodes(walk.as_ref()),
                    route_output: rp.output_topics.clone(),
                    scope_id: h.scope_id,
                    hazard: h.name.clone(),
                    rung: rung_name.clone(),
                    role: LevelRole::Dwell,
                    fdti_ms,
                    windows_ms: windows_ms(&windows),
                    route_ms,
                    window_ms: Some(d),
                    ftti_ms,
                    settle_ms: dwell_settle.ms,
                    settle_how: dwell_settle.how,
                    settle_response_ms: dwell_settle.response_ms,
                    total_ms: dwell_total,
                    within_ms,
                    note: if (d - least).abs() > 1e-9 {
                        format!(
                            "lasts at least {least:.2}ms and at most {d:.2}ms once on; \
                             transitional: charged {d:.2}ms to every level below it"
                        )
                    } else {
                        format!(
                            "lasts at least {d:.2}ms once on; transitional: charged to every \
                             level below it up to its deadline"
                        )
                    },
                    route_note,
                    terms: [fdti_keys.clone(), waited_terms.clone(), rung_terms.clone()].concat(),
                    ..Default::default()
                });
                if let (Some(w), Some(t)) = (within_ms, dwell_total) {
                    level_within(
                        &mut diags,
                        &rung_site(rung_name),
                        &h.name,
                        rung_name,
                        t,
                        w,
                        &format!("{at}.{rk}"),
                    );
                }
                windows.push(WaitedWindow {
                    rung: rung_name.clone(),
                    route_ms: r,
                    window_ms: d,
                    least_ms: least,
                    owner,
                    notice,
                    row,
                    noted: false,
                    terms: rung_terms.clone(),
                    site: rung_site(rung_name),
                    outputs: rp.output_topics.clone(),
                });
                continue;
            }
            check_window_expiry(
                &mut windows,
                walk.as_ref(),
                ticked,
                &h.name,
                rung_name,
                &rung_site(rung_name),
                &rp.output_topics,
                h.scope_id,
                &mut expiry_warned,
                &mut budgets,
                &mut diags,
            );
            let settle = match &walk {
                Some(w) => settle_of(w, rung_name, &mut diags),
                None => super::value_rules::Settle::default(),
            };
            if walk.is_some() && settle.ms.is_none() {
                diags.push(Diagnostic {
                    rule_id: "reaction-unbudgeted".to_string(),
                    severity: Severity::Warning,
                    message: format!(
                        "{}: hazard '{}': fallback level '{rung_name}' reaches {} but no path \
                         there declares a `safe_state` with a settle time -- the plant's share \
                         of the level is unknown, so its budget runs on INCOMPLETE EVIDENCE",
                        rung_site(rung_name),
                        h.name,
                        rp.output_topics.join(", ")
                    ),
                    path: format!("{at}.{rk}"),
                    span: None,
                });
            }
            let within_ms = mode.and_then(|m| m.decl.within.ms());
            let (Some(route_ms), Some(fdti)) = (route_ms, fdti_ms) else {
                continue;
            };
            if ftti_ms.is_none() && within_ms.is_none() {
                continue;
            }
            let settle_ms = settle.ms.unwrap_or(0.0);
            let waited = windows_ms(&windows);
            let total = fdti + waited + route_ms + settle_ms;
            if let Some(w) = within_ms {
                level_within(
                    &mut diags,
                    &rung_site(rung_name),
                    &h.name,
                    rung_name,
                    total,
                    w,
                    &format!("{at}.{rk}"),
                );
            }
            let Some(ftti) = ftti_ms else {
                budgets.push(LevelBudget {
                    route_from: walk
                        .as_ref()
                        .and_then(|w| w.hops.first())
                        .map(|hop| hop.node.clone()),
                    route_nodes: route_nodes(walk.as_ref()),
                    route_output: rp.output_topics.clone(),
                    scope_id: h.scope_id,
                    hazard: h.name.clone(),
                    rung: rung_name.clone(),
                    role: LevelRole::Level,
                    fdti_ms: Some(fdti),
                    windows_ms: waited,
                    route_ms: Some(route_ms),
                    settle_ms: settle.ms,
                    settle_how: settle.how,
                    settle_response_ms: settle.response_ms,
                    total_ms: Some(total),
                    within_ms,
                    route_note,
                    terms: [fdti_keys.clone(), waited_terms.clone(), route_terms.clone()].concat(),
                    ..Default::default()
                });
                continue;
            };
            budgets.push(LevelBudget {
                route_from: walk
                    .as_ref()
                    .and_then(|w| w.hops.first())
                    .map(|hop| hop.node.clone()),
                route_nodes: route_nodes(walk.as_ref()),
                route_output: rp.output_topics.clone(),
                scope_id: h.scope_id,
                hazard: h.name.clone(),
                rung: rung_name.clone(),
                role: LevelRole::Level,
                fdti_ms: Some(fdti),
                windows_ms: waited,
                route_ms: Some(route_ms),
                settle_ms: settle.ms,
                settle_how: settle.how,
                settle_response_ms: settle.response_ms,
                settle_at: walk
                    .as_ref()
                    .and_then(|w| w.settle.as_ref())
                    .map(|s| (s.node.clone(), s.path.clone())),
                settle_derivation: settle.derivation.clone(),
                total_ms: Some(total),
                ftti_ms: Some(ftti),
                within_ms,
                route_note,
                terms: [fdti_keys.clone(), waited_terms.clone(), route_terms.clone()].concat(),
                ..Default::default()
            });
            super::supervision::overrun_rows(
                index,
                &super::supervision::RowCtx {
                    h,
                    rung: rung_name,
                    ftti_ms: Some(ftti),
                    fdti_ms: Some(fdti),
                    waited_ms: waited,
                    walk: walk.as_ref(),
                    after_deadline,
                    prior_terms: [fdti_keys.clone(), waited_terms.clone()].concat(),
                    hazard_sinks: &hazard_sinks,
                    topics: &topics,
                    services: &services,
                    graph,
                },
                &mut budgets,
                &mut diags,
            );
            if total > ftti {
                diags.push(Diagnostic {
                    rule_id: "degradation-level-time".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "{}: hazard '{}': fallback level '{rung_name}' cannot make the \
                         fault-tolerant time interval — detection {fdti:.2}ms{} + reaction \
                         {route_ms:.2}ms{} + settle {settle_ms:.2}ms = {total:.2}ms against \
                         {ftti:.2}ms. A graded reaction is a promise in its own right, not only \
                         a step on the way to the minimal risk condition",
                        rung_site(rung_name),
                        h.name,
                        windows_note(&windows),
                        governing.as_ref().map_or(String::new(), |g| format!(
                            " (the call's failure branch: {g})"
                        )),
                    ),
                    path: format!("{at}.{rk}"),
                    span: None,
                });
            }
        }

        note_reaction_shadowing(
            index,
            &scope_paths,
            h,
            &terminal,
            &format!("{at}.{rk}"),
            &mut diags,
        );
        let Some(reaction) = reaction_chain(index, &scope_paths, h.scope_id, &terminal) else {
            diags.push(Diagnostic {
                rule_id: "reaction-unreachable".to_string(),
                severity: Severity::Error,
                message: format!(
                    "hazard '{}' names reaction '{terminal}', which is not an event chain in its \
                     scope or an enclosing one",
                    h.name
                ),
                path: format!("{at}.{rk}"),
                span: None,
            });
            continue;
        };
        // FRTI: walk the REACTION edges, not the normal dataflow. The guard's
        // publisher is the thing that failed, so a critical path through the
        // normal graph charges a clock boundary that will never tick again and
        // the nominal callbacks rather than the reactions. The route that
        // actually runs is: the detecting subscriber's `fault_reaction.reaction`
        // path, its output topic, the subscribers THERE with an
        // `fault_reaction`, and so on until a path declares a `safe_state` on
        // the hazard's reaction sink. Fork-join takes the longest branch.
        let sinks: HashSet<&str> = reaction.output_topics.iter().map(String::as_str).collect();
        let foreign = other_levels(&hazard_sinks, &sinks);
        let walk = walk_level_at(
            WalkStart::Guards(&guard_topics),
            &sinks,
            &foreign,
            &topics,
            &services,
            &node_paths,
            graph,
        );
        // #20: the floor below a dwell starts at its owner's notice too.
        let (walk, ticked) = route_below_dwell(
            &windows,
            walk,
            &sinks,
            &foreign,
            &topics,
            &services,
            &node_paths,
            graph,
        );
        note_reaction_cycles(walk.as_ref(), &mut diags);
        let floor_name = rungs.last().map(|(n, _)| n.clone()).unwrap_or_default();
        check_window_expiry(
            &mut windows,
            walk.as_ref(),
            ticked,
            &h.name,
            &floor_name,
            &rung_site(&floor_name),
            &reaction.output_topics,
            h.scope_id,
            &mut expiry_warned,
            &mut budgets,
            &mut diags,
        );
        // Phase 103 D7: with no walk, the settle is still the plant's: the
        // safe state a path commands on the reaction's own output. It used to
        // be dropped, so a route the walk could not follow (through an action)
        // printed a total short by the whole settle.
        let sink_publishes = |np: &ResolvedNodePath, ep: &str| {
            let r = format!("{}/{ep}", np.node_fqn);
            reaction
                .output_topics
                .iter()
                .any(|t| topics.get(t).is_some_and(|tp| tp.publishers.contains(&r)))
        };
        let settle = match &walk {
            Some(w) => settle_of(w, &floor_name, &mut diags),
            None => node_paths
                .iter()
                .find_map(|np| {
                    let ss = np.path.safe_state.as_ref()?;
                    sink_publishes(np, &ss.emits).then_some((np, ss))
                })
                .map(|(np, ss)| {
                    super::value_rules::settle_for(
                        index,
                        h,
                        &floor_name,
                        &np.node_fqn,
                        &np.path_name,
                        ss,
                        &mut diags,
                    )
                })
                .unwrap_or_default(),
        };
        let settle_ms = settle.ms;
        let declared_ms = reaction.path.max_latency.ms();
        // Phase 85 I1: the floor's route, with the guard edge's link unless a
        // window's deadline starts it.
        let floor_after_deadline = !windows.is_empty();
        let floor_split = walk
            .as_ref()
            .map(|w| w.charged(floor_after_deadline).1)
            .unwrap_or_default();
        if let Some(l) = walk
            .as_ref()
            .and_then(|w| w.link.as_ref())
            .filter(|_| !floor_after_deadline)
        {
            charged_links.insert(l.declared_on());
        }
        let (frti_route, route_note) = match (&walk, declared_ms) {
            (Some(w), _) => {
                let (ms, _) = w.charged(floor_after_deadline);
                let link = match &w.link {
                    Some(l) if !floor_after_deadline => {
                        format!("link {:.2}ms into {} + ", l.ms, l.sub_ref)
                    }
                    _ => String::new(),
                };
                (
                    ms,
                    format!(
                        "reaction route {link}{} = {ms:.2}ms",
                        w.hops
                            .iter()
                            .map(ToString::to_string)
                            .collect::<Vec<_>>()
                            .join(" -> "),
                    ),
                )
            }
            (None, Some(d)) => {
                // Phase 103 D7: the walk crosses topics and services, never an
                // action. Name an action a reacting node serves or calls, so
                // the reason the route stops is not a mystery.
                let guard_subs: BTreeSet<String> = h
                    .guards
                    .iter()
                    .flat_map(|g| g.members.iter())
                    .filter_map(|t| topics.get(t))
                    .flat_map(|t| t.subscribers.iter())
                    .filter_map(|r| split_endpoint_ref_for_check(r).map(|(n, _)| n))
                    .collect();
                let sink_pubs: BTreeSet<String> = reaction
                    .output_topics
                    .iter()
                    .filter_map(|t| topics.get(t))
                    .flat_map(|t| t.publishers.iter())
                    .filter_map(|r| split_endpoint_ref_for_check(r).map(|(n, _)| n))
                    .collect();
                let actions: Vec<String> = index
                    .actions
                    .values()
                    .filter(|a| {
                        a.servers.iter().chain(a.clients.iter()).any(|r| {
                            split_endpoint_ref_for_check(r).is_some_and(|(n, _)| {
                                guard_subs.contains(&n) || sink_pubs.contains(&n)
                            })
                        })
                    })
                    .map(|a| format!("'{}'", a.fqn))
                    .collect();
                let through = if actions.is_empty() {
                    String::new()
                } else {
                    format!(
                        " The route may cross action {}: the reaction walk follows topics and \
                         services, not actions.",
                        actions.join(", ")
                    )
                };
                diags.push(Diagnostic {
                    rule_id: "reaction-unreachable".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "hazard '{}': no chain of `fault_reaction` reactions leads from its guards \
                         to '{}' — the reaction '{reaction_name}' is declared but nothing \
                         would run it.{through} Using its declared max_latency ({d:.2}ms) as the \
                         route, plus the settle",
                        h.name,
                        reaction.output_topics.join(", ")
                    ),
                    path: format!("{at}.{rk}"),
                    span: None,
                });
                (
                    d,
                    format!("declared max_latency {d:.2}ms (no reaction route)"),
                )
            }
            (None, None) => {
                diags.push(Diagnostic {
                    rule_id: "reaction-unbudgeted".to_string(),
                    severity: Severity::Warning,
                    message: format!(
                        "hazard '{}' reaction '{reaction_name}' has neither a reaction route nor a \
                         declared max_latency — its reaction time is unknown, so the FTTI check \
                         runs on INCOMPLETE EVIDENCE",
                        h.name
                    ),
                    path: format!("{at}.{rk}"),
                    span: None,
                });
                (0.0, "unknown route".to_string())
            }
        };
        if walk.is_some() && settle_ms.is_none() {
            diags.push(Diagnostic {
                rule_id: "reaction-unbudgeted".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "hazard '{}': the reaction reaches {} but no path there declares a \
                     `safe_state` with a settle time — the plant's share of the reaction is \
                     unknown, so the FTTI check runs on INCOMPLETE EVIDENCE",
                    h.name,
                    reaction.output_topics.join(", ")
                ),
                path: format!("{at}.{rk}"),
                span: None,
            });
        }
        // Phase 95: the calls the floor's route crosses.
        let mut floor_call_terms: Option<Vec<TermKey>> = None;
        let (frti_route, route_note, floor_split) = match &walk {
            Some(w) => {
                let v = judge_calls(
                    index,
                    graph,
                    &CallRung {
                        h,
                        rung: &floor_name,
                        rungs: &rungs,
                        idx: rungs.len().saturating_sub(1),
                        after_deadline: floor_after_deadline,
                    },
                    w,
                    frti_route,
                    &mut diags,
                    &mut charged_links,
                );
                note_routes(&v);
                if v.governing.is_some() {
                    floor_call_terms = Some(v.terms.clone());
                }
                let route_note = match &v.governing {
                    Some(g) => format!("{route_note}; the call's failure branch governs: {g}"),
                    None => route_note,
                };
                let floor_split = match (floor_split.is_empty(), v.note.is_empty()) {
                    (_, true) => floor_split,
                    (true, false) => v.note,
                    (false, false) => format!("{floor_split}; {}", v.note),
                };
                (v.route_ms, route_note, floor_split)
            }
            None => (frti_route, route_note, floor_split),
        };
        let frti = frti_route + settle_ms.unwrap_or(0.0);

        // Who watches the watcher: the reaction's output should itself be
        // guarded, or a stalled reaction is invisible.
        let sink_guarded = reaction.output_topics.iter().any(|t| {
            topics.get(t).is_some_and(|tp| {
                tp.subscribers.iter().any(|s| {
                    split_endpoint_ref_for_check(s).is_some_and(|(n, e)| {
                        graph
                            .nodes
                            .get(&n)
                            .and_then(|nn| nn.subscribers.get(&e))
                            .is_some_and(|p| p.on_violation.is_some())
                    })
                })
            })
        });
        if !sink_guarded {
            diags.push(Diagnostic {
                rule_id: "reaction-unguarded".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "hazard '{}' {} ends at {} and no subscriber there declares a \
                     `fault_reaction` — a stalled reaction would go unnoticed. Monitor it with a \
                     second hazard whose `monitors:` name this output",
                    h.name,
                    // Phase 102 E1: a mode is not a reaction; name what it is
                    // (by lookup, so the deprecated `reaction: <mode>` reads the
                    // same as `leaves:`).
                    if mode_of(reaction_name).is_some() {
                        format!("leaves mode '{reaction_name}', whose reaction")
                    } else {
                        format!("reaction '{reaction_name}'")
                    },
                    reaction.output_topics.join(", ")
                ),
                path: format!("{at}.{rk}"),
                span: None,
            });
        }

        let waited = windows_ms(&windows);
        // rlm v0.3.18 (#6): the minimal risk condition's own deadline.
        let floor_within = mode_of(&floor_name).and_then(|m| m.decl.within.ms());
        if let (Some(w), Some(f)) = (floor_within, fdti_ms) {
            level_within(
                &mut diags,
                &rung_site(&floor_name),
                &h.name,
                &floor_name,
                f + waited + frti,
                w,
                &format!("{at}.{rk}"),
            );
        }
        let floor_terms: Vec<TermKey> = [
            fdti_keys.clone(),
            windows
                .iter()
                .flat_map(|w| w.terms.iter().cloned())
                .collect(),
            match &walk {
                Some(_) if floor_call_terms.is_some() => floor_call_terms.clone().unwrap(),
                Some(w) => walk_keys(index, w, floor_after_deadline),
                None if declared_ms.is_some() => {
                    vec![(
                        reaction.scope_id,
                        format!("event_chains.{terminal}.max_latency"),
                    )]
                }
                None => Vec::new(),
            },
        ]
        .concat();
        budgets.push(LevelBudget {
            route_from: walk
                .as_ref()
                .and_then(|w| w.hops.first())
                .map(|hop| hop.node.clone()),
            route_nodes: route_nodes(walk.as_ref()),
            route_output: reaction.output_topics.clone(),
            scope_id: h.scope_id,
            hazard: h.name.clone(),
            rung: floor_name.clone(),
            role: LevelRole::Mrc,
            fdti_ms,
            windows_ms: waited,
            route_ms: Some(frti_route),
            settle_ms,
            settle_how: settle.how,
            settle_response_ms: settle.response_ms,
            settle_at: walk
                .as_ref()
                .and_then(|w| w.settle.as_ref())
                .map(|s| (s.node.clone(), s.path.clone())),
            settle_derivation: settle.derivation.clone(),
            total_ms: fdti_ms.map(|f| f + waited + frti),
            ftti_ms,
            within_ms: floor_within,
            route_note: floor_split,
            terms: floor_terms,
            ..Default::default()
        });
        super::supervision::overrun_rows(
            index,
            &super::supervision::RowCtx {
                h,
                rung: &floor_name,
                ftti_ms,
                fdti_ms,
                waited_ms: waited,
                walk: walk.as_ref(),
                after_deadline: floor_after_deadline,
                prior_terms: [
                    fdti_keys.clone(),
                    windows
                        .iter()
                        .flat_map(|w| w.terms.iter().cloned())
                        .collect(),
                ]
                .concat(),
                hazard_sinks: &hazard_sinks,
                topics: &topics,
                services: &services,
                graph,
            },
            &mut budgets,
            &mut diags,
        );
        let Some(ftti) = ftti_ms else {
            continue;
        };
        let Some((fdti, fdti_why, _)) = fdti_worst else {
            continue;
        };
        let settle_note = settle_ms.map_or(String::new(), |s| format!(" + settle {s:.2}ms"));
        let total = fdti + waited + frti;
        let where_ = super::value_rules::site(index, h.scope_id, &format!("{at}.ftti"));
        let waits = windows_note(&windows);
        if total > ftti {
            diags.push(Diagnostic {
                rule_id: "fault-reaction-time".to_string(),
                severity: Severity::Error,
                message: format!(
                    "{where_}: hazard '{}': detection {fdti:.2}ms ({fdti_why}){waits} + reaction \
                     {frti:.2}ms ({route_note}{settle_note}) = {total:.2}ms exceeds the \
                     fault-tolerant time interval {ftti:.2}ms. Tighten the slowest detector, \
                     shorten the reaction route, or the hazard is not covered in time",
                    h.name,
                ),
                path: format!("{at}.ftti"),
                span: None,
            });
        } else {
            diags.push(Diagnostic {
                rule_id: "fault-reaction-time".to_string(),
                severity: Severity::Info,
                message: format!(
                    "{where_}: hazard '{}': detection {fdti:.2}ms ({fdti_why}){waits} + reaction \
                     {frti:.2}ms ({route_note}{settle_note}) = {total:.2}ms fits the \
                     fault-tolerant time interval {ftti:.2}ms with {:.2}ms of slack",
                    h.name,
                    ftti - total
                ),
                path: format!("{at}.ftti"),
                span: None,
            });
        }
    }

    // Phase 83: the rules the four takeover keys stand on by themselves.
    super::value_rules::check_predicates(index, &mut diags);
    super::value_rules::check_stamp_classes(index, &mut diags);
    super::value_rules::check_spellings(index, &mut diags);
    super::value_rules::check_enters_removed(index, &mut diags);
    super::value_rules::check_windows_and_exits(index, graph, &index.launch_params, &mut diags);
    super::value_rules::check_param_bindings(index, &index.launch_params, &mut diags);
    super::budget_book::check_budget_rule(index, &mut diags);

    check_modes(index, graph, &mut diags);
    super::safety_function::check_commands(index, graph, &mut diags);
    super::safety_function::check_reaction_waits_on_traffic(index, graph, &mut diags);
    super::independence::check_independence(index, graph, &mut diags);

    diags.sort_by(|a, b| a.path.cmp(&b.path).then(a.rule_id.cmp(&b.rule_id)));
    // A finding about a declaration, reached once per hazard that walks
    // through it (an unreadable braking profile, say), is one finding.
    let mut seen: HashSet<(String, String, String)> = HashSet::new();
    diags.retain(|d| seen.insert((d.rule_id.clone(), d.path.clone(), d.message.clone())));
    index.merge_diagnostics.extend(diags);
    index.budgets = budgets;
    index.call_reaction_routes = reaction_routes;
    index.charged_transport = charged_links;
}

/// Re-run the requirement checks once per mode whose `overrides:` pin
/// different values, and report what only that mode breaks (phase 75 W3).
///
/// A mode's overrides are not decoration: `max_latency: 200ms` in a degraded
/// mode is a DIFFERENT contract, and the arithmetic that clears the default
/// one says nothing about it. Until now the override was parsed, lowered and
/// its target validated — and never applied to anything.
///
/// The pass clones the index, applies the mode's overrides to both the
/// declaration and the resolved copies the checks actually read, re-runs
/// them, and DIFFS against the default run. Only diagnostics the mode
/// introduces are reported, tagged with it: one a mode fixes is the point of
/// a relaxation, and one both share has already been reported once.
///
/// A mode with no overrides is skipped — its requirements are the defaults,
/// and re-running would report every default finding a second time.
fn check_each_mode(index: &mut ManifestIndex) {
    let modes: Vec<ResolvedMode> = index
        .modes
        .iter()
        .filter(|m| !m.decl.overrides.is_empty())
        .cloned()
        .collect();
    if modes.is_empty() {
        return;
    }
    // The default verdict, as a set of (rule, path, message) — the message
    // is included because a rule can fire on one path with different numbers
    // and the numbers are what a mode changes.
    let baseline: HashSet<(String, String, String)> = index
        .merge_diagnostics
        .iter()
        .map(|d| (d.rule_id.clone(), d.path.clone(), d.message.clone()))
        .collect();

    let mut extra: Vec<Diagnostic> = Vec::new();
    for m in &modes {
        let mut probe = index.clone();
        probe.merge_diagnostics.clear();
        let applied = apply_mode_overrides(&mut probe, m.scope_id, &m.decl.overrides);
        if applied == 0 {
            continue; // every target missing; `override-target-missing` said so
        }
        // The same requirement checks, on the modified contract.
        let graph = super::manifest_graph::build_global_graph(&probe);
        check_scope_path_critical_path(&mut probe, &graph);
        check_sync_window_budget(&mut probe);
        check_cross_scope_rate_hierarchy(&mut probe, &graph);
        check_lifespan_against_age(&mut probe, &graph);
        check_fault_reaction(&mut probe, &graph);

        for d in probe.merge_diagnostics {
            let key = (d.rule_id.clone(), d.path.clone(), d.message.clone());
            if baseline.contains(&key) {
                continue;
            }
            extra.push(Diagnostic {
                rule_id: format!("mode:{}", d.rule_id),
                severity: d.severity,
                message: format!("in mode '{}': {}", m.name, d.message),
                path: d.path,
                span: None,
            });
        }
    }
    extra.sort_by(|a, b| a.path.cmp(&b.path).then(a.rule_id.cmp(&b.rule_id)));
    index.merge_diagnostics.extend(extra);
}

/// Phase 93 S5: the checks a timer's period reaches, re-run on a probe whose
/// period `period_range` changed. The same shape as `check_each_mode`, plus
/// the rate derivations, which read the timers.
pub(crate) fn recheck_period_probe(probe: &mut ManifestIndex) {
    let graph = super::manifest_graph::build_global_graph(probe);
    derive_and_check_topic_rates(probe, &graph);
    derive_and_check_endpoint_rates(probe, &graph);
    check_sync_feasibility_on_derived_rates(probe);
    check_scope_path_critical_path(probe, &graph);
    check_scope_path_outage_tightness(probe, &graph);
    check_sync_window_budget(probe);
    check_cross_scope_rate_hierarchy(probe, &graph);
    check_cross_scope_on_demand(probe, &graph);
    check_lifespan_against_age(probe, &graph);
    check_fault_reaction(probe, &graph);
}

/// Apply a mode's overrides to a cloned index, returning how many landed.
///
/// Both halves are written: the DECLARATION in `manifests[scope]`, which the
/// per-manifest checker and `override_target_exists` read, and the RESOLVED
/// copies in `node_paths` / `scope_paths` / `topics`, which every cross-scope
/// check reads. Writing only the first would apply nothing where it matters —
/// the same shape as phase 74's overrides that never left the model.
fn apply_mode_overrides(
    index: &mut ManifestIndex,
    scope_id: usize,
    overrides: &[ros_launch_manifest_types::ModeOverride],
) -> usize {
    use ros_launch_manifest_types::duration::Duration;

    let mut applied = 0usize;
    for ov in overrides {
        // An override pins a value OVER a declaration. Where there is none,
        // `override-target-missing` has already said so, and applying it
        // anyway would give one override two answers: rejected by the rule,
        // honoured by the arithmetic — and a mode-tagged finding about a
        // requirement the author never wrote.
        if !override_target_exists(index, scope_id, &ov.target) {
            continue;
        }
        let Some((section, rest)) = ov.target.split_once('.') else {
            continue;
        };
        let Some((middle, field)) = rest.rsplit_once('.') else {
            continue;
        };
        let dur = || ov.value.parse::<Duration>().ok();
        let num = || ov.value.parse::<f64>().ok();

        match section {
            "event_chains" => {
                if let Some(m) = index.manifests.get_mut(&scope_id)
                    && let Some(p) = m.manifest.paths.get_mut(middle)
                    && set_path_field(p, field, &dur)
                {
                    applied += 1;
                }
                for sp in index
                    .scope_paths
                    .iter_mut()
                    .filter(|p| p.scope_id == scope_id && p.path_name == middle)
                {
                    set_path_field(&mut sp.path, field, &dur);
                }
            }
            "topics" => {
                let fqn = {
                    let ns = index
                        .manifests
                        .get(&scope_id)
                        .map(|m| m.ns.clone())
                        .unwrap_or_default();
                    qualify_name(&ns, middle)
                };
                if let Some(m) = index.manifests.get_mut(&scope_id)
                    && let Some(t) = m.manifest.topics.get_mut(middle)
                    && field == "rate"
                    && let Some(v) = num()
                {
                    t.rate_hz = Some(v);
                    applied += 1;
                }
                if let Some(t) = index.topics.get_mut(&fqn)
                    && field == "rate"
                {
                    t.rate_hz = num()
                }
            }
            "nodes" => {
                for infix in ["paths", "pub", "sub"] {
                    let pat = format!(".{infix}.");
                    let Some(at) = middle.rfind(&pat) else {
                        continue;
                    };
                    let (node, name) = (&middle[..at], &middle[at + pat.len()..]);
                    let ns = index
                        .manifests
                        .get(&scope_id)
                        .map(|m| m.ns.clone())
                        .unwrap_or_default();
                    let node_fqn = qualify_name(&ns, node);
                    if let Some(m) = index.manifests.get_mut(&scope_id)
                        && let Some(n) = m.manifest.nodes.get_mut(node)
                    {
                        let hit = match infix {
                            "paths" => n
                                .paths
                                .get_mut(name)
                                .is_some_and(|p| set_path_field(p, field, &dur)),
                            "pub" => n
                                .publishers
                                .get_mut(name)
                                .is_some_and(|e| set_endpoint_field(e, field, &dur, &num)),
                            _ => n
                                .subscribers
                                .get_mut(name)
                                .is_some_and(|e| set_endpoint_field(e, field, &dur, &num)),
                        };
                        if hit {
                            applied += 1;
                        }
                    }
                    if infix == "paths" {
                        for np in index
                            .node_paths
                            .iter_mut()
                            .filter(|p| p.node_fqn == node_fqn && p.path_name == name)
                        {
                            set_path_field(&mut np.path, field, &dur);
                        }
                    }
                    break;
                }
            }
            _ => {}
        }
    }
    applied
}

/// A mode override's value for a bound: the value changes, and what the
/// bound states besides it (its `source`, its `param`) stays.
fn set_bound(
    slot: &mut Option<ros_launch_manifest_types::Bound>,
    context: Context,
    key: &str,
    v: impl Into<ros_launch_manifest_types::Quantity>,
) {
    match slot {
        Some(b) => b.value = v.into(),
        None => *slot = Some(ros_launch_manifest_types::spelled(context, key, v)),
    }
}

fn set_path_field(
    p: &mut ros_launch_manifest_types::PathDecl,
    field: &str,
    dur: &dyn Fn() -> Option<ros_launch_manifest_types::duration::Duration>,
) -> bool {
    let Some(v) = dur() else {
        return false;
    };
    match field {
        "max_latency" => set_bound(&mut p.max_latency, Context::Path, "max_latency", v),
        "min_latency" => set_bound(&mut p.min_latency, Context::Path, "min_latency", v),
        "max_jitter" => set_bound(&mut p.max_jitter, Context::Path, "max_jitter", v),
        _ => return false,
    }
    true
}

fn set_endpoint_field(
    e: &mut ros_launch_manifest_types::EndpointProps,
    field: &str,
    dur: &dyn Fn() -> Option<ros_launch_manifest_types::duration::Duration>,
    num: &dyn Fn() -> Option<f64>,
) -> bool {
    match field {
        "min_rate" => match num() {
            Some(v) => set_bound(&mut e.min_rate_hz, Context::Endpoint, "min_rate", v),
            None => return false,
        },
        "max_rate" => match num() {
            Some(v) => set_bound(&mut e.max_rate_hz, Context::Endpoint, "max_rate", v),
            None => return false,
        },
        "max_outage" => match dur() {
            Some(v) => set_bound(&mut e.max_outage, Context::Endpoint, "max_outage", v),
            None => return false,
        },
        "max_latency" => match dur() {
            Some(v) => set_bound(&mut e.max_latency, Context::Endpoint, "max_latency", v),
            None => return false,
        },
        "max_transport" => match dur() {
            Some(v) => set_bound(&mut e.max_transport, Context::Endpoint, "max_transport", v),
            None => return false,
        },
        _ => return false,
    }
    true
}

/// Phase 75 mode rules that do not depend on a hazard.
///
/// - **`mode-requires-unguarded`**: a mode requires a function no subscriber
///   of which declares a `fault_reaction`. Nothing would notice the function
///   was lost, so the mode can never be declared unavailable and the ladder
///   below it can never be taken — a mode that cannot fall is not a mode.
/// - **`override-target-missing`**: a `modes.<m>.overrides` entry naming no
///   requirement that exists. An override pins a value over a declaration;
///   with none it pins nothing and would be silently ignored.
fn check_modes(
    index: &ManifestIndex,
    graph: &super::manifest_graph::GlobalDataflowGraph,
    diags: &mut Vec<Diagnostic>,
) {
    for m in &index.modes {
        let at = format!("modes.{}", m.name);
        let ns = index
            .manifests
            .get(&m.scope_id)
            .map(|r| r.ns.clone())
            .unwrap_or_default();
        for req in &m.decl.requires {
            let members: Vec<String> = index
                .functions
                .iter()
                .find(|f| f.scope_id == m.scope_id && &f.name == req)
                .map(|f| f.group.members.clone())
                .unwrap_or_else(|| vec![qualify_name(&ns, req)]);
            let watched = members.iter().any(|t| {
                index.topics.get(t).is_some_and(|topic| {
                    topic.subscribers.iter().any(|s| {
                        split_endpoint_ref_for_check(s).is_some_and(|(n, e)| {
                            graph
                                .nodes
                                .get(&n)
                                .and_then(|nn| nn.subscribers.get(&e))
                                .is_some_and(|p| p.on_violation.is_some())
                        })
                    })
                })
            });
            if !watched {
                diags.push(Diagnostic {
                    rule_id: "mode-requires-unguarded".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "mode '{}' requires '{req}', but no subscriber of it declares a \
                         `fault_reaction` — nothing would notice it lost, so this mode can never \
                         be declared unavailable and the fallback sequence below it can never be \
                         taken",
                        m.name
                    ),
                    path: format!("{at}.requires"),
                    span: None,
                });
            }
        }
        for ov in &m.decl.overrides {
            if !override_target_exists(index, m.scope_id, &ov.target) {
                diags.push(Diagnostic {
                    rule_id: "override-target-missing".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "mode '{}' overrides '{}', which is not a requirement this contract \
                         declares. An override pins a value over a declaration; with none it \
                         pins nothing and would be silently ignored",
                        m.name, ov.target
                    ),
                    path: format!("{at}.overrides"),
                    span: None,
                });
            }
        }
    }
}

/// Does `target` (a dotted contract path like `paths.<n>.max_latency` or
/// `nodes.<n>.sub.<e>.min_rate_hz`) name a requirement this scope's manifest
/// declares?
///
/// Checked against the DECLARATION, not the merged index: an override pins a
/// value over what an author wrote, so the author's own file is where the
/// target must exist.
fn override_target_exists(index: &ManifestIndex, scope_id: usize, target: &str) -> bool {
    override_site(index, scope_id, target).is_some()
}

/// Where a mode override's target lands in its scope's DECLARATION, and the
/// field it pins -- `None` when it names no requirement the author wrote.
///
/// The ONE reading of a target: [`override_target_exists`] asks it, and the
/// model builder turns its answer into the model's own keys
/// (`ModeOverrideContract.resolved`, rlm v0.1.63), so the rule that refuses a
/// target and the key a consumer applies it at cannot disagree.
pub(crate) fn override_site<'t>(
    index: &ManifestIndex,
    scope_id: usize,
    target: &'t str,
) -> Option<(OverrideSite<'t>, &'t str)> {
    let m = index.manifests.get(&scope_id)?;
    // A NAME may contain dots — scope paths in this corpus are called
    // `safety.stop`, `system.emergency_stop` — so the target cannot be split
    // into fixed positions. Read the section off the front and the field off
    // the back; whatever is between is the name, dots and all. Splitting
    // positionally reported the good case as missing, which is the shape of
    // this mistake: a rule that fires on a correct contract.
    let (section, rest) = target.split_once('.')?;
    let (middle, field) = rest.rsplit_once('.')?;
    match section {
        "event_chains" => m
            .manifest
            .paths
            .get(middle)
            .is_some_and(|p| path_field_declared(p, field))
            .then_some((OverrideSite::ScopePath { name: middle }, field)),
        "topics" => m
            .manifest
            .topics
            .get(middle)
            .is_some_and(|t| match field {
                "rate" => t.rate_hz.is_some(),
                _ => false,
            })
            .then_some((OverrideSite::Topic { name: middle }, field)),
        "nodes" => {
            // `<node>.<pub|sub|paths>.<name>`: the infix is the only fixed
            // token, and a node name may hold dots as readily as a path.
            for infix in ["pub", "sub", "paths"] {
                let pat = format!(".{infix}.");
                let Some(at) = middle.rfind(&pat) else {
                    continue;
                };
                let node = &middle[..at];
                let name = &middle[at + pat.len()..];
                let Some(n) = m.manifest.nodes.get(node) else {
                    continue;
                };
                let declared = match infix {
                    "paths" => n
                        .paths
                        .get(name)
                        .is_some_and(|p| path_field_declared(p, field)),
                    "pub" => n
                        .publishers
                        .get(name)
                        .is_some_and(|e| endpoint_field_declared(e, field)),
                    _ => n
                        .subscribers
                        .get(name)
                        .is_some_and(|e| endpoint_field_declared(e, field)),
                };
                if !declared {
                    return None;
                }
                let site = match infix {
                    "paths" => OverrideSite::NodePath { node, name },
                    "pub" => OverrideSite::Pub { node, name },
                    _ => OverrideSite::Sub { node, name },
                };
                return Some((site, field));
            }
            None
        }
        _ => None,
    }
}

/// The requirement a mode override names, in its scope's own names (see
/// [`override_site`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum OverrideSite<'t> {
    /// `paths.<name>`: one of the scope's own paths.
    ScopePath { name: &'t str },
    /// `topics.<name>`.
    Topic { name: &'t str },
    /// `nodes.<node>.paths.<name>`.
    NodePath { node: &'t str, name: &'t str },
    /// `nodes.<node>.pub.<name>`.
    Pub { node: &'t str, name: &'t str },
    /// `nodes.<node>.sub.<name>`.
    Sub { node: &'t str, name: &'t str },
}

fn path_field_declared(p: &ros_launch_manifest_types::PathDecl, field: &str) -> bool {
    match field {
        "max_latency" => p.max_latency.is_some(),
        "min_latency" => p.min_latency.is_some(),
        "max_jitter" => p.max_jitter.is_some(),
        _ => false,
    }
}

fn endpoint_field_declared(e: &ros_launch_manifest_types::EndpointProps, field: &str) -> bool {
    match field {
        "min_rate" => e.min_rate_hz.is_some(),
        "max_rate" => e.max_rate_hz.is_some(),
        "max_outage" => e.max_outage.is_some(),
        "max_latency" => e.max_latency.is_some(),
        "max_transport" => e.max_transport.is_some(),
        _ => false,
    }
}

// ---------------------------------------------------------------------------
// Phase 72 — criticality from hazards
// ---------------------------------------------------------------------------

/// The nodes that carry a degradation level's command from its reaction's
/// output topics `from` on to a topic it `commands` (`to`), #21. A hop
/// follows the reaction walk's rules past the guard: a subscriber's
/// `fault_reaction` reaction, else the paths its endpoint triggers, else (a
/// `state: true` subscriber) the node's timer paths, which read it. A node
/// is on the command path when one of its hops leaves a topic downstream of
/// `from` and lands on a topic that reaches `to`; what feeds those nodes
/// from elsewhere is not downstream of the level and is not returned.
fn command_path_nodes(
    from: &[String],
    to: &[&str],
    topics: &BTreeMap<String, ResolvedTopic>,
    node_paths: &[ResolvedNodePath],
    graph: &super::manifest_graph::GlobalDataflowGraph,
) -> BTreeSet<String> {
    if to.is_empty() {
        return BTreeSet::new();
    }
    // Every hop out of a topic: (node, the topic it publishes onto).
    let hops = |t: &str| -> Vec<(String, String)> {
        let Some(topic) = topics.get(t) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for sub_ref in &topic.subscribers {
            let Some((node, ep)) = split_endpoint_ref_for_check(sub_ref) else {
                continue;
            };
            let props = graph.nodes.get(&node).and_then(|n| n.subscribers.get(&ep));
            let mine = |p: &&ResolvedNodePath| p.node_fqn == node;
            let mut paths: Vec<&ResolvedNodePath> =
                match props.and_then(|p| p.on_violation.as_ref()) {
                    Some(ov) => node_paths
                        .iter()
                        .filter(mine)
                        .filter(|p| p.path_name == ov.reaction)
                        .collect(),
                    None => node_paths
                        .iter()
                        .filter(mine)
                        .filter(|p| {
                            matches!(
                                p.path.effective_trigger(),
                                ros_launch_manifest_types::EffectiveTrigger::Input(ref eps)
                                    if eps.contains(&ep)
                            )
                        })
                        .collect(),
                };
            if paths.is_empty()
                && props.is_some_and(|p| p.on_violation.is_none() && p.state == Some(true))
            {
                paths = node_paths
                    .iter()
                    .filter(mine)
                    .filter(|p| {
                        matches!(
                            p.path.effective_trigger(),
                            ros_launch_manifest_types::EffectiveTrigger::Timer { .. }
                        )
                    })
                    .collect();
            }
            for p in paths {
                for out_ep in &p.path.output {
                    let r = format!("{node}/{out_ep}");
                    for (u, tu) in topics {
                        if tu.publishers.contains(&r) {
                            out.push((node.clone(), u.clone()));
                        }
                    }
                }
            }
        }
        out
    };
    // Forward from the reaction's output: every hop downstream of it.
    let mut edges: Vec<(String, String, String)> = Vec::new();
    let mut seen: HashSet<String> = from.iter().cloned().collect();
    let mut frontier: Vec<String> = from.to_vec();
    while let Some(t) = frontier.pop() {
        if to.contains(&t.as_str()) {
            continue; // the commanded topic ends the path
        }
        for (node, u) in hops(&t) {
            if seen.insert(u.clone()) {
                frontier.push(u.clone());
            }
            edges.push((t.clone(), node, u));
        }
    }
    // Backward from the commanded topics: a hop landing on a topic that
    // reaches one is on the path, and so is the topic it leaves.
    let mut reaches: HashSet<String> = to.iter().map(|t| t.to_string()).collect();
    let mut nodes: BTreeSet<String> = BTreeSet::new();
    loop {
        let mut grew = false;
        for (t, node, u) in &edges {
            if reaches.contains(u) {
                nodes.insert(node.clone());
                grew |= reaches.insert(t.clone());
            }
        }
        if !grew {
            break;
        }
    }
    nodes
}

/// Which nodes a hazard reaches, and why. `criticality-from-hazards.md`'s
/// rule: severity is never a property of a component, it is allocated
/// inward from an outcome. Four ways in:
///
/// - **guards**: the publishers of a guard topic are the elements whose
///   fault IS the hazard, and severity propagates UPSTREAM from them along
///   every causal edge (state edges included — a stale map produces a
///   hazardous plan as surely as a stale scan does). R1: max, never sum.
/// - **detects**: a subscriber of a guard that declares a `fault_reaction`.
/// - **reacts**: every node on the reaction walk to the safe state.
/// - **commands** (#21): a degradation level that `commands` a topic
///   credits every node that carries its reaction's output on to that
///   topic ([`command_path_nodes`]), and the topic's arbiter (its one
///   publisher). Only downstream of the level's reaction: a source that
///   feeds the same arbiter from outside it (a QM controller beside the
///   fallback) is not on the path and inherits nothing.
///
/// Nothing reaching a hazard derives nothing, and its label — if any —
/// stands: that is the underivable case, the same absence-of-information
/// the rate derivation reports as `Unknown`.
fn derive_criticality_from_hazards(
    index: &mut ManifestIndex,
    graph: &super::manifest_graph::GlobalDataflowGraph,
) {
    let hazards = index.hazards.clone();
    let topics = index.topics.clone();
    let services = index.services.clone();
    let node_paths = index.node_paths.clone();
    let scope_paths = index.scope_paths.clone();
    let modes = index.modes.clone();
    let mut diags: Vec<Diagnostic> = Vec::new();
    let mut derived: BTreeMap<String, DerivedCriticality> = BTreeMap::new();

    let mut assign = |node: &str, cand: DerivedCriticality| {
        let replace = derived.get(node).is_none_or(|cur| cand.rank > cur.rank);
        if replace {
            derived.insert(node.to_string(), cand);
        }
    };

    for h in &hazards {
        let Some(level) = &h.decl.integrity else {
            continue;
        };
        let scale = super::extensions::integrity_scale(index, h.scope_id);
        let Some(rank) = scale
            .levels
            .iter()
            .position(|s| s.eq_ignore_ascii_case(level))
        else {
            diags.push(Diagnostic {
                rule_id: "integrity-unknown".to_string(),
                severity: Severity::Error,
                message: format!(
                    "hazard '{}' declares integrity level '{level}', which is not in the scale [{}] \
                     ({}).{}",
                    h.name,
                    scale.levels.join(", "),
                    scale.source,
                    if scale.default {
                        " Use the profile of your standard (`use: { iec61508: \"^1\" }`) or \
                         a local `<name>.profile.yaml` if the scale is no reference profile's"
                    } else {
                        ""
                    }
                ),
                path: format!("hazards.{}.integrity", h.name),
                span: None,
            });
            continue;
        };
        let mk = |role: &'static str| DerivedCriticality {
            level: level.clone(),
            rank,
            scale_len: scale.levels.len(),
            hazard: h.name.clone(),
            role,
            criticality: scale.criticality[rank],
        };

        // Guards: publishers and their upstream causal closure.
        let mut frontier: Vec<String> = Vec::new();
        for g in &h.guards {
            for member in &g.members {
                let Some(topic) = topics.get(member) else {
                    continue;
                };
                for pub_ref in &topic.publishers {
                    if let Some((node, _)) = split_endpoint_ref_for_check(pub_ref) {
                        frontier.push(node);
                    }
                }
                for sub_ref in &topic.subscribers {
                    if let Some((node, ep)) = split_endpoint_ref_for_check(sub_ref)
                        && graph
                            .nodes
                            .get(&node)
                            .and_then(|n| n.subscribers.get(&ep))
                            .is_some_and(|p| p.on_violation.is_some())
                    {
                        assign(&node, mk("detects"));
                    }
                }
            }
        }
        let mut seen: HashSet<String> = HashSet::new();
        while let Some(node) = frontier.pop() {
            if !seen.insert(node.clone()) {
                continue;
            }
            assign(&node, mk("feeds"));
            if let Some(edges) = graph.in_edges.get(&node) {
                for &i in edges {
                    frontier.push(graph.edges[i].from.clone());
                }
            }
        }

        // Reacts: the walk to the safe state, through every level the
        // hazard can land on (play_launch phase 103 D3). The levels are the
        // ones the reaction walk charges (`resolve_ladder`): a chain is one
        // level, `enters: <mode>` is that mode's fallback sequence less the
        // levels the fault removes. Before, only the chain form was read, so
        // a hazard that entered a mode credited no integrity to the nodes
        // that react for it.
        if let Some(reaction_name) = h.decl.entry() {
            let removed = super::value_rules::removed_by(h, index);
            let mut scratch = Vec::new();
            let levels = resolve_ladder(h, reaction_name, &modes, &removed, &mut scratch, "")
                .map(|(rungs, _)| rungs)
                .unwrap_or_default();
            let guards: Vec<String> = h.guards.iter().flat_map(|g| g.members.clone()).collect();
            for (rung, path) in &levels {
                let Some(reaction) = reaction_chain(index, &scope_paths, h.scope_id, path) else {
                    continue;
                };
                let sinks: HashSet<&str> =
                    reaction.output_topics.iter().map(String::as_str).collect();
                if let Some(w) =
                    walk_reaction(&guards, &sinks, &topics, &services, &node_paths, graph)
                {
                    for hop in &w.hops {
                        assign(&hop.node, mk("reacts"));
                    }
                }
                // #21: the level's command path, from its reaction's output
                // to the topic it commands, and that topic's arbiter. The
                // reaction ends where the level is committed; the command
                // it puts on the actuator still runs through these nodes.
                let Some(mode) = modes
                    .iter()
                    .find(|m| m.scope_id == h.scope_id && &m.name == rung)
                else {
                    continue;
                };
                let commanded: Vec<&str> = mode.commands.keys().map(String::as_str).collect();
                for node in command_path_nodes(
                    &reaction.output_topics,
                    &commanded,
                    &topics,
                    &node_paths,
                    graph,
                ) {
                    assign(&node, mk("commands"));
                }
                for t in &commanded {
                    let mut pubs = graph.topic_publishers.get(*t).cloned().unwrap_or_default();
                    pubs.sort();
                    pubs.dedup();
                    if let [arbiter] = pubs.as_slice() {
                        assign(arbiter, mk("commands"));
                    }
                }
            }
        }
    }

    // The label against the derivation: a second copy of something the
    // hazards already determine, or a disagreement nothing else would catch.
    let labels: Vec<(String, String)> = index
        .manifests
        .values()
        .flat_map(|m| {
            m.manifest.nodes.iter().filter_map(|(name, d)| {
                d.criticality
                    .as_ref()
                    .map(|c| (resolve_node_fqn(index, m.scope_id, &m.ns, name), c.clone()))
            })
        })
        .collect();
    for (node, label) in labels {
        let Some(d) = derived.get(&node) else {
            continue; // underivable: no hazard reaches this node; the label stands
        };
        let declared = super::sched_derive::parse_criticality_label(&label);
        let bucket = d.bucket();
        if declared == bucket {
            diags.push(Diagnostic {
                rule_id: "derivable-criticality".to_string(),
                severity: Severity::Error,
                message: format!(
                    "node {node} declares criticality '{label}', which the hazards already \
                     derive ({} {} hazard '{}'). A hazard reaches this node, so its criticality \
                     is derived, never written. Fix: delete `criticality: {label}`",
                    d.level, d.role, d.hazard
                ),
                path: format!("nodes.{node}.criticality"),
                span: None,
            });
        } else {
            diags.push(Diagnostic {
                rule_id: "criticality-mismatch".to_string(),
                severity: Severity::Error,
                message: format!(
                    "node {node} declares criticality '{label}', but it {} hazard '{}' ({}), \
                     which derives {}. A hazard reaches this node, so its criticality is \
                     derived, never written, and the derivation is what schedules it. Fix: \
                     delete `criticality: {label}` (if the derived value is wrong, the \
                     hazard's integrity level is)",
                    d.role,
                    d.hazard,
                    d.level,
                    bucket.map_or("no criticality".to_string(), |b| format!("{b:?}")
                        .to_lowercase())
                ),
                path: format!("nodes.{node}.criticality"),
                span: None,
            });
        }
    }

    diags.sort_by(|a, b| a.path.cmp(&b.path));
    index.merge_diagnostics.extend(diags);
    index.derived_criticality = derived;
}

/// The second derivable copy (phase 70 W3): a publisher's `min_rate_hz`.
///
/// `topics.<t>.rate_hz` was the first field shown to be a consequence of the
/// timers. A publisher's `min_rate_hz` is the same number one hop earlier —
/// the rate the endpoint promises — and on `rt_workspace` five of the nine
/// copies of `100` were this field. Measured on the corpus by
/// `scripts/derivation_census.py`, which is what this rule exists to feed.
///
/// Attribution is per TOPIC, so it is only made where the topic has exactly
/// one publisher: with several, the derived rate is their sum and dividing it
/// back out would present a bound as a rate.
///
/// - **`derivable-min-rate`** (info) — the promise equals the derived rate:
///   a second copy, deletable.
/// - **`min-rate-mismatch`** (warning) — the promise EXCEEDS the derived
///   rate: the endpoint guarantees more than the timers driving it can
///   produce. Nothing else checks this once `topics.<t>.rate_hz` is deleted,
///   because `rate-hierarchy` reads only the declared topic rate.
/// - A promise BELOW the derived rate is a loose lower bound and gets
///   nothing: it is true, just not tight.
///
/// The subscriber side is a REQUIREMENT, not a copy, so it is never
/// "derivable" — but the same deletion leaves it unchecked, so a subscriber
/// asking for more than the graph delivers is **`derived-rate-hierarchy`**
/// (error). `rate-hierarchy` keeps its name for the declared-topic-rate
/// form; this is the form that survives the declaration's retirement, and it
/// is judged as that form is: an error, a `state` subscriber exempt. The
/// derived rate is the exact sum of its publishers' (any unknown contributor
/// makes it unknown, and it is not derived), so a requirement above it is as
/// certain a contradiction as a `max_rate` below it, which
/// `check_cross_scope_max_rate` reports as `error[rate-hierarchy]`.
fn derive_and_check_endpoint_rates(
    index: &mut ManifestIndex,
    graph: &super::manifest_graph::GlobalDataflowGraph,
) {
    let agrees = |a: f64, b: f64| (a - b).abs() <= a.abs().max(b.abs()) * 1e-6;
    let mut diags: Vec<Diagnostic> = Vec::new();

    for (fqn, topic) in &index.topics {
        let Some(hz) = topic.derived_rate_hz else {
            continue;
        };

        if topic.publishers.len() == 1 {
            let pub_ref = &topic.publishers[0];
            if let Some((node_fqn, ep)) = split_endpoint_ref_for_check(pub_ref)
                && let Some(declared) = graph
                    .nodes
                    .get(&node_fqn)
                    .and_then(|n| n.publishers.get(&ep))
                    .and_then(|p| p.min_rate_hz.hz())
            {
                let path = format!("nodes.{node_fqn}.pub.{ep}.min_rate");
                if agrees(declared, hz) {
                    diags.push(Diagnostic {
                        rule_id: "derivable-min-rate".to_string(),
                        severity: Severity::Info,
                        message: format!(
                            "publisher '{pub_ref}' promises min_rate {declared} Hz, which the \
                             graph already derives for '{fqn}' from the timers that drive it. \
                             The declaration is redundant and can be deleted"
                        ),
                        path,
                        span: None,
                    });
                } else if declared > hz {
                    diags.push(Diagnostic {
                        rule_id: "min-rate-mismatch".to_string(),
                        severity: Severity::Warning,
                        message: format!(
                            "publisher '{pub_ref}' promises min_rate {declared} Hz on '{fqn}', \
                             but the timers that drive it derive only {hz:.4} Hz. The endpoint \
                             guarantees more than its own triggers can produce"
                        ),
                        path,
                        span: None,
                    });
                }
            }
        }

        for sub_ref in &topic.subscribers {
            if let Some((node_fqn, ep)) = split_endpoint_ref_for_check(sub_ref)
                && let Some(needed) = graph
                    .nodes
                    .get(&node_fqn)
                    .and_then(|n| n.subscribers.get(&ep))
                    .filter(|p| !p.state.unwrap_or(false))
                    .and_then(|p| p.min_rate_hz.hz())
                && needed > hz
                && !agrees(needed, hz)
            {
                diags.push(Diagnostic {
                    rule_id: "derived-rate-hierarchy".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "subscriber '{sub_ref}' requires min_rate {needed} Hz on '{fqn}', but \
                         the timers that drive it derive only {hz:.4} Hz. The requirement \
                         cannot be met by any scheduling assignment — the source is too slow"
                    ),
                    path: format!("nodes.{node_fqn}.sub.{ep}.min_rate"),
                    span: None,
                });
            }
        }
    }

    diags.sort_by(|a, b| a.path.cmp(&b.path));
    index.merge_diagnostics.extend(diags);
}

/// Build the global dataflow graph and verify each scope path's
/// declared `max_latency_ms` against the critical path between its
/// input and output topics within the scope's subtree.
///
/// This is the topology-aware replacement for the per-manifest
/// `chain-latency` sum check (which was incorrect for parallel branches).
fn check_scope_path_critical_path(
    index: &mut ManifestIndex,
    all_modes: &super::manifest_graph::GlobalDataflowGraph,
) {
    use super::manifest_graph::{critical_path, subgraph_for_scope_path, subtree_scope_ids};

    // Snapshot scope paths to avoid borrow conflict with merge_diagnostics.
    let scope_paths = index.scope_paths.clone();
    let mut superseded: Vec<(usize, String)> = Vec::new();

    for scope_path in &scope_paths {
        let Some(declared) = scope_path.path.max_latency.ms() else {
            continue;
        };
        // `in_mode:` (rlm v0.3.59, autoware-contract #122): a chain judged at
        // a node-internal mode routes over the paths that run in it; a node
        // path that runs only at another value of a mode it fixes is off its
        // routes, in the nominal search and the walk alike.
        let moded;
        let graph = if scope_path.path.in_mode.is_empty() {
            all_modes
        } else {
            moded = all_modes.running_in(&scope_path.path.in_mode);
            &moded
        };
        let moded_paths: Vec<ResolvedNodePath>;
        let node_paths: &[ResolvedNodePath] = if scope_path.path.in_mode.is_empty() {
            &index.node_paths
        } else {
            moded_paths = index
                .node_paths
                .iter()
                .filter(|p| p.path.runs_in(&scope_path.path.in_mode))
                .cloned()
                .collect();
            &moded_paths
        };
        // `route:` (rlm v0.3.54): which of the chain's routes its bounds are
        // judged on. Latest (the default) is the reading before the key.
        let route = scope_path.path.chain_route();
        let earliest = route == ChainRoute::Earliest;

        let subtree = subtree_scope_ids(index, scope_path.scope_id);
        let subgraph = subgraph_for_scope_path(
            graph,
            subtree,
            &scope_path.input_topics,
            &scope_path.output_topics,
        );

        // A feedback loop (rlm docs/design/feedback-loops.md): its route
        // runs from the loop topic's publication back to it. With no route
        // the walk below has nothing to offer (its ends are one topic), so
        // the chain is reported unrouted, naming the cycle when the loop is
        // an algebraic loop.
        if subgraph.is_loop
            && let Err(failure) = super::manifest_graph::loop_route(&subgraph, route)
        {
            index
                .merge_diagnostics
                .push(loop_unrouted(scope_path, &failure));
            continue;
        }
        let Some(cp) = critical_path(&subgraph, route) else {
            // No route in the nominal dataflow graph: the chain crosses what
            // that graph does not walk (a service call, a request the server
            // latches for its next tick). The reaction walk the hazard rows
            // charge for such a chain (`WalkStart::Topics`, the same inputs
            // and outputs) is its route. Judge the budget on that route and
            // drop the per-manifest sum, which charges every node and every
            // subscriber hop of the manifest whether or not the chain crosses
            // them. A chain neither walk reaches keeps the sum, the only
            // estimate there is.
            let sinks: HashSet<&str> = scope_path
                .output_topics
                .iter()
                .map(String::as_str)
                .collect();
            // rlm K49 (ros-contract #118): a scope's event chain bounds its
            // own subtree, "considering only nodes within the scope's
            // subtree", as derive routes it. The walk used to run over the
            // whole tree's paths, so a chain whose route left its scope (the
            // MRM levels, autoware-contract #144) was judged here and skipped
            // by derive. It walks only the subtree's paths now; a chain that
            // needs a node outside it is unrouted, as derive's NoEndpoints.
            let in_scope: Vec<ResolvedNodePath> = node_paths
                .iter()
                .filter(|p| subgraph.contains_node(&p.node_fqn))
                .cloned()
                .collect();
            let Some(w) = walk_chain(
                &scope_path.input_topics,
                &sinks,
                &index.topics,
                &index.services,
                &in_scope,
                graph,
            ) else {
                // autoware-contract #46: no route at all. Say so, naming the
                // end the graph has nothing at, rather than move on in
                // silence while the bounds table lists the budget as judged.
                let unrouted = chain_unrouted(scope_path, &subgraph, graph, &index.services);
                index.merge_diagnostics.push(unrouted);
                index
                    .unrouted_chains
                    .insert((scope_path.scope_id, scope_path.path_name.clone()));
                continue;
            };
            superseded.push((scope_path.scope_id, scope_path.path_name.clone()));
            // The reaction walk keeps the worst of its branches; it derives
            // no earliest route. Say so rather than judge a different route
            // than the one the chain states in silence.
            if earliest {
                index.merge_diagnostics.push(Diagnostic {
                    rule_id: "chain-latest-route".to_string(),
                    severity: Severity::Info,
                    message: format!(
                        "event chain '{}' (scope {}) states route: earliest, but no nominal \
                         route reaches its output (it crosses a service call or a latched \
                         request), and the reaction walk that routes it derives only the \
                         latest route: it is judged on that route, {:.2}ms",
                        scope_path.path_name, scope_path.scope_id, w.route_ms,
                    ),
                    path: format!("event_chains.{}", scope_path.path_name),
                    span: None,
                });
            }
            if w.route_ms > declared {
                let route: Vec<String> = w.hops.iter().map(ToString::to_string).collect();
                index.merge_diagnostics.push(Diagnostic {
                    rule_id: "chain-latency".to_string(),
                    severity: Severity::Warning,
                    message: format!(
                        "event chain '{}' (scope {}) max_latency_ms ({}) is less than its \
                         reaction route: {} = {:.2}ms",
                        scope_path.path_name,
                        scope_path.scope_id,
                        declared,
                        route.join(" -> "),
                        w.route_ms,
                    ),
                    path: format!("event_chains.{}", scope_path.path_name),
                    span: None,
                });
            }
            continue;
        };

        // The topology-aware verdict SUPERSEDES the per-manifest sum for this
        // path. The fallback sums every node in the manifest, which its own
        // rule documents as "pessimistic for parallel (fork-join) topologies";
        // once a real route exists, leaving both in place reports two
        // different totals for one path and sends an author chasing the wrong
        // one. Suppressed only where a route was actually computed — a scope
        // path with no traceable route keeps the fallback, which is then the
        // only estimate available.
        superseded.push((scope_path.scope_id, scope_path.path_name.clone()));

        // `jitter-feasibility`: a clock crossing contributes its WHOLE period
        // to end-to-end jitter, whatever the callback costs — a message
        // arriving just after a tick waits a full period, one arriving just
        // before waits none. So sampling jitter alone can exceed a declared
        // `max_jitter`, and when it does no scheduling assignment can help:
        // the only fixes are a faster boundary rate or a looser requirement.
        // Same structural-infeasibility shape as `chain-sampling-feasibility`.
        //
        // This is the half of the jitter requirement that needs no best-case
        // fact. Execution jitter needs `min_latency`, which is optional and
        // usually measured; sampling jitter is derivable from the trigger
        // alone.
        if let Some(max_jitter) = scope_path.path.max_jitter.ms()
            && cp.sampling_cost_ms > max_jitter
        {
            index.merge_diagnostics.push(Diagnostic {
                rule_id: "jitter-feasibility".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "event chain '{}' (scope {}) declares max_jitter ({max_jitter:.2}ms) below \
                     the sampling jitter its own route already carries ({:.2}ms, one period and \
                     its declared release jitter per clock boundary crossed: {}). No priority \
                     assignment can reduce this \
                     — raise the boundary's rate or the requirement",
                    scope_path.path_name,
                    scope_path.scope_id,
                    cp.sampling_cost_ms,
                    cp.route_label(),
                ),
                path: format!("event_chains.{}.max_jitter", scope_path.path_name),
                span: None,
            });
        }

        // `chain-sampling-feasibility`: the sampling term ALONE meeting or
        // exceeding the budget is a different and worse statement than the
        // total exceeding it. A total over budget may be fixable by
        // scheduling; a sampling cost over budget cannot be fixed by any
        // priority assignment, because it is the time the route spends waiting
        // for clocks rather than running. The only fixes are a faster boundary
        // or a looser budget.
        //
        // Carried over from the retired `chain-sampling-feasibility`, which
        // said the same thing about an authored chain. Emitted BEFORE
        // `chain-latency` so the structural verdict reads first — the budget
        // warning necessarily fires too, and on its own it invites an author
        // to go optimise callbacks that are not the problem.
        if cp.sampling_cost_ms >= declared {
            index.merge_diagnostics.push(Diagnostic {
                rule_id: "chain-sampling-feasibility".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "event chain '{}' (scope {}) is structurally infeasible: sampling cost \
                     alone ({:.2}ms, one period and its declared release jitter per clock boundary \
                     crossed, and each sampled read's wait for its reader: {}{}) meets or \
                     exceeds the declared max_latency ({declared}ms). No priority assignment \
                     can reduce this — raise the boundary's rate or the budget",
                    scope_path.path_name,
                    scope_path.scope_id,
                    cp.sampling_cost_ms,
                    cp.route_label(),
                    if earliest { ", its earliest route" } else { "" },
                ),
                path: format!("event_chains.{}", scope_path.path_name),
                span: None,
            });
        }

        // Design issue 65: a read by an input-triggered path waits for its
        // trigger, and where nothing states that gap the total charges it
        // nothing. Absent is not zero, so say which reads. Every branch the
        // total was decided over counts, not the route alone: an unknown wait
        // read as 0 can make its branch lose and still be the longer (#0139).
        // Where the total fits, it is only a lower bound, so the chain is not
        // shown to fit: a warning, not an info (#0134). Where it does not fit,
        // `chain-latency` already says so and this stays an info.
        let mut unknown_reads = cp.decided.unknown_reads.clone();
        for r in &cp.unknown_reads {
            if !unknown_reads.contains(r) {
                unknown_reads.push(r.clone());
            }
        }
        unknown_reads.sort();
        unknown_reads.dedup();
        if !unknown_reads.is_empty() {
            let fits = cp.total_ms <= declared;
            index.merge_diagnostics.push(Diagnostic {
                rule_id: "read-wait-unknown".to_string(),
                severity: if fits {
                    Severity::Warning
                } else {
                    Severity::Info
                },
                message: format!(
                    "event chain '{}' (scope {}): {} read{} a sampled input when {} \
                     trigger arrives, and the wait for it is unknown (no `max_outage` on the \
                     triggering subscription, no rate for its topic), so the route charges it \
                     nothing{}",
                    scope_path.path_name,
                    scope_path.scope_id,
                    unknown_reads.join(", "),
                    if unknown_reads.len() == 1 { "s" } else { "" },
                    if unknown_reads.len() == 1 {
                        "its"
                    } else {
                        "their"
                    },
                    if fits {
                        format!(
                            ": its {:.2}ms is a lower bound, so max_latency ({declared}ms) \
                             is not shown to hold. State the wait to judge it",
                            cp.total_ms
                        )
                    } else {
                        String::new()
                    },
                ),
                path: format!("event_chains.{}", scope_path.path_name),
                span: None,
            });
        }

        if cp.total_ms > declared {
            index.merge_diagnostics.push(Diagnostic {
                rule_id: "chain-latency".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "event chain '{}' (scope {}) max_latency_ms ({}) is less than \
                     {}: {} = {:.2}ms{}",
                    scope_path.path_name,
                    scope_path.scope_id,
                    declared,
                    if earliest {
                        "its earliest route (route: earliest)"
                    } else {
                        "critical path"
                    },
                    cp.route_label(),
                    cp.total_ms,
                    // Name the sampling term when there is one, the way
                    // `chain-budget` does: it is the part of the total that no
                    // priority assignment can remove, so an author reading
                    // "reduce this" needs to know how much of it is not theirs
                    // to reduce.
                    if cp.sampling_cost_ms > 0.0 {
                        format!(
                            " ({:.2}ms event-segment + {:.2}ms sampling_cost)",
                            cp.total_ms - cp.sampling_cost_ms,
                            cp.sampling_cost_ms
                        )
                    } else {
                        String::new()
                    },
                ),
                path: format!("event_chains.{}", scope_path.path_name),
                span: None,
            });
        }

        // `chain-latest-route` (info, rlm v0.3.54): an earliest chain is
        // judged on the route that delivers first; the route that delivers
        // last is a fact about the system too (a fully replanned output, say),
        // so it is named beside the verdict rather than dropped.
        if earliest
            && let Some(latest) = critical_path(&subgraph, ChainRoute::Latest)
            && latest.total_ms > cp.total_ms + 1e-9
        {
            let split = |total: f64, sampling: f64| {
                if sampling > 0.0 {
                    format!(
                        " ({:.2}ms event-segment + {:.2}ms sampling_cost)",
                        total - sampling,
                        sampling
                    )
                } else {
                    String::new()
                }
            };
            index.merge_diagnostics.push(Diagnostic {
                rule_id: "chain-latest-route".to_string(),
                severity: Severity::Info,
                message: format!(
                    "event chain '{}' (scope {}) is judged on its earliest route (route: \
                     earliest), {} = {:.2}ms{}; its latest route, by which every route has \
                     delivered, is {} = {:.2}ms{}",
                    scope_path.path_name,
                    scope_path.scope_id,
                    cp.route_label(),
                    cp.total_ms,
                    split(cp.total_ms, cp.sampling_cost_ms),
                    latest.route_label(),
                    latest.total_ms,
                    split(latest.total_ms, latest.sampling_cost_ms),
                ),
                path: format!("event_chains.{}", scope_path.path_name),
                span: None,
            });
        }
    }

    // Drop the per-manifest sum for every path a real route was found for.
    // The fallback sums EVERY node in the manifest — its own rule documents
    // that as "pessimistic for parallel (fork-join) topologies" — so once a
    // route exists, leaving both in place reports two different totals for one
    // path and sends an author chasing the wrong one. Suppressed only where a
    // route was computed: a path with no traceable route keeps the fallback,
    // which is then the only estimate there is.
    for (scope_id, path_name) in superseded {
        let key = format!("event_chains.{path_name}");
        if let Some(m) = index.manifests.get_mut(&scope_id) {
            let before = m.diagnostics.len();
            m.diagnostics
                .retain(|d| !(d.rule_id == "chain-latency" && d.path == key));
            let dropped = before - m.diagnostics.len();
            index.total_warnings = index.total_warnings.saturating_sub(dropped);
        }
    }
}

/// `chain-unrouted` (warning, autoware-contract #46): an event chain with a
/// `max_latency` that neither the nominal route search nor the reaction walk
/// can route in the merged graph. Its budget is judged by nothing; usually
/// the route crosses a scope with no contract, so an end has no producer
/// (or no consumer) the checker can see.
fn chain_unrouted(
    sp: &ResolvedScopePath,
    sub: &super::manifest_graph::ScopeSubgraph<'_>,
    graph: &super::manifest_graph::GlobalDataflowGraph,
    services: &BTreeMap<String, ResolvedService>,
) -> Diagnostic {
    // An input that names a service (rlm v0.3.59, autoware-contract #121)
    // is read by its server.
    let served = |s: &str| {
        services.get(s).is_some_and(|svc| {
            svc.servers.iter().any(|r| {
                split_endpoint_ref_for_check(r).is_some_and(|(n, _)| sub.contains_node(&n))
            })
        })
    };
    let unpublished: Vec<&str> = sp
        .output_topics
        .iter()
        .filter(|t| {
            graph
                .topic_publishers
                .get(*t)
                .is_none_or(|p| !p.iter().any(|n| sub.contains_node(n)))
        })
        .map(String::as_str)
        .collect();
    let unread: Vec<&str> = sp
        .input_topics
        .iter()
        .filter(|t| {
            !served(t)
                && graph
                    .topic_subscribers
                    .get(*t)
                    .is_none_or(|s| !s.iter().any(|n| sub.contains_node(n)))
        })
        .map(String::as_str)
        .collect();
    let mut why: Vec<String> = Vec::new();
    if !unpublished.is_empty() {
        why.push(format!(
            "no contract node of its scope publishes its output {}",
            unpublished.join(", ")
        ));
    }
    if !unread.is_empty() {
        why.push(format!(
            "no contract node of its scope reads its input {}",
            unread.join(", ")
        ));
    }
    // play_launch #251: an input every subscriber of the scope takes only
    // in a path of another mode starts nothing in the chain's modes.
    let idle: Vec<&str> = sp
        .input_topics
        .iter()
        .filter(|t| !unread.contains(&t.as_str()))
        .filter(|t| {
            let subs: Vec<_> = graph
                .topic_sub_endpoints
                .get(*t)
                .into_iter()
                .flatten()
                .filter(|(n, _, _)| sub.contains_node(n))
                .collect();
            !subs.is_empty()
                && subs.iter().all(|(n, ep, _)| {
                    graph
                        .nodes
                        .get(n)
                        .is_some_and(|node| node.idle_inputs.contains(ep))
                })
        })
        .map(String::as_str)
        .collect();
    if !idle.is_empty() {
        let modes: Vec<String> = sp
            .path
            .in_mode
            .iter()
            .map(|(k, v)| format!("{k}: {v}"))
            .collect();
        why.push(format!(
            "in its modes ({}) no running path takes its input {}",
            modes.join(", "),
            idle.join(", ")
        ));
    }
    if why.is_empty() {
        why.push(format!(
            "no declared path leads from {} to {}",
            sp.input_topics.join(", "),
            sp.output_topics.join(", ")
        ));
    }
    Diagnostic {
        rule_id: "chain-unrouted".to_string(),
        severity: Severity::Warning,
        message: format!(
            "event chain '{}' (scope {}) has no route in the contract graph: {}. Its \
             max_latency is judged by nothing until the route's nodes have contracts \
             (a scope with no contract on the way is the usual cause)",
            sp.path_name,
            sp.scope_id,
            why.join("; ")
        ),
        path: format!("event_chains.{}", sp.path_name),
        span: None,
    }
}

/// `chain-unrouted` for a feedback loop: no route from the loop topic's
/// publication back to it, or a cycle with no delay element on the way.
fn loop_unrouted(
    sp: &ResolvedScopePath,
    failure: &super::manifest_graph::LoopFailure,
) -> Diagnostic {
    let why = match failure {
        super::manifest_graph::LoopFailure::Cycle(cycles) => format!(
            "its scope has an algebraic loop, a cycle with no delay element on it ({}), so \
             each message would release the cycle again. Mark the feedback input \
             `sampled: true` and name the path that reads it in `reads:`",
            cycles
                .iter()
                .map(|c| c.join(" -> "))
                .collect::<Vec<_>>()
                .join("; ")
        ),
        super::manifest_graph::LoopFailure::NoRoute => format!(
            "no declared path leads from a publication of {} back to one",
            sp.input_topics.join(", ")
        ),
    };
    Diagnostic {
        rule_id: "chain-unrouted".to_string(),
        severity: Severity::Warning,
        message: format!(
            "feedback loop '{}' (scope {}) has no route in the contract graph: {why}. Its \
             max_latency is judged by nothing until it routes",
            sp.path_name, sp.scope_id
        ),
        path: format!("event_chains.{}", sp.path_name),
        span: None,
    }
}

/// `outage-tightness` (rlm v0.3.48, `drop-tightness`'s successor) on the
/// global graph: an event chain's loss is stated in time, as the
/// `max_outage` of its last subscribers (the subscribers of its outputs). A
/// hop subscriber on the route that states its own `max_outage` may stay
/// silent that long, and its silence reaches an end after the latency from
/// the hop's take to the end's take (each node left adds the largest
/// `max_latency` of its paths, each hop its transport), so rlm's clause
/// `judge_outage_hop` must hold for every hop that leads to an end. The route
/// is the chain's input and output topics and every causal edge between a
/// node reachable from the inputs and one that reaches the outputs, within
/// the chain's scope subtree, so a subscriber declared in another contract
/// of the tree is judged too. rlm's per-manifest rule of the same id sees one
/// manifest; where a route is traced here, its findings are this check's
/// and the per-manifest ones are dropped (as `chain-latency`'s are).
fn check_scope_path_outage_tightness(
    index: &mut ManifestIndex,
    graph: &super::manifest_graph::GlobalDataflowGraph,
) {
    use super::manifest_graph::{subgraph_for_scope_path, subtree_scope_ids};
    use std::collections::{BTreeSet, HashSet, VecDeque};

    // `(node FQN, endpoint, max_outage ms)` of each subscriber of `topics`
    // that states one.
    let outage_subs = |topics: &mut dyn Iterator<Item = &String>| {
        let mut out: Vec<(String, String, f64)> = Vec::new();
        for t in topics {
            for (node, ep, _) in graph.topic_sub_endpoints.get(t).into_iter().flatten() {
                if let Some(ms) = graph
                    .nodes
                    .get(node)
                    .and_then(|n| n.subscribers.get(ep))
                    .and_then(|p| p.max_outage.ms())
                    && !out.iter().any(|(n, e, _)| n == node && e == ep)
                {
                    out.push((node.clone(), ep.clone(), ms));
                }
            }
        }
        out
    };

    let scope_paths = index.scope_paths.clone();
    let mut traced: Vec<(usize, String)> = Vec::new();
    let mut out: Vec<Diagnostic> = Vec::new();
    for sp in &scope_paths {
        let ends = outage_subs(&mut sp.output_topics.iter());
        if ends.is_empty() {
            continue;
        }
        let subtree = subtree_scope_ids(index, sp.scope_id);
        let sub = subgraph_for_scope_path(graph, subtree, &sp.input_topics, &sp.output_topics);
        if sub.sources.is_empty() || sub.sinks.is_empty() {
            continue; // no route: rlm's per-manifest finding stands
        }
        traced.push((sp.scope_id, sp.path_name.clone()));
        let mut fwd: HashSet<String> = sub.sources.iter().cloned().collect();
        let mut queue: VecDeque<String> = sub.sources.iter().cloned().collect();
        while let Some(n) = queue.pop_front() {
            for e in sub.out_causal_edges(&n) {
                if fwd.insert(e.to.clone()) {
                    queue.push_back(e.to.clone());
                }
            }
        }
        let mut bwd: HashSet<String> = sub.sinks.iter().cloned().collect();
        let mut queue: VecDeque<String> = sub.sinks.iter().cloned().collect();
        while let Some(n) = queue.pop_front() {
            for e in graph
                .edges
                .iter()
                .filter(|e| e.to == n && !e.is_state && sub.contains_node(&e.from))
            {
                if bwd.insert(e.from.clone()) {
                    queue.push_back(e.from.clone());
                }
            }
        }
        let on = |n: &str| fwd.contains(n) && bwd.contains(n);
        let mut topics: BTreeSet<String> = sp
            .input_topics
            .iter()
            .chain(sp.output_topics.iter())
            .cloned()
            .collect();
        for e in &graph.edges {
            if !e.is_state && on(&e.from) && on(&e.to) {
                topics.insert(e.topic.clone());
            }
        }
        let hops: Vec<_> = outage_subs(&mut topics.iter())
            .into_iter()
            .filter(|(n, e, _)| !ends.iter().any(|(en, ee, _)| en == n && ee == e))
            .collect();
        for (end_node, end_ep, end_ms) in &ends {
            for (hop_node, hop_ep, hop_ms) in &hops {
                let Some(lat) = route_latency_ms(graph, hop_node, end_node, &on) else {
                    continue; // the hop does not lead to this end
                };
                let Some(finding) =
                    ros_launch_manifest_check::judge_outage_hop(*end_ms, *hop_ms, lat)
                else {
                    continue;
                };
                out.push(Diagnostic {
                    rule_id: "outage-tightness".to_string(),
                    severity: Severity::Warning,
                    message: format!(
                        "{}: event chain '{}': its end '{end_node}/{end_ep}' {finding} at hop \
                         '{hop_node}/{hop_ep}'. Tighten the hop's `max_outage` or relax the end's",
                        super::value_rules::site(
                            index,
                            sp.scope_id,
                            &format!("event_chains.{}", sp.path_name)
                        ),
                        sp.path_name,
                    ),
                    path: format!("event_chains.{}", sp.path_name),
                    span: None,
                });
            }
        }
    }
    for (scope_id, path_name) in traced {
        let key = format!("event_chains.{path_name}");
        if let Some(m) = index.manifests.get_mut(&scope_id) {
            let before = m.diagnostics.len();
            m.diagnostics
                .retain(|d| !(d.rule_id == "outage-tightness" && d.path == key));
            let dropped = before - m.diagnostics.len();
            index.total_warnings = index.total_warnings.saturating_sub(dropped);
        }
    }
    index.merge_diagnostics.extend(out);
}

/// The longest latency from a take at `from` to a take at `to` on the
/// global graph, over causal edges between nodes `on` the route: each node
/// left adds the largest `max_latency` of its paths and each hop its
/// transport, the terms rlm's `outage-tightness` charges. `None` when `to`
/// is not reachable; a cycle is walked once.
fn route_latency_ms(
    graph: &super::manifest_graph::GlobalDataflowGraph,
    from: &str,
    to: &str,
    on: &dyn Fn(&str) -> bool,
) -> Option<f64> {
    fn walk(
        graph: &super::manifest_graph::GlobalDataflowGraph,
        v: &str,
        to: &str,
        on: &dyn Fn(&str) -> bool,
        on_path: &mut std::collections::HashSet<String>,
    ) -> Option<f64> {
        if v == to {
            return Some(0.0);
        }
        if !on_path.insert(v.to_string()) {
            return None;
        }
        let here = graph
            .nodes
            .get(v)
            .map(|n| {
                n.paths
                    .values()
                    .filter_map(|p| p.max_latency.ms())
                    .fold(0.0, f64::max)
            })
            .unwrap_or(0.0);
        let best = graph
            .out_edges
            .get(v)
            .into_iter()
            .flatten()
            .map(|&i| &graph.edges[i])
            .filter(|e| !e.is_state && (e.to == to || on(&e.to)))
            .filter_map(|e| {
                let rest = walk(graph, &e.to, to, on, on_path)?;
                Some(here + e.max_transport_ms.unwrap_or(0.0) + rest)
            })
            .reduce(f64::max);
        on_path.remove(v);
        best
    }
    walk(graph, from, to, on, &mut std::collections::HashSet::new())
}

/// `path-exclusion` — report that a route's total omits blocking it is
/// subject to.
///
/// The critical path sums the latency of each path it crosses, which assumes
/// each runs the moment its message arrives. That is false when the traversed
/// path shares a callback group with another path of the same node: the two
/// serialise, so an arriving message can wait for a sibling already running.
///
/// This **reports** rather than computes. Deciding whether summing is VALID
/// needs only the exclusion relation; bounding the blocking needs a
/// response-time analysis, and the published work reports UNBOUNDED worst-case
/// response times for some chains under the default ROS 2 executor — a result
/// about ROS 2, not about this arithmetic. Turning a silent unsound assumption
/// into a visible one is the part that matters here.
///
/// Only fires where the sibling has a declared `max_latency`, so the note can
/// say how much is at stake rather than gesturing at it.
fn check_route_exclusion_blocking(
    index: &mut ManifestIndex,
    graph: &super::manifest_graph::GlobalDataflowGraph,
) {
    use super::manifest_graph::{critical_path, subgraph_for_scope_path, subtree_scope_ids};

    let scope_paths = index.scope_paths.clone();
    let mut findings: Vec<(String, usize, Vec<String>)> = Vec::new();
    let all_modes = graph;

    for scope_path in &scope_paths {
        // `in_mode:` (rlm v0.3.59): the chain's routes are those of its modes.
        let moded;
        let graph = if scope_path.path.in_mode.is_empty() {
            all_modes
        } else {
            moded = all_modes.running_in(&scope_path.path.in_mode);
            &moded
        };
        let subtree = subtree_scope_ids(index, scope_path.scope_id);
        let subgraph = subgraph_for_scope_path(
            graph,
            subtree,
            &scope_path.input_topics,
            &scope_path.output_topics,
        );
        let Some(cp) = critical_path(&subgraph, scope_path.path.chain_route()) else {
            continue;
        };

        let mut notes: Vec<String> = Vec::new();
        for (node_fqn, path_name) in &cp.vertices {
            let (Some(node), Some(path)) = (graph.nodes.get(node_fqn), path_name.as_deref()) else {
                continue;
            };
            let blockers: Vec<(String, f64)> = node
                .exclusive_siblings_of(path)
                .into_iter()
                .filter_map(|sib| {
                    node.paths
                        .get(&sib)
                        .and_then(|p| p.max_latency.ms())
                        .map(|ms| (sib, ms))
                })
                .collect();
            if blockers.is_empty() {
                continue;
            }
            let worst = blockers.iter().map(|(_, ms)| *ms).fold(0.0_f64, f64::max);
            let names: Vec<&str> = blockers.iter().map(|(n, _)| n.as_str()).collect();
            notes.push(format!(
                "{node_fqn}/{path} may wait for [{}] (up to {worst:.2}ms)",
                names.join(", ")
            ));
        }
        if !notes.is_empty() {
            findings.push((scope_path.path_name.clone(), scope_path.scope_id, notes));
        }
    }

    for (path_name, scope_id, notes) in findings {
        index.merge_diagnostics.push(Diagnostic {
            rule_id: "path-exclusion".to_string(),
            severity: Severity::Info,
            message: format!(
                "event chain '{path_name}' (scope {scope_id}): the critical path assumes each \
                 node runs on arrival, but these traversals serialise with a sibling callback \
                 and may be delayed by it — {}. Declare `concurrency.exclusive` on the node if \
                 they can in fact run concurrently; absent that declaration every path of a \
                 node is assumed to serialise, matching rclcpp's default callback group",
                notes.join("; ")
            ),
            path: format!("event_chains.{path_name}"),
            span: None,
        });
    }
}

/// E2E protection over the merged tree (rlm v0.3.63). rlm's per-manifest
/// rules see one contract, and a subscriber's topic may be protected in the
/// contract that publishes it, so their findings are dropped in
/// `load_manifests` and judged here instead:
/// - `e2e-data-id-duplicate`: two topics of the launch take one Data ID;
/// - `e2e-required-undeclared`: a subscriber's `e2e: required` on a topic
///   that declares no protection in any contract.
fn check_cross_scope_e2e(index: &mut ManifestIndex) {
    use ros_launch_manifest_types::E2eRequirement;
    let mut by_id: BTreeMap<u16, (&String, &ResolvedTopic)> = BTreeMap::new();
    let mut out = Vec::new();
    for (fqn, t) in &index.topics {
        let Some(e) = t.e2e else { continue };
        match by_id.get(&e.data_id) {
            None => {
                by_id.insert(e.data_id, (fqn, t));
            }
            Some((other, _)) => {
                out.push(Diagnostic {
                    rule_id: "e2e-data-id-duplicate".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "topic '{fqn}' takes Data ID {:#06x}, which '{other}' already has: a \
                         receiver checks a frame's Data ID to tell the topics apart, so each \
                         protected topic of the launch needs its own",
                        e.data_id
                    ),
                    path: format!("topics.{fqn}.e2e.data_id"),
                    span: None,
                });
            }
        }
    }
    let mut ids: Vec<usize> = index.manifests.keys().copied().collect();
    ids.sort_unstable();
    for scope_id in ids {
        let rm = &index.manifests[&scope_id];
        for (n, nd) in &rm.manifest.nodes {
            for (ep, props) in &nd.subscribers {
                if props.e2e != Some(E2eRequirement::Required) {
                    continue;
                }
                let ep_fqn = resolve_endpoint_ref(index, scope_id, &rm.ns, &format!("{n}/{ep}"));
                for (fqn, t) in &index.topics {
                    if t.e2e.is_some() || !t.subscribers.contains(&ep_fqn) {
                        continue;
                    }
                    out.push(Diagnostic {
                        rule_id: "e2e-required-undeclared".to_string(),
                        severity: Severity::Error,
                        message: format!(
                            "{}: subscriber '{ep_fqn}' takes only E2E protected samples, and its \
                             topic '{fqn}' declares no protection in any contract: state \
                             `topics.<t>.e2e: {{ data_id: <0..=0xFFFF> }}` where it is declared",
                            rm.file
                        ),
                        path: format!("nodes.{n}.sub.{ep}.e2e"),
                        span: None,
                    });
                }
            }
        }
    }
    index.merge_diagnostics.extend(out);
}

/// Verify the rate hierarchy across merged topics.
///
/// For each topic with `rate_hz` declared:
/// - Each publisher endpoint's `min_rate_hz` must be >= `rate_hz`
///   (publisher must produce at least as fast as the channel rate)
/// - The effective delivery rate `rate_hz * (1 - max / window)` must
///   be >= each subscriber endpoint's `min_rate_hz` (subscriber demand)
///
/// Looks up endpoint properties via the global graph's `GlobalNode` map,
/// which carries each node's pub/sub `EndpointProps`. This makes the
/// check work across scopes — a publisher's rate from `localization.yaml`
/// is checked against a subscriber's demand in `control.yaml`.
fn check_cross_scope_rate_hierarchy(
    index: &mut ManifestIndex,
    graph: &super::manifest_graph::GlobalDataflowGraph,
) {
    // Snapshot topic FQNs to avoid borrow conflict with merge_diagnostics.
    let topics: Vec<(String, ResolvedTopic)> = index
        .topics
        .iter()
        .map(|(k, v)| (k.clone(), v.clone()))
        .collect();

    for (fqn, topic) in &topics {
        check_cross_scope_max_rate(index, graph, fqn, topic);
        // A written rate is an input only where the graph derives none
        // (register K10): there it is the author's assumption about a source
        // the contracts do not describe. A derived rate is judged against
        // the endpoints by `min-rate-mismatch` and `derived-rate-hierarchy`,
        // and the written copy by `rate-mismatch`.
        if topic.derived_rate_hz.is_some() {
            continue;
        }
        let Some(rate) = topic.rate_hz else {
            continue;
        };

        // Check each publisher endpoint's min_rate_hz against rate_hz
        for pub_ref in &topic.publishers {
            let Some((node_fqn, ep_name)) = split_endpoint_ref_for_check(pub_ref) else {
                continue;
            };
            let Some(node) = graph.nodes.get(&node_fqn) else {
                continue;
            };
            let Some(props) = node.publishers.get(&ep_name) else {
                continue;
            };
            let Some(pub_min) = props.min_rate_hz.hz() else {
                continue;
            };
            if pub_min < rate {
                index.merge_diagnostics.push(Diagnostic {
                    rule_id: "rate-hierarchy".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "topic '{fqn}' rate ({rate} Hz) > publisher '{pub_ref}' \
                         min_rate ({pub_min} Hz) — publisher cannot sustain channel rate"
                    ),
                    path: format!("topics.{fqn}.rate"),
                    span: None,
                });
            }
        }

        // Check effective delivery against each subscriber's min_rate_hz
        for sub_ref in &topic.subscribers {
            let Some((node_fqn, ep_name)) = split_endpoint_ref_for_check(sub_ref) else {
                continue;
            };
            let Some(node) = graph.nodes.get(&node_fqn) else {
                continue;
            };
            let Some(props) = node.subscribers.get(&ep_name) else {
                continue;
            };
            // Skip state subscribers — they read latest, no rate guarantee needed
            if props.state.unwrap_or(false) {
                continue;
            }
            let Some(sub_min) = props.min_rate_hz.hz() else {
                continue;
            };
            // rlm v0.3.48 states loss in time (`max_outage`), not as a
            // fraction of the rate, so the delivered rate is the topic's.
            if rate < sub_min {
                index.merge_diagnostics.push(Diagnostic {
                    rule_id: "rate-hierarchy".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "topic '{fqn}' rate ({rate} Hz) < subscriber '{sub_ref}' min_rate \
                         ({sub_min} Hz)"
                    ),
                    path: format!("topics.{fqn}.rate"),
                    span: None,
                });
            }
        }
    }
}

/// `rate-hierarchy`'s ceilings over the merged graph (rlm register K26):
/// `max_rate` is the endpoint's long-run rate from above, judged against
/// the rate the topic carries, derived where the graph derives one, else
/// written. Unlike a floor, no derived rate makes a ceiling loose. A
/// subscriber above its ceiling is overrun whatever the schedule; a
/// publisher's own rate is the topic's only when it is the topic's one
/// publisher, so its ceiling is judged only there.
fn check_cross_scope_max_rate(
    index: &mut ManifestIndex,
    graph: &super::manifest_graph::GlobalDataflowGraph,
    fqn: &str,
    topic: &ResolvedTopic,
) {
    use ros_launch_manifest_types::consequence::{DerivedRate, effective_topic_rate};
    let derived = topic.derived_rate_hz.map(DerivedRate::Hz);
    let Some(rate) = effective_topic_rate(derived.as_ref(), topic.rate_hz) else {
        return;
    };
    let how = if derived.is_some() {
        "derived rate"
    } else {
        "rate"
    };
    let single_publisher = topic.publishers.len() == 1;
    let sides = topic
        .publishers
        .iter()
        .filter(|_| single_publisher)
        .map(|r| (r, true))
        .chain(topic.subscribers.iter().map(|r| (r, false)));
    for (ep_ref, is_pub) in sides {
        let Some((node_fqn, ep_name)) = split_endpoint_ref_for_check(ep_ref) else {
            continue;
        };
        let Some(node) = graph.nodes.get(&node_fqn) else {
            continue;
        };
        let props = if is_pub {
            node.publishers.get(&ep_name)
        } else {
            node.subscribers.get(&ep_name)
        };
        let Some(max) = props.and_then(|p| p.max_rate_hz.hz()) else {
            continue;
        };
        if rate > max {
            let (side, consequence) = if is_pub {
                ("publisher", "it publishes faster than it declares")
            } else {
                ("subscriber", "it will be overrun regardless of scheduling")
            };
            index.merge_diagnostics.push(Diagnostic {
                rule_id: "rate-hierarchy".to_string(),
                severity: Severity::Error,
                message: format!(
                    "topic '{fqn}' {how} ({rate} Hz) > {side} '{ep_ref}' max_rate \
                     ({max} Hz) — {consequence}"
                ),
                path: format!("topics.{fqn}.rate"),
                span: None,
            });
        }
    }
}

/// `rate-hierarchy` across scopes for an on-demand publisher (phase 85 D3,
/// `pub.<ep>.on_demand: true`): it promises no rate, so a topic `rate_hz`
/// beside it is a claim nobody makes, and when every publisher of the topic
/// is on demand a non-`state` subscriber's `min_rate_hz` is a requirement
/// nothing meets. rlm's per-manifest rule already says so when the topic,
/// the publisher and the subscriber are all declared in one manifest; this
/// reports the pairs that span scopes, once.
fn check_cross_scope_on_demand(
    index: &mut ManifestIndex,
    graph: &super::manifest_graph::GlobalDataflowGraph,
) {
    let mut out: Vec<Diagnostic> = Vec::new();
    let endpoint = |ep_ref: &str, publisher: bool| {
        let (node_fqn, ep) = split_endpoint_ref_for_check(ep_ref)?;
        let node = graph.nodes.get(&node_fqn)?;
        let eps = if publisher {
            &node.publishers
        } else {
            &node.subscribers
        };
        eps.get(&ep).map(|p| (node.scope_id, p))
    };
    for (fqn, topic) in &index.topics {
        // Declared in one scope, and the endpoint's node is too: rlm's
        // per-manifest rule has it.
        let local = |scope: usize| topic.scope_ids.len() == 1 && topic.scope_ids[0] == scope;
        let on_demand: Vec<(&String, usize)> = topic
            .publishers
            .iter()
            .filter_map(|r| {
                endpoint(r, true)
                    .filter(|(_, p)| p.aperiodic == Some(true))
                    .map(|(s, _)| (r, s))
            })
            .collect();
        let Some(&(first, first_scope)) = on_demand.first() else {
            continue;
        };
        if let Some(rate) = topic.rate_hz
            && on_demand.iter().any(|(_, s)| !local(*s))
        {
            out.push(Diagnostic {
                rule_id: "rate-hierarchy".to_string(),
                severity: Severity::Error,
                message: format!(
                    "topic '{fqn}' rate ({rate} Hz) beside aperiodic publisher '{first}', which \
                     promises no rate (`aperiodic: true`)"
                ),
                path: format!("topics.{fqn}.rate"),
                span: None,
            });
        }
        if on_demand.len() != topic.publishers.len() {
            continue;
        }
        for sub_ref in &topic.subscribers {
            let Some((sub_scope, props)) = endpoint(sub_ref, false) else {
                continue;
            };
            if props.state == Some(true) || (local(sub_scope) && local(first_scope)) {
                continue;
            }
            if let Some(rate) = props.min_rate_hz.hz() {
                out.push(Diagnostic {
                    rule_id: "rate-hierarchy".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "subscriber '{sub_ref}' requires min_rate ({rate} Hz) of topic '{fqn}', \
                         but every publisher of it is aperiodic (`aperiodic: true` on \
                         '{first}') and promises no rate"
                    ),
                    path: format!("topics.{fqn}"),
                    span: None,
                });
            }
        }
    }
    index.merge_diagnostics.extend(out);
}

/// Build the merged `externals` map from every loaded manifest's
/// top-level `external_topics:` block and per-topic `external:` flag.
/// Keys are qualified to FQN against the declaring scope's namespace.
/// When the same FQN is declared multiple times with different sides,
/// the more permissive side wins (`Both` ≥ either single side).
fn collect_externals(index: &mut ManifestIndex) {
    use ros_launch_manifest_types::ExternalSide;
    let mut externals: BTreeMap<String, ExternalSide> = BTreeMap::new();

    let merge =
        |externals: &mut BTreeMap<String, ExternalSide>, fqn: String, side: ExternalSide| {
            let merged = match externals.get(&fqn).copied() {
                None => side,
                Some(existing) if existing == side => existing,
                Some(_) => ExternalSide::Both,
            };
            externals.insert(fqn, merged);
        };

    for resolved in index.manifests.values() {
        let ns = &resolved.ns;
        for (key, topic) in &resolved.manifest.topics {
            if let Some(side) = topic.external {
                let fqn = qualify_name(ns, key);
                merge(&mut externals, fqn, side);
            }
        }
    }

    index.externals = externals;

    // Services and actions, same shape, own vocabulary.
    use ros_launch_manifest_types::ExternalEndpointSide;
    let mut endpoint_externals: BTreeMap<String, ExternalEndpointSide> = BTreeMap::new();
    let merge_ep = |m: &mut BTreeMap<String, ExternalEndpointSide>,
                    fqn: String,
                    side: ExternalEndpointSide| {
        let merged = match m.get(&fqn).copied() {
            None => side,
            Some(existing) if existing == side => existing,
            Some(_) => ExternalEndpointSide::Both,
        };
        m.insert(fqn, merged);
    };
    for resolved in index.manifests.values() {
        let ns = &resolved.ns;
        for (key, svc) in &resolved.manifest.services {
            if let Some(side) = svc.external {
                merge_ep(&mut endpoint_externals, qualify_name(ns, key), side);
            }
        }
        for (key, act) in &resolved.manifest.actions {
            if let Some(side) = act.external {
                merge_ep(&mut endpoint_externals, qualify_name(ns, key), side);
            }
        }
    }
    index.endpoint_externals = endpoint_externals;
}

/// The 1-based line of a dotted contract key in `src`, or of its nearest
/// ancestor the span index knows (phase 83).
pub(crate) fn contract_line(src: &str, key: &str) -> Option<usize> {
    let spans = ros_launch_manifest_types::SpanIndex::build(src);
    let mut k = key.to_string();
    loop {
        if let Some(r) = spans.get(&k) {
            return Some(src.chars().take(r.start).filter(|c| *c == '\n').count() + 1);
        }
        k = k.rsplit_once('.')?.0.to_string();
    }
}

/// What `consequence::reaction_start` needs beside the path (rlm v0.3.65,
/// register K46): whether a timer path polls the subscription (for a
/// `sampled: true` one, only the paths that read it) and whether only the
/// node's own clock notices the subscription's silence (`application`). Call
/// it after the platform file's realization is folded in, since the
/// mechanism is the target's.
pub(crate) fn reaction_facts(
    graph: &super::manifest_graph::GlobalDataflowGraph,
    node_fqn: &str,
    ep: &str,
    props: &ros_launch_manifest_types::EndpointProps,
    ov: &ros_launch_manifest_types::OnViolation,
) -> ros_launch_manifest_types::consequence::ReactionFacts {
    use ros_launch_manifest_types::{
        FaultKind,
        consequence::{
            Detectors, ReactionFacts, detection_ms, silence_is_noticed_by_the_node, timer_polls,
        },
    };
    let readers = graph.paths_reading(node_fqn, ep);
    let readers: Vec<&str> = readers.iter().map(String::as_str).collect();
    // rlm `NodeDecl::reaction_facts_in` (K54): a QoS event trigger detects
    // within the subscription's effective deadline or lease.
    let qos = graph.sub_qos(node_fqn, ep, props.qos.as_ref());
    let covers = |k: FaultKind| ov.on.is_empty() || ov.on.contains(&k);
    // ros-contract v0.3.69 (#135): when the subscriber detects each fault
    // class, read from the same detectors as `NodeDecl::reaction_facts_in`.
    // A bound that is not stated (or not a number of ms) stays `None`, so a
    // class with no detector is missing, never detected at 0 ms.
    let detectors = Detectors {
        deadline_ms: qos.deadline.map(|d| d.as_millis_f64()),
        lease_ms: qos.lease_duration.map(|d| d.as_millis_f64()),
        max_outage_ms: props.max_outage.as_ref().and_then(|b| b.ms()),
        max_latency_ms: props.max_latency.as_ref().and_then(|b| b.ms()),
        mechanism: ov.mechanism,
    };
    ReactionFacts {
        polls: timer_polls(&ov.reaction, props.state == Some(true), &readers),
        silent: silence_is_noticed_by_the_node(&ov.on, ov.mechanism, props.max_outage.is_some()),
        deadline_ms: qos.deadline.map(|d| d.as_millis_f64()),
        lease_ms: qos.lease_duration.map(|d| d.as_millis_f64()),
        covers_late: covers(FaultKind::Late),
        covers_omission: covers(FaultKind::Omission),
        omission_detection_ms: detection_ms(FaultKind::Omission, &detectors),
        late_detection_ms: detection_ms(FaultKind::Late, &detectors),
    }
}

/// The `reaction-unreachable` message for a named reaction path, saying which
/// of the three reasons applies (rlm K34, K46).
fn unreachable_why(
    sub_ref: &str,
    ep: &str,
    reaction: &str,
    path: &ros_launch_manifest_types::PathDecl,
    facts: ros_launch_manifest_types::consequence::ReactionFacts,
) -> String {
    use ros_launch_manifest_types::EffectiveTrigger;
    match path.effective_trigger() {
        EffectiveTrigger::Input(eps) if facts.silent && eps.iter().any(|e| e == ep) => format!(
            "subscriber '{sub_ref}' declares reaction '{reaction}' for its silence, which the \
             node itself notices (mechanism `application`): {}",
            ros_launch_manifest_types::consequence::SILENT_INPUT_HELP
        ),
        EffectiveTrigger::Timer { rate_hz } if rate_hz > 0.0 && !facts.polls => format!(
            "subscriber '{sub_ref}' is `sampled: true` and declares reaction '{reaction}', a \
             timer path that does not read it: name '{ep}' in that path's `reads:`, or name a \
             path that reads it -- the violation would never start it"
        ),
        _ => format!(
            "subscriber '{sub_ref}' declares reaction '{reaction}', but that path's trigger \
             does not include '{ep}', it is not a timer path that polls it, and it does not \
             read it (`reads:`) -- the violation would never start it"
        ),
    }
}

/// Split an endpoint FQN like `/ns/node/endpoint` into `(node_fqn, endpoint_name)`.
pub(crate) fn split_endpoint_ref_for_check(ep_ref: &str) -> Option<(String, String)> {
    let pos = ep_ref.rfind('/')?;
    let node = &ep_ref[..pos];
    let ep = &ep_ref[pos + 1..];
    if node.is_empty() || ep.is_empty() {
        return None;
    }
    Some((node.to_string(), ep.to_string()))
}

/// Cross-scope QoS pub/sub compatibility check (Issue #45).
///
/// For every merged topic, walk every (publisher, subscriber) pair,
/// compute the effective QoS for each endpoint by overlaying its
/// per-endpoint override on the topic-level default, and apply the
/// DDS offered ≥ requested matrix on `reliability` and `durability`.
/// A field is checked only when both sides have it specified —
/// unspecified fields are skipped (no implicit ROS 2 default is
/// assumed).
fn check_cross_scope_qos_match(
    index: &mut ManifestIndex,
    graph: &super::manifest_graph::GlobalDataflowGraph,
) {
    use ros_launch_manifest_types::{
        QosDecl,
        qos::{Match, QosField, compatible},
    };

    // Snapshot topics to avoid borrow conflict with merge_diagnostics.
    let topics: Vec<(String, ResolvedTopic)> = index
        .topics
        .iter()
        .map(|(k, v)| (k.clone(), v.clone()))
        .collect();

    for (fqn, topic) in &topics {
        let topic_qos = topic.qos.as_ref();

        // Resolve every publisher endpoint to (ref, effective_qos).
        let mut pubs: Vec<(String, QosDecl)> = Vec::new();
        for pub_ref in &topic.publishers {
            let Some((node_fqn, ep_name)) = split_endpoint_ref_for_check(pub_ref) else {
                continue;
            };
            let ep_qos = graph
                .nodes
                .get(&node_fqn)
                .and_then(|n| n.publishers.get(&ep_name))
                .and_then(|p| p.qos.as_ref());
            pubs.push((pub_ref.clone(), QosDecl::effective(topic_qos, ep_qos)));
        }

        let mut subs: Vec<(String, QosDecl)> = Vec::new();
        for sub_ref in &topic.subscribers {
            let Some((node_fqn, ep_name)) = split_endpoint_ref_for_check(sub_ref) else {
                continue;
            };
            let ep_qos = graph
                .nodes
                .get(&node_fqn)
                .and_then(|n| n.subscribers.get(&ep_name))
                .and_then(|p| p.qos.as_ref());
            subs.push((sub_ref.clone(), QosDecl::effective(topic_qos, ep_qos)));
        }

        for (pub_ref, pub_qos) in &pubs {
            for (sub_ref, sub_qos) in &subs {
                // The match is rlm's (`qos::compatible`), one copy for both
                // layers. An unknown value is never compatible (issue #0083):
                // it used to fall through to `_ => true` here. Liveliness and
                // its lease (phase 70 W4) are checked here too, since the
                // party that asserts and the party that times out are rarely
                // in one launch file.
                for f in [
                    QosField::Reliability,
                    QosField::Durability,
                    QosField::Liveliness,
                ] {
                    let (Some(pv), Some(sv)) = (f.get(pub_qos), f.get(sub_qos)) else {
                        continue;
                    };
                    let key = f.key();
                    let (severity, message) = match compatible(f, pv, sv) {
                        Ok(Match::Compatible) => continue,
                        Ok(Match::Incompatible) => (
                            Severity::Error,
                            format!(
                                "incompatible QoS on topic '{fqn}' field '{key}': \
                                 pub '{pub_ref}' offers '{pv}', sub '{sub_ref}' \
                                 requests '{sv}'"
                            ),
                        ),
                        Ok(Match::RmwDefined(why)) => (
                            Severity::Warning,
                            format!(
                                "QoS on topic '{fqn}', pub '{pub_ref}' and sub '{sub_ref}': {why}"
                            ),
                        ),
                        Err(why) => (
                            Severity::Error,
                            format!(
                                "QoS on topic '{fqn}' field '{key}', pub '{pub_ref}' and \
                                 sub '{sub_ref}': {why}"
                            ),
                        ),
                    };
                    index.merge_diagnostics.push(Diagnostic {
                        rule_id: "qos-match".to_string(),
                        severity,
                        message,
                        path: format!("topics.{fqn}.qos.{key}"),
                        span: None,
                    });
                }
                // The QoS periods, `deadline` and `lease_duration`: DDS
                // matches offered <= requested (rlm register K26). One copy
                // of the match, rlm's.
                for m in ros_launch_manifest_types::qos::period_mismatches(pub_qos, sub_qos) {
                    index.merge_diagnostics.push(Diagnostic {
                        rule_id: "qos-match".to_string(),
                        severity: Severity::Error,
                        message: m.message(fqn, pub_ref, sub_ref),
                        path: format!("topics.{fqn}.qos.{}", m.key),
                        span: None,
                    });
                }
            }
        }
    }
}

/// Match scope paths across the scope tree by resolved (input, output)
/// topic identity. When a parent and child both declare a path with
/// the same boundaries, the child's budget must not exceed the parent's.
/// `sync-budget` — a fan-in path's synchronisation window must fit inside its
/// own latency budget.
///
/// The COMPLEMENT of the manifest crate's `sync-feasibility`, which bounds the
/// same window from below (it must be wide enough to span the slowest input's
/// period). This bounds it from above: whatever the synchroniser waits for is
/// time the path has already spent, so a window wider than the path's
/// `max_latency` cannot be met however the system is scheduled.
///
/// Reads the two window fields: `sync.timeout` and `sync.max_interval`. (A
/// path's `tolerance` was a third, the same quantity as `max_interval`;
/// rlm v0.3.16 removed it.)
fn check_sync_window_budget(index: &mut ManifestIndex) {
    let paths = index.node_paths.clone();
    for np in &paths {
        let Some(budget) = np.path.max_latency.ms() else {
            continue;
        };
        // Each window is a lower bound on how long this path can take.
        let mut windows: Vec<(&str, f64)> = Vec::new();
        if let Some(sync) = &np.path.sync {
            if let Some(t) = sync.timeout {
                windows.push(("sync.timeout", t.as_millis_f64()));
            }
            if let Some(mi) = sync.max_interval {
                windows.push(("sync.max_interval", mi.as_millis_f64()));
            }
        }
        for (field, window) in windows {
            if window <= budget {
                continue;
            }
            index.merge_diagnostics.push(Diagnostic {
                rule_id: "sync-budget".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "path '{}' on {} declares {field} ({window:.2}ms) wider than its own \
                     max_latency ({budget:.2}ms). The synchroniser may wait that long before \
                     the callback even starts, so the budget cannot be met by any scheduling \
                     assignment — this is a contradiction in the declaration, not a \
                     performance problem",
                    np.path_name, np.node_fqn,
                ),
                path: format!("nodes.{}.paths.{}", np.node_fqn, np.path_name),
                span: None,
            });
        }
    }
}

/// `lifespan-age` — a subscriber cannot require data older than the topic's
/// `lifespan` allows to exist.
///
/// DDS discards a sample once it is older than `lifespan`, so an endpoint
/// asking for data up to `max_age` old on a topic with a shorter lifespan is
/// asking for samples the middleware has already thrown away. The two
/// declarations contradict each other and no runtime behaviour can satisfy
/// both.
///
/// `lifespan` had exactly three read sites before this — a `model_builder`
/// copy, a merge-equality check and a deprecation lint — and so could not fail
/// anything.
fn check_lifespan_against_age(
    index: &mut ManifestIndex,
    graph: &super::manifest_graph::GlobalDataflowGraph,
) {
    use ros_launch_manifest_types::QosDecl;
    let topics: Vec<(String, Option<QosDecl>, Vec<String>)> = index
        .topics
        .iter()
        .map(|(fqn, t)| (fqn.clone(), t.qos.clone(), t.subscribers.clone()))
        .collect();

    let mut findings: Vec<(String, String, f64, f64)> = Vec::new();
    for (topic_fqn, topic_qos, subscribers) in &topics {
        for ep_ref in subscribers {
            let Some(pos) = ep_ref.rfind('/') else {
                continue;
            };
            let (node_fqn, ep) = (&ep_ref[..pos], &ep_ref[pos + 1..]);
            let Some(props) = graph
                .nodes
                .get(node_fqn)
                .and_then(|n| n.subscribers.get(ep))
            else {
                continue;
            };
            // rlm v0.3.48: a sample's age at take is bounded by the
            // subscriber's `max_latency` (`max_age` before).
            let Some(max_latency) = props.max_latency.ms() else {
                continue;
            };
            let effective = QosDecl::effective(topic_qos.as_ref(), props.qos.as_ref());
            let Some(lifespan) = effective.lifespan.map(|d| d.as_millis_f64()) else {
                continue;
            };
            if max_latency > lifespan {
                findings.push((ep_ref.clone(), topic_fqn.clone(), max_latency, lifespan));
            }
        }
    }

    for (ep_ref, topic, max_latency, lifespan) in findings {
        index.merge_diagnostics.push(Diagnostic {
            rule_id: "lifespan-age".to_string(),
            severity: Severity::Warning,
            message: format!(
                "subscriber '{ep_ref}' accepts data up to {max_latency:.2}ms old (its \
                 `max_latency`), but topic \
                 '{topic}' has lifespan {lifespan:.2}ms — DDS discards a sample once it is \
                 older than its lifespan, so the data this endpoint is willing to use no \
                 longer exists to deliver"
            ),
            path: format!("topics.{topic}.qos.lifespan"),
            span: None,
        });
    }
}

/// `concurrency-decl` — every path named in `concurrency.exclusive` must be a
/// path this node declares.
///
/// Without this the field is decorative: a typo'd or stale path name silently
/// forms a group of one, which changes nothing and reports nothing. The whole
/// point of adding vocabulary is that it is checked — an unchecked field is
/// indistinguishable from a comment.
fn check_concurrency_declaration(index: &mut ManifestIndex) {
    let mut findings: Vec<(usize, String, String, Vec<String>)> = Vec::new();
    for resolved in index.manifests.values() {
        for (node_name, node) in &resolved.manifest.nodes {
            let Some(decl) = &node.concurrency else {
                continue;
            };
            let unknown: Vec<String> = decl
                .exclusive
                .iter()
                .flatten()
                .filter(|p| !node.paths.contains_key(*p))
                .cloned()
                .collect();
            if !unknown.is_empty() {
                let declared: Vec<String> = node.paths.keys().cloned().collect();
                findings.push((
                    resolved.scope_id,
                    node_name.clone(),
                    declared.join(", "),
                    unknown,
                ));
            }
        }
    }
    for (scope_id, node_name, declared, unknown) in findings {
        index.merge_diagnostics.push(Diagnostic {
            rule_id: "concurrency-decl".to_string(),
            severity: Severity::Error,
            message: format!(
                "node '{node_name}' (scope {scope_id}) declares concurrency.exclusive over \
                 path(s) it does not have: {}. Declared paths: [{declared}]. A name that \
                 matches no path forms a group of one, which silently changes nothing",
                unknown.join(", "),
            ),
            path: format!("nodes.{node_name}.concurrency.exclusive"),
            span: None,
        });
    }
}

fn check_path_budget_overflow(index: &mut ManifestIndex) {
    // Build a parent-chain lookup: for each scope ID, the set of all
    // ancestor scope IDs (transitive parents).
    let mut ancestors_of: HashMap<usize, Vec<usize>> = HashMap::new();
    for resolved in index.manifests.values() {
        let chain = ancestor_chain(index, resolved.scope_id);
        ancestors_of.insert(resolved.scope_id, chain);
    }

    // Snapshot scope paths to avoid borrow conflicts
    let paths: Vec<ResolvedScopePath> = index.scope_paths.clone();

    // For each pair (child, ancestor) of paths with matching (input, output),
    // verify child budget ≤ ancestor budget.
    for child in &paths {
        let Some(child_lat) = child.path.max_latency.ms() else {
            continue;
        };
        let Some(ancestors) = ancestors_of.get(&child.scope_id) else {
            continue;
        };
        for ancestor in &paths {
            if !ancestors.contains(&ancestor.scope_id) {
                continue;
            }
            let Some(ancestor_lat) = ancestor.path.max_latency.ms() else {
                continue;
            };
            if !path_endpoints_match(child, ancestor) {
                continue;
            }
            if child_lat > ancestor_lat {
                index.merge_diagnostics.push(Diagnostic {
                    rule_id: "latency-bound-overflow".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "event chain '{}' (scope {}) max_latency_ms ({}) exceeds ancestor \
                         path '{}' (scope {}) max_latency_ms ({}) — child budget cannot \
                         exceed parent budget on the same (input, output) topics",
                        child.path_name,
                        child.scope_id,
                        child_lat,
                        ancestor.path_name,
                        ancestor.scope_id,
                        ancestor_lat,
                    ),
                    path: format!("event_chains.{}", child.path_name),
                    span: None,
                });
            }
        }
    }
}

/// The event chain a hazard's `reaction:` names (rlm K48, v0.3.66): the
/// hazard's own scope first, then each enclosing scope, nearest first. A
/// reaction route that leaves the hazard's scope (an emergency stop ending at
/// the control command) is declared at the scope that holds its route while the
/// hazard stays where its integrity is owned.
pub fn reaction_chain<'a>(
    index: &ManifestIndex,
    paths: &'a [ResolvedScopePath],
    scope_id: usize,
    name: &str,
) -> Option<&'a ResolvedScopePath> {
    reaction_chains(index, paths, scope_id, name)
        .into_iter()
        .next()
}

/// Every chain of this name the hazard's scope and its enclosing scopes
/// declare, nearest first. More than one is a shadowing
/// (`reaction-chain-shadowed`).
fn reaction_chains<'a>(
    index: &ManifestIndex,
    paths: &'a [ResolvedScopePath],
    scope_id: usize,
    name: &str,
) -> Vec<&'a ResolvedScopePath> {
    std::iter::once(scope_id)
        .chain(ancestor_chain(index, scope_id))
        .filter_map(|s| {
            paths
                .iter()
                .find(|p| p.scope_id == s && p.path_name == name)
        })
        .collect()
}

/// `reaction-chain-shadowed` (K48, info): the nearer chain is taken; the
/// message names both chains and both contract files.
fn note_reaction_shadowing(
    index: &ManifestIndex,
    paths: &[ResolvedScopePath],
    h: &ResolvedHazard,
    name: &str,
    at: &str,
    diags: &mut Vec<Diagnostic>,
) {
    let found = reaction_chains(index, paths, h.scope_id, name);
    let [taken, shadowed, ..] = found.as_slice() else {
        return;
    };
    let file = |scope: usize| {
        index.manifests.get(&scope).map_or_else(
            || format!("scope {scope}"),
            |m| m.contract_path.display().to_string(),
        )
    };
    diags.push(Diagnostic {
        rule_id: "reaction-chain-shadowed".to_string(),
        severity: Severity::Info,
        message: format!(
            "hazard '{}' names reaction '{name}': the chain in {} is taken; it shadows the \
             chain of the same name in the enclosing scope's {}",
            h.name,
            file(taken.scope_id),
            file(shadowed.scope_id),
        ),
        path: at.to_string(),
        span: None,
    });
}

/// Build the ancestor chain for a scope ID by walking parent links.
/// Returns scope IDs from immediate parent to root (excluding the scope itself).
pub(crate) fn ancestor_chain(index: &ManifestIndex, scope_id: usize) -> Vec<usize> {
    let mut chain = Vec::new();
    let mut current = scope_id;
    while let Some(parent_opt) = index.scope_parents.get(&current) {
        match parent_opt {
            Some(parent_id) => {
                chain.push(*parent_id);
                current = *parent_id;
            }
            None => break,
        }
    }
    chain
}

/// Check if two scope paths have matching resolved (input, output) topics.
fn path_endpoints_match(a: &ResolvedScopePath, b: &ResolvedScopePath) -> bool {
    if a.scope_id == b.scope_id {
        return false;
    }
    if a.input_topics.len() != b.input_topics.len() {
        return false;
    }
    if a.output_topics.len() != b.output_topics.len() {
        return false;
    }
    for t in &a.input_topics {
        if !b.input_topics.contains(t) {
            return false;
        }
    }
    for t in &a.output_topics {
        if !b.output_topics.contains(t) {
            return false;
        }
    }
    true
}

/// Strip a launch file's extension to get its contract stem, shared by all
/// three resolution channels. `bringup.launch.xml` → `bringup`, likewise for
/// `.launch.py` and `.launch.yaml` (and the bare `.launch`).
pub(crate) fn contract_stem(file: &str) -> &str {
    file.strip_suffix(".launch.xml")
        .or_else(|| file.strip_suffix(".launch.py"))
        .or_else(|| file.strip_suffix(".launch.yaml"))
        .or_else(|| file.strip_suffix(".launch"))
        .unwrap_or(file)
}

/// Resolve the user-overlay contract path for a given scope.
///
/// Layout: `<overlay_root>/<pkg>/launch/<stem>.contract.yaml`
/// If pkg is None, looks in `<overlay_root>/_/launch/<stem>.contract.yaml`.
///
/// `pub(crate)`: also reused by `commands::contract::handle_contract_eject`
/// (Phase 41.4) to compute the destination path for an ejected contract.
pub fn resolve_overlay_path(scope: &ScopeEntry, overlay_root: &Path) -> Option<PathBuf> {
    let file = scope.file()?;
    let stem = contract_stem(file);
    let pkg_dir = scope.pkg().unwrap_or("_");
    Some(
        overlay_root
            .join(pkg_dir)
            .join("launch")
            .join(format!("{stem}.contract.yaml")),
    )
}

/// Resolve the provider-sidecar contract path for a given scope.
///
/// Layout: `<launch-file-dir>/<stem>.contract.yaml`, where the directory
/// comes from the scope origin's canonicalized launch-file path (Phase 40
/// / W1). Returns `None` when the scope has no recorded path (older
/// `record.json` produced before W1, or an origin the parser couldn't
/// resolve to an absolute path) — provider lookup is simply unavailable
/// for that scope.
///
/// `pub(crate)`: also reused by `commands::contract::handle_contract_eject`
/// (Phase 41.4) to find the provider contract to eject.
pub fn resolve_provider_path(scope: &ScopeEntry) -> Option<PathBuf> {
    let origin = scope.origin.as_ref()?;
    let launch_path = origin.path.as_deref()?;
    let dir = Path::new(launch_path).parent()?;
    let stem = contract_stem(&origin.file);
    Some(dir.join(format!("{stem}.contract.yaml")))
}

/// Resolve the contract file for a scope using the two-step channel
/// order: overlay > provider. First channel whose candidate file exists
/// on disk wins; returns the resolved path plus which channel supplied it.
fn resolve_contract_path(
    scope: &ScopeEntry,
    sources: &ContractSources,
) -> Option<(PathBuf, ContractChannel)> {
    // 1. Overlay — <overlay-root>/<pkg>/launch/<stem>.contract.yaml, the
    //    first root (in the order given) that has one.
    for overlay_root in &sources.overlays {
        if let Some(path) = resolve_overlay_path(scope, overlay_root)
            && path.exists()
        {
            return Some((path, ContractChannel::Overlay));
        }
    }

    // 2. Provider — <launch-file-dir>/<stem>.contract.yaml
    if sources.provider {
        match resolve_provider_path(scope) {
            Some(path) if path.exists() => return Some((path, ContractChannel::Provider)),
            Some(_) => {}
            None => {
                debug!(
                    "scope {} ({}/{}): provider lookup skipped — no launch-file path \
                     recorded (record.json predates Phase 40 or origin path unresolved)",
                    scope.id,
                    scope.pkg().unwrap_or("?"),
                    scope.file().unwrap_or("?"),
                );
            }
        }
    }

    None
}

/// Resolve and merge topic declarations from this scope into the index.
///
/// If a topic with the same resolved FQN already exists in the index
/// (from another scope), merge the declarations: validate that contract
/// fields agree, union the publisher/subscriber endpoint lists, and
/// emit `consistency` diagnostics on mismatches.
fn resolve_topics(manifest: &Manifest, scope: &ScopeEntry, index: &mut ManifestIndex) {
    let ns = scope.ns.clone();

    for (topic_name, topic_decl) in &manifest.topics {
        let fqn = qualify_name(&ns, topic_name);

        // Qualify publisher/subscriber endpoint references, reconciling
        // the node part against the launch dump (see `resolve_endpoint_ref`).
        let mut publishers: Vec<String> = Vec::new();
        for ep_ref in &topic_decl.publishers {
            publishers.push(resolve_endpoint_ref(index, scope.id, &ns, ep_ref));
        }
        let mut subscribers: Vec<String> = Vec::new();
        for ep_ref in &topic_decl.subscribers {
            subscribers.push(resolve_endpoint_ref(index, scope.id, &ns, ep_ref));
        }

        if let Some(existing) = index.topics.get_mut(&fqn) {
            // Merge with existing declaration — validate agreement
            merge_topic(
                existing,
                scope,
                topic_name,
                topic_decl,
                publishers,
                subscribers,
                &mut index.merge_diagnostics,
            );
        } else {
            index.topics.insert(
                fqn.clone(),
                ResolvedTopic {
                    derived_from_remaps: false,
                    fqn,
                    msg_type: topic_decl.msg_type.clone(),
                    qos: topic_decl.qos.clone(),
                    publishers,
                    subscribers,
                    rate_hz: topic_decl.rate_hz,
                    // Filled in by `derive_and_check_topic_rates` once the
                    // whole tree is merged — a rate propagates across scopes,
                    // so it cannot be known while one scope is being read.
                    derived_rate_hz: None,
                    lossless: topic_decl.lossless == Some(true),
                    e2e: topic_decl.e2e,
                    depends_on: topic_decl.depends_on.as_ref().map(|t| qualify_name(&ns, t)),
                    scope_ids: vec![scope.id],
                    on_silence_after_ms: topic_decl
                        .on_silence
                        .as_ref()
                        .map(|s| s.after.as_millis_f64()),
                },
            );
        }
    }
}

/// Merge a new topic declaration into an existing ResolvedTopic entry.
/// Validates contract fields agree, unions endpoint lists, emits diagnostics.
/// Which side of a remap this is, when the launch file says so.
///
/// A remap is a NAME MAPPING and carries no direction: `~/input/scan ->
/// /sensing/scan` names the topic, not whether the node reads or writes it.
/// What it does carry is a convention every ROS package in reach follows —
/// `~/input/…`, `~/output/…` — read here and NOWHERE else, so there is one
/// place to correct when it is wrong.
///
/// Anything outside the convention is left UNDECIDED rather than guessed. A
/// wrong direction invents a causal edge that never existed and every graph
/// rule downstream inherits it; a missing one only leaves the graph as
/// sparse as it already was. Measured on Autoware: the convention decides
/// 296 of 371 remaps.
fn remap_direction(from: &str) -> Option<bool> {
    let s = from.trim_start_matches('~').trim_start_matches('/');
    let head = s.split('/').next().unwrap_or("");
    match head {
        "input" | "in" => Some(false),
        "output" | "out" => Some(true),
        // Every node that remaps `/diagnostics` publishes it; the one kind
        // that reads it — an aggregator — names it something else.
        "diagnostics" if s == "diagnostics" => Some(true),
        _ => None,
    }
}

/// Derive topic wiring from the launch file's remaps (phase 76).
///
/// Measured before writing: the Autoware model resolves to 119 nodes and
/// **0 topics**, because `structure.topics` comes from contracts and four
/// scopes of eighty-three have one — while 62 nodes carry 371 remaps that
/// describe the wiring and nothing read them. Every graph rule we have
/// (criticality propagation, `chain-latency`, the fault-reaction walk) was
/// therefore working on almost nothing.
///
/// Three rules keep this honest:
///
/// - **A contract always wins.** A topic a contract declares is never
///   touched: that is a fact an author wrote, this is an inference from a
///   naming convention.
/// - **Undecidable remaps are counted, not guessed** (see
///   [`remap_direction`]).
/// - **Derived topics carry provenance** and `dangling-entity` skips them: a
///   derived topic with no publisher usually means the publisher's remap was
///   one of the undecidable ones — a gap in the inference, not a defect in
///   the system.
fn derive_topics_from_remaps(dump: &LaunchDump, index: &mut ManifestIndex) {
    // A contract topic that states no endpoint at all states only its type
    // (phase 102 E3): its wiring is still the launch tree's.
    let type_only: std::collections::BTreeSet<String> = index
        .topics
        .values()
        .filter(|t| !t.derived_from_remaps && t.publishers.is_empty() && t.subscribers.is_empty())
        .map(|t| t.fqn.clone())
        .collect();
    let mut ambiguous = 0usize;
    let mut derived_topics = 0usize;
    let mut derived_ends = 0usize;

    for record in scheduled_records_from_dump(dump) {
        for (from, to) in &record.remaps {
            // A remap whose target is not a topic path cannot be wired.
            if !to.starts_with('/') {
                continue;
            }
            let Some(is_pub) = remap_direction(from) else {
                ambiguous += 1;
                continue;
            };
            // The endpoint name is the remap's own key: what the node calls
            // this stream, and the closest thing to an endpoint identity a
            // launch file has.
            let ep = from
                .trim_start_matches('~')
                .trim_start_matches('/')
                .replace('/', "_");
            let ep_ref = format!("{}/{ep}", record.fqn);
            if let Some(scope_id) = record.scope_id {
                index
                    .derived_nodes
                    .entry(record.fqn.clone())
                    .or_insert(scope_id);
            }
            let fqn = to.clone();
            let is_new = !index.topics.contains_key(&fqn);
            let entry = index
                .topics
                .entry(fqn.clone())
                .or_insert_with(|| ResolvedTopic {
                    fqn,
                    derived_from_remaps: true,
                    msg_type: String::new(),
                    qos: None,
                    publishers: Vec::new(),
                    subscribers: Vec::new(),
                    rate_hz: None,
                    derived_rate_hz: None,
                    lossless: false,
                    e2e: None,
                    depends_on: None,
                    scope_ids: record.scope_id.into_iter().collect(),
                    on_silence_after_ms: None,
                });
            if is_new {
                derived_topics += 1;
            }
            // A contract declared this topic: its wiring is authored, and an
            // inference must not add to it.
            if !entry.derived_from_remaps && !type_only.contains(&entry.fqn) {
                continue;
            }
            let side = if is_pub {
                &mut entry.publishers
            } else {
                &mut entry.subscribers
            };
            if !side.contains(&ep_ref) {
                side.push(ep_ref);
                derived_ends += 1;
            }
        }
    }

    if derived_topics > 0 || ambiguous > 0 {
        index.merge_diagnostics.push(Diagnostic {
            rule_id: "graph-from-remaps".to_string(),
            severity: Severity::Info,
            message: format!(
                "{derived_topics} topic(s) and {derived_ends} endpoint(s) derived from launch \
                 remaps that no contract declares; {ambiguous} remap(s) name a topic but not a \
                 direction and were left out. A derived edge is an inference from the \
                 `~/input/`–`~/output/` convention, not a declaration: it fills the graph the \
                 causal rules walk, and a contract always overrides it"
            ),
            path: "topics".to_string(),
            span: None,
        });
    }
}

fn merge_topic(
    existing: &mut ResolvedTopic,
    scope: &ScopeEntry,
    topic_name: &str,
    decl: &ros_launch_manifest_types::TopicDecl,
    publishers: Vec<String>,
    subscribers: Vec<String>,
    diagnostics: &mut Vec<Diagnostic>,
) {
    // Validate type agreement (required field, must always match)
    if existing.msg_type != decl.msg_type {
        diagnostics.push(Diagnostic {
            rule_id: "consistency".to_string(),
            severity: Severity::Error,
            message: format!(
                "topic '{}' type mismatch: '{}' (existing) vs '{}' in scope {} ({}/{})",
                existing.fqn,
                existing.msg_type,
                decl.msg_type,
                scope.id,
                scope.pkg().unwrap_or("?"),
                scope.file().unwrap_or("?"),
            ),
            path: format!("topics.{topic_name}.type"),
            span: None,
        });
    }

    // Validate rate_hz agreement (only when both declared)
    if let (Some(a), Some(b)) = (existing.rate_hz, decl.rate_hz) {
        if (a - b).abs() > f64::EPSILON {
            diagnostics.push(Diagnostic {
                rule_id: "consistency".to_string(),
                severity: Severity::Error,
                message: format!(
                    "topic '{}' rate mismatch: {} (existing) vs {} in scope {} ({}/{})",
                    existing.fqn,
                    a,
                    b,
                    scope.id,
                    scope.pkg().unwrap_or("?"),
                    scope.file().unwrap_or("?"),
                ),
                path: format!("topics.{topic_name}.rate"),
                span: None,
            });
        }
    } else if existing.rate_hz.is_none() {
        existing.rate_hz = decl.rate_hz;
    }

    // Validate QoS agreement
    if let (Some(a), Some(b)) = (existing.qos.as_ref(), decl.qos.as_ref()) {
        if !qos_matches(a, b) {
            diagnostics.push(Diagnostic {
                rule_id: "consistency".to_string(),
                severity: Severity::Error,
                message: format!(
                    "topic '{}' qos mismatch in scope {} ({}/{})",
                    existing.fqn,
                    scope.id,
                    scope.pkg().unwrap_or("?"),
                    scope.file().unwrap_or("?"),
                ),
                path: format!("topics.{topic_name}.qos"),
                span: None,
            });
        }
    } else if existing.qos.is_none() {
        existing.qos = decl.qos.clone();
    }

    // `lossless` (rlm v0.3.48) is a requirement: one declaring scope makes
    // the merged topic lossless.
    existing.lossless |= decl.lossless == Some(true);
    // `e2e` (rlm v0.3.63): one Data ID per topic, whichever scope states it.
    match (existing.e2e, decl.e2e) {
        (Some(a), Some(b)) if a.data_id != b.data_id => diagnostics.push(Diagnostic {
            rule_id: "consistency".to_string(),
            severity: Severity::Error,
            message: format!(
                "topic '{}' e2e Data ID mismatch: {:#06x} (existing) vs {:#06x} in scope {} \
                 ({}/{})",
                existing.fqn,
                a.data_id,
                b.data_id,
                scope.id,
                scope.pkg().unwrap_or("?"),
                scope.file().unwrap_or("?"),
            ),
            path: format!("topics.{topic_name}.e2e.data_id"),
            span: None,
        }),
        (None, Some(b)) => existing.e2e = Some(b),
        _ => {}
    }
    if existing.depends_on.is_none() {
        existing.depends_on = decl.depends_on.as_ref().map(|t| qualify_name(&scope.ns, t));
    }

    // Merge endpoint lists (deduplicated)
    for p in publishers {
        if !existing.publishers.contains(&p) {
            existing.publishers.push(p);
        }
    }
    for s in subscribers {
        if !existing.subscribers.contains(&s) {
            existing.subscribers.push(s);
        }
    }

    // Track contributing scope
    if !existing.scope_ids.contains(&scope.id) {
        existing.scope_ids.push(scope.id);
    }
}

/// Compare two QoS declarations for equality.
fn qos_matches(
    a: &ros_launch_manifest_types::QosDecl,
    b: &ros_launch_manifest_types::QosDecl,
) -> bool {
    a.reliability == b.reliability
        && a.durability == b.durability
        && a.depth == b.depth
        && a.history == b.history
        && a.lifespan.map(|d| d.as_millis_f64()) == b.lifespan.map(|d| d.as_millis_f64())
        && a.liveliness == b.liveliness
}

/// Resolve and merge service declarations from this scope into the index.
fn resolve_services(manifest: &Manifest, scope: &ScopeEntry, index: &mut ManifestIndex) {
    let ns = scope.ns.clone();

    for (service_name, service_decl) in &manifest.services {
        let fqn = qualify_name(&ns, service_name);

        let mut servers: Vec<String> = Vec::new();
        for ep_ref in &service_decl.server {
            servers.push(resolve_endpoint_ref(index, scope.id, &ns, ep_ref));
        }
        let mut clients: Vec<String> = Vec::new();
        for ep_ref in &service_decl.client {
            clients.push(resolve_endpoint_ref(index, scope.id, &ns, ep_ref));
        }

        if let Some(existing) = index.services.get_mut(&fqn) {
            // Validate type agreement
            if existing.srv_type != service_decl.srv_type {
                index.merge_diagnostics.push(Diagnostic {
                    rule_id: "consistency".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "service '{}' type mismatch: '{}' vs '{}' in scope {} ({}/{})",
                        existing.fqn,
                        existing.srv_type,
                        service_decl.srv_type,
                        scope.id,
                        scope.pkg().unwrap_or("?"),
                        scope.file().unwrap_or("?"),
                    ),
                    path: format!("services.{service_name}.type"),
                    span: None,
                });
            }

            for s in servers {
                if !existing.servers.contains(&s) {
                    existing.servers.push(s);
                }
            }
            for c in clients {
                if !existing.clients.contains(&c) {
                    existing.clients.push(c);
                }
            }
            if !existing.scope_ids.contains(&scope.id) {
                existing.scope_ids.push(scope.id);
            }
        } else {
            index.services.insert(
                fqn.clone(),
                ResolvedService {
                    fqn,
                    srv_type: service_decl.srv_type.clone(),
                    servers,
                    clients,
                    scope_ids: vec![scope.id],
                    client_calls: BTreeMap::new(),
                },
            );
        }
    }
}

/// R1-P2 — resolve + merge `actions:` (mirror of `resolve_services`;
/// actions share the server/client wiring shape).
fn resolve_actions(manifest: &Manifest, scope: &ScopeEntry, index: &mut ManifestIndex) {
    let ns = scope.ns.clone();

    for (action_name, action_decl) in &manifest.actions {
        let fqn = qualify_name(&ns, action_name);

        // Issue #0055 — reconcile the node part of each ref against the
        // launch dump, exactly as `resolve_topics` and `resolve_services`
        // do. This used to call `qualify_endpoint_ref` directly, which
        // prepends the scope namespace and stops: a ref naming a node the
        // launch file DID declare, under a namespace of the node's own or
        // carrying the `-N` ordinal an unnamed node receives (#0017/#0018),
        // resolved to an FQN that names nothing even though the right
        // answer was sitting in `index.node_identity`. Worse than #0048,
        // where the lookup happened and only the miss was silent.
        let mut servers: Vec<String> = Vec::new();
        for ep_ref in &action_decl.server {
            servers.push(resolve_endpoint_ref(index, scope.id, &ns, ep_ref));
        }
        let mut clients: Vec<String> = Vec::new();
        for ep_ref in &action_decl.client {
            clients.push(resolve_endpoint_ref(index, scope.id, &ns, ep_ref));
        }
        // rlm v0.1.69: `actions.<a>.call` covers every client this scope
        // lists for the action.
        let client_calls: BTreeMap<String, ros_launch_manifest_types::CallMode> = action_decl
            .call
            .map(|c| clients.iter().map(|e| (e.clone(), c)).collect())
            .unwrap_or_default();

        if let Some(existing) = index.actions.get_mut(&fqn) {
            if existing.srv_type != action_decl.action_type {
                index.merge_diagnostics.push(Diagnostic {
                    rule_id: "consistency".to_string(),
                    severity: Severity::Error,
                    message: format!(
                        "action '{}' type mismatch: '{}' vs '{}' in scope {} ({}/{})",
                        existing.fqn,
                        existing.srv_type,
                        action_decl.action_type,
                        scope.id,
                        scope.pkg().unwrap_or("?"),
                        scope.file().unwrap_or("?"),
                    ),
                    path: format!("actions.{action_name}.type"),
                    span: None,
                });
            }
            for s in servers {
                if !existing.servers.contains(&s) {
                    existing.servers.push(s);
                }
            }
            for c in clients {
                if !existing.clients.contains(&c) {
                    existing.clients.push(c);
                }
            }
            existing.client_calls.extend(client_calls);
            if !existing.scope_ids.contains(&scope.id) {
                existing.scope_ids.push(scope.id);
            }
        } else {
            index.actions.insert(
                fqn.clone(),
                ResolvedService {
                    fqn,
                    srv_type: action_decl.action_type.clone(),
                    servers,
                    clients,
                    scope_ids: vec![scope.id],
                    client_calls,
                },
            );
        }
    }
}

/// Resolve node path declarations.
fn resolve_node_paths(manifest: &Manifest, scope: &ScopeEntry, index: &mut ManifestIndex) {
    let ns = scope.ns.clone();

    for (node_name, node_decl) in &manifest.nodes {
        let node_fqn = resolve_node_fqn(index, scope.id, &ns, node_name);

        for (path_name, path_decl) in &node_decl.paths {
            index.node_paths.push(ResolvedNodePath {
                node_fqn: node_fqn.clone(),
                path_name: path_name.clone(),
                path: path_decl.clone(),
                scope_id: scope.id,
            });
        }
    }
}

/// Resolve scope-level path declarations.
///
/// Scope path `input:`/`output:` are topic names (relative or absolute).
/// Resolves each one using the scope's namespace via `qualify_name()`.
///
/// The input side reads [`PathDecl::effective_trigger`], not the legacy
/// `input:` list, because both spellings are live and the `explicit-trigger`
/// lint actively tells authors to migrate to the second one:
///
/// ```yaml
/// paths: { e2e: { input: /a,                     output: [/b] } }   # legacy
/// paths: { e2e: { trigger: { input: [/a] },      output: [/b] } }   # v2
/// ```
///
/// Reading `decl.input` alone made the v2 spelling resolve to ZERO input
/// topics, which does not fail — it produces a scope path with no route, so
/// the mapper falls back to ranking by budget and the derivation is silently
/// not used. Measured on `rt_workspace`: provenance went from
/// `points_to_cmd segment drain 2/2` to `non-chain budget_ms=5` and both the
/// `sched:override-inversion` and incomplete-evidence warnings disappeared,
/// while the two priorities stayed 39/38 by coincidence of the fixture. That
/// is the same false-pass shape phase 68 W4's gate was built to catch, one
/// layer down.
fn resolve_scope_paths(manifest: &Manifest, scope: &ScopeEntry, index: &mut ManifestIndex) {
    let ns = &scope.ns;

    for (path_name, decl) in &manifest.paths {
        // A scope path names two ENDS of a requirement, so only an
        // input-triggered one has a topic to start from; `timer`/`once`/
        // `spontaneous` carry no input endpoint and resolve to an empty list,
        // exactly as an absent `input:` always did.
        let declared_inputs = match decl.effective_trigger() {
            EffectiveTrigger::Input(endpoints) => endpoints,
            _ => Vec::new(),
        };
        let input_topics: Vec<String> = declared_inputs
            .iter()
            .map(|t| qualify_name(ns, t))
            .collect();
        let output_topics: Vec<String> = decl.output.iter().map(|t| qualify_name(ns, t)).collect();

        index.scope_paths.push(ResolvedScopePath {
            scope_id: scope.id,
            path_name: path_name.clone(),
            input_topics,
            output_topics,
            path: decl.clone(),
        });
    }
}

/// Resolve hazard declarations: guard topics are topic names, relative or
/// absolute, qualified the way scope-path ends are.
fn resolve_hazards(manifest: &Manifest, scope: &ScopeEntry, index: &mut ManifestIndex) {
    use ros_launch_manifest_types::MonitorGroup;

    for (name, f) in &manifest.functions {
        index.functions.push(ResolvedFunction {
            scope_id: scope.id,
            name: name.clone(),
            group: MonitorGroup {
                members: f
                    .group
                    .members
                    .iter()
                    .map(|t| qualify_name(&scope.ns, t))
                    .collect(),
                all_of: f.group.all_of,
            },
            when: f.when.clone(),
            m: f.m,
        });
    }
    for (name, decl) in &manifest.modes {
        index.modes.push(ResolvedMode {
            scope_id: scope.id,
            name: name.clone(),
            decl: decl.clone(),
            commands: decl
                .commands
                .iter()
                .map(|(t, p)| (qualify_name(&scope.ns, t), p.clone()))
                .collect(),
        });
    }
    for (i, ind) in manifest.independence.iter().enumerate() {
        index.independence.push(ResolvedIndependence {
            scope_id: scope.id,
            index: i,
            of: ind
                .of
                .iter()
                .map(|n| {
                    if manifest.functions.contains_key(n) {
                        n.clone()
                    } else {
                        qualify_name(&scope.ns, n)
                    }
                })
                .collect(),
            not_sharing: ind.not_sharing.clone(),
        });
    }

    for (name, decl) in &manifest.hazards {
        // A guard is a topic OR the name of a function declared in this
        // scope (phase 75). Resolved here rather than at parse time: the
        // parser sees one manifest, this sees the scope.
        let guards = decl
            .monitors
            .iter()
            .map(|g| {
                if !g.all_of
                    && g.members.len() == 1
                    && let Some(f) = manifest.functions.get(&g.members[0])
                {
                    return MonitorGroup {
                        members: f
                            .group
                            .members
                            .iter()
                            .map(|t| qualify_name(&scope.ns, t))
                            .collect(),
                        all_of: f.group.all_of,
                    };
                }
                MonitorGroup {
                    members: g
                        .members
                        .iter()
                        .map(|t| qualify_name(&scope.ns, t))
                        .collect(),
                    all_of: g.all_of,
                }
            })
            .collect();
        index.hazards.push(ResolvedHazard {
            scope_id: scope.id,
            name: name.clone(),
            guards,
            decl: decl.clone(),
        });
    }
}

/// Prefix a relative name with the scope namespace.
///
/// If `ns` is empty or "/", returns `/<name>`.
/// If `ns` is "/perception", returns `/perception/<name>`.
/// If `name` already starts with "/", returns it as-is (absolute).
pub(crate) fn qualify_name(ns: &str, name: &str) -> String {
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

/// Qualify an endpoint reference like "node/endpoint" with namespace.
///
/// "cropbox/output" in ns="/perception" → "/perception/cropbox/output"
fn qualify_endpoint_ref(ns: &str, ep_ref: &str) -> String {
    if ep_ref.starts_with('/') {
        return ep_ref.to_string();
    }
    let ns = ns.trim_end_matches('/');
    if ns.is_empty() {
        format!("/{ep_ref}")
    } else {
        format!("{ns}/{ep_ref}")
    }
}

/// Resolve a bare node name declared in a scope's contract to its real,
/// launch-dump-verified FQN — the single reconciliation point described on
/// [`ManifestIndex::node_identity`]. Every consumer that needs "the FQN of
/// contract node X declared in scope S" must go through this function (or
/// [`resolve_endpoint_ref`]) rather than re-deriving `scope.ns + name`
/// locally, or it risks silently disagreeing with the rest of the pipeline
/// whenever a node's own `namespace=` attribute overrides its scope.
///
/// Absolute names (`name.starts_with('/')`) pass through unchanged, matching
/// [`qualify_name`]'s behavior.
pub(crate) fn resolve_node_fqn(
    index: &ManifestIndex,
    scope_id: usize,
    ns: &str,
    node_name: &str,
) -> String {
    if node_name.starts_with('/') {
        return node_name.to_string();
    }
    if let Some(fqn) = index.node_identity.get(&(scope_id, node_name.to_string())) {
        return fqn.clone();
    }
    qualify_name(ns, node_name)
}

/// Resolve an endpoint reference like `"node/endpoint"` the same way
/// [`resolve_node_fqn`] resolves a bare node name — splits off the trailing
/// endpoint segment, reconciles the node part against the launch dump, and
/// rejoins. Absolute refs pass through unchanged.
pub(crate) fn resolve_endpoint_ref(
    index: &ManifestIndex,
    scope_id: usize,
    ns: &str,
    ep_ref: &str,
) -> String {
    if ep_ref.starts_with('/') {
        return ep_ref.to_string();
    }
    match ep_ref.rfind('/') {
        Some(pos) => {
            let node_part = &ep_ref[..pos];
            let ep_part = &ep_ref[pos + 1..];
            format!(
                "{}/{ep_part}",
                resolve_node_fqn(index, scope_id, ns, node_part)
            )
        }
        // Malformed ref (no node/endpoint separator) — keep the old
        // best-effort behavior rather than panicking or dropping it.
        None => qualify_endpoint_ref(ns, ep_ref),
    }
}

/// The keys a scope's contract declares that the launch dump does not have —
/// issue #0048.
///
/// [`resolve_node_fqn`]'s last branch qualifies a bare key against the
/// SCOPE's namespace, which is not necessarily the node's: a node whose
/// namespace comes from its own `namespace=` attribute lands somewhere the
/// scope namespace does not predict. Measured on
/// `tests/fixtures/simple_test/launch/unnamed_node.launch.xml`: a contract
/// keyed `talker-1` resolved to `/talker-1` where the node is
/// `/identity_test/talker-1`, and every requirement written on it — rates,
/// budgets, QoS, the hazards it guards — was then checked against a vertex
/// nothing runs. `check` reported `1 clean, 0 errors, 0 warnings`.
///
/// The fallback is not the defect and is not removed: it is what lets a
/// contract be checked with no launch dump at all. What was missing is the
/// diagnostic for the case where the dump WAS available and the name was not
/// in it.
///
/// # Telling "a dump was available" from "there is no dump"
///
/// [`ManifestIndex::node_identity`] is keyed by `(scope_id, bare_name)`, so
/// "this scope has at least one entry" is exactly the statement that the
/// dump describes this scope's nodes and a lookup was possible. It is a real
/// distinction, not a proxy: a contract checked without a launch tree goes
/// through a dump whose `node`/`container`/`load_node` lists are empty (every
/// synthetic-dump test in this crate, and the `causal_graph` export tests,
/// are that shape), so the scope has no entries and this function is silent.
/// A scope that owns nodes and does not own THIS one is the only case that
/// reports.
///
/// # Severity
///
/// `Error`. The gate above already restricts it to the case where the answer
/// is knowable and the contract got it wrong, so there is no legitimate
/// contract it can break — and a warning is precisely the wrong instrument
/// here, because the failure it reports is that every OTHER verdict about
/// that node is vacuous. A warning that must be believed in order to distrust
/// a clean report is a warning that will be read as noise.
fn check_contract_node_identity(
    manifest: &Manifest,
    scope: &ScopeEntry,
    index: &ManifestIndex,
) -> Vec<Diagnostic> {
    // The gate: did a lookup even have a chance in this scope?
    let mut known: Vec<&str> = index
        .node_identity
        .keys()
        .filter(|(sid, _)| *sid == scope.id)
        .map(|(_, bare)| bare.as_str())
        .collect();
    if known.is_empty() {
        return Vec::new();
    }
    known.sort_unstable();
    known.dedup();

    // Every contract site whose node part goes through `resolve_node_fqn` /
    // `resolve_endpoint_ref`: the node declarations themselves, and the
    // endpoint refs on topics, services and actions. Actions joined this
    // sweep with issue #0055, when `resolve_actions` stopped qualifying its
    // refs directly and started reconciling them like its two siblings —
    // before that the site never called the function that emits this
    // diagnostic, so an unknown node in an action ref was mis-qualified in
    // silence.
    let mut sites: Vec<(&str, String)> = Vec::new();
    for name in manifest.nodes.keys() {
        sites.push((name.as_str(), format!("nodes.{name}")));
    }
    for (topic_name, decl) in &manifest.topics {
        for (side, refs) in [("pub", &decl.publishers), ("sub", &decl.subscribers)] {
            for ep_ref in refs {
                if let Some(node_part) = endpoint_ref_node_part(ep_ref) {
                    sites.push((node_part, format!("topics.{topic_name}.{side}")));
                }
            }
        }
    }
    for (service_name, decl) in &manifest.services {
        for (side, refs) in [("server", &decl.server), ("client", &decl.client)] {
            for ep_ref in refs {
                if let Some(node_part) = endpoint_ref_node_part(ep_ref) {
                    sites.push((node_part, format!("services.{service_name}.{side}")));
                }
            }
        }
    }
    for (action_name, decl) in &manifest.actions {
        for (side, refs) in [("server", &decl.server), ("client", &decl.client)] {
            for ep_ref in refs {
                if let Some(node_part) = endpoint_ref_node_part(ep_ref) {
                    sites.push((node_part, format!("actions.{action_name}.{side}")));
                }
            }
        }
    }

    let mut reported: HashSet<&str> = HashSet::new();
    let mut out = Vec::new();
    for (key, path) in sites {
        // Absolute keys pass through `resolve_node_fqn` verbatim and cannot
        // be mis-qualified — which is why `contract capture`
        // emits them.
        if key.starts_with('/') {
            continue;
        }
        if index
            .node_identity
            .contains_key(&(scope.id, key.to_string()))
        {
            continue;
        }
        if !reported.insert(key) {
            continue;
        }
        out.push(Diagnostic {
            rule_id: "node-identity-unknown".to_string(),
            severity: Severity::Error,
            message: format!(
                "contract names node '{key}', which the launch file does not declare in this \
                 scope ({}). It was qualified against the scope namespace to '{}' — a \
                 syntactically fine FQN that names no running node, so every requirement \
                 written on '{key}' is checked against nothing. {} An absolute key \
                 (`/ns/name`) passes through verbatim and cannot be mis-qualified",
                match scope.pkg() {
                    Some(pkg) => format!("{pkg}/{}", scope.file().unwrap_or("?")),
                    None => scope.file().unwrap_or("?").to_string(),
                },
                qualify_name(&scope.ns, key),
                candidate_phrase(key, &known),
            ),
            path,
            span: None,
        });
    }
    out
}

/// The node part of a `node/endpoint` reference — everything before the last
/// `/`. `None` for an absolute ref (it passes through verbatim) or a
/// malformed one with no separator (which `resolve_endpoint_ref` does not
/// route through the identity map either).
fn endpoint_ref_node_part(ep_ref: &str) -> Option<&str> {
    if ep_ref.starts_with('/') {
        return None;
    }
    ep_ref.rfind('/').map(|pos| &ep_ref[..pos])
}

/// The "did you mean" half of the diagnostic.
///
/// Budgeted by key length exactly as the manifest parser's
/// `field_table::nearest` budgets its own suggestions, and for the same
/// reason: a corpus with genuine near-miss names (`talker` / `talker_1`, a
/// node and its `_node` twin) makes an unbudgeted nearest-wins confidently
/// wrong. When nothing is close enough, the names this scope DOES declare
/// are listed instead — an unrelated key deserves the real set, not a
/// misleading single guess.
fn candidate_phrase(key: &str, known: &[&str]) -> String {
    let budget = match key.len() {
        0..=4 => 1,
        5..=8 => 2,
        _ => 3,
    };
    let mut near: Vec<(usize, &str)> = known
        .iter()
        .map(|k| (edit_distance(k, key), *k))
        .filter(|(d, _)| *d <= budget)
        .collect();
    near.sort_unstable();
    near.truncate(3);
    if !near.is_empty() {
        let list: Vec<&str> = near.into_iter().map(|(_, k)| k).collect();
        return format!("Did you mean {}?", quoted_list(&list));
    }
    let shown: Vec<&str> = known.iter().take(5).copied().collect();
    let more = known.len().saturating_sub(shown.len());
    if more > 0 {
        format!(
            "This scope declares {} (and {more} more), none of them close to '{key}'.",
            quoted_list(&shown)
        )
    } else {
        format!(
            "This scope declares {}, none of them close to '{key}'.",
            quoted_list(&shown)
        )
    }
}

fn quoted_list(items: &[&str]) -> String {
    items
        .iter()
        .map(|s| format!("'{s}'"))
        .collect::<Vec<_>>()
        .join(", ")
}

/// Levenshtein distance, two rows.
pub(crate) fn edit_distance(a: &str, b: &str) -> usize {
    let a: Vec<char> = a.chars().collect();
    let b: Vec<char> = b.chars().collect();
    let mut prev: Vec<usize> = (0..=b.len()).collect();
    let mut cur = vec![0usize; b.len() + 1];
    for (i, ca) in a.iter().enumerate() {
        cur[0] = i + 1;
        for (j, cb) in b.iter().enumerate() {
            let cost = usize::from(ca != cb);
            cur[j + 1] = (prev[j] + cost).min(prev[j + 1] + 1).min(cur[j] + 1);
        }
        std::mem::swap(&mut prev, &mut cur);
    }
    prev[b.len()]
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_qualify_name() {
        assert_eq!(qualify_name("", "chatter"), "/chatter");
        assert_eq!(qualify_name("/", "chatter"), "/chatter");
        assert_eq!(
            qualify_name("/perception", "cropped"),
            "/perception/cropped"
        );
        assert_eq!(qualify_name("/a/b", "topic"), "/a/b/topic");
        // Absolute names pass through
        assert_eq!(qualify_name("/perception", "/absolute"), "/absolute");
    }

    #[test]
    fn test_qualify_endpoint_ref() {
        assert_eq!(qualify_endpoint_ref("", "node/ep"), "/node/ep");
        assert_eq!(
            qualify_endpoint_ref("/perception", "cropbox/output"),
            "/perception/cropbox/output"
        );
        assert_eq!(
            qualify_endpoint_ref("/ns", "/absolute/ref"),
            "/absolute/ref"
        );
    }

    // ── Integration tests using fixture YAML files ──

    use super::super::launch_dump::{LaunchDump, ScopeOrigin};

    fn fixture_dir() -> PathBuf {
        // Owned by the manifest repository, which is a git dependency since
        // phase-55 W2 — its checkout path is unpredictable, so it hands the
        // path out itself rather than us guessing a relative one.
        ros_launch_manifest_check::fixture_dir()
    }

    /// Materialize an overlay tree in a tempdir from the checker fixture
    /// YAMLs (`<fixture_dir>/<pkg>/manifest.yaml`) and load manifests
    /// through it via `ContractSources { overlay: Some(_), provider: false }`.
    ///
    /// For every file scope in `dump`, copies the fixture's
    /// `<pkg>/manifest.yaml` (skipped when no such fixture exists, e.g.
    /// scopes deliberately pointing at nonexistent packages) to
    /// `<tmp>/<pkg>/launch/<stem>.contract.yaml`, matching the overlay
    /// channel's resolution layout. `pkg: None` uses the `_` convention
    /// shared with the provider/overlay channels. The tempdir is dropped
    /// before returning — safe, since `load_manifests` reads every
    /// resolved file synchronously and stores no open handles.
    fn overlay_index(dump: &LaunchDump) -> ManifestIndex {
        let tmp = tempfile::TempDir::new().unwrap();
        for scope in &dump.scopes {
            let Some(origin) = &scope.origin else {
                continue;
            };
            let pkg_dir = origin.pkg.as_deref().unwrap_or("_");
            let stem = contract_stem(&origin.file);
            let src = fixture_dir().join(pkg_dir).join("manifest.yaml");
            if !src.exists() {
                continue;
            }
            let dest_dir = tmp.path().join(pkg_dir).join("launch");
            std::fs::create_dir_all(&dest_dir).unwrap();
            std::fs::copy(&src, dest_dir.join(format!("{stem}.contract.yaml"))).unwrap();
        }
        let sources = ContractSources {
            target: Default::default(),
            overlays: vec![tmp.path().to_path_buf()],
            provider: false,
            lock: Default::default(),
            composable_processes: Default::default(),
            supervision: None,
            realization: None,
        };
        load_manifests(dump, &sources).unwrap()
    }

    fn make_dump(scopes: Vec<ScopeEntry>) -> LaunchDump {
        LaunchDump {
            config_log: Default::default(),
            dropped_actions: Vec::new(),
            node: vec![],
            load_node: vec![],
            container: vec![],
            lifecycle_node: vec![],
            file_data: HashMap::new(),
            variables: HashMap::new(),
            scopes,
        }
    }

    fn scope(id: usize, pkg: &str, file: &str, ns: &str, parent: Option<usize>) -> ScopeEntry {
        ScopeEntry {
            config_span: Default::default(),
            entry_context: None,
            id,
            origin: Some(ScopeOrigin {
                pkg: Some(pkg.to_string()),
                file: file.to_string(),
                path: None,
            }),
            ns: ns.to_string(),
            args: HashMap::new(),
            parent,
            include_line: None,
            arg_lines: Default::default(),
        }
    }

    // ── General cases ──

    #[test]
    fn test_single_scope_single_manifest() {
        let dump = make_dump(vec![scope(
            0,
            "manifest_simple",
            "manifest.launch.xml",
            "",
            None,
        )]);
        let index = overlay_index(&dump);

        assert_eq!(index.manifests.len(), 1);
        assert!(index.manifests.contains_key(&0));
        assert_eq!(index.manifests[&0].manifest.nodes.len(), 2);
        assert_eq!(index.total_errors, 0);

        // Topics resolved with "/" prefix
        assert!(
            index.topics.contains_key("/chatter"),
            "topics: {:?}",
            index.topics.keys().collect::<Vec<_>>()
        );
        let chatter = &index.topics["/chatter"];
        assert_eq!(chatter.msg_type, "std_msgs/msg/String");
        assert_eq!(chatter.publishers, vec!["/talker/chatter"]);
        assert_eq!(chatter.subscribers, vec!["/listener/chatter"]);
        assert_eq!(chatter.scope_ids, vec![0]);
    }

    #[test]
    fn test_multiple_scopes_no_collision() {
        let dump = make_dump(vec![
            scope(0, "manifest_simple", "manifest.launch.xml", "/a", None),
            scope(1, "manifest_simple", "manifest.launch.xml", "/b", Some(0)),
        ]);
        let index = overlay_index(&dump);

        assert_eq!(index.manifests.len(), 2);
        // Same manifest loaded under different namespaces — topics don't collide
        assert!(index.topics.contains_key("/a/chatter"));
        assert!(index.topics.contains_key("/b/chatter"));
        assert_ne!(
            index.topics["/a/chatter"].scope_ids,
            index.topics["/b/chatter"].scope_ids,
        );
    }

    #[test]
    fn test_deep_namespace_prefixing() {
        let dump = make_dump(vec![scope(
            0,
            "manifest_pipeline",
            "manifest.launch.xml",
            "/planning/scenario_planning/lane_driving/motion_planning",
            None,
        )]);
        let index = overlay_index(&dump);

        let deep_ns = "/planning/scenario_planning/lane_driving/motion_planning";
        let expected_topic = format!("{deep_ns}/cropped_points");
        assert!(
            index.topics.contains_key(&expected_topic),
            "expected {expected_topic}, got: {:?}",
            index.topics.keys().collect::<Vec<_>>()
        );
        let topic = &index.topics[&expected_topic];
        assert_eq!(
            topic.publishers,
            vec![format!("{deep_ns}/cropbox/cropped_points")]
        );

        // Node paths also qualified
        let fqns: Vec<&str> = index
            .node_paths
            .iter()
            .map(|p| p.node_fqn.as_str())
            .collect();
        assert!(
            fqns.contains(&format!("{deep_ns}/cropbox").as_str()),
            "fqns: {fqns:?}"
        );
    }

    #[test]
    fn test_violations_warn_not_fail() {
        // Manifest with errors should still be loaded — errors counted but not fatal
        let dump = make_dump(vec![scope(
            0,
            "manifest_violations",
            "manifest.launch.xml",
            "",
            None,
        )]);
        let index = overlay_index(&dump);

        assert!(
            index.total_errors >= 5,
            "expected >=5 errors, got {}",
            index.total_errors
        );
        assert!(index.total_warnings > 0);
        // Manifest IS loaded despite errors
        assert_eq!(index.manifests.len(), 1);
        assert!(!index.topics.is_empty(), "topics should still be resolved");
    }

    #[test]
    fn test_missing_manifest_silently_skipped() {
        let dump = make_dump(vec![scope(
            0,
            "no_such_pkg",
            "no_such.launch.xml",
            "",
            None,
        )]);
        let index = overlay_index(&dump);

        assert!(index.manifests.is_empty());
        assert_eq!(index.total_errors, 0);
        assert!(index.topics.is_empty());
    }

    #[test]
    fn test_mixed_scopes_some_with_some_without() {
        // Mix of scopes: some with manifests, some without, some group scopes
        let dump = make_dump(vec![
            scope(0, "manifest_simple", "manifest.launch.xml", "", None),
            // Group scope (no origin)
            ScopeEntry {
                config_span: Default::default(),
                entry_context: None,
                id: 1,
                origin: None,
                ns: "/system".to_string(),
                args: HashMap::new(),
                parent: Some(0),
                include_line: None,
                arg_lines: Default::default(),
            },
            // File scope with no matching manifest
            scope(
                2,
                "nonexistent_pkg",
                "missing.launch.xml",
                "/system",
                Some(1),
            ),
            // Another valid manifest
            scope(
                3,
                "manifest_ndt",
                "manifest.launch.xml",
                "/localization",
                Some(0),
            ),
        ]);
        let index = overlay_index(&dump);

        // Only 2 manifests loaded (simple + ndt), group skipped, missing skipped
        assert_eq!(index.manifests.len(), 2);
        assert!(index.manifests.contains_key(&0));
        assert!(index.manifests.contains_key(&3));
        assert!(index.topics.contains_key("/chatter"));
        assert!(index.topics.contains_key("/localization/ndt_pose"));
    }

    // ── Autoware edge cases ──

    #[test]
    fn test_same_file_multiple_invocations_different_namespaces() {
        // Mirrors Autoware: load_topic_state_monitor.launch.xml included 10 times
        // under /system with different topic args. Each gets its own scope ID.
        let dump = make_dump(vec![
            scope(
                0,
                "manifest_simple",
                "manifest.launch.xml",
                "/system/topic_monitor_1",
                None,
            ),
            scope(
                1,
                "manifest_simple",
                "manifest.launch.xml",
                "/system/topic_monitor_2",
                None,
            ),
            scope(
                2,
                "manifest_simple",
                "manifest.launch.xml",
                "/system/topic_monitor_3",
                None,
            ),
            scope(
                3,
                "manifest_simple",
                "manifest.launch.xml",
                "/system/topic_monitor_4",
                None,
            ),
            scope(
                4,
                "manifest_simple",
                "manifest.launch.xml",
                "/system/topic_monitor_5",
                None,
            ),
        ]);
        let index = overlay_index(&dump);

        // All 5 invocations load successfully
        assert_eq!(index.manifests.len(), 5);
        // Each has its own topic with distinct namespace
        for i in 1..=5 {
            let key = format!("/system/topic_monitor_{i}/chatter");
            assert!(index.topics.contains_key(&key), "missing {key}");
            assert_eq!(index.topics[&key].scope_ids, vec![i - 1]);
        }
        // 5 scopes × 1 topic = 5 distinct topic entries
        let chatter_topics: Vec<_> = index
            .topics
            .keys()
            .filter(|k| k.ends_with("/chatter"))
            .collect();
        assert_eq!(chatter_topics.len(), 5);
    }

    #[test]
    fn test_group_scopes_interleaved_with_file_scopes() {
        // Mirrors Autoware: group scopes (origin: None) wrap includes for namespace context
        // Pattern: root → group(/system) → file(/system) → group(/system) → file(/system)
        let dump = make_dump(vec![
            scope(0, "manifest_simple", "manifest.launch.xml", "/", None),
            // Group scope wrapping the system namespace
            ScopeEntry {
                config_span: Default::default(),
                entry_context: None,
                id: 1,
                origin: None,
                ns: "/system".to_string(),
                args: HashMap::new(),
                parent: Some(0),
                include_line: None,
                arg_lines: Default::default(),
            },
            scope(
                2,
                "manifest_ndt",
                "manifest.launch.xml",
                "/system/localization",
                Some(1),
            ),
            // Another group scope
            ScopeEntry {
                config_span: Default::default(),
                entry_context: None,
                id: 3,
                origin: None,
                ns: "/perception".to_string(),
                args: HashMap::new(),
                parent: Some(0),
                include_line: None,
                arg_lines: Default::default(),
            },
            scope(
                4,
                "manifest_pipeline",
                "manifest.launch.xml",
                "/perception",
                Some(3),
            ),
        ]);
        let index = overlay_index(&dump);

        // 3 file scopes loaded, 2 group scopes skipped
        assert_eq!(index.manifests.len(), 3);
        assert!(index.manifests.contains_key(&0)); // root
        assert!(index.manifests.contains_key(&2)); // NDT under /system/localization
        assert!(index.manifests.contains_key(&4)); // pipeline under /perception
        assert!(!index.manifests.contains_key(&1)); // group skipped
        assert!(!index.manifests.contains_key(&3)); // group skipped

        assert!(index.topics.contains_key("/chatter")); // root
        assert!(index.topics.contains_key("/system/localization/ndt_pose")); // NDT
        assert!(index.topics.contains_key("/perception/cropped_points")); // pipeline
    }

    #[test]
    fn test_deep_nesting_resolves_from_own_scope() {
        // Mirrors Autoware: depth-16 nesting. Each scope resolves manifest from its own
        // (pkg, file), not from ancestors. Namespace is the scope's ns field.
        let dump = make_dump(vec![
            scope(0, "manifest_simple", "manifest.launch.xml", "/", None),
            ScopeEntry {
                config_span: Default::default(),
                entry_context: None,
                id: 1,
                origin: None,
                ns: "/".to_string(),
                args: HashMap::new(),
                parent: Some(0),
                include_line: None,
                arg_lines: Default::default(),
            },
            scope(2, "nonexistent", "tier1.launch.xml", "/", Some(1)),
            ScopeEntry {
                config_span: Default::default(),
                entry_context: None,
                id: 3,
                origin: None,
                ns: "/planning".to_string(),
                args: HashMap::new(),
                parent: Some(2),
                include_line: None,
                arg_lines: Default::default(),
            },
            scope(4, "nonexistent", "tier2.launch.xml", "/planning", Some(3)),
            ScopeEntry {
                config_span: Default::default(),
                entry_context: None,
                id: 5,
                origin: None,
                ns: "/planning/scenario".to_string(),
                args: HashMap::new(),
                parent: Some(4),
                include_line: None,
                arg_lines: Default::default(),
            },
            scope(
                6,
                "nonexistent",
                "tier3.launch.xml",
                "/planning/scenario",
                Some(5),
            ),
            ScopeEntry {
                config_span: Default::default(),
                entry_context: None,
                id: 7,
                origin: None,
                ns: "/planning/scenario/lane".to_string(),
                args: HashMap::new(),
                parent: Some(6),
                include_line: None,
                arg_lines: Default::default(),
            },
            scope(
                8,
                "nonexistent",
                "tier4.launch.xml",
                "/planning/scenario/lane",
                Some(7),
            ),
            ScopeEntry {
                config_span: Default::default(),
                entry_context: None,
                id: 9,
                origin: None,
                ns: "/planning/scenario/lane/motion".to_string(),
                args: HashMap::new(),
                parent: Some(8),
                include_line: None,
                arg_lines: Default::default(),
            },
            // Deep leaf scope — this is the one that has a manifest
            scope(
                10,
                "manifest_periodic",
                "manifest.launch.xml",
                "/planning/scenario/lane/motion",
                Some(9),
            ),
        ]);
        let index = overlay_index(&dump);

        // Only scope 0 (simple) and scope 10 (periodic) have manifests
        assert_eq!(index.manifests.len(), 2);
        assert!(index.manifests.contains_key(&0));
        assert!(index.manifests.contains_key(&10));

        // Deep scope resolves with its own namespace, not ancestors'
        let deep_topic = "/planning/scenario/lane/motion/control_cmd";
        assert!(
            index.topics.contains_key(deep_topic),
            "expected {deep_topic}, got: {:?}",
            index.topics.keys().collect::<Vec<_>>()
        );
        assert_eq!(index.topics[deep_topic].scope_ids, vec![10]);
    }

    #[test]
    fn test_scopes_without_entities_still_load_manifests() {
        // Mirrors Autoware: 108/169 scopes have zero entities. Manifests are loaded
        // and checked for pre-validation even if no nodes reference this scope.
        use super::super::launch_dump::NodeRecord;

        let mut dump = make_dump(vec![
            scope(0, "manifest_simple", "manifest.launch.xml", "", None),
            scope(
                1,
                "manifest_pipeline",
                "manifest.launch.xml",
                "/perception",
                Some(0),
            ),
        ]);
        // Only add a node to scope 0, scope 1 has no entities
        dump.node.push(NodeRecord {
            config_seq: Default::default(),
            param_origins: Default::default(),
            start_delay_secs: None,
            on_exit_shutdown: None,
            lifecycle: None,
            lifecycle_autostart: None,
            lifecycle_configure_only: None,
            executable: "talker".to_string(),
            package: Some("demo_nodes_cpp".to_string()),
            name: Some("talker".to_string()),
            namespace: None,
            exec_name: Some("talker".to_string()),
            params: vec![],
            params_files: vec![],
            param_sources: Vec::new(),
            remaps: vec![],
            ros_args: None,
            args: None,
            cmd: vec![],
            env: None,
            env_unset: Vec::new(),
            launch_prefix: None,
            sigterm_timeout: None,
            sigkill_timeout: None,
            shutdown_on_exit_codes: None,
            cwd: None,
            output: None,
            respawn: None,
            respawn_delay: None,
            global_params: None,
            scope: Some(0),
            source_line: None,
        });

        let index = overlay_index(&dump);

        // Both manifests loaded, even though scope 1 has no entities
        assert_eq!(index.manifests.len(), 2);
        assert!(index.manifests.contains_key(&1));
        assert!(!index.topics.is_empty());
    }

    #[test]
    fn test_node_own_namespace_override_reconciles_to_launch_fqn() {
        // Phase 44.6 fix pin: a node's own `namespace=` launch-XML attribute
        // (here "/sensors/cropbox_group") overrides its declaring scope's
        // namespace ("/perception") — the contract (which only ever names
        // the node bare, "cropbox") must not silently attribute its facts
        // to the naive scope-qualified "/perception/cropbox"; it must
        // reconcile against the real launch-dump FQN.
        use super::super::launch_dump::NodeRecord;

        let mut dump = make_dump(vec![scope(
            0,
            "manifest_pipeline",
            "manifest.launch.xml",
            "/perception",
            None,
        )]);
        dump.node.push(NodeRecord {
            config_seq: Default::default(),
            param_origins: Default::default(),
            start_delay_secs: None,
            on_exit_shutdown: None,
            lifecycle: None,
            lifecycle_autostart: None,
            lifecycle_configure_only: None,
            executable: "cropbox".to_string(),
            package: Some("manifest_pipeline".to_string()),
            name: Some("cropbox".to_string()),
            namespace: Some("/sensors/cropbox_group".to_string()),
            exec_name: Some("cropbox".to_string()),
            params: vec![],
            params_files: vec![],
            param_sources: Vec::new(),
            remaps: vec![],
            ros_args: None,
            args: None,
            cmd: vec![],
            env: None,
            env_unset: Vec::new(),
            launch_prefix: None,
            sigterm_timeout: None,
            sigkill_timeout: None,
            shutdown_on_exit_codes: None,
            cwd: None,
            output: None,
            respawn: None,
            respawn_delay: None,
            global_params: None,
            scope: Some(0),
            source_line: None,
        });

        let index = overlay_index(&dump);

        let real_fqn = "/sensors/cropbox_group/cropbox";
        let naive_fqn = "/perception/cropbox";

        // The identity map resolves the contract's bare "cropbox" (declared
        // in scope 0) to the real launch-dump FQN.
        assert_eq!(
            index.node_identity.get(&(0, "cropbox".to_string())),
            Some(&real_fqn.to_string())
        );

        // `nodes.cropbox.paths.main`'s facts attach to the real FQN, not the
        // naive scope-qualified one.
        let main_path = index
            .node_paths
            .iter()
            .find(|p| p.path_name == "main")
            .expect("cropbox.main path resolved");
        assert_eq!(main_path.node_fqn, real_fqn);
        assert_eq!(main_path.path.max_latency.ms(), Some(5.0));

        // The pub/sub endpoint refs on the merged topics reconcile the same
        // way — `cropbox/raw_points`/`cropbox/cropped_points` must key on
        // the real FQN so rate/QoS/graph checks agree with the scheduling
        // plan's node set.
        assert!(
            index.topics["/sensing/lidar/pointcloud"]
                .subscribers
                .contains(&format!("{real_fqn}/raw_points")),
            "subscribers: {:?}",
            index.topics["/sensing/lidar/pointcloud"].subscribers
        );
        assert!(
            index.topics["/perception/cropped_points"]
                .publishers
                .contains(&format!("{real_fqn}/cropped_points"))
        );

        // Never the naive scope-qualified identity.
        assert_ne!(main_path.node_fqn, naive_fqn);

        // The mapper's input, derived from the model, must key the fact on
        // the same real FQN the launch dump's node carries, which is what
        // actually routes a derived/chain priority to the real process.
        let (input, _) = crate::ros::sched_derive::mapper_input_via_model(
            &dump,
            Some(&index),
            &std::collections::BTreeMap::new(),
        );
        let node = input
            .nodes
            .iter()
            .find(|n| n.name == real_fqn)
            .unwrap_or_else(|| panic!("no scheduled node named {real_fqn}: {:?}", input.nodes));
        assert_eq!(node.path_budget_ms, Some(5.0));
        assert_eq!(node.deadline_us, Some(5_000));
    }

    #[test]
    fn test_node_behind_bare_group_reconciles_across_file_scope() {
        // Phase 44 W6 Fix B (group-nesting FQN gap, §4c): reproduces the
        // `vehicle_cmd_gate` shape — a node sits behind a bare (non-
        // `<include>`) `<group>` *within its own file's scope subtree*.
        // The parser stamps that group with its own distinct scope id (1),
        // one level deeper than the file scope (0) that
        // `resolve_node_paths`/`resolve_node_fqn` actually query
        // `node_identity` under. Before the fix, `node_identity` was keyed
        // only by the record's immediate scope id (1) — a guaranteed miss
        // at scope 0, silently falling back to naive `scope.ns + bare_name`
        // qualification instead of the real launch FQN.
        use super::super::launch_dump::NodeRecord;

        let mut dump = make_dump(vec![
            scope(
                0,
                "manifest_pipeline",
                "manifest.launch.xml",
                "/perception",
                None,
            ),
            // Bare group: no origin, own scope id, nested namespace — same
            // shape as autoware's `<group ns="/control">` wrapping
            // `vehicle_cmd_gate` inside `control.launch.xml`'s own file scope.
            ScopeEntry {
                config_span: Default::default(),
                entry_context: None,
                id: 1,
                origin: None,
                ns: "/perception/inner".to_string(),
                args: HashMap::new(),
                parent: Some(0),
                include_line: None,
                arg_lines: Default::default(),
            },
        ]);
        dump.node.push(NodeRecord {
            config_seq: Default::default(),
            param_origins: Default::default(),
            start_delay_secs: None,
            on_exit_shutdown: None,
            lifecycle: None,
            lifecycle_autostart: None,
            lifecycle_configure_only: None,
            executable: "cropbox".to_string(),
            package: Some("manifest_pipeline".to_string()),
            name: Some("cropbox".to_string()),
            // The parser stamps the pushed namespace on the record itself;
            // the model builder qualifies a node by that field alone, so a
            // record carries it the way a parsed one does (phase 78 W3).
            namespace: Some("/perception/inner".to_string()),
            exec_name: Some("cropbox".to_string()),
            params: vec![],
            params_files: vec![],
            param_sources: Vec::new(),
            remaps: vec![],
            ros_args: None,
            args: None,
            cmd: vec![],
            env: None,
            env_unset: Vec::new(),
            launch_prefix: None,
            sigterm_timeout: None,
            sigkill_timeout: None,
            shutdown_on_exit_codes: None,
            cwd: None,
            output: None,
            respawn: None,
            respawn_delay: None,
            global_params: None,
            scope: Some(1),
            source_line: None,
        });

        let index = overlay_index(&dump);

        let real_fqn = "/perception/inner/cropbox";
        let naive_fqn = "/perception/cropbox";

        // node_identity reconciles under BOTH the node's immediate (group)
        // scope id and the manifest's own file scope id (0) — the latter
        // is what `resolve_node_paths` actually queries.
        assert_eq!(
            index.node_identity.get(&(1, "cropbox".to_string())),
            Some(&real_fqn.to_string())
        );
        assert_eq!(
            index.node_identity.get(&(0, "cropbox".to_string())),
            Some(&real_fqn.to_string()),
            "node_identity must also reconcile under the file scope id (0), \
             not just the node's immediate bare-group scope id (1)"
        );

        // `nodes.cropbox.paths.main`'s facts attach to the real FQN, never
        // the naive scope-qualified phantom.
        let main_path = index
            .node_paths
            .iter()
            .find(|p| p.path_name == "main")
            .expect("cropbox.main path resolved");
        assert_eq!(main_path.node_fqn, real_fqn);
        assert_ne!(main_path.node_fqn, naive_fqn);

        // The scheduling derivation agrees: chain/derived facts route to
        // the real process, not a phantom no process answers to.
        let (input, _) = crate::ros::sched_derive::mapper_input_via_model(
            &dump,
            Some(&index),
            &std::collections::BTreeMap::new(),
        );
        let node = input
            .nodes
            .iter()
            .find(|n| n.name == real_fqn)
            .unwrap_or_else(|| panic!("no scheduled node named {real_fqn}: {:?}", input.nodes));
        assert_eq!(node.path_budget_ms, Some(5.0));
    }

    #[test]
    fn test_large_argument_sets_dont_affect_resolution() {
        // Mirrors Autoware: root scope has 174 args. Args are scope metadata,
        // not used by manifest loader.
        let mut s = scope(0, "manifest_simple", "manifest.launch.xml", "", None);
        for i in 0..200 {
            s.args.insert(format!("arg_{i}"), format!("value_{i}"));
        }
        let dump = make_dump(vec![s]);
        let index = overlay_index(&dump);

        assert_eq!(index.manifests.len(), 1);
        assert!(index.topics.contains_key("/chatter"));
    }

    #[test]
    fn test_root_scope_slash_namespace() {
        // topic "chatter" at ns="/" should become "/chatter", not "//chatter"
        let dump = make_dump(vec![scope(
            0,
            "manifest_simple",
            "manifest.launch.xml",
            "/",
            None,
        )]);
        let index = overlay_index(&dump);

        assert!(
            index.topics.contains_key("/chatter"),
            "topics: {:?}",
            index.topics.keys().collect::<Vec<_>>()
        );
        // Ensure no double-slash
        for key in index.topics.keys() {
            assert!(!key.contains("//"), "double slash in topic FQN: {key}");
        }
        for path in &index.node_paths {
            assert!(
                !path.node_fqn.contains("//"),
                "double slash in node FQN: {}",
                path.node_fqn
            );
        }
    }

    #[test]
    fn test_all_fixtures_load_without_panic() {
        // Smoke test: every fixture loads and resolves under various namespaces
        let fixtures = [
            "manifest_simple",
            "manifest_pipeline",
            "manifest_ndt",
            "manifest_periodic",
            "manifest_violations",
            "manifest_multi_scope",
        ];
        let namespaces = ["", "/", "/ns", "/a/b/c/d/e"];
        for (i, fixture) in fixtures.iter().enumerate() {
            for (j, ns) in namespaces.iter().enumerate() {
                let id = i * namespaces.len() + j;
                let dump = make_dump(vec![scope(id, fixture, "manifest.launch.xml", ns, None)]);
                let index = overlay_index(&dump);
                assert!(
                    index.manifests.len() <= 1,
                    "fixture {fixture} at ns {ns}: unexpected manifest count"
                );
                // No double-slashes in any resolved name
                for key in index.topics.keys() {
                    assert!(!key.contains("//"), "{fixture}@{ns}: double slash in {key}");
                }
            }
        }
    }

    #[test]
    fn test_pipeline_full_resolution() {
        // Comprehensive check of pipeline manifest: nodes, topics, paths, imports, exports
        let dump = make_dump(vec![scope(
            0,
            "manifest_pipeline",
            "manifest.launch.xml",
            "/perception",
            None,
        )]);
        let index = overlay_index(&dump);

        assert_eq!(index.total_errors, 0, "pipeline should be clean");

        // 4 nodes, each with 1 path
        let fqns: Vec<&str> = index
            .node_paths
            .iter()
            .map(|p| p.node_fqn.as_str())
            .collect();
        assert!(fqns.contains(&"/perception/cropbox"));
        assert!(fqns.contains(&"/perception/ground_filter"));
        assert!(fqns.contains(&"/perception/fusion"));
        assert!(fqns.contains(&"/perception/tracker"));

        // 6 topics: 5 relative + 1 absolute (/sensing/lidar/pointcloud)
        assert_eq!(index.topics.len(), 6);
        assert!(index.topics.contains_key("/perception/cropped_points"));
        assert!(index.topics.contains_key("/perception/no_ground_points"));
        assert!(index.topics.contains_key("/perception/camera_detections"));
        assert!(index.topics.contains_key("/perception/fused_objects"));
        assert!(index.topics.contains_key("/perception/tracked_objects"));
        // Absolute key passes through unchanged regardless of scope ns
        assert!(index.topics.contains_key("/sensing/lidar/pointcloud"));

        // Scope paths
        let scope0_paths: Vec<&ResolvedScopePath> = index
            .scope_paths
            .iter()
            .filter(|p| p.scope_id == 0)
            .collect();
        assert_eq!(scope0_paths.len(), 1);
        assert_eq!(scope0_paths[0].path_name, "perception");
    }

    #[test]
    fn test_ndt_state_and_required_resolution() {
        let dump = make_dump(vec![scope(
            0,
            "manifest_ndt",
            "manifest.launch.xml",
            "/loc",
            None,
        )]);
        let index = overlay_index(&dump);

        assert_eq!(index.total_errors, 0);

        // Topics with full namespace
        assert!(index.topics.contains_key("/loc/downsampled_points"));
        assert!(index.topics.contains_key("/loc/ndt_pose"));
        assert!(index.topics.contains_key("/loc/ekf_initial_pose"));

        // Node paths
        let ndt_paths: Vec<_> = index
            .node_paths
            .iter()
            .filter(|p| p.node_fqn == "/loc/ndt_scan_matcher")
            .collect();
        assert_eq!(ndt_paths.len(), 1);
        assert_eq!(ndt_paths[0].path_name, "main");
        assert_eq!(ndt_paths[0].path.max_latency.ms(), Some(30.0));

        // EKF has 2 paths
        let ekf_paths: Vec<_> = index
            .node_paths
            .iter()
            .filter(|p| p.node_fqn == "/loc/ekf_localizer")
            .collect();
        assert_eq!(ekf_paths.len(), 2);
    }

    #[test]
    fn test_periodic_empty_input_paths() {
        let dump = make_dump(vec![scope(
            0,
            "manifest_periodic",
            "manifest.launch.xml",
            "/ctrl",
            None,
        )]);
        let index = overlay_index(&dump);

        assert_eq!(index.total_errors, 0);

        // No node path is input-triggered.
        for np in &index.node_paths {
            assert!(
                !matches!(
                    np.path.effective_trigger(),
                    ros_launch_manifest_types::EffectiveTrigger::Input(_)
                ),
                "node {} path {} should not be input-triggered",
                np.node_fqn,
                np.path_name
            );
        }
    }

    // ── Args and substitution ──

    #[test]
    fn test_args_resolved_from_scope() {
        // All args are mandatory — must be provided by scope args
        let mut s = scope(0, "manifest_args", "manifest.launch.xml", "", None);
        s.args
            .insert("input_topic".into(), "/resolved/input".into());
        s.args
            .insert("output_topic".into(), "/resolved/output".into());
        s.args.insert("node_enabled".into(), "true".into());
        let dump = make_dump(vec![s]);
        let index = overlay_index(&dump);

        assert_eq!(index.manifests.len(), 1);
        let input_topic = &index.topics["/input_data"];
        assert_eq!(input_topic.msg_type, "/resolved/input");
        let output_topic = &index.topics["/output_data"];
        assert_eq!(output_topic.msg_type, "/resolved/output");
    }

    #[test]
    fn test_args_missing_from_scope_skips_manifest() {
        // Scope args don't include required args — manifest should be skipped (warned)
        let dump = make_dump(vec![scope(
            0,
            "manifest_args",
            "manifest.launch.xml",
            "",
            None,
        )]);
        let index = overlay_index(&dump);

        // Manifest skipped because required args are missing
        assert!(index.manifests.is_empty());
    }

    #[test]
    fn test_args_no_args_section_still_works() {
        // manifest_simple has no args: section — should work as before
        let dump = make_dump(vec![scope(
            0,
            "manifest_simple",
            "manifest.launch.xml",
            "",
            None,
        )]);
        let index = overlay_index(&dump);
        assert_eq!(index.manifests.len(), 1);
        assert!(index.topics.contains_key("/chatter"));
    }

    // ── Conditions ──

    #[test]
    fn test_conditions_default_args() {
        // Provide scope args matching the "default" Autoware configuration
        let mut s = scope(0, "manifest_conditions", "manifest.launch.xml", "", None);
        s.args.insert("use_feature_a".into(), "true".into());
        s.args.insert("use_feature_b".into(), "false".into());
        s.args.insert("sensor_model".into(), "velodyne".into());
        let dump = make_dump(vec![s]);
        let index = overlay_index(&dump);

        assert_eq!(index.manifests.len(), 1);
        let m = &index.manifests[&0].manifest;

        // always_present, feature_a_node, sensor_specific should be present
        assert!(m.nodes.contains_key("always_present"));
        assert!(m.nodes.contains_key("feature_a_node"));
        assert!(m.nodes.contains_key("sensor_specific"));
        // feature_b_node excluded (use_feature_b=false)
        assert!(!m.nodes.contains_key("feature_b_node"));
        // legacy_node excluded (unless: use_feature_a which is true)
        assert!(!m.nodes.contains_key("legacy_node"));

        // Topics: always_topic + feature_a_topic present, feature_b_topic excluded
        assert!(index.topics.contains_key("/always_topic"));
        assert!(index.topics.contains_key("/feature_a_topic"));
        assert!(!index.topics.contains_key("/feature_b_topic"));
    }

    #[test]
    fn test_conditions_overridden_args() {
        // Override: use_feature_a=false, use_feature_b=true
        let mut s = scope(0, "manifest_conditions", "manifest.launch.xml", "", None);
        s.args.insert("use_feature_a".into(), "false".into());
        s.args.insert("use_feature_b".into(), "true".into());
        s.args.insert("sensor_model".into(), "velodyne".into());
        let dump = make_dump(vec![s]);
        let index = overlay_index(&dump);

        let m = &index.manifests[&0].manifest;

        // feature_a_node excluded, feature_b_node included, legacy_node included (unless false)
        assert!(m.nodes.contains_key("always_present"));
        assert!(!m.nodes.contains_key("feature_a_node"));
        assert!(m.nodes.contains_key("feature_b_node"));
        assert!(m.nodes.contains_key("legacy_node"));
        // sensor_specific still present (sensor_model=velodyne)
        assert!(m.nodes.contains_key("sensor_specific"));
    }

    #[test]
    fn test_conditions_sensor_model_mismatch() {
        // Override sensor_model to something other than velodyne — all 3 args required
        let mut s = scope(0, "manifest_conditions", "manifest.launch.xml", "", None);
        s.args.insert("use_feature_a".into(), "true".into());
        s.args.insert("use_feature_b".into(), "false".into());
        s.args.insert("sensor_model".into(), "hesai".into());
        let dump = make_dump(vec![s]);
        let index = overlay_index(&dump);

        let m = &index.manifests[&0].manifest;

        // sensor_specific excluded (hesai != velodyne)
        assert!(!m.nodes.contains_key("sensor_specific"));
    }

    // ── Cross-scope merge and consistency (Phase 34.5) ──

    #[test]
    fn test_cross_scope_merge_compatible_types() {
        // Two scopes declare the same topic with matching types — should merge cleanly.
        let dump = make_dump(vec![
            scope(
                0,
                "manifest_consistency_pub",
                "manifest.launch.xml",
                "",
                None,
            ),
            scope(
                1,
                "manifest_consistency_sub",
                "manifest.launch.xml",
                "",
                Some(0),
            ),
        ]);
        let index = overlay_index(&dump);

        // Both manifests loaded
        assert_eq!(index.manifests.len(), 2);

        // Topic merged into a single entry
        assert!(index.topics.contains_key("/shared_data"));
        let topic = &index.topics["/shared_data"];

        // Both scopes contributed
        assert_eq!(topic.scope_ids.len(), 2);
        assert!(topic.scope_ids.contains(&0));
        assert!(topic.scope_ids.contains(&1));

        // Endpoints merged from both sides
        assert_eq!(topic.publishers, vec!["/source/out"]);
        assert_eq!(topic.subscribers, vec!["/consumer/in"]);

        // Type matches both sides
        assert_eq!(topic.msg_type, "std_msgs/msg/String");

        // No consistency errors
        let consistency_errors: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "consistency")
            .collect();
        assert!(
            consistency_errors.is_empty(),
            "expected no consistency errors, got: {consistency_errors:?}"
        );
    }

    #[test]
    fn test_cross_scope_merge_type_mismatch() {
        // Two scopes declare the same topic with DIFFERENT types — consistency error.
        let dump = make_dump(vec![
            scope(
                0,
                "manifest_consistency_pub",
                "manifest.launch.xml",
                "",
                None,
            ),
            scope(
                1,
                "manifest_consistency_bad",
                "manifest.launch.xml",
                "",
                Some(0),
            ),
        ]);
        let index = overlay_index(&dump);

        // Both manifests still loaded (errors are not fatal)
        assert_eq!(index.manifests.len(), 2);

        // Topic exists with the first-seen type
        assert!(index.topics.contains_key("/shared_data"));

        // Consistency error emitted
        let consistency_errors: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "consistency")
            .collect();
        assert_eq!(
            consistency_errors.len(),
            1,
            "expected 1 consistency error, got: {consistency_errors:?}"
        );
        let err = consistency_errors[0];
        assert_eq!(err.severity, Severity::Error);
        assert!(err.message.contains("type mismatch"));
        assert!(err.message.contains("/shared_data"));

        // Error counted in totals
        assert!(index.total_errors >= 1);
    }

    #[test]
    fn test_cross_scope_dangling_sub_no_publisher() {
        // Subscriber-only manifest with no publisher anywhere — dangling-entity warning.
        let dump = make_dump(vec![scope(
            0,
            "manifest_consistency_sub",
            "manifest.launch.xml",
            "",
            None,
        )]);
        let index = overlay_index(&dump);

        let topic = &index.topics["/shared_data"];
        assert!(topic.publishers.is_empty());
        assert!(!topic.subscribers.is_empty());

        // dangling-entity warning emitted from cross-scope check
        let dangling_warnings: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "dangling-entity" && d.message.contains("/shared_data"))
            .collect();
        assert_eq!(
            dangling_warnings.len(),
            1,
            "expected 1 dangling-entity warning for /shared_data, got: {dangling_warnings:?}"
        );
        assert_eq!(dangling_warnings[0].severity, Severity::Warning);
    }

    #[test]
    fn test_cross_scope_dangling_resolved_when_publisher_present() {
        // Same as above, but with the publisher manifest also loaded — no warning.
        let dump = make_dump(vec![
            scope(
                0,
                "manifest_consistency_pub",
                "manifest.launch.xml",
                "",
                None,
            ),
            scope(
                1,
                "manifest_consistency_sub",
                "manifest.launch.xml",
                "",
                Some(0),
            ),
        ]);
        let index = overlay_index(&dump);

        let topic = &index.topics["/shared_data"];
        assert!(!topic.publishers.is_empty());
        assert!(!topic.subscribers.is_empty());

        let dangling_warnings: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "dangling-entity" && d.message.contains("/shared_data"))
            .collect();
        assert!(
            dangling_warnings.is_empty(),
            "expected no dangling-entity warnings, got: {dangling_warnings:?}"
        );
    }

    #[test]
    fn test_path_budget_overflow_child_exceeds_parent() {
        // Parent scope path: 100ms. Child scope path with same input/output: 200ms → error.
        let dump = make_dump(vec![
            scope(0, "manifest_path_parent", "manifest.launch.xml", "", None),
            scope(
                1,
                "manifest_path_child_overflow",
                "manifest.launch.xml",
                "",
                Some(0),
            ),
        ]);
        let index = overlay_index(&dump);

        let overflow_errors: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "latency-bound-overflow")
            .collect();
        assert_eq!(
            overflow_errors.len(),
            1,
            "expected 1 latency-bound-overflow error, got: {overflow_errors:?}"
        );
        let err = overflow_errors[0];
        assert_eq!(err.severity, Severity::Error);
        assert!(err.message.contains("max_latency_ms"));
        assert!(err.message.contains("200"));
        assert!(err.message.contains("100"));
    }

    #[test]
    fn test_path_budget_child_within_parent_ok() {
        // Parent path: 100ms. Child path with same input/output: 50ms → OK.
        let dump = make_dump(vec![
            scope(0, "manifest_path_parent", "manifest.launch.xml", "", None),
            scope(
                1,
                "manifest_path_child_ok",
                "manifest.launch.xml",
                "",
                Some(0),
            ),
        ]);
        let index = overlay_index(&dump);

        let overflow_errors: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "latency-bound-overflow")
            .collect();
        assert!(
            overflow_errors.is_empty(),
            "expected no latency-bound-overflow errors, got: {overflow_errors:?}"
        );
    }

    #[test]
    fn test_path_budget_unrelated_scopes_no_overflow() {
        // Two unrelated scopes (no parent-child relationship) declaring paths
        // with the same boundaries should NOT trigger latency-bound-overflow,
        // because the rule applies only along the scope tree.
        let dump = make_dump(vec![
            scope(0, "manifest_path_parent", "manifest.launch.xml", "", None),
            // Sibling scope (parent = None, not descendant of scope 0)
            scope(
                1,
                "manifest_path_child_overflow",
                "manifest.launch.xml",
                "",
                None,
            ),
        ]);
        let index = overlay_index(&dump);

        let overflow_errors: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "latency-bound-overflow")
            .collect();
        assert!(
            overflow_errors.is_empty(),
            "expected no latency-bound-overflow errors for unrelated scopes, got: {overflow_errors:?}"
        );
    }

    #[test]
    fn test_path_resolved_topic_names() {
        // Verify scope path input/output topics are resolved to FQNs.
        let dump = make_dump(vec![scope(
            0,
            "manifest_path_parent",
            "manifest.launch.xml",
            "/perception",
            None,
        )]);
        let index = overlay_index(&dump);

        let scope_path = index
            .scope_paths
            .iter()
            .find(|p| p.scope_id == 0 && p.path_name == "pipeline")
            .expect("pipeline path should be present");

        // Absolute names pass through unchanged
        assert_eq!(scope_path.input_topics, vec!["/sensor/raw"]);
        assert_eq!(scope_path.output_topics, vec!["/perception/objects"]);
    }

    #[test]
    fn test_cross_scope_publisher_only_loads_standalone() {
        // Publisher-only manifest validates standalone (no errors). The
        // cross-scope `dangling-entity` rule emits a "no subscribers"
        // warning for the unconsumed topic — this is expected and the
        // user is meant to suppress it via `external_topics: { ...:
        // external: sub }` when the consumer is intentionally outside
        // the tree. Test asserts: no errors, exactly one warning, and
        // the topic is recorded with no subscribers.
        let dump = make_dump(vec![scope(
            0,
            "manifest_consistency_pub",
            "manifest.launch.xml",
            "",
            None,
        )]);
        let index = overlay_index(&dump);

        assert_eq!(index.manifests.len(), 1);
        assert!(index.topics.contains_key("/shared_data"));

        let topic = &index.topics["/shared_data"];
        assert_eq!(topic.publishers, vec!["/source/out"]);
        assert!(topic.subscribers.is_empty());

        let errors: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .collect();
        assert!(
            errors.is_empty(),
            "expected no errors on publisher-only standalone manifest, got: {errors:?}"
        );
        let no_sub_warnings: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| {
                d.rule_id == "dangling-entity"
                    && d.message.contains("/shared_data")
                    && d.message.contains("0 subscribers")
            })
            .collect();
        assert_eq!(
            no_sub_warnings.len(),
            1,
            "expected exactly one 'no subscribers' warning on /shared_data, got: {no_sub_warnings:?}"
        );
    }

    #[test]
    fn test_external_topics_suppresses_dangling_pub() {
        use ros_launch_manifest_types::ExternalSide;
        // A manifest declaring an external producer should not emit
        // a dangling-entity warning for that topic's missing pub side.
        let dump = make_dump(vec![scope(
            0,
            "manifest_external_pub",
            "manifest.launch.xml",
            "",
            None,
        )]);
        let index = overlay_index(&dump);

        // The fixture must declare /external/in as an external pub
        // topic AND a subscriber that wires it locally; this confirms
        // the external mark suppresses what would otherwise be a
        // "no publishers" warning.
        assert_eq!(
            index.externals.get("/external/in"),
            Some(&ExternalSide::Pub),
            "externals map should record /external/in as external pub"
        );
        let dangling: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "dangling-entity" && d.message.contains("/external/in"))
            .collect();
        assert!(
            dangling.is_empty(),
            "external pub mark should suppress dangling-entity, got: {dangling:?}"
        );
    }

    // ── Phase 35: critical-path / graph-aware budget checks ──

    #[test]
    fn test_global_graph_builds_for_pipeline() {
        use super::super::manifest_graph::build_global_graph;

        let dump = make_dump(vec![scope(
            0,
            "manifest_pipeline",
            "manifest.launch.xml",
            "/perception",
            None,
        )]);
        let index = overlay_index(&dump);
        let graph = build_global_graph(&index);

        // 4 nodes from the pipeline fixture
        assert_eq!(graph.nodes.len(), 4);
        assert!(graph.nodes.contains_key("/perception/cropbox"));
        assert!(graph.nodes.contains_key("/perception/ground_filter"));
        assert!(graph.nodes.contains_key("/perception/fusion"));
        assert!(graph.nodes.contains_key("/perception/tracker"));

        // Edges exist (one per pub-sub pair on each topic)
        assert!(!graph.edges.is_empty(), "expected edges in pipeline graph");

        // Topic publisher/subscriber lookup
        assert!(
            graph
                .topic_publishers
                .contains_key("/perception/cropped_points")
        );
        assert!(
            graph
                .topic_subscribers
                .contains_key("/perception/cropped_points")
        );
    }

    #[test]
    fn test_critical_path_parallel_takes_max_not_sum() {
        // Parallel pipeline:
        //   in → lidar (50ms) → fusion (20ms) → out
        //   in → camera (30ms) ↗
        // Critical path = max(50, 30) + 20 = 70ms (NOT sum 100ms)
        // The fixture declares max_latency_ms: 70 — should pass cleanly.
        let dump = make_dump(vec![scope(
            0,
            "manifest_parallel_pipeline",
            "manifest.launch.xml",
            "",
            None,
        )]);
        let index = overlay_index(&dump);

        // The declared 70ms == critical path, so no chain-latency warning.
        let budget_warnings: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "chain-latency")
            .collect();
        assert!(
            budget_warnings.is_empty(),
            "expected no chain-latency warnings for parallel pipeline at exact \
             critical path budget, got: {budget_warnings:?}"
        );
    }

    #[test]
    fn test_critical_path_diagnostic_when_budget_too_tight() {
        use super::super::manifest_graph::{
            build_global_graph, critical_path, subgraph_for_scope_path, subtree_scope_ids,
        };

        let dump = make_dump(vec![scope(
            0,
            "manifest_parallel_pipeline",
            "manifest.launch.xml",
            "",
            None,
        )]);
        let index = overlay_index(&dump);
        let graph = build_global_graph(&index);

        let subtree = subtree_scope_ids(&index, 0);
        let subgraph = subgraph_for_scope_path(
            &graph,
            subtree,
            &["/sensor/raw".to_string()],
            &["/perception/fused_objects".to_string()],
        );

        let cp = critical_path(&subgraph, ChainRoute::Latest).expect("critical path should exist");

        // Should be 70 (max(50, 30) + 20), NOT 100 (sum)
        assert!(
            (cp.total_ms - 70.0).abs() < 0.001,
            "expected critical path 70ms, got {}",
            cp.total_ms
        );
        // Path should include the slowest branch (lidar) and fusion
        assert!(
            cp.nodes.iter().any(|n| n.contains("lidar_detector")),
            "critical path should pass through lidar (slower branch): {:?}",
            cp.nodes
        );
        assert!(
            cp.nodes.iter().any(|n| n.contains("fusion")),
            "critical path should reach fusion sink: {:?}",
            cp.nodes
        );
    }

    #[test]
    fn test_critical_path_mixed_transport_per_subscriber_override() {
        // Issue #44 — per-subscriber max_transport_ms override.
        //
        // Topology has two parallel branches that join at fusion. Topic
        // default transport is 10ms. The lidar branch overrides to 0ms
        // on the subscriber (intra-process collocation); the camera
        // branch inherits the 10ms default (network bridge).
        //
        // Critical path with the override:
        //   lidar:  50 + 0  + 20 = 70
        //   camera: 30 + 10 + 20 = 60
        //   max = 70
        //
        // Without per-sub override the lidar branch would be
        // 50 + 10 + 20 = 80, which would inflate the budget by 10ms.
        use super::super::manifest_graph::{
            build_global_graph, critical_path, subgraph_for_scope_path, subtree_scope_ids,
        };

        let dump = make_dump(vec![scope(
            0,
            "manifest_mixed_transport",
            "manifest.launch.xml",
            "",
            None,
        )]);
        let index = overlay_index(&dump);
        let graph = build_global_graph(&index);

        // Inspect the lidar→fusion edge to confirm the override is applied.
        let lidar_edge = graph
            .edges
            .iter()
            .find(|e| {
                e.from.contains("lidar_detector")
                    && e.to.contains("fusion")
                    && e.sub_endpoint == "lidar"
            })
            .expect("lidar→fusion edge missing");
        assert_eq!(
            lidar_edge.max_transport_ms,
            Some(0.0),
            "lidar→fusion edge should use sub-endpoint override (0ms), got {:?}",
            lidar_edge.max_transport_ms
        );

        // Camera edge should inherit the topic default.
        let camera_edge = graph
            .edges
            .iter()
            .find(|e| {
                e.from.contains("camera_detector")
                    && e.to.contains("fusion")
                    && e.sub_endpoint == "camera"
            })
            .expect("camera→fusion edge missing");
        assert_eq!(
            camera_edge.max_transport_ms,
            Some(10.0),
            "camera→fusion edge should inherit topic default (10ms), got {:?}",
            camera_edge.max_transport_ms
        );

        // Critical path should reflect the per-sub override → 70ms.
        let subtree = subtree_scope_ids(&index, 0);
        let subgraph = subgraph_for_scope_path(
            &graph,
            subtree,
            &["/sensor/raw".to_string()],
            &["/perception/fused_objects".to_string()],
        );
        let cp = critical_path(&subgraph, ChainRoute::Latest).expect("critical path should exist");
        assert!(
            (cp.total_ms - 70.0).abs() < 0.001,
            "expected critical path 70ms (lidar 50 + 0 transport + fusion 20), \
             got {}",
            cp.total_ms
        );
        assert!(
            cp.nodes.iter().any(|n| n.contains("lidar_detector")),
            "critical path should pass through the lidar branch (slowest with \
             override), got: {:?}",
            cp.nodes
        );

        // The declared 70ms scope budget matches the critical path → no
        // chain-latency warning expected.
        let budget_warnings: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "chain-latency")
            .collect();
        assert!(
            budget_warnings.is_empty(),
            "expected no chain-latency warnings at exact critical path budget, \
             got: {budget_warnings:?}"
        );
    }

    #[test]
    fn test_cross_scope_qos_match_pubsub_mismatch() {
        // Issue #45 — cross-scope qos-match.
        //
        // Pub scope declares topic with `reliability: best_effort`. Sub
        // scope declares per-endpoint override `reliability: reliable`.
        // After cross-scope merge:
        //   effective pub qos = best_effort (inherits topic default)
        //   effective sub qos = reliable     (endpoint override)
        // Pub offered (best_effort) < sub requested (reliable) → error.
        let dump = make_dump(vec![
            scope(
                0,
                "manifest_qos_match_pubsub_pub",
                "manifest.launch.xml",
                "",
                None,
            ),
            scope(
                1,
                "manifest_qos_match_pubsub_sub",
                "manifest.launch.xml",
                "",
                Some(0),
            ),
        ]);
        let index = overlay_index(&dump);

        let qos_errors: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "qos-match")
            .collect();

        assert!(
            qos_errors.iter().any(|d| d.message.contains("reliability")
                && d.message.contains("best_effort")
                && d.message.contains("reliable")),
            "expected cross-scope reliability mismatch error, got: {qos_errors:?}"
        );
    }

    /// Phase 70 W4: the lease is checked across scopes, where it matters —
    /// the publisher that asserts and the subscriber that times out are
    /// rarely declared in one file.
    #[test]
    fn test_cross_scope_qos_match_liveliness_lease() {
        let dump = make_dump(vec![
            scope(
                0,
                "manifest_qos_liveliness_pub",
                "manifest.launch.xml",
                "",
                None,
            ),
            scope(
                1,
                "manifest_qos_liveliness_sub",
                "manifest.launch.xml",
                "",
                Some(0),
            ),
        ]);
        let index = overlay_index(&dump);
        let qos_errors: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "qos-match")
            .collect();
        assert!(
            qos_errors
                .iter()
                .any(|d| d.message.contains("lease_duration")),
            "expected a cross-scope lease mismatch, got: {qos_errors:?}"
        );
        assert!(
            qos_errors.iter().any(|d| d.message.contains("liveliness")),
            "expected a cross-scope liveliness mismatch, got: {qos_errors:?}"
        );
    }

    /// rlm K26: an offered deadline longer than the requested one never
    /// matches, and across scopes it is the merged graph that sees the pair.
    #[test]
    fn test_cross_scope_qos_match_deadline_offered_longer() {
        let pub_yaml = "nodes:\n  p:\n    pub:\n      out: { qos: { deadline: 200ms } }\ntopics:\n  /t:\n    type: T\n    pub: [p/out]\n";
        let sub_yaml = "nodes:\n  s:\n    sub:\n      in: { qos: { deadline: 100ms } }\ntopics:\n  /t:\n    type: T\n    sub: [s/in]\n";
        let dump = make_dump(vec![
            scope(0, "k26_dl_pub", "manifest.launch.xml", "", None),
            scope(1, "k26_dl_sub", "manifest.launch.xml", "", Some(0)),
        ]);
        let index = inline_index(&dump, &[("k26_dl_pub", pub_yaml), ("k26_dl_sub", sub_yaml)]);
        let diags = qos_match_diags(&index);
        assert!(
            diags
                .iter()
                .any(|d| d.message.contains("'deadline'") && d.path.ends_with("qos.deadline")),
            "expected a cross-scope deadline mismatch, got: {diags:?}"
        );

        // Equal periods match.
        let pub_eq = pub_yaml.replace("200ms", "100ms");
        let index = inline_index(&dump, &[("k26_dl_pub", &pub_eq), ("k26_dl_sub", sub_yaml)]);
        assert!(qos_match_diags(&index).is_empty());
    }

    /// rlm K26: a subscriber's `max_rate` is judged across scopes against
    /// the rate the publisher's timer derives, not only a written one.
    #[test]
    fn test_cross_scope_max_rate_reads_the_derived_rate() {
        let pub_yaml = "nodes:\n  src:\n    pub: { out: {} }\n    paths:\n      tick: { trigger: { timer: { rate: 50Hz } }, output: [out] }\ntopics:\n  /data:\n    type: T\n    pub: [src/out]\n";
        let sub_yaml = "nodes:\n  ekf:\n    sub:\n      in: { max_rate: 20Hz }\ntopics:\n  /data:\n    type: T\n    sub: [ekf/in]\n";
        let dump = make_dump(vec![
            scope(0, "k26_mr_pub", "manifest.launch.xml", "", None),
            scope(1, "k26_mr_sub", "manifest.launch.xml", "", Some(0)),
        ]);
        let rate_diags = |index: &ManifestIndex| -> Vec<String> {
            index
                .merge_diagnostics
                .iter()
                .filter(|d| d.rule_id == "rate-hierarchy")
                .map(|d| d.message.clone())
                .collect()
        };
        let index = inline_index(&dump, &[("k26_mr_pub", pub_yaml), ("k26_mr_sub", sub_yaml)]);
        let got = rate_diags(&index);
        assert!(
            got.iter()
                .any(|m| m.contains("max_rate") && m.contains("ekf")),
            "expected the subscriber's max_rate judged on the derived rate, got: {got:?}"
        );

        // A bound at the derived rate holds.
        let sub_ok = sub_yaml.replace("20Hz", "50Hz");
        let index = inline_index(&dump, &[("k26_mr_pub", pub_yaml), ("k26_mr_sub", &sub_ok)]);
        let got = rate_diags(&index);
        assert!(!got.iter().any(|m| m.contains("max_rate")), "{got:?}");
    }

    // -- Issue #0083: QoS enum values --

    /// Load contracts written inline: `(pkg, yaml)` per file scope of `dump`,
    /// through the overlay channel as [`overlay_index`] does.
    fn inline_index(dump: &LaunchDump, contracts: &[(&str, &str)]) -> ManifestIndex {
        let tmp = tempfile::TempDir::new().unwrap();
        for (pkg, yaml) in contracts {
            let dir = tmp.path().join(pkg).join("launch");
            std::fs::create_dir_all(&dir).unwrap();
            std::fs::write(dir.join("manifest.contract.yaml"), yaml).unwrap();
        }
        let sources = ContractSources {
            target: Default::default(),
            overlays: vec![tmp.path().to_path_buf()],
            provider: false,
            lock: Default::default(),
            composable_processes: Default::default(),
            supervision: None,
            realization: None,
        };
        load_manifests(dump, &sources).unwrap()
    }

    const QOS_PUB: &str = "version: 1\nnodes:\n  bridge:\n    pub:\n      out:\n        qos: { durability: volatile }\ntopics:\n  /system/operation_mode/state:\n    type: T\n    pub: [bridge/out]\n";
    const QOS_SUB: &str = "version: 1\nargs:\n  operation_mode_durability:\n    choices: [volatile, transient_local]\nnodes:\n  controller:\n    sub:\n      operation_mode:\n        qos: { durability: $(var operation_mode_durability) }\ntopics:\n  /system/operation_mode/state:\n    type: T\n    sub: [controller/operation_mode]\n";

    fn qos_dump(sub_arg: Option<&str>) -> LaunchDump {
        let mut sub = scope(1, "qos_var_sub", "manifest.launch.xml", "", Some(0));
        if let Some(v) = sub_arg {
            sub.args
                .insert("operation_mode_durability".to_string(), v.to_string());
        }
        make_dump(vec![
            scope(0, "qos_var_pub", "manifest.launch.xml", "", None),
            sub,
        ])
    }

    fn qos_match_diags(index: &ManifestIndex) -> Vec<&Diagnostic> {
        index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "qos-match")
            .collect()
    }

    /// A `$(var <arg>)` in a QoS enum is evaluated per scope, from the arg
    /// the launch file passes, and the value is what is matched. It used to
    /// reach the match as the literal `$(var ...)` and pass.
    #[test]
    fn test_qos_var_is_evaluated_per_scope_arg() {
        let index = inline_index(
            &qos_dump(Some("transient_local")),
            &[("qos_var_pub", QOS_PUB), ("qos_var_sub", QOS_SUB)],
        );
        assert!(
            index.load_diagnostics.is_empty(),
            "{:?}",
            index.load_diagnostics
        );
        let errs = qos_match_diags(&index);
        assert_eq!(errs.len(), 1, "got: {errs:?}");
        assert!(
            errs[0].message.contains("offers 'volatile'")
                && errs[0].message.contains("requests 'transient_local'"),
            "{}",
            errs[0].message
        );

        let index = inline_index(
            &qos_dump(Some("volatile")),
            &[("qos_var_pub", QOS_PUB), ("qos_var_sub", QOS_SUB)],
        );
        assert!(
            index.load_diagnostics.is_empty(),
            "{:?}",
            index.load_diagnostics
        );
        assert!(qos_match_diags(&index).is_empty());
    }

    /// An arg value the QoS field cannot take, or an arg the launch file does
    /// not pass, refuses the contract with an error naming file and line --
    /// it used to be a `warn!` and a silently unchecked file.
    #[test]
    fn test_qos_var_outside_the_set_refuses_the_contract() {
        let free = QOS_SUB.replace("    choices: [volatile, transient_local]\n", "");
        let index = inline_index(
            &qos_dump(Some("transient-local")),
            &[("qos_var_pub", QOS_PUB), ("qos_var_sub", &free)],
        );
        let refused: Vec<_> = index
            .load_diagnostics
            .iter()
            .filter(|d| d.rule_id == "manifest-args")
            .collect();
        assert_eq!(refused.len(), 1, "{:?}", index.load_diagnostics);
        let m = &refused[0].message;
        assert!(m.contains("manifest.contract.yaml:8"), "{m}");
        assert!(m.contains("'transient-local'"), "{m}");
        assert!(m.contains("not a ROS 2 durability value"), "{m}");
        assert!(m.contains("accepted: volatile, transient_local"), "{m}");
        assert_eq!(refused[0].severity, Severity::Error);

        let index = inline_index(
            &qos_dump(None),
            &[("qos_var_pub", QOS_PUB), ("qos_var_sub", QOS_SUB)],
        );
        assert!(
            index
                .load_diagnostics
                .iter()
                .any(|d| d.rule_id == "manifest-args"
                    && d.message.contains("operation_mode_durability")),
            "{:?}",
            index.load_diagnostics
        );
    }

    /// A typo in a QoS enum refuses the contract at parse, naming the key,
    /// the value, the set and the line.
    #[test]
    fn test_qos_enum_typo_refuses_the_contract() {
        let typo = QOS_PUB.replace("durability: volatile", "durability: transient-local");
        let index = inline_index(&qos_dump(Some("volatile")), &[("qos_var_pub", &typo)]);
        let refused: Vec<_> = index
            .load_diagnostics
            .iter()
            .filter(|d| d.rule_id == "manifest-parse")
            .collect();
        assert_eq!(refused.len(), 1, "{:?}", index.load_diagnostics);
        let m = &refused[0].message;
        assert!(m.contains("manifest.contract.yaml:6"), "{m}");
        assert!(m.contains("nodes.bridge.pub.out.qos.durability"), "{m}");
        assert!(m.contains("`durability: transient-local`"), "{m}");
        assert!(m.contains("accepted: volatile, transient_local"), "{m}");
    }

    /// The cross-scope match refuses a value it does not know: it used to
    /// answer `true` for any pair outside its table. The parser refuses such
    /// a value, so it is written into the merged index directly.
    #[test]
    fn test_cross_scope_qos_match_unknown_durability_is_not_compatible() {
        let mut index = inline_index(
            &qos_dump(Some("volatile")),
            &[("qos_var_pub", QOS_PUB), ("qos_var_sub", QOS_SUB)],
        );
        index.merge_diagnostics.clear();
        let mut g = super::super::manifest_graph::build_global_graph(&index);
        for n in g.nodes.values_mut() {
            for p in n.publishers.values_mut().chain(n.subscribers.values_mut()) {
                if let Some(q) = p.qos.as_mut() {
                    q.durability = Some("transient-local".into());
                }
            }
        }
        check_cross_scope_qos_match(&mut index, &g);
        let errs = qos_match_diags(&index);
        assert_eq!(errs.len(), 1, "got: {errs:?}");
        assert_eq!(errs[0].severity, Severity::Error);
        assert!(
            errs[0]
                .message
                .contains("'transient-local' is not a ROS 2 value"),
            "{}",
            errs[0].message
        );

        // `system_default` is the RMW's: reported, not passed silently.
        index.merge_diagnostics.clear();
        for n in g.nodes.values_mut() {
            for p in n.publishers.values_mut() {
                if let Some(q) = p.qos.as_mut() {
                    q.durability = Some("system_default".into());
                }
            }
            for p in n.subscribers.values_mut() {
                if let Some(q) = p.qos.as_mut() {
                    q.durability = Some("transient_local".into());
                }
            }
        }
        check_cross_scope_qos_match(&mut index, &g);
        let d = qos_match_diags(&index);
        assert_eq!(d.len(), 1, "got: {d:?}");
        assert_eq!(d[0].severity, Severity::Warning);
    }

    // -- Phase 82: what a detector may see --

    /// The subscriber `n/s` of a one-node contract, for the FDTI rules.
    ///
    /// A `, mechanism: <m>` inside the `fault_reaction:` flow map is lifted
    /// out before parsing and set on the parsed edge: since rlm v0.3.36 the
    /// mechanism is the platform file's `realization:` and a contract
    /// stating it is refused, while these tests are about the arithmetic.
    fn fdti_sub(sub_yaml: &str) -> ros_launch_manifest_types::EndpointProps {
        use ros_launch_manifest_types::DetectMechanism as M;
        let mut yaml_sub = sub_yaml.to_string();
        let mut mechanism = None;
        for (word, m) in [
            ("qos", M::Qos),
            ("diagnostics", M::Diagnostics),
            ("application", M::Application),
        ] {
            let needle = format!(", mechanism: {word}");
            if yaml_sub.contains(&needle) {
                yaml_sub = yaml_sub.replace(&needle, "");
                mechanism = Some(m);
            }
        }
        let yaml = format!("nodes:\n  n:\n    sub:\n      s:\n{yaml_sub}");
        let m = ros_launch_manifest_types::parse::parse_manifest_str(&yaml).expect("parses");
        let mut props = m.nodes["n"].subscribers["s"].clone();
        if let Some(mech) = mechanism {
            props
                .on_violation
                .as_mut()
                .expect("a fault_reaction")
                .mechanism = mech;
        }
        props
    }

    /// W1: the interval is PER CLASS, the min over that class's mechanisms
    /// only. The L4 heartbeat's deadline (25ms, faster than its 30ms lease)
    /// is its omission detector and its latency bound (20ms) its late
    /// detector; neither leaks into the other.
    #[test]
    fn detector_interval_is_per_fault_class() {
        use ros_launch_manifest_types::FaultKind as F;
        let props = fdti_sub(
            "        min_rate: 100Hz\n        max_latency: 20ms\n        max_outage: 40ms\n        \
             qos: { liveliness: manual_by_topic, lease_duration: 30ms, deadline: 25ms }\n        \
             fault_reaction: { on: [omission], reaction: r }\n",
        );
        let at = |k| detector_interval_ms(&props, None, k);
        // Under `qos`, the default mechanism, nothing in the node evaluates
        // `max_outage`, so the omission detectors are the lease and the
        // deadline (rlm v0.3.69), the faster winning.
        assert_eq!(at(F::Omission), Some(25.0));
        // Late: min over the deadline and `max_latency`.
        assert_eq!(at(F::Late), Some(20.0));
        // Loss is `max_outage` (rlm v0.3.48), unevaluated here; `reported`
        // is the caller's (publisher side). `min_rate_hz` counts for nothing.
        assert_eq!(at(F::Loss), None);
        assert_eq!(at(F::Reported), None);

        let bare = fdti_sub("        min_rate: 100Hz\n        fault_reaction: { reaction: r }\n");
        for k in [F::Omission, F::Late, F::Loss] {
            assert_eq!(
                detector_interval_ms(&bare, None, k),
                None,
                "a rate floor is not a detector ({k:?})"
            );
        }
    }

    /// rlm v0.3.69 (1d27bf4): a QoS deadline detects an omission as well as
    /// lateness, under any mechanism, as the lease does; a deadline alone
    /// guards `on: omission` with the deadline as its detection time.
    #[test]
    fn a_qos_deadline_detects_an_omission() {
        use ros_launch_manifest_types::FaultKind as F;
        for mechanism in ["", ", mechanism: qos", ", mechanism: diagnostics"] {
            let props = fdti_sub(&format!(
                "        qos: {{ deadline: 30ms }}\n        \
                 fault_reaction: {{ on: [omission], reaction: r{mechanism} }}\n"
            ));
            let at = |k| detector_interval_ms(&props, None, k);
            assert_eq!(at(F::Omission), Some(30.0), "{mechanism}");
            assert_eq!(at(F::Late), Some(30.0), "{mechanism}");
            assert_eq!(at(F::Loss), None, "a deadline is not a loss bound");
            assert!(
                declared_detectors_not_counting("/n/s", &props, None, F::Omission).is_empty(),
                "the deadline is not declared in vain for an omission"
            );
        }
        // On the topic, the same.
        let topic = ros_launch_manifest_types::QosDecl {
            deadline: Some(ros_launch_manifest_types::duration::Duration::from_micros(
                40_000,
            )),
            ..Default::default()
        };
        let bare = fdti_sub("        fault_reaction: { on: [omission], reaction: r }\n");
        assert_eq!(
            detector_interval_ms(&bare, Some(&topic), F::Omission),
            Some(40.0)
        );
    }

    /// W3: `max_outage` (rlm v0.3.48, `max_age` before) counts toward an
    /// omission or a loss only where the node evaluates it on its own clock
    /// -- `diagnostics` or `application` -- and never under `qos`, the
    /// default. It never counts for `late`, which is `max_latency`'s.
    #[test]
    fn max_outage_detects_an_omission_only_when_something_evaluates_it() {
        use ros_launch_manifest_types::FaultKind as F;
        let with = |mechanism: &str| {
            fdti_sub(&format!(
                "        max_outage: 20ms\n        \
                 fault_reaction: {{ on: [omission], reaction: r{mechanism} }}\n"
            ))
        };
        let at = |p: &ros_launch_manifest_types::EndpointProps, k| detector_interval_ms(p, None, k);
        for k in [F::Omission, F::Loss] {
            assert_eq!(at(&with(""), k), None, "qos is the default ({k:?})");
            assert_eq!(at(&with(", mechanism: qos"), k), None);
            assert_eq!(at(&with(", mechanism: diagnostics"), k), Some(20.0));
            assert_eq!(at(&with(", mechanism: application"), k), Some(20.0));
        }
        assert_eq!(at(&with(", mechanism: application"), F::Late), None);
        // Evaluated, the outage bound and the lease race: the faster wins.
        let both = fdti_sub(
            "        max_outage: 20ms\n        qos: { lease_duration: 30ms }\n        \
             fault_reaction: { reaction: r, mechanism: application }\n",
        );
        assert_eq!(at(&both, F::Omission), Some(20.0));
    }

    /// W1: across the classes a hazard claims, the MAX governs, and saying
    /// less never buys slack. `on:` omitted claims rlm's default classes
    /// and is timed by the slowest one some detector covers; an explicit
    /// set is unguarded for each class nothing covers.
    #[test]
    fn a_hazard_is_timed_by_the_slowest_class_it_claims() {
        use ros_launch_manifest_types::FaultKind as F;
        assert_eq!(hazard_fault_kinds(&[]), (F::DEFAULT.to_vec(), false));
        assert_eq!(
            hazard_fault_kinds(&[F::Omission, F::Reported]),
            (vec![F::Omission, F::Reported], true)
        );

        // The L4 heartbeat: lease 30ms, age limit 20ms, no drop spec.
        let l4 = [
            (F::Omission, Some(30.0)),
            (F::Late, Some(20.0)),
            (F::Loss, None),
        ];
        // Omitted: 30ms, the max -- not the 20ms a min over every mechanism
        // gave before phase 82.
        assert_eq!(interval_over_kinds(&l4, false), Ok((F::Omission, 30.0)));
        // `on: [omission, late]`: the same 30ms.
        assert_eq!(interval_over_kinds(&l4[..2], true), Ok((F::Omission, 30.0)));
        // `on: omission` alone: 30ms, so the three spellings agree.
        assert_eq!(interval_over_kinds(&l4[..1], true), Ok((F::Omission, 30.0)));
        // An explicit class nothing covers is unguarded, even when another
        // claimed class is covered.
        assert_eq!(interval_over_kinds(&l4, true), Err(vec![F::Loss]));
        // Omitted, and nothing covers anything: unguarded for every class.
        let none = [(F::Omission, None), (F::Late, None), (F::Loss, None)];
        assert_eq!(
            interval_over_kinds(&none, false),
            Err(vec![F::Omission, F::Late, F::Loss])
        );
    }

    /// W2: the unguarded message names what counts for THIS class and the
    /// declared detectors it cannot use -- never `min_rate_hz`, and never
    /// recommends the `max_age` the subscriber already declares.
    #[test]
    fn hazard_unguarded_names_what_counts_and_what_is_declared_in_vain() {
        use ros_launch_manifest_types::FaultKind as F;
        let props = fdti_sub(
            "        min_rate: 100Hz\n        max_outage: 20ms\n        \
             fault_reaction: { on: [omission], reaction: r }\n",
        );
        let sub_ref = "/n/s".to_string();
        let subs = vec![(&sub_ref, &props)];
        let d = hazard_unguarded(
            "h",
            "/t",
            &[F::Omission],
            true,
            true,
            &subs,
            None,
            "hazards.h",
        );
        assert_eq!(d.len(), 1);
        let m = &d[0].message;
        assert!(
            m.contains("`on: omission`") && m.contains("lease_duration"),
            "{m}"
        );
        assert!(
            m.contains(
                "`max_outage: 20ms` is declared on '/n/s' but under a `qos` fault-reaction \
                 mechanism nothing in the node evaluates it"
            ),
            "{m}"
        );
        assert!(!m.contains("min_rate_hz"), "{m}");

        // Under `application` the outage bound counts, so it is not in vain.
        let evaluated = fdti_sub(
            "        max_outage: 20ms\n        fault_reaction: { reaction: r, mechanism: application }\n",
        );
        assert!(declared_detectors_not_counting("/n/s", &evaluated, None, F::Omission).is_empty());
    }

    /// #0046 item 1, mechanically: every detector the `hazard-unguarded`
    /// message RECOMMENDS must be one `detector_interval_ms` counts for the
    /// class being reported. The original defect was one message naming four
    /// mechanisms of which, for `on: omission`, exactly one worked and
    /// `min_rate_hz` worked for no class at all -- so the check is that each
    /// backticked key in a recommendation, declared ALONE, makes that class
    /// detected. Unlike the assertions above, this does not name the keys: a
    /// reworded or extended recommendation is re-checked against the
    /// arithmetic, so the two cannot drift apart again.
    #[test]
    fn every_recommended_detector_counts_for_the_class_it_is_recommended_for() {
        use ros_launch_manifest_types::FaultKind as F;
        let keys = |s: &str| -> Vec<String> {
            s.split('`')
                .skip(1)
                .step_by(2)
                .map(str::to_string)
                .collect()
        };
        for kind in [F::Omission, F::Late, F::Loss, F::Reported] {
            let text = detectors_that_count(kind);
            assert!(
                !text.contains("min_rate_hz"),
                "a rate floor is not a detector for any class, but {kind:?} recommends it: {text}"
            );
            for key in keys(text) {
                let props = match key.as_str() {
                    "lease_duration" => fdti_sub("        qos: { lease_duration: 30ms }\n"),
                    "deadline" => fdti_sub("        qos: { deadline: 25ms }\n"),
                    "max_latency" => fdti_sub("        max_latency: 20ms\n"),
                    // Recommended only with the mechanism that evaluates
                    // it, so it is checked with that mechanism; the
                    // mechanism names themselves are that qualifier.
                    "max_outage" => fdti_sub(
                        "        max_outage: 20ms\n        \
                         fault_reaction: { reaction: r, mechanism: application }\n",
                    ),
                    "diagnostics" | "application" => continue,
                    other => panic!(
                        "{kind:?} recommends `{other}`, which this test cannot check -- teach it \
                         the declaration that satisfies the key, or stop recommending the key"
                    ),
                };
                assert!(
                    detector_interval_ms(&props, None, kind).is_some(),
                    "{kind:?} recommends `{key}`, but declaring it alone detects nothing for \
                     {kind:?} -- the message would send an author to a key this arithmetic \
                     ignores"
                );
            }
        }
        // `reported` is accounted on the detector's OUTPUT topic by the
        // caller, so `detector_interval_ms` is always `None` for it and its
        // recommendation names no subscriber key to check.
        assert!(keys(detectors_that_count(F::Reported)).is_empty());
    }

    // ── Phase 35.5: cross-scope rate hierarchy ──

    #[test]
    fn test_cross_scope_rate_publisher_too_slow() {
        // Pub min_rate_hz=5 in one scope, topic rate_hz=10 → error.
        let dump = make_dump(vec![
            scope(0, "manifest_rate_pub_slow", "manifest.launch.xml", "", None),
            scope(
                1,
                "manifest_rate_sub_demand",
                "manifest.launch.xml",
                "",
                Some(0),
            ),
        ]);
        let index = overlay_index(&dump);

        let rate_errors: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "rate-hierarchy")
            .collect();

        // Two errors expected:
        //   1. pub min_rate_hz (5) < topic rate_hz (10)
        //   2. effective delivery (10) < sub min_rate_hz (8) — actually 10 >= 8, OK
        // Wait — effective delivery is 10 with no drop, sub demands 8, so OK.
        // Only the publisher error should fire.
        assert!(
            rate_errors
                .iter()
                .any(|d| d.message.contains("publisher cannot sustain")),
            "expected publisher rate error, got: {rate_errors:?}"
        );
    }

    #[test]
    fn test_cross_scope_rate_publisher_only_no_error() {
        // Just the publisher manifest — no subscriber demand to check.
        // Pub min_rate_hz=5, channel rate_hz=10 still triggers the
        // pub-vs-channel error (publisher can't sustain).
        let dump = make_dump(vec![scope(
            0,
            "manifest_rate_pub_slow",
            "manifest.launch.xml",
            "",
            None,
        )]);
        let index = overlay_index(&dump);

        let rate_errors: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "rate-hierarchy")
            .collect();

        // The pub-vs-channel error fires regardless of subscribers
        assert!(
            rate_errors
                .iter()
                .any(|d| d.message.contains("publisher cannot sustain")),
            "expected pub rate error, got: {rate_errors:?}"
        );
    }

    #[test]
    fn test_cross_scope_rate_subscriber_only_no_error() {
        // Sub demands 8 Hz but no publisher in the merged tree.
        // The dangling-entity check fires, but rate-hierarchy can't
        // check publisher rate (none exists).
        let dump = make_dump(vec![scope(
            0,
            "manifest_rate_sub_demand",
            "manifest.launch.xml",
            "",
            None,
        )]);
        let index = overlay_index(&dump);

        let rate_errors: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "rate-hierarchy")
            .collect();
        assert!(
            rate_errors.is_empty(),
            "expected no rate errors when no publisher exists, got: {rate_errors:?}"
        );

        // dangling-entity warning IS expected
        let dangling: Vec<_> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "dangling-entity" && d.message.contains("/shared_stream"))
            .collect();
        assert_eq!(dangling.len(), 1);
    }

    #[test]
    fn test_subtree_scope_ids_includes_descendants() {
        use super::super::manifest_graph::subtree_scope_ids;

        // Build a 3-level scope tree: 0 → 1 → 2
        let dump = make_dump(vec![
            scope(0, "manifest_simple", "manifest.launch.xml", "/", None),
            scope(1, "manifest_simple", "manifest.launch.xml", "/a", Some(0)),
            scope(2, "manifest_simple", "manifest.launch.xml", "/a/b", Some(1)),
        ]);
        let index = overlay_index(&dump);

        let subtree_of_0 = subtree_scope_ids(&index, 0);
        assert!(subtree_of_0.contains(&0));
        assert!(subtree_of_0.contains(&1));
        assert!(subtree_of_0.contains(&2));

        let subtree_of_1 = subtree_scope_ids(&index, 1);
        assert!(!subtree_of_1.contains(&0));
        assert!(subtree_of_1.contains(&1));
        assert!(subtree_of_1.contains(&2));

        let subtree_of_2 = subtree_scope_ids(&index, 2);
        assert!(!subtree_of_2.contains(&0));
        assert!(!subtree_of_2.contains(&1));
        assert!(subtree_of_2.contains(&2));
    }

    // ── Phase 40.2/40.6: two-step contract resolution (overlay/provider) ──

    fn write_marker_manifest(path: &std::path::Path, marker: &str) {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).unwrap();
        }
        std::fs::write(
            path,
            format!(
                "version: 1\n\
                 nodes:\n  \
                 source:\n    pub:\n      {marker}: {{}}\n\
                 topics:\n  \
                 {marker}:\n    type: std_msgs/msg/String\n    pub: [source/{marker}]\n"
            ),
        )
        .unwrap();
    }

    fn scope_with_path(
        id: usize,
        pkg: Option<&str>,
        file: &str,
        path: Option<&std::path::Path>,
    ) -> ScopeEntry {
        ScopeEntry {
            config_span: Default::default(),
            entry_context: None,
            id,
            origin: Some(ScopeOrigin {
                pkg: pkg.map(String::from),
                file: file.to_string(),
                path: path.map(|p| p.to_string_lossy().into_owned()),
            }),
            ns: "".to_string(),
            args: HashMap::new(),
            parent: None,
            include_line: None,
            arg_lines: Default::default(),
        }
    }

    #[test]
    fn test_contract_stem_all_launch_suffixes() {
        assert_eq!(contract_stem("bringup.launch.xml"), "bringup");
        assert_eq!(contract_stem("bringup.launch.py"), "bringup");
        assert_eq!(contract_stem("bringup.launch.yaml"), "bringup");
        assert_eq!(contract_stem("bringup.launch"), "bringup");
        // Unrecognized suffix passes through unchanged.
        assert_eq!(contract_stem("bringup.xml"), "bringup.xml");
    }

    #[test]
    fn test_resolve_provider_path_none_when_origin_path_missing() {
        let scope = scope_with_path(0, Some("mypkg"), "bringup.launch.xml", None);
        assert!(resolve_provider_path(&scope).is_none());
    }

    #[test]
    fn test_resolve_provider_path_uses_origin_dir() {
        let launch_file = PathBuf::from("/opt/ros/share/mypkg/launch/bringup.launch.xml");
        let scope = scope_with_path(0, Some("mypkg"), "bringup.launch.xml", Some(&launch_file));
        let path = resolve_provider_path(&scope).unwrap();
        assert_eq!(
            path,
            PathBuf::from("/opt/ros/share/mypkg/launch/bringup.contract.yaml")
        );
    }

    #[test]
    fn test_precedence_overlay_beats_provider() {
        let tmp = tempfile::TempDir::new().unwrap();
        let root = tmp.path();

        let launch_dir = root.join("install/mypkg/share/mypkg/launch");
        let launch_file = launch_dir.join("bringup.launch.xml");
        write_marker_manifest(&launch_dir.join("bringup.contract.yaml"), "provider_marker");
        std::fs::write(&launch_file, "<launch/>").unwrap();

        let overlay_root = root.join("overlay");
        write_marker_manifest(
            &overlay_root.join("mypkg/launch/bringup.contract.yaml"),
            "overlay_marker",
        );

        let scope = scope_with_path(0, Some("mypkg"), "bringup.launch.xml", Some(&launch_file));
        let dump = make_dump(vec![scope]);

        // Both channels present — overlay wins.
        let sources = ContractSources {
            target: Default::default(),
            overlays: vec![overlay_root.clone()],
            provider: true,
            lock: Default::default(),
            composable_processes: Default::default(),
            supervision: None,
            realization: None,
        };
        let index = load_manifests(&dump, &sources).unwrap();
        assert_eq!(index.manifests[&0].channel, ContractChannel::Overlay);
        assert!(index.topics.contains_key("/overlay_marker"));

        // Overlay removed — provider wins.
        let sources = ContractSources {
            target: Default::default(),
            overlays: Vec::new(),
            provider: true,
            lock: Default::default(),
            composable_processes: Default::default(),
            supervision: None,
            realization: None,
        };
        let dump = make_dump(vec![scope_with_path(
            0,
            Some("mypkg"),
            "bringup.launch.xml",
            Some(&launch_file),
        )]);
        let index = load_manifests(&dump, &sources).unwrap();
        assert_eq!(index.manifests[&0].channel, ContractChannel::Provider);
        assert!(index.topics.contains_key("/provider_marker"));
    }

    #[test]
    fn test_provider_skipped_when_origin_path_is_none() {
        // Old record.json (pre-Phase-40) has no origin.path — provider
        // lookup must not panic and must fall through (here: to nothing,
        // since no other channel is configured).
        let scope = scope_with_path(0, Some("mypkg"), "bringup.launch.xml", None);
        let dump = make_dump(vec![scope]);
        let sources = ContractSources {
            target: Default::default(),
            overlays: Vec::new(),
            provider: true,
            lock: Default::default(),
            composable_processes: Default::default(),
            supervision: None,
            realization: None,
        };
        let index = load_manifests(&dump, &sources).unwrap();
        assert!(index.manifests.is_empty());
    }

    #[test]
    fn test_no_provider_contracts_flag_disables_provider_channel() {
        let tmp = tempfile::TempDir::new().unwrap();
        let root = tmp.path();
        let launch_dir = root.join("share/mypkg/launch");
        let launch_file = launch_dir.join("bringup.launch.xml");
        write_marker_manifest(&launch_dir.join("bringup.contract.yaml"), "provider_marker");
        std::fs::write(&launch_file, "<launch/>").unwrap();

        let scope = scope_with_path(0, Some("mypkg"), "bringup.launch.xml", Some(&launch_file));
        let dump = make_dump(vec![scope]);

        // provider: false emulates --no-provider-contracts — sidecar exists
        // on disk but must not be picked up.
        let sources = ContractSources {
            target: Default::default(),
            overlays: Vec::new(),
            provider: false,
            lock: Default::default(),
            composable_processes: Default::default(),
            supervision: None,
            realization: None,
        };
        let index = load_manifests(&dump, &sources).unwrap();
        assert!(index.manifests.is_empty());
    }

    #[test]
    fn test_overlay_underscore_pkg_convention() {
        let tmp = tempfile::TempDir::new().unwrap();
        let overlay_root = tmp.path().join("overlay");
        write_marker_manifest(
            &overlay_root.join("_/launch/bringup.contract.yaml"),
            "overlay_marker",
        );

        // pkg: None — uses the "_" convention shared by overlay/provider.
        let scope = scope_with_path(0, None, "bringup.launch.xml", None);
        let dump = make_dump(vec![scope]);
        let sources = ContractSources {
            target: Default::default(),
            overlays: vec![overlay_root],
            provider: false,
            lock: Default::default(),
            composable_processes: Default::default(),
            supervision: None,
            realization: None,
        };
        let index = load_manifests(&dump, &sources).unwrap();
        assert_eq!(index.manifests.len(), 1);
        assert_eq!(index.manifests[&0].channel, ContractChannel::Overlay);
        assert!(index.topics.contains_key("/overlay_marker"));
    }

    // ── Phase 41.3: overlay-root discovery ──

    /// Serializes tests that mutate `PLAY_LAUNCH_CONTRACTS`/`XDG_CONFIG_HOME`
    /// — `std::env` is process-global, and `cargo test` runs tests on
    /// multiple threads within the same process by default.
    static ENV_GUARD: std::sync::Mutex<()> = std::sync::Mutex::new(());

    /// RAII guard that snapshots and restores an env var, so a panicking
    /// assertion inside a test still leaves the environment clean for
    /// whichever test runs next while holding `ENV_GUARD`.
    struct EnvVarRestore {
        key: &'static str,
        original: Option<String>,
    }

    impl EnvVarRestore {
        fn unset(key: &'static str) -> Self {
            let original = std::env::var(key).ok();
            // SAFETY: serialized by `ENV_GUARD`, held for the guard's lifetime.
            unsafe { std::env::remove_var(key) };
            Self { key, original }
        }

        fn set(key: &'static str, value: &std::path::Path) -> Self {
            let original = std::env::var(key).ok();
            // SAFETY: serialized by `ENV_GUARD`, held for the guard's lifetime.
            unsafe { std::env::set_var(key, value) };
            Self { key, original }
        }
    }

    impl Drop for EnvVarRestore {
        fn drop(&mut self) {
            // SAFETY: serialized by `ENV_GUARD`.
            match &self.original {
                Some(v) => unsafe { std::env::set_var(self.key, v) },
                None => unsafe { std::env::remove_var(self.key) },
            }
        }
    }

    #[test]
    fn test_discover_overlay_root_explicit_wins_over_other_channels() {
        let _lock = ENV_GUARD.lock().unwrap_or_else(|e| e.into_inner());
        let tmp = tempfile::TempDir::new().unwrap();
        let env_dir = tmp.path().join("env_root");
        std::fs::create_dir_all(&env_dir).unwrap();
        let _env = EnvVarRestore::set("PLAY_LAUNCH_CONTRACTS", &env_dir);

        let explicit = tmp.path().join("explicit_root");
        std::fs::create_dir_all(&explicit).unwrap();
        assert_eq!(
            discover_overlay_root(Some(&explicit)).unwrap(),
            Some(explicit.clone())
        );
    }

    /// A `--contracts` path that does not exist is a user error, not a
    /// reason to quietly use something else.
    ///
    /// It used to be accepted unconditionally, so the overlay simply resolved
    /// no files and the provider sidecar supplied the contract instead:
    /// "0 overlay, 1 provider", exit 0. A CI gate would report success having
    /// validated against the vendor's contract rather than the overlay it was
    /// told to use. `--sched` already hard-errors on a missing explicit path.
    #[test]
    fn test_discover_overlay_root_explicit_must_exist() {
        let _lock = ENV_GUARD.lock().unwrap_or_else(|e| e.into_inner());
        let tmp = tempfile::TempDir::new().unwrap();
        // A valid fallback is present, to prove we do not silently take it.
        let env_dir = tmp.path().join("env_root");
        std::fs::create_dir_all(&env_dir).unwrap();
        let _env = EnvVarRestore::set("PLAY_LAUNCH_CONTRACTS", &env_dir);

        let missing = tmp.path().join("does_not_exist");
        let err = discover_overlay_root(Some(&missing)).unwrap_err();
        let msg = err.to_string();
        assert!(msg.contains("is not a directory"), "{msg}");
        assert!(msg.contains("does_not_exist"), "names the path: {msg}");
    }

    #[test]
    fn test_discover_overlay_root_env_var_wins_over_xdg() {
        let _lock = ENV_GUARD.lock().unwrap_or_else(|e| e.into_inner());
        let tmp = tempfile::TempDir::new().unwrap();
        let env_dir = tmp.path().join("env_root");
        std::fs::create_dir_all(&env_dir).unwrap();
        let xdg_dir = tmp.path().join("xdg_root/play_launch/contracts");
        std::fs::create_dir_all(&xdg_dir).unwrap();

        let _env = EnvVarRestore::set("PLAY_LAUNCH_CONTRACTS", &env_dir);
        let _xdg = EnvVarRestore::set("XDG_CONFIG_HOME", &tmp.path().join("xdg_root"));

        assert_eq!(discover_overlay_root(None).unwrap(), Some(env_dir));
    }

    #[test]
    fn test_discover_overlay_root_falls_back_to_xdg_when_env_var_missing() {
        let _lock = ENV_GUARD.lock().unwrap_or_else(|e| e.into_inner());
        let tmp = tempfile::TempDir::new().unwrap();
        let xdg_base = tmp.path().join("xdg_root");
        let xdg_dir = xdg_base.join("play_launch/contracts");
        std::fs::create_dir_all(&xdg_dir).unwrap();

        let _env = EnvVarRestore::unset("PLAY_LAUNCH_CONTRACTS");
        let _xdg = EnvVarRestore::set("XDG_CONFIG_HOME", &xdg_base);

        assert_eq!(discover_overlay_root(None).unwrap(), Some(xdg_dir));
    }

    #[test]
    fn test_discover_overlay_root_env_var_ignored_when_dir_missing() {
        let _lock = ENV_GUARD.lock().unwrap_or_else(|e| e.into_inner());
        let tmp = tempfile::TempDir::new().unwrap();
        let xdg_base = tmp.path().join("xdg_root");
        let xdg_dir = xdg_base.join("play_launch/contracts");
        std::fs::create_dir_all(&xdg_dir).unwrap();

        // PLAY_LAUNCH_CONTRACTS points at a directory that doesn't exist —
        // must be skipped in favor of XDG, not just silently returned.
        let _env = EnvVarRestore::set("PLAY_LAUNCH_CONTRACTS", &tmp.path().join("nope"));
        let _xdg = EnvVarRestore::set("XDG_CONFIG_HOME", &xdg_base);

        assert_eq!(discover_overlay_root(None).unwrap(), Some(xdg_dir));
    }

    #[test]
    fn test_discover_overlay_root_empty_xdg_config_home_treated_as_unset() {
        let _lock = ENV_GUARD.lock().unwrap_or_else(|e| e.into_inner());
        let tmp = tempfile::TempDir::new().unwrap();
        let home = tmp.path().join("home");
        let default_xdg_dir = home.join(".config/play_launch/contracts");
        std::fs::create_dir_all(&default_xdg_dir).unwrap();

        let _env = EnvVarRestore::unset("PLAY_LAUNCH_CONTRACTS");
        // XDG spec: empty value must be treated as unset → fall back to
        // $HOME/.config, not to a relative "play_launch/contracts" path.
        let _xdg = EnvVarRestore::set("XDG_CONFIG_HOME", std::path::Path::new(""));
        let _home = EnvVarRestore::set("HOME", &home);

        assert_eq!(discover_overlay_root(None).unwrap(), Some(default_xdg_dir));
    }

    #[test]
    fn test_discover_overlay_root_none_when_nothing_exists() {
        let _lock = ENV_GUARD.lock().unwrap_or_else(|e| e.into_inner());
        let tmp = tempfile::TempDir::new().unwrap();

        let _env = EnvVarRestore::set("PLAY_LAUNCH_CONTRACTS", &tmp.path().join("nope1"));
        let _xdg = EnvVarRestore::set("XDG_CONFIG_HOME", &tmp.path().join("nope2"));

        // This assumes /etc/play_launch/contracts doesn't exist on the test
        // host — true for any stock CI/dev box; skip if it somehow does.
        if std::path::Path::new("/etc/play_launch/contracts").is_dir() {
            eprintln!(
                "SKIP: /etc/play_launch/contracts exists on this host, \
                 can't test the all-missing case"
            );
            return;
        }

        assert_eq!(discover_overlay_root(None).unwrap(), None);
    }

    /// A scope path written in the Vocabulary v2 spelling must resolve to the
    /// same input topics as the legacy `input:` list.
    ///
    /// This is not style. `explicit-trigger` actively tells authors to migrate
    /// to `trigger:`, and reading `decl.input` alone made that migration
    /// resolve to ZERO input topics — which does not fail. It produces a scope
    /// path with no route, so the mapper silently falls back to ranking by
    /// budget. On `rt_workspace` the provenance went from
    /// `points_to_cmd segment drain 2/2` to `non-chain budget_ms=5` while both
    /// priorities stayed 39/38 by coincidence of the fixture, so no numeric
    /// check would have caught it.
    #[test]
    fn a_scope_path_resolves_the_same_from_either_trigger_spelling() {
        use ros_launch_manifest_types::parse::parse_manifest_str;

        let legacy = r#"
version: 1
event_chains:
  e2e:
    trigger: { input: [points_raw] }
    output: [cmd]
    max_latency: 30ms
"#;
        let v2 = r#"
version: 1
event_chains:
  e2e:
    trigger: { input: [points_raw] }
    output: [cmd]
    max_latency: 30ms
"#;

        let resolve_one = |yaml: &str| {
            let manifest = parse_manifest_str(yaml).expect("parses");
            let scope = ScopeEntry {
                config_span: Default::default(),
                entry_context: None,
                id: 0,
                origin: None,
                ns: "/perception".to_string(),
                args: Default::default(),
                parent: None,
                include_line: None,
                arg_lines: Default::default(),
            };
            let mut index = ManifestIndex::default();
            resolve_scope_paths(&manifest, &scope, &mut index);
            index.scope_paths
        };

        let legacy_paths = resolve_one(legacy);
        let v2_paths = resolve_one(v2);

        assert_eq!(legacy_paths.len(), 1);
        assert_eq!(
            legacy_paths[0].input_topics,
            vec!["/perception/points_raw".to_string()],
            "legacy spelling lost its input"
        );
        assert_eq!(
            v2_paths[0].input_topics, legacy_paths[0].input_topics,
            "the v2 spelling must resolve the same input topics as the legacy one — \
             an empty list here is an event chain with no route, which degrades \
             silently rather than failing"
        );
        assert_eq!(v2_paths[0].output_topics, legacy_paths[0].output_topics);
    }

    // ── Issue #0048: a contract that names a node the launch tree lacks ──

    /// Write `yaml` as the contract for every file scope in `dump` and load.
    ///
    /// The same shape as [`overlay_index`], except the contract text is the
    /// test's own rather than a fixture from the manifest repository — these
    /// cases turn on the exact node KEYS a contract uses, which no shared
    /// fixture can be repurposed for without making the shared fixture
    /// about this.
    fn overlay_index_with(dump: &LaunchDump, yaml: &str) -> ManifestIndex {
        let tmp = tempfile::TempDir::new().unwrap();
        for scope in &dump.scopes {
            let Some(origin) = &scope.origin else {
                continue;
            };
            let pkg_dir = origin.pkg.as_deref().unwrap_or("_");
            let stem = contract_stem(&origin.file);
            let dest_dir = tmp.path().join(pkg_dir).join("launch");
            std::fs::create_dir_all(&dest_dir).unwrap();
            std::fs::write(dest_dir.join(format!("{stem}.contract.yaml")), yaml).unwrap();
        }
        let sources = ContractSources {
            target: Default::default(),
            overlays: vec![tmp.path().to_path_buf()],
            provider: false,
            lock: Default::default(),
            composable_processes: Default::default(),
            supervision: None,
            realization: None,
        };
        load_manifests(dump, &sources).unwrap()
    }

    /// The launch tree of `tests/fixtures/simple_test/launch/unnamed_node.
    /// launch.xml`, which is where #0048 was measured: an un-named node whose
    /// namespace comes from its OWN attribute, so the scope namespace ("")
    /// does not predict where it lands.
    fn unnamed_node_dump(with_records: bool) -> LaunchDump {
        use super::super::launch_dump::NodeRecord;
        let mut dump = make_dump(vec![scope(
            0,
            "identity_test",
            "unnamed_node.launch.xml",
            "",
            None,
        )]);
        if with_records {
            dump.node.push(NodeRecord {
                config_seq: Default::default(),
                param_origins: Default::default(),
                start_delay_secs: None,
                on_exit_shutdown: None,
                lifecycle: None,
                lifecycle_autostart: None,
                lifecycle_configure_only: None,
                executable: "talker".to_string(),
                package: Some("demo_nodes_cpp".to_string()),
                // No `name=` — the #0017 case. The bare identity is the
                // EXECUTABLE, so the key an author would naturally write
                // (the model's `talker-1`) is exactly the one that misses.
                name: None,
                namespace: Some("/identity_test".to_string()),
                exec_name: Some("talker".to_string()),
                params: vec![],
                params_files: vec![],
                param_sources: Vec::new(),
                remaps: vec![],
                ros_args: None,
                args: None,
                cmd: vec![],
                env: None,
                env_unset: Vec::new(),
                launch_prefix: None,
                sigterm_timeout: None,
                sigkill_timeout: None,
                shutdown_on_exit_codes: None,
                cwd: None,
                output: None,
                respawn: None,
                respawn_delay: None,
                global_params: None,
                scope: Some(0),
                source_line: None,
            });
        }
        dump
    }

    fn identity_diags(index: &ManifestIndex) -> Vec<&Diagnostic> {
        index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "node-identity-unknown")
            .collect()
    }

    #[test]
    fn a_contract_key_the_launch_tree_does_not_have_is_reported_with_candidates() {
        // Measured symptom of #0048: this contract resolved `talker-1` to
        // `/talker-1` where the node is `/identity_test/talker`, and `check`
        // reported `1 clean, 0 errors, 0 warnings`.
        let yaml = r#"
version: 1
nodes:
  talker-1:
    pub: [chatter]
topics:
  chatter:
    type: std_msgs/msg/String
    pub: [talker-1/chatter]
    sub: []
    external: sub
"#;
        let index = overlay_index_with(&unnamed_node_dump(true), yaml);
        let diags = identity_diags(&index);
        assert_eq!(
            diags.len(),
            1,
            "one finding per unknown key, deduped across the sites naming it; got {:?}",
            index.merge_diagnostics
        );
        let d = diags[0];
        assert_eq!(d.severity, Severity::Error);
        assert_eq!(d.path, "nodes.talker-1");
        assert!(d.message.contains("'talker-1'"), "{}", d.message);
        // The phantom FQN, named so the reader can match it against
        // `--export-graph`, which was the only way to see this before.
        assert!(d.message.contains("'/talker-1'"), "{}", d.message);
        // The candidate: the bare name the dump really has.
        assert!(
            d.message.contains("Did you mean 'talker'?"),
            "{}",
            d.message
        );
        assert!(
            index.total_errors >= 1,
            "an Error must reach the tally, or `check` still exits 0"
        );
    }

    #[test]
    fn an_absolute_contract_key_passes_through_and_stays_clean() {
        // The control, and the reason `contract capture` emits
        // absolute keys: an absolute name never goes near the namespace
        // fallback, so it cannot be mis-qualified and must not be reported.
        let yaml = r#"
version: 1
nodes:
  /identity_test/talker:
    pub: [chatter]
topics:
  chatter:
    type: std_msgs/msg/String
    pub: [/identity_test/talker/chatter]
    sub: []
    external: sub
"#;
        let index = overlay_index_with(&unnamed_node_dump(true), yaml);
        assert!(
            identity_diags(&index).is_empty(),
            "absolute keys pass through verbatim: {:?}",
            identity_diags(&index)
        );
    }

    #[test]
    fn with_no_launch_records_for_the_scope_the_fallback_stays_silent() {
        // The other control, and the gate: a contract checked against a
        // scope the dump says nothing about is a legitimate mode (it is what
        // lets a contract be checked with no launch tree at all), and no
        // lookup was possible, so there is nothing to report. Same contract
        // as the failing case above, same scope — only the records differ.
        let yaml = r#"
version: 1
nodes:
  talker-1:
    pub: [chatter]
topics:
  chatter:
    type: std_msgs/msg/String
    pub: [talker-1/chatter]
    sub: []
    external: sub
"#;
        let index = overlay_index_with(&unnamed_node_dump(false), yaml);
        assert!(
            identity_diags(&index).is_empty(),
            "no records for the scope means no lookup was possible: {:?}",
            identity_diags(&index)
        );
        assert_eq!(index.manifests.len(), 1, "the contract still loads");
    }

    #[test]
    fn an_endpoint_ref_naming_an_unknown_node_is_reported_at_its_own_path() {
        // `resolve_endpoint_ref` has the same shape as `resolve_node_fqn`
        // and the same hole: a `node/endpoint` ref whose node part misses is
        // qualified against the scope namespace too. Here the node part is
        // named ONLY by the endpoint ref, so `nodes:` cannot catch it.
        let yaml = r#"
version: 1
nodes:
  talker:
    pub: [chatter]
topics:
  chatter:
    type: std_msgs/msg/String
    pub: [talker/chatter]
    sub: [ghost_listener/chatter]
"#;
        let index = overlay_index_with(&unnamed_node_dump(true), yaml);
        let diags = identity_diags(&index);
        assert_eq!(diags.len(), 1, "{:?}", index.merge_diagnostics);
        assert_eq!(diags[0].path, "topics.chatter.sub");
        assert!(
            diags[0].message.contains("'ghost_listener'"),
            "{}",
            diags[0].message
        );
        // Nothing in this scope is within the edit-distance budget for a
        // 14-character key, so the real set is listed instead of a guess.
        assert!(
            diags[0].message.contains("This scope declares 'talker'"),
            "{}",
            diags[0].message
        );
    }

    #[test]
    fn the_suggestion_is_budgeted_by_key_length() {
        // Mirrors `field_table::nearest`: an unrelated key gets no guess.
        // Unbudgeted nearest-wins would confidently answer "did you mean
        // 'talker'?" for every key in the file.
        let known = ["talker", "listener"];
        assert!(candidate_phrase("talker-1", &known).contains("Did you mean 'talker'?"));
        assert!(candidate_phrase("talkre", &known).contains("Did you mean 'talker'?"));
        // Distance 6 from 'talker', 8 from 'listener'; budget for a
        // 9-character key is 3.
        let far = candidate_phrase("gyroscope", &known);
        assert!(!far.contains("Did you mean"), "{far}");
        assert!(far.contains("'talker', 'listener'"), "{far}");
    }

    // ── Issue #0055: action refs are reconciled like topic and service refs ──

    #[test]
    fn an_action_ref_resolves_against_the_launch_tree_not_the_scope_namespace() {
        // #0055's symptom, and worse than #0048's: `resolve_actions` mapped
        // every ref through `qualify_endpoint_ref`, which prepends the scope
        // namespace and stops. The scope's namespace here is "" while the
        // node's own `namespace=` puts it at `/identity_test/talker`, so the
        // server ref resolved to `/talker/navigate` — a vertex nothing runs —
        // even though `index.node_identity` held the right answer and the
        // same ref under `topics:` or `services:` would have found it.
        let yaml = r#"
version: 1
nodes:
  talker:
    pub: [chatter]
actions:
  navigate:
    type: nav2_msgs/action/NavigateToPose
    server: [talker/navigate]
    client: [talker/navigate_client]
"#;
        let index = overlay_index_with(&unnamed_node_dump(true), yaml);
        assert!(
            identity_diags(&index).is_empty(),
            "the node IS in the launch tree; nothing to report: {:?}",
            identity_diags(&index)
        );
        let action = index
            .actions
            .get("/navigate")
            .expect("the action resolves under the scope namespace");
        assert_eq!(
            action.servers,
            vec!["/identity_test/talker/navigate".to_string()],
            "an action's server ref must resolve through the launch dump's \
             identity map, exactly as a topic's `pub:` and a service's \
             `server:` do — `/talker/navigate` is the naive qualification"
        );
        assert_eq!(
            action.clients,
            vec!["/identity_test/talker/navigate_client".to_string()],
            "the client side goes through the same reconciliation"
        );
    }

    #[test]
    fn an_action_ref_naming_an_unknown_node_is_reported_at_its_own_path() {
        // #0048's diagnostic, at the site that never called the function
        // that emits it. Both sides are named only by the action refs, so
        // `nodes:` cannot catch either.
        let yaml = r#"
version: 1
nodes:
  talker:
    pub: [chatter]
actions:
  navigate:
    type: nav2_msgs/action/NavigateToPose
    server: [ghost_navigator/navigate]
    client: [talker/navigate]
"#;
        let index = overlay_index_with(&unnamed_node_dump(true), yaml);
        let diags = identity_diags(&index);
        assert_eq!(diags.len(), 1, "{:?}", index.merge_diagnostics);
        assert_eq!(diags[0].severity, Severity::Error);
        assert_eq!(diags[0].path, "actions.navigate.server");
        assert!(
            diags[0].message.contains("'ghost_navigator'"),
            "{}",
            diags[0].message
        );
        assert!(
            index.total_errors >= 1,
            "an Error must reach the tally, or `check` still exits 0"
        );
    }

    #[test]
    fn an_absolute_action_ref_passes_through_verbatim() {
        // The control: an absolute ref never goes near either the identity
        // map or the namespace fallback, so it must resolve unchanged and
        // must not be reported.
        let yaml = r#"
version: 1
actions:
  navigate:
    type: nav2_msgs/action/NavigateToPose
    server: [/identity_test/talker/navigate]
    client: [/somewhere/else/navigate]
"#;
        let index = overlay_index_with(&unnamed_node_dump(true), yaml);
        assert!(
            identity_diags(&index).is_empty(),
            "absolute refs cannot be mis-qualified: {:?}",
            identity_diags(&index)
        );
        let action = index.actions.get("/navigate").expect("resolves");
        assert_eq!(
            action.servers,
            vec!["/identity_test/talker/navigate".to_string()]
        );
        assert_eq!(action.clients, vec!["/somewhere/else/navigate".to_string()]);
    }

    // -- Issue #0115: the reaction walk follows the reaction, not every output --

    /// `repro/walk_longest` from the Autoware 2.1.0 contracts: a handler
    /// reacts to a lost input by requesting a stop, the operator commands it
    /// on its timer (`safe_state` on `cmd`, 2 s), and the gate forwards it.
    /// The operator also publishes a status the handler caches, and the
    /// handler's heartbeat feeds a gate watchdog (10 s settle).
    const WALK_REACTION: &str = r#"use: { iso26262: "^1" }
hazards:
  lost:
    integrity: ASIL_B
    monitors: [/s/avail]
    on: omission
    ftti: 3s
    reaction: stop
event_chains:
  stop:
    trigger: { input: [/s/avail] }
    output: [/s/final]
nodes:
  handler:
    sub:
      avail: { qos: { liveliness: manual_by_topic, lease_duration: 500ms }, fault_reaction: { on: [omission], reaction: react } }
      op_status: { sampled: true }
    pub: { request: {}, heartbeat: {} }
    concurrency: { exclusive: [[react, publish]] }
    paths:
      react: { trigger: { input: [avail] }, output: [request], max_latency: 10ms }
      publish: { trigger: { timer: { rate: 10Hz } }, output: [heartbeat], max_latency: 1ms }
  operator:
    sub: { request: { sampled: true } }
    pub: { cmd: {}, status: {} }
    paths:
      on_timer:
        trigger: { timer: { rate: 30Hz } }
        output: [cmd, status]
        max_latency: 5ms
        safe_state: { emits: cmd, settle: 2s }
  gate:
    sub:
      cmd: {}
      heartbeat: { qos: { liveliness: manual_by_topic, lease_duration: 500ms }, fault_reaction: { on: [omission], reaction: heartbeat_stop } }
    pub: { final: {} }
    concurrency: { exclusive: [] }
    paths:
      forward: { trigger: { input: [cmd] }, output: [final], max_latency: 2ms }
      heartbeat_stop:
        trigger: { input: [heartbeat] }
        output: [final]
        max_latency: 100ms
        safe_state: { emits: final, settle: 10s }
topics:
  /s/avail: { type: std_msgs/msg/Empty, external: pub, sub: [handler/avail] }
  /s/request: { type: std_msgs/msg/Empty, pub: [handler/request], sub: [operator/request] }
  /s/status: { type: std_msgs/msg/Empty, pub: [operator/status], sub: [handler/op_status] }
  /s/heartbeat: { type: std_msgs/msg/Empty, pub: [handler/heartbeat], sub: [gate/heartbeat] }
  /s/cmd: { type: std_msgs/msg/Empty, pub: [operator/cmd], sub: [gate/cmd] }
  /s/final: { type: std_msgs/msg/Empty, pub: [gate/final], external: { side: sub, on_silence: { after: 1s } } }
"#;

    fn frt_messages(index: &ManifestIndex) -> Vec<String> {
        index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "fault-reaction-time")
            .map(|d| d.message.clone())
            .collect()
    }

    fn walk_reaction_dump() -> LaunchDump {
        make_dump(vec![scope(
            0,
            "walk_reaction",
            "manifest.launch.xml",
            "/s",
            None,
        )])
    }

    #[test]
    fn the_reaction_walk_takes_the_reaction_route_not_the_longest() {
        let index = inline_index(&walk_reaction_dump(), &[("walk_reaction", WALK_REACTION)]);
        let got = frt_messages(&index);
        assert_eq!(got.len(), 1, "{got:?}");
        let m = &got[0];
        // handler/react 10 + operator/on_timer (33.33 sampling + 5) + gate/forward 2.
        assert!(
            m.contains("/s/handler/react -> /s/operator/on_timer (+33.33ms sampling) -> /s/gate/forward = 50.33ms"),
            "{m}"
        );
        assert!(
            m.contains("settle 2000.00ms"),
            "the operator's settle, not the gate watchdog's: {m}"
        );
        assert!(
            !m.contains("heartbeat_stop") && !m.contains("handler/publish"),
            "{m}"
        );
    }

    // -- rlm K34 (v0.3.44, design issue 60): a watchdog reacts on its timer --

    /// A gate that judges its heartbeat's age on a 10 Hz timer and commands
    /// the stop from that timer. The reaction is the timer path; the hop is
    /// its 5 ms plus one 100 ms period. `WITHIN` is replaced per test.
    const WATCHDOG: &str = r#"use: { iso26262: "^1" }
hazards:
  lost:
    integrity: ASIL_B
    monitors: [/s/heartbeat]
    on: omission
    ftti: 3s
    reaction: stop
event_chains:
  stop:
    trigger: { input: [/s/heartbeat] }
    output: [/s/final]
nodes:
  gate:
    sub:
      cmd: {}
      heartbeat: { qos: { liveliness: manual_by_topic, lease_duration: 500ms }, fault_reaction: { on: [omission], reaction: watchdog, within: WITHIN } }
    pub: { final: {} }
    paths:
      forward: { trigger: { input: [cmd] }, output: [final], max_latency: 2ms }
      watchdog:
        trigger: { timer: { rate: 10Hz } }
        output: [final]
        max_latency: 5ms
        safe_state: { emits: final, settle: 1s }
topics:
  /s/heartbeat: { type: std_msgs/msg/Empty, external: pub, sub: [gate/heartbeat] }
  /s/cmd: { type: std_msgs/msg/Empty, external: pub, sub: [gate/cmd] }
  /s/final: { type: std_msgs/msg/Empty, pub: [gate/final], external: { side: sub, on_silence: { after: 1s } } }
"#;

    fn watchdog_index(within: &str, reaction: &str) -> ManifestIndex {
        let yaml = WATCHDOG
            .replace("WITHIN", within)
            .replace("reaction: watchdog", &format!("reaction: {reaction}"));
        inline_index(&walk_reaction_dump(), &[("walk_reaction", yaml.as_str())])
    }

    fn rule_messages(index: &ManifestIndex, rule: &str) -> Vec<String> {
        index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == rule)
            .map(|d| d.message.clone())
            .collect()
    }

    #[test]
    fn k34_a_timer_path_is_a_reachable_fault_reaction() {
        let index = watchdog_index("200ms", "watchdog");
        let unreachable = rule_messages(&index, "reaction-unreachable");
        assert!(unreachable.is_empty(), "{unreachable:?}");
        // A path neither triggered by the subscription nor a timer still is.
        let index = watchdog_index("200ms", "forward");
        let unreachable = rule_messages(&index, "reaction-unreachable");
        assert_eq!(unreachable.len(), 1, "{unreachable:?}");
    }

    #[test]
    fn k34_reaction_within_covers_the_timer_period() {
        // 5 ms + 100 ms: within 50 ms is too short although max_latency fits.
        let index = watchdog_index("50ms", "watchdog");
        let within = rule_messages(&index, "reaction-within");
        assert_eq!(within.len(), 1, "{within:?}");
        assert!(within[0].contains("105.00ms"), "{}", within[0]);
        // 110 ms covers the hop.
        let index = watchdog_index("110ms", "watchdog");
        let within = rule_messages(&index, "reaction-within");
        assert!(within.is_empty(), "{within:?}");
    }

    #[test]
    fn k34_the_walk_charges_the_watchdog_its_period_at_the_guard() {
        let index = watchdog_index("110ms", "watchdog");
        let got = frt_messages(&index);
        assert_eq!(got.len(), 1, "{got:?}");
        assert!(
            got[0].contains("/s/gate/watchdog (+100.00ms sampling) = 105.00ms"),
            "{}",
            got[0]
        );
    }

    // -- Issue #0116: a chain's ends are paths, not nodes --

    /// The odometry-to-command shape of Autoware's control: the controller's
    /// 30 Hz timer reads the odometry it caches and publishes the command,
    /// the gate forwards each command. The gate also caches the odometry and
    /// runs a 10 Hz status timer, which reads it but publishes no command.
    const CHAIN_ENDS: &str = r#"nodes:
  controller:
    sub: { odom: { sampled: true } }
    pub: { cmd: {} }
    paths:
      control: { trigger: { timer: { rate: 30Hz } }, output: [cmd], max_latency: 5ms }
  gate:
    sub:
      odom: { sampled: true }
      cmd: {}
    pub: { out: {}, status: {} }
    paths:
      forward: { trigger: { input: [cmd] }, output: [out], max_latency: 2ms }
      status: { trigger: { timer: { rate: 10Hz } }, output: [status], max_latency: 100ms }
event_chains:
  odom_to_out:
    trigger: { input: [/odom] }
    output: [/out]
    max_latency: 45ms
topics:
  /odom: { type: nav_msgs/msg/Odometry, external: pub, sub: [controller/odom, gate/odom] }
  /cmd: { type: std_msgs/msg/Empty, pub: [controller/cmd], sub: [gate/cmd] }
  /out: { type: std_msgs/msg/Empty, pub: [gate/out], external: sub }
  /status: { type: std_msgs/msg/Empty, pub: [gate/status], external: sub }
"#;

    #[test]
    fn a_chain_starts_at_a_path_that_reads_its_input_and_ends_at_one_that_publishes_its_output() {
        let dump = make_dump(vec![scope(
            0,
            "chain_ends",
            "manifest.launch.xml",
            "",
            None,
        )]);
        let index = inline_index(&dump, &[("chain_ends", CHAIN_ENDS)]);
        let chain: Vec<&String> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "chain-latency" || d.rule_id == "chain-sampling-feasibility")
            .map(|d| &d.message)
            .collect();
        // controller/control 33.33 + 5, then gate/forward 2: 40.33 ms. The
        // gate's status timer neither publishes /out nor is a route to it.
        assert!(chain.is_empty(), "{chain:?}");
        // A budget below the real route still fails, on the real route.
        let tight = CHAIN_ENDS.replace("max_latency: 45ms", "max_latency: 39ms");
        let index = inline_index(&dump, &[("chain_ends", &tight)]);
        let chain: Vec<&String> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "chain-latency")
            .map(|d| &d.message)
            .collect();
        assert_eq!(chain.len(), 1, "{chain:?}");
        assert!(
            chain[0].contains("/controller/control (+33.33ms sampling) → /gate/forward = 40.33ms"),
            "{}",
            chain[0]
        );
    }

    // -- Issue #0117: a client may fall to a mode of an enclosing scope --

    const MODE_PARENT: &str = r#"use: { iso26262: "^1" }
nodes:
  src:
    pub: { avail: {} }
    paths:
      tick: { trigger: { timer: { rate: 10Hz } }, output: [avail], max_latency: 1ms }
hazards:
  lost:
    integrity: ASIL_B
    monitors: [/s/avail]
    on: omission
    ftti: 3s
    reaction: stop
event_chains:
  stop:
    trigger: { input: [/s/avail] }
    output: [/s/final]
  hard_stop:
    trigger: { input: [/s/avail] }
    output: [/s/final]
modes:
  stopping:
    fallback: [stopped]
  stopped:
    reaction: hard_stop
topics:
  /s/avail: { type: std_msgs/msg/Empty, pub: [src/avail] }
"#;
    const MODE_CHILD: &str = r#"nodes:
  handler:
    sub:
      avail: { qos: { liveliness: manual_by_topic, lease_duration: 500ms }, fault_reaction: { on: [omission], reaction: react } }
    cli:
      operate: { timeout: 100ms, on_timeout: { enters: stopped } }
    pub: { final: {} }
    paths:
      react: { trigger: { input: [avail] }, output: [operate], max_latency: 10ms }
  operator:
    srv: { operate: {} }
    pub: { cmd: {} }
    paths:
      on_req: { trigger: { input: [operate] }, output: [cmd], max_latency: 5ms, safe_state: { emits: cmd, settle: 1s } }
  stopper:
    sub: { cmd: {} }
    pub: { final: {} }
    paths:
      fwd: { trigger: { input: [cmd] }, output: [final], max_latency: 2ms }
topics:
  /s/avail: { type: std_msgs/msg/Empty, sub: [handler/avail] }
  /s/cmd: { type: std_msgs/msg/Empty, pub: [operator/cmd], sub: [stopper/cmd] }
  /s/final: { type: std_msgs/msg/Empty, pub: [stopper/final], external: sub }
services:
  /s/operate: { type: std_srvs/srv/Trigger, client: [handler/operate], server: [operator/operate] }
"#;

    fn enters_diags(index: &ManifestIndex) -> Vec<String> {
        index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "call-enters-unknown-mode")
            .map(|d| d.message.clone())
            .collect()
    }

    #[test]
    fn a_client_enters_a_mode_its_parent_scope_declares() {
        let dump = make_dump(vec![
            scope(0, "mode_parent", "manifest.launch.xml", "/s", None),
            scope(1, "mode_child", "manifest.launch.xml", "/s", Some(0)),
        ]);
        let index = inline_index(
            &dump,
            &[("mode_parent", MODE_PARENT), ("mode_child", MODE_CHILD)],
        );
        assert!(
            enters_diags(&index).is_empty(),
            "{:?}",
            enters_diags(&index)
        );
        // A name no visible scope declares is still refused.
        let typo = MODE_CHILD.replace("enters: stopped", "enters: stoped");
        let index = inline_index(
            &dump,
            &[("mode_parent", MODE_PARENT), ("mode_child", &typo)],
        );
        assert_eq!(enters_diags(&index).len(), 1, "{:?}", enters_diags(&index));
    }

    // -- Issue #0118: a dropped node's values are not read --

    const DROPPED_NODE: &str = r#"args:
  use_mon: { type: bool }
nodes:
  src:
    pub: { out: {} }
    paths:
      tick: { trigger: { timer: { rate: 10Hz } }, output: [out], max_latency: 1ms }
  mon:
    if: $(var use_mon)
    sub:
      in: { max_outage: $(param timeout) s }
topics:
  /s/out: { type: std_msgs/msg/Empty, pub: [src/out], sub: [mon/in], external: sub }
"#;

    #[test]
    fn a_node_its_condition_drops_reads_no_parameter() {
        let unknown = |use_mon: &str| {
            let mut s = scope(0, "dropped_node", "manifest.launch.xml", "/s", None);
            s.args.insert("use_mon".to_string(), use_mon.to_string());
            let index = inline_index(&make_dump(vec![s]), &[("dropped_node", DROPPED_NODE)]);
            index
                .merge_diagnostics
                .iter()
                .filter(|d| d.rule_id == "param-node-unknown")
                .count()
        };
        assert_eq!(
            unknown("false"),
            0,
            "the contract drops /s/mon: nothing reads its parameter"
        );
        // Kept, and absent from the launch tree: still an error.
        assert_eq!(unknown("true"), 1);
    }

    // -- rlm v0.3.53: a let read only under a dropped event chain --

    const LAZY_LET: &str = r#"args:
  use_lidar: { type: bool }
let:
  scan: 60 s / $(param /s/lidar rotation_speed)
  age: $(let scan) + 50ms
event_chains:
  lidar_chain:
    if: $(var use_lidar)
    trigger: { input: [/s/in] }
    output: [/s/out]
    max_latency: $(let age)
"#;

    #[test]
    fn a_let_read_only_by_a_dropped_chain_is_not_evaluated() {
        let unknown = |use_lidar: &str| {
            let mut s = scope(0, "lazy_let", "manifest.launch.xml", "/s", None);
            s.args
                .insert("use_lidar".to_string(), use_lidar.to_string());
            let index = inline_index(&make_dump(vec![s]), &[("lazy_let", LAZY_LET)]);
            index
                .merge_diagnostics
                .iter()
                .filter(|d| d.rule_id == "param-node-unknown")
                .map(|d| d.path.clone())
                .collect::<Vec<_>>()
        };
        assert!(
            unknown("false").is_empty(),
            "the chain is not declared: nothing reads the entry"
        );
        // Declared, and the LiDAR is not in the launch tree: the entry's error.
        assert_eq!(unknown("true"), vec!["let.scan".to_string()]);
    }

    // -- Issue #0119: a server declared external in another scope --

    #[test]
    fn a_server_declared_external_in_another_scope_is_not_dangling() {
        let client = "nodes:\n  tm:\n    cli:\n      req: { call: async }\nservices:\n  control_mode_request:\n    type: autoware_vehicle_msgs/srv/ControlModeCommand\n    client: [tm/req]\n";
        let vehicle = "services:\n  /control/control_mode_request:\n    type: autoware_vehicle_msgs/srv/ControlModeCommand\n    external: server\n";
        let dump = make_dump(vec![
            scope(0, "p3_root", "manifest.launch.xml", "", None),
            scope(1, "p3_client", "manifest.launch.xml", "/control", Some(0)),
            scope(2, "p3_vehicle", "manifest.launch.xml", "", Some(0)),
        ]);
        let index = inline_index(&dump, &[("p3_client", client), ("p3_vehicle", vehicle)]);
        let dangling: Vec<&String> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "dangling-entity")
            .map(|d| &d.message)
            .collect();
        assert!(
            dangling.is_empty(),
            "{dangling:?} externals={:?}",
            index.endpoint_externals
        );
    }
}

/// contract-semantics.md section 7 decision 4 (register K11, K12): a link's
/// designed bound is the contract's, its measurement the target's platform
/// file's, and every verdict names the target.
#[cfg(test)]
mod target_fact_tests {
    use super::*;
    use ros_launch_manifest_types::measured::{Measured, Observed, ObservedJitter};

    fn index_with(target: TargetFacts) -> ManifestIndex {
        let launch = Path::new(env!("CARGO_MANIFEST_DIR"))
            .ancestors()
            .nth(3)
            .expect("the repository root")
            .join("tests/fixtures/contract_takeover_link/launch/bringup.launch.xml");
        let record = crate::verbs::parse_launch_file(&launch, Default::default())
            .unwrap_or_else(|e| panic!("parse {}: {e}", launch.display()));
        let dump: LaunchDump =
            serde_json::from_str(&serde_json::to_string(&record).expect("json")).expect("a dump");
        load_manifests(
            &dump,
            &ContractSources {
                provider: true,
                target,
                ..Default::default()
            },
        )
        .expect("load")
    }

    fn link_diags(index: &ManifestIndex) -> Vec<&Diagnostic> {
        index
            .manifests
            .values()
            .flat_map(|m| m.diagnostics.iter())
            .filter(|d| d.rule_id.starts_with("link-"))
            .collect()
    }

    fn ms(v: f64) -> ros_launch_manifest_types::duration::Duration {
        format!("{v}ms").parse().expect("a duration")
    }

    #[test]
    fn without_measurements_every_link_is_unverified_on_the_target() {
        let index = index_with(TargetFacts {
            name: Some("nucleo".into()),
            discovery_allowance_ms: None,
            measured: None,
        });
        let d = link_diags(&index);
        assert_eq!(d.len(), 2, "{d:#?}");
        assert!(
            d.iter()
                .all(|d| d.rule_id == "link-unsourced" && d.message.contains("'nucleo'"))
        );
    }

    /// #264 (ros-contract v0.3.70): a subscriber's measured time to match
    /// over the target's discovery allowance is `discovery-measured-exceeds`;
    /// one within it, and any with no allowance stated, is not (negative
    /// controls).
    #[test]
    fn a_measured_discovery_over_the_allowance_is_reported() {
        let observed = |max: f64| Observed {
            max: ms(max),
            min: None,
            configured: None,
            n: Some(3),
            run: Some("r1".into()),
            source: None,
            conditions: None,
        };
        let diags = |allowance: Option<f64>, max: f64| {
            let mut measured = Measured::default();
            measured
                .discovery
                .insert("/handler/availability".into(), observed(max));
            let index = index_with(TargetFacts {
                name: Some("nucleo".into()),
                discovery_allowance_ms: allowance,
                measured: Some(measured),
            });
            index
                .manifests
                .values()
                .flat_map(|m| m.diagnostics.iter())
                .filter(|d| d.rule_id == "discovery-measured-exceeds")
                .map(|d| d.message.clone())
                .collect::<Vec<_>>()
        };
        let over = diags(Some(100.0), 180.0);
        assert_eq!(over.len(), 1, "{over:#?}");
        assert!(over[0].contains("handler/availability") && over[0].contains("80.00ms over"));
        assert!(diags(Some(200.0), 180.0).is_empty());
        assert!(diags(None, 180.0).is_empty());
    }

    #[test]
    fn a_measurement_over_the_designed_bound_is_fact_against_design() {
        let mut measured = Measured::default();
        measured.links.insert(
            "handler_availability".into(),
            Observed {
                max: ms(80.0),
                min: None,
                configured: None,
                n: Some(100),
                run: None,
                source: None,
                conditions: None,
            },
        );
        measured.links.insert(
            "handler_control_mode".into(),
            Observed {
                max: ms(100.0),
                min: None,
                configured: None,
                n: Some(100),
                run: None,
                source: None,
                conditions: None,
            },
        );
        let index = index_with(TargetFacts {
            name: Some("nucleo".into()),
            discovery_allowance_ms: None,
            measured: Some(measured),
        });
        let d = link_diags(&index);
        assert_eq!(d.len(), 1, "{d:#?}");
        assert_eq!(d[0].rule_id, "link-measured-exceeds");
        assert!(
            d[0].message.contains("handler_availability") && d[0].message.contains("23.00ms over")
        );
    }

    #[test]
    fn a_measured_timer_jitter_replaces_the_contracts() {
        let mut measured = Measured::default();
        measured.timers.insert(
            "handler/watch".into(),
            ObservedJitter {
                jitter: ms(7.0),
                n: None,
                run: None,
            },
        );
        let target = TargetFacts {
            name: Some("nucleo".into()),
            discovery_allowance_ms: None,
            measured: Some(measured),
        };
        let mut m = ros_launch_manifest_types::parse::parse_manifest_str(
            "version: 1\nnodes:\n  handler:\n    pub: { o: {} }\n    paths:\n      watch: { trigger: { timer: { rate: 10Hz } }, output: [o] }\n",
        )
        .unwrap();
        fold_measured(&mut m, "/sys", &target);
        let j = m.nodes["handler"].paths["watch"]
            .timer_jitter()
            .and_then(ros_launch_manifest_types::Bound::ms);
        assert_eq!(j, Some(7.0));
    }
}

/// autoware-contract #46: a chain with no route is reported, and the bounds
/// table does not list its budget as judged by `chain-latency`.
#[cfg(test)]
mod chain_route_tests {
    use super::*;

    fn index_of(fixture: &str) -> ManifestIndex {
        let launch = Path::new(env!("CARGO_MANIFEST_DIR"))
            .ancestors()
            .nth(3)
            .expect("the repository root")
            .join("tests/fixtures")
            .join(fixture)
            .join("launch/bringup.launch.xml");
        let record = crate::verbs::parse_launch_file(&launch, Default::default())
            .unwrap_or_else(|e| panic!("parse {}: {e}", launch.display()));
        let dump: LaunchDump =
            serde_json::from_str(&serde_json::to_string(&record).expect("json")).expect("a dump");
        load_manifests(
            &dump,
            &ContractSources {
                provider: true,
                ..Default::default()
            },
        )
        .expect("load")
    }

    /// rlm v0.3.63 (nano-ros #7325): E2E protection over the merged tree.
    /// The island requires protection on /traj, which the HPC contract
    /// protects (clean), and on /plain, which no contract protects; /alarm
    /// reuses /traj's Data ID from another contract. With no platform file
    /// every protected topic is `e2e-carrier-unstated`; with one stating
    /// `companion` the carrier reaches the model.
    #[test]
    fn e2e_is_judged_over_the_merged_tree_and_its_carrier_comes_from_the_platform_file() {
        let index = index_of("contract_e2e");
        let on = |rule: &str| -> Vec<String> {
            let mut v: Vec<String> = index
                .merge_diagnostics
                .iter()
                .chain(index.manifests.values().flat_map(|m| m.diagnostics.iter()))
                .filter(|d| d.rule_id == rule)
                .map(|d| d.path.clone())
                .collect();
            v.sort();
            v
        };
        assert_eq!(
            on("e2e-required-undeclared"),
            ["nodes.gateway.sub.plain.e2e"]
        );
        assert_eq!(
            on("e2e-data-id-duplicate").len(),
            1,
            "{:?}",
            index.merge_diagnostics
        );
        assert_eq!(
            on("e2e-carrier-unstated"),
            [
                "topics./alarm.e2e.carrier",
                "topics./state.e2e.carrier",
                "topics./traj.e2e.carrier"
            ]
        );
        assert_eq!(index.topics["/traj"].e2e.map(|e| e.data_id), Some(0x0101));

        let launch = Path::new(env!("CARGO_MANIFEST_DIR"))
            .ancestors()
            .nth(3)
            .expect("the repository root")
            .join("tests/fixtures/contract_e2e/launch/bringup.launch.xml");
        let record = crate::verbs::parse_launch_file(&launch, Default::default()).expect("parse");
        let dump: LaunchDump =
            serde_json::from_str(&serde_json::to_string(&record).expect("json")).expect("a dump");
        let realization = ros_launch_manifest_types::parse::parse_realization_str(
            "topics:\n  /traj: { e2e: { carrier: companion } }\n  /state: { e2e: { carrier: companion } }\n  /alarm: { e2e: { carrier: native } }\n",
        )
        .expect("realization");
        let index = load_manifests(
            &dump,
            &ContractSources {
                provider: true,
                realization: Some(realization),
                ..Default::default()
            },
        )
        .expect("load");
        let unstated = index
            .manifests
            .values()
            .flat_map(|m| m.diagnostics.iter())
            .filter(|d| d.rule_id == "e2e-carrier-unstated")
            .count();
        assert_eq!(unstated, 0);
        assert_eq!(
            index.topics["/traj"].e2e.and_then(|e| e.carrier),
            Some(ros_launch_manifest_types::E2eCarrier::Companion)
        );
    }

    /// rlm v0.3.59: `in_mode` takes a path off the routes of a chain judged
    /// at another value of its mode (autoware-contract #122); a chain starts
    /// at a service request (#121); an endpoint under a false launch
    /// condition is not declared (#85); a topic key reads a launch
    /// configuration (#83).
    #[test]
    fn a_chain_is_judged_in_its_modes_and_may_start_at_a_request() {
        let index = index_of("contract_chain_modes");
        let on = |rule: &str, chain: &str| {
            index
                .merge_diagnostics
                .iter()
                .find(|d| d.rule_id == rule && d.path == format!("event_chains.{chain}"))
                .map(|d| d.message.clone())
        };
        assert_eq!(
            on("chain-latency", "s.kin_auto"),
            None,
            "{:?}",
            index.merge_diagnostics
        );
        assert_eq!(on("chain-sampling-feasibility", "s.kin_auto"), None);
        // play_launch #251: a chain whose only input no path running in its
        // modes takes is unrouted in those modes, and says why.
        let idle = on("chain-unrouted", "s.ext2_auto").expect("an idle input routes nothing");
        assert!(
            idle.contains("in its modes (gate_mode: AUTO) no running path takes its input /s/ext2"),
            "{idle}"
        );
        // autoware-contract #162: in AUTO no running path takes gate2's
        // external command, so that hop is not a route through gate2's
        // node-level vertex (its 100 ms status timer).
        assert_eq!(
            on("chain-latency", "s.kin2_auto"),
            None,
            "{:?}",
            index.merge_diagnostics
        );
        assert!(
            on("chain-latency", "s.kin_any")
                .expect("every mode's routes")
                .contains("992.00ms"),
            "{:?}",
            index.merge_diagnostics
        );
        assert_eq!(
            on("chain-unrouted", "s.request"),
            None,
            "{:?}",
            index.merge_diagnostics
        );
        let request = on("chain-latency", "s.request").expect("the request's route is judged");
        assert!(
            request.contains("/s/api/on_request -> /s/agg/tick (+100.00ms sampling) = 107.00ms"),
            "{request}"
        );
        assert!(
            index.topics.contains_key("/s/cam/front/info"),
            "{:?}",
            index.topics.keys()
        );
        assert!(
            !index.topics.contains_key("/s/det03"),
            "{:?}",
            index.topics.keys()
        );
        assert!(
            !index
                .merge_diagnostics
                .iter()
                .chain(index.manifests.values().flat_map(|m| m.diagnostics.iter()))
                .any(|d| d.message.contains("det03")),
            "{:?}",
            index.merge_diagnostics
        );
    }

    #[test]
    fn an_unrouted_chain_is_reported_and_judged_by_nothing() {
        let index = index_of("contract_chain_unrouted");
        let d: Vec<&Diagnostic> = index
            .merge_diagnostics
            .iter()
            .filter(|d| d.rule_id == "chain-unrouted")
            .collect();
        assert_eq!(d.len(), 1, "{:?}", index.merge_diagnostics);
        assert!(
            d[0].message
                .contains("no contract node of its scope publishes its output /s/cmd"),
            "{}",
            d[0].message
        );
        let b = index
            .stated
            .iter()
            .find(|b| b.key == "event_chains.s.e2e.max_latency")
            .expect("the chain's budget is stated");
        assert!(
            !b.checked_by.iter().any(|c| c == "chain-latency"),
            "{:?}",
            b.checked_by
        );
    }

    /// Design issue 65 (autoware-contract #31, #120): a sampled input lands
    /// on the paths that `reads:` it, and the read waits for the reader's
    /// next release: the trigger's period (the gate, 20ms) or its
    /// subscriber's `max_outage` (the planner, 150ms). An unknown wait is
    /// named, not charged as zero.
    #[test]
    fn a_sampled_read_waits_for_its_readers_next_release() {
        let index = index_of("contract_chain_reads");
        let msg = |rule: &str, chain: &str| {
            index
                .merge_diagnostics
                .iter()
                .find(|d| d.rule_id == rule && d.path == format!("event_chains.{chain}"))
                .map(|d| d.message.clone())
                .unwrap_or_else(|| panic!("no {rule} on {chain}: {:?}", index.merge_diagnostics))
        };
        let kin = msg("chain-latency", "s.kin");
        assert!(
            kin.contains(
                "critical path: /s/gate/fwd (+20.00ms sampling) = 22.00ms (2.00ms event-segment + \
                 20.00ms sampling_cost)"
            ),
            "{kin}"
        );
        let cloud = msg("chain-latency", "s.cloud");
        assert!(
            cloud.contains(
                "critical path: /s/planner/plan (+150.00ms sampling) = 160.00ms (10.00ms \
                 event-segment + 150.00ms sampling_cost)"
            ),
            "{cloud}"
        );
        assert!(msg("read-wait-unknown", "s.blind").contains("/s/planner2/plan"));
        // #0134: the chain's 10ms fits its 100ms only because the unknown wait
        // was read as 0, so it is a warning that says the total is a lower
        // bound, never a silent fit.
        let blind = index
            .merge_diagnostics
            .iter()
            .find(|d| d.rule_id == "read-wait-unknown")
            .unwrap();
        assert_eq!(blind.severity, Severity::Warning);
        assert!(
            blind.message.contains("its 10.00ms is a lower bound"),
            "{}",
            blind.message
        );
    }

    #[test]
    fn a_routed_chain_is_judged_by_chain_latency() {
        let index = index_of("contract_chain_cycle_elsewhere");
        assert!(
            !index
                .merge_diagnostics
                .iter()
                .any(|d| d.rule_id == "chain-unrouted"),
            "{:?}",
            index.merge_diagnostics
        );
        let b = index
            .stated
            .iter()
            .find(|b| b.key == "event_chains.s.e2e.max_latency")
            .expect("the chain's budget is stated");
        assert!(
            b.checked_by.iter().any(|c| c == "chain-latency"),
            "{:?}",
            b.checked_by
        );
    }
}
