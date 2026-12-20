//! `deviations:` (phase 85 D8; `acknowledged:` before phase 107 N3): a finding the author has read and keeps.
//!
//! A contract's root `deviations:` list names findings by rule id and the
//! dotted path the diagnostic reports (`{ rule, at, reason }`, rlm v0.2.3).
//! [`apply`] matches the list against the diagnostics `check` is about to
//! print:
//!
//! - a WARNING or INFO that matches an entry leaves the diagnostic lists and
//!   moves to [`ManifestIndex::acknowledged`], carrying the reason. It is
//!   printed as `deviation[<rule>]` and counted apart, so it no longer counts as a
//!   warning;
//! - an ERROR that matches stays where it is, and the entry is reported as
//!   `error[deviation-error]`: an error cannot be acknowledged;
//! - an entry that matches nothing is `warning[deviation-stale]`, so an
//!   acknowledgement cannot outlive its finding -- unless its `at` lies
//!   under an item an `if:`/`unless:` drops in every scope of its contract
//!   (rlm v0.3.53): the finding cannot occur there, so the entry is not
//!   judged in this launch configuration.
//!
//! **Which contract's entries a diagnostic is matched against.** A per-scope
//! diagnostic (`ResolvedManifest::diagnostics`, from rlm's own rules) belongs
//! to one contract file, and only that file's entries match it. A cross-scope
//! diagnostic (`ManifestIndex::merge_diagnostics`) names no scope -- `Diagnostic`
//! has no field for one, and the loader's rules compute over the merged
//! graph -- so it is matched against every contract's entries, the first
//! (lowest scope id) that matches winning. Where it names a node by its
//! launch FQN, an entry may name it by the contract's own key, as a
//! per-scope finding does (`nodes.<key>.paths.<p>.sync`; autoware-contract
//! #84): the key resolves to that FQN in the entry's scope. The two `reaction-unguarded`
//! warnings that motivated this are cross-scope; their paths are the
//! contract's own (`hazards.<h>.reaction`), so two contracts that both name a
//! hazard `h` would match each other's entry. That is the price of a
//! diagnostic with no provenance, and it errs toward acknowledging, never
//! toward hiding an error.
//!
//! Matching is exact on both the rule id and the path: a path is the key the
//! rule names, never a prefix of it.
//!
//! Called by `check`, AFTER every step that adds or re-grades diagnostics
//! (`--strict`, `--against`), so an entry is judged against the verdict
//! that is printed; and by `model::build_checked_model` right after it
//! loads its own index, so `resolve` and `launch` embed an acknowledged
//! finding as acknowledged (`model_builder::acknowledged_line`). It is not
//! idempotent: a second call would find the acknowledged diagnostics gone
//! and report every entry stale, so each index is matched exactly once.

use std::{
    collections::{BTreeMap, BTreeSet},
    path::PathBuf,
};

use ros_launch_manifest_check::{Diagnostic, Severity};
use ros_launch_manifest_types::{
    AckDecl,
    rule_names::{self, Stage},
};

use super::manifest_loader::ManifestIndex;

/// A diagnostic an `acknowledged:` entry matched.
#[derive(Debug, Clone)]
pub struct Acknowledged {
    /// The diagnostic as the rule emitted it (severity Warning or Info).
    pub diagnostic: Diagnostic,
    /// The entry's `reason`.
    pub reason: String,
    /// The contract file whose entry matched.
    pub contract_path: PathBuf,
    /// The entry's index in that file's `acknowledged:` list.
    pub entry: usize,
    /// The scope whose own diagnostics it was; `None` for a cross-scope
    /// diagnostic.
    pub scope_id: Option<usize>,
    /// Its index in that list before matching took it out, so an artifact
    /// can put it back where the rule emitted it.
    pub position: usize,
}

/// One entry, located: the first scope bound to its contract, the file, its
/// index.
struct Entry<'a> {
    scope_id: usize,
    contract_path: PathBuf,
    index: usize,
    decl: &'a AckDecl,
}

impl Entry<'_> {
    fn key(&self) -> (PathBuf, usize) {
        (self.contract_path.clone(), self.index)
    }
    /// A renamed rule's old id (phase 98) matches the rule under its new
    /// one for the one release it is still accepted, and [`apply`] warns
    /// the entry as the old spelling; once refused it matches nothing and
    /// [`apply`] reports it as `deviation-renamed`; once retired it matches
    /// nothing and is `deviation-stale`.
    fn matches(&self, d: &Diagnostic) -> bool {
        d.rule_id == *rule_names::accepted(&self.decl.rule)
            && d.path == rule_names::accepted_path(&self.decl.at)
    }

    /// [`Self::matches`] for a cross-scope diagnostic, which names a node by
    /// its launch FQN (`nodes./perception/…/occlusion_predictor.paths.p.sync`,
    /// `sync-feasibility`, `sync-budget`) where the contract names it by
    /// its own key (`nodes.occlusion_predictor.paths.p.sync`, the form a
    /// per-scope rule reports). The local form matches every instance whose
    /// key resolves to that FQN in a scope the contract is bound to
    /// (autoware-contract #84): one entry for a launch file included per
    /// camera, as for a per-scope finding.
    fn matches_cross_scope(&self, d: &Diagnostic, keys: &NodeKeys) -> bool {
        // Each scope's own entry, its `at` substituted for that scope (a key
        // may hold `$(var …)`, rlm v0.3.59/v0.3.61), its key resolved there.
        if self.matches(d) {
            return true;
        }
        if d.rule_id != *rule_names::accepted(&self.decl.rule) {
            return false;
        }
        let at = rule_names::accepted_path(&self.decl.at);
        let Some(rest) = at.strip_prefix("nodes.") else {
            return false;
        };
        if rest.starts_with('/') {
            return false;
        }
        let (key, tail) = rest.split_once('.').unwrap_or((rest, ""));
        keys.get(&(self.scope_id, key.to_string()))
            .is_some_and(|fqn| {
                let full = if tail.is_empty() {
                    format!("nodes.{fqn}")
                } else {
                    format!("nodes.{fqn}.{tail}")
                };
                d.path == full
            })
    }
}

/// `(scope, node key)` -> the FQN that key resolves to in that scope.
type NodeKeys = BTreeMap<(usize, String), String>;

fn node_keys(index: &ManifestIndex) -> NodeKeys {
    let mut out = NodeKeys::new();
    for (id, m) in &index.manifests {
        for key in m.manifest.nodes.keys() {
            let fqn = super::manifest_loader::resolve_node_fqn(index, *id, &m.ns, key);
            out.insert((*id, key.clone()), fqn);
        }
    }
    out
}

/// Whether the entry's `at` lies under an item an `if:`/`unless:` drops in
/// every scope its contract is bound to (rlm v0.3.53, `Manifest::undeclared`).
/// The finding cannot occur where the item is not declared, so the entry is
/// not judged in this launch configuration: it is not `deviation-stale`
/// (`event_chains.lidar_to_control_cmd` under `if: $(var launch_sensing)`,
/// checked in a configuration that launches no sensing).
fn undeclared_everywhere(index: &ManifestIndex, e: &Entry) -> bool {
    let at = rule_names::accepted_path(&e.decl.at);
    let mut bound = index
        .manifests
        .values()
        .filter(|m| m.contract_path == e.contract_path)
        .peekable();
    bound.peek().is_some() && bound.all(|m| m.manifest.undeclared_at(&at))
}

/// Match every contract's `acknowledged:` entries against the index's
/// diagnostics. See the module documentation.
pub fn apply(index: &mut ManifestIndex) {
    let mut scope_ids: Vec<usize> = index.manifests.keys().copied().collect();
    scope_ids.sort_unstable();

    // Owned copies of every entry, so the diagnostic lists can be edited
    // while the entries are read.
    let decls: BTreeMap<usize, Vec<AckDecl>> = scope_ids
        .iter()
        .map(|id| (*id, index.manifests[id].manifest.acknowledged.clone()))
        .filter(|(_, v)| !v.is_empty())
        .collect();
    if decls.is_empty() {
        return;
    }
    let mut seen: BTreeSet<PathBuf> = BTreeSet::new();
    let mut all: Vec<Entry> = Vec::new();
    let mut per_scope: BTreeMap<usize, Vec<Entry>> = BTreeMap::new();
    for (id, list) in &decls {
        let contract_path = index.manifests[id].contract_path.clone();
        for (i, decl) in list.iter().enumerate() {
            per_scope.entry(*id).or_default().push(Entry {
                scope_id: *id,
                contract_path: contract_path.clone(),
                index: i,
                decl,
            });
        }
        // A contract bound to several scopes (one launch file included
        // twice) is one list: matched per scope, reported once.
        if seen.insert(contract_path.clone()) {
            for (i, decl) in list.iter().enumerate() {
                all.push(Entry {
                    scope_id: *id,
                    contract_path: contract_path.clone(),
                    index: i,
                    decl,
                });
            }
        }
    }

    let mut used: BTreeSet<(PathBuf, usize)> = BTreeSet::new();
    let mut on_error: BTreeSet<(PathBuf, usize)> = BTreeSet::new();
    let mut acked: Vec<Acknowledged> = Vec::new();

    let keys = node_keys(index);
    let mut sort = |diags: Vec<Diagnostic>,
                    entries: &[&Entry],
                    scope_id: Option<usize>,
                    acked: &mut Vec<Acknowledged>|
     -> Vec<Diagnostic> {
        let mut kept = Vec::with_capacity(diags.len());
        for (position, d) in diags.into_iter().enumerate() {
            // A cross-scope diagnostic (no scope) may name a node by its FQN
            // where the entry names it by the contract's key (#84).
            let found = match scope_id {
                Some(_) => entries.iter().find(|e| e.matches(&d)),
                None => entries.iter().find(|e| e.matches_cross_scope(&d, &keys)),
            };
            let Some(e) = found else {
                kept.push(d);
                continue;
            };
            used.insert(e.key());
            if d.severity == Severity::Error {
                on_error.insert(e.key());
                kept.push(d);
                continue;
            }
            acked.push(Acknowledged {
                reason: e.decl.reason.clone(),
                contract_path: e.contract_path.clone(),
                entry: e.index,
                scope_id,
                position,
                diagnostic: d,
            });
        }
        kept
    };

    for (id, entries) in &per_scope {
        let m = index.manifests.get_mut(id).expect("scope listed above");
        let diags = std::mem::take(&mut m.diagnostics);
        let entries: Vec<&Entry> = entries.iter().collect();
        m.diagnostics = sort(diags, &entries, Some(*id), &mut acked);
    }
    // A cross-scope diagnostic is matched against every scope's entries,
    // lowest scope first, each as its scope substituted it (#84): a
    // contract bound to several scopes names a node by a key that resolves
    // differently in each.
    let every: Vec<&Entry> = per_scope.values().flatten().collect();
    let diags = std::mem::take(&mut index.merge_diagnostics);
    index.merge_diagnostics = sort(diags, &every, None, &mut acked);

    let mut out: Vec<Diagnostic> = Vec::new();
    for e in &all {
        let key = e.key();
        let site = super::value_rules::site(index, e.scope_id, "deviations");
        let (rule, at) = (&e.decl.rule, &e.decl.at);
        // Phase 98: an old rule id or a path through a renamed key. While
        // the rename is accepted the entry matches and is warned; once it
        // is refused the entry is an error naming the new spelling; once
        // it is retired (rlm `Stage::Retired`) there is no message, and the
        // entry is `deviation-stale` like any other that matches nothing.
        let now_rule = rule_names::noticed(rule);
        let now_at = rule_names::noticed_path(at);
        let refused = rule_names::renamed(rule).is_some_and(|r| r.stage == Stage::Refused)
            || rule_names::accepted_path(at) != now_at;
        let mut olds: Vec<String> = Vec::new();
        if now_rule != *rule {
            olds.push(format!("`rule: {rule}` (now `{now_rule}`)"));
        }
        if now_at != *at {
            olds.push(format!("`at: {at}` (now `{now_at}`)"));
        }
        if !olds.is_empty() {
            let (rule_id, severity, tail) = if refused {
                (
                    "deviation-renamed",
                    Severity::Error,
                    "The old spelling is refused and the entry matches nothing",
                )
            } else {
                (
                    "deprecated-spelling",
                    Severity::Warning,
                    "The entry still matches it this release",
                )
            };
            out.push(Diagnostic {
                rule_id: rule_id.to_string(),
                severity,
                message: format!(
                    "{site}: deviations[{}] names {}, renamed (the vocabulary takes the \
                     standards' words). {tail}. Fix: write `rule: {now_rule}` / \
                     `at: {now_at}`; `play_launch migrate <contract> --write` rewrites it",
                    e.index,
                    olds.join(" and ")
                ),
                path: format!("deviations[{}]", e.index),
                span: None,
            });
            if refused {
                // Reported here; a `deviation-stale` beside it would say the same.
                continue;
            }
        }
        if on_error.contains(&key) {
            out.push(Diagnostic {
                rule_id: "deviation-error".to_string(),
                severity: Severity::Error,
                message: format!(
                    "{site}: deviations[{}] names `{rule}` at `{at}`, which is an ERROR -- \
                     an error cannot be acknowledged, only fixed. The error is reported as it \
                     stands; delete the entry",
                    e.index
                ),
                path: format!("deviations[{}]", e.index),
                span: None,
            });
        } else if !used.contains(&key) && !undeclared_everywhere(index, e) {
            out.push(Diagnostic {
                rule_id: "deviation-stale".to_string(),
                severity: Severity::Warning,
                message: format!(
                    "{site}: deviations[{}] (`{rule}` at `{at}`) matches no diagnostic -- the \
                     finding it acknowledged is gone, or the rule id or path is misspelled \
                     (`check --format json` prints each diagnostic's `rule` and `path`). Delete \
                     or correct the entry",
                    e.index
                ),
                path: format!("deviations[{}]", e.index),
                span: None,
            });
        }
    }

    let acked_warnings = acked
        .iter()
        .filter(|a| a.diagnostic.severity == Severity::Warning)
        .count();
    index.total_warnings = index.total_warnings.saturating_sub(acked_warnings);
    for d in &out {
        match d.severity {
            Severity::Error => index.total_errors += 1,
            Severity::Warning => index.total_warnings += 1,
            Severity::Info => {}
        }
    }
    index.merge_diagnostics.extend(out);
    index.acknowledged.extend(acked);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ros::manifest_loader::{ContractChannel, ResolvedManifest};
    use ros_launch_manifest_types::Manifest;

    fn diag(rule: &str, severity: Severity, path: &str) -> Diagnostic {
        Diagnostic {
            rule_id: rule.to_string(),
            severity,
            message: format!("{rule} finding"),
            path: path.to_string(),
            span: None,
        }
    }

    fn ack(rule: &str, at: &str) -> AckDecl {
        AckDecl {
            rule: rule.into(),
            at: at.into(),
            reason: format!("keep {rule}"),
        }
    }

    fn scope(
        id: usize,
        file: &str,
        acks: Vec<AckDecl>,
        diags: Vec<Diagnostic>,
    ) -> ResolvedManifest {
        ResolvedManifest {
            scope_id: id,
            pkg: None,
            file: format!("{file}.launch.xml"),
            ns: "/".into(),
            channel: ContractChannel::Provider,
            contract_path: PathBuf::from(format!("/c/{file}.contract.yaml")),
            manifest: Manifest {
                version: 1,
                acknowledged: acks,
                ..Default::default()
            },
            source: String::new(),
            diagnostics: diags,
        }
    }

    fn rules(diags: &[Diagnostic]) -> Vec<(&str, &str)> {
        diags
            .iter()
            .map(|d| (d.rule_id.as_str(), d.path.as_str()))
            .collect()
    }

    /// rlm v0.3.53: an entry naming an item an `if:` drops in every scope of
    /// its contract is not judged there; one naming a declared item that
    /// matches nothing is still stale, and so is one whose item another
    /// scope of the same contract declares.
    #[test]
    fn an_entry_under_an_undeclared_item_is_not_stale() {
        let bound = |id: usize, undeclared: &[&str]| {
            let mut s = scope(
                id,
                "a",
                vec![
                    ack("chain-latency", "event_chains.c"),
                    ack("chain-latency", "event_chains.d"),
                ],
                Vec::new(),
            );
            s.manifest.undeclared = undeclared.iter().map(|u| u.to_string()).collect();
            s
        };
        let mut index = ManifestIndex::default();
        index.manifests.insert(0, bound(0, &["event_chains.c"]));
        apply(&mut index);
        assert_eq!(
            rules(&index.merge_diagnostics),
            vec![("deviation-stale", "deviations[1]")]
        );
        // The same contract bound twice, the chain declared in one scope:
        // judged there, and stale.
        let mut index = ManifestIndex::default();
        index.manifests.insert(0, bound(0, &["event_chains.c"]));
        index.manifests.insert(1, bound(1, &[]));
        apply(&mut index);
        assert_eq!(
            rules(&index.merge_diagnostics),
            vec![
                ("deviation-stale", "deviations[0]"),
                ("deviation-stale", "deviations[1]")
            ]
        );
    }

    #[test]
    fn a_matching_warning_is_moved_and_counted_apart() {
        let mut index = ManifestIndex::default();
        index.manifests.insert(
            0,
            scope(
                0,
                "a",
                vec![ack("wiring", "nodes.n.paths.p")],
                vec![
                    diag("wiring", Severity::Warning, "nodes.n.paths.p"),
                    diag("wiring", Severity::Warning, "nodes.n.paths.q"),
                ],
            ),
        );
        index.total_warnings = 2;
        apply(&mut index);
        assert_eq!(
            rules(&index.manifests[&0].diagnostics),
            vec![("wiring", "nodes.n.paths.q")]
        );
        assert_eq!(index.acknowledged.len(), 1);
        let a = &index.acknowledged[0];
        assert_eq!(a.diagnostic.path, "nodes.n.paths.p");
        assert_eq!(a.reason, "keep wiring");
        assert_eq!(a.scope_id, Some(0));
        assert_eq!(a.entry, 0);
        assert!(index.merge_diagnostics.is_empty(), "no stale, no error");
        assert_eq!(index.total_warnings, 1);
    }

    /// Phase 98 N5 at R+2 (rlm v0.3.9; the M3 ids and `guards` since rlm
    /// v0.3.15, play_launch phase 104 S1): a retired old id, or a path
    /// through a retired key, gets no rename message any more; it matches
    /// nothing and reads as `deviation-stale`, like any other id that matches
    /// nothing.
    #[test]
    fn a_retired_old_rule_id_or_path_reads_as_ack_stale() {
        use ros_launch_manifest_types::rule_names::RENAMED_RULES;
        let mut cases: Vec<(String, String, String, String)> = RENAMED_RULES
            .iter()
            .filter(|r| r.stage == Stage::Retired)
            .map(|r| (r.old.into(), r.new.into(), "p".into(), "p".into()))
            .collect();
        assert_eq!(
            cases.len(),
            17,
            "the S1-S5 ids, the M3 ids, S3's two and rlm v0.3.48's `max-age-param`"
        );
        cases.push((
            "reaction-unguarded".into(),
            "reaction-unguarded".into(),
            "modes.m.window".into(),
            "modes.m.dwell".into(),
        ));
        cases.push((
            "reaction-unguarded".into(),
            "reaction-unguarded".into(),
            "hazards.h.guards[0]".into(),
            "hazards.h.monitors[0]".into(),
        ));
        for (old, new, at, new_at) in cases {
            let mut index = ManifestIndex::default();
            index.manifests.insert(
                0,
                scope(
                    0,
                    "a",
                    vec![ack(&old, &at)],
                    vec![diag(&new, Severity::Warning, &new_at)],
                ),
            );
            index.total_warnings = 1;
            apply(&mut index);
            assert_eq!(index.acknowledged.len(), 0, "{old} {at}");
            assert_eq!(
                rules(&index.merge_diagnostics),
                vec![("deviation-stale", "deviations[0]")],
                "{old} {at}"
            );
            assert_eq!(index.total_errors, 0);
        }
    }

    /// Phase 107 at R+1 (rlm v0.3.36): an entry naming a refused old id is
    /// `deviation-renamed`, an error naming the new id, and matches nothing:
    /// the finding it meant to cover stays a warning.
    #[test]
    fn a_refused_old_rule_id_is_deviation_renamed() {
        use ros_launch_manifest_types::rule_names::RENAMED_RULES;
        let refused: Vec<_> = RENAMED_RULES
            .iter()
            .filter(|r| r.stage == Stage::Refused)
            .collect();
        assert!(!refused.is_empty(), "phase 107's renames are refused");
        for r in refused {
            let mut index = ManifestIndex::default();
            index.manifests.insert(
                0,
                scope(
                    0,
                    "a",
                    vec![ack(r.old, "p")],
                    vec![diag(r.new, Severity::Warning, "p")],
                ),
            );
            index.total_warnings = 1;
            apply(&mut index);
            assert_eq!(index.acknowledged.len(), 0, "{}", r.old);
            let d: Vec<_> = index
                .merge_diagnostics
                .iter()
                .filter(|d| d.rule_id == "deviation-renamed")
                .collect();
            assert_eq!(d.len(), 1, "{}: {:?}", r.old, index.merge_diagnostics);
            assert_eq!(d[0].severity, Severity::Error);
            assert!(d[0].message.contains(r.new), "{}", d[0].message);
        }
    }

    #[test]
    fn an_info_can_be_acknowledged_too() {
        let mut index = ManifestIndex::default();
        index.manifests.insert(
            0,
            scope(
                0,
                "a",
                vec![ack("derivable-rate", "topics./t.rate")],
                vec![],
            ),
        );
        index.merge_diagnostics = vec![diag("derivable-rate", Severity::Info, "topics./t.rate")];
        apply(&mut index);
        assert!(index.merge_diagnostics.is_empty());
        assert_eq!(index.acknowledged.len(), 1);
        assert_eq!(index.acknowledged[0].scope_id, None);
    }

    #[test]
    fn an_entry_matching_an_error_is_itself_an_error_and_the_error_stays() {
        let mut index = ManifestIndex::default();
        index.manifests.insert(
            0,
            scope(
                0,
                "a",
                vec![ack("rate-hierarchy", "nodes.n.sub.s")],
                vec![diag("rate-hierarchy", Severity::Error, "nodes.n.sub.s")],
            ),
        );
        index.total_errors = 1;
        apply(&mut index);
        assert_eq!(
            rules(&index.manifests[&0].diagnostics),
            vec![("rate-hierarchy", "nodes.n.sub.s")]
        );
        assert!(index.acknowledged.is_empty());
        assert_eq!(
            rules(&index.merge_diagnostics),
            vec![("deviation-error", "deviations[0]")]
        );
        assert_eq!(index.merge_diagnostics[0].severity, Severity::Error);
        assert!(
            index.merge_diagnostics[0]
                .message
                .contains("an error cannot be acknowledged"),
            "{}",
            index.merge_diagnostics[0].message
        );
        assert_eq!(index.total_errors, 2);
    }

    #[test]
    fn an_entry_matching_nothing_is_stale() {
        let mut index = ManifestIndex::default();
        index.manifests.insert(
            0,
            scope(
                0,
                "a",
                vec![
                    ack("wiring", "nodes.n.paths.p"),
                    // Right rule, wrong path: matching is exact, not a prefix.
                    ack("wiring", "nodes.n"),
                ],
                vec![diag("wiring", Severity::Warning, "nodes.n.paths.p")],
            ),
        );
        apply(&mut index);
        assert_eq!(
            rules(&index.merge_diagnostics),
            vec![("deviation-stale", "deviations[1]")]
        );
        assert_eq!(index.merge_diagnostics[0].severity, Severity::Warning);
        assert!(
            index.merge_diagnostics[0]
                .message
                .contains("deviations[1] (`wiring` at `nodes.n`) matches no diagnostic"),
            "{}",
            index.merge_diagnostics[0].message
        );
    }

    #[test]
    fn a_per_scope_diagnostic_matches_only_its_own_contract() {
        let mut index = ManifestIndex::default();
        index.manifests.insert(
            0,
            scope(0, "a", vec![ack("wiring", "nodes.n.paths.p")], vec![]),
        );
        index.manifests.insert(
            1,
            scope(
                1,
                "b",
                vec![],
                vec![diag("wiring", Severity::Warning, "nodes.n.paths.p")],
            ),
        );
        apply(&mut index);
        assert_eq!(
            index.manifests[&1].diagnostics.len(),
            1,
            "b's own finding stands"
        );
        assert!(index.acknowledged.is_empty());
        assert_eq!(
            rules(&index.merge_diagnostics),
            vec![("deviation-stale", "deviations[0]")]
        );
    }

    #[test]
    fn a_cross_scope_diagnostic_matches_any_contract() {
        let mut index = ManifestIndex::default();
        index.manifests.insert(0, scope(0, "a", vec![], vec![]));
        index.manifests.insert(
            1,
            scope(
                1,
                "b",
                vec![ack("reaction-unguarded", "hazards.h.reaction")],
                vec![],
            ),
        );
        index.merge_diagnostics = vec![diag(
            "reaction-unguarded",
            Severity::Warning,
            "hazards.h.reaction",
        )];
        apply(&mut index);
        assert!(index.merge_diagnostics.is_empty());
        assert_eq!(index.acknowledged.len(), 1);
        assert_eq!(
            index.acknowledged[0].contract_path,
            PathBuf::from("/c/b.contract.yaml")
        );
    }

    #[test]
    fn one_contract_in_two_scopes_reports_a_stale_entry_once() {
        let mut index = ManifestIndex::default();
        for id in [0, 1] {
            let mut m = scope(id, "a", vec![ack("wiring", "nodes.gone")], vec![]);
            m.contract_path = PathBuf::from("/c/a.contract.yaml");
            index.manifests.insert(id, m);
        }
        apply(&mut index);
        assert_eq!(
            rules(&index.merge_diagnostics),
            vec![("deviation-stale", "deviations[0]")]
        );
    }

    #[test]
    fn without_entries_nothing_changes() {
        let mut index = ManifestIndex::default();
        index.manifests.insert(
            0,
            scope(0, "a", vec![], vec![diag("wiring", Severity::Warning, "x")]),
        );
        index.merge_diagnostics = vec![diag("endpoint-unwired", Severity::Warning, "y")];
        apply(&mut index);
        assert_eq!(index.manifests[&0].diagnostics.len(), 1);
        assert_eq!(index.merge_diagnostics.len(), 1);
        assert!(index.acknowledged.is_empty());
    }
}
