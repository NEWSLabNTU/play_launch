//! `check` — parse a launch file and check manifest contracts. No ROS install
//! required — the checker is a layer-2 crate.
//!
//! # Exit contract
//!
//! This verb signals its verdict through the PROCESS exit status, so it is
//! the one entry point in [`crate::verbs`] that returns a code rather than
//! `()`. It does not call [`std::process::exit`] itself — that decision
//! belongs to whichever CLI invoked it. The contract, unchanged from when
//! this lived in `ros-launch-resolve-cli`:
//!
//! | outcome                                            | [`run`] returns |
//! |----------------------------------------------------|-----------------|
//! | parse / manifest-load / sched-validation failure    | `Err(..)`       |
//! | an action was DROPPED (unsupported), strict         | `Ok(1)`         |
//! | no manifests found at all                           | `Ok(0)`         |
//! | manifests checked, no Error-severity diagnostic     | `Ok(0)`         |
//! | at least one Error-severity diagnostic (post-filter)| `Ok(1)`         |
//! | a contract file was REFUSED (`manifest-parse`)      | `Ok(3)`         |
//! | `--expect`: exactly the expected rules erred        | `Ok(0)`         |
//! | `--expect`: a rule missing, an extra rule, a drop   | `Ok(1)`         |
//!
//! Phase 85 I4: a refusal is its own verdict, [`EXIT_REFUSED`] (3), so a CI
//! script expecting a rule to fail (exit 1) cannot pass on a checker too old
//! to parse the contract. It wins over every other outcome, `--rule` and
//! `--expect` included: a refused file was not checked at all. 2 is not used
//! because clap exits 2 on a usage error.
//!
//! The error count is taken AFTER `--rule` filtering and spans both
//! per-scope and cross-scope diagnostics, so `--rule` narrows the exit code
//! exactly as it narrows the printed output. A caller that maps `Err(..)` to
//! a non-zero status (both CLIs do, via `main`'s `Result`) reproduces the
//! original behaviour byte for byte.

use std::{collections::HashSet, path::PathBuf};

use eyre::Result;
use ros_launch_manifest_check::{
    Diagnostic, Severity, emit::diagnostic::emit_diagnostics_to, run_checks_with_spans,
};
use ros_launch_manifest_types::{OptBound, parse_manifest_str_with_spans};

use crate::ros::manifest_loader;

/// Everything `check` reads. Owned plain values — see [`crate::verbs`].
pub struct CheckInputs {
    /// Package name, or a path to a launch file.
    pub package_or_path: String,
    /// Launch file name, when `package_or_path` is a package name.
    pub launch_file: Option<String>,
    /// `KEY:=VALUE` launch arguments.
    pub launch_arguments: Vec<String>,
    /// Overlay root for user-supplied contracts.
    pub contracts: Vec<PathBuf>,
    /// Disable the provider-sidecar channel.
    pub no_provider_contracts: bool,
    /// Scheduling platform file (v2 `.yaml` or legacy `.toml`).
    pub sched: Option<PathBuf>,
    /// Scheduling target the platform file must declare.
    pub target: String,
    /// Output format: `terminal` (default, with source excerpts) or `json`.
    pub format: String,
    /// Show only diagnostics from these rule ids. Empty = no filter.
    pub rule: Vec<String>,
    /// Print the merged scheduling plan with per-node provenance.
    pub explain: bool,
    /// Export the declared causal graph to this path (`.json` or `.dot`).
    pub export_graph: Option<PathBuf>,
    /// Downgrade dropped (unsupported) launch actions from an error to a
    /// warning. Off by default — see [`report_dropped_actions`] for why
    /// strict is the default.
    pub allow_unsupported_actions: bool,
    /// Phase 91 E5: an undecided worst-case claim (`worst-case-unknown`)
    /// is an error rather than a warning.
    pub strict: bool,
    /// rlm v0.3.24: every finding of these rule ids is an error. Replaces
    /// a contract's `policy:`.
    pub deny: Vec<String>,
    /// Phase 91 E7: any resolution other than `rlm.lock` is an error.
    pub locked: bool,
    /// Phase 91 E7: resolve afresh and rewrite each contract's `rlm.lock`.
    pub update_lock: bool,
    /// Phase 85 D6: a recorded run whose created endpoints are compared with
    /// the contracts' declared ones (`contract-vs-code`).
    pub against: Option<PathBuf>,
    /// Issue #0097: the percent of a subscriber's silence bound a run must
    /// leave at its worst before `--against` warns (`silence-margin`).
    pub silence_margin: f64,
    /// Emit a derived artifact instead of running the checks. Today:
    /// `diagnostics-params` — `diagnostic_updater` parameters restated from
    /// the declared endpoint bounds (phase 71 W5).
    pub emit: Option<String>,
    /// Phase 85 I4: the rule ids this check is EXPECTED to fail with. Empty
    /// = an ordinary check. Otherwise the verdict is 0 only when every
    /// Error-severity diagnostic is one of these rules, each of them fired,
    /// and no contract was refused -- see [`expect_verdict`].
    pub expect: Vec<String>,
    /// Phase 85 I5: ASCII-only output (`->`, `--`, `-`/`|`/`+`). Also on
    /// whenever stderr is not a terminal.
    pub ascii: bool,
    /// Phase 85 I5: wrap every output line longer than this many characters.
    /// `None` = no wrapping.
    pub width: Option<usize>,
    /// Every composable runs in its own process (`--container-mode
    /// isolated`).
    pub composable_processes: crate::ros::composable_processes::ComposableProcesses,
    /// Containers are the launch file's own (`--container-mode stock`), with
    /// rclcpp's executor rather than play_launch's.
    pub stock_containers: bool,
    /// What the target host adds to a response time (issue #0130): a run's
    /// `host_model.json`, a file of measured `terms:`, or both.
    pub host: Vec<PathBuf>,
    /// rlm's Lean checker (`--lean`): its `proofs/` directory or `rta-check`.
    pub lean: Option<PathBuf>,
    /// Where to write the response-time certificates (`--certificates`).
    pub certificates: Option<PathBuf>,
}

/// `check --deny <rule>` (rlm v0.3.24): every finding of a named rule is an
/// error, a mode's re-run of it (`mode:<rule>`) included. Runs before
/// `acknowledged:` is applied, so a denied finding cannot be acknowledged
/// (`deviation-error`), as clippy's `-D` cannot be `allow`ed away by the code.
fn deny(index: &mut manifest_loader::ManifestIndex, rules: &[String]) {
    if rules.is_empty() {
        return;
    }
    // A chain the checker could not route was not judged by `chain-latency`
    // at all, so denying `chain-latency` denies `chain-unrouted` with it:
    // otherwise a chain that lost its route (its contract rows dropped, #114)
    // passes a gate whose whole point is that it holds.
    let denied = |id: &str| {
        let bare = id.rsplit_once(':').map_or(id, |(_, r)| r);
        rules
            .iter()
            .any(|r| r == id || r == bare || (r == "chain-latency" && bare == "chain-unrouted"))
    };
    let raise = |d: &mut Diagnostic| {
        if denied(&d.rule_id) {
            d.severity = Severity::Error;
        }
    };
    index.merge_diagnostics.iter_mut().for_each(raise);
    for m in index.manifests.values_mut() {
        m.diagnostics.iter_mut().for_each(raise);
    }
}

/// Exit status for a contract file the grammar refused (`manifest-parse`),
/// distinct from 1 (the contract has errors). Phase 85 I4.
pub const EXIT_REFUSED: i32 = 3;

impl CheckInputs {
    /// Build the two-step `ContractSources` from these inputs.
    ///
    /// The overlay root is discovered (Phase 41.3 §3.2) when `contracts`
    /// isn't given: `$PLAY_LAUNCH_CONTRACTS`, then
    /// `$XDG_CONFIG_HOME/play_launch/contracts`, then
    /// `/etc/play_launch/contracts` — first existing wins.
    fn contract_sources(&self) -> eyre::Result<manifest_loader::ContractSources> {
        Ok(manifest_loader::ContractSources {
            target: Default::default(),
            overlays: manifest_loader::discover_overlay_roots(&self.contracts)?,
            provider: !self.no_provider_contracts,
            lock: if self.update_lock {
                crate::ros::rlm_lock::LockMode::Update
            } else if self.locked {
                crate::ros::rlm_lock::LockMode::Locked
            } else {
                crate::ros::rlm_lock::LockMode::Prefer
            },
            composable_processes: self.composable_processes.clone(),
            supervision: None,
            realization: None,
        })
    }
}

/// Run the contract checker. Returns the INTENDED process exit code — see the
/// module-level exit contract. Never calls [`std::process::exit`].
pub fn run(inputs: CheckInputs) -> Result<i32> {
    // Phase 85 I5: what reaches a log is ASCII, and as wide as asked.
    crate::util::out::configure(
        inputs.ascii || !std::io::IsTerminal::is_terminal(&std::io::stderr()),
        inputs.width.unwrap_or(0),
    );
    // Every load and cross-scope diagnostic is rendered below; the loader's
    // own WARN line for each would print a parse failure twice.
    manifest_loader::set_diagnostics_rendered(true);

    // Positional quirk: with a direct launch-file PATH, the second
    // positional (`launch_file`) can swallow the first `KEY:=VALUE` arg.
    // Without this, `check` parsed a DIFFERENT node set than `resolve` did
    // for the same command line and reported the result as authoritative.
    // See [`super::reclassify_launch_file_arg`].
    let (launch_file, launch_arguments) =
        super::reclassify_launch_file_arg(inputs.launch_file.as_deref(), &inputs.launch_arguments);

    // Resolve launch file path (same logic as `play_launch launch`)
    let launch_path = super::resolve_launch_file(&inputs.package_or_path, launch_file.as_deref())?;

    crate::say!("Parsing launch file: {}", launch_path.display());

    // Parse launch arguments (KEY:=VALUE)
    let cli_args = super::parse_launch_arguments(&launch_arguments);

    // Parse launch file → record with scope table
    let record = crate::verbs::parse_launch_file(&launch_path, cli_args)
        .map_err(|e| eyre::eyre!("Parser error: {e}"))?;

    // Convert to LaunchDump (reuse existing deserialization path)
    let json = serde_json::to_string(&record)?;
    let dump: crate::ros::launch_dump::LaunchDump = serde_json::from_str(&json)?;

    crate::say!(
        "Parsed: {} scopes, {} nodes, {} containers, {} composable nodes",
        dump.scopes.len(),
        dump.node.len(),
        dump.container.len(),
        dump.load_node.len(),
    );

    // Phase 85 I11: which install prefix each launch file's package came
    // from. Which shell runs `check` can change the verdict: an overlay
    // that shadows a stock package changes the tree it parses.
    if inputs.explain && inputs.format != "json" {
        let note = render_install_prefixes(
            &dump,
            &std::env::var("AMENT_PREFIX_PATH").unwrap_or_default(),
        );
        if !note.is_empty() {
            crate::say_raw!("{note}");
        }
    }

    // Gate 1 — actions this parser dropped. Evaluated BEFORE manifests
    // because it is independent of them: the launch trees this catches
    // typically have no contracts at all, and the no-manifest path below
    // returns `Ok(0)` early, which is precisely how a `<timer>` could delete
    // a subtree and still be reported clean.
    let dropped_is_error = report_dropped_actions(&dump, inputs.allow_unsupported_actions);

    // Phase 89 D1: nodes the launch puts on another DDS network. A warning
    // and never a failure: a per-robot domain is often meant.
    report_dds_env(&dump);

    // Load and check manifests: overlay > provider sidecar. The provider
    // channel is on by default, so `check` works with no manifest flags at
    // all whenever the launch file ships sidecar contracts.
    let mut sources = inputs.contract_sources()?;
    crate::ros::sched_loader::platform_file_parses(
        &dump,
        inputs.sched.as_deref(),
        &sources.overlays,
        sources.provider,
        &inputs.target,
    )?;
    // rlm v0.3.22: the supervision terms are the target's platform file's,
    // and the overrun rows are built while loading, so they are read first.
    sources.supervision = crate::ros::sched_loader::platform_supervision(
        &dump,
        inputs.sched.as_deref(),
        &sources.overlays,
        sources.provider,
        &inputs.target,
    );
    // rlm v0.3.34 (phase 107 C): how the target realizes the contract.
    sources.realization = crate::ros::sched_loader::platform_realization(
        &dump,
        inputs.sched.as_deref(),
        &sources.overlays,
        sources.provider,
        &inputs.target,
    );
    sources.target = crate::ros::sched_loader::platform_target(
        &dump,
        inputs.sched.as_deref(),
        &sources.overlays,
        sources.provider,
        &inputs.target,
    );
    // contract-semantics.md 2.3 rule 6: every verdict is per target, so the
    // output says which target, and whether its platform file supplied facts.
    crate::say!(
        "Judged for target '{}' ({})",
        sources.target.name(),
        if sources.target.measured.is_some() {
            "its platform file's facts"
        } else {
            "no platform file: a finding that needs a target fact is unverified"
        }
    );
    let mut index = manifest_loader::load_manifests(&dump, &sources)?;
    if inputs.strict {
        crate::ros::extensions::strict(&mut index);
    }
    if inputs.update_lock {
        let written = crate::ros::extensions::write_locks(&index).map_err(|e| eyre::eyre!(e))?;
        for path in &written {
            crate::say!("Wrote {}", path.display());
        }
        if written.is_empty() {
            crate::say!("No contract uses an extension or profile; no rlm.lock written");
        }
    }

    // Phase 71 W5: a consequence, printed rather than written. Every ROS user
    // who runs `diagnostic_updater` configures `FrequencyStatus` and
    // `TimeStampStatus` by hand from numbers that ARE the contract's
    // `min_rate_hz` / `max_rate_hz` / `max_age`. Restating them here is the
    // adoption path for a system with no hazard analysis: declare the bounds
    // once, get the monitor's parameters for free.
    if let Some(what) = inputs.emit.as_deref() {
        if what != "diagnostics-params" {
            eyre::bail!("unknown --emit `{what}` (accepted: diagnostics-params)");
        }
        print!("{}", emit_diagnostics_params(&index));
        return Ok(0);
    }

    // Export the declared causal graph (Phase 42.1). This is an export, not
    // a validation step — it runs regardless of rule filters/errors below
    // and doesn't affect the exit code.
    if let Some(export_path) = &inputs.export_graph {
        crate::ros::causal_graph::export_to_file(&index, export_path)?;
        crate::say!("Exported causal graph to {}", export_path.display());
    }

    // Optional: validate the shared scheduling spec (Linux = validate-now).
    // Loaded after manifests so contract-aware mappers (rate_monotonic,
    // deadline_monotonic) can extract timing facts from `index`.
    //
    // Resolve the platform file through the same channels as contracts
    // (Phase 41.3): explicit `--sched <path>` > overlay > provider sidecar.
    // `sources.overlay` is already the discovered root (see
    // `CheckInputs::contract_sources`), so both channels agree on which root
    // is in play.
    let mut independence_cpus: Option<crate::ros::independence::NodeCpus> = None;
    let resolved_platform = crate::ros::sched_loader::resolve_platform_file(
        &dump,
        inputs.sched.as_deref(),
        &sources.overlays,
        sources.provider,
        &inputs.target,
    );
    if let Some(resolved) = &resolved_platform {
        crate::say!(
            "Scheduling platform file [{}]: {}",
            resolved.channel,
            resolved.path.display()
        );
        let derived = crate::ros::sched_loader::check_sched(
            &dump,
            Some(&index),
            &resolved.path,
            &inputs.target,
        )?;
        // The CPU half of `independence` reads a Linux placement. For another
        // target the plan carries none: its realizer (nano-ros) places the
        // threads, so the pairs stay unchecked rather than read as sharing
        // every CPU.
        if matches!(derived.target.as_str(), "posix" | "native") {
            independence_cpus = Some(crate::ros::independence::node_cpus(&derived.plan));
        }
        let containers = crate::ros::sched_loader::Containers::of(&dump, inputs.stock_containers);
        // play_launch #49, #0062: `up --sched-apply strict` with no
        // `--container-mode` runs such composables under `isolated`, which
        // this check, run for the mode given, does not assume.
        let composable_containers = crate::ros::sched_loader::composable_containers(&dump);
        if inputs.composable_processes.none() {
            let threads = crate::ros::sched_loader::composables_with_unapplied_task(
                &derived,
                &composable_containers,
                &inputs.composable_processes,
            );
            if !threads.is_empty() {
                crate::say_raw!(
                    "note: {} composable(s) carry a task only a process of their own applies \
                     ({}); a run with `--sched-apply strict` and no `--container-mode` forks \
                     them (`isolated`), so check with `--container-mode isolated` to check \
                     those processes\n",
                    threads.len(),
                    threads.join(", ")
                );
            }
        }
        // play_launch #49: a container that forks some composables runs the
        // isolated manager, whose executor does not run by rank; its thread
        // composables' callbacks are analysed in any order, as they run.
        let unranked = crate::ros::sched_loader::threads_of_forking_containers(&index);
        if !unranked.is_empty() {
            crate::say_raw!(
                "note: {} composable(s) run as threads of a container that forks others \
                 (container.isolation), whose executor does not run callbacks by rank; \
                 their response times are for callbacks in any order: {}\n",
                unranked.len(),
                unranked.join(", ")
            );
        }
        if inputs.explain {
            crate::ros::sched_loader::print_explain(&derived, resolved, Some(&index));
            let note = crate::ros::sched_loader::render_composable_task_note_for(
                &derived,
                &composable_containers,
                &inputs.composable_processes,
            );
            if !note.is_empty() {
                crate::say_raw!("{note}");
            }
            let costs = ros_launch_manifest_sched::parse_platform_file(&resolved.path)
                .map(|f| crate::ros::sched_loader::Costs::of(&f))
                .unwrap_or_default();
            let premises = crate::ros::premises::render(&crate::ros::premises::premises(
                &derived,
                &costs,
                &crate::ros::premises::reacting_nodes(&index),
                &|node| containers.run_by_rank(node, &index),
            ));
            if !premises.is_empty() {
                crate::say_raw!("{premises}");
            }
        }
        let costs = ros_launch_manifest_sched::parse_platform_file(&resolved.path)
            .map(|f| crate::ros::sched_loader::Costs::of(&f))
            .unwrap_or_default();
        // #235: the platform file's `measured.<target>` states the host
        // terms for the target the plan is made for; `--host` wins term by
        // term, and a term both state differently is shown with both values.
        let platform_host = index
            .measured
            .as_ref()
            .zip(index.measured_target.as_deref())
            .and_then(|(m, t)| Some((t, m.targets.get(t)?)));
        let host = crate::ros::host_terms::Host::read_with(&inputs.host, platform_host)?;
        for d in host.differences() {
            crate::say_raw!("warning[host-term-differs]: {d}\n");
        }
        if inputs.explain {
            let sources = host.render_sources();
            if !sources.is_empty() {
                crate::say_raw!("{sources}");
            }
        }
        // #235: the premises `requires.<target>` states, against the host.
        if let Ok(platform) = ros_launch_manifest_sched::parse_platform_file(&resolved.path)
            && let Some(r) = platform.requires.get(&platform.target)
        {
            let judged = crate::ros::host_premises::judge(&platform.target, r, &host);
            if inputs.explain {
                let table = crate::ros::host_premises::render(&platform.target, &judged);
                if !table.is_empty() {
                    crate::say_raw!("{table}");
                }
            }
            index
                .merge_diagnostics
                .extend(crate::ros::host_premises::diagnostics(&judged));
        }
        let mut responses = crate::ros::sched_rta::responses(
            &index,
            &derived,
            &costs,
            &host,
            &containers,
            &crate::ros::callback_ranks::CallbackRanks::of_model(
                &crate::ros::sched_derive::pre_sched_model(&dump, Some(&index)),
            ),
        );
        // Realization map 5.3: a recorded run's premises back the proved
        // bounds for that run, or lower them.
        if let Some(run) = &inputs.against {
            responses.against_run(run);
        }
        // The certificate of every proved bound, judged by rlm's Lean
        // checker where one is found.
        if let Some(f) = &inputs.certificates {
            std::fs::write(f, responses.certificates())
                .map_err(|e| eyre::eyre!("--certificates {}: {e}", f.display()))?;
        }
        responses.check_with_lean(&crate::ros::sched_rta::find_checker(
            inputs.lean.as_deref(),
        )?);
        if inputs.explain {
            let table = responses.render();
            if !table.is_empty() {
                crate::say_raw!("{table}");
            }
        }
        index.merge_diagnostics.extend(responses.diagnostics());
        if matches!(derived.target.as_str(), "posix" | "native") {
            use crate::ros::{server_below_client, shm_inversion};
            let model = crate::ros::sched_derive::pre_sched_model(&dump, Some(&index));
            let (plan, own) = (&derived.plan, &inputs.composable_processes);
            let found = &mut index.merge_diagnostics;
            found.extend(shm_inversion::check(&model, plan, own));
            found.extend(server_below_client::check(&model, plan, own));
        }
        index
            .merge_diagnostics
            .extend(crate::ros::host_cores::check(&derived, &host));
        index
            .merge_diagnostics
            .extend(crate::ros::host_partition::check(&derived, &host));
        // Phase 93 S5: the platform file's budgets are a timer's work when
        // its contract states none.
        if let Ok(file) = ros_launch_manifest_sched::parse_platform_file(&resolved.path) {
            crate::ros::period_range::with_platform_budgets(
                &mut index,
                &crate::ros::sched_loader::posix_budgets(&file),
            );
        }
    } else if inputs.explain && index.budgets.is_empty() {
        crate::say!(
            "note: --explain prints no scheduling plan without a resolved scheduling platform file \
             (pass --sched <path>, or ship one via the overlay/provider channels)"
        );
    }

    // rlm v0.3.13: the CPU half of `independence`, which needs the plan.
    let cpu_diags = crate::ros::independence::check_cpus(&index, independence_cpus.as_ref());
    index.merge_diagnostics.extend(cpu_diags);
    // rlm v0.3.13: a restart is credited from the launch file's `respawn`
    // and a run's startup times, and only from a run.
    let recovery = crate::ros::recovery::check_recovery(&index, &dump, inputs.against.as_deref());
    index.merge_diagnostics.extend(recovery);
    // rlm v0.3.55: a subscriber's `max_publish_age`, judged on the resolved
    // model, where a remap in another launch file binds its publisher.
    let model = crate::ros::sched_derive::pre_sched_model(&dump, Some(&index));
    crate::ros::publish_age::check_publish_ages(&mut index, &model);
    // #364: a chain whose input a run cannot see, on this container mode.
    let intra = crate::ros::intra_process::check(&index, &model, &inputs.composable_processes);
    index.merge_diagnostics.extend(intra);
    // play_launch #110 (autoware-contract #143): the launch's parameter values
    // against the contracts' `params:` declarations, the check `resolve` and
    // `launch` refuse the model on. A `params:` section is the node's complete
    // declaration (rlm: "Parameters this node declares"), so `check` reports
    // what they would refuse, under the rule `param-declaration`.
    index
        .merge_diagnostics
        .extend(param_declaration_diagnostics(&model));

    // Phase 85 D6: the declared endpoints against a recorded run's.
    if let Some(run) = &inputs.against {
        // Phase 97 P4: each declared link's transport in the run.
        let (link_diags, link_summary) = crate::ros::link_samples::check_against(&index, run);
        if let Some(sum) = link_summary {
            crate::say!("Links in {}: {sum}", run.display());
        }
        index.merge_diagnostics.extend(link_diags);
        // Issue #0097: how close the run came to each silence bound.
        let (silence_diags, silence_lines) =
            crate::ros::silence_margins::check_against(&index, run, inputs.silence_margin);
        if !silence_lines.is_empty() {
            crate::say!("Silence bounds in {}:", run.display());
            for l in &silence_lines {
                crate::say!("  {l}");
            }
        }
        index.merge_diagnostics.extend(silence_diags);
        // #264: the discovery allowance against what the run took.
        let (discovery_diags, discovery_line) =
            crate::ros::discovery_against::check_against(index.discovery_allowance_ms, run);
        if let Some(line) = discovery_line {
            crate::say!("Discovery in {}: {line}", run.display());
        }
        index.merge_diagnostics.extend(discovery_diags);
        let against = crate::ros::contract_vs_code::check_against(&index, run)?;
        crate::say!(
            "Compared with {}: {} endpoint(s) created{}, {} contract-vs-code finding(s)",
            against.endpoints_file.display(),
            against.rows,
            if against.malformed > 0 {
                format!(", {} unparseable line(s)", against.malformed)
            } else {
                String::new()
            },
            against.diagnostics.len()
        );
        index.merge_diagnostics.extend(against.diagnostics);
    }

    // `--deny` grades every finding, so it runs after the last one is added
    // (the platform plan's, recovery's, `--against`'s) and before
    // `acknowledged:`. Run straight after loading, it missed every rule
    // reported from a recorded run (#0097).
    deny(&mut index, &inputs.deny);

    // Phase 100 F3: the findings added since loading name their hazard's
    // requirement too.
    crate::ros::hazard_sentence::tag_requirements(&mut index);

    // Phase 85 D8: what the contracts acknowledge, judged against the
    // verdict about to be printed -- after `--strict` re-grades and
    // `--against` adds, so an entry naming a diagnostic one of them made an
    // error is refused rather than hiding it.
    crate::ros::acknowledge::apply(&mut index);

    // "None found" and "found, but none could be read" are different verdicts.
    // Only the first is a clean exit; conflating them let a contract file that
    // failed to parse report as if the user had shipped no contracts at all.
    //
    // Phase 76 added a third case: no manifest, and a topic graph anyway,
    // derived from the launch file's own remaps. Most rules have nothing to
    // say without a declared requirement, but `causal-dag-global` does -- a
    // cycle is a defect whether or not anyone wrote a budget -- and
    // `graph-from-remaps` reports the graph a later verdict would be computed
    // over. Returning here dropped both, so a tree with no contracts got the
    // same silent exit 0 it got when the graph was empty.
    if index.manifests.is_empty() && index.load_diagnostics.is_empty() {
        crate::say!(
            "No manifests found (overlays={:?}, provider={})",
            sources.overlays,
            sources.provider
        );
        if index.merge_diagnostics.is_empty() {
            return Ok(if dropped_is_error { 1 } else { 0 });
        }
    }

    // Build the rule filter set (empty = no filter, show all)
    let rule_filter: Option<HashSet<&str>> = if inputs.rule.is_empty() {
        None
    } else {
        Some(inputs.rule.iter().map(String::as_str).collect())
    };

    // Render contracts that never loaded, before anything that tallies only
    // the files that did.
    render_load_diagnostics(&index, &inputs.format, rule_filter.as_ref())?;

    // Render per-scope diagnostics
    render_scope_diagnostics(&index, &inputs.format, rule_filter.as_ref())?;

    // Render cross-scope diagnostics (consistency, dangling-entity, latency-bound-overflow)
    render_cross_scope_diagnostics(&index, &inputs.format, rule_filter.as_ref())?;

    // Phase 85 D8: the findings the contracts acknowledge, apart.
    render_acknowledged(&index, &inputs.format, rule_filter.as_ref())?;

    // Phase 100 F3: each hazard as one sentence.
    if inputs.explain && inputs.format != "json" {
        let hazards = crate::ros::hazard_sentence::render_hazards(&index);
        if !hazards.is_empty() {
            crate::say_raw!("{hazards}");
        }
    }
    // Phase 83: the fault-reaction arithmetic the verdicts above were
    // computed from, one row per (hazard, rung).
    if inputs.explain && inputs.format != "json" && !index.budgets.is_empty() {
        crate::say_raw!("{}", render_budgets(&index));
    }
    // Phase 93 S5: each timer's feasible period.
    if inputs.explain && inputs.format != "json" && !index.period_ranges.is_empty() {
        crate::say_raw!("{}", render_periods(&index));
    }
    // Phase 94: every value a contract read from the launch tree, with
    // where it came from.
    if inputs.explain && inputs.format != "json" {
        let values = render_values(&index);
        if !values.is_empty() {
            crate::say_raw!("{values}");
        }
    }

    // Summary
    print_summary(&index, rule_filter.as_ref());

    let refused = index
        .load_diagnostics
        .iter()
        .filter(|d| d.rule_id == "manifest-parse" || d.rule_id == "manifest-args")
        .count();

    if !inputs.expect.is_empty() {
        let (code, line) = expect_verdict(&index, &inputs.expect, refused, dropped_is_error);
        crate::say!("{line}");
        return Ok(code);
    }

    if refused > 0 {
        return Ok(EXIT_REFUSED);
    }

    if has_filtered_errors(&index, rule_filter.as_ref()) || dropped_is_error {
        return Ok(1);
    }

    Ok(0)
}

/// `--expect <rule-id>` (phase 85 I4): the verdict of a NEGATIVE test.
///
/// A CI script that wants a contract to fail one named rule used to compare
/// exit codes only, and a contract the checker could not parse also exits
/// non-zero, so a checker too old for the grammar passed every negative test.
/// Here the expected outcome is stated, and anything else is a failure with a
/// line saying which:
///
/// - a refused contract file: [`EXIT_REFUSED`] -- the rules never ran;
/// - an expected rule that did not fire as an error: 1;
/// - an Error-severity diagnostic from a rule not expected: 1;
/// - a dropped (unsupported) launch action, unless downgraded: 1.
///
/// The rule set is taken BEFORE `--rule` filtering: `--rule` narrows what is
/// printed, `--expect` states the whole verdict.
///
/// Acknowledgements (phase 85 D8) do not move this verdict: only warnings and
/// infos can be acknowledged, and this counts errors. An entry naming an
/// error is itself `error[deviation-error]`, which counts here like any other
/// error, so a negative test cannot be passed by acknowledging its error.
/// The parameter-declaration findings `resolve` refuses on (errors) and
/// embeds (warnings), as diagnostics of the rule `param-declaration`.
fn param_declaration_diagnostics(
    model: &ros_launch_manifest_model::SystemModel,
) -> Vec<Diagnostic> {
    let found = crate::ros::param_check::check_declared_params(model);
    let diag = |severity, message: String| Diagnostic {
        rule_id: crate::model::PARAM_DECLARATION.to_string(),
        severity,
        message,
        path: "params".to_string(),
        span: None,
    };
    found
        .errors
        .into_iter()
        .map(|m| diag(Severity::Error, m))
        .chain(
            found
                .warnings
                .into_iter()
                .map(|m| diag(Severity::Warning, m)),
        )
        .collect()
}

pub fn expect_verdict(
    index: &manifest_loader::ManifestIndex,
    expect: &[String],
    refused: usize,
    dropped_is_error: bool,
) -> (i32, String) {
    use std::collections::BTreeMap;
    let want: std::collections::BTreeSet<&str> = expect.iter().map(String::as_str).collect();
    if refused > 0 {
        return (
            EXIT_REFUSED,
            format!(
                "expect: FAILED -- {refused} contract file(s) were refused \
                 (error[manifest-parse]), so the expected rule(s) [{}] were never checked",
                want.iter().copied().collect::<Vec<_>>().join(", ")
            ),
        );
    }
    let mut fired: BTreeMap<&str, usize> = BTreeMap::new();
    for d in index
        .manifests
        .values()
        .flat_map(|m| m.diagnostics.iter())
        .chain(index.merge_diagnostics.iter())
        .chain(index.load_diagnostics.iter())
        .filter(|d| d.severity == Severity::Error)
    {
        *fired.entry(d.rule_id.as_str()).or_default() += 1;
    }
    let missing: Vec<&str> = want
        .iter()
        .copied()
        .filter(|r| !fired.contains_key(r))
        .collect();
    let extra: Vec<String> = fired
        .iter()
        .filter(|(r, _)| !want.contains(*r))
        .map(|(r, n)| format!("error[{r}] x{n}"))
        .collect();
    let mut why: Vec<String> = Vec::new();
    if !missing.is_empty() {
        why.push(format!(
            "expected {} did not fire",
            missing
                .iter()
                .map(|r| format!("error[{r}]"))
                .collect::<Vec<_>>()
                .join(", ")
        ));
    }
    if !extra.is_empty() {
        why.push(format!("unexpected {}", extra.join(", ")));
    }
    if dropped_is_error {
        why.push("unsupported launch action(s) were dropped".to_string());
    }
    if why.is_empty() {
        (
            0,
            format!(
                "expect: ok -- the errors are exactly [{}]",
                fired
                    .iter()
                    .map(|(r, n)| format!("error[{r}] x{n}"))
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
        )
    } else {
        (1, format!("expect: FAILED -- {}", why.join("; ")))
    }
}

/// `check --explain`'s install prefixes (phase 85 I11): per package a scope
/// was included from, the prefix `ament_index` resolves it to (the first on
/// `prefix_path` whose resource index registers it) and every later prefix
/// that registers it too. A package in two prefixes is shadowed: which copy
/// is parsed depends on the order the shell sourced them, so the island's
/// login shell parsed 163 Autoware scopes where a plain one parsed 169.
/// Empty without `AMENT_PREFIX_PATH` or a packaged scope.
pub(crate) fn render_install_prefixes(
    dump: &crate::ros::launch_dump::LaunchDump,
    prefix_path: &str,
) -> String {
    use std::fmt::Write as _;

    let packages: std::collections::BTreeSet<&str> = dump
        .scopes
        .iter()
        .filter_map(|s| s.origin.as_ref()?.pkg.as_deref())
        .collect();
    let prefixes: Vec<&str> = prefix_path.split(':').filter(|p| !p.is_empty()).collect();
    if packages.is_empty() || prefixes.is_empty() {
        return String::new();
    }

    let rows: Vec<(&str, Vec<&str>)> = packages
        .into_iter()
        .map(|pkg| {
            let found = prefixes
                .iter()
                .copied()
                .filter(|prefix| {
                    std::path::Path::new(prefix)
                        .join("share/ament_index/resource_index/packages")
                        .join(pkg)
                        .exists()
                })
                .collect();
            (pkg, found)
        })
        .collect();
    let pkg_w = rows.iter().map(|(p, _)| p.len()).max().unwrap_or(7).max(7);

    let mut out = String::from("\n-- Install prefixes (--explain) --\n");
    let _ = writeln!(out, "{:pkg_w$}  PREFIX", "PACKAGE");
    let mut shadowed = 0;
    for (pkg, found) in &rows {
        match found.split_first() {
            None => {
                let _ = writeln!(out, "{pkg:pkg_w$}  (not registered on AMENT_PREFIX_PATH)");
            }
            Some((first, rest)) => {
                let _ = writeln!(out, "{pkg:pkg_w$}  {first}");
                for r in rest {
                    let _ = writeln!(out, "{:pkg_w$}    shadows {r}", "");
                }
                if !rest.is_empty() {
                    shadowed += 1;
                }
            }
        }
    }
    if shadowed > 0 {
        let _ = writeln!(
            out,
            "note: {shadowed} package(s) are registered in more than one prefix; the first \
             on AMENT_PREFIX_PATH is parsed, so a shell that sources the prefixes in \
             another order checks another launch tree"
        );
    }
    out
}

/// `check --explain`'s fault-reaction table (phase 83): per hazard, every
/// rung of its ladder with the terms the checker charged -- detection, the
/// windowed rungs waited out on the way, the rung's own route, the settle and
/// how it was reached -- against the interval. A rung the fault removes is
/// listed with the reason it was skipped, so the selection is visible too.
pub fn render_budgets(index: &manifest_loader::ManifestIndex) -> String {
    use crate::ros::budget_book;
    use manifest_loader::LevelRole;
    use ros_launch_manifest_types::BudgetLevel;
    let rows = &index.budgets;
    // Phase 10 B7: a SOURCES column once any contract states a source.
    let with_sources = index
        .manifests
        .values()
        .any(|m| !m.manifest.budget_sources().is_empty());
    let ms = |v: Option<f64>| v.map_or("-".to_string(), |v| format!("{v:.2}"));
    let mut out = String::from("\n-- Fault-reaction budgets (--explain, ms) --\n");
    let head = [
        "HAZARD",
        "DEGRADATION",
        "ROLE",
        "DETECT",
        "DWELLS",
        "ROUTE",
        "SETTLE",
        "TOTAL",
        "FTTI",
        "SLACK",
    ];
    let mut table: Vec<Vec<String>> = vec![head.iter().map(|h| h.to_string()).collect()];
    // rlm v0.3.18: a level's own deadline, once any level states one.
    let with_within = rows.iter().any(|r| r.within_ms.is_some());
    if with_within {
        table[0].insert(9, "WITHIN".to_string());
    }
    if with_sources {
        table[0].push("SOURCES".to_string());
        table[0].push("LEVEL".to_string());
    }
    let mut notes: Vec<String> = Vec::new();
    for r in rows {
        let role = match r.role {
            LevelRole::Level => "level",
            LevelRole::Dwell => "dwell",
            LevelRole::Skipped => "skipped",
            LevelRole::Mrc => "mrc",
            LevelRole::Overrun => "overrun",
        };
        let settle = match (r.role, r.settle_ms) {
            // rlm v0.3.18: a dwelling level's own row may end at a settle.
            (LevelRole::Dwell, Some(v)) => format!("{v:.2} {}", r.settle_how),
            (LevelRole::Dwell, None) => format!("dwell >={}", ms(r.window_ms)),
            (_, Some(v)) => format!("{v:.2} {}", r.settle_how),
            (LevelRole::Skipped, None) => "-".to_string(),
            (_, None) => "unknown".to_string(),
        };
        // A dwelling level is judged against its `within` only (rlm
        // v0.3.18), every other level against the FTTI and its `within`:
        // SLACK is the least over the deadlines the row is judged by.
        let ftti_judged = if r.role == LevelRole::Dwell {
            None
        } else {
            r.ftti_ms
        };
        let slack = match r.total_ms {
            Some(t) => [ftti_judged, r.within_ms]
                .into_iter()
                .flatten()
                .map(|d| d - t)
                .fold(None, |a: Option<f64>, v| Some(a.map_or(v, |a| a.min(v))))
                .map_or("-".to_string(), |v| format!("{v:.2}")),
            None => "-".to_string(),
        };
        let windows = if r.role == LevelRole::Skipped {
            "-".to_string()
        } else {
            format!("{:.2}", r.windows_ms)
        };
        let mut cells = vec![
            r.hazard.clone(),
            r.rung.clone(),
            role.to_string(),
            ms(r.fdti_ms),
            windows,
            ms(r.route_ms),
            settle,
            ms(r.total_ms),
            ms(ftti_judged),
            slack,
        ];
        if with_within {
            cells.insert(9, ms(r.within_ms));
        }
        // Phase 10 B7: where the row's stated terms come from. Phase 93: the
        // row's level is its weakest term's (unsupervised < supervised <
        // bound), and the unsupervised terms are named.
        let unsupervised: Vec<&str> = r
            .terms
            .iter()
            .filter(|t| {
                crate::ros::supervision::level_of(index, t) == Some(BudgetLevel::Unsupervised)
            })
            .map(|t| t.1.as_str())
            .collect();
        let level = r
            .terms
            .iter()
            .filter_map(|t| crate::ros::supervision::level_of(index, t))
            .min();
        if with_sources {
            let mut kinds: Vec<String> = r
                .terms
                .iter()
                .map(|t| {
                    budget_book::source_of(index, t)
                        .map_or("unstated".to_string(), |s| s.kind.to_string())
                })
                .collect();
            kinds.sort();
            kinds.dedup();
            cells.push(if r.role == LevelRole::Skipped || kinds.is_empty() {
                "-".to_string()
            } else {
                kinds.join("+")
            });
            cells.push(match (r.role, level) {
                (LevelRole::Skipped, _) | (_, None) => "-".to_string(),
                (_, Some(l)) => l.to_string(),
            });
        }
        table.push(cells);
        if !unsupervised.is_empty() && r.total_ms.is_some() {
            // In the order charged, each once (a window's route and the
            // rung's own can charge the same path).
            let mut seen = std::collections::BTreeSet::new();
            let keys: Vec<&str> = unsupervised
                .iter()
                .copied()
                .filter(|k| seen.insert(*k))
                .collect();
            notes.push(format!(
                "  {}/{}: TOTAL {} is unsupervised: it contains {}",
                r.hazard,
                r.rung,
                ms(r.total_ms),
                keys.join(", ")
            ));
        }
        if !r.note.is_empty() {
            notes.push(format!("  {}/{}: {}", r.hazard, r.rung, r.note));
        }
        // Phase 85 I1: where a link is part of ROUTE, and where it is not.
        if !r.route_note.is_empty() {
            notes.push(format!("  {}/{}: {}", r.hazard, r.rung, r.route_note));
        }
        // Phase 10 B2: a settle with a written response, in its two parts
        // (phase 90 G6: the first is a profile or a written duration).
        if let (Some(s), Some(resp)) = (r.settle_ms, r.settle_response_ms) {
            notes.push(format!(
                "  {}/{}: settle = {} {:.2}ms + response {resp:.2}ms",
                r.hazard,
                r.rung,
                if r.settle_how == "literal" {
                    "written"
                } else {
                    "profile"
                },
                s - resp
            ));
        }
    }
    let ncols = table[0].len();
    let widths: Vec<usize> = (0..ncols)
        .map(|c| table.iter().map(|row| row[c].len()).max().unwrap_or(0))
        .collect();
    for row in &table {
        let line: Vec<String> = row
            .iter()
            .zip(&widths)
            .enumerate()
            .map(|(c, (cell, w))| {
                if !(3..if with_within { 11 } else { 10 }).contains(&c) {
                    format!("{cell:<w$}")
                } else {
                    format!("{cell:>w$}")
                }
            })
            .collect();
        out.push_str(line.join("  ").trim_end());
        out.push('\n');
    }
    out.push_str(
        "  TOTAL = DETECT + DWELLS + ROUTE + SETTLE; DWELLS is the route and dwell of every \
         degradation level with a `dwell` passed on the way, up to its deadline.\n  A \
         dwell is a least time (`dwell >=`); noticing its deadline is the first hop of the \
         ROUTE below it (`dwell-expiry`), never a second charge.\n  ROUTE includes the guard \
         edge's link (`max_transport` into the detecting subscriber), except after a dwell's \
         deadline.\n  DEGRADATION is the level of the hazard's fallback sequence (a mode, or the \
         event chain of a one-level reaction); role `mrc` is the minimal risk condition, \
         its last level. A `dwell` row is judged against its own WITHIN only; DWELLS \
         below it charges a dwell range's `max`.\n",
    );
    if with_sources {
        out.push_str(
            "  SOURCES are the provenances of the stated budgets in the row (`source:`). LEVEL \
             is the weakest of their levels: `bound` (analysed), `supervised` (`supervise:`: a \
             miss is caught and handled, its OVERRUN row checks the fallback), `unsupervised` (a \
             measured budget nothing supervises: an observed maximum plus a margin, not a \
             bound).\n",
        );
    }
    for n in notes {
        out.push_str(&n);
        out.push('\n');
    }
    out.push_str(&render_binding(index));
    out.push_str(&render_stated(index));
    out.push_str(&render_reaction_totals(index));
    out.push_str(&crate::ros::extensions::render_resolution(index));
    out
}

/// `check --explain`'s values read from the launch tree (phase 94): per
/// contract instance, each value with the reference it was written as and
/// every read behind it, down to where the launch tree set it.
pub(crate) fn render_values(index: &manifest_loader::ManifestIndex) -> String {
    use ros_launch_manifest_types::values::{ReadKind, shown_si};
    let mut scopes: Vec<_> = index.manifests.values().collect();
    scopes.sort_by_key(|m| m.scope_id);
    let mut by_file: std::collections::BTreeMap<&std::path::Path, usize> = Default::default();
    for m in &scopes {
        *by_file.entry(m.contract_path.as_path()).or_default() += 1;
    }
    let mut rows: Vec<(String, String, String, Vec<String>)> = Vec::new();
    let mut out = String::new();
    for m in scopes {
        let mut resolved: Vec<_> = m
            .manifest
            .value_refs
            .iter()
            .filter_map(|r| r.resolved.as_ref().map(|v| (r, v)))
            .collect();
        if resolved.is_empty() {
            continue;
        }
        let file = m
            .contract_path
            .file_name()
            .map(|f| f.to_string_lossy().into_owned())
            .unwrap_or_default();
        // In the file's order: the extension keys' reads are recorded after
        // the core keys' (`extensions::record_ext_reads`).
        let spans = ros_launch_manifest_types::SpanIndex::build(&m.source);
        let line_of = |dotted: &str| {
            let site = crate::ros::contract_values::line_site("", &m.source, &spans, dotted);
            site.rsplit(':')
                .next()
                .and_then(|l| l.parse::<usize>().ok())
                .unwrap_or(usize::MAX)
        };
        resolved.sort_by_key(|(r, _)| line_of(&r.path));
        // A `$(let)` read names its entry: where it is, and what it is
        // written as when that is not the number itself.
        let let_line = |name: &str, value: &str| {
            let site = crate::ros::contract_values::line_site(
                &file,
                &m.source,
                &spans,
                &format!("let.{name}"),
            );
            match m.manifest.lets.iter().find(|l| l.name == name) {
                Some(l)
                    if matches!(l.expr, ros_launch_manifest_types::values::Expr::Num { .. }) =>
                {
                    format!("let {name}: {}, {site}", l.written.trim())
                }
                Some(l) => format!("let {name}: {} = {value}, {site}", l.written.trim()),
                None => format!("let {name} = {value}, {site}"),
            }
        };
        let tag = crate::ros::contract_values::instance_tag(
            by_file.get(m.contract_path.as_path()).copied().unwrap_or(1),
            &m.ns,
        );
        rows.clear();
        for (r, v) in resolved {
            let at = r
                .path
                .strip_suffix(".duration")
                .or_else(|| r.path.strip_suffix(".value"))
                .unwrap_or(&r.path);
            let subject = match at.strip_prefix("nodes.").and_then(|x| x.split_once('.')) {
                Some((key, rest)) => format!(
                    "{} {rest}",
                    manifest_loader::resolve_node_fqn(index, m.scope_id, &m.ns, key)
                ),
                None => at.to_string(),
            };
            let reads = v
                .reads
                .iter()
                .map(|x| match &x.kind {
                    ReadKind::Let { name } => let_line(name, &x.value),
                    ReadKind::Param { node, name } => {
                        format!("{node} {name} = {}, {}", x.value, x.at)
                    }
                    ReadKind::Var { name } => format!("{name} = {}, {}", x.value, x.at),
                })
                .collect();
            rows.push((subject, shown_si(v.si, v.dim), r.written.clone(), reads));
        }
        out.push_str(&format!("{file}{tag}:\n"));
        let w = rows
            .iter()
            .map(|r| r.0.len() + r.1.len() + 3)
            .max()
            .unwrap_or(0);
        for (subject, value, written, reads) in &rows {
            let head = format!("{subject} = {value}");
            out.push_str(&format!("  {head:<w$}  <- {written}\n"));
            // A read through a chain (`<param> f:29 = $(var x)` <- `x = …,
            // command line`) takes one line per step.
            for step in reads.iter().flat_map(|r| r.split(" <- ")) {
                out.push_str(&format!("  {:<w$}  <- {step}\n", ""));
            }
        }
    }
    if out.is_empty() {
        return out;
    }
    format!("\n-- Values read from the launch tree (--explain) --\n{out}")
}

/// `check --explain`'s table of every timer's feasible period (phase 93
/// S5): the current period, the range, and the limits that bind it.
pub fn render_periods(index: &manifest_loader::ManifestIndex) -> String {
    let ms = |v: Option<f64>| v.map_or("-".to_string(), |v| format!("{v:.2}"));
    let mut table: Vec<[String; 4]> = vec![[
        "TIMER".to_string(),
        "PERIOD".to_string(),
        "MIN".to_string(),
        "MAX".to_string(),
    ]];
    let mut notes: Vec<String> = Vec::new();
    for r in &index.period_ranges {
        let timer = format!("{}/{}", r.node, r.path);
        table.push([
            timer.clone(),
            format!("{:.2}", r.period_ms),
            match &r.lower {
                Ok(l) => format!("{:.2}", l.ms),
                Err(_) => "unknown".to_string(),
            },
            r.upper_ms().map_or("none".to_string(), |v| ms(Some(v))),
        ]);
        match &r.lower {
            Ok(l) => notes.push(format!("  {timer}: MIN {:.2} <- {}", l.ms, l.why)),
            Err(why) => notes.push(format!("  {timer}: MIN {why}")),
        }
        for (i, l) in r.upper.iter().enumerate() {
            let tag = if i == 0 { "MAX" } else { "   " };
            notes.push(format!("  {timer}: {tag} {:.2} <- {}", l.ms, l.why));
        }
        if !r.follows.is_empty() {
            notes.push(format!(
                "  {timer}: derived from the period, recomputed with it: {}",
                r.follows.join(", ")
            ));
        }
        if r.upper.is_empty() {
            notes.push(format!(
                "  {timer}: MAX none -- no row charges the period and no check \
                 refuses a longer one"
            ));
        }
    }
    let widths: Vec<usize> = (0..4)
        .map(|c| table.iter().map(|row| row[c].len()).max().unwrap_or(0))
        .collect();
    let mut out = String::from("\n-- Timer periods (--explain, ms) --\n");
    for row in &table {
        let line: Vec<String> = row
            .iter()
            .zip(&widths)
            .enumerate()
            .map(|(c, (cell, w))| {
                if c == 0 {
                    format!("{cell:<w$}")
                } else {
                    format!("{cell:>w$}")
                }
            })
            .collect();
        out.push_str(line.join("  ").trim_end());
        out.push('\n');
    }
    out.push_str(
        "  MAX: the period may grow until a fault-reaction row runs out of slack (its slack over \
         the number of periods it charges) or a check refuses it; MIN: the executor that runs \
         the timer keeps up (sum of work / period <= 1 over its timers).\n",
    );
    for n in notes {
        out.push_str(&n);
        out.push('\n');
    }
    out
}

/// `check --explain`'s table of every stated budget (phase 10 B7, B8): its
/// value, where it comes from, and what checks it.
fn render_stated(index: &manifest_loader::ManifestIndex) -> String {
    use crate::ros::budget_book;
    if index.stated.is_empty() {
        return String::new();
    }
    let files: std::collections::BTreeSet<&str> =
        index.stated.iter().map(|b| b.file.as_str()).collect();
    let mut table: Vec<[String; 5]> = vec![[
        "BUDGET".to_string(),
        "MS".to_string(),
        "SOURCE".to_string(),
        "LEVEL".to_string(),
        "CHECKED BY".to_string(),
    ]];
    for b in &index.stated {
        let key = if files.len() > 1 {
            format!("{}: {}", b.file, b.key)
        } else {
            b.key.clone()
        };
        table.push([
            key,
            format!("{:.2}", b.ms),
            budget_book::source_label(b.source.as_ref()),
            b.level.map_or("-".to_string(), |l| l.to_string()),
            if b.checked_by.is_empty() {
                "nothing".to_string()
            } else {
                b.checked_by.join("; ")
            },
        ]);
    }
    let widths: Vec<usize> = (0..5)
        .map(|c| table.iter().map(|row| row[c].len()).max().unwrap_or(0))
        .collect();
    let mut out = String::from("\n-- Stated budgets (--explain, ms) --\n");
    for row in &table {
        let line: Vec<String> = row
            .iter()
            .zip(&widths)
            .enumerate()
            .map(|(c, (cell, w))| {
                if c == 1 {
                    format!("{cell:>w$}")
                } else {
                    format!("{cell:<w$}")
                }
            })
            .collect();
        out.push_str(line.join("  ").trim_end());
        out.push('\n');
    }
    out.push_str(
        "  CHECKED BY: `fault-reaction sum` -- a hazard's detection, route or settle charges it \
         (the hazards named); a rule that compares it with something; a runtime monitor the \
         model hands to the realizer (for a supervised budget, only when it was lowered to a \
         monitor with its reaction); `nothing` -- no check reads the number.\n  LEVEL: `bound` \
         (analysed), `supervised` (`supervise:`), `unsupervised` (measured, nothing supervises \
         it: `measured-unsupervised`), `-` (a requirement, a derived value, or no source).\n",
    );
    let nothing = index
        .stated
        .iter()
        .filter(|b| b.checked_by.is_empty())
        .count();
    if nothing > 0 {
        out.push_str(&format!(
            "  {nothing} stated budget(s) checked by nothing.\n"
        ));
    }
    out.push_str(&render_derived(index));
    out
}

/// `check --explain`'s derived values (phase 91 E1): each stated budget
/// whose `source:` carries a derivation record, with what derived it, the
/// inputs it read and its steps, as the record states them. The record is
/// printed, never re-run: evaluating the extension is E4's.
fn render_derived(index: &manifest_loader::ManifestIndex) -> String {
    use crate::ros::budget_book;
    let mut out = String::new();
    for b in &index.stated {
        let Some(d) = b.source.as_ref().and_then(|s| s.derived.as_deref()) else {
            continue;
        };
        if out.is_empty() {
            out.push_str("\n-- Derived values (--explain) --\n");
        }
        out.push_str(&format!(
            "{} = {:.2} ms   {}\n",
            b.key,
            b.ms,
            budget_book::derived_label(d)
        ));
        for (name, value) in &d.inputs {
            out.push_str(&format!("    {name} = {value}\n"));
        }
        for step in &d.trace {
            out.push_str(&format!("    {step}\n"));
        }
    }
    out
}

/// The rows of one hazard the binding row is chosen from (rlm v0.3.18,
/// `ros_launch_manifest_derive::levels`): every level it runs whose total is
/// known, skipped levels and supervised-overrun rows left out.
pub fn level_rows(
    index: &manifest_loader::ManifestIndex,
    scope_id: usize,
    hazard: &str,
) -> (Vec<ros_launch_manifest_derive::levels::Row>, Option<f64>) {
    use manifest_loader::LevelRole;
    use ros_launch_manifest_derive::levels::{Role, Row};
    let mut ftti = None;
    let rows = index
        .budgets
        .iter()
        .filter(|r| r.scope_id == scope_id && r.hazard == hazard)
        .filter_map(|r| {
            let role = match r.role {
                LevelRole::Level => Role::Level,
                LevelRole::Dwell => Role::Dwell,
                LevelRole::Mrc => Role::Mrc,
                LevelRole::Skipped | LevelRole::Overrun => return None,
            };
            ftti = ftti.or(r.ftti_ms);
            Some(Row {
                level: r.rung.clone(),
                role,
                total_ms: r.total_ms?,
                within_ms: r.within_ms,
            })
        })
        .collect();
    (rows, ftti)
}

/// `check --explain`'s binding rows (rlm v0.3.18, #6; play_launch #24): per
/// hazard, the judged row that takes the largest share of its deadline,
/// and every level's deadline. Before, `--explain` gave only the minimal
/// risk condition's total (below), which is not the row that binds when a
/// level above it is slower.
pub fn render_binding(index: &manifest_loader::ManifestIndex) -> String {
    use ros_launch_manifest_derive::levels::{Deadline, Role, binding, judgements};
    let mut out = String::new();
    let mut seen = std::collections::BTreeSet::new();
    for b in &index.budgets {
        if !seen.insert((b.scope_id, b.hazard.clone())) {
            continue;
        }
        let (rows, ftti) = level_rows(index, b.scope_id, &b.hazard);
        let Some(j) = binding(&rows, ftti) else {
            continue;
        };
        if out.is_empty() {
            out.push_str(
                "\n-- Binding rows (--explain, ms; the judged row with the largest share of \
                 its deadline) --\n",
            );
        }
        let r = &rows[j.row];
        let role = match r.role {
            Role::Level => "level",
            Role::Dwell => "dwell",
            Role::Mrc => "mrc",
        };
        let which = match j.deadline {
            Deadline::Ftti => "ftti",
            Deadline::Within => "within",
        };
        out.push_str(&format!(
            "{}  '{}' ({role})  {:.2} against {which} {:.2}: {:.0}%, slack {:.2}{}\n",
            b.hazard,
            r.level,
            j.total_ms,
            j.deadline_ms,
            100.0 * j.share(),
            j.slack_ms(),
            if j.fits() { "" } else { "  MISSED" }
        ));
        let each: Vec<String> = judgements(&rows, ftti)
            .iter()
            .map(|k| {
                format!(
                    "'{}' {:.2}/{} {:.2}",
                    rows[k.row].level,
                    k.total_ms,
                    match k.deadline {
                        Deadline::Ftti => "ftti",
                        Deadline::Within => "within",
                    },
                    k.deadline_ms
                )
            })
            .collect();
        out.push_str(&format!("    levels: {}\n", each.join(", ")));
    }
    out
}

/// `check --explain`'s reaction totals (phase 91 E1): per hazard, the
/// floor's DETECT + WINDOWS + ROUTE + SETTLE, the value an extension check
/// reads as `reaction_total`. Read-only: a contract never writes it.
pub fn render_reaction_totals(index: &manifest_loader::ManifestIndex) -> String {
    use manifest_loader::LevelRole;
    let mut out = String::new();
    for r in index.budgets.iter().filter(|r| r.role == LevelRole::Mrc) {
        let Some(total) = r.total_ms else { continue };
        if out.is_empty() {
            out.push_str(
                "\n-- Reaction totals (--explain, ms; `reaction_total` for extension checks) --\n",
            );
        }
        out.push_str(&format!("{}  {total:.2}  (mrc '{}')\n", r.hazard, r.rung));
    }
    out
}

/// Print the actions the parser dropped, and say whether that is fatal.
///
/// # Why strict is the default
///
/// A dropped action takes its whole subtree with it. `<timer period="3">`
/// around four nodes did not mean "those four start three seconds late", it
/// meant those four nodes were absent from the model — and `check` exited 0,
/// so nothing in CI could be pointed at the failure. A checker that cannot
/// fail on "I did not understand a third of this file" is not a gate.
///
/// The escape hatch is `--allow-unsupported-actions`, for a launch tree that
/// knowingly uses an action this parser does not implement and wants the
/// contract verdict anyway. It downgrades to a warning; it never hides the
/// finding.
fn report_dropped_actions(dump: &crate::ros::launch_dump::LaunchDump, allow: bool) -> bool {
    if dump.dropped_actions.is_empty() {
        return false;
    }
    let level = if allow { "warning" } else { "error" };
    for d in &dump.dropped_actions {
        let where_ = match &d.file {
            Some(f) => format!(" in {f}"),
            None => String::new(),
        };
        // `detail` exists because not every drop loses the same thing: the
        // Python frontend keeps a `TimerAction`'s nodes and loses only the
        // delay, and saying "everything nested inside it is missing" there
        // would send the reader looking for nodes that are present.
        let what = d.detail.clone().unwrap_or_else(|| {
            "it and everything nested inside it is MISSING from the model".to_string()
        });
        crate::say!(
            "{level}: unsupported launch action `{}`{where_} — {what}",
            d.action
        );
    }
    if allow {
        crate::say!(
            "note: --allow-unsupported-actions is set, so the {} dropped action(s) above \
             do not fail this check",
            dump.dropped_actions.len()
        );
        false
    } else {
        crate::say!(
            "note: pass --allow-unsupported-actions to downgrade the {} dropped action(s) \
             above to a warning",
            dump.dropped_actions.len()
        );
        true
    }
}

/// Nodes whose launch-declared environment puts them on a different DDS
/// network (or config) from the rest of the launch, against the environment
/// `check` runs in, which is what the other nodes would inherit.
fn report_dds_env(dump: &crate::ros::launch_dump::LaunchDump) {
    let splits = crate::ros::dds_env::dds_env_splits(crate::ros::dds_env::dump_nodes(dump), |k| {
        std::env::var(k).ok()
    });
    for s in &splits {
        crate::say!("warning[dds-env-split]: {}", s.message());
    }
}

/// Apply the rule filter to a slice of diagnostics.
fn filter_diagnostics<'a>(
    diags: &'a [Diagnostic],
    filter: Option<&HashSet<&str>>,
) -> Vec<&'a Diagnostic> {
    diags
        .iter()
        .filter(|d| match filter {
            None => true,
            Some(set) => set.contains(d.rule_id.as_str()),
        })
        .collect()
}

/// Render diagnostics for all scopes in the index.
fn render_scope_diagnostics(
    index: &manifest_loader::ManifestIndex,
    format: &str,
    rule_filter: Option<&HashSet<&str>>,
) -> Result<()> {
    for (scope_id, resolved) in &index.manifests {
        let filename = if let Some(ref pkg) = resolved.pkg {
            format!("{}/{}", pkg, resolved.file)
        } else {
            resolved.file.clone()
        };
        let label = if resolved.ns.is_empty() || resolved.ns == "/" {
            format!(
                "{filename} (scope {scope_id}) [{}: {}]",
                resolved.channel,
                resolved.contract_path.display()
            )
        } else {
            format!(
                "{filename} (scope {scope_id}, ns={}) [{}: {}]",
                resolved.ns,
                resolved.channel,
                resolved.contract_path.display()
            )
        };

        let filtered = filter_diagnostics(&resolved.diagnostics, rule_filter);
        if filtered.is_empty() {
            continue;
        }

        if format == "json" {
            print_diagnostics_json(
                &filtered,
                &label,
                Some((&resolved.channel.to_string(), &resolved.contract_path)),
            )?;
        } else {
            // Re-run checks with spans to get a proper CheckResult for the emitter,
            // then filter rules.
            if let Ok(parsed) = parse_manifest_str_with_spans(&resolved.source) {
                let mut check_result = run_checks_with_spans(&parsed.manifest, parsed.spans);
                // Suppress per-manifest `dangling-entity` and
                // `service-wiring` warnings — the cross-scope merge in
                // `manifest_loader` is authoritative. Per-manifest emission
                // creates O(n) duplicates for legitimate cross-scope
                // endpoints.
                // The E2E rules (rlm v0.3.63) likewise: a subscriber's topic
                // may be protected in the contract that publishes it.
                check_result.diagnostics.retain(|d| {
                    d.rule_id != "dangling-entity"
                        && d.rule_id != "service-wiring"
                        && d.rule_id != "e2e-required-undeclared"
                        && d.rule_id != "e2e-data-id-duplicate"
                });
                // Show what the LOADER decided, not what a fresh re-run
                // derives. The re-run exists only to recover spans the stored
                // diagnostics lack, so anything the loader suppressed —
                // a `chain-latency` sum superseded by a real critical path, say
                // — must not reappear here. Without this the terminal and
                // `--format json` outputs disagree, since the JSON path emits
                // the stored diagnostics directly.
                let kept: std::collections::HashSet<(String, String)> = resolved
                    .diagnostics
                    .iter()
                    .map(|d| (d.rule_id.clone(), d.path.clone()))
                    .collect();
                check_result
                    .diagnostics
                    .retain(|d| kept.contains(&(d.rule_id.clone(), d.path.clone())));
                // And what the loader added that a bare re-run cannot
                // derive: a target's judgement of the links, a realization
                // note. Without these the terminal showed fewer findings
                // than `--format json` and the totals counted.
                let rerun: std::collections::HashSet<(String, String)> = check_result
                    .diagnostics
                    .iter()
                    .map(|d| (d.rule_id.clone(), d.path.clone()))
                    .collect();
                check_result.diagnostics.extend(
                    resolved
                        .diagnostics
                        .iter()
                        .filter(|d| !rerun.contains(&(d.rule_id.clone(), d.path.clone())))
                        .cloned(),
                );
                if let Some(set) = rule_filter {
                    check_result
                        .diagnostics
                        .retain(|d| set.contains(d.rule_id.as_str()));
                }
                // Phase 85 I5: colour only on a terminal without NO_COLOR
                // (codespan's own `Auto` coloured a pipe), and the text
                // through `util::out` for `--ascii` / `--width`.
                let mut buf = if crate::util::out::color_wanted(std::io::IsTerminal::is_terminal(
                    &std::io::stderr(),
                )) {
                    termcolor::Buffer::ansi()
                } else {
                    termcolor::Buffer::no_color()
                };
                emit_diagnostics_to(&mut buf, &check_result, &label, &resolved.source);
                crate::say_raw!("{}", String::from_utf8_lossy(buf.as_slice()));
            } else {
                for diag in &filtered {
                    crate::say!("{diag}");
                }
            }
        }
    }

    Ok(())
}

/// `diagnostic_updater` parameters as a consequence of the declared bounds.
///
/// One `ros__parameters` block per node that declares a rate or age bound on
/// a subscriber. `frequency.min`/`max` are `min_rate_hz`/`max_rate_hz`;
/// `timestamp.max_acceptable` is `max_age` in seconds. `tolerance` and
/// `window_size` are `diagnostic_updater`'s own defaults, named so an author
/// can see them. A subscriber with none of the three emits nothing.
pub fn emit_diagnostics_params(index: &manifest_loader::ManifestIndex) -> String {
    let mut out = String::new();
    out.push_str(
        "# diagnostic_updater parameters, DERIVED from the contract's endpoint bounds by\n\
         # `play_launch check --emit diagnostics-params`. Do not edit: change the contract.\n\
         #   frequency.min / max      <- sub.<ep>.min_rate_hz / max_rate_hz\n\
         #   timestamp.max_acceptable <- sub.<ep>.max_latency (seconds)\n",
    );
    let mut nodes: Vec<(String, String)> = Vec::new();
    let mut manifests: Vec<&manifest_loader::ResolvedManifest> = index.manifests.values().collect();
    manifests.sort_by_key(|m| m.scope_id);
    for m in manifests {
        for (name, decl) in &m.manifest.nodes {
            let fqn = manifest_loader::resolve_node_fqn(index, m.scope_id, &m.ns, name);
            let mut body = String::new();
            for (ep, props) in &decl.subscribers {
                if props.min_rate_hz.is_none()
                    && props.max_rate_hz.is_none()
                    && props.max_latency.is_none()
                {
                    continue;
                }
                body.push_str(&format!("      {ep}:\n"));
                if props.min_rate_hz.is_some() || props.max_rate_hz.is_some() {
                    body.push_str("        frequency:\n");
                    if let Some(v) = props.min_rate_hz.hz() {
                        body.push_str(&format!("          min: {v}\n"));
                    }
                    if let Some(v) = props.max_rate_hz.hz() {
                        body.push_str(&format!("          max: {v}\n"));
                    }
                    body.push_str("          tolerance: 0.1\n          window_size: 10\n");
                }
                // diagnostic_updater's TimeStampStatus judges a sample's age
                // (now - header.stamp), which the subscriber's `max_latency`
                // bounds (rlm v0.3.48; `max_age` before).
                if let Some(age) = props.max_latency.duration() {
                    body.push_str(&format!(
                        "        timestamp:\n          min_acceptable: 0.0\n          max_acceptable: {}\n",
                        age.as_millis_f64() / 1000.0
                    ));
                }
            }
            if !body.is_empty() {
                nodes.push((fqn, body));
            }
        }
    }
    nodes.sort();
    for (fqn, body) in nodes {
        out.push_str(&format!(
            "{fqn}:\n  ros__parameters:\n    diagnostic_updater:\n{body}"
        ));
    }
    if out.lines().count() <= 4 {
        out.push_str("# (no subscriber declares min_rate, max_rate or max_age)\n");
    }
    out
}

/// Render contracts that never loaded. Printed BEFORE every other section:
/// a file that failed to parse is missing from every tally that follows, so
/// reading those first would mean reading a clean report about a subset.
fn render_load_diagnostics(
    index: &manifest_loader::ManifestIndex,
    format: &str,
    rule_filter: Option<&HashSet<&str>>,
) -> Result<()> {
    let filtered = filter_diagnostics(&index.load_diagnostics, rule_filter);
    if filtered.is_empty() {
        return Ok(());
    }

    if format == "json" {
        print_diagnostics_json(&filtered, "<load>", None)?;
    } else {
        crate::say!("\n── Contracts that failed to load ──");
        for diag in &filtered {
            crate::say!("  error[{}]: {}", diag.rule_id, diag.message);
        }
    }

    Ok(())
}

/// Render cross-scope diagnostics (consistency, dangling-entity, latency-bound-overflow).
fn render_cross_scope_diagnostics(
    index: &manifest_loader::ManifestIndex,
    format: &str,
    rule_filter: Option<&HashSet<&str>>,
) -> Result<()> {
    let filtered = filter_diagnostics(&index.merge_diagnostics, rule_filter);
    if filtered.is_empty() {
        return Ok(());
    }

    if format == "json" {
        print_diagnostics_json(&filtered, "<cross-scope>", None)?;
    } else {
        crate::say!("\n── Cross-scope diagnostics ──");
        for diag in &filtered {
            let label = match diag.severity {
                Severity::Error => "error",
                Severity::Warning => "warning",
                Severity::Info => "info",
            };
            crate::say!("  {label}[{}]: {}", diag.rule_id, diag.message);
            // The path is what an `acknowledged:` entry names (phase 85
            // D8); a per-scope diagnostic prints it in its source frame.
            if !diag.path.is_empty() {
                crate::say!("    at {}", diag.path);
            }
        }
    }

    Ok(())
}

/// Render the warnings and infos a `deviations:` entry matched (phase 85
/// D8; `acknowledged:` before phase 107 N3): `deviation[<rule>]`, where the
/// finding is, which entry deviates it, and why. In JSON, one
/// `"file": "<deviations>"` group whose elements carry `"deviated": true`,
/// the `reason`, the deviating contract and entry,
/// and the group the diagnostic would otherwise have been printed in
/// (`scope`).
fn render_acknowledged(
    index: &manifest_loader::ManifestIndex,
    format: &str,
    rule_filter: Option<&HashSet<&str>>,
) -> Result<()> {
    let shown: Vec<&crate::ros::acknowledge::Acknowledged> = index
        .acknowledged
        .iter()
        .filter(|a| rule_filter.is_none_or(|set| set.contains(a.diagnostic.rule_id.as_str())))
        .collect();
    if shown.is_empty() {
        return Ok(());
    }
    let file_of = |p: &std::path::Path| {
        p.file_name()
            .map(|f| f.to_string_lossy().into_owned())
            .unwrap_or_default()
    };
    if format == "json" {
        let items: Vec<serde_json::Value> = shown
            .iter()
            .map(|a| {
                let d = &a.diagnostic;
                serde_json::json!({
                    "file": "<deviations>",
                    "rule": d.rule_id,
                    "severity": d.severity.to_string(),
                    "message": d.message,
                    "path": d.path,
                    "span": d.span.as_ref().map(|s| {
                        serde_json::json!({"start": s.start, "end": s.end})
                    }),
                    "deviated": true,
                    "reason": a.reason,
                    "deviated_by": {
                        "contract_path": a.contract_path.display().to_string(),
                        "entry": a.entry,
                    },
                    "scope": match a.scope_id {
                        Some(id) => serde_json::json!(id),
                        None => serde_json::json!("<cross-scope>"),
                    },
                })
            })
            .collect();
        println!("{}", serde_json::to_string_pretty(&items)?);
    } else {
        crate::say!("\n── Deviations ──");
        for a in shown {
            let d = &a.diagnostic;
            crate::say!("  deviation[{}]: {}", d.rule_id, d.message);
            crate::say!(
                "    at {} -- deviations[{}] in {}",
                d.path,
                a.entry,
                file_of(&a.contract_path)
            );
            crate::say!("    reason: {}", a.reason);
        }
    }
    Ok(())
}

/// Print summary line, accounting for the rule filter.
fn print_summary(index: &manifest_loader::ManifestIndex, rule_filter: Option<&HashSet<&str>>) {
    let (per_scope_errors, per_scope_warnings) = count_severities(
        index.manifests.values().flat_map(|m| m.diagnostics.iter()),
        rule_filter,
    );
    let (cross_errors, cross_warnings) =
        count_severities(index.merge_diagnostics.iter(), rule_filter);
    // Files that never became a manifest. Counted separately because they are
    // absent from `index.manifests`, so the clean/with-errors split below
    // cannot see them at all.
    let (load_errors, load_warnings) = count_severities(index.load_diagnostics.iter(), rule_filter);

    let total_errors = per_scope_errors + cross_errors + load_errors;
    let total_warnings = per_scope_warnings + cross_warnings + load_warnings;
    // Phase 85 D8: acknowledged findings are not warnings any more; they are
    // counted apart, and the count is printed only when there is one.
    let acknowledged = index
        .acknowledged
        .iter()
        .filter(|a| rule_filter.is_none_or(|set| set.contains(a.diagnostic.rule_id.as_str())))
        .count();
    let ack_note = if acknowledged > 0 {
        format!(", {acknowledged} deviated")
    } else {
        String::new()
    };
    let (clean_count, error_count) = tally_manifests(
        index.manifests.values().map(|m| m.diagnostics.as_slice()),
        cross_errors,
        rule_filter,
    );

    let filter_note = match rule_filter {
        Some(set) => format!(
            " [filter: {}]",
            set.iter().copied().collect::<Vec<_>>().join(",")
        ),
        None => String::new(),
    };
    if !index.load_diagnostics.is_empty() {
        crate::say!(
            "{} contract file(s) FAILED TO LOAD and were not checked at all",
            index.load_diagnostics.len()
        );
    }
    crate::say!(
        "\n{} manifest(s) checked: {} clean, {} with errors ({} errors, {} warnings{}){}",
        index.manifests.len(),
        clean_count,
        error_count,
        total_errors,
        total_warnings,
        ack_note,
        filter_note,
    );

    let mut overlay_count = 0usize;
    let mut provider_count = 0usize;
    for resolved in index.manifests.values() {
        match resolved.channel {
            manifest_loader::ContractChannel::Overlay => overlay_count += 1,
            manifest_loader::ContractChannel::Provider => provider_count += 1,
        }
    }
    crate::say!(
        "{} contract(s): {} overlay, {} provider",
        index.manifests.len(),
        overlay_count,
        provider_count,
    );
}

/// Split the checked manifests into (clean, with errors).
///
/// A manifest is clean only if it carries no Error-severity diagnostic of
/// its own AND the set it was checked in carries no cross-scope error. A
/// cross-scope diagnostic (consistency, dangling entity, budget overflow) is
/// a finding about how the scopes combine, and `Diagnostic` names no scope,
/// so it cannot be pinned to one manifest: it implicates every manifest of
/// the merge. Before this, a single manifest with a cross-scope error was
/// reported as "1 clean, 0 with errors (1 errors ...)" while `check` exited
/// 1. `cross_errors` is the post-filter count, as the exit code uses.
fn tally_manifests<'a>(
    per_manifest: impl Iterator<Item = &'a [Diagnostic]>,
    cross_errors: usize,
    rule_filter: Option<&HashSet<&str>>,
) -> (usize, usize) {
    let mut clean = 0usize;
    let mut with_errors = 0usize;
    for diags in per_manifest {
        let own_error = filter_diagnostics(diags, rule_filter)
            .iter()
            .any(|d| d.severity == Severity::Error);
        if own_error || cross_errors > 0 {
            with_errors += 1;
        } else {
            clean += 1;
        }
    }
    (clean, with_errors)
}

fn count_severities<'a>(
    diags: impl Iterator<Item = &'a Diagnostic>,
    rule_filter: Option<&HashSet<&str>>,
) -> (usize, usize) {
    let mut errors = 0usize;
    let mut warnings = 0usize;
    for d in diags {
        if let Some(set) = rule_filter
            && !set.contains(d.rule_id.as_str())
        {
            continue;
        }
        match d.severity {
            Severity::Error => errors += 1,
            Severity::Warning => warnings += 1,
            Severity::Info => {}
        }
    }
    (errors, warnings)
}

fn has_filtered_errors(
    index: &manifest_loader::ManifestIndex,
    rule_filter: Option<&HashSet<&str>>,
) -> bool {
    let combined = index
        .manifests
        .values()
        .flat_map(|m| m.diagnostics.iter())
        .chain(index.merge_diagnostics.iter())
        .chain(index.load_diagnostics.iter());
    count_severities(combined, rule_filter).0 > 0
}

fn print_diagnostics_json(
    diagnostics: &[&Diagnostic],
    label: &str,
    channel_and_path: Option<(&str, &std::path::Path)>,
) -> Result<()> {
    let diags: Vec<serde_json::Value> = diagnostics
        .iter()
        .map(|d| {
            let mut obj = serde_json::json!({
                "file": label,
                "rule": d.rule_id,
                "severity": d.severity.to_string(),
                "message": d.message,
                "path": d.path,
                "span": d.span.as_ref().map(|s| {
                    serde_json::json!({"start": s.start, "end": s.end})
                }),
                // Phase 85 D8: a deviated finding is printed in the
                // `<deviations>` group instead, with `true`.
                "deviated": false,
            });
            if let Some((channel, contract_path)) = channel_and_path
                && let Some(map) = obj.as_object_mut()
            {
                map.insert("channel".to_string(), serde_json::json!(channel));
                map.insert(
                    "contract_path".to_string(),
                    serde_json::json!(contract_path.display().to_string()),
                );
            }
            obj
        })
        .collect();
    println!("{}", serde_json::to_string_pretty(&diags)?);
    Ok(())
}

#[cfg(test)]
mod summary_tally_tests {
    use std::collections::HashSet;

    use super::{Diagnostic, Severity, tally_manifests};

    fn diag(rule: &str, severity: Severity) -> Diagnostic {
        Diagnostic {
            rule_id: rule.to_string(),
            severity,
            message: String::new(),
            path: String::new(),
            span: None,
        }
    }

    /// The W20 regression: one manifest, no error of its own, one
    /// cross-scope error. It was counted clean.
    #[test]
    fn a_cross_scope_error_makes_the_manifest_not_clean() {
        let own: Vec<Diagnostic> = vec![diag("E001", Severity::Warning)];
        let tally = tally_manifests([own.as_slice()].into_iter(), 1, None);
        assert_eq!(tally, (0, 1));
    }

    #[test]
    fn a_cross_scope_error_implicates_every_manifest_of_the_merge() {
        let a: Vec<Diagnostic> = Vec::new();
        let b: Vec<Diagnostic> = vec![diag("E001", Severity::Error)];
        let tally = tally_manifests([a.as_slice(), b.as_slice()].into_iter(), 2, None);
        assert_eq!(tally, (0, 2));
    }

    #[test]
    fn without_cross_scope_errors_only_own_errors_count() {
        let a: Vec<Diagnostic> = vec![diag("W001", Severity::Warning)];
        let b: Vec<Diagnostic> = vec![diag("E001", Severity::Error)];
        let tally = tally_manifests([a.as_slice(), b.as_slice()].into_iter(), 0, None);
        assert_eq!(tally, (1, 1));
    }

    /// `--rule` narrows the tally as it narrows the exit code: an own error
    /// the filter excludes does not count.
    #[test]
    fn the_rule_filter_applies_to_own_errors() {
        let a: Vec<Diagnostic> = vec![diag("E001", Severity::Error)];
        let filter: HashSet<&str> = ["E999"].into_iter().collect();
        let tally = tally_manifests([a.as_slice()].into_iter(), 0, Some(&filter));
        assert_eq!(tally, (1, 0));
    }
}

#[cfg(test)]
mod dropped_action_tests {
    use super::report_dropped_actions;
    use crate::ros::launch_dump::{DroppedAction, LaunchDump};

    fn dump_with(actions: Vec<DroppedAction>) -> LaunchDump {
        let mut d = LaunchDump::empty();
        d.dropped_actions = actions;
        d
    }

    fn dropped(action: &str) -> DroppedAction {
        DroppedAction {
            action: action.to_string(),
            file: Some("/tmp/x.launch.xml".to_string()),
            detail: None,
        }
    }

    /// The default. `check` exits 0 on a clean parse, as it always has.
    #[test]
    fn nothing_dropped_is_not_an_error() {
        assert!(!report_dropped_actions(&dump_with(Vec::new()), false));
        assert!(!report_dropped_actions(&dump_with(Vec::new()), true));
    }

    /// The bug this exists for: `check` exited 0 on a launch file whose
    /// nodes the parser had thrown away, so no CI gate could catch it.
    #[test]
    fn a_dropped_action_is_an_error_by_default() {
        assert!(report_dropped_actions(
            &dump_with(vec![dropped("timer")]),
            false
        ));
    }

    /// The escape hatch downgrades, and only downgrades — the finding is
    /// still printed either way.
    #[test]
    fn allow_unsupported_actions_downgrades_to_a_warning() {
        assert!(!report_dropped_actions(
            &dump_with(vec![dropped("timer")]),
            true
        ));
    }

    /// A drop with no known file is still a drop.
    #[test]
    fn a_drop_without_a_file_still_fails() {
        let d = DroppedAction {
            action: "log".to_string(),
            file: None,
            detail: None,
        };
        assert!(report_dropped_actions(&dump_with(vec![d]), false));
    }
}

#[cfg(test)]
mod install_prefix_tests {
    use std::collections::HashMap;

    use super::render_install_prefixes;
    use crate::ros::launch_dump::{LaunchDump, ScopeEntry, ScopeOrigin};

    fn register(prefix: &std::path::Path, package: &str) {
        let marker = prefix.join("share/ament_index/resource_index/packages");
        std::fs::create_dir_all(&marker).unwrap();
        std::fs::write(marker.join(package), "").unwrap();
    }

    fn dump_of(packages: &[Option<&str>]) -> LaunchDump {
        let mut d = LaunchDump::empty();
        d.scopes = packages
            .iter()
            .enumerate()
            .map(|(id, pkg)| ScopeEntry {
                config_span: Default::default(),
                entry_context: None,
                id,
                origin: Some(ScopeOrigin {
                    pkg: pkg.map(String::from),
                    file: "x.launch.xml".into(),
                    path: None,
                }),
                ns: "/".into(),
                args: HashMap::new(),
                parent: None,
                include_line: None,
                arg_lines: Default::default(),
            })
            .collect();
        d
    }

    #[test]
    fn a_shadowed_package_names_both_prefixes_in_search_order() {
        let overlay = tempfile::tempdir().unwrap();
        let underlay = tempfile::tempdir().unwrap();
        register(overlay.path(), "tier4_system_launch");
        register(underlay.path(), "tier4_system_launch");
        register(underlay.path(), "autoware_launch");
        let path = format!("{}:{}", overlay.path().display(), underlay.path().display());
        let out = render_install_prefixes(
            &dump_of(&[
                Some("autoware_launch"),
                Some("tier4_system_launch"),
                Some("tier4_system_launch"),
                Some("missing_pkg"),
                None,
            ]),
            &path,
        );

        let o = overlay.path().display().to_string();
        let u = underlay.path().display().to_string();
        assert!(
            out.contains(&format!("autoware_launch      {u}\n")),
            "{out}"
        );
        assert!(
            out.contains(&format!("tier4_system_launch  {o}\n")),
            "{out}"
        );
        assert!(out.contains(&format!("    shadows {u}\n")), "{out}");
        assert!(
            out.contains("missing_pkg          (not registered on AMENT_PREFIX_PATH)"),
            "{out}"
        );
        assert!(
            out.contains("note: 1 package(s) are registered in more than one prefix"),
            "{out}"
        );
    }

    #[test]
    fn a_package_in_one_prefix_has_no_note() {
        let only = tempfile::tempdir().unwrap();
        register(only.path(), "pkg");
        let out =
            render_install_prefixes(&dump_of(&[Some("pkg")]), &only.path().display().to_string());
        assert!(out.contains("-- Install prefixes (--explain) --"), "{out}");
        assert!(!out.contains("shadows") && !out.contains("note:"), "{out}");
    }

    #[test]
    fn nothing_without_a_prefix_path_or_a_packaged_scope() {
        assert_eq!(render_install_prefixes(&dump_of(&[Some("pkg")]), ""), "");
        assert_eq!(
            render_install_prefixes(&dump_of(&[None]), "/opt/ros/humble"),
            ""
        );
    }
}
