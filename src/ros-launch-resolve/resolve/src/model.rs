//! Building a checked [`SystemModel`] from a launch tree.
//!
//! The pipeline entry point, in the LIBRARY rather than the CLI: a consumer
//! that links this crate (nano-ros's helper, for one) needs to build a model
//! without re-implementing argument parsing. Reading files, printing progress
//! and choosing an output path stay in the binary.

use eyre::{Context, Result};
use ros_launch_manifest_check::Severity;
use std::{
    collections::{BTreeMap, BTreeSet},
    path::{Path, PathBuf},
};

use crate::ros::{launch_dump::LaunchDump, manifest_loader, model_builder, sched_loader};

/// Shared inputs for building a checked SystemModel from an in-memory
/// [`LaunchDump`] — used by both `resolve` (file-based, above) and
/// `launch`'s in-memory internal round-trip (`commands::launch`, Phase
/// 47.B4: no `record.json` is written on either path).
pub struct ModelBuildInputs<'a> {
    pub dump: &'a LaunchDump,
    pub launch_path: Option<&'a Path>,
    /// nano-ros issue 0320 — the bringup package root that `meta.inputs[].path`
    /// are recorded relative to. When `Some`, it is the base directly; when
    /// `None`, the base falls back to the launch file's grandparent
    /// (`<bringup>/launch/x.launch.xml`). Passing it explicitly makes model
    /// portability structural instead of inferred from the launch-path layout,
    /// which broke for a relative or non-standard launch path.
    pub bringup_root: Option<&'a Path>,
    pub arg_binding: BTreeMap<String, String>,
    pub contracts: &'a [PathBuf],
    pub no_provider_contracts: bool,
    pub sched: Option<&'a Path>,
    pub system: Option<&'a Path>,
    pub target: &'a str,
    pub explain: bool,
    /// Every composable runs in its own process (`--container-mode
    /// isolated`); see `ContractSources::composable_processes`.
    pub composable_processes: crate::ros::composable_processes::ComposableProcesses,
    /// `--sched-apply`: under `strict` a plan that cannot be made as asked is
    /// an error, not a warning.
    pub sched_apply: crate::config::SchedApplyMode,
    /// play_launch #104: the rules whose contract errors the caller accepts
    /// (`--accept-errors`). An error of a rule named here does not refuse the
    /// model; it is embedded in `meta.diagnostics` as an accepted error and
    /// returned by [`build_checked_model_accepting`]. Any other error still
    /// refuses. Empty, the default, accepts nothing.
    pub accept_errors: &'a [String],
}

/// A contract error the model was emitted under, by `--accept-errors`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AcceptedError {
    /// The rule that raised it (`fault-reaction-time`).
    pub rule: String,
    /// The error as the checker renders it, with the contract file when it
    /// came from one.
    pub text: String,
}

/// The prefix of an accepted error's line in `meta.diagnostics`, so a model
/// written to disk says which errors it was emitted under.
pub const ACCEPTED_ERROR_PREFIX: &str = "accepted contract error: ";

/// The rule a launch parameter value that disagrees with a contract's
/// `params:` is reported under, by `check` and by `--accept-errors`.
pub const PARAM_DECLARATION: &str = "param-declaration";

/// Build a checked [`ros_launch_manifest_model::SystemModel`] from an
/// in-memory launch dump: resolve contracts, gate on checker errors, derive
/// the scheduling plan, and (optionally) apply an integrator system config.
/// No disk I/O beyond reading the inputs the caller already resolved
/// (`sched`/`system` paths) — the model itself is returned in memory; it's
/// the caller's job to write it out (or not, on the `launch` in-memory
/// path).
pub fn build_checked_model(
    inputs: ModelBuildInputs<'_>,
) -> Result<ros_launch_manifest_model::SystemModel> {
    build_checked_model_accepting(inputs).map(|(model, _)| model)
}

/// [`build_checked_model`], also returning the contract errors the model was
/// emitted under (`inputs.accept_errors`, play_launch #104).
pub fn build_checked_model_accepting(
    inputs: ModelBuildInputs<'_>,
) -> Result<(ros_launch_manifest_model::SystemModel, Vec<AcceptedError>)> {
    let ModelBuildInputs {
        dump,
        launch_path,
        bringup_root,
        arg_binding,
        contracts,
        no_provider_contracts,
        sched,
        system,
        target,
        explain,
        composable_processes,
        sched_apply,
        accept_errors,
    } = inputs;

    let overlays = manifest_loader::discover_overlay_roots(contracts)?;
    crate::ros::sched_loader::platform_file_parses(
        dump,
        sched,
        &overlays,
        !no_provider_contracts,
        target,
    )?;
    let supervision = crate::ros::sched_loader::platform_supervision(
        dump,
        sched,
        &overlays,
        !no_provider_contracts,
        target,
    );
    let realization = crate::ros::sched_loader::platform_realization(
        dump,
        sched,
        &overlays,
        !no_provider_contracts,
        target,
    );
    let target_facts = crate::ros::sched_loader::platform_target(
        dump,
        sched,
        &overlays,
        !no_provider_contracts,
        target,
    );
    let sources = crate::ros::manifest_loader::ContractSources {
        overlays,
        provider: !no_provider_contracts,
        lock: Default::default(),
        composable_processes: composable_processes.clone(),
        supervision,
        realization,
        target: target_facts,
    };
    let mut index = manifest_loader::load_manifests(dump, &sources)?;
    // Phase 85 D8 on the model path: what a contract acknowledges is
    // embedded as acknowledged, not as a warning, and an entry naming an
    // error (`deviation-error`) refuses the model like any error. Matching runs
    // once per index: this index is the model's own, never `check`'s.
    crate::ros::acknowledge::apply(&mut index);

    // Gate: Error severity anywhere refuses emission (validity by
    // construction — RFC-0050).
    // `load_manifests` has already folded per-manifest, cross-scope AND
    // load-failure errors into `total_errors`. Adding the cross-scope ones a
    // second time here (as this did) inflated the number the refusal message
    // reports — never the verdict, since the gate is `> 0`, but a user reading
    // "4 contract error(s)" for two findings has no way to tell.
    //
    // play_launch #104: an error whose rule the caller named in
    // `accept_errors` does not refuse. The default refuses every error; only
    // an explicit, per-rule opt-in lets a contract that states a requirement
    // the system fails be run and monitored.
    let total_errors = index.total_errors;
    let mut accepted: Vec<AcceptedError> = Vec::new();
    if total_errors > 0 {
        let mut refused = 0usize;
        let mut note = |d: &ros_launch_manifest_check::Diagnostic, file: Option<&str>| {
            let text = match file {
                Some(f) => format!("[{f}]: {d}"),
                None => d.to_string(),
            };
            if accept_errors.contains(&d.rule_id) {
                accepted.push(AcceptedError {
                    rule: d.rule_id.clone(),
                    text,
                });
            } else {
                refused += 1;
                // The lines the refusal always printed, unchanged: tests and
                // users match them.
                match file {
                    Some(f) => eprintln!("error [{f}]: {d}"),
                    None => eprintln!("error: {d}"),
                }
            }
        };
        for m in index.manifests.values() {
            for d in &m.diagnostics {
                if matches!(d.severity, Severity::Error) {
                    note(d, Some(&m.file));
                }
            }
        }
        for d in index
            .merge_diagnostics
            .iter()
            .chain(index.load_diagnostics.iter())
        {
            if matches!(d.severity, Severity::Error) {
                note(d, None);
            }
        }
        // `total_errors` also counts errors that carry no diagnostic of
        // their own (a load failure folded into the count), which no rule
        // name can accept.
        let unlisted = total_errors.saturating_sub(refused + accepted.len());
        if refused + unlisted > 0 {
            eyre::bail!(
                // Names the VERB, not a binary: this library backs both CLIs,
                // and only one of them (`play_launch`) is a binary users have.
                "refusing to emit a SystemModel: {} contract error(s) \
                 (run `check` on the same launch file for source excerpts{})",
                refused + unlisted,
                if accepted.is_empty() {
                    String::new()
                } else {
                    format!("; {} more accepted by --accept-errors", accepted.len())
                }
            );
        }
    }

    // Provenance inputs: the root launch file, every file-scope launch
    // file, and every resolved contract file (the platform file, below).
    let canon = |p: PathBuf| std::fs::canonicalize(&p).unwrap_or(p);
    let mut input_paths: BTreeSet<PathBuf> = BTreeSet::new();
    if let Some(lp) = launch_path {
        input_paths.insert(canon(lp.to_path_buf()));
    }
    for s in &dump.scopes {
        if let Some(p) = s.path() {
            input_paths.insert(canon(PathBuf::from(p)));
        }
    }
    for m in index.manifests.values() {
        input_paths.insert(canon(m.contract_path.clone()));
    }
    // nano-ros issue 2598 -- a `<param from="...">` file is an input too. Its
    // values are copied into the model, so a model that does not record the
    // file reads as current after the file changes, and a consumer that
    // re-resolves only stale models keeps the old values until its build
    // directory is deleted. Only a path the parser recorded can be hashed; a
    // record from the Python dumper carries none.
    let param_files = dump
        .node
        .iter()
        .flat_map(|n| &n.param_sources)
        .chain(dump.container.iter().flat_map(|c| &c.param_sources));
    for source in param_files {
        if let crate::ros::launch_dump::ParamSource::File { path: Some(p), .. } = source {
            input_paths.insert(canon(PathBuf::from(p)));
        }
    }

    // Scheduling: same channel resolution as `check` (--sched > overlay >
    // provider sidecar). Optional — a model without an execution layer is
    // still a valid structure+contracts artifact.
    let resolved_platform = sched_loader::resolve_platform_file(
        dump,
        sched,
        &sources.overlays,
        sources.provider,
        target,
    );
    let derived = match &resolved_platform {
        Some(resolved) => {
            eprintln!(
                "Scheduling platform file [{}]: {}",
                resolved.channel,
                resolved.path.display()
            );
            input_paths.insert(
                std::fs::canonicalize(&resolved.path).unwrap_or_else(|_| resolved.path.clone()),
            );
            let derived = sched_loader::derive_sched_plan(
                dump,
                Some(&index),
                &resolved.path,
                target,
                sched_apply,
            )?;
            // Single authoritative surfacing point for `resolve` (45.1a) —
            // `derive_sched_plan` only collects now (no internal
            // `tracing::warn!`), so the caller must log its own returned
            // warnings exactly once. `check`/`run`/`replay` do the same at
            // their own single call sites (`check_sched`, `SchedPlan::build`).
            for w in &derived.warnings {
                tracing::warn!("{w}");
            }
            for n in &derived.notes {
                tracing::info!("{n}");
            }
            Some(derived)
        }
        None => None,
    };
    let sched_inputs = derived
        .as_ref()
        .map(|d| model_builder::SchedInputs { derived: d });

    // Issue 0293 — `meta.inputs` paths are recorded relative to the bringup
    // package so a COMMITTED model is portable. The consumer resolves them
    // against its own bringup dir; an absolute path from the resolving machine
    // silently failed `.exists()` everywhere else.
    //
    // nano-ros issue 0320 — prefer an explicit `bringup_root`; the launch
    // file's grandparent (`<bringup>/launch/x.launch.xml`) is only a fallback.
    // The grandparent inference returned absolute paths whenever the launch
    // path was relative or not at `<bringup>/launch/<f>`; an explicit root makes
    // relativity structural.
    let input_base = bringup_root.or_else(|| {
        launch_path
            .and_then(|p| p.parent())
            .and_then(|p| p.parent())
    });
    let mut model = model_builder::build_system_model(
        dump,
        &index,
        sched_inputs.as_ref(),
        arg_binding,
        &input_paths,
        input_base,
    );

    // nano-ros phase 446 W2 -- a node whose contract declares its parameters
    // is held to them: an undeclared name addressed to the node by name, or
    // a mistyped value from anywhere, refuses the model instead of reaching a
    // node that would ignore the one in silence and throw on the other only
    // at declare time. An undeclared name that arrived through a wildcard
    // param-file key is only a warning: rclcpp ignores it, and shared files
    // are loaded into many nodes that each read a subset.
    let params = crate::ros::param_check::check_declared_params(&model);
    // play_launch #104 follow-up: these refusals go through the same gate as
    // a contract error, as the rule `check` names them (`param-declaration`,
    // #110): `--accept-errors param-declaration` runs the tree under them,
    // loudly, and nothing else does. `ros2 launch` runs such a tree; the node
    // never reads the value.
    if !params.errors.is_empty() && accept_errors.iter().any(|r| r == PARAM_DECLARATION) {
        accepted.extend(params.errors.iter().map(|e| AcceptedError {
            rule: PARAM_DECLARATION.to_string(),
            text: format!("[{PARAM_DECLARATION}] error: {e}"),
        }));
    } else if !params.errors.is_empty() {
        eyre::bail!(
            "{} launch parameter value(s) disagree with the contract's declarations:\n  {}",
            params.errors.len(),
            params.errors.join("\n  ")
        );
    }
    for w in params.warnings {
        eprintln!("warning: {w}");
        model.meta.diagnostics.push(w);
    }
    for rule in accept_errors {
        if !accepted.iter().any(|a| a.rule == *rule) {
            tracing::warn!(
                "--accept-errors {rule}: no contract error of that rule was raised, so it \
                 accepts nothing"
            );
        }
    }

    // nano-ros issue 0320 — a residual absolute path in `meta.inputs` is a
    // non-portable model that reproduces on exactly one checkout. It was
    // previously silent; embed a checker-style warning so the leak is visible
    // at resolve time instead of only when a consumer on another machine
    // silently falls back. (An input genuinely outside the bringup root — a
    // sibling-package include — is the one legitimate case, and it is named so
    // the integrator can see which input is not self-contained.)
    for input in &model.meta.inputs {
        if std::path::Path::new(&input.path).is_absolute() {
            model.meta.diagnostics.push(format!(
                "provenance: input `{}` is recorded with an absolute path — the model is \
                 not portable across checkouts (pass --bringup-root, or move the input \
                 under the bringup package)",
                input.path
            ));
        }
    }

    // Issue #0017 — say that some keys are not ROS names.
    //
    // `structure.nodes` reads as `/ns/node_name` → instance, so a consumer
    // joins it against `ros2 node list`. For a `<node>` the launch file did
    // not name, the key is built from the EXECUTABLE and the running node
    // registers its compiled-in name instead, so the join silently misses —
    // 17 of 144 on one Autoware stack, with no error anywhere, because
    // nothing downstream looks at the live system.
    //
    // This is a diagnostic rather than a rename: play_launch reproduces stock
    // `launch_ros`, which emits `-r __node:=` only for a declared name, and
    // forcing it was bug `af7c524`. The model key is the synthetic one, and
    // the fix is to stop presenting it as a ROS name — not to move the
    // running system to agree with it.
    //
    // It rides in `meta.diagnostics` so it reaches the ARTIFACT, not just
    // whichever terminal ran `resolve`. One entry, not one per node: on a
    // stack like the above it would otherwise be 17 lines of the same fact.
    {
        let unnamed = crate::ros::graph_identity::non_graph_names(&model);
        if !unnamed.is_empty() {
            const SHOWN: usize = 5;
            let sample = unnamed
                .iter()
                .take(SHOWN)
                .copied()
                .collect::<Vec<_>>()
                .join(", ");
            let more = unnamed.len().saturating_sub(SHOWN);
            let tail = if more > 0 {
                format!(", and {more} more")
            } else {
                String::new()
            };
            model.meta.diagnostics.push(format!(
                "identity: {} of {} node key(s) are derived from the executable because the \
                 launch file declared no `name=`, so they are NOT the names those nodes \
                 register in the ROS graph and must not be matched against `ros2 node list` \
                 ({sample}{tail})",
                unnamed.len(),
                model.structure.nodes.len(),
            ));
        }
    }

    // R1-P1 — integrator system config fills the execution layer
    // (deploy/transports/bridges/features). Fail-loud on unplaced nodes;
    // lenient diagnostics embed like checker warnings.
    if let Some(sys_path) = system {
        let text = std::fs::read_to_string(sys_path)
            .wrap_err_with(|| format!("reading system config {}", sys_path.display()))?;
        let cfg = ros_launch_manifest_model::system_config::parse_system_config(&text)
            .map_err(|e| eyre::eyre!("parsing {}: {e}", sys_path.display()))?;
        // Phase 99 (rlm v0.3.11): `[tiers.*]` / `group_tiers` are refused
        // by the parse above, naming the new key and `migrate`.
        let node_fqns: Vec<&str> = model.structure.nodes.keys().map(|s| s.as_str()).collect();
        // nano-ros issue 0291 — tell placement WHICH launch file this is, so
        // `[deploy.*]` blocks scoped with `launch = "…"` are filtered out when
        // they name a different one. Without it every scoped block counted
        // against every launch file and the multi-block rule fired on configs
        // that are correct.
        let diags = cfg
            .apply_to_launch(
                &mut model.execution,
                &node_fqns,
                launch_path
                    .and_then(|p| p.file_name())
                    .and_then(|n| n.to_str()),
            )
            .map_err(|e| eyre::eyre!(e))?;
        // `[lifecycle] autostart` is NOT projected onto the nodes (phase 86
        // W0). It is one realizer's boot policy (rlm `docs/model-boundary.md`),
        // and projecting it overwrote the per-node answer the launch file
        // gives (`<lifecycle_node autostart>`, `LifecycleNode(autostart=)`) on
        // every node, lifecycle or not. A node's `lifecycle_autostart` comes
        // from the launch file and the contract only.
        // `[[component]] params` / `params_files` are per-node too, so they are
        // projected here for the same reason. Before this, a deployment-time
        // parameter (a `qos_overrides.…` chosen per system, a parameter FILE)
        // could only be typed into the resolved model by hand, and re-resolving
        // dropped it — nano-ros phase-330 W4 found two workspaces in exactly
        // that state, which is the issue-0380 shape: the artifact was the only
        // record of the intent.
        model
            .meta
            .diagnostics
            .extend(cfg.apply_params_to_nodes(&mut model.structure.nodes));
        model.meta.diagnostics.extend(diags);
        // Hash the system config into provenance.
        {
            use sha2::Digest as _;
            let bytes = std::fs::read(sys_path)?;
            model
                .meta
                .inputs
                .push(ros_launch_manifest_model::InputHash {
                    path: ros_launch_manifest_model::input_path_string(sys_path, input_base),
                    sha256: format!("{:x}", sha2::Sha256::digest(&bytes)),
                });
            model.meta.inputs.sort_by(|a, b| a.path.cmp(&b.path));
        }
        eprintln!(
            "System config: {} ({} deploy, {} transport(s), {} bridge(s))",
            sys_path.display(),
            model.execution.deploy.len(),
            model.execution.transports.len(),
            model.execution.bridges.len(),
        );
    }

    // Phase 45.10 — `--explain` renders from the FRESH derive this invocation
    // already produced (`derived` + `resolved_platform` + `index`), not from
    // the model (the resolved sched plan is no longer embedded — the model is
    // INPUT only). Same renderer `check --sched --explain` uses, so output is
    // byte-identical for the same inputs.
    if explain {
        match (&derived, &resolved_platform) {
            (Some(d), Some(platform)) => {
                sched_loader::print_explain(d, platform, Some(&index));
            }
            _ => {
                eprintln!(
                    "note: --explain has no effect without a resolved scheduling platform file \
                     (pass --sched <path>, or ship one via the overlay/provider channels)"
                );
            }
        }
    }

    // play_launch #49: the model says which composables it was checked as
    // having a process of their own, so `up` spawns what was checked.
    composable_processes.record(&mut model);

    // play_launch #104: the model says which errors it was emitted under, so
    // one written to disk (`resolve`) carries them to every reader.
    model.meta.diagnostics.extend(
        accepted
            .iter()
            .map(|a| format!("{ACCEPTED_ERROR_PREFIX}{}", a.text)),
    );
    Ok((model, accepted))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// nano-ros issue 2598 -- a `<param from="...">` file is recorded as an
    /// input, so a model whose parameter file changed reads as stale. Without
    /// it a consumer that re-resolves only stale models kept the old values.
    #[test]
    fn a_param_file_is_a_model_input() {
        let bringup = tempfile::tempdir().unwrap();
        let config = bringup.path().join("config");
        std::fs::create_dir_all(&config).unwrap();
        let file = config.join("talker.param.yaml");
        std::fs::write(&file, "/**:\n  ros__parameters:\n    period_ms: 200\n").unwrap();
        let dump: LaunchDump = serde_json::from_value(serde_json::json!({
            "node": [
                {"executable": "talker", "package": "p", "name": "talker",
                 "namespace": "/", "params_files": [], "cmd": [], "scope": 0,
                 "param_sources": [{"kind": "file",
                     "content": "/**:\n  ros__parameters:\n    period_ms: 200\n",
                     "path": file.display().to_string()}]}
            ],
            "container": [], "load_node": [], "lifecycle_node": [],
            "file_data": {}, "variables": {},
            "scopes": [{"id": 0, "ns": "/", "parent": null}]
        }))
        .expect("hand-built dump");
        let model = build_checked_model(ModelBuildInputs {
            dump: &dump,
            launch_path: None,
            bringup_root: Some(bringup.path()),
            arg_binding: BTreeMap::new(),
            contracts: &[],
            no_provider_contracts: true,
            sched: None,
            system: None,
            target: "posix",
            explain: false,
            composable_processes: Default::default(),
            sched_apply: crate::config::SchedApplyMode::Warn,
            accept_errors: &[],
        })
        .expect("model builds");
        let paths: Vec<&str> = model.meta.inputs.iter().map(|i| i.path.as_str()).collect();
        assert!(paths.contains(&"config/talker.param.yaml"), "{paths:?}");
    }
    /// #220: every node, container, composable, include and include
    /// argument carries where it was written: its file, relative to the
    /// bringup root, and the line of its element. A YAML include gives the
    /// file with no line, never a guess.
    #[test]
    fn each_element_carries_its_source_origin() {
        let dir = tempfile::tempdir().unwrap();
        let launch_dir = dir.path().join("launch");
        std::fs::create_dir_all(&launch_dir).unwrap();
        let bringup = launch_dir.join("bringup.launch.xml");
        std::fs::write(
            &bringup,
            r#"<launch>
  <node pkg="p" exec="a" name="a"/>
  <include file="$(dirname)/sub.launch.xml">
    <arg name="mode" value="fast"/>
    <arg name="rate" value="10"/>
  </include>
  <node_container pkg="rclcpp_components" exec="component_container" name="c" namespace="/">
    <composable_node pkg="p" plugin="p::One" name="one"/>
  </node_container>
  <load_composable_node target="/c">
    <composable_node pkg="p" plugin="p::Two" name="two"/>
  </load_composable_node>
  <include file="$(dirname)/side.launch.yaml"/>
</launch>"#,
        )
        .unwrap();
        std::fs::write(
            launch_dir.join("sub.launch.xml"),
            r#"<launch>
  <arg name="mode"/>
  <arg name="rate"/>
  <node pkg="p" exec="b" name="b"/>
</launch>"#,
        )
        .unwrap();
        std::fs::write(
            launch_dir.join("side.launch.yaml"),
            "launch:\n- node: { pkg: p, exec: y, name: y }\n",
        )
        .unwrap();
        let record = crate::verbs::parse_launch_file(&bringup, Default::default()).unwrap();
        let dump: LaunchDump =
            serde_json::from_str(&serde_json::to_string(&record).unwrap()).unwrap();
        let model = build_checked_model(ModelBuildInputs {
            dump: &dump,
            launch_path: Some(&bringup),
            bringup_root: Some(dir.path()),
            arg_binding: BTreeMap::new(),
            contracts: &[],
            no_provider_contracts: true,
            sched: None,
            system: None,
            target: "posix",
            explain: false,
            composable_processes: Default::default(),
            sched_apply: crate::config::SchedApplyMode::Warn,
            accept_errors: &[],
        })
        .expect("model builds");
        let at = |file: &str, line: Option<u32>| {
            Some(ros_launch_manifest_model::SourceOrigin {
                file: file.to_string(),
                line,
                key: None,
            })
        };
        let node = |fqn: &str| model.structure.nodes[fqn].origin.clone();
        assert_eq!(node("/a"), at("launch/bringup.launch.xml", Some(2)));
        assert_eq!(node("/b"), at("launch/sub.launch.xml", Some(4)));
        assert_eq!(node("/c"), at("launch/bringup.launch.xml", Some(7)));
        assert_eq!(node("/one"), at("launch/bringup.launch.xml", Some(8)));
        assert_eq!(node("/two"), at("launch/bringup.launch.xml", Some(11)));
        // YAML: the file, and no line.
        assert_eq!(node("/y"), at("launch/side.launch.yaml", None));
        let scopes = &model.structure.scopes;
        let root = scopes
            .values()
            .find(|s| s.parent.is_none())
            .expect("a root scope");
        assert_eq!(root.origin, None, "the root has no include");
        let sub = scopes
            .values()
            .find(|s| s.file.as_deref() == Some("sub.launch.xml"))
            .expect("the included scope");
        assert_eq!(sub.origin, at("launch/bringup.launch.xml", Some(3)));
        assert_eq!(
            sub.arg_origins.get("mode").cloned(),
            at("launch/bringup.launch.xml", Some(4))
        );
        assert_eq!(
            sub.arg_origins.get("rate").cloned(),
            at("launch/bringup.launch.xml", Some(5))
        );
    }

    /// Two nodes, and a topic that `depends_on` one the contract never
    /// declares, so the checker reports `depends-on-unknown` as an error.
    fn build_failing(
        accept: &[String],
    ) -> Result<(ros_launch_manifest_model::SystemModel, Vec<AcceptedError>)> {
        let dir = tempfile::tempdir().unwrap();
        let launch = dir.path().join("bringup.launch.xml");
        std::fs::write(
            &launch,
            r#"<launch>
  <node pkg="p" exec="a" name="a"/>
  <node pkg="p" exec="b" name="b"/>
</launch>"#,
        )
        .unwrap();
        std::fs::write(
            dir.path().join("bringup.contract.yaml"),
            r#"
nodes:
  a:
    pub: { x: {} }
    paths:
      make: { trigger: { timer: { rate: 50Hz } }, output: [x], max_latency: 5ms }
  b:
    sub: { x: { link: local } }
    pub: { y: {} }
    paths:
      use: { trigger: { input: [x] }, output: [y], max_latency: 5ms }
links:
  local: { max_transport: 1ms }
topics:
  /x: { type: std_msgs/msg/Header, pub: [a/x], sub: [b/x] }
  /y: { type: std_msgs/msg/Header, pub: [b/y], depends_on: /ghost }
"#,
        )
        .unwrap();
        let record = crate::verbs::parse_launch_file(&launch, Default::default()).unwrap();
        let dump: LaunchDump =
            serde_json::from_str(&serde_json::to_string(&record).unwrap()).unwrap();
        build_checked_model_accepting(ModelBuildInputs {
            dump: &dump,
            launch_path: Some(&launch),
            bringup_root: None,
            arg_binding: BTreeMap::new(),
            contracts: &[],
            no_provider_contracts: false,
            sched: None,
            system: None,
            target: "posix",
            explain: false,
            composable_processes: Default::default(),
            sched_apply: crate::config::SchedApplyMode::Warn,
            accept_errors: accept,
        })
    }

    /// play_launch #104: a contract error refuses the model by default, and
    /// naming its rule in `accept_errors` emits it, with the error embedded in
    /// `meta.diagnostics` and returned. Naming another rule refuses still.
    #[test]
    fn a_contract_error_refuses_unless_its_rule_is_accepted() {
        let why = build_failing(&[])
            .expect_err("refused by default")
            .to_string();
        assert!(why.contains("refusing to emit a SystemModel: 1"), "{why}");

        let why = build_failing(&["queue-drain-rate".to_string()])
            .expect_err("another rule accepts nothing")
            .to_string();
        assert!(why.contains("refusing to emit a SystemModel: 1"), "{why}");

        let (model, accepted) =
            build_failing(&["depends-on-unknown".to_string()]).expect("accepted, so emitted");
        assert_eq!(accepted.len(), 1, "{accepted:?}");
        assert_eq!(accepted[0].rule, "depends-on-unknown");
        let embedded: Vec<&String> = model
            .meta
            .diagnostics
            .iter()
            .filter(|d| d.starts_with(ACCEPTED_ERROR_PREFIX))
            .collect();
        assert_eq!(embedded.len(), 1, "{:?}", model.meta.diagnostics);
        assert!(
            embedded[0].contains("depends-on-unknown"),
            "{}",
            embedded[0]
        );
    }

    /// A node whose contract declares `update_rate`, and a launch file that
    /// also sets `timeout`.
    fn build_undeclared_param(
        accept: &[String],
    ) -> Result<(ros_launch_manifest_model::SystemModel, Vec<AcceptedError>)> {
        let dir = tempfile::tempdir().unwrap();
        let launch = dir.path().join("bringup.launch.xml");
        std::fs::write(
            &launch,
            "<launch>\n  <node pkg=\"p\" exec=\"a\" name=\"a\">\n    <param name=\"update_rate\" value=\"10.0\"/>\n    <param name=\"timeout\" value=\"1.0\"/>\n  </node>\n</launch>",
        )
        .unwrap();
        std::fs::write(
            dir.path().join("bringup.contract.yaml"),
            "nodes:\n  a:\n    params:\n      update_rate: { type: double }\n",
        )
        .unwrap();
        let record = crate::verbs::parse_launch_file(&launch, Default::default()).unwrap();
        let dump: LaunchDump =
            serde_json::from_str(&serde_json::to_string(&record).unwrap()).unwrap();
        build_checked_model_accepting(ModelBuildInputs {
            dump: &dump,
            launch_path: Some(&launch),
            bringup_root: None,
            arg_binding: BTreeMap::new(),
            contracts: &[],
            no_provider_contracts: false,
            sched: None,
            system: None,
            target: "posix",
            explain: false,
            composable_processes: Default::default(),
            sched_apply: crate::config::SchedApplyMode::Warn,
            accept_errors: accept,
        })
    }

    /// A launch parameter the contract does not declare refuses the model by
    /// default and under another rule's acceptance, and is accepted, embedded
    /// and returned under `--accept-errors param-declaration`.
    #[test]
    fn an_undeclared_parameter_is_accepted_only_by_its_rule() {
        let why = build_undeclared_param(&[])
            .expect_err("refused")
            .to_string();
        assert!(why.contains("parameter `timeout`"), "{why}");
        let why = build_undeclared_param(&["depends-on-unknown".to_string()])
            .expect_err("another rule accepts nothing")
            .to_string();
        assert!(why.contains("parameter `timeout`"), "{why}");
        let (model, accepted) =
            build_undeclared_param(&[PARAM_DECLARATION.to_string()]).expect("accepted, so emitted");
        assert_eq!(accepted.len(), 1, "{accepted:?}");
        assert_eq!(accepted[0].rule, PARAM_DECLARATION);
        assert!(
            accepted[0].text.contains("parameter `timeout`"),
            "{}",
            accepted[0].text
        );
        assert!(
            model
                .meta
                .diagnostics
                .iter()
                .any(|d| d.starts_with(ACCEPTED_ERROR_PREFIX) && d.contains("timeout")),
            "{:?}",
            model.meta.diagnostics
        );
    }
}
