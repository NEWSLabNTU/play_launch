//! `resolve` — emit a SystemModel (RFC-0050 /
//! docs/design/system-model.md): parse the launch tree, bind args, filter
//! conditions, merge scopes, run the contract checker, derive the
//! scheduling plan, and serialize the fully-resolved artifact.
//!
//! Refuses to emit when the checker reports Error severity — a SystemModel
//! in hand is always a checked one. Warnings embed in `meta.diagnostics`.

use std::{collections::BTreeMap, path::PathBuf};

use eyre::{Context, Result};

use crate::{
    model::{ModelBuildInputs, build_checked_model_accepting},
    verbs::ParserBackend,
};

/// Everything `resolve` reads. Owned plain values — see [`crate::verbs`].
pub struct ResolveInputs {
    /// Package name, or a path to a launch file.
    pub package_or_path: String,
    /// Launch file name, when `package_or_path` is a package name.
    pub launch_file: Option<String>,
    /// `KEY:=VALUE` launch arguments.
    pub launch_arguments: Vec<String>,
    /// Bringup package root that `meta.inputs[].path` are recorded relative to.
    pub bringup_root: Option<PathBuf>,
    /// Overlay root for user-supplied contracts.
    pub contracts: Vec<PathBuf>,
    /// Disable the provider-sidecar channel.
    pub no_provider_contracts: bool,
    /// Scheduling platform file (v2 `.yaml` or legacy `.toml`).
    pub sched: Option<PathBuf>,
    /// The integrator `system.toml`.
    pub system: Option<PathBuf>,
    /// Scheduling target the platform file must declare.
    pub target: String,
    /// Which launch frontend to parse with.
    pub parser: ParserBackend,
    /// Output path for the SystemModel YAML. `-` writes to stdout.
    pub out: String,
    /// Print the merged scheduling plan with per-node provenance.
    pub explain: bool,
    /// Every composable runs in its own process (`--container-mode
    /// isolated`).
    pub composable_processes: crate::ros::composable_processes::ComposableProcesses,
    /// play_launch #104: the rules whose contract errors are accepted
    /// (`ModelBuildInputs::accept_errors`).
    pub accept_errors: Vec<String>,
    /// Phase 106: `--only`/`--exclude`. With a selection, `resolve` prints
    /// what it would keep (`--explain` is required) and writes no model,
    /// since a model cannot yet record that it is partial.
    pub selection: Option<crate::selection::SelectionSpec>,
    /// play_launch #386: fail at the first package that is not installed
    /// (the default), or collect every one. A collect-mode resolve that finds
    /// any writes the report ([`super::missing_packages`]) and NO model.
    pub missing_packages: super::MissingPackages,
}

pub fn run(inputs: ResolveInputs) -> Result<()> {
    run_to(inputs, &mut std::io::stdout())
}

/// [`run`], with the collect-mode report for `-o -` written to `stdout`.
pub(crate) fn run_to(inputs: ResolveInputs, stdout: &mut dyn std::io::Write) -> Result<()> {
    if let Some(spec) = &inputs.selection
        && !spec.is_whole()
        && !inputs.explain
    {
        eyre::bail!(
            "resolve with --only/--exclude/--start prints the selection and writes no model; \
             add --explain to see it, or use `play_launch export` to keep the selection as a \
             launch file"
        );
    }
    // Positional quirk: with a direct launch-file PATH, the second
    // positional (`launch_file`) can swallow the first `KEY:=VALUE` arg.
    // See [`super::reclassify_launch_file_arg`].
    let (launch_file, launch_arguments) =
        super::reclassify_launch_file_arg(inputs.launch_file.as_deref(), &inputs.launch_arguments);

    let runtime = super::build_tokio_runtime()?;
    let super::ParsedLaunch {
        dump,
        launch_path,
        unresolved_packages,
    } = runtime.block_on(super::parse_to_launch_dump_with(
        &inputs.package_or_path,
        launch_file.as_deref(),
        &launch_arguments,
        inputs.parser,
        inputs.missing_packages,
    ))?;

    if inputs.missing_packages == super::MissingPackages::Collect {
        let report_out =
            (inputs.out != "-").then(|| super::missing_packages::report_path(&inputs.out));
        if unresolved_packages.is_empty() {
            // Complete: the model is written below. A report left by an
            // earlier, partial run would contradict it.
            if let Some(path) = &report_out {
                match std::fs::remove_file(path) {
                    Ok(()) => eprintln!("removed {path}, left by an earlier partial resolve"),
                    Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                    Err(e) => return Err(e).wrap_err_with(|| format!("removing stale {path}")),
                }
            }
        } else {
            return write_unresolved_report(
                &inputs,
                &dump,
                &launch_path,
                &unresolved_packages,
                report_out.as_deref(),
                stdout,
            );
        }
    }

    let arg_binding: BTreeMap<String, String> = super::parse_launch_arguments(&launch_arguments)
        .into_iter()
        .collect();

    let (model, accepted) = build_checked_model_accepting(ModelBuildInputs {
        dump: &dump,
        launch_path: Some(&launch_path),
        bringup_root: inputs.bringup_root.as_deref(),
        arg_binding,
        contracts: &inputs.contracts,
        no_provider_contracts: inputs.no_provider_contracts,
        sched: inputs.sched.as_deref(),
        system: inputs.system.as_deref(),
        target: inputs.target.as_str(),
        // With a selection, --explain is the selection's report, not the
        // scheduling plan's.
        explain: inputs.explain && inputs.selection.as_ref().is_none_or(|s| s.is_whole()),
        composable_processes: inputs.composable_processes,
        sched_apply: crate::config::SchedApplyMode::Warn,
        accept_errors: &inputs.accept_errors,
    })?;
    for a in &accepted {
        eprintln!(
            "warning: model emitted under an accepted contract error: {}",
            a.text
        );
    }

    if let Some(spec) = &inputs.selection
        && !spec.is_whole()
    {
        let selection = crate::selection::evaluate(&model, spec)?;
        print!("{}", crate::selection::render_explain(&model, &selection));
        return Ok(());
    }

    let yaml = model
        .to_yaml_string()
        .wrap_err("serializing SystemModel to YAML")?;

    if inputs.out == "-" {
        print!("{yaml}");
    } else {
        std::fs::write(&inputs.out, &yaml)
            .wrap_err_with(|| format!("writing SystemModel to {}", inputs.out))?;
        // What a contract acknowledges is counted apart, as `check` counts
        // it (phase 85 D8), and so are a checker's infos; everything else in
        // `meta.diagnostics` is a warning, the lenient notes included.
        let count = |tag: &str| {
            model
                .meta
                .diagnostics
                .iter()
                .filter(|d| d.contains(tag))
                .count()
        };
        let acknowledged = count("] deviated:");
        eprintln!(
            "SystemModel: {} ({} nodes, {} topics, {} contracts-carrying endpoints, \
             {} task(s), {} warning(s){})",
            inputs.out,
            model.structure.nodes.len(),
            model.structure.topics.len(),
            model.contracts.pub_endpoints.len()
                + model.contracts.sub_endpoints.len()
                + model.contracts.srv_endpoints.len(),
            model.execution.tasks.len(),
            model.meta.diagnostics.len() - acknowledged - count("] info:"),
            if acknowledged > 0 {
                format!(", {acknowledged} deviated")
            } else {
                String::new()
            },
        );
    }
    Ok(())
}

/// Collect mode found packages that are not installed (#386): write the
/// report where the model would have gone, and no model. A model on disk is
/// one `up` may spawn, and this tree was not fully evaluated; until
/// ros-contract carries `meta.partial` (v0.3.72), not writing it is what
/// keeps a partial tree from being run.
fn write_unresolved_report(
    inputs: &ResolveInputs,
    dump: &crate::ros::launch_dump::LaunchDump,
    launch_path: &std::path::Path,
    refs: &[super::missing_packages::UnresolvedPackageRef],
    report_out: Option<&str>,
    stdout: &mut dyn std::io::Write,
) -> Result<()> {
    use super::missing_packages::{build_report, summary};
    // `meta.inputs` and node origins are recorded relative to this, so the
    // report's files are too (see `model::build_checked_model_accepting`).
    let input_base = inputs
        .bringup_root
        .as_deref()
        .or_else(|| launch_path.parent().and_then(|p| p.parent()));
    let report = build_report(refs, dump, input_base, launch_path);
    let yaml =
        serde_yaml_ng::to_string(&report).wrap_err("serializing the unresolved-package report")?;
    eprint!("{}", summary(&report));
    let Some(path) = report_out else {
        // `-o -`: the report on stdout, and nothing on disk touched.
        stdout
            .write_all(yaml.as_bytes())
            .wrap_err("writing the unresolved-package report to stdout")?;
        eyre::bail!(
            "the launch tree is partial: no SystemModel written (--missing-packages collect)"
        );
    };
    std::fs::write(path, &yaml).wrap_err_with(|| format!("writing {path}"))?;
    // A model an earlier run wrote at this run's own output path describes
    // another tree, and `up` would still run it beside this report: it goes.
    // Only that one path, which this run would have written; never with
    // `-o -` (returned above).
    match std::fs::remove_file(&inputs.out) {
        Ok(()) => eprintln!(
            "removed {}, written by an earlier resolve; it does not describe this tree",
            inputs.out
        ),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => return Err(e).wrap_err_with(|| format!("removing stale {}", inputs.out)),
    }
    eyre::bail!(
        "the launch tree is partial: report written to {path}, no SystemModel written \
         (--missing-packages collect)"
    )
}
