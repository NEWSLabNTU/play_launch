//! Launch command - parse, resolve, and replay a launch file in one shot
//!
//! Phase 47.B4 — the internal round-trip is fully in-memory: no
//! `record.json` (or any other file) is written to disk anywhere on this
//! path. The launch file is parsed straight into a [`LaunchDump`], a
//! SystemModel is built from it in memory, and both are handed directly to
//! the replay engine (`commands::up::play`) — the same function
//! `play_launch up` uses, just called in-process instead of through a
//! second CLI invocation.

use crate::cli::options::LaunchCommandArgs;
use eyre::Result;
use std::collections::BTreeMap;
use tracing::{info, warn};

// `resolve_launch_file` was a byte-identical copy of the library's, whose
// error message this fix wave also had to correct in two places at once.
// One implementation now, in the library.

/// Handle the 'launch' subcommand: parse → resolve → replay, all in memory.
pub fn handle_launch(cmd_args: &LaunchCommandArgs) -> Result<()> {
    // `--check` is the `launch` command's own flag; everything else comes
    // from the `LaunchArgs` block shared with `dump launch`.
    let check = cmd_args.check;
    let args = &cmd_args.launch;
    // A bad selector is reported before the launch file is parsed.
    let selection = cmd_args.selection.spec()?;
    let run_control = super::run_control::RunControl::parse(&cmd_args.run_control)?;

    play_launch_parser::block_command_substitution(args.block_commands);

    // Same positional quirk `resolve` and `check` correct: with a direct
    // launch-file PATH, clap binds the first `KEY:=VALUE` to the optional
    // `<launch_file>` positional. `launch` had the defect too — `play_launch
    // launch my.launch.xml mode:=lidar` spawned the default node set — so it
    // calls the one shared helper alongside the other verbs.
    let (launch_file, launch_arguments) = ros_launch_resolve::verbs::reclassify_launch_file_arg(
        args.launch_file.as_deref(),
        &args.launch_arguments,
    );

    let runtime = super::common::build_tokio_runtime()?;
    super::common::run_to_end(runtime, async move {
        info!("Step 1/3: Parsing launch file...");
        let (dump, launch_path) = ros_launch_resolve::verbs::parse_to_launch_dump(
            &args.package_or_path,
            launch_file.as_deref(),
            &launch_arguments,
            args.parser.into(),
        )
        .await?;
        info!(
            "Parsed: {} node(s), {} container(s), {} composable node(s)",
            dump.node.len(),
            dump.container.len(),
            dump.load_node.len()
        );

        info!("Step 2/3: Resolving SystemModel...");
        let arg_binding: BTreeMap<String, String> =
            super::parse_launch_arguments(&launch_arguments)
                .into_iter()
                .collect();
        // #49: which composables the run forks, so the model's checks reason
        // about the processes this run creates. Decided from the mode `up`
        // will run under: `--sched-apply strict` may switch to `isolated`
        // (#0062), which is known only from the model's plan, so a model
        // built under the flag's answer is rebuilt under the switched one.
        let isolation_settings =
            crate::execution::isolation::settings_from_config_file(args.common.config.as_deref())?;
        let build =
            |processes: ros_launch_resolve::ros::composable_processes::ComposableProcesses| {
                ros_launch_resolve::model::build_checked_model_accepting(
                    ros_launch_resolve::model::ModelBuildInputs {
                        dump: &dump,
                        launch_path: Some(&launch_path),
                        // `launch` builds the model in memory and never writes it,
                        // so `meta.inputs` portability is moot here; the
                        // grandparent fallback preserves the behavior this path
                        // had before the field existed.
                        bringup_root: None,
                        arg_binding: arg_binding.clone(),
                        contracts: &args.common.contract_opts.contracts,
                        no_provider_contracts: args.common.contract_opts.no_provider_contracts,
                        sched: args.common.sched_opts.sched.as_deref(),
                        system: None,
                        target: args.common.sched_opts.target.as_str(),
                        explain: false,
                        composable_processes: processes,
                        sched_apply: args.common.sched_opts.sched_apply,
                        accept_errors: &args.common.contract_opts.accept_errors,
                    },
                )
            };
        let flag = args.common.containers.container_mode;
        let mut processes = crate::execution::isolation::Isolation::new(flag, &isolation_settings)?
            .composable_processes();
        let (mut model, mut accepted) = build(processes.clone())?;
        let effective = super::up::effective_container_mode_quiet(
            flag,
            args.common.sched_opts.sched_apply,
            crate::cli::options::container_mode_given_explicitly(),
            &model,
            &args.common.sched_opts.target,
        );
        if effective != flag {
            processes =
                crate::execution::isolation::Isolation::new(effective, &isolation_settings)?
                    .composable_processes();
            (model, accepted) = build(processes.clone())?;
        }
        // play_launch #104: a run made under a failing requirement must never
        // read as a clean one. Each accepted error is a warning here, and
        // `play` records it in run_info.json and on the Health page.
        let accepted: Vec<String> = accepted.into_iter().map(|a| a.text).collect();
        for a in &accepted {
            warn!("running under an accepted contract error (--accept-errors): {a}");
        }

        if check {
            // `build_checked_model` above already ran contracts and scheduling
            // and returns Err when the checker reports errors, so reaching
            // here means the model is clean. Report and stop before spawning.
            //
            // `SystemModel::meta` has no `warnings` field; the closest analog
            // is `meta.diagnostics: Vec<String>` — lenient, non-fatal notes
            // (e.g. non-portable absolute input paths) embedded alongside the
            // checker's own warnings (see `model.rs`'s "lenient diagnostics
            // embed like checker warnings").
            //
            // `println!`, not `info!`: a verdict the user explicitly asked
            // for with `--check` is output, not logging. Under
            // `RUST_LOG=error` an `info!` verdict vanished entirely, leaving
            // `--check` silent. `run --check` prints the same way.
            // play_launch #104: or clean but for the errors `--accept-errors`
            // named, which the diagnostics below list.
            let diagnostics = model.meta.diagnostics.len();
            println!(
                "check passed: {} node(s), {} diagnostic(s)",
                model.structure.nodes.len(),
                diagnostics
            );
            for d in &model.meta.diagnostics {
                println!("  diagnostic: {d}");
            }
            return Ok(());
        }

        // Phase 106: the Launch page's Reload and Export re-resolve the same
        // launch file with the same arguments.
        let source = std::sync::Arc::new(crate::web::selection::LaunchSource {
            package_or_path: args.package_or_path.clone(),
            launch_file: launch_file.clone(),
            launch_arguments: launch_arguments.clone(),
            parser: args.parser.into(),
            contracts: args.common.contract_opts.contracts.clone(),
            no_provider_contracts: args.common.contract_opts.no_provider_contracts,
            sched: args.common.sched_opts.sched.clone(),
            target: args.common.sched_opts.target.clone(),
            sched_apply: args.common.sched_opts.sched_apply,
            processes,
            accept_errors: args.common.contract_opts.accept_errors.clone(),
        });

        info!("Step 3/3: Replaying launch execution...");
        super::up::play(
            dump,
            std::sync::Arc::new(model),
            &args.common,
            selection,
            run_control,
            Some(source),
            accepted,
        )
        .await
    })
}
