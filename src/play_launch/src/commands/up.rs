//! Up command - bring a system up from a resolved SystemModel and supervise it
//!
//! Renamed from `replay` in 0.9.0 (`commands::migrated`): it replays
//! nothing, it loads a declarative SystemModel and spawns from it. The old
//! name was a fossil of `record.json`, which Phase 47 removed as a
//! user-facing artifact.

use super::{
    common::{CleanupGuard, build_tokio_runtime, forward_state_events_and_wait},
    signal_handler::{self, CompletionContext},
};
use crate::{
    cli,
    cli::config::load_runtime_config,
    execution::context::{
        ComposableNodeContextSet, prepare_composable_node_contexts_from_model,
        prepare_container_contexts_from_model, prepare_node_contexts_from_model,
    },
    monitoring::resource_monitor::MonitorConfig,
    ros::container_readiness::SERVICE_DISCOVERY_HANDLE,
    util::{log_dir::create_log_dir, logging::is_verbose},
    web,
};
use eyre::Context;
use futures::stream::FuturesUnordered;
use rclrs::IntoPrimitiveOptions;
use ros_launch_resolve::ros::launch_dump::LaunchDump;
use std::{
    collections::HashMap,
    fs,
    path::PathBuf,
    sync::{Arc, Mutex},
};
use tracing::{debug, error, info, warn};

/// ROS executor spin timeout — how long to wait for work before checking shutdown signal
const EXECUTOR_SPIN_TIMEOUT: std::time::Duration = std::time::Duration::from_millis(50);

pub fn handle_up(args: &cli::options::UpArgs) -> eyre::Result<()> {
    let selection = args.selection.spec()?;
    let run_control = super::run_control::RunControl::parse(&args.run_control)?;
    // Phase 47.B3 — the deprecated `--input-file record.json` compat path is
    // retired: the SystemModel is the sole replay source now (hard cut, not
    // a fallback). `clap`'s `conflicts_with` already rejects the positional
    // and `--model` being given together. The removed `--input-file` flag
    // (retained hidden) and any `record.json`-shaped path get a helpful
    // migration error instead of a bare clap/YAML-parse failure.
    if let Some(record) = &args.input_file {
        eyre::bail!(record_json_replay_removed_msg(Some(record)));
    }
    let model_path = args.model_path().ok_or_else(|| {
        eyre::eyre!(
            "up requires a SystemModel: `play_launch up <system_model.yaml>` or \
             `play_launch up --model <path>` (produce one with `play_launch resolve` or \
             `play_launch dump`)"
        )
    })?;
    if looks_like_record_json(model_path) {
        eyre::bail!(record_json_replay_removed_msg(Some(model_path)));
    }
    let system_model = std::sync::Arc::new(load_system_model(model_path)?);

    // `--explain` on `replay --model`: renders a TASK-BASED table from the
    // model's `tasks`+`bindings` (the applied schedule) — Phase 45.10 removed
    // the embedded `execution.sched`, so the chain-aware ranks / override
    // classification are NOT available here (they need a fresh derive). This is
    // the accepted degradation (Phase 49.B3): the applied priorities are
    // faithful; for full mapper provenance run `check --sched --explain`, which
    // re-derives. Works off-host (no ManifestIndex needed).
    if args.explain {
        let footer =
            ros_launch_resolve::ros::sched_loader::explain_footer_from_model(&system_model);
        eprint!(
            "{}",
            ros_launch_resolve::ros::sched_loader::render_explain_from_model(
                &system_model,
                &args.common.sched_opts.target,
                &footer
            )
        );
    }

    // Verify all required ROS 2 system packages are installed
    crate::ros::ament_index::check_system_deps()?;

    // Become a child subreaper so orphaned grandchildren get reparented to us
    // instead of PID 1. This ensures waitpid() catches exits of any descendant
    // even if the intermediate parent dies first.
    #[cfg(target_os = "linux")]
    {
        use libc::{PR_SET_CHILD_SUBREAPER, prctl};
        if unsafe { prctl(PR_SET_CHILD_SUBREAPER, 1, 0, 0, 0) } != 0 {
            warn!(
                "Failed to set PR_SET_CHILD_SUBREAPER: {}",
                std::io::Error::last_os_error()
            );
        }
    }

    // Load runtime configuration to check service readiness settings
    let mut runtime_config = cli::config::load_runtime_config(
        args.common.config.as_deref(),
        args.common.is_monitoring_enabled(),
        args.common.features.monitor_interval_ms,
        args.common.is_diagnostics_enabled(),
    )?;
    if let Some(switch) = args.common.contract_opts.interception {
        runtime_config.interception.enabled = Some(switch.is_on());
    }
    if args.common.contract_opts.record_events {
        runtime_config.interception.events = true;
    }

    // Print configuration summary
    info!("Configuration:");
    info!(
        "  Monitoring: {}",
        if runtime_config.monitoring.enabled {
            "enabled"
        } else {
            "disabled"
        }
    );
    if runtime_config.monitoring.enabled {
        info!(
            "  Monitoring interval: {}ms",
            runtime_config.monitoring.sample_interval_ms
        );
    }
    info!(
        "  Container readiness: {}",
        if runtime_config.container_readiness.wait_for_service_ready {
            "enabled"
        } else {
            "disabled"
        }
    );
    if runtime_config.container_readiness.wait_for_service_ready {
        let timeout = runtime_config
            .container_readiness
            .service_ready_timeout_secs;
        if timeout == 0 {
            info!("  Container timeout: unlimited");
        } else {
            info!("  Container timeout: {}s", timeout);
        }
    }
    if args.common.is_web_ui_enabled() {
        let (addr, port) = args.common.parse_web_addr()?;
        info!("  Web UI: http://{}:{}", addr, port);
    }
    info!(
        "  Interception: {}",
        match runtime_config.interception.enabled {
            Some(true) => "enabled",
            Some(false) => "disabled",
            None => "decided by --enforce-rules once the contract resolves",
        }
    );

    // Note: ROS service discovery and anchor process now started in play() async function (Phase 2, 4)

    // play_launch #104: a model `resolve --accept-errors` wrote says which
    // contract errors it was emitted under; the run is made under them.
    let accepted: Vec<String> = system_model
        .meta
        .diagnostics
        .iter()
        .filter_map(|d| d.strip_prefix(ros_launch_resolve::model::ACCEPTED_ERROR_PREFIX))
        .map(str::to_string)
        .collect();
    for a in &accepted {
        tracing::warn!("running under an accepted contract error (the model's): {a}");
    }

    let runtime = build_tokio_runtime()?;
    super::common::run_to_end(
        runtime,
        play(
            LaunchDump::empty(),
            system_model,
            &args.common,
            selection,
            run_control,
            None,
            accepted,
        ),
    )
}

/// Play the launch: spawn every node/container/composable-node context the
/// `system_model` describes. `launch_dump` is the parser-agnostic in-memory
/// intermediate (Phase 47: no longer a `record.json` on disk) — real when
/// called from `launch` (which just parsed it), empty from standalone `replay
/// --model`. The web launch-tree is now model-sourced when the dump is empty
/// (Phase 49.B1, `launch_tree_from_model`); the composable chain-colocation
/// warning still degrades to empty on the dumpless path (chains aren't in the
/// model, Phase 45.10 — Phase 49.B2).
pub(crate) async fn play(
    launch_dump: LaunchDump,
    system_model: std::sync::Arc<ros_launch_manifest_model::SystemModel>,
    common: &cli::options::CommonOptions,
    selection_spec: ros_launch_resolve::selection::SelectionSpec,
    run_control: super::run_control::RunControl,
    launch_source: Option<std::sync::Arc<crate::web::selection::LaunchSource>>,
    // play_launch #104: the contract errors the model was emitted under.
    accepted_errors: Vec<String>,
) -> eyre::Result<()> {
    debug!("=== Starting play() function ===");

    // Phase 106: which members start. The whole tree was resolved, so a kept
    // member gets exactly what the full launch gives it; the others are
    // registered as Excluded. Evaluated before anything is set up, so a bad
    // selector costs nothing.
    let selection = std::sync::Arc::new(ros_launch_resolve::selection::evaluate(
        &system_model,
        &selection_spec,
    )?);
    if selection.is_partial() {
        info!("{}", selection.summary());
        for m in &selection.matched {
            info!(
                "  {} {} matched {} member(s)",
                if m.exclude { "--exclude" } else { "--only" },
                m.selector,
                m.count
            );
        }
        for a in &selection.added {
            info!(
                "  kept {} for {} composable(s) it hosts (--no-deps to leave it out)",
                a.container,
                a.needed_by.len()
            );
        }
        for c in &selection.cut_inputs {
            info!(
                "  input cut: {} ({} kept subscriber(s)) is published only by excluded {}",
                c.topic,
                c.subscribers.len(),
                c.publishers.join(", ")
            );
        }
        for w in &selection.warnings {
            warn!("selection: {w}");
        }
    }
    // Phase 106: topics whose publishers are all switched off, shared by the
    // rule engine and the web UI's Apply.
    let absent_topics: crate::runtime_enforcement::AbsentTopics = std::sync::Arc::new(
        std::sync::RwLock::new(selection.absent_topics.iter().cloned().collect()),
    );
    // Phase 106 W3: `--prefix` replaces matched nodes' launch prefix for this
    // run, in the model every spawn path reads.
    let system_model = if run_control.prefixes.is_empty() {
        system_model
    } else {
        let mut m = (*system_model).clone();
        super::run_control::apply_prefixes(
            &mut m,
            &run_control.prefixes,
            &crate::execution::isolation::from_config_file(
                common.containers.container_mode,
                common.config.as_deref(),
            )?
            .composable_processes(),
        )?;
        std::sync::Arc::new(m)
    };

    // Install cleanup guard to ensure children are killed even if we're interrupted
    let cleanup_guard = CleanupGuard::new();
    // What play_launch itself costs: logged every 30 s at debug (so it lands
    // in the run's play_launch.log) and as a total at the end.
    let self_cost_start = crate::util::self_cost::read();
    tokio::spawn(async {
        let mut last = crate::util::self_cost::read();
        let mut tick = tokio::time::interval(std::time::Duration::from_secs(30));
        tick.tick().await;
        loop {
            tick.tick().await;
            let now = crate::util::self_cost::read();
            let u = crate::util::self_cost::usage(&last, &now);
            let parts: Vec<String> = u
                .subsystems
                .iter()
                .map(|(n, p)| format!("{n} {p:.2}%"))
                .collect();
            debug!(
                "self cost (30 s): {:.1}% of a core; rclrs executor {:.2}%; {}",
                u.cpu_percent,
                u.rclrs_percent,
                parts.join(", ")
            );
            last = now;
        }
    });
    debug!("CleanupGuard installed");

    // Phase 66 — one cgroup per node and per container, so memory is accounted
    // where it is actually spent. Probed before anything spawns, because the
    // monitor needs the root and every member needs its group at fork time.
    // `None` whenever the cgroup subtree is not ours to write, which is the
    // ORDINARY case: play_launch started from a terminal cannot create
    // cgroups, and the launch is identical either way. Dropping it at the end
    // of `play()` removes the tree.
    let cgroups = crate::execution::cgroup::CgroupTree::probe();
    let cgroup_root = cgroups.as_ref().map(|t| t.root().to_path_buf());

    // Spawn anchor process task to allocate PGID (Phase 4: async task with shutdown)
    #[cfg(unix)]
    let (pgid_tx, pgid_rx) = tokio::sync::oneshot::channel();
    #[cfg(unix)]
    let pgid = {
        use crate::process::pgid::run_anchor_task;

        // Create shutdown channel for anchor (will be cloned for other tasks)
        let (shutdown_tx, shutdown_rx) = tokio::sync::watch::channel(false);

        // Spawn anchor task
        let anchor_task = tokio::spawn(run_anchor_task(pgid_tx, shutdown_rx.clone()));

        // Wait for PGID
        let pgid = pgid_rx
            .await
            .wrap_err("Failed to receive PGID from anchor task")?;
        debug!("Anchor process task started with PGID: {}", pgid);

        // Store shutdown sender for later use
        let shutdown_signal = shutdown_rx;

        (pgid, shutdown_tx, shutdown_signal, anchor_task)
    };

    #[cfg(not(unix))]
    let (pgid, shutdown_tx, shutdown_signal, anchor_task) = {
        let (shutdown_tx, shutdown_rx) = tokio::sync::watch::channel(false);
        // Dummy anchor task for non-Unix platforms
        let anchor_task = tokio::spawn(async { Ok(()) });
        (0i32, shutdown_tx, shutdown_rx, anchor_task)
    };

    #[cfg(unix)]
    let (pgid, shutdown_tx, shutdown_signal, anchor_task) = pgid;
    #[cfg(not(unix))]
    let (pgid, shutdown_tx, shutdown_signal, anchor_task) =
        (pgid, shutdown_tx, shutdown_signal, anchor_task);

    // Load runtime configuration
    debug!("Loading runtime configuration...");
    let mut runtime_config = load_runtime_config(
        common.config.as_deref(),
        common.is_monitoring_enabled(),
        common.features.monitor_interval_ms,
        common.is_diagnostics_enabled(),
    )?;
    if let Some(switch) = common.contract_opts.interception {
        runtime_config.interception.enabled = Some(switch.is_on());
    }
    if common.contract_opts.record_events {
        runtime_config.interception.events = true;
    }
    // Phase 102 M0: the fields the model's predicates read, for the
    // interceptor to read by introspection.
    runtime_config.interception.declared_fields =
        crate::interception::fields::declared_fields(&system_model);
    if !runtime_config.interception.declared_fields.is_empty() {
        debug!(
            "Interception: reading {} declared field(s)",
            runtime_config.interception.declared_fields.len()
        );
    }

    // Phase 66 W2 — compile the limit globs once, rather than per member.
    // Inert without a cgroup tree, so a config written for a delegated run
    // costs nothing on a machine that has no delegation.
    let cgroup_limits =
        crate::execution::cgroup::LimitRules::compile(&runtime_config.cgroups.limits);
    // Configured intent must never be dropped in silence. Grouping being
    // unavailable is unremarkable on its own — it is the default — but a user
    // who wrote `cgroups.limits` asked for something specific and would
    // otherwise watch it do nothing with no explanation.
    if !cgroup_limits.is_empty() && cgroups.is_none() {
        warn!(
            "cgroups.limits: {} rule(s) configured but NONE were applied — play_launch cannot \
             create cgroups here. Start it under `systemd-run --user --scope` to enable them.",
            cgroup_limits.len()
        );
    }
    // Same rule one level down: a rule that asks for CPU control on a host
    // whose session was never delegated the controller would apply its memory
    // and pids parts and quietly drop the rest.
    if let Some(tree) = cgroups.as_ref()
        && !tree.has_cpu()
        && cgroup_limits.wants_cpu()
    {
        warn!(
            "cgroups.limits: cpu_weight/cpu_max_percent are configured but the CPU controller \
             was not delegated to this session, so only the memory and pids limits apply. \
             systemd grants `memory pids` by default; see docs/roadmap/\
             phase-66-cgroup-per-container.md (W4) for the root-side drop-in."
        );
    }
    let cgroup_limits = (!cgroup_limits.is_empty()).then_some(cgroup_limits);
    debug!("Runtime configuration loaded successfully");

    debug!(
        "Launch dump: {} nodes, {} containers, {} composable nodes ({})",
        launch_dump.node.len(),
        launch_dump.container.len(),
        launch_dump.load_node.len(),
        if launch_dump.scopes.is_empty() {
            "empty — standalone replay, no dump companion"
        } else {
            "from launch (in-memory)"
        }
    );

    // Phase 47.B3 — the SystemModel is the sole replay source now: contract
    // checking already ran at resolve/dump time (a model in hand is always
    // a checked one), so there is no manifest tree to re-load or fall back
    // to here.
    info!("Contract source: SystemModel (checked at resolve time)");
    let contract_view: std::sync::Arc<crate::runtime_enforcement::ContractView> =
        std::sync::Arc::new(crate::runtime_enforcement::ContractView::from_model(
            &system_model,
        ));

    // Issue #0031 (phase 79 W1): interception is the only event source the
    // runtime rule engine has, and it used to be switchable only from the
    // --config YAML, so the default `--enforce-rules warn` enforced nothing
    // and said so nowhere. Decide it here, from the mode, and say which
    // input decided.
    let interception_decision = runtime_config.interception.decide(
        common.contract_opts.enforce_rules,
        crate::runtime_enforcement::ContractView::model_has_contracts(&system_model)
            || crate::cli::options::enforce_rules_given_explicitly(),
    );
    {
        use crate::cli::{config::InterceptionDecision, options::EnforceMode};
        match interception_decision {
            InterceptionDecision::Configured => info!(
                "Interception: enabled ({})",
                if common.contract_opts.interception.is_some() {
                    "--interception on"
                } else {
                    "interception.enabled: true in --config"
                }
            ),
            InterceptionDecision::ImpliedByEnforcement(mode) => info!(
                "Interception: enabled, implied by --enforce-rules {mode:?} ({} declared \
                 topics, {} externals to check against; set `interception.enabled: false` \
                 in --config or `--interception off` to opt out)",
                contract_view.topics.len(),
                contract_view.externals.len()
            ),
            InterceptionDecision::RefusedByConfig(EnforceMode::Strict) => {
                return Err(eyre::eyre!(
                    "--enforce-rules strict has no event source: interception is switched off \
                     ({}); a strict run that measures nothing would pass trivially. Enable \
                     interception or use --enforce-rules off",
                    if common.contract_opts.interception.is_some() {
                        "--interception off"
                    } else {
                        "interception.enabled: false in --config"
                    }
                ));
            }
            InterceptionDecision::RefusedByConfig(mode) => warn!(
                "--enforce-rules {mode:?} has no event source: interception is switched off \
                 ({}); no runtime rule can fire on this run",
                if common.contract_opts.interception.is_some() {
                    "--interception off"
                } else {
                    "interception.enabled: false in --config"
                }
            ),
            InterceptionDecision::Off => info!(
                "Interception: off (no contract to enforce and none asked for; \
                 `--interception on` records anyway)"
            ),
        }

        // The same ruling, one step further along: interception can be
        // decided ON and still have no event source, because the library
        // itself is not on disk. That case used to be a `warn!` at the spawn
        // site (`find_interception_so()` returning `None`), which is AFTER
        // the log directory exists and which never refuses -- so a strict run
        // on a broken install passed trivially, exactly the shape #0031 is
        // about. It is judged here instead, beside the config-level ruling
        // and before `create_log_dir`, so a refusal leaves no half-written
        // bundle and no moved `latest` (issue #0023). The probe cannot
        // disagree with the later lookup: `find_interception_so()` reads only
        // the environment, `current_exe()` and the cwd, none of which change
        // in between.
        if interception_decision.enabled()
            && !matches!(common.contract_opts.enforce_rules, EnforceMode::Off)
            && crate::interception::find_interception_so().is_none()
        {
            let detail = crate::interception::so_not_found();
            if matches!(common.contract_opts.enforce_rules, EnforceMode::Strict) {
                return Err(eyre::eyre!(
                    "--enforce-rules strict has no event source: {detail}. A strict run \
                     that measures nothing would pass trivially."
                ));
            }
            warn!(
                "--enforce-rules {:?} has no event source: {detail}; no runtime rule can \
                 fire on this run",
                common.contract_opts.enforce_rules
            );
        }
    }
    runtime_config.interception.enabled = Some(interception_decision.enabled());
    // Whether `events.jsonl` is being written: shared by the interception task
    // and the web server, which can switch it while the run goes.
    let events_switch = std::sync::Arc::new(crate::interception::EventsSwitch::new(
        runtime_config.interception.events,
        interception_decision.enabled() && runtime_config.interception.stats,
    ));
    // The Health page: a 1 Hz book of open issues (`health::run_health_task`,
    // spawned once the log directory exists).
    let (health_tx, health_rx) =
        tokio::sync::watch::channel(std::sync::Arc::new(crate::health::HealthSnapshot::default()));
    // The Entities page's 1 Hz snapshot, when there is traffic to show.
    let (entities_tx, entities_rx) =
        if interception_decision.enabled() && runtime_config.interception.stats {
            let (tx, rx) = tokio::sync::watch::channel(std::sync::Arc::new(
                crate::interception::EntitySnapshot::default(),
            ));
            (Some(tx), Some(rx))
        } else {
            (None, None)
        };

    // E2E protection the contracts state (rlm v0.3.63) that this run cannot
    // keep refuses it here, before `create_log_dir`, like the interception
    // ruling above: a carrier play_launch cannot realize, no carrier, or no
    // library.
    crate::execution::e2e::preflight(runtime_config.e2e.as_ref(), &system_model)?;

    // Prepare directories
    debug!("Creating log directories...");
    // #0098: opt-in retention of earlier runs, before this one is created.
    let pruned = crate::util::play_log::prune_runs(
        &common.log_dir,
        runtime_config.play_log.keep_runs,
        runtime_config.play_log.max_total_mb,
    );
    if !pruned.is_empty() {
        info!(
            "play_log: removed {} earlier run(s) (play_log.keep_runs / max_total_mb), oldest {}",
            pruned.len(),
            pruned[0].display()
        );
    }
    // #0098: a large log directory is pointed out, off the startup path
    // (it walks every run).
    {
        let base = common.log_dir.clone();
        let remind_mb = runtime_config.play_log.remind_mb;
        std::thread::spawn(move || {
            if let Some(m) = crate::util::play_log::reminder(&base, remind_mb) {
                info!("{m}");
            }
        });
    }
    let log_dir = create_log_dir(&common.log_dir)?;
    let health_members = std::sync::Arc::new(std::sync::OnceLock::new());
    // The startup timeline's zero, and its milestones as the state-event
    // forwarder sees them (`health::startup`).
    let startup_book = std::sync::Arc::new(std::sync::Mutex::new(
        crate::health::startup::StartupBook::new(),
    ));
    {
        let book = startup_book.clone();
        crate::member_actor::events::set_emit_hook(move |e| book.lock().unwrap().observe(e));
    }
    // Resource trends: the monitor publishes, the Health task reads.
    let (trends_tx, trends_rx) = tokio::sync::watch::channel(std::sync::Arc::new(
        crate::monitoring::trends::ResourceSnapshot::default(),
    ));
    let resources_rx = common.is_monitoring_enabled().then(|| trends_rx.clone());
    let (startup_tx, startup_rx) = tokio::sync::watch::channel(std::sync::Arc::new(
        crate::health::startup::StartupTimeline::default(),
    ));
    debug!("Log directory created: {}", log_dir.display());
    // Issue #0023: from here on, play_launch's own account of the run lives
    // in the bundle too — everything logged before this line was buffered
    // and lands in the file first.
    crate::util::run_log::attach_or_warn(
        &log_dir,
        crate::util::run_log::RunInfo::capture(common.config.as_deref()),
    );
    // Phase 38: resolve the scheduling spec (if any) once, before spawning any
    // member. Phase 38.10: prefer delegating to the RT helper (works
    // unprivileged given `play_launch setcap`); only fall back to the
    // root-or-capped-helper privilege check. Not being root is no longer
    // grounds to hard-fail — that's the entire point of this wave.
    // Resolve the platform file through the shipping channels (Phase 41.3):
    // explicit `--sched <path>` > overlay > provider sidecar. Reuses the
    // overlay root already discovered for contracts above, so both channels
    // agree on which root is in play for this invocation.
    // Phase 43.3/47.B3 — the plan comes from the SystemModel's execution
    // layer directly (derive/override/band-validate ran at resolve time);
    // the platform-file channels (`--sched`, overlay, provider sidecar) are
    // resolve-time-only concerns now — there is no legacy record-only
    // replay path left to consult them from.
    let model_plan: Option<crate::execution::sched_plan::SchedPlan> =
        if !system_model.execution.is_empty() {
            info!("Scheduling source: SystemModel execution layer");
            Some(crate::execution::sched_plan::SchedPlan::from_model(
                &system_model,
                &common.sched_opts.target,
                common.sched_opts.sched_apply,
            )?)
        } else {
            info!("SystemModel carries no execution layer — scheduling disabled");
            None
        };
    // Health leaves real-time nodes undisturbed (`health::params::Check`).
    let real_time_nodes = common.sched_opts.sched_apply
        != crate::execution::sched_apply::SchedApplyMode::Off
        && model_plan
            .as_ref()
            .is_some_and(|p| p.real_time_nodes().next().is_some());
    tokio::spawn(crate::health::run_health_task(
        crate::health::HealthInputs {
            log_dir: log_dir.clone(),
            entities: entities_rx.clone(),
            members: health_members.clone(),
            tx: health_tx,
            startup_book: startup_book.clone(),
            startup_tx,
            trends: trends_rx,
            model: system_model.clone(),
            accepted_errors: accepted_errors.clone(),
            check_parameters: runtime_config.realtime.check_parameters,
            real_time_nodes,
            known_nodes: runtime_config.known_nodes.clone(),
            ignore: runtime_config.health_ignore.clone(),
            shutdown: shutdown_signal.clone(),
        },
    ));
    if !accepted_errors.is_empty() {
        crate::util::run_log::record_accepted_errors(accepted_errors.clone());
    }
    if selection.is_partial() {
        crate::util::run_log::record_selection(serde_json::json!({
            "only": selection.spec_only,
            "exclude": selection.spec_exclude,
            "no_deps": selection.no_deps,
            "start_none": selection.start_none,
            "kept": selection.kept.len(),
            "excluded": selection.excluded,
            "added": selection.added.iter().map(|a| &a.container).collect::<Vec<_>>(),
            "cut_inputs": selection.cut_inputs.iter().map(|c| &c.topic).collect::<Vec<_>>(),
            "warnings": selection.warnings,
        }));
    }

    let params_files_dir = log_dir.join("params_files");
    fs::create_dir(&params_files_dir)?;
    debug!("Created params_files directory");

    let node_log_dir = log_dir.join("node");
    fs::create_dir(&node_log_dir)
        .wrap_err_with(|| format!("unable to create directory {}", node_log_dir.display()))?;
    debug!("Created node log directory");

    // Phase 12: Composable nodes are now virtual members, no separate log directories needed
    let load_node_log_dir = log_dir.join("load_node");
    // Note: Directory not created since composable nodes don't have separate process logs
    debug!("Skipped load_node log directory (Phase 12: virtual members)");

    // Initialize NVML for GPU monitoring
    debug!("Initializing NVML...");
    let nvml = match nvml_wrapper::Nvml::init() {
        Ok(nvml) => {
            let device_count = nvml.device_count().unwrap_or(0);
            debug!(
                "NVML initialized successfully with {} GPU device(s)",
                device_count
            );
            Some(nvml)
        }
        Err(e) => {
            error!("Failed to initialize NVML: {}", e);
            error!("GPU monitoring will be unavailable. Ensure NVIDIA drivers are installed.");
            None
        }
    };

    // Shutdown signal already created with anchor process (Phase 4)

    // Create ONE shared ROS node for all ROS operations (service discovery, LoadNode calls, etc.)
    debug!("Creating shared ROS node and executor...");
    let want_diagnostics_node = runtime_config.diagnostics.enabled;
    let (shared_ros_node, diagnostics_ros_node) = {
        use std::sync::mpsc as std_mpsc;
        let (node_tx, node_rx) = std_mpsc::channel();
        let shutdown_rx_executor = shutdown_signal.clone();
        let shutdown_rx_diag = shutdown_signal.clone();

        // Spawn a dedicated thread for the ROS executor
        // This thread will spin the executor continuously
        let executor_thread = std::thread::Builder::new()
            .name(crate::util::self_cost::RCLRS_THREAD_NAME.to_string())
            .spawn(move || {
                use rclrs::CreateBasicExecutor;
                use tracing::{debug, error};

                debug!("Starting ROS executor thread for all ROS operations");

                // Create ROS context, executor, and node
                let context = match rclrs::Context::new(
                    vec!["play_launch".to_string()],
                    rclrs::InitOptions::default(),
                ) {
                    Ok(ctx) => ctx,
                    Err(e) => {
                        error!("Failed to create ROS context: {:#}", e);
                        return;
                    }
                };

                // Shutdown waits for this context to be finalized before it
                // signals the nodes (`util::teardown`).
                crate::util::teardown::watch_context(&context);

                let mut executor = context.create_basic_executor();
                // Unique per process: two play_launch instances in one ROS domain (e.g. an
                // Autoware stack and a scenario runner) with identical node names trip
                // Autoware's duplicated_node_checker, which gates autonomous-mode
                // availability through the diagnostic graph.
                let node_name = format!("play_launch_{}", std::process::id());
                let node = match executor.create_node(node_name.as_str()) {
                    Ok(n) => Arc::new(n),
                    Err(e) => {
                        error!("Failed to create ROS node: {:#}", e);
                        return;
                    }
                };

                // `/diagnostics` gets its own executor on this context: its own
                // wait set, spun on its own thread. Every wakeup of an rclrs wait
                // set runs `rcl_wait` over every entity in it and re-registers
                // them all, and the shared node holds a client or subscription per
                // container and lifecycle node. At Autoware's ~250 diagnostics
                // messages a second that was 250 walks of the whole set, on the
                // thread every other ROS callback shares. Same context, so the same
                // DDS participant: no extra discovery.
                let diagnostics_node = if want_diagnostics_node {
                    let mut diag_executor = context.create_basic_executor();
                    let diag_name = format!("play_launch_{}_diagnostics", std::process::id());
                    match diag_executor.create_node(diag_name.as_str()) {
                        Ok(n) => {
                            let spawned = std::thread::Builder::new()
                                .name(crate::util::self_cost::RCLRS_DIAG_THREAD_NAME.to_string())
                                .spawn(move || {
                                    loop {
                                        if shutdown_rx_diag.has_changed().is_ok()
                                            && *shutdown_rx_diag.borrow()
                                        {
                                            break;
                                        }
                                        diag_executor.spin(
                                            rclrs::SpinOptions::new()
                                                .timeout(EXECUTOR_SPIN_TIMEOUT),
                                        );
                                    }
                                });
                            match spawned {
                                Ok(_) => Some(Arc::new(n)),
                                Err(e) => {
                                    error!("Failed to spawn the diagnostics executor thread: {e}");
                                    None
                                }
                            }
                        }
                        Err(e) => {
                            error!("Failed to create the diagnostics ROS node: {:#}", e);
                            None
                        }
                    }
                } else {
                    None
                };

                // Send node back to main thread
                if node_tx.send((node, diagnostics_node)).is_err() {
                    error!("Failed to send node to main thread");
                    return;
                }

                debug!("ROS executor thread: node created, starting spin loop");

                // Spin the executor until shutdown
                loop {
                    // Check for shutdown signal (non-blocking)
                    if shutdown_rx_executor.has_changed().is_ok() && *shutdown_rx_executor.borrow()
                    {
                        debug!("ROS executor thread received shutdown signal");
                        break;
                    }

                    // Spin with timeout (waits up to 50ms for work, processes it, then returns)
                    // This allows ROS to process messages during the wait, unlike sleep()
                    executor.spin(rclrs::SpinOptions::new().timeout(EXECUTOR_SPIN_TIMEOUT));
                }

                debug!("ROS executor thread shutting down");
            })
            .expect("spawn the rclrs executor thread");

        // Detach the executor thread — dropping a JoinHandle does not join.
        // The thread will run until the shutdown signal is received.
        drop(executor_thread);

        // Wait for the node to be created
        match node_rx.recv() {
            Ok((node, diagnostics_node)) => {
                debug!("Shared ROS node created: /play_launch");
                (Some(node), diagnostics_node)
            }
            Err(e) => {
                error!("Failed to receive node from executor thread: {:#}", e);
                error!("ROS operations (service discovery, LoadNode) will not be available");
                (None, None)
            }
        }
    };

    // Initialize monitoring if enabled (now using async tokio task!)
    debug!("Initializing monitoring and process registry...");
    let process_registry = Arc::new(Mutex::new(HashMap::<u32, PathBuf>::new()));

    // Create metrics broadcaster (shared between monitoring task and web UI)
    let metrics_broadcaster: Option<Arc<web::SystemMetricsBroadcaster>> =
        if runtime_config.monitoring.enabled {
            Some(Arc::new(web::SystemMetricsBroadcaster::new()))
        } else {
            None
        };

    let monitor_task = if runtime_config.monitoring.enabled {
        let monitor_config = MonitorConfig {
            sample_interval_ms: runtime_config.monitoring.sample_interval_ms,
        };

        if is_verbose() {
            info!(
                "Resource monitoring enabled (interval: {}ms)",
                runtime_config.monitoring.sample_interval_ms
            );
        } else {
            debug!(
                "Resource monitoring enabled (interval: {}ms)",
                runtime_config.monitoring.sample_interval_ms
            );
        }

        // Spawn async monitoring task (tokio task, not thread!)
        let task = tokio::spawn(crate::monitoring::resource_monitor::run_monitoring_task(
            monitor_config,
            log_dir.clone(),
            process_registry.clone(),
            nvml,
            shutdown_signal.clone(),
            metrics_broadcaster.clone(),
            cgroup_root.clone(),
            Some(trends_tx),
        ));

        Some(task)
    } else {
        debug!("Resource monitoring disabled");
        None
    };
    debug!("Monitoring initialization complete");

    // Initialize diagnostic monitoring if enabled
    debug!("Initializing diagnostic monitoring...");
    let diagnostic_registry = Arc::new(crate::diagnostics::DiagnosticRegistry::new(
        match runtime_config.diagnostics.stale_after_ms {
            0 => None,
            ms => Some(std::time::Duration::from_millis(ms)),
        },
    ));
    let _diagnostic_task = if runtime_config.diagnostics.enabled && shared_ros_node.is_some() {
        if is_verbose() {
            info!(
                "Diagnostic monitoring enabled (topics: {:?})",
                runtime_config.diagnostics.topics
            );
        } else {
            debug!(
                "Diagnostic monitoring enabled (topics: {:?})",
                runtime_config.diagnostics.topics
            );
        }

        // Spawn async diagnostic monitoring task
        let task = tokio::spawn(crate::diagnostics::run_diagnostic_task(
            runtime_config.diagnostics.clone(),
            // Its own node and executor when that was created; the shared one
            // otherwise, which works and costs what it used to.
            diagnostics_ros_node
                .clone()
                .unwrap_or_else(|| shared_ros_node.clone().unwrap()),
            log_dir.clone(),
            diagnostic_registry.clone(),
            shutdown_signal.clone(),
        ));

        Some(task)
    } else {
        if runtime_config.diagnostics.enabled && shared_ros_node.is_none() {
            warn!("Diagnostic monitoring enabled but ROS node unavailable - diagnostics disabled");
        } else {
            debug!("Diagnostic monitoring disabled");
        }
        None
    };
    // The task holds its own copy and lets go of it at shutdown.
    drop(diagnostics_ros_node);
    debug!("Diagnostic monitoring initialization complete");

    // Start ROS service discovery task if enabled (default: true) (Phase 2: async task)
    let service_discovery_task = if runtime_config.container_readiness.wait_for_service_ready {
        debug!("Starting ROS service discovery task...");

        // Spawn async service discovery task (tokio task, not thread!)
        // Pass the shared ROS node for service discovery
        let (task, handle) = crate::ros::container_readiness::spawn_service_discovery_task(
            shared_ros_node.clone(),
            shutdown_signal.clone(),
        );

        // Store handle in global
        SERVICE_DISCOVERY_HANDLE
            .set(handle)
            .expect("SERVICE_DISCOVERY_HANDLE already set");

        debug!("ROS service discovery task started successfully");
        Some(task)
    } else {
        info!(
            "Service readiness checking disabled (set container_readiness.wait_for_service_ready: true in config to enable)"
        );
        None
    };

    // Issue #0062: per-composable scheduling needs `isolated` (one process per
    // composable). `observable` became the default in 0.15, and `strict` then
    // refused every launch whose composables carry a task, for a mode the user
    // never chose. Strict means "deliver the plan or do not start", and
    // isolated is the mode that can deliver it, so when the mode was not given
    // and the plan needs it, use it and say so. An explicit
    // `--container-mode` is never overridden: strict still refuses below.
    let container_mode = effective_container_mode(
        common.containers.container_mode,
        common.sched_opts.sched_apply,
        crate::cli::options::container_mode_given_explicitly(),
        model_plan.as_ref(),
        &system_model,
    );
    // #49: which composables get a process of their own, decided once for
    // the spawn and every check below.
    let composable_processes = {
        let configured =
            crate::execution::isolation::Isolation::new(container_mode, &runtime_config.isolation)?
                .composable_processes();
        let recorded = ros_launch_resolve::ros::composable_processes::ComposableProcesses::recorded(
            &system_model,
        );
        crate::execution::isolation::reconcile(
            &system_model,
            container_mode,
            configured,
            recorded,
            runtime_config.isolation.is_empty(),
            crate::cli::options::container_mode_given_explicitly(),
        )
    };

    // Prepare node and container execution contexts. Phase 46.3b/47.B3: the
    // spawn context (argv/env/params-files/LoadNode requests) is built from
    // the model's `structure.nodes` — the SystemModel is the sole spawn
    // source now. Everything downstream (interception injection, actor
    // spawn, metadata) is source-agnostic. (`run`'s single-node path still
    // uses the LaunchDump-sourced `prepare_node_contexts`.)
    debug!("Preparing node execution contexts...");
    info!("Spawn source: SystemModel (structure.nodes)");
    // Phase 89 D1: said before anything spawns, and kept on the Health page.
    for split in crate::health::discovery::dds_env_splits(&system_model) {
        warn!("dds-env-split: {}", split.message());
    }
    // play_launch #249: a plan is for the middleware it was made with.
    if model_plan
        .as_ref()
        .is_some_and(|p| p.real_time_nodes().next().is_some())
    {
        use ros_launch_resolve::ros::middleware_env::differences;
        for found in differences(&system_model, |v| std::env::var(v).ok()) {
            warn!("middleware-env-differs: {found}");
        }
    }
    // play_launch #245: the same rule as `check`, on the plan applied here and
    // in the environment the nodes inherit. Strict means the plan or no start,
    // and priorities that a shared lock inverts are not the plan. A
    // best-effort peer stays a warning: no plan of ours removes it.
    for found in model_plan
        .iter()
        .flat_map(|plan| plan.shared_memory_inversions(&system_model, &composable_processes))
    {
        use ros_launch_resolve::ros::shm_inversion::{Inversion, RULE};
        let strict =
            common.sched_opts.sched_apply == crate::execution::sched_apply::SchedApplyMode::Strict;
        if strict && matches!(found, Inversion::SameCpu { .. }) {
            eyre::bail!(
                "--sched-apply strict: {RULE}: {}. Or start with --sched-apply warn",
                found.message()
            );
        }
        warn!("{RULE}: {}", found.message());
    }
    // #265: a warning also under strict. Every priority is as planned, and a
    // contract may accept the wait (`deviations:`), which a model does not say.
    for found in model_plan
        .iter()
        .flat_map(|plan| plan.servers_below_clients(&system_model, &composable_processes))
    {
        use ros_launch_resolve::ros::server_below_client::RULE;
        warn!("{RULE}: {}", found.message());
    }
    let mut pure_node_contexts = prepare_node_contexts_from_model(
        &system_model,
        &node_log_dir,
        cgroups.as_ref(),
        cgroup_limits.as_ref(),
    )?;

    debug!("Preparing container execution contexts...");
    let mut container_contexts = prepare_container_contexts_from_model(
        &system_model,
        &node_log_dir,
        container_mode,
        &composable_processes,
        cgroups.as_ref(),
        cgroup_limits.as_ref(),
    )?;
    // play_launch #105: a run that records events records its timer
    // callbacks too, in every process, so `measure` can cost a
    // timer-triggered path. About 0.5 us per callback boundary (W2); only
    // when recording starts with the run, since a process reads the switch
    // once, when it starts.
    if runtime_config.interception.events && interception_decision.enabled() {
        use crate::interception::jobs;
        for ctx in &mut pure_node_contexts {
            ctx.cmdline.env.insert(jobs::ENV.into(), "1".into());
        }
        for ctx in &mut container_contexts {
            ctx.node_context
                .cmdline
                .env
                .insert(jobs::ENV.into(), "1".into());
        }
    }

    // Prepare LoadNode request execution contexts
    let ComposableNodeContextSet {
        mut load_node_contexts,
    } = prepare_composable_node_contexts_from_model(
        &system_model,
        &load_node_log_dir,
        &composable_processes,
    )?;
    // #49: each isolated composable's own cgroup leaf, beside its container.
    crate::execution::isolation::composable_leaves(
        &container_contexts,
        &mut load_node_contexts,
        &composable_processes,
        cgroup_limits.as_ref(),
    );

    // Phase 36.7: write the topic-FQN allowlist file when
    // `--block-unauthorized-endpoints` is set. Children's
    // `rcl_publisher_init` and `rcl_subscription_init` hooks refuse
    // topics not in this file.
    // Safety gate: since 40.2 the manifest index is ALWAYS built (provider
    // channel is on by default), so `is_some()` no longer means "a contract
    // source was configured". An EMPTY index must not produce an empty
    // allowlist — that would block every rcl endpoint in every child. Blocking
    // enforcement only engages when at least one authorized topic exists.
    let has_authorized_topics = !contract_view.is_empty();
    let allowlist_file: Option<std::path::PathBuf> =
        if common.contract_opts.block_unauthorized_endpoints && has_authorized_topics {
            let view = &contract_view;
            let path = log_dir.join("expected_graph.txt");
            let mut contents = String::with_capacity(view.topics.len() * 32);
            contents
                .push_str("# Phase 36.7 allowlist — every topic FQN authorized in this launch\n");
            for fqn in view.topics.keys() {
                contents.push_str(fqn);
                contents.push('\n');
            }
            for fqn in &view.externals {
                contents.push_str(fqn);
                contents.push('\n');
            }
            std::fs::write(&path, contents).wrap_err("write allowlist file")?;
            info!(
                "Blocking enforcement: allowlist written to {} ({} topics + {} externals)",
                path.display(),
                view.topics.len(),
                view.externals.len()
            );
            Some(path)
        } else {
            if common.contract_opts.block_unauthorized_endpoints {
                warn!(
                    "--block-unauthorized-endpoints requested but no contract declares any \
                     topic (no overlay or provider contract resolved) — blocking \
                     enforcement DISABLED; an empty allowlist would block every endpoint"
                );
            }
            None
        };

    // Setup interception if enabled (Phase 29)
    let mut interception_consumers: Vec<crate::interception::ChildConsumer> = Vec::new();
    let _interception_so_path = if interception_decision.enabled() {
        match crate::interception::find_interception_so() {
            Some(so_path) => {
                info!("Interception enabled (so: {})", so_path.display());
                let identity_path = interception_identity_path(&log_dir);
                // Inject LD_PRELOAD + fd env vars into each pure node
                for ctx in &mut pure_node_contexts {
                    let node_name = interception_node_name(
                        ctx.model_fqn.as_deref(),
                        ctx.record.name.as_deref(),
                        ctx.record.exec_name.as_deref(),
                    );
                    match crate::interception::setup_child_interception(
                        &node_name,
                        &mut ctx.cmdline.env,
                        &so_path,
                        &runtime_config.interception,
                        allowlist_file.as_deref(),
                        identity_path.as_deref(),
                    ) {
                        Ok(consumer) => interception_consumers.push(consumer),
                        Err(e) => warn!("Interception setup failed for node: {:#}", e),
                    }
                }
                // Inject into each container
                for ctx in &mut container_contexts {
                    let node_name = interception_node_name(
                        ctx.node_context.model_fqn.as_deref(),
                        ctx.node_context.record.name.as_deref(),
                        ctx.node_context.record.exec_name.as_deref(),
                    );
                    match crate::interception::setup_child_interception(
                        &node_name,
                        &mut ctx.node_context.cmdline.env,
                        &so_path,
                        &runtime_config.interception,
                        allowlist_file.as_deref(),
                        identity_path.as_deref(),
                    ) {
                        Ok(consumer) => interception_consumers.push(consumer),
                        Err(e) => warn!("Interception setup failed for container: {:#}", e),
                    }
                }
                debug!(
                    "Interception: {} consumers created",
                    interception_consumers.len()
                );
                Some(so_path)
            }
            None => {
                warn!(
                    "Interception enabled but libplay_launch_interception.so not found -- \
                     disabling; no runtime rule (--enforce-rules) can fire on this run"
                );
                None
            }
        }
    } else {
        None
    };

    // E2E protection (`execution::e2e`). After the interceptor, so the
    // library is second in LD_PRELOAD and its companions stay out of the
    // interceptor's view.
    // The contracts' protected topics (rlm v0.3.63) join the section's.
    let e2e =
        crate::execution::e2e::with_model(runtime_config.e2e.clone(), &system_model, &log_dir)?;
    if let Some(e2e) = &e2e {
        for ctx in &mut pure_node_contexts {
            crate::execution::e2e::inject(&mut ctx.cmdline.env, e2e);
        }
        for ctx in &mut container_contexts {
            crate::execution::e2e::inject(&mut ctx.node_context.cmdline.env, e2e);
        }
        info!(
            "E2E: {} topic(s) protected by {} ({})",
            e2e.topics,
            e2e.library.display(),
            e2e.config.display()
        );
    }

    // `interception.locks` measures only the real-time processes, through
    // interception; a configured measurement that has none to measure is
    // said so, never dropped in silence.
    if runtime_config.interception.locks != crate::cli::config::LockHolds::Off {
        let why = if !model_plan
            .as_ref()
            .is_some_and(|p| p.real_time_nodes().next().is_some())
        {
            Some("the plan has no real-time node (give one with --sched)")
        } else if common.sched_opts.sched_apply
            == crate::execution::sched_apply::SchedApplyMode::Off
        {
            Some("--sched-apply is off")
        } else if interception_consumers.is_empty() {
            Some("interception is off")
        } else {
            None
        };
        if let Some(why) = why {
            warn!("interception.locks measures nothing in this run: {why}");
        }
    }
    let (sched_plan, sched_helper, sched_helper_join) = if let Some(mut plan) = model_plan {
        // Phase 44.4 §4: chain-member composable nodes co-located in a
        // non-isolated container can't receive distinct priorities —
        // best-effort warning, computed here (not at `check` time) since
        // `--container-mode` is a runtime replay flag.
        //
        // Issue #0035 / phase 80: on THIS path it can never fire. The plan
        // comes from `SchedPlan::from_model`, which leaves
        // `chain_member_nodes` empty by its own doc comment, and since 47.B3
        // that is the only plan source `up` has — so the loop below walks an
        // empty set on every user path. (An older comment here claimed both
        // sources carry their chain membership "directly now"; the model one
        // does not, and never has.) It is kept because
        // `SchedPlan::build` still populates the set for any caller that has
        // one, and because it answers a different question from the walk that
        // follows it: distinct priorities WITHIN a chain, rather than a
        // priority being applied at all.
        for msg in crate::execution::sched_plan::chain_colocation_warnings_for_plan(
            &launch_dump,
            container_mode,
            &composable_processes,
            &plan,
        ) {
            tracing::warn!("{msg}");
            plan.warnings.push(msg);
        }

        // Phase 80 (issue #0035) — decide BEFORE spawning whether the
        // container mode in force can apply the tasks the model binds to
        // composables. Under `observable`/`stock`/`clone-vm` a composable is
        // a thread pool inside the container's process, so the LOADED handler
        // is handed pid 0 and correctly declines to apply; it used to decline
        // in silence, leaving `--explain` promising a priority that
        // `ps -eLo tid,cls,rtprio` would never show. `--container-mode` is
        // fixed on the command line, so the decision is knowable here, once
        // per composable, rather than a message per LOADED event interleaved
        // with startup after the fact.
        let unapplied = crate::execution::sched_plan::composable_tasks_not_applied(
            &plan,
            container_mode,
            &composable_processes,
            &load_node_contexts
                .iter()
                .map(|ctx| {
                    let fqn = ctx.model_fqn.clone().unwrap_or_else(|| {
                        ros_launch_resolve::ros::sched_loader::fqn_for(
                            &launch_dump,
                            Some(&ctx.record.namespace),
                            &ctx.record.node_name,
                            ctx.record.scope,
                        )
                    });
                    (fqn, ctx.record.target_container_name.clone())
                })
                .collect::<Vec<_>>(),
            &container_contexts
                .iter()
                .filter_map(|ctx| ctx.node_context.model_fqn.clone())
                .collect::<Vec<_>>(),
        );
        if common.sched_opts.sched_apply != crate::execution::sched_apply::SchedApplyMode::Off
            && !unapplied.is_empty()
        {
            // Strict refuses at the start boundary, the way a missing
            // CAP_SYS_NICE does below — before a single node is spawned,
            // because the run cannot deliver the scheduling it was asked for
            // and finding that out node by node is worse than not starting.
            if common.sched_opts.sched_apply
                == crate::execution::sched_apply::SchedApplyMode::Strict
            {
                let lines: Vec<String> = unapplied.iter().map(|u| u.message()).collect();
                eyre::bail!(
                    "--sched-apply strict: {} composable task(s) cannot be applied under \
                     --container-mode {}:\n  {}",
                    unapplied.len(),
                    crate::execution::sched_plan::container_mode_flag(container_mode),
                    lines.join("\n  ")
                );
            }
            for u in &unapplied {
                let msg = u.message();
                tracing::warn!("{msg}");
                plan.warnings.push(msg);
            }
        }
        // Recorded whenever a plan exists, empty set included: absent means
        // the question was never asked, `[]` means it was asked and the
        // answer was none. `play_launch measure` reads this to avoid
        // attributing a priority that was never set on any thread.
        match serde_json::to_value(&unapplied) {
            Ok(v) => crate::util::run_log::record_sched_unapplied(v),
            Err(e) => tracing::warn!("could not record the unapplied scheduling set: {e}"),
        }

        let (sched_helper, sched_helper_join) = if common.sched_opts.sched_apply
            != crate::execution::sched_apply::SchedApplyMode::Off
        {
            // Privilege is about whether the apply can SUCCEED, which is
            // independent of whether the helper process starts: a helper
            // that spawns fine but lacks CAP_SYS_NICE is useless (every
            // apply would EPERM). So check first, then spawn.
            // Issue #0015 — one report, naming WHY the capability is absent.
            // "never granted" and "granted, then the helper was rebuilt" are
            // different situations and used to print the same sentence.
            if let Some(msg) = crate::commands::capabilities::rt_privilege_report() {
                if common.sched_opts.sched_apply
                    == crate::execution::sched_apply::SchedApplyMode::Strict
                {
                    eyre::bail!("{msg}");
                }
                tracing::warn!("{msg}\n  Scheduling will NOT be applied.");
            }

            match crate::execution::rt_helper_client::SchedHelper::spawn().await {
                Ok((helper, join)) => (Some(helper), Some(join)),
                Err(e) => {
                    // Without the helper, only root can apply (direct
                    // fallback). If privilege depended on the capped
                    // helper, a spawn failure means scheduling CANNOT be
                    // applied — Strict must abort at this boundary, not
                    // degrade into per-node EPERMs mid-run.
                    if crate::execution::sched_apply::has_sched_privilege() {
                        tracing::debug!("RT helper unavailable ({e:#}); applying directly as root");
                    } else {
                        let msg = format!(
                            "scheduling: RT helper failed to start ({e:#}); cannot apply without root"
                        );
                        if common.sched_opts.sched_apply
                            == crate::execution::sched_apply::SchedApplyMode::Strict
                        {
                            eyre::bail!("{msg}");
                        }
                        tracing::warn!("{msg}; scheduling will not be applied");
                    }
                    (None, None)
                }
            }
        } else {
            (None, None)
        };

        if common.sched_opts.sched_apply != crate::execution::sched_apply::SchedApplyMode::Off
            && plan.real_time_nodes().next().is_some()
        {
            use crate::execution::{cpu_watch, host_model, memory_lock::MemoryLock, sched_audit};
            let lock = MemoryLock::new(runtime_config.realtime.lock_memory, &plan);
            match &lock {
                Ok(lock) => {
                    for ctx in &mut pure_node_contexts {
                        lock.inject_node(ctx.model_fqn.as_deref(), &mut ctx.cmdline.env);
                    }
                    for ctx in &mut container_contexts {
                        let Some(fqn) = ctx.node_context.model_fqn.clone() else {
                            continue;
                        };
                        let members = load_node_contexts
                            .iter()
                            .filter(|l| l.record.target_container_name == fqn)
                            .filter_map(|l| l.model_fqn.as_deref())
                            .chain([fqn.as_str()]);
                        lock.inject_container(members, &mut ctx.node_context.cmdline.env);
                    }
                }
                Err(why) => warn!("Real-time nodes run without locked memory: {why}"),
            }
            {
                use crate::execution::callback_order;
                // Each target container decided once.
                let forking: HashMap<&str, bool> = load_node_contexts
                    .iter()
                    .map(|l| l.record.target_container_name.as_str())
                    .collect::<std::collections::BTreeSet<_>>()
                    .into_iter()
                    .map(|t| {
                        let forks = crate::execution::isolation::target_forks(
                            &system_model,
                            t,
                            &composable_processes,
                        );
                        (t, forks)
                    })
                    .collect();
                let composables = load_node_contexts.iter().filter_map(|l| {
                    let fqn = l.model_fqn.as_deref()?;
                    let target = l.record.target_container_name.as_str();
                    let runs = if composable_processes.own_process(fqn) {
                        callback_order::Runs::Process
                    } else if forking.get(target).copied().unwrap_or(false) {
                        callback_order::Runs::ThreadOfForking
                    } else {
                        callback_order::Runs::Thread
                    };
                    Some((fqn, target, runs))
                });
                let order = callback_order::write(
                    runtime_config.realtime.executor,
                    &system_model,
                    &plan,
                    composables,
                    container_mode,
                    &log_dir,
                )?;
                if let Some(path) = order {
                    info!(
                        "Real-time composables run their most urgent ready callback first ({})",
                        path.display()
                    );
                    for ctx in &mut container_contexts {
                        let env = &mut ctx.node_context.cmdline.env;
                        env.insert(callback_order::ENV.into(), path.display().to_string());
                    }
                }
            }
            // Only the real-time processes pay for reading their callbacks.
            if !interception_consumers.is_empty() {
                use crate::interception::jobs;
                let mut expected: std::collections::HashMap<_, _> = plan
                    .real_time_nodes()
                    .map(|(fqn, _)| (fqn.to_string(), plan.budget_ns(fqn)))
                    .collect();
                // A real-time container's thread runs its composables, each
                // with an execution time of its own.
                // #49: a composable with a process of its own is not on it.
                if container_mode == crate::cli::options::ContainerMode::Observable {
                    let inside: Vec<_> = load_node_contexts
                        .iter()
                        .filter(|l| expected.contains_key(&l.record.target_container_name))
                        .filter(|l| {
                            !l.model_fqn
                                .as_deref()
                                .is_some_and(|f| composable_processes.own_process(f))
                        })
                        .filter_map(|l| l.model_fqn.clone())
                        .map(|fqn| (fqn.clone(), plan.budget_ns(&fqn)))
                        .collect();
                    expected.extend(inside);
                }
                let real_time = |fqn: Option<&str>| fqn.is_some_and(|f| expected.contains_key(f));
                // #124: how long the middleware holds its locks, only where
                // asked, since every lock and unlock then costs more.
                let locks = match runtime_config.interception.locks {
                    crate::cli::config::LockHolds::Off => None,
                    crate::cli::config::LockHolds::Wall => Some("1"),
                    crate::cli::config::LockHolds::Cpu => Some("cpu"),
                };
                // The wrappers live in a library of their own, preloaded only
                // here, so no other process has pthread's calls interposed.
                let locks = match locks {
                    None => None,
                    Some(mode) => Some((mode, crate::interception::locks::preload_library()?)),
                };
                let mark = |env: &mut std::collections::HashMap<String, String>| {
                    env.insert(jobs::ENV.into(), "1".into());
                    if let Some((mode, lib)) = &locks {
                        let lib = lib.display().to_string();
                        let preload = match env.get("LD_PRELOAD") {
                            Some(existing) if !existing.is_empty() => format!("{existing}:{lib}"),
                            _ => lib,
                        };
                        env.insert("LD_PRELOAD".into(), preload);
                        env.insert(crate::interception::locks::ENV.into(), (*mode).into());
                    }
                };
                for ctx in &mut pure_node_contexts {
                    if real_time(ctx.model_fqn.as_deref()) {
                        mark(&mut ctx.cmdline.env);
                    }
                }
                for ctx in &mut container_contexts {
                    let fqn = ctx.node_context.model_fqn.clone();
                    let has_one = real_time(fqn.as_deref())
                        || load_node_contexts.iter().any(|l| {
                            Some(&l.record.target_container_name) == fqn.as_ref()
                                && real_time(l.model_fqn.as_deref())
                        });
                    if has_one {
                        mark(&mut ctx.node_context.cmdline.env);
                    }
                }
                // What a run publishes there releases one of them (#393).
                let topics = system_model.structure.topics.iter();
                let releasing = topics
                    .filter(|(_, t)| {
                        t.subscribers.iter().any(|r| {
                            r.rsplit_once('/')
                                .is_some_and(|(node, _)| expected.contains_key(node))
                        })
                    })
                    .map(|(name, _)| name.clone())
                    .collect();
                jobs::expect(expected, releasing);
            }
            let host = host_model::probe();
            let weak = host.weaknesses(plan.real_time_cpus().as_ref(), lock.is_ok());
            match serde_json::to_string_pretty(&serde_json::json!({
                "host": host,
                "weaknesses": weak,
            })) {
                Ok(text) => {
                    if let Err(e) = fs::write(log_dir.join(host_model::FILE_NAME), text) {
                        warn!("could not write {}: {e}", host_model::FILE_NAME);
                    }
                }
                Err(e) => warn!("could not record the host model: {e}"),
            }
            if !weak.is_empty() {
                warn!(
                    "This host weakens the real-time plan in {} way(s): {}. Details: \
                     `play_launch verify`, the Health page, or {}",
                    weak.len(),
                    weak.iter()
                        .map(|w| w.premise)
                        .collect::<Vec<_>>()
                        .join(", "),
                    host_model::FILE_NAME
                );
            }
            sched_audit::set_host_weaknesses(weak);
            sched_audit::set_host_reads(crate::health::premises::HostReads::of(&host));
            sched_audit::set_host_context(plan.real_time_cpus(), lock.is_ok());
            // A composable with a process of its own (`isolated`, or
            // `container.isolation`, #49) is a process its container starts.
            let own_process: Vec<(&str, &str)> = load_node_contexts
                .iter()
                .filter_map(|l| {
                    let fqn = l.model_fqn.as_deref()?;
                    composable_processes
                        .own_process(fqn)
                        .then_some((fqn, l.record.target_container_name.as_str()))
                })
                .collect();
            match crate::execution::partition::start(
                runtime_config.realtime.partition_cpus,
                &plan,
                &own_process,
                !runtime_config.cgroups.limits.is_empty(),
            )
            .await
            {
                Ok(Some(cpus)) => {
                    info!("CPUs {cpus} are kept for the real-time nodes");
                    let containers = container_contexts.iter_mut().map(|c| &mut c.node_context);
                    for ctx in pure_node_contexts.iter_mut().chain(containers) {
                        let task = ctx.model_fqn.as_deref().and_then(|fqn| plan.for_fqn(fqn));
                        ctx.cmdline.cpus = task.and_then(|t| t.cpus.clone());
                    }
                }
                Ok(None) => {}
                Err(why) => {
                    warn!("Other programs are not kept off the real-time CPUs: {why}")
                }
            }
            // Without a CPU list the nodes may run anywhere, so no thread is
            // foreign to a CPU of theirs.
            if runtime_config.realtime.watch_cpus != cpu_watch::WatchCpus::Off
                && let Some(cpus) = plan.real_time_cpus()
            {
                match cpu_watch::start(&cpus, log_dir.clone()).await {
                    Ok(()) => debug!("watching CPUs {cpus:?} for unplanned threads"),
                    // The helper holds its capabilities, so watching was
                    // meant: a refusal is a warning and a Health issue, never
                    // a run that looks watched (#229).
                    Err(e) if e.asked => warn!(
                        "The real-time CPUs are not watched for unplanned threads: {}",
                        e.why
                    ),
                    Err(e) => info!(
                        "The real-time CPUs are not watched for unplanned threads: {}. \
                         `play_launch setcap --watch-cpus` allows it",
                        e.why
                    ),
                }
            }
        }

        (
            Some(std::sync::Arc::new(plan)),
            sched_helper,
            sched_helper_join,
        )
    } else {
        (None, None, None)
    };

    // Create MemberCoordinatorBuilder for collecting member definitions
    debug!("Creating MemberCoordinatorBuilder...");
    let mut builder = crate::member_actor::MemberCoordinatorBuilder::new();

    // Phase 52.2: LoadNode-path timings — config section + CLI overrides.
    let load_timings = {
        let mut settings = runtime_config.composable_node_loading.clone();
        if let Some(secs) = common.containers.load_total_budget {
            settings.load_total_budget_secs = secs;
        }
        if let Some(secs) = common.containers.load_node_timeout {
            settings.load_node_timeout_millis = secs * 1000;
        }
        if let Some(mode) = common.containers.composable_respawn {
            settings.composable_respawn = mode;
        }
        // `--disable-respawn` means NO automatic respawn, composables included.
        if common.containers.disable_respawn {
            settings.composable_respawn = crate::cli::config::ComposableRespawn::Off;
        }
        // A composable crash is a process of its own exiting only where it
        // has one (`isolated`, or `container.isolation`, #49). Elsewhere it
        // takes its container down with it, so there is no composable to
        // reload: the container's own `respawn` is what recovers. Asked for
        // and unable to act, it says so rather than doing nothing in silence
        // (observable became the default in 0.15).
        if settings.composable_respawn != crate::cli::config::ComposableRespawn::Off
            && composable_processes.none()
        {
            warn!(
                "composable respawn ({:?}) has no effect under --container-mode {}: a \
                 composable shares its container's process, so a crash ends the container. \
                 Use respawn=\"true\" on the container, or --container-mode isolated.",
                settings.composable_respawn,
                crate::execution::sched_plan::container_mode_flag(container_mode),
            );
        } else if settings.composable_respawn != crate::cli::config::ComposableRespawn::Off
            && !composable_processes.all()
        {
            // #49: only the composables with a process of their own can be
            // reloaded after a crash; a thread's crash ends its container.
            info!(
                "composable respawn ({:?}) applies to the composables container.isolation \
                 gives a process of their own; a thread composable's crash ends its \
                 container, which its own respawn recovers",
                settings.composable_respawn,
            );
        }
        crate::member_actor::container_actor::LoadTimings::from_settings(&settings)
    };
    info!(
        "Load timings: first_call={}s retry={}s attempts={} busy_budget={}s verify_poll={}s warmup={}ms",
        load_timings.service_call_timeout.as_secs(),
        load_timings.retry_timeout.as_secs(),
        load_timings.max_attempts,
        load_timings.total_budget.as_secs(),
        load_timings.verify_poll_interval.as_secs(),
        load_timings.warmup.as_millis(),
    );
    builder.set_load_timings(load_timings);

    // Print summary of nodes to spawn
    let num_pure_nodes = pure_node_contexts.len();
    let num_containers = container_contexts.len();
    let num_composable_nodes = load_node_contexts.len();
    info!(
        "Spawning {} nodes ({} pure nodes, {} containers, {} composable nodes)",
        num_pure_nodes + num_containers + num_composable_nodes,
        num_pure_nodes,
        num_containers,
        num_composable_nodes
    );

    // Phase 61: report what `isolated` costs on this machine — as a fact, not
    // as advice to turn it off.
    //
    // `--container-mode isolated` fork+execs every composable
    // into its own process. Measured on a 12-core AGX Orin bringing up a
    // 44-node / 16-container / 84-composable launch, that is 144 processes
    // against 60 and 10.2 of 12 cores against 3.9 during startup.
    //
    // That cost is not waste: it is the documented price of fault isolation
    // (docs/design/container-isolation.md). Only a process boundary can
    // contain a SIGSEGV — inside a container one segfaulting composable takes
    // down every node sharing it, 3-10 of them in Autoware — and `memory`
    // cgroups, `oom_score_adj` and `kill(pid)` are all process-granular too,
    // so the per-node OOM bias this phase added only works per-node under
    // `isolated`. Dropping to `observable` also gives up intra-process
    // zero-copy IPC, which the same document puts at ~1-5 ms per pipeline
    // stage for LiDAR/camera paths.
    //
    // So this warns about a real cost the operator may not have priced, and
    // names the alternative together with what it forfeits. It is emphatically
    // not an automatic downgrade: on a vehicle, trading crash containment for
    // CPU is a safety decision that belongs to the integrator.
    // #49: the composables the run forks, and the advice that fits how it
    // came to fork them: under `isolated` with no policy, name the ones that
    // need a process (`container.isolation`), not a mode flip that drops
    // isolation for all of them.
    let forked = load_node_contexts
        .iter()
        .filter(|l| {
            l.model_fqn
                .as_deref()
                .is_some_and(|f| composable_processes.own_process(f))
        })
        .count();
    let ncpu = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1);
    if let Some(advice) = isolation_cost_advice(forked, ncpu, composable_processes.all()) {
        warn!("{advice}");
    }

    // Phase 61 W2: resolve the startup order before any actor is built, so
    // each one is told its stage at construction. Keyed by model FQN, which is
    // the one name both the model and the ROS graph agree on.
    let stage_assignment = {
        let groups =
            crate::execution::startup_order::compile_groups(&runtime_config.startup.order)?;
        let a = crate::execution::startup_order::StageAssignment::resolve(
            &system_model,
            &groups,
            runtime_config.startup.defer_sources,
        );
        if a.is_staged() {
            for stage in 0..a.stage_count() as u32 {
                let n = if stage == 0 {
                    // Stage 0 is "everything not mentioned", so it is counted
                    // by subtraction rather than by lookup.
                    system_model.structure.nodes.len() - a.members_of_any_later_stage()
                } else {
                    a.members_of(stage).len()
                };
                info!(
                    "Startup order: stage {stage} '{}' — {n} member(s)",
                    a.stage_name(stage)
                );
            }
        }
        std::sync::Arc::new(a)
    };

    // Phase 61: one admission controller for the whole run, shared by every
    // actor. Built here rather than per-actor because the quantity it bounds —
    // how much of this machine is busy starting things — is global.
    let startup_governor = {
        // The load cap exists to protect a container that handles LoadNode ON
        // ITS EXECUTOR, where the requests serialise and flooding one is the
        // documented failure (`tests/fixtures/sequential_loading`: "Container
        // serializes all LoadNode requests"). That is `stock` and
        // `observable`.
        //
        // `isolated` is a different machine entirely: it answers immediately
        // with a pre-assigned id ("Respond immediately — node is not yet
        // spawned") and does the work on its own spawn-worker pool, so a
        // global cap on IN-FLIGHT CALLS bounds nothing that costs anything —
        // the calls all return in milliseconds — while still being able to
        // hold back a container that had capacity. The real limit there is the
        // container's own spawn admission, which is governed by resources
        // rather than by a count.
        let cap = match container_mode {
            crate::cli::options::ContainerMode::Isolated => 0, // 0 = unlimited
            _ => {
                runtime_config
                    .composable_node_loading
                    .max_concurrent_load_node_spawn
            }
        };
        let limits = runtime_config.startup.resolve(cap);
        if limits.is_enabled() {
            info!(
                "Startup pacing: {} process(es) at a time, {} concurrent composable load(s), \
                 memory floor {} MiB",
                if limits.max_concurrent == usize::MAX {
                    "unlimited".to_string()
                } else {
                    limits.max_concurrent.to_string()
                },
                if limits.max_concurrent_loads == usize::MAX {
                    // Says WHY, because "unlimited" on a knob the config sets
                    // to 10 otherwise reads as the setting being ignored.
                    match container_mode {
                        crate::cli::options::ContainerMode::Isolated => {
                            "unlimited (isolated: the container paces its own spawns)".to_string()
                        }
                        _ => "unlimited".to_string(),
                    }
                } else {
                    limits.max_concurrent_loads.to_string()
                },
                limits.min_available_kb / 1024,
            );
        } else {
            info!("Startup pacing: disabled — every process spawns immediately");
        }
        std::sync::Arc::new(crate::execution::startup_governor::StartupGovernor::new(
            limits,
            (num_pure_nodes + num_containers) as u64,
        ))
    };

    // Nodes and containers declared `on_exit=Shutdown()` are required: when one exits,
    // the launch is over. The builder reads it from each member's own record, which
    // the model carries (#0063), so `launch` and `up <model.yaml>` agree.

    // One epoch for every launch `<timer>` in this run. A `<timer
    // period="6.0">` is six seconds after the LAUNCH started, not six seconds
    // after whichever actor happened to be constructed last, so the instant is
    // taken once here and every delayed member is measured against it —
    // `execution::start_delay` has the rest of the reasoning.
    //
    // Taken here rather than at the top of `play()` because everything above
    // is preparation (contexts, log dirs, param files) whose cost should not
    // be charged against the launch file's declared delay; below this line
    // actors are built and spawn.
    let launch_epoch = tokio::time::Instant::now();

    // Add regular nodes to builder
    debug!("Adding {} regular nodes", num_pure_nodes);
    for context in pure_node_contexts {
        // Use node name, falling back to exec_name (many Autoware nodes have name=null)
        let member_name = context
            .record
            .name
            .as_ref()
            .or(context.record.exec_name.as_ref())
            .cloned()
            .unwrap_or_else(|| "unknown".to_string());

        let actor_config = crate::member_actor::ActorConfig {
            respawn_enabled: !common.containers.disable_respawn
                && context.record.respawn.unwrap_or(false),
            respawn_delay: context.record.respawn_delay.unwrap_or(0.0),
            max_respawn_attempts: None,
            output_dir: context.output_dir.clone(),
            pgid: Some(pgid),
            sched: sched_plan.as_ref().and_then(|p| {
                // Phase 46.3b: the model already knows its own canonical
                // FQN (`structure.nodes`'s key) — use it directly rather
                // than recomputing via `fqn_for(&launch_dump, ...)`, which
                // needs a `LaunchDump` numeric scope id this context
                // doesn't carry on the model path.
                let fqn = context.model_fqn.clone().unwrap_or_else(|| {
                    ros_launch_resolve::ros::sched_loader::fqn_for(
                        &launch_dump,
                        context.record.namespace.as_deref(),
                        &member_name,
                        context.record.scope,
                    )
                });
                p.for_fqn(&fqn).cloned()
            }),
            sched_mode: common.sched_opts.sched_apply,
            sched_helper: sched_helper.clone(),
            startup: startup_governor.clone(),
            startup_stage: context
                .model_fqn
                .as_deref()
                .map(|fqn| stage_assignment.stage_for(fqn))
                .unwrap_or(0),
            start_after: crate::execution::start_delay::deadline(
                launch_epoch,
                context.record.start_delay_secs,
            ),
            start_stopped: context
                .model_fqn
                .as_deref()
                .is_some_and(|fqn| !selection.is_kept(fqn)),
        };

        builder.add_regular_node(
            member_name,
            context,
            actor_config,
            Some(process_registry.clone()),
        );
    }

    // Add containers
    debug!("Adding {} containers", num_containers);
    for context in container_contexts {
        // Use the container name from record.json directly
        let member_name = context
            .node_context
            .record
            .name
            .as_ref()
            .cloned()
            .unwrap_or_else(|| "unknown".to_string());

        let actor_config = crate::member_actor::ActorConfig {
            respawn_enabled: !common.containers.disable_respawn
                && context.node_context.record.respawn.unwrap_or(false),
            respawn_delay: context.node_context.record.respawn_delay.unwrap_or(0.0),
            max_respawn_attempts: None,
            output_dir: context.node_context.output_dir.clone(),
            pgid: Some(pgid),
            sched: sched_plan.as_ref().and_then(|p| {
                let fqn = context.node_context.model_fqn.clone().unwrap_or_else(|| {
                    ros_launch_resolve::ros::sched_loader::fqn_for(
                        &launch_dump,
                        context.node_context.record.namespace.as_deref(),
                        &member_name,
                        context.node_context.record.scope,
                    )
                });
                p.for_fqn(&fqn).cloned()
            }),
            sched_mode: common.sched_opts.sched_apply,
            sched_helper: sched_helper.clone(),
            startup: startup_governor.clone(),
            // A container carries its composables with it: a composable is
            // loaded by its container, so deferring the container defers
            // everything inside it without needing a stage of its own.
            startup_stage: context
                .node_context
                .model_fqn
                .as_deref()
                .map(|fqn| stage_assignment.stage_for(fqn))
                .unwrap_or(0),
            start_after: crate::execution::start_delay::deadline(
                launch_epoch,
                context.node_context.record.start_delay_secs,
            ),
            start_stopped: context
                .node_context
                .model_fqn
                .as_deref()
                .is_some_and(|fqn| !selection.is_kept(fqn)),
        };

        // Add container (oneshot receiver is ignored since composable nodes will be matched internally)
        let use_component_events = container_mode != crate::cli::options::ContainerMode::Stock;
        std::mem::drop(builder.add_container(
            member_name.clone(),
            context.node_context,
            actor_config,
            Some(process_registry.clone()),
            use_component_events,
        ));
    }

    // Add composable nodes (builder will match them with containers during spawn())
    // Phase 12: Composable nodes are managed by containers as virtual members
    debug!("Adding {} composable nodes", num_composable_nodes);

    for context in load_node_contexts {
        // Use the composable node name from record.json directly
        let member_name = context.record.node_name.clone();

        // Phase 38.9: resolve this composable's task at the builder (Option B) —
        // no FQN recompute at apply time, no C++/Rust FQN-format dependency.
        let composable_task = sched_plan.as_ref().and_then(|p| {
            let fqn = context.model_fqn.clone().unwrap_or_else(|| {
                ros_launch_resolve::ros::sched_loader::fqn_for(
                    &launch_dump,
                    Some(&context.record.namespace),
                    &context.record.node_name,
                    context.record.scope,
                )
            });
            p.for_fqn(&fqn).cloned()
        });

        // A `<timer>` around this `<composable_node>` delays its LoadNode
        // request, not a process: the container actor holds the load back
        // until this instant and then issues it (see
        // `ComposableNodeMetadata::start_after`). Measured against the SAME
        // launch epoch as every node and container above, so a `<timer>` that
        // encloses a mix of them starts all of them together.
        let composable_start_after =
            crate::execution::start_delay::deadline(launch_epoch, context.record.start_delay_secs);

        // Every composable auto-loads with its container, except one the
        // selection excluded (phase 106).
        let excluded = context
            .model_fqn
            .as_deref()
            .is_some_and(|fqn| !selection.is_kept(fqn));
        builder.add_composable_node(
            member_name,
            context,
            excluded,
            composable_task,
            composable_start_after,
        );
    }

    // Now spawn all actors at once and get handle + runner
    // Pass the shared ROS node for container actors to use
    // Clone before spawning — we need it for parameter_events subscription (Phase 24)
    let shared_ros_node_for_params = shared_ros_node.clone();
    debug!("Spawning all {} actors...", builder.member_count());
    let (member_handle, mut member_runner) = builder.spawn(shared_ros_node).await;
    let member_handle = std::sync::Arc::new(member_handle); // Wrap in Arc for sharing
    let _ = health_members.set(member_handle.clone());
    debug!("All actors spawned successfully");

    // A node declared `on_exit=Shutdown()` is required: when it exits, the launch is
    // over. Same teardown as a signal (`signal_handler::initiate_shutdown`): pulling
    // only the actor lever leaves every launched process running, which is the
    // whole bug this fixes.
    {
        let hook_shutdown_tx = shutdown_tx.clone();
        let hook_member_handle = member_handle.clone();
        member_runner.set_shutdown_hook(std::sync::Arc::new(move || {
            signal_handler::initiate_shutdown(pgid, &hook_shutdown_tx, &hook_member_handle);
        }));
    }

    // Phase 86 W4: a lifecycle node whose model asks for `autostart` is driven
    // through configure (and activate) once it is up, as `ros2 launch` does
    // for `LifecycleNode(autostart=True)`. Each task waits for its node's
    // `change_state` service, so spawn order and `<timer>` delays need no
    // coordination here.
    {
        // The startup timeline takes each state the driver reaches.
        let book = startup_book.clone();
        crate::execution::lifecycle_autostart::spawn_all(
            crate::execution::lifecycle_autostart::plan(&system_model),
            shared_ros_node_for_params.clone(),
            shutdown_signal.clone(),
            Some(std::sync::Arc::new(move |fqn: &str, state: u8| {
                book.lock().unwrap().observe_lifecycle(fqn, state);
            })),
        );
    }

    // Phase 61 W2: the task that opens each startup stage as the previous one
    // comes up. Spawned after the handle exists because it reads member state;
    // stage 0 is open from the outset, so nothing waits on this being running.
    let _stage_task = if stage_assignment.is_staged() {
        Some(tokio::spawn(
            crate::execution::startup_order::run_stage_advancer(
                startup_governor.gate(),
                stage_assignment.clone(),
                member_handle.clone(),
                shared_ros_node_for_params.clone(),
                std::time::Duration::from_secs(runtime_config.startup.stage_timeout_secs),
                shutdown_signal.clone(),
            ),
        ))
    } else {
        None
    };

    // Setup periodic statistics output task (runs every 10 seconds)
    let startup_failed = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    // Issue #0033: set by the strict watcher to the violation that ended the
    // run (`"<rule_id> on <fqn>"`), so `play()` can return non-zero naming it,
    // the way `--on-startup-failure exit` does.
    let strict_violation: std::sync::Arc<std::sync::Mutex<Option<String>>> =
        std::sync::Arc::new(std::sync::Mutex::new(None));
    // Reuse the staged-startup budget: it is already this system's answer to
    // "how long is too long to be waiting on one member".
    let startup_exception_after_secs = runtime_config.startup.stage_timeout_secs;
    let stats_task = {
        let stats_handle = member_handle.clone();
        let stats_shutdown = shutdown_signal.clone();
        let stats_policy = common.containers.on_startup_failure;
        let stats_flag = startup_failed.clone();
        let stats_shutdown_tx = shutdown_tx.clone();
        tokio::spawn(async move {
            signal_handler::print_periodic_statistics(
                stats_handle,
                stats_shutdown,
                stats_policy,
                stats_flag,
                stats_shutdown_tx,
                pgid,
                // Reuse the staged-startup budget: it is already the answer to
                // "how long is too long to be waiting on one member".
                std::time::Duration::from_secs(startup_exception_after_secs),
            )
            .await;
            Ok(())
        })
    };

    // Setup web UI if requested (direct StateEvent streaming)
    let mut selection_for_end: Option<std::sync::Arc<crate::web::selection::SelectionState>> = None;
    let (runner_task, web_ui_task, param_events_task) = if common.is_web_ui_enabled() {
        debug!("Setting up web UI with direct StateEvent streaming...");

        // Parse web address
        let (addr, port) = common.parse_web_addr()?;
        let web_token = common.web_token();

        // Create state event broadcaster for SSE clients
        let state_broadcaster = std::sync::Arc::new(web::StateEventBroadcaster::new());

        // Start web server
        // Launch tree for the web UI. The in-memory `launch_dump` carries it
        // when we parsed this run (`launch`/`run`); standalone `replay --model`
        // has an empty dump, so source it from the model's `structure.scopes`
        // instead (Phase 49.B1) — the Launch page works on model replay too.
        //
        // Keyed by model key, which every member carries (an un-named
        // node's has an ordinal no FQN does), then re-keyed onto member ids.
        let (scopes, key_scope_map) = if launch_dump.scopes.is_empty() {
            launch_tree_from_model(&system_model)
        } else {
            launch_tree_from_dump(&launch_dump)
        };
        // Re-key onto the coordinator's canonical member ids. Keying on bare
        // names lost nodes outright: `/alpha/worker` and `/beta/worker`
        // collapsed to one `worker` entry, so the Launch page could only ever
        // show one of them — issue 0001, surviving on this path alone. The ids
        // are ASKED FOR rather than recomputed, because the `#N` ordinal an
        // `IdAllocator` appends to true duplicates is allocation-order
        // dependent: a second allocator here could disagree with the one the
        // coordinator used, and the mismatch would be silent.
        let node_scope_map = node_scopes_by_member_id(&member_handle, &key_scope_map).await;

        let selection = std::sync::Arc::new(
            selection_state(
                &member_handle,
                system_model.clone(),
                &log_dir,
                launch_source.clone(),
                container_mode,
                composable_processes.clone(),
                absent_topics.clone(),
                resources_rx.clone(),
                GrowInputs {
                    handle: member_handle.clone(),
                    node_log_dir: log_dir.join("node"),
                    load_node_log_dir: log_dir.join("load_node"),
                    container_mode,
                    processes: composable_processes.clone(),
                    pgid,
                    disable_respawn: common.containers.disable_respawn,
                    sched_plan: sched_plan.clone(),
                    sched_mode: common.sched_opts.sched_apply,
                    sched_helper: sched_helper.clone(),
                    startup: startup_governor.clone(),
                    process_registry: process_registry.clone(),
                },
            )
            .await,
        );
        selection_for_end = Some(selection.clone());

        let web_state = std::sync::Arc::new(
            web::WebState::new(
                member_handle.clone(),
                log_dir.clone(),
                state_broadcaster.clone(),
                diagnostic_registry.clone(),
                metrics_broadcaster.clone(),
                scopes,
                node_scope_map,
            )
            .with_events_switch(events_switch.clone())
            .with_entities(entities_rx.clone())
            .with_health(Some(health_rx.clone()))
            .with_startup(Some(startup_rx.clone()))
            .with_scope_paths(contract_view.scope_paths.clone())
            .with_selection(selection.clone()),
        );
        let web_shutdown = shutdown_signal.clone();

        // Log web UI URL before spawning (addr will be moved)
        info!("Web UI available at http://{}:{}", addr, port);

        // Spawn web server
        let web_server_task = tokio::spawn(async move {
            if let Err(e) = web::run_server(web_state, &addr, port, web_token, web_shutdown).await {
                error!("Web server error: {}", e);
            }
            Ok(())
        });

        // Phase 24: Spawn /parameter_events subscriber task
        let param_task = if let Some(ref ros_node) = shared_ros_node_for_params {
            let (param_event_tx, mut param_event_rx) =
                tokio::sync::mpsc::unbounded_channel::<rcl_interfaces::msg::ParameterEvent>();

            // Create subscription on the shared ROS node (callback runs on executor thread)
            match ros_node.create_subscription(
                "/parameter_events".reliable().keep_last(1000),
                move |msg: rcl_interfaces::msg::ParameterEvent| {
                    let _ = param_event_tx.send(msg);
                },
            ) {
                Ok(param_sub) => {
                    let param_shutdown = shutdown_signal.clone();
                    let param_fqn_map = member_handle.node_fqn_map().clone();
                    let param_broadcaster = state_broadcaster.clone();

                    Some(tokio::spawn(async move {
                        let _sub = crate::util::teardown::Held::new(param_sub);
                        loop {
                            tokio::select! {
                                Some(event) = param_event_rx.recv() => {
                                    let fqn_map = param_fqn_map.read().await;
                                    let member_name = fqn_map
                                        .iter()
                                        .find(|(_, fqn)| *fqn == &event.node)
                                        .map(|(name, _)| name.clone());
                                    drop(fqn_map);

                                    if let Some(name) = member_name {
                                        let mut updates = Vec::new();
                                        for p in event.new_parameters.iter().chain(event.changed_parameters.iter()) {
                                            updates.push(crate::ros::parameter_types::ParamUpdate {
                                                param_name: p.name.clone(),
                                                value: crate::ros::parameter_types::ParamValue::from_ros(&p.value),
                                            });
                                        }
                                        if !updates.is_empty() {
                                            param_broadcaster.broadcast(
                                                crate::member_actor::events::StateEvent::ParameterChanged {
                                                    name,
                                                    parameters: updates,
                                                },
                                            );
                                        }
                                    }
                                }
                                _ = async {
                                    let mut rx = param_shutdown.clone();
                                    loop {
                                        if *rx.borrow() { break; }
                                        if rx.changed().await.is_err() { break; }
                                    }
                                } => break,
                                else => break,
                            }
                        }
                        Ok(())
                    }))
                }
                Err(e) => {
                    warn!("Failed to create /parameter_events subscription: {:#}", e);
                    None
                }
            }
        } else {
            None
        };

        // Runner task forwards state events and waits for completion
        let node_fqn_map = member_handle.node_fqn_map().clone();
        let runner_task = tokio::spawn(async move {
            forward_state_events_and_wait(member_runner, state_broadcaster, node_fqn_map).await
        });

        (Some(runner_task), Some(web_server_task), param_task)
    } else {
        // Runner task just waits for completion (no forwarding)
        let runner_task = tokio::spawn(async move {
            tracing::debug!("Runner task: starting, about to call wait_for_completion");
            let result = member_runner.wait_for_completion().await;
            tracing::debug!("Runner task: wait_for_completion returned: {:?}", result);
            result
        });

        (Some(runner_task), None, None)
    };

    // Phase 6: Collect background tasks (NOT including runner task) into FuturesUnordered
    // The runner task is special - only its completion should trigger shutdown
    debug!("Setting up FuturesUnordered for background service tasks...");

    // Use a custom struct to track task names
    struct NamedTask {
        name: &'static str,
        task: tokio::task::JoinHandle<eyre::Result<()>>,
    }

    let mut named_tasks = Vec::new();

    // Add anchor task (always present)
    named_tasks.push(NamedTask {
        name: "anchor",
        task: anchor_task,
    });

    // Add stats task (always present - exits on its own when startup completes)
    named_tasks.push(NamedTask {
        name: "stats",
        task: stats_task,
    });

    // Add optional service tasks (these can complete without triggering shutdown)
    if let Some(task) = monitor_task {
        named_tasks.push(NamedTask {
            name: "monitor",
            task,
        });
    }
    if let Some(task) = service_discovery_task {
        named_tasks.push(NamedTask {
            name: "service_discovery",
            task,
        });
    }
    if let Some(task) = web_ui_task {
        named_tasks.push(NamedTask {
            name: "web_ui",
            task,
        });
    }
    if let Some(task) = param_events_task {
        named_tasks.push(NamedTask {
            name: "parameter_events",
            task,
        });
    }

    // Phase 106 W3: the rule engine's first error, for `--fail-on contract`.
    let mut contract_error_handle = None;
    // Spawn interception consumer task if we have consumers (Phase 29)
    if !interception_consumers.is_empty() {
        // Phase 36.3: construct RuleEngine if a contract source resolved
        // and --enforce-rules is not Off. The engine observes every
        // event the listener dispatches.
        let rule_engine = if !matches!(
            common.contract_opts.enforce_rules,
            crate::cli::options::EnforceMode::Off
        ) {
            Some(
                crate::runtime_enforcement::RuleEngine::new(
                    contract_view.clone(),
                    common.contract_opts.enforce_rules,
                    &log_dir,
                )
                .with_absent_topics(absent_topics.clone())
                .with_intra_process(ros_launch_resolve::ros::intra_process::composables(
                    &system_model,
                    &composable_processes,
                ))
                .with_strict_threshold(match common.contract_opts.strict_on {
                    crate::cli::options::StrictOn::Warning => {
                        crate::runtime_enforcement::Severity::Warning
                    }
                    crate::cli::options::StrictOn::Error => {
                        crate::runtime_enforcement::Severity::Error
                    }
                }),
            )
        } else {
            None
        };
        contract_error_handle = rule_engine.as_ref().map(|re| re.first_error_handle());

        // Phase 36.6.1: wire lifecycle transition-event subscriptions
        // for every lifecycle node declared in the manifest tree.
        // Updates flow through an unbounded mpsc channel into the
        // interception listener, which applies them to the RuleEngine
        // before each event-drain pass.
        let (lifecycle_tx, lifecycle_rx) = tokio::sync::mpsc::unbounded_channel::<(
            String,
            crate::runtime_enforcement::LifecycleState,
        )>();
        let lifecycle_node_fqns: Vec<String> = rule_engine
            .as_ref()
            .map(|re| re.lifecycle_node_fqns())
            .unwrap_or_default();
        // Subscription handles are stored as opaque `Box<dyn Any>` so
        // they live for the duration of replay without leaking the
        // generic-parameter list into this scope.
        let mut _lifecycle_subs: Vec<Box<dyn std::any::Any + Send + Sync>> = Vec::new();
        if !lifecycle_node_fqns.is_empty()
            && let Some(ros_node) = shared_ros_node_for_params.as_ref()
        {
            for fqn in &lifecycle_node_fqns {
                let topic = format!("{}/transition_event", fqn.trim_end_matches('/'));
                let fqn_owned = fqn.clone();
                let tx = lifecycle_tx.clone();
                match ros_node.create_subscription(
                    topic.as_str(),
                    move |msg: lifecycle_msgs::msg::TransitionEvent| {
                        // goal_state.id matches lifecycle_msgs/msg/State::PRIMARY_STATE_*.
                        let st = match msg.goal_state.id {
                            1 => crate::runtime_enforcement::LifecycleState::Unconfigured,
                            2 => crate::runtime_enforcement::LifecycleState::Inactive,
                            3 => crate::runtime_enforcement::LifecycleState::Active,
                            4 => crate::runtime_enforcement::LifecycleState::Finalized,
                            _ => crate::runtime_enforcement::LifecycleState::Unknown,
                        };
                        let _ = tx.send((fqn_owned.clone(), st));
                    },
                ) {
                    Ok(sub) => {
                        debug!("Subscribed to {} for lifecycle gating", topic);
                        _lifecycle_subs.push(Box::new(sub));
                    }
                    Err(e) => warn!(
                        "Failed to subscribe to {} for lifecycle gating: {:#}",
                        topic, e
                    ),
                }
            }
        }
        drop(lifecycle_tx); // keep only senders inside callbacks alive
        crate::util::teardown::hold_until_shutdown(_lifecycle_subs, shutdown_signal.clone());

        // Phase 74 — "apply where accepted, report where it cannot be". The
        // model carries the QoS overrides the contract derived; whether a
        // node DECLARED them is the node author's opt-in
        // (`QosOverridingOptions`), which is knowable only by asking the
        // running node. A parameter passed to a node that never declares it
        // is silently ignored by rclcpp, which is exactly the silence this
        // report exists to break.
        // (name, expected value as the node would report it): a node that
        // opted in DECLARES every `qos_overrides.*` parameter itself with the
        // profile's default, so the name alone proves nothing — only the
        // VALUE says whether the contract's number is what the entity runs
        // with.
        let overrides_by_node: Vec<(String, Vec<(String, String)>)> = system_model
            .structure
            .nodes
            .iter()
            .filter_map(|(fqn, inst)| {
                let keys: Vec<(String, String)> = inst
                    .params
                    .iter()
                    .filter(|(k, _)| k.starts_with("qos_overrides."))
                    .map(|(k, v)| {
                        let shown = match v {
                            ros_launch_manifest_model::ParamValue::Int(i) => i.to_string(),
                            ros_launch_manifest_model::ParamValue::Str(s) => s.clone(),
                            other => other.to_bake_string(),
                        };
                        (k.clone(), shown)
                    })
                    .collect();
                (!keys.is_empty()).then(|| (fqn.clone(), keys))
            })
            .collect();
        if !overrides_by_node.is_empty()
            && let Some(ros_node) = shared_ros_node_for_params.as_ref()
        {
            let ros_node = ros_node.clone();
            let report = tokio::spawn(async move {
                // Give discovery and node construction a moment; a node that
                // has not come up yet is reported as unreachable, not as
                // having refused.
                tokio::time::sleep(tokio::time::Duration::from_secs(8)).await;
                for (fqn, keys) in overrides_by_node {
                    let proxy =
                        match crate::ros::parameter_proxy::ParameterProxy::new(&ros_node, &fqn) {
                            Ok(p) => p,
                            Err(e) => {
                                warn!("[qos-override] {fqn}: cannot query parameters ({e:#})");
                                continue;
                            }
                        };
                    let live: std::collections::HashMap<String, String> = match proxy
                        .list_all()
                        .await
                    {
                        Ok(entries) => entries
                            .into_iter()
                            .map(|e| {
                                use crate::ros::parameter_types::ParamValue as P;
                                let shown = match &e.value {
                                    P::Integer(i) => i.to_string(),
                                    P::String(s) => s.clone(),
                                    P::Double(d) => d.to_string(),
                                    P::Bool(b) => b.to_string(),
                                    other => format!("{other:?}"),
                                };
                                (e.name, shown)
                            })
                            .collect(),
                        Err(e) => {
                            warn!(
                                "[qos-override] {fqn}: {} contract QoS override(s) derived, node \
                                 unreachable for a parameter query ({e:#}) — acceptance unknown",
                                keys.len()
                            );
                            continue;
                        }
                    };
                    let mut applied = Vec::new();
                    let mut undeclared = Vec::new();
                    let mut differs = Vec::new();
                    for (k, want) in &keys {
                        let policy = k.rsplit('.').next().unwrap_or(k);
                        match live.get(k) {
                            None => undeclared.push(policy.to_string()),
                            Some(have) if have == want => applied.push(policy.to_string()),
                            Some(have) => {
                                differs.push(format!("{policy} (node has {have}, contract {want})"))
                            }
                        }
                    }
                    if undeclared.is_empty() && differs.is_empty() {
                        info!(
                            "[qos-override] {fqn}: contract QoS applied — {}",
                            applied.join(", ")
                        );
                    } else {
                        warn!(
                            "[qos-override] {fqn}: contract QoS NOT fully applied. \
                             undeclared (node did not opt in via QosOverridingOptions): [{}]; \
                             different value: [{}]; applied: [{}]",
                            undeclared.join(", "),
                            differs.join(", "),
                            applied.join(", ")
                        );
                    }
                }
            });
            crate::util::teardown::abort_at_shutdown(
                report.abort_handle(),
                shutdown_signal.clone(),
            );
        }

        // Phase 36.4: in Strict mode, spawn a watcher task that polls
        // the engine's `strict_violated` flag and triggers shutdown on
        // first hit. The flag is also flipped under Warn mode but only
        // Strict listens for it.
        let strict_handle = rule_engine.as_ref().and_then(|re| {
            matches!(
                common.contract_opts.enforce_rules,
                crate::cli::options::EnforceMode::Strict
            )
            .then(|| {
                (
                    re.strict_violated_handle(),
                    re.first_strict_violation_handle(),
                )
            })
        });
        if let Some((handle, first_violation)) = strict_handle {
            let shutdown_tx_strict = shutdown_tx.clone();
            let mut shutdown_rx_strict = shutdown_signal.clone();
            let member_handle_strict = member_handle.clone();
            let strict_slot = strict_violation.clone();
            let strict_watch_task = tokio::spawn(async move {
                let poll_interval = tokio::time::Duration::from_millis(100);
                loop {
                    tokio::select! {
                        _ = tokio::time::sleep(poll_interval) => {}
                        // The run is ending for another reason; nothing
                        // left to watch for.
                        _ = shutdown_rx_strict.changed() => {
                            if *shutdown_rx_strict.borrow() {
                                break;
                            }
                        }
                    }
                    if handle.load(std::sync::atomic::Ordering::Acquire) {
                        let reason = first_violation
                            .get()
                            .cloned()
                            .unwrap_or_else(|| "a runtime rule".to_string());
                        error!(
                            "[runtime] Strict enforcement violated by {reason} -- shutting \
                             down (--enforce-rules strict)"
                        );
                        if let Ok(mut slot) = strict_slot.lock() {
                            *slot = Some(reason);
                        }
                        // Issue #0033: the full teardown, not just the watch
                        // channel. The actors wait for children that only a
                        // group SIGTERM ever stops.
                        signal_handler::initiate_shutdown(
                            pgid,
                            &shutdown_tx_strict,
                            &member_handle_strict,
                        );
                        break;
                    }
                }
                Ok::<(), eyre::Error>(())
            });
            named_tasks.push(NamedTask {
                name: "runtime_strict_watch",
                task: strict_watch_task,
            });
        }

        let judges = rule_engine.is_some();
        let monitored = crate::interception::start_monitor(
            interception_consumers,
            rule_engine,
            Some(lifecycle_rx),
            runtime_config.realtime.monitor_delay(),
        )?;
        if judges && let Some(plan) = sched_plan.as_deref() {
            schedule_monitor(
                &monitored.shared,
                plan,
                sched_helper.as_ref(),
                common.sched_opts.sched_apply,
                &runtime_config.realtime,
            )
            .await;
        }
        // #174: the phase of the run each lock hold ended in.
        let phases = (runtime_config.interception.locks != crate::cli::config::LockHolds::Off)
            .then(crate::interception::run_phase::Phases::new);
        if let Some(phases) = &phases {
            tokio::spawn(crate::interception::run_phase::watch(
                phases.clone(),
                member_handle.clone(),
                shutdown_signal.clone(),
            ));
        }
        let interception_task = tokio::spawn(crate::interception::run_interception_task(
            monitored,
            log_dir.clone(),
            runtime_config.interception.clone(),
            shutdown_signal.clone(),
            crate::interception::LiveHandles {
                events_switch: events_switch.clone(),
                entities: entities_tx,
                phases,
            },
        ));
        named_tasks.push(NamedTask {
            name: "interception",
            task: interception_task,
        });
    }
    // Phase 106 W3: `--run-for` and `--fail-on`.
    let verdict = run_control.bounded().then(|| {
        super::run_control::spawn(super::run_control::Watch {
            control: run_control.clone(),
            member_handle: member_handle.clone(),
            health: health_rx.clone(),
            contract_error: contract_error_handle.clone(),
            pgid,
            shutdown_tx: shutdown_tx.clone(),
            shutdown: shutdown_signal.clone(),
        })
    });

    // Every use of the node in this function is behind us; the tasks hold
    // their own copies and let go of them at shutdown (`util::teardown`).
    drop(shared_ros_node_for_params);

    let total_tasks = named_tasks.len();
    let task_names: Vec<&'static str> = named_tasks.iter().map(|t| t.name).collect();

    debug!(
        "Background service tasks collection created ({} tasks)",
        total_tasks
    );

    // Convert to FuturesUnordered with task names embedded in results
    let background_tasks = FuturesUnordered::new();
    for named in named_tasks {
        let name = named.name;
        let task = named.task;
        background_tasks.push(async move {
            let result = task.await;
            (name, result)
        });
    }

    // Wait for either actors to complete (runner task) OR signals
    debug!("Waiting for completion (runner task or signals)...");

    let ctx = CompletionContext {
        shutdown_tx: shutdown_tx.clone(),
        member_handle,
        runner_task,
        total_tasks,
    };

    #[cfg(unix)]
    signal_handler::wait_for_completion_unix(
        pgid,
        ctx,
        background_tasks,
        task_names.clone(),
        &cleanup_guard,
    )
    .await;

    #[cfg(not(unix))]
    signal_handler::wait_for_completion_windows(ctx, background_tasks, task_names, &cleanup_guard)
        .await;

    // Phase 106: a run that took switch steps ends its step record.
    if let Some(sel) = &selection_for_end {
        sel.record_end();
    }

    // Phase 38.10: all actors have completed (and with them, every ActorConfig
    // holding a SchedHelper clone). Drop our own clone so the owner task sees
    // the mpsc channel close and shuts the RT helper down gracefully; bound
    // the wait so a wedged owner task can't hang shutdown.
    if let Some(join) = sched_helper_join {
        drop(sched_helper);
        match tokio::time::timeout(std::time::Duration::from_secs(5), join).await {
            Ok(Ok(())) => debug!("RT helper owner task shut down cleanly"),
            Ok(Err(e)) => warn!("RT helper owner task panicked: {:#}", e),
            Err(_) => warn!("RT helper owner task did not shut down within timeout"),
        }
    }

    // Phase-52.3: --on-startup-failure exit ends the run non-zero
    if startup_failed.load(std::sync::atomic::Ordering::Acquire) {
        return Err(eyre::eyre!(
            "startup completed with failed members (--on-startup-failure exit)"
        ));
    }
    // Issue #0033: so does a strict runtime-enforcement violation. The
    // violations themselves are in `runtime_violations.jsonl` under the run.
    if let Some(reason) = strict_violation.lock().ok().and_then(|slot| slot.clone()) {
        return Err(eyre::eyre!(
            "runtime contract violated by {reason} (--enforce-rules strict); see \
             runtime_violations.jsonl"
        ));
    }

    crate::util::self_cost::log_totals(&self_cost_start);
    if let Some(slot) = &verdict {
        super::run_control::finish(&run_control, slot)?;
    }
    debug!("play() function completed, returning");
    Ok(())
}

/// Give the monitor thread its place above the real-time nodes (premise N6 of
/// `docs/design/linux-guarantee-chain.md`). Without it the run goes on, with a
/// violation reported only when the nodes leave a CPU free.
async fn schedule_monitor(
    monitor: &crate::interception::monitor::Shared,
    plan: &crate::execution::sched_plan::SchedPlan,
    helper: Option<&crate::execution::rt_helper_client::SchedHelper>,
    mode: crate::execution::sched_apply::SchedApplyMode,
    settings: &crate::execution::memory_lock::RealtimeSettings,
) {
    use crate::{
        execution::{memory_lock, sched_apply::SchedApplyMode},
        interception::monitor::{CPU_LIMIT, PERIOD, describe, placement},
    };
    if mode == SchedApplyMode::Off
        || settings.monitor == memory_lock::MonitorPriority::Off
        || plan.real_time_nodes().next().is_none()
    {
        return;
    }
    let task = placement(
        plan.real_time_nodes().map(|(_, t)| t.priority),
        plan.real_time_cpus().as_ref(),
        play_launch::sched::own_cpus(),
    );
    let place = describe(&task);
    match monitor.schedule(helper, task).await {
        Ok(()) => info!(
            "The contract is judged on a thread of its own ({place}, at most {} ms of CPU time \
             each {} ms)",
            CPU_LIMIT.as_millis(),
            PERIOD.as_millis()
        ),
        Err(why) => warn!(
            "The contract is judged on an ordinary thread, so real-time nodes can delay the \
             report of a violation: {why}"
        ),
    }
    if memory_lock::enabled()
        && let Err(e) = memory_lock::lock_own_used_pages()
    {
        warn!("play_launch's own memory is not locked, so its monitor can wait for the disk: {e}");
    }
}

/// Load a `SystemModel` for `replay --model` (Phase 46.4). No record
/// binding is checked here — the model is a self-sufficient spawn source
/// (46.3b); `resolve`/`dump` no longer emit a record companion to bind to
/// (Phase 46.5).
/// Best available display name for a traced child.
///
/// Prefers the model FQN (`/safety/brake_controller`) so a trace row reads the
/// way the launch file does; falls back to the record's name, then the
/// executable, then a placeholder — a trace row labelled `<unnamed>` is worth
/// more than one silently attributed to the wrong node.
/// `pub(super)` because `run` names its one child the same way (issue #0053).
pub(super) fn interception_node_name(
    model_fqn: Option<&str>,
    name: Option<&str>,
    exec_name: Option<&str>,
) -> String {
    model_fqn
        .or(name)
        .or(exec_name)
        .unwrap_or("<unnamed>")
        .to_string()
}

/// Create the run's `interception/` directory and name the identity sink in it.
///
/// Issue #0017 — where children report the node names they actually register.
/// One file per run, appended concurrently under O_APPEND.
/// `setup_child_interception` derives the endpoint sink (`endpoints.tsv`) from
/// this path, so `Some` here is what turns both on, and the directory existing
/// is the proof it may.
///
/// Shared with `run` (issue #0053): both verbs write the same bundle, and a
/// second copy of this would be the first place the two drifted.
pub(super) fn interception_identity_path(log_dir: &std::path::Path) -> Option<PathBuf> {
    let dir = log_dir.join("interception");
    match fs::create_dir_all(&dir) {
        Ok(()) => Some(dir.join("node_identity.tsv")),
        Err(e) => {
            warn!("Could not create interception dir for node identity: {e}");
            None
        }
    }
}

/// The container mode this run uses (issue #0062).
///
/// The flag's own value, except in one case: `--sched-apply strict`, no
/// `--container-mode` on the command line, and a composable that the plan gives
/// a task. Only `isolated` gives a composable a process of its own to schedule,
/// so strict would otherwise refuse a mode the user did not choose. Then the run
/// uses `isolated`, and says so.
/// The mode `up` will run `model` under (`effective_container_mode`),
/// decided before `up` runs and saying nothing: `launch` builds its model's
/// checks under it (#49), and `up` says the switch when it makes it.
pub(crate) fn effective_container_mode_quiet(
    flag: crate::cli::options::ContainerMode,
    sched_apply: crate::execution::sched_apply::SchedApplyMode,
    given_explicitly: bool,
    model: &ros_launch_manifest_model::SystemModel,
    target: &str,
) -> crate::cli::options::ContainerMode {
    if model.execution.is_empty() {
        return flag;
    }
    let Ok(plan) = crate::execution::sched_plan::SchedPlan::from_model(model, target, sched_apply)
    else {
        return flag;
    };
    match strict_switch(flag, sched_apply, given_explicitly, Some(&plan), model) {
        Some(_) => crate::cli::options::ContainerMode::Isolated,
        None => flag,
    }
}

/// The composables with a task that only `isolated` can apply, when
/// `--sched-apply strict` switches an unchosen mode to it (#0062).
fn strict_switch<'m>(
    flag: crate::cli::options::ContainerMode,
    sched_apply: crate::execution::sched_apply::SchedApplyMode,
    given_explicitly: bool,
    plan: Option<&crate::execution::sched_plan::SchedPlan>,
    model: &'m ros_launch_manifest_model::SystemModel,
) -> Option<Vec<&'m str>> {
    use crate::{cli::options::ContainerMode, execution::sched_apply::SchedApplyMode};
    if given_explicitly || flag == ContainerMode::Isolated || sched_apply != SchedApplyMode::Strict
    {
        return None;
    }
    let plan = plan?;
    let with_task: Vec<&str> = model
        .structure
        .nodes
        .iter()
        .filter(|(fqn, inst)| inst.plugin.is_some() && plan.for_fqn(fqn).is_some())
        .map(|(fqn, _)| fqn.as_str())
        .collect();
    (!with_task.is_empty()).then_some(with_task)
}

fn effective_container_mode(
    flag: crate::cli::options::ContainerMode,
    sched_apply: crate::execution::sched_apply::SchedApplyMode,
    given_explicitly: bool,
    plan: Option<&crate::execution::sched_plan::SchedPlan>,
    model: &ros_launch_manifest_model::SystemModel,
) -> crate::cli::options::ContainerMode {
    use crate::cli::options::ContainerMode;
    let Some(with_task) = strict_switch(flag, sched_apply, given_explicitly, plan, model) else {
        return flag;
    };
    info!(
        "--sched-apply strict: {} composable(s) carry a scheduling task, which only \
         --container-mode isolated can apply; using isolated (the default is {}). Pass \
         --container-mode to choose: an explicit mode is never overridden.",
        with_task.len(),
        crate::execution::sched_plan::container_mode_flag(flag),
    );
    debug!("composables with a task: {with_task:?}");
    ContainerMode::Isolated
}

/// Map each member's canonical id to its launch scope, joining on FQN.
///
/// The scope tables are keyed by fully-qualified node name; the web UI, the
/// member registry and every `/api/nodes/:id` path are keyed by canonical
/// member id (`kind:/ns/name[#N]`). This is the one join between them.
/// The web UI's switches (phase 106): the map between member ids and model
/// keys, Reload, and how a reloaded member gets its new spawn context.
#[allow(clippy::too_many_arguments)]
async fn selection_state(
    member_handle: &crate::member_actor::MemberHandle,
    model: std::sync::Arc<ros_launch_manifest_model::SystemModel>,
    log_dir: &std::path::Path,
    launch_source: Option<std::sync::Arc<crate::web::selection::LaunchSource>>,
    container_mode: cli::options::ContainerMode,
    processes: ros_launch_resolve::ros::composable_processes::ComposableProcesses,
    absent_topics: crate::runtime_enforcement::AbsentTopics,
    resources: Option<crate::web::selection::ResourceWatch>,
    grow: GrowInputs,
) -> crate::web::selection::SelectionState {
    let members = member_handle.member_model_keys().await;
    let node_log_dir = log_dir.join("node");
    let load_node_log_dir = log_dir.join("load_node");
    let replace_processes = processes.clone();
    let replace: crate::web::selection::ReplaceFn =
        std::sync::Arc::new(move |model, id_of, keys| {
            replacement_events(
                model,
                id_of,
                keys,
                &node_log_dir,
                &load_node_log_dir,
                container_mode,
                &replace_processes,
            )
            .unwrap_or_else(|e| {
                warn!("selection: could not rebuild the reloaded members' contexts: {e:#}");
                Vec::new()
            })
        });
    crate::web::selection::SelectionState::new(
        model,
        &members,
        log_dir,
        launch_source,
        Some(replace),
        Some(grow_fn(grow)),
        absent_topics,
        resources,
        processes,
    )
}

/// What adding a member a Reload found needs: how the launch's own members
/// were built (phase 106).
struct GrowInputs {
    handle: std::sync::Arc<crate::member_actor::MemberHandle>,
    node_log_dir: PathBuf,
    load_node_log_dir: PathBuf,
    container_mode: cli::options::ContainerMode,
    processes: ros_launch_resolve::ros::composable_processes::ComposableProcesses,
    pgid: i32,
    disable_respawn: bool,
    sched_plan: Option<std::sync::Arc<crate::execution::sched_plan::SchedPlan>>,
    sched_mode: crate::execution::sched_apply::SchedApplyMode,
    sched_helper: Option<crate::execution::rt_helper_client::SchedHelper>,
    startup: std::sync::Arc<crate::execution::startup_governor::StartupGovernor>,
    process_registry: Arc<Mutex<HashMap<u32, PathBuf>>>,
}

fn grow_fn(inputs: GrowInputs) -> crate::web::selection::GrowFn {
    let inputs = std::sync::Arc::new(inputs);
    std::sync::Arc::new(move |model, dump, keys| {
        let inputs = inputs.clone();
        Box::pin(async move { grow_members(&inputs, &model, &dump, &keys).await })
    })
}

/// Add the members a Reload found (`keys`) to the run, Excluded and stopped,
/// and rebuild the Launch tree from the new parse. Containers go first, so
/// a new composable finds a new container. A member whose log directory name
/// another member already has is left out with a warning: its context would
/// write into that member's directory.
async fn grow_members(
    inputs: &GrowInputs,
    model: &ros_launch_manifest_model::SystemModel,
    dump: &LaunchDump,
    keys: &std::collections::BTreeSet<String>,
) -> crate::web::selection::Grown {
    let mut added = Vec::new();
    if !keys.is_empty() {
        let taken = |key: &str, inst: &ros_launch_manifest_model::NodeInstance| {
            let root = if inst.plugin.is_some() {
                &inputs.load_node_log_dir
            } else {
                &inputs.node_log_dir
            };
            let base = crate::execution::node_cmdline::split_model_fqn(key).1;
            root.join(base).exists()
        };
        let mut only_new = model.clone();
        only_new.structure.nodes.retain(|k, inst| {
            if !keys.contains(k) {
                return false;
            }
            if taken(k, inst) {
                warn!(
                    "selection: `{k}` is new, but its log directory name is in use; \
                     restart the launch to run it"
                );
                return false;
            }
            true
        });
        if let Err(e) = add_new_members(inputs, &only_new, &mut added).await {
            warn!("selection: could not add the reloaded launch's new members: {e:#}");
        }
    }
    let (scopes, key_scope_map) = if dump.scopes.is_empty() {
        launch_tree_from_model(model)
    } else {
        launch_tree_from_dump(dump)
    };
    let node_scopes = node_scopes_by_member_id(&inputs.handle, &key_scope_map).await;
    crate::web::selection::Grown {
        added,
        tree: (scopes, node_scopes),
    }
}

async fn add_new_members(
    inputs: &GrowInputs,
    model: &ros_launch_manifest_model::SystemModel,
    added: &mut Vec<(String, String)>,
) -> eyre::Result<()> {
    use crate::member_actor::LateMember;
    let config = |ctx: &crate::execution::context::NodeContext| {
        let key = ctx.model_fqn.clone().unwrap_or_default();
        crate::member_actor::ActorConfig {
            respawn_enabled: !inputs.disable_respawn && ctx.record.respawn.unwrap_or(false),
            respawn_delay: ctx.record.respawn_delay.unwrap_or(0.0),
            max_respawn_attempts: None,
            output_dir: ctx.output_dir.clone(),
            pgid: Some(inputs.pgid),
            sched: inputs
                .sched_plan
                .as_ref()
                .and_then(|p| p.for_fqn(&key).cloned()),
            sched_mode: inputs.sched_mode,
            sched_helper: inputs.sched_helper.clone(),
            startup: inputs.startup.clone(),
            startup_stage: 0,
            start_after: None,
            start_stopped: true,
        }
    };
    let h = &inputs.handle;
    let mut push = |r: eyre::Result<String>, key: Option<String>| match (r, key) {
        (Ok(id), Some(key)) => added.push((id, key)),
        (Ok(_), None) => {}
        (Err(e), key) => warn!(
            "selection: could not add `{}`: {e:#}",
            key.unwrap_or_default()
        ),
    };
    for ctx in prepare_container_contexts_from_model(
        model,
        &inputs.node_log_dir,
        inputs.container_mode,
        &inputs.processes,
        None,
        None,
    )? {
        let ctx = ctx.node_context;
        let name = ctx.record.name.clone().unwrap_or_else(|| "unknown".into());
        let key = ctx.model_fqn.clone();
        let r = h
            .add_member(LateMember::Container {
                name,
                config: config(&ctx),
                context: ctx,
                process_registry: Some(inputs.process_registry.clone()),
                use_component_events: inputs.container_mode != cli::options::ContainerMode::Stock,
            })
            .await;
        push(r, key);
    }
    let ComposableNodeContextSet { load_node_contexts } =
        prepare_composable_node_contexts_from_model(
            model,
            &inputs.load_node_log_dir,
            &inputs.processes,
        )?;
    for ctx in load_node_contexts {
        let key = ctx.model_fqn.clone();
        let sched = inputs
            .sched_plan
            .as_ref()
            .zip(key.as_ref())
            .and_then(|(p, k)| p.for_fqn(k).cloned());
        let r = h
            .add_member(LateMember::Composable {
                name: ctx.record.node_name.clone(),
                context: ctx,
                sched,
            })
            .await;
        push(r, key);
    }
    for ctx in prepare_node_contexts_from_model(model, &inputs.node_log_dir, None, None)? {
        let name = ctx
            .record
            .name
            .as_ref()
            .or(ctx.record.exec_name.as_ref())
            .cloned()
            .unwrap_or_else(|| "unknown".into());
        let key = ctx.model_fqn.clone();
        let r = h
            .add_member(LateMember::Node {
                name,
                config: config(&ctx),
                context: ctx,
                process_registry: Some(inputs.process_registry.clone()),
            })
            .await;
        push(r, key);
    }
    Ok(())
}

/// The control events that hand each reloaded member in `keys` its new spawn
/// context: a plain node or container takes a context; a composable's
/// container takes its new metadata.
fn replacement_events(
    model: &ros_launch_manifest_model::SystemModel,
    id_of: &HashMap<String, String>,
    keys: &std::collections::BTreeSet<String>,
    node_log_dir: &std::path::Path,
    load_node_log_dir: &std::path::Path,
    container_mode: cli::options::ContainerMode,
    processes: &ros_launch_resolve::ros::composable_processes::ComposableProcesses,
) -> eyre::Result<Vec<(String, crate::member_actor::events::ControlEvent)>> {
    use crate::member_actor::events::{ControlEvent, Replacement};
    let mut out = Vec::new();
    let wanted = |k: &Option<String>| k.as_ref().is_some_and(|k| keys.contains(k));
    for ctx in prepare_node_contexts_from_model(model, node_log_dir, None, None)? {
        if wanted(&ctx.model_fqn)
            && let Some(id) = ctx.model_fqn.as_ref().and_then(|k| id_of.get(k))
        {
            out.push((
                id.clone(),
                ControlEvent::ReplaceContext(Replacement::new(ctx)),
            ));
        }
    }
    for ctx in prepare_container_contexts_from_model(
        model,
        node_log_dir,
        container_mode,
        processes,
        None,
        None,
    )? {
        let ctx = ctx.node_context;
        if wanted(&ctx.model_fqn)
            && let Some(id) = ctx.model_fqn.as_ref().and_then(|k| id_of.get(k))
        {
            out.push((
                id.clone(),
                ControlEvent::ReplaceContext(Replacement::new(ctx)),
            ));
        }
    }
    let ComposableNodeContextSet { load_node_contexts } =
        prepare_composable_node_contexts_from_model(model, load_node_log_dir, processes)?;
    for ctx in load_node_contexts {
        let Some(key) = ctx.model_fqn.clone().filter(|k| keys.contains(k)) else {
            continue;
        };
        let container = model
            .structure
            .nodes
            .get(&key)
            .and_then(|n| n.container.as_ref())
            .and_then(|c| id_of.get(c));
        let (Some(container), Some(id)) = (container, id_of.get(&key)) else {
            continue;
        };
        let metadata = crate::member_actor::coordinator::composable_metadata(
            &ctx,
            &ctx.record.node_name.clone(),
            true,
            None,
            None,
        );
        out.push((
            container.clone(),
            ControlEvent::ReplaceComposable {
                name: id.clone(),
                metadata: Box::new(metadata),
            },
        ));
    }
    Ok(out)
}

async fn node_scopes_by_member_id(
    member_handle: &crate::member_actor::MemberHandle,
    key_scope_map: &std::collections::HashMap<String, usize>,
) -> std::collections::HashMap<String, usize> {
    // Joined on the model key, which every member carries: an un-named
    // node's key has an ordinal (`/map/loader_node-1`, #0017) that no FQN
    // built from its namespace and executable has, so an FQN join left every
    // such node out of the Launch tree.
    member_handle
        .member_model_keys()
        .await
        .into_iter()
        .filter_map(|(id, key)| key_scope_map.get(&key).map(|&scope| (id, scope)))
        .collect()
}

/// Scope table + model key -> scope from the in-memory parse of this run.
fn launch_tree_from_dump(
    dump: &ros_launch_resolve::ros::launch_dump::LaunchDump,
) -> (
    Vec<ros_launch_resolve::ros::launch_dump::ScopeEntry>,
    std::collections::HashMap<String, usize>,
) {
    let keys = ros_launch_resolve::ros::model_builder::dump_model_keys(dump);
    let mut map = std::collections::HashMap::new();
    let scoped = dump
        .node
        .iter()
        .map(|n| n.scope)
        .zip(keys.node)
        .chain(dump.container.iter().map(|c| c.scope).zip(keys.container))
        .chain(dump.load_node.iter().map(|l| l.scope).zip(keys.load_node));
    for (scope, key) in scoped {
        if let Some(scope) = scope {
            map.insert(key, scope);
        }
    }
    (dump.scopes.clone(), map)
}

/// Build the web launch-tree (Phase 30 shape — `Vec<ScopeEntry>` + FQN →
/// scope-id map) from a SystemModel's `structure.scopes`/`nodes`. Used on the
/// standalone `up <model.yaml>` path, where there is no in-memory `LaunchDump`
/// to source it from (Phase 49.B1). File scopes only (the model folds `<group>`
/// scopes into their file). `ScopeEntry.ns` is the namespace the file was
/// included under (`ScopeInfo.ns`, absent meaning `/`), as the dump path gives
/// it. Scope ids are assigned by the model's stable `structure.scopes` key
/// order.
fn launch_tree_from_model(
    model: &ros_launch_manifest_model::SystemModel,
) -> (
    Vec<ros_launch_resolve::ros::launch_dump::ScopeEntry>,
    std::collections::HashMap<String, usize>,
) {
    use ros_launch_resolve::ros::launch_dump::{ScopeEntry, ScopeOrigin};

    let ids: std::collections::HashMap<&str, usize> = model
        .structure
        .scopes
        .keys()
        .enumerate()
        .map(|(i, k)| (k.as_str(), i))
        .collect();

    let scopes = model
        .structure
        .scopes
        .iter()
        .map(|(key, info)| ScopeEntry {
            config_span: Default::default(),
            entry_context: None,
            id: ids[key.as_str()],
            origin: Some(ScopeOrigin {
                pkg: info.package.clone(),
                file: info.file.clone().unwrap_or_else(|| key.clone()),
                path: None,
            }),
            ns: info.ns.clone().unwrap_or_else(|| "/".to_string()),
            args: info
                .args
                .iter()
                .map(|(k, v)| (k.clone(), v.clone()))
                .collect(),
            parent: info.parent.as_deref().and_then(|p| ids.get(p).copied()),
            include_line: None,
            arg_lines: Default::default(),
        })
        .collect();

    // Keyed by FQN. This used to take `fqn.rsplit('/')` — the bare last
    // segment — which silently merged same-named nodes in different
    // namespaces into one entry.
    let node_scope_map = model
        .structure
        .nodes
        .iter()
        .filter_map(|(fqn, inst)| ids.get(inst.scope.as_str()).map(|&id| (fqn.clone(), id)))
        .collect();

    (scopes, node_scope_map)
}

fn load_system_model(
    model_path: &std::path::Path,
) -> eyre::Result<ros_launch_manifest_model::SystemModel> {
    let yaml = std::fs::read_to_string(model_path)
        .wrap_err_with(|| format!("reading SystemModel {}", model_path.display()))?;
    let model = ros_launch_manifest_model::SystemModel::from_yaml_str(&yaml)
        .map_err(|e| eyre::eyre!("loading SystemModel {}: {e}", model_path.display()))?;
    info!("SystemModel: {}", model_path.display());
    Ok(model)
}

/// Whether `path` looks like a legacy `record.json` (the retired replay
/// artifact) — a `*.record.json` suffix or a bare `record.json` basename.
/// Used to give `replay` users with old files a helpful migration error
/// (Phase 47.B3) instead of an opaque YAML-parse failure.
fn looks_like_record_json(path: &std::path::Path) -> bool {
    let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("");
    name == "record.json" || name.ends_with(".record.json")
}

/// The migration error shown when someone tries to replay a `record.json`
/// (via the removed `--input-file` flag, or a `record.json`-shaped path).
/// Matches the quality of the "no model given" error: names the recipe to
/// produce a SystemModel from the launch file.
fn record_json_replay_removed_msg(path: Option<&std::path::Path>) -> String {
    let which = match path {
        Some(p) => format!(" ({})", p.display()),
        None => String::new(),
    };
    format!(
        "record.json replay was removed in Phase 47 (unified SystemModel){which}. \
         A pre-Phase-47 record.json cannot be replayed directly anymore — regenerate \
         the model from the launch file: `play_launch resolve <pkg> <launch_file> -o \
         model.yaml` (or `play_launch dump launch <pkg> <launch_file> -o model.yaml`), then \
         `play_launch up --model model.yaml`."
    )
}

/// The cost advisory for a run that forks `forked` composables on `ncpu`
/// cores (phase 61, #49): `None` up to four per core. `all` is a run where
/// every composable forks (`--container-mode isolated` with no
/// `container.isolation`): the advice is to list the composables that need a
/// process, since dropping to `observable` gives up isolation for all of them.
fn isolation_cost_advice(forked: usize, ncpu: usize, all: bool) -> Option<String> {
    if forked <= ncpu * 4 {
        return None;
    }
    Some(if all {
        format!(
            "--container-mode isolated forks all {forked} composables into processes of their \
             own on a {ncpu}-core machine; measured on a 12-core Orin, that is ~2.6x the \
             startup CPU of threads. To keep the crash boundary where it matters and pay \
             less, list those composables under container.isolation.isolate (with default: \
             thread) and let the rest load as threads of their container; see \
             docs/guide/edge-machines.md"
        )
    } else {
        format!(
            "container.isolation forks {forked} composables into processes of their own on a \
             {ncpu}-core machine; each costs startup CPU and memory, so isolate only the \
             composables whose crash must not take their container down (see \
             docs/guide/edge-machines.md)"
        )
    })
}

#[cfg(test)]
mod tests {

    #[test]
    fn isolated_with_no_policy_is_pointed_at_the_list() {
        assert_eq!(super::isolation_cost_advice(48, 12, true), None);
        let all = super::isolation_cost_advice(84, 12, true).unwrap();
        assert!(all.contains("container.isolation.isolate"), "{all}");
        assert!(!all.contains("--container-mode observable"), "{all}");
        let some = super::isolation_cost_advice(84, 12, false).unwrap();
        assert!(some.starts_with("container.isolation forks 84"), "{some}");
    }
    use super::*;
    use ros_launch_manifest_model::{NodeInstance, ScopeInfo, SystemModel};

    /// Phase 49.B1 — the web launch-tree is sourced from `structure.scopes`
    /// when there is no in-memory dump (standalone `replay --model`): file
    /// scopes become `ScopeEntry`s with stable ids + a parent link, and each
    /// node's member name maps to its scope id.
    #[test]
    fn launch_tree_from_model_builds_scopes_and_node_map() {
        let mut model = SystemModel::default();
        model.structure.scopes.insert(
            "root_pkg/root.launch.xml".to_string(),
            ScopeInfo {
                file: Some("root.launch.xml".to_string()),
                package: Some("root_pkg".to_string()),
                ..Default::default()
            },
        );
        model.structure.scopes.insert(
            "dep_pkg/child.launch.xml".to_string(),
            ScopeInfo {
                parent: Some("root_pkg/root.launch.xml".to_string()),
                file: Some("child.launch.xml".to_string()),
                package: Some("dep_pkg".to_string()),
                ns: Some("/robot".to_string()),
                ..Default::default()
            },
        );
        model.structure.nodes.insert(
            "/robot/talker".to_string(),
            NodeInstance {
                scope: "dep_pkg/child.launch.xml".to_string(),
                ..Default::default()
            },
        );

        let (scopes, node_scope_map) = launch_tree_from_model(&model);

        assert_eq!(scopes.len(), 2);
        // Ids follow BTreeMap key order: dep_pkg/... < root_pkg/...
        let child = scopes
            .iter()
            .find(|s| s.file() == Some("child.launch.xml"))
            .unwrap();
        let root = scopes
            .iter()
            .find(|s| s.file() == Some("root.launch.xml"))
            .unwrap();
        assert_eq!(child.parent, Some(root.id), "child scope links to root");
        assert!(root.parent.is_none(), "root has no parent");
        assert_eq!(child.pkg(), Some("dep_pkg"));
        // The include's namespace, `/` where the model records none — the
        // spelling the dump path gives, which the web UI compares against.
        assert_eq!(child.ns, "/robot");
        assert_eq!(root.ns, "/");

        // Keyed by FQN, not by the bare last segment.
        assert_eq!(node_scope_map.get("/robot/talker"), Some(&child.id));
    }

    /// Same-named nodes in different namespaces must stay distinct.
    ///
    /// This map used to key on `fqn.rsplit('/')` — the bare last segment — so
    /// `/alpha/worker` and `/beta/worker` collapsed to one `worker` entry and
    /// the Launch page could only ever show one of them. That is issue 0001,
    /// which canonical ids fixed everywhere except here.
    #[test]
    fn launch_tree_from_model_keeps_same_named_nodes_in_different_namespaces() {
        let mut model = SystemModel::default();
        model.structure.scopes.insert(
            "root_pkg/root.launch.xml".to_string(),
            ScopeInfo {
                file: Some("root.launch.xml".to_string()),
                package: Some("root_pkg".to_string()),
                ..Default::default()
            },
        );
        for fqn in ["/alpha/worker", "/beta/worker"] {
            model.structure.nodes.insert(
                fqn.to_string(),
                NodeInstance {
                    scope: "root_pkg/root.launch.xml".to_string(),
                    ..Default::default()
                },
            );
        }

        let (_scopes, node_scope_map) = launch_tree_from_model(&model);

        assert_eq!(
            node_scope_map.len(),
            2,
            "both namespaced nodes must survive: {node_scope_map:?}"
        );
        assert!(node_scope_map.contains_key("/alpha/worker"));
        assert!(node_scope_map.contains_key("/beta/worker"));
    }
}
