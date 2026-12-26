//! Resolve the shared scheduling spec against a launch dump and invert the
//! result into a per-FQN lookup the actor system consumes.
//!
//! `SchedPlan::build` is the bridge between the crate's task-centric
//! `ResolvedTaskTable` (task -> members) and the actor system's node-centric
//! view (FQN -> knobs). It also surfaces a "not applied in v1" warning for
//! `time_triggered` tasks (no `SCHED_DEADLINE` support yet). Composable
//! (load_node) members ARE scheduled (phase 38.9) — they're resolved into
//! `by_fqn` like any other member, with no warning.
//!
//! Public items here are not yet called outside this module (actor wiring
//! is a later phase-38 task), hence the blanket `dead_code` allow — mirrors
//! `sched_apply`.
#![allow(dead_code)]

use std::{
    collections::{BTreeSet, HashMap},
    path::Path,
};

use eyre::Result;
use ros_launch_manifest_sched::DEFAULT_TASK;

use crate::{
    cli::options::ContainerMode,
    execution::sched_apply::{
        AppliedTask, CpuSet, Reservation, SchedApplyMode, SchedPolicy, Uclamp,
    },
};
use ros_launch_resolve::ros::{
    launch_dump::LaunchDump,
    manifest_loader::ManifestIndex,
    sched_loader::{derive_sched_plan, fqn_for},
};

/// Per-FQN scheduling plan, resolved once at startup and consulted by actors
/// as processes come up.
#[derive(Debug)]
pub struct SchedPlan {
    by_fqn: HashMap<String, AppliedTask>,
    /// The execution time stated for a node (`budget`), in ns.
    budgets: HashMap<String, u64>,
    pub mode: SchedApplyMode,
    /// User-facing warnings emitted at build (also logged). Kept for testability.
    pub warnings: Vec<String>,
    /// Every node FQN that participates in a resolved `chains:` declaration
    /// (Phase 44.4) — threaded through from
    /// [`ros_launch_resolve::ros::sched_loader::DerivedSchedPlan::chain_member_nodes`],
    /// consumed by [`chain_container_colocation_warnings`]. Empty for
    /// [`SchedPlan::from_model`] (the Phase 43.3 `SystemModel` execution
    /// layer carries bindings, not chain structure — a known gap, not this
    /// wave's scope; see that method's doc comment).
    pub chain_member_nodes: BTreeSet<String>,
}

/// Lower a resolved task into the apply layer's [`AppliedTask`].
///
/// Prefers the typed `posix` placement when the task carries one, because it
/// is the only form that can express a nice value, a multi-CPU mask or a
/// uclamp range. Falls back to the deprecated `sched_class`/`priority`/`core`
/// trio otherwise, so a task resolved by an older path still applies exactly
/// as it did before.
fn applied_from_task(
    task: &ros_launch_manifest_sched::ResolvedTask,
    policy: SchedPolicy,
    priority: i32,
) -> AppliedTask {
    use ros_launch_manifest_sched::{PosixAffinity, PosixSched};

    let Some(placement) = &task.posix else {
        return AppliedTask {
            policy,
            priority,
            nice: 0,
            cpus: task.core.map(CpuSet::single),
            uclamp: None,
            reservation: None,
            task_name: task.name.clone(),
        };
    };

    let (policy, priority, nice, reservation) = match placement.sched {
        PosixSched::Fifo { priority } => (SchedPolicy::Fifo, priority, 0, None),
        PosixSched::Rr { priority } => (SchedPolicy::Rr, priority, 0, None),
        PosixSched::Other { nice } => (SchedPolicy::Other, 0, nice, None),
        PosixSched::Batch { nice } => (SchedPolicy::Batch, 0, nice, None),
        PosixSched::Idle => (SchedPolicy::Idle, 0, 0, None),
        PosixSched::Deadline {
            runtime_ns,
            deadline_ns,
            period_ns,
            overrun,
        } => (
            SchedPolicy::Deadline,
            // The reservation itself has no priority — a deadline thread
            // preempts every fixed-priority thread regardless. This carries
            // the priority the mapper derived BEFORE the conversion, which the
            // apply layer gives to the node's sibling threads: only the
            // thread-group leader is reserved, and the DDS threads around it
            // still need to sit above best-effort.
            priority,
            0,
            Some(Reservation {
                runtime_ns,
                deadline_ns,
                period_ns,
                overrun,
            }),
        ),
    };

    let cpus = match &placement.affinity {
        PosixAffinity::Cpus { cpus } => Some(CpuSet::new(cpus.iter().copied())),
        // A cpuset partition is joined by cgroup membership, never by
        // sched_setaffinity — that is the whole reason the two are distinct.
        PosixAffinity::Cpuset { .. } | PosixAffinity::Inherit => task.core.map(CpuSet::single),
    };

    AppliedTask {
        policy,
        priority,
        nice,
        // A reservation is never pinned with sched_setaffinity — its CPUs come
        // from the cpuset partition the process was started in.
        cpus: if reservation.is_some() { None } else { cpus },
        uclamp: placement.uclamp.map(|(min, max)| Uclamp { min, max }),
        reservation,
        task_name: task.name.clone(),
    }
}

/// The CPUs the host has. Not the number play_launch itself may use, which a
/// `taskset` makes smaller than the CPU numbers it leaves.
fn host_cpus() -> usize {
    // SAFETY: sysconf takes a name and cannot fail in a way that matters here.
    unsafe { libc::sysconf(libc::_SC_NPROCESSORS_CONF) }.max(1) as usize
}

impl SchedPlan {
    /// Parse the scheduling platform file at `sched_path` (v2 `.yaml`; a
    /// legacy `.toml` is refused since rlm v0.3.0), run the full
    /// derive→override→validate pipeline
    /// (`ros_launch_resolve::ros::sched_loader::derive_sched_plan`) for `target`, and invert the
    /// resulting task membership into a per-FQN lookup.
    ///
    /// `index` is the resolved contract index (if any manifests were
    /// loaded) — passed straight through to the derive stage, which uses it
    /// to extract per-node timing facts (rate/deadline/criticality) for
    /// contract-aware mappers. `None`/legacy-TOML callers get bare
    /// `MapperNode`s, reproducing today's `manual`-only behavior exactly.
    pub fn build(
        dump: &LaunchDump,
        index: Option<&ManifestIndex>,
        sched_path: &Path,
        target: &str,
        mode: SchedApplyMode,
    ) -> Result<SchedPlan> {
        let derived = derive_sched_plan(dump, index, sched_path, target, mode)?;
        let table = derived.plan;
        let mut warnings = derived.warnings;
        // Single authoritative surfacing point for the run/replay/apply path
        // (45.1a) — `derive_sched_plan` only collects now (no internal
        // `tracing::warn!`); this is the one place these warnings get
        // logged for callers that reach `SchedPlan::build` (`run`,
        // `replay`). `check`'s own call path surfaces via `check_sched`
        // instead (structured, 45.1c) — never both, to avoid the 2x/3x
        // duplicate-print bug this wave fixes.
        for w in &warnings {
            tracing::warn!("{w}");
        }
        for n in &derived.notes {
            tracing::info!("{n}");
        }
        let chain_member_nodes = derived.chain_member_nodes;

        // Number of online CPUs, computed once. Used to bound-check `core`
        // below. Falls back to 1 if unavailable, which conservatively
        // rejects any non-zero core on a system that can't report its CPU
        // count.
        let ncpu = host_cpus();

        let mut by_fqn = HashMap::new();

        for task in &table.tasks {
            // The default task's members have no meaningful scheduling assignment.
            if task.name == DEFAULT_TASK {
                continue;
            }

            if task.class.as_deref() == Some("time_triggered") {
                let msg = format!(
                    "task `{}`: SCHED_DEADLINE not applied in v1 (time_triggered)",
                    task.name
                );
                tracing::warn!("{msg}");
                warnings.push(msg);
            }

            let policy = SchedPolicy::from_sched_class(task.sched_class.as_deref());

            // Deterministic config validation, done here (build time) rather
            // than at apply time (actor hook, after spawn): a malformed spec
            // is a spec bug, not a runtime/permission condition, so it must
            // hard-error BEFORE any process is spawned, uniformly in ALL
            // apply modes (including `Off`/`Warn` — this is not a
            // strict-only check). Validate the raw `i64` priority (which is
            // deliberately wide to admit RTOS negative coop priorities) BEFORE
            // narrowing to `i32`, so a pathological value can't slip through
            // via truncation.
            if matches!(policy, SchedPolicy::Fifo | SchedPolicy::Rr)
                && !task.priority.level().is_some_and(|p| (1..=99).contains(&p))
            {
                eyre::bail!(
                    "task '{}': RT priority {} out of range 1..=99",
                    task.name,
                    task.priority
                );
            }

            // Safe: validated to 1..=99 for RT policies; Other ignores priority.
            let priority = task.priority.level().unwrap_or(0) as i32;

            if let Some(c) = task.core
                && c as usize >= ncpu
            {
                eyre::bail!(
                    "task '{}': core {c}, but this host's CPUs are 0 to {}",
                    task.name,
                    ncpu - 1
                );
            }

            let applied = applied_from_task(task, policy, priority);

            for fqn in &task.members {
                by_fqn.insert(fqn.clone(), applied.clone());
            }
        }

        Ok(SchedPlan {
            by_fqn,
            budgets: table
                .tasks
                .iter()
                .filter_map(|t| Some((t, t.budget_us? * 1_000)))
                .flat_map(|(t, ns)| t.members.iter().map(move |m| (m.clone(), ns)))
                .collect(),
            mode,
            warnings,
            chain_member_nodes,
        })
    }

    /// Look up the resolved scheduling knobs for a fully-qualified node name.
    pub fn for_fqn(&self, fqn: &str) -> Option<&AppliedTask> {
        self.by_fqn.get(fqn)
    }

    /// The execution time stated for `fqn` (`budget`), in ns.
    pub fn budget_ns(&self, fqn: &str) -> Option<u64> {
        self.budgets.get(fqn).copied()
    }

    /// Every node the plan places.
    pub fn tasks(&self) -> impl Iterator<Item = (&str, &AppliedTask)> {
        self.by_fqn.iter().map(|(fqn, t)| (fqn.as_str(), t))
    }

    /// The nodes with a real-time policy.
    pub fn real_time_nodes(&self) -> impl Iterator<Item = (&str, &AppliedTask)> {
        self.by_fqn
            .iter()
            .filter(|(_, t)| t.policy.is_real_time())
            .map(|(fqn, t)| (fqn.as_str(), t))
    }

    /// Real-time nodes that Fast DDS's shared memory lets a less urgent one
    /// delay (`shm-priority-inversion`, #245), against the environment every
    /// node inherits.
    pub fn shared_memory_inversions(
        &self,
        model: &ros_launch_manifest_model::SystemModel,
        processes: &ros_launch_resolve::ros::composable_processes::ComposableProcesses,
    ) -> Vec<ros_launch_resolve::ros::shm_inversion::Inversion> {
        use ros_launch_resolve::ros::shm_inversion::{Placed, find};
        let placed = self.real_time_nodes().map(|(node, t)| {
            let reserved = t.reservation.is_some();
            Placed {
                node,
                cpu: match t.cpus.as_ref().map(|c| c.cpus()) {
                    Some([cpu]) if !reserved => Some(*cpu),
                    _ => None,
                },
                priority: (!reserved).then_some(t.priority.into()),
            }
        });
        find(model, placed, processes, |k| std::env::var(k).ok())
    }

    /// Real-time nodes that wait for a service of a less urgent one, or of one
    /// no contract names (`server-below-client`, #265).
    pub fn servers_below_clients(
        &self,
        model: &ros_launch_manifest_model::SystemModel,
        processes: &ros_launch_resolve::ros::composable_processes::ComposableProcesses,
    ) -> Vec<ros_launch_resolve::ros::server_below_client::Found> {
        use ros_launch_resolve::ros::server_below_client::{Level, find};
        let levels = self.real_time_nodes().map(|(node, t)| {
            let reserved = t.reservation.is_some();
            let level = Level {
                priority: (!reserved).then_some(t.priority.into()),
                cpu: match t.cpus.as_ref().map(|c| c.cpus()) {
                    Some([cpu]) if !reserved => Some(*cpu),
                    _ => None,
                },
            };
            (node, level)
        });
        let mut found = find(model, &levels.collect(), processes);
        found.retain(|f| f.blocking);
        found
    }

    /// The CPUs the real-time nodes are confined to; `None` when one is not.
    pub fn real_time_cpus(&self) -> Option<BTreeSet<u32>> {
        let mut out = BTreeSet::new();
        for (_, t) in self.real_time_nodes() {
            match &t.cpus {
                Some(cpus) => out.extend(cpus.iter()),
                // A reservation runs in the partition play_launch was started in.
                None if t.reservation.is_some() => {
                    use super::cpuset::{effective_cpus, self_cgroup_dir};
                    out.extend(effective_cpus(&self_cgroup_dir()?)?);
                }
                None => return None,
            }
        }
        Some(out)
    }

    /// How many node FQNs got a non-default scheduling assignment. Reported
    /// by `run --check` so the "OK" line names what was actually resolved.
    pub fn assignment_count(&self) -> usize {
        self.by_fqn.len()
    }

    /// Phase 43.3 — build the per-FQN plan from a checked SystemModel's
    /// execution layer instead of re-deriving from the platform file:
    /// `bindings` (FQN → task name) + `tasks[name].<target>` placement.
    /// Mapper derivation, overrides, and band validation already happened
    /// at resolve time; this only re-checks platform applicability and the
    /// deterministic spec invariants (RT priority range, core bounds) —
    /// those depend on THIS host, not on the resolver's.
    pub fn from_model(
        model: &ros_launch_manifest_model::SystemModel,
        target: &str,
        mode: SchedApplyMode,
    ) -> Result<SchedPlan> {
        let mut warnings = Vec::new();
        let ncpu = host_cpus();
        let mut by_fqn = HashMap::new();

        for (fqn, task_name) in &model.execution.bindings {
            let Some(task) = model.execution.tasks.get(task_name) else {
                eyre::bail!(
                    "SystemModel: binding '{fqn}' references undeclared task '{task_name}'"
                );
            };
            let Some(spec) = task.platform(target) else {
                eyre::bail!(
                    "SystemModel: task '{task_name}' has no `{target}` placement sub-table — \
                     the model was resolved for a different target; re-run \
                     `play_launch resolve --target {target}`"
                );
            };
            // An override that states only facts, such as an execution time,
            // schedules nothing. Read as SCHED_OTHER it would take a
            // composable out of its container's real-time thread.
            // An override that states only facts, such as an execution
            // time, schedules nothing: neither a policy, a priority, CPUs, a
            // nice value nor a clamp.
            if spec.sched_class.is_none()
                && spec.core.is_none()
                && spec.cpus.is_none()
                && spec.nice.is_none()
                && spec.uclamp.is_none()
                && spec.priority.level().unwrap_or(0) == 0
            {
                continue;
            }
            if task.class.as_deref() == Some("time_triggered") {
                let msg = format!(
                    "task `{task_name}`: SCHED_DEADLINE not applied in v1 (time_triggered)"
                );
                tracing::warn!("{msg}");
                warnings.push(msg);
            }
            let policy = SchedPolicy::from_sched_class(spec.sched_class.as_deref());
            if matches!(policy, SchedPolicy::Fifo | SchedPolicy::Rr)
                && !spec.priority.level().is_some_and(|p| (1..=99).contains(&p))
            {
                eyre::bail!(
                    "task '{task_name}': RT priority {} out of range 1..=99",
                    spec.priority
                );
            }
            for c in spec.core.iter().chain(spec.cpus.iter().flatten()) {
                if *c as usize >= ncpu {
                    eyre::bail!(
                        "task '{task_name}': CPU {c}, but this host's CPUs are 0 to {}",
                        ncpu - 1
                    );
                }
            }
            // Rebuild a reservation from the portable task head. `up` reads
            // the model, never the platform file, so this is the only path by
            // which runtime/deadline/period reach the apply layer — and a
            // SCHED_DEADLINE policy without them is refused rather than
            // silently downgraded.
            let reservation = if matches!(policy, SchedPolicy::Deadline) {
                let (Some(budget), Some(period)) = (task.budget, task.period) else {
                    eyre::bail!(
                        "task '{task_name}': sched_class SCHED_DEADLINE but the model carries no {}",
                        match (task.budget, task.period) {
                            (None, None) => "budget or period",
                            (None, _) => "budget",
                            _ => "period",
                        }
                    );
                };
                Some(Reservation {
                    // `as_nanos()` directly: the duration already knows its
                    // unit, so the `* 1_000` this replaced is one fewer place
                    // a factor of a thousand can go missing — which is the
                    // entire argument of phase 59, applied to the code that
                    // hands numbers to sched_setattr(2).
                    runtime_ns: budget.as_nanos() as u64,
                    // Implicit deadline when none was decomposed.
                    deadline_ns: task.deadline.unwrap_or(period).as_nanos() as u64,
                    period_ns: period.as_nanos() as u64,
                    overrun: task.deadline_policy.as_deref() == Some("fault"),
                })
            } else {
                None
            };

            by_fqn.insert(
                fqn.clone(),
                AppliedTask {
                    policy,
                    priority: spec.priority.level().unwrap_or(0) as i32,
                    // The nice value of a SCHED_OTHER/SCHED_BATCH task, the
                    // CPUs and the clamp: the model carries them since rlm
                    // v0.3.66 (#0137, GitHub #39).
                    nice: spec.nice.unwrap_or(0),
                    // Never pin a reservation: its CPUs come from the cpuset
                    // partition it is started in.
                    cpus: if reservation.is_some() {
                        None
                    } else {
                        spec.cpus
                            .as_ref()
                            .map(|c| CpuSet::new(c.iter().copied()))
                            .or_else(|| spec.core.map(CpuSet::single))
                    },
                    uclamp: spec.uclamp.map(|u| Uclamp {
                        min: u.min.unwrap_or(0),
                        max: u.max.unwrap_or(1024),
                    }),
                    reservation,
                    task_name: task_name.clone(),
                },
            );
        }

        Ok(SchedPlan {
            by_fqn,
            budgets: model
                .execution
                .bindings
                .iter()
                .filter_map(|(fqn, task)| {
                    let budget = model.execution.tasks.get(task)?.budget?;
                    Some((fqn.clone(), budget.as_nanos() as u64))
                })
                .collect(),
            mode,
            warnings,
            // Phase 45.10 — resolved chains are no longer embedded in the
            // model, so the model-only apply path (`replay --model`) has no
            // chain membership to key the composable co-location warning off:
            // it degrades to empty (best-effort warning, same class of
            // model-path degradation as the launch-tree scope map). The
            // launch/replay-with-dump path (`SchedPlan::build`) still populates
            // this from its fresh derive.
            chain_member_nodes: std::collections::BTreeSet::new(),
        })
    }
}

/// Chain-member composable-node co-location warning, keyed off whichever
/// scheduling source built `plan`: [`SchedPlan::build`] (legacy platform-
/// file path) and [`SchedPlan::from_model`] (Phase 45.5) both populate
/// `plan.chain_member_nodes` directly from their own already-resolved chain
/// data now, so this no longer needs a `ManifestIndex` re-parse fallback for
/// either scheduling source (Phase 45.5 retired the fallback the model path
/// used to need — see `from_model`'s doc comment).
pub fn chain_colocation_warnings_for_plan(
    dump: &LaunchDump,
    container_mode: ContainerMode,
    processes: &ros_launch_resolve::ros::composable_processes::ComposableProcesses,
    plan: &SchedPlan,
) -> Vec<String> {
    // #49: a member with a process of its own shares no executor.
    let shared: BTreeSet<String> = plan
        .chain_member_nodes
        .iter()
        .filter(|n| !processes.own_process(n))
        .cloned()
        .collect();
    // Under `isolated` with no policy every member is its own process, and
    // `shared` is empty; with `default: thread` they are threads, and warned
    // of, whatever the mode is called.
    if shared.is_empty() {
        return Vec::new();
    }
    chain_container_colocation_warnings_of(dump, container_mode, &shared)
}

/// Chain members co-located in a non-isolated container share one OS
/// process and cannot receive distinct scheduling priorities (chain-aware-
/// mapper design step 8, Phase 44.4 §4) — a best-effort warning naming the
/// container and its chain-member composable nodes.
///
/// **Placement decision**: computed here, at launch/replay time
/// (`commands::up`, after `container_contexts`/`SchedPlan` are both
/// built), rather than at `check` time
/// (`ros_launch_resolve::ros::sched_loader::derive_sched_plan`/`check_sched`). `--container-mode`
/// is a *runtime replay flag* with no equivalent at `check` time (`check`
/// only parses+validates a launch file and its contracts — it never decides
/// how containers will actually be spawned), so the mode this warning keys
/// off simply isn't knowable at `check` time. `derive_sched_plan` only
/// exposes the data half of this warning (`chain_member_nodes`, mapper-
/// independent) — the runtime half (container topology + mode) lives here.
///
/// Fires only under `ContainerMode::Observable`/`Stock` — under `Isolated`
/// every composable node is fork+exec'd into its own process (Phase 19.10),
/// so no two nodes ever share a process and co-location is structurally
/// impossible. (The design doc's own wording, "stock (non-isolated)
/// container", predates the `Observable`/`Isolated`/`Stock` three-way split
/// this codebase later grew — `Observable` shares the design doc's failure
/// mode exactly as much as `Stock` does: neither forks per node.)
///
/// Container membership resolution mirrors `builder.rs`'s composable-node
/// target matching (documented in the top-level `CLAUDE.md`, "2026-03-11"
/// changelog entry): exact FQN match first, then a suffix match
/// (`container_fqn.ends_with("/{target_name}")`) for relative targets.
pub fn chain_container_colocation_warnings(
    dump: &LaunchDump,
    container_mode: ContainerMode,
    chain_member_nodes: &BTreeSet<String>,
) -> Vec<String> {
    if container_mode == ContainerMode::Isolated {
        return Vec::new();
    }
    chain_container_colocation_warnings_of(dump, container_mode, chain_member_nodes)
}

/// The warnings for `chain_member_nodes`, every one of them a thread of its
/// container.
fn chain_container_colocation_warnings_of(
    dump: &LaunchDump,
    container_mode: ContainerMode,
    chain_member_nodes: &BTreeSet<String>,
) -> Vec<String> {
    if chain_member_nodes.is_empty() {
        return Vec::new();
    }

    let containers: Vec<String> = dump
        .container
        .iter()
        .filter(|c| !c.name.is_empty())
        .map(|c| fqn_for(dump, Some(c.namespace.as_str()), &c.name, c.scope))
        .collect();

    let mut by_container: std::collections::BTreeMap<String, Vec<String>> =
        std::collections::BTreeMap::new();
    for lc in &dump.load_node {
        if lc.node_name.is_empty() {
            continue;
        }
        let member_fqn = fqn_for(dump, Some(lc.namespace.as_str()), &lc.node_name, lc.scope);
        if !chain_member_nodes.contains(&member_fqn) {
            continue;
        }
        let target = lc.target_container_name.trim();
        let suffix = format!("/{}", target.trim_start_matches('/'));
        let container_fqn = containers
            .iter()
            .find(|fqn| fqn.as_str() == target)
            .or_else(|| containers.iter().find(|fqn| fqn.ends_with(&suffix)))
            .cloned();
        if let Some(container_fqn) = container_fqn {
            by_container
                .entry(container_fqn)
                .or_default()
                .push(member_fqn);
        }
    }

    by_container
        .into_iter()
        .filter(|(_, members)| members.len() >= 2)
        .map(|(container_fqn, mut members)| {
            members.sort();
            format!(
                "scheduling: chain-member composable nodes {members:?} are co-located in \
                 non-isolated container '{container_fqn}' (--container-mode {container_mode:?}) \
                 — they share one process and cannot receive distinct scheduling priorities; \
                 use --container-mode isolated to schedule them independently"
            )
        })
        .collect()
}

/// The `--container-mode` value as it is spelled on the command line, so a
/// message can tell the user what to type. `{mode:?}` prints the Rust variant
/// (`CloneVm`), which is not a flag value.
pub fn container_mode_flag(mode: ContainerMode) -> &'static str {
    match mode {
        ContainerMode::Observable => "observable",
        ContainerMode::Isolated => "isolated",
        ContainerMode::Stock => "stock",
        ContainerMode::CloneVm => "clone-vm",
    }
}

/// One composable node whose derived task the container mode in force cannot
/// apply (issue #0035, phase 80).
///
/// Serialized into `run_info.json` so a later reader — `play_launch measure`
/// above all — can tell a priority that was set on a thread from one that was
/// only ever derived. The model's `execution.bindings` still binds the task;
/// this is the record of what happened to it.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize)]
pub struct UnappliedComposableTask {
    /// The composable's model FQN — the same key `execution.bindings` uses.
    pub node: String,
    /// The container it is loaded into, as an FQN when one matched, else the
    /// target name the launch file wrote.
    pub container: String,
    /// The task's name (`run_info.json` `sched_unapplied[].task`).
    pub task: String,
    /// `sched_class` spelling of the task's policy.
    pub policy: String,
    pub priority: i32,
    /// The `--container-mode` value in force, as spelled on the command line.
    pub container_mode: String,
}

impl UnappliedComposableTask {
    /// The one line the user reads. Names the node, the task it was given, the
    /// container that swallows it, the mode that decided this, and the mode
    /// that would not.
    pub fn message(&self) -> String {
        format!(
            "scheduling: composable '{}' has task '{}' ({} priority {}) but is loaded into \
             container '{}' under --container-mode {} — a composable there is a thread pool \
             inside the container's process, not a process of its own, so the task is NOT \
             applied (the container's own task is what its threads run at); use \
             --container-mode isolated to schedule it independently",
            self.node, self.task, self.policy, self.priority, self.container, self.container_mode
        )
    }
}

/// Every composable that carries a task the container mode in force cannot
/// apply — the decision made BEFORE anything is spawned (issue #0035).
///
/// This is the general case of [`chain_container_colocation_warnings`], which
/// fires only for two-or-more CHAIN MEMBERS sharing a container and therefore
/// never fires at all on the path `up` takes: its input,
/// `plan.chain_member_nodes`, is empty by construction for
/// [`SchedPlan::from_model`], the only plan source `up` has had since 47.B3.
/// The two are kept apart rather than merged because they answer different
/// questions — that one is about distinct priorities WITHIN a chain, this one
/// is about a priority being applied at all — and because deleting a warning
/// is a separate decision from adding the one that covers the user's path.
///
/// Container membership resolution mirrors `builder.rs`'s composable-node
/// target matching: exact FQN first, then a suffix match for a relative
/// target. A target that matches no container is still reported, naming the
/// target as written: the task is dropped either way, and an unresolvable
/// target is its own problem rather than a reason to say nothing.
///
/// `composables` is `(model FQN, target container name)` per composable, in
/// spawn order; `container_fqns` is every container's model FQN.
pub fn composable_tasks_not_applied(
    plan: &SchedPlan,
    container_mode: ContainerMode,
    processes: &ros_launch_resolve::ros::composable_processes::ComposableProcesses,
    composables: &[(String, String)],
    container_fqns: &[String],
) -> Vec<UnappliedComposableTask> {
    // A composable with a process of its own (`isolated`, or the policy's)
    // reaches a pid; `processes`, not the mode's name, says which (#49: with
    // `isolated` and `default: thread` they are threads).

    let mut out = Vec::new();
    for (fqn, target) in composables {
        let Some(task) = plan.for_fqn(fqn) else {
            continue;
        };
        // #49: a composable with a process of its own reaches a pid.
        if processes.own_process(fqn) {
            continue;
        }
        let target = target.trim();
        let suffix = format!("/{}", target.trim_start_matches('/'));
        let container = container_fqns
            .iter()
            .find(|c| c.as_str() == target)
            .or_else(|| container_fqns.iter().find(|c| c.ends_with(&suffix)))
            .cloned()
            .unwrap_or_else(|| target.to_string());
        out.push(UnappliedComposableTask {
            node: fqn.clone(),
            container,
            task: task.task_name.clone(),
            policy: task.policy.name().to_string(),
            priority: task.priority,
            container_mode: container_mode_flag(container_mode).to_string(),
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dump_with_node_and_composable() -> LaunchDump {
        let json = serde_json::json!({
            "node": [{
                "executable": "ndt_localizer",
                "name": "ndt_localizer",
                "exec_name": "ndt_localizer",
                "namespace": "/control",
                "params_files": [],
                "cmd": [],
                "scope": 0
            }],
            "load_node": [{
                "package": "my_pkg",
                "plugin": "my_pkg::MyNode",
                "target_container_name": "my_container",
                "node_name": "my_node",
                "namespace": "/control",
                "scope": 0
            }],
            "container": [],
            "lifecycle_node": [],
            "file_data": {},
            "scopes": [
                {"id": 0, "ns": "/", "parent": null}
            ]
        });
        serde_json::from_value(json).expect("valid LaunchDump")
    }

    /// RAII guard that removes the wrapped path on drop, including on panic
    /// (e.g. an `assert!`/`expect` failure partway through a test body) —
    /// unlike a manual `remove_file` call after `f(&path)`, which is skipped
    /// entirely if `f` unwinds.
    struct TempFileGuard(std::path::PathBuf);

    impl Drop for TempFileGuard {
        fn drop(&mut self) {
            let _ = std::fs::remove_file(&self.0);
        }
    }

    /// Write `contents` to a unique temp file, run `f` with its path, then remove it
    /// (even if `f` panics).
    fn with_temp_yaml<F: FnOnce(&Path)>(contents: &str, f: F) {
        let path = std::env::temp_dir().join(format!(
            "play_launch_sched_plan_test_{}_{}.system.posix.yaml",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::write(&path, contents).expect("write temp platform file");
        let guard = TempFileGuard(path);
        f(&guard.0);
    }

    #[test]
    fn resolves_regular_node_and_composable_into_applied_task_with_no_warning() {
        let dump = dump_with_node_and_composable();
        let yaml = r#"
target: posix
priority_assignment: manual
overrides:
  "/control/ndt_localizer": { priority: 80, sched_class: SCHED_FIFO }
  "/control/my_node": { priority: 80, sched_class: SCHED_FIFO }
"#;
        with_temp_yaml(yaml, |path| {
            let plan = SchedPlan::build(&dump, None, path, "posix", SchedApplyMode::Warn)
                .expect("build plan");

            let applied = plan
                .for_fqn("/control/ndt_localizer")
                .expect("regular node should be in plan");
            assert_eq!(applied.policy, SchedPolicy::Fifo);
            assert_eq!(applied.priority, 80);
            // An override places the node in a task of its own name.
            assert_eq!(applied.task_name, "/control/ndt_localizer");

            // Composables are now scheduled like any other member (phase
            // 38.9): present in the plan, no "not applied" warning.
            let composable_applied = plan
                .for_fqn("/control/my_node")
                .expect("composable should be in plan");
            assert_eq!(composable_applied.policy, SchedPolicy::Fifo);
            assert_eq!(composable_applied.priority, 80);

            assert!(
                plan.warnings.is_empty(),
                "expected no warnings, got: {:?}",
                plan.warnings
            );
        });
    }

    #[test]
    fn unassigned_node_in_default_task_has_no_applied_entry() {
        let dump = dump_with_node_and_composable();
        // No overrides: `manual` derives nothing, so everything lands in the default task.
        let yaml = "target: posix\npriority_assignment: manual\n";
        with_temp_yaml(yaml, |path| {
            let plan = SchedPlan::build(&dump, None, path, "posix", SchedApplyMode::Off)
                .expect("build plan");
            assert!(plan.for_fqn("/control/ndt_localizer").is_none());
            assert!(plan.for_fqn("/control/my_node").is_none());
        });
    }

    #[test]
    fn rejects_rt_priority_zero_at_build_time() {
        let dump = dump_with_node_and_composable();
        let yaml = r#"
target: posix
priority_assignment: manual
overrides:
  "/control/ndt_localizer": { priority: 0, sched_class: SCHED_FIFO }
"#;
        with_temp_yaml(yaml, |path| {
            // Strict/Warn/Off all validate the same: a malformed spec is a
            // spec bug, not a runtime condition, so `build` errors uniformly
            // regardless of mode. Using `Warn` here is representative.
            let err = SchedPlan::build(&dump, None, path, "posix", SchedApplyMode::Warn)
                .expect_err("priority 0 should be rejected at build time");
            let msg = err.to_string();
            assert!(
                msg.contains("control") && msg.contains("priority") && msg.contains("0"),
                "expected a message naming the task and the bad priority, got: {msg}"
            );
        });
    }

    #[test]
    fn rejects_rt_priority_that_only_looks_valid_after_i32_truncation() {
        // 2^32 + 20 truncates to 20 (in range) as i32, but the raw i64 is
        // nonsensical and must be rejected — guards against validating the
        // narrowed value instead of the authored one.
        let dump = dump_with_node_and_composable();
        let yaml = r#"
target: posix
priority_assignment: manual
overrides:
  "/control/ndt_localizer": { priority: 4294967316, sched_class: SCHED_FIFO }
"#;
        with_temp_yaml(yaml, |path| {
            let _ = SchedPlan::build(&dump, None, path, "posix", SchedApplyMode::Warn)
                .expect_err("i64 priority 2^32+20 must be rejected, not truncated to 20");
        });
    }

    #[test]
    fn rejects_rt_priority_above_range_at_build_time() {
        let dump = dump_with_node_and_composable();
        let yaml = r#"
target: posix
priority_assignment: manual
overrides:
  "/control/ndt_localizer": { priority: 100, sched_class: SCHED_FIFO }
"#;
        with_temp_yaml(yaml, |path| {
            let err = SchedPlan::build(&dump, None, path, "posix", SchedApplyMode::Strict)
                .expect_err("priority 100 should be rejected at build time");
            let msg = err.to_string();
            assert!(
                msg.contains("control") && msg.contains("100"),
                "expected a message naming the task and the bad priority, got: {msg}"
            );
        });
    }

    #[test]
    fn rejects_core_beyond_available_cpus_at_build_time() {
        let dump = dump_with_node_and_composable();
        // 999 is far beyond any real machine's CPU count.
        let yaml = r#"
target: posix
priority_assignment: manual
overrides:
  "/control/ndt_localizer": { priority: 20, core: 999 }
"#;
        with_temp_yaml(yaml, |path| {
            // Off mode also errors — validation is unconditional on mode,
            // since a bad core is a spec bug regardless of whether apply is
            // even attempted.
            let err = SchedPlan::build(&dump, None, path, "posix", SchedApplyMode::Off)
                .expect_err("core 999 should be rejected at build time even in Off mode");
            let msg = err.to_string();
            assert!(
                msg.contains("control") && msg.contains("999"),
                "expected a message naming the task and the bad core, got: {msg}"
            );
        });
    }

    #[test]
    fn valid_task_builds_successfully() {
        let dump = dump_with_node_and_composable();
        let yaml = r#"
target: posix
priority_assignment: manual
overrides:
  "/control/ndt_localizer": { priority: 20, sched_class: SCHED_FIFO, core: 0 }
"#;
        with_temp_yaml(yaml, |path| {
            let plan = SchedPlan::build(&dump, None, path, "posix", SchedApplyMode::Strict)
                .expect("valid task (prio 20, core 0) should build fine");
            let applied = plan
                .for_fqn("/control/ndt_localizer")
                .expect("node should be in plan");
            assert_eq!(applied.priority, 20);
            assert_eq!(applied.cpus, Some(CpuSet::single(0)));
        });
    }
}

#[cfg(test)]
mod model_tests {
    use super::*;

    fn model_with_binding(target_table: bool) -> ros_launch_manifest_model::SystemModel {
        let mut m = ros_launch_manifest_model::SystemModel::default();
        let mut task = ros_launch_manifest_sched::TaskDef {
            class: Some("real_time".to_string()),
            ..Default::default()
        };
        if target_table {
            task.posix = Some(ros_launch_manifest_sched::TaskPlatformSpec {
                priority: 40.into(),
                stack_bytes: None,
                core: Some(0),
                cpus: None,
                nice: None,
                uclamp: None,
                sched_class: Some("SCHED_FIFO".to_string()),
                preempt_threshold: None,
                deadline: None,
                budget: None,
                period: None,
                time_slice: None,
            });
        }
        m.execution.tasks.insert("ctrl".to_string(), task);
        m.execution
            .bindings
            .insert("/a/control_node".to_string(), "ctrl".to_string());
        m
    }

    #[test]
    fn from_model_binds_applied_task() {
        let plan = SchedPlan::from_model(&model_with_binding(true), "posix", SchedApplyMode::Warn)
            .expect("plan");
        let t = plan.for_fqn("/a/control_node").expect("bound");
        assert_eq!(t.priority, 40);
        assert_eq!(t.cpus, Some(CpuSet::single(0)));
        assert_eq!(t.task_name, "ctrl");
        assert!(matches!(t.policy, SchedPolicy::Fifo));
    }

    /// `overrides.<node>: { budget: 5ms }` is an execution time and no schedule.
    #[test]
    fn a_budget_alone_schedules_nothing_and_is_kept() {
        let mut m = model_with_binding(true);
        let task = m.execution.tasks.get_mut("ctrl").unwrap();
        task.budget = Some("5ms".parse().unwrap());
        let spec = task.posix.as_mut().unwrap();
        (spec.sched_class, spec.core, spec.priority) = (None, None, Default::default());
        let plan = SchedPlan::from_model(&m, "posix", SchedApplyMode::Strict).expect("plan");
        assert!(plan.for_fqn("/a/control_node").is_none());
        assert_eq!(plan.budget_ns("/a/control_node"), Some(5_000_000));
    }

    /// A `time_triggered` task reaches the plan only through a model's
    /// `execution.tasks` since the legacy `.toml` bridge is gone (rlm
    /// v0.3.0); it is applied as its placement says and warned about.
    #[test]
    fn from_model_time_triggered_task_warns() {
        let mut m = model_with_binding(true);
        m.execution.tasks.get_mut("ctrl").unwrap().class = Some("time_triggered".to_string());
        let plan = SchedPlan::from_model(&m, "posix", SchedApplyMode::Warn).expect("plan");
        assert!(
            plan.warnings
                .iter()
                .any(|w| w.contains("time_triggered") && w.contains("ctrl")),
            "expected a time_triggered warning, got: {:?}",
            plan.warnings
        );
    }

    #[test]
    fn from_model_missing_target_table_fails_loud() {
        let err = SchedPlan::from_model(&model_with_binding(false), "posix", SchedApplyMode::Warn)
            .unwrap_err();
        assert!(
            err.to_string().contains("no `posix` placement"),
            "got: {err}"
        );
    }

    // ── Phase 44.4 (review Important-4): container co-location warning ──

    /// A container with two composable chain members plus one non-chain
    /// composable — the co-location warning must name the container and
    /// exactly the two chain members.
    fn dump_with_colocated_chain_members() -> LaunchDump {
        let json = serde_json::json!({
            "node": [],
            "load_node": [
                {
                    "package": "p",
                    "plugin": "p::A",
                    "target_container_name": "shared_container",
                    "node_name": "chain_a",
                    "namespace": "/perception",
                    "scope": 0
                },
                {
                    "package": "p",
                    "plugin": "p::B",
                    "target_container_name": "shared_container",
                    "node_name": "chain_b",
                    "namespace": "/perception",
                    "scope": 0
                },
                {
                    "package": "p",
                    "plugin": "p::C",
                    "target_container_name": "shared_container",
                    "node_name": "bystander",
                    "namespace": "/perception",
                    "scope": 0
                }
            ],
            "container": [{
                "executable": "component_container",
                "package": "rclcpp_components",
                "name": "shared_container",
                "namespace": "/perception",
                "params_files": [],
                "cmd": [],
                "scope": 0
            }],
            "lifecycle_node": [],
            "file_data": {},
            "scopes": [
                {"id": 0, "ns": "/", "parent": null}
            ]
        });
        serde_json::from_value(json).expect("valid LaunchDump")
    }

    fn chain_members() -> BTreeSet<String> {
        BTreeSet::from([
            "/perception/chain_a".to_string(),
            "/perception/chain_b".to_string(),
        ])
    }

    #[test]
    fn colocation_warning_fires_for_stock_mode_names_container_and_members() {
        let dump = dump_with_colocated_chain_members();
        let warnings =
            chain_container_colocation_warnings(&dump, ContainerMode::Stock, &chain_members());
        assert_eq!(warnings.len(), 1, "got: {warnings:?}");
        let w = &warnings[0];
        assert!(w.contains("/perception/shared_container"), "{w}");
        assert!(
            w.contains("/perception/chain_a") && w.contains("/perception/chain_b"),
            "{w}"
        );
        assert!(
            !w.contains("bystander"),
            "non-chain member must not be named: {w}"
        );
    }

    #[test]
    fn colocation_warning_silent_for_isolated_mode() {
        let dump = dump_with_colocated_chain_members();
        let warnings =
            chain_container_colocation_warnings(&dump, ContainerMode::Isolated, &chain_members());
        assert!(warnings.is_empty(), "got: {warnings:?}");
    }

    #[test]
    fn colocation_warning_silent_for_single_chain_member_in_container() {
        let dump = dump_with_colocated_chain_members();
        let one = BTreeSet::from(["/perception/chain_a".to_string()]);
        let warnings = chain_container_colocation_warnings(&dump, ContainerMode::Stock, &one);
        assert!(
            warnings.is_empty(),
            "one member co-locates with nothing: {warnings:?}"
        );
    }

    #[test]
    fn colocation_warning_suffix_matches_relative_container_target() {
        // Same shape but with a relative target name ("shared_container")
        // while the container's FQN is "/perception/shared_container" —
        // exercises the suffix-match fallback (mirrors builder.rs).
        let dump = dump_with_colocated_chain_members();
        // dump already uses the relative target — assert the exact-match
        // branch did NOT silently save us: the target "shared_container"
        // != FQN "/perception/shared_container", so a hit proves suffix
        // matching worked.
        let warnings =
            chain_container_colocation_warnings(&dump, ContainerMode::Stock, &chain_members());
        assert_eq!(warnings.len(), 1, "suffix match must resolve the container");
    }

    /// Phase 45.10: the resolved chain structure is no longer embedded in the
    /// model (`execution.sched` removed), so the model-only apply path
    /// (`SchedPlan::from_model`, used by `replay --model`) has no chain
    /// membership and its composable co-location warning DEGRADES to empty —
    /// a best-effort warning, same class of model-path degradation as the
    /// launch-tree scope map. The launch/replay-with-dump path
    /// (`SchedPlan::build`) still fires it from a fresh derive
    /// (`colocation_warning_fires` above).
    #[test]
    fn from_model_degrades_colocation_warning_to_empty() {
        let dump = dump_with_colocated_chain_members();
        let model = model_with_binding(true);
        let plan =
            SchedPlan::from_model(&model, "posix", SchedApplyMode::Warn).expect("build plan");
        assert!(
            plan.chain_member_nodes.is_empty(),
            "model path carries no chain membership since Phase 45.10"
        );
        let warnings = chain_colocation_warnings_for_plan(
            &dump,
            ContainerMode::Stock,
            &Default::default(),
            &plan,
        );
        assert!(
            warnings.is_empty(),
            "co-location warning degrades to empty on the model path: {warnings:?}"
        );
    }

    /// A model with no scheduling bindings still produces an empty
    /// `chain_member_nodes` and never panics.
    #[test]
    fn from_model_with_no_sched_layer_has_empty_chain_member_nodes() {
        let model = model_with_binding(true);
        let plan = SchedPlan::from_model(&model, "posix", SchedApplyMode::Warn).expect("plan");
        assert!(plan.chain_member_nodes.is_empty());
    }

    // ── Phase 80 / issue #0035: a task the container mode cannot apply ──

    /// Two composables and a bystander with no task, all in one container.
    fn model_with_composable_bindings() -> ros_launch_manifest_model::SystemModel {
        let mut m = ros_launch_manifest_model::SystemModel::default();
        let mut task = ros_launch_manifest_sched::TaskDef {
            class: Some("real_time".to_string()),
            ..Default::default()
        };
        task.posix = Some(ros_launch_manifest_sched::TaskPlatformSpec {
            priority: 39.into(),
            stack_bytes: None,
            core: None,
            cpus: None,
            nice: None,
            uclamp: None,
            sched_class: Some("SCHED_FIFO".to_string()),
            preempt_threshold: None,
            deadline: None,
            budget: None,
            period: None,
            time_slice: None,
        });
        m.execution.tasks.insert("rt".to_string(), task);
        for fqn in ["/perception/chain_a", "/perception/chain_b"] {
            m.execution
                .bindings
                .insert(fqn.to_string(), "rt".to_string());
        }
        m
    }

    fn composables() -> Vec<(String, String)> {
        vec![
            (
                "/perception/chain_a".to_string(),
                "shared_container".to_string(),
            ),
            (
                "/perception/chain_b".to_string(),
                "shared_container".to_string(),
            ),
            // No binding — must not be reported.
            (
                "/perception/bystander".to_string(),
                "shared_container".to_string(),
            ),
        ]
    }

    #[test]
    fn unapplied_composable_tasks_named_under_stock() {
        let plan = SchedPlan::from_model(
            &model_with_composable_bindings(),
            "posix",
            SchedApplyMode::Warn,
        )
        .expect("plan");
        let containers = vec!["/perception/shared_container".to_string()];
        let mut got = composable_tasks_not_applied(
            &plan,
            ContainerMode::Stock,
            &Default::default(),
            &composables(),
            &containers,
        );
        got.sort_by(|a, b| a.node.cmp(&b.node));
        assert_eq!(got.len(), 2, "got: {got:?}");
        assert_eq!(got[0].node, "/perception/chain_a");
        // Suffix match resolved the relative target to the container's FQN.
        assert_eq!(got[0].container, "/perception/shared_container");
        assert_eq!(got[0].task, "rt");
        assert_eq!(got[0].policy, "SCHED_FIFO");
        assert_eq!(got[0].priority, 39);
        assert_eq!(got[0].container_mode, "stock");
        assert!(
            got.iter().all(|u| u.node != "/perception/bystander"),
            "a composable with no task has nothing to drop: {got:?}"
        );
        let msg = got[0].message();
        assert!(msg.contains("/perception/chain_a"), "{msg}");
        assert!(msg.contains("--container-mode isolated"), "{msg}");
    }

    /// The single-composable case the co-location warning misses by design
    /// (`members.len() >= 2`) — this one must still report it.
    #[test]
    fn unapplied_composable_tasks_report_a_lone_composable() {
        let plan = SchedPlan::from_model(
            &model_with_composable_bindings(),
            "posix",
            SchedApplyMode::Warn,
        )
        .expect("plan");
        let got = composable_tasks_not_applied(
            &plan,
            ContainerMode::Observable,
            &Default::default(),
            &composables()[..1],
            &["/perception/shared_container".to_string()],
        );
        assert_eq!(got.len(), 1, "got: {got:?}");
        assert_eq!(got[0].container_mode, "observable");
    }

    /// Under `isolated` every composable is fork+exec'd and gets its task, so
    /// there is nothing to report. This is the assertion that stops the
    /// silent regression: a future change that warns here would warn on the
    /// default path, for a task that IS applied.
    #[test]
    fn unapplied_composable_tasks_empty_under_isolated() {
        let plan = SchedPlan::from_model(
            &model_with_composable_bindings(),
            "posix",
            SchedApplyMode::Warn,
        )
        .expect("plan");
        let got = composable_tasks_not_applied(
            &plan,
            ContainerMode::Isolated,
            &ros_launch_resolve::ros::composable_processes::ComposableProcesses::All,
            &composables(),
            &["/perception/shared_container".to_string()],
        );
        assert!(got.is_empty(), "got: {got:?}");
        // #49: `isolated` with `default: thread` forks nothing: every task
        // is a thread's, and reported.
        let threads = composable_tasks_not_applied(
            &plan,
            ContainerMode::Isolated,
            &ros_launch_resolve::ros::composable_processes::ComposableProcesses::None,
            &composables(),
            &["/perception/shared_container".to_string()],
        );
        assert!(!threads.is_empty());
    }

    /// #49: under `observable` with a policy, a composable given a process
    /// of its own gets its task, and only the threads are reported.
    #[test]
    fn unapplied_composable_tasks_skip_a_composable_with_its_own_process() {
        let plan = SchedPlan::from_model(
            &model_with_composable_bindings(),
            "posix",
            SchedApplyMode::Warn,
        )
        .expect("plan");
        let all = composable_tasks_not_applied(
            &plan,
            ContainerMode::Observable,
            &Default::default(),
            &composables(),
            &["/perception/shared_container".to_string()],
        );
        assert!(!all.is_empty());
        let isolated = all[0].node.clone();
        let decide = isolated.clone();
        let got = composable_tasks_not_applied(
            &plan,
            ContainerMode::Observable,
            &ros_launch_resolve::ros::composable_processes::ComposableProcesses::Only(
                std::sync::Arc::new(move |n: &str| n == decide),
            ),
            &composables(),
            &["/perception/shared_container".to_string()],
        );
        assert_eq!(got.len(), all.len() - 1);
        assert!(got.iter().all(|t| t.node != isolated), "got: {got:?}");
    }

    /// A target that resolves to no container is still reported — the task is
    /// dropped either way — naming the target as the launch file wrote it.
    #[test]
    fn unapplied_composable_tasks_report_unresolvable_target() {
        let plan = SchedPlan::from_model(
            &model_with_composable_bindings(),
            "posix",
            SchedApplyMode::Warn,
        )
        .expect("plan");
        let got = composable_tasks_not_applied(
            &plan,
            ContainerMode::Stock,
            &Default::default(),
            &composables(),
            &[],
        );
        assert_eq!(got.len(), 2, "got: {got:?}");
        assert_eq!(got[0].container, "shared_container");
    }
}
