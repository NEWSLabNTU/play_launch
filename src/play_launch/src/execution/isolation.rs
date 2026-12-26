//! Which composables get a process of their own (play_launch #49).
//!
//! `container.isolation` names a boundary per composable, matched on its
//! FQN: `isolate` forces a process, `inline` (which wins) forces a thread,
//! and `default` decides the rest, falling back to what `--container-mode`
//! means (`isolated`: every composable a process; `observable`: none).
//! `stock` containers are not ours and take no policy; `clone-vm` keeps its
//! own model.
//!
//! One resolution, read by every caller: the spawn (which container starts
//! with `--isolated --isolation-default thread`, which load carries
//! `play_launch.boundary=process`), and the checks, through
//! `ros_launch_resolve`'s `ComposableProcesses`, so `check` reasons about
//! the processes `launch` creates.

use crate::cli::options::ContainerMode;
use eyre::{Result, eyre};
use glob::Pattern;
use ros_launch_manifest_model::SystemModel;
use ros_launch_resolve::ros::composable_processes::ComposableProcesses;
use serde::Deserialize;

/// A composable's boundary: a thread of its container, or a process of its
/// own.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Boundary {
    Thread,
    Process,
}

/// `container:` in the runtime configuration.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ContainerSettings {
    #[serde(default)]
    pub isolation: IsolationSettings,
}

/// `container.isolation:`.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct IsolationSettings {
    /// The boundary of a composable no list names. Absent: what
    /// `--container-mode` means.
    #[serde(default)]
    pub default: Option<Boundary>,
    /// Globs over composable FQNs given a process of their own.
    #[serde(default)]
    pub isolate: Vec<String>,
    /// Globs over composable FQNs kept as threads; wins over `isolate`.
    #[serde(default)]
    pub inline: Vec<String>,
}

impl IsolationSettings {
    /// Whether anything is set: an empty section is today's behaviour.
    pub fn is_empty(&self) -> bool {
        self.default.is_none() && self.isolate.is_empty() && self.inline.is_empty()
    }
}

/// The policy, compiled.
#[derive(Debug, Clone)]
pub struct Isolation {
    mode: ContainerMode,
    default: Boundary,
    isolate: Vec<Pattern>,
    inline: Vec<Pattern>,
}

fn globs(key: &str, raw: &[String]) -> Result<Vec<Pattern>> {
    raw.iter()
        .map(|g| {
            Pattern::new(g)
                .map_err(|e| eyre!("container.isolation.{key}: `{g}` is not a glob: {e}"))
        })
        .collect()
}

impl Isolation {
    pub fn new(mode: ContainerMode, settings: &IsolationSettings) -> Result<Self> {
        let default = settings.default.unwrap_or(match mode {
            ContainerMode::Isolated => Boundary::Process,
            _ => Boundary::Thread,
        });
        Ok(Self {
            mode,
            default,
            isolate: globs("isolate", &settings.isolate)?,
            inline: globs("inline", &settings.inline)?,
        })
    }

    /// Whether the policy applies at all: only to our own container, in the
    /// two modes that fork or thread a composable.
    fn applies(&self) -> bool {
        matches!(
            self.mode,
            ContainerMode::Observable | ContainerMode::Isolated
        )
    }

    /// The boundary of the composable `fqn`. `None` where no policy applies
    /// (`stock`, `clone-vm`).
    pub fn of(&self, fqn: &str) -> Option<Boundary> {
        if !self.applies() {
            return None;
        }
        if self.inline.iter().any(|p| p.matches(fqn)) {
            return Some(Boundary::Thread);
        }
        if self.isolate.iter().any(|p| p.matches(fqn)) {
            return Some(Boundary::Process);
        }
        Some(self.default)
    }

    /// Whether every composable is decided by the default alone, so a
    /// container needs no per-load boundary.
    fn uniform(&self) -> bool {
        self.isolate.is_empty() && self.inline.is_empty()
    }

    /// Which composables run in a process of their own, for the spawn and
    /// the checks. `isolated` and `observable` with no lists give `All` and
    /// `None`, exactly what the bool they replace gave.
    pub fn composable_processes(&self) -> ComposableProcesses {
        if !self.applies() {
            return ComposableProcesses::Stock;
        }
        if self.uniform() {
            return ComposableProcesses::from_mode(self.default == Boundary::Process);
        }
        let policy = self.clone();
        ComposableProcesses::Only(std::sync::Arc::new(move |fqn: &str| {
            policy.of(fqn) == Some(Boundary::Process)
        }))
    }
}

/// The container a composable's target names, as the spawn's coordinator
/// resolves it (`find_container`): the exact absolute name, else one whose
/// name ends with the relative target.
fn resolve_container<'a>(containers: &[&'a str], target: &str) -> Option<&'a str> {
    let bare = target.trim_start_matches('/');
    let absolute = format!("/{bare}");
    let suffix = format!("/{bare}");
    containers
        .iter()
        .find(|c| **c == absolute)
        .or_else(|| containers.iter().find(|c| c.ends_with(&suffix)))
        .copied()
}

/// The extra argument naming the cgroup leaf a composable's process starts
/// in, read by `play_launch_container`'s fork path.
pub const CGROUP_ARG: &str = "play_launch.cgroup";

/// Give each isolated composable a cgroup leaf of its own under its split
/// container's group (#49), with the limits `cgroups.limits` gives its FQN,
/// and name it in the composable's load (`play_launch.cgroup`). A container
/// that is not split (no grouping, or one that forks nothing) gives its
/// composables none: they join the container's group, as before.
pub fn composable_leaves(
    containers: &[crate::execution::context::NodeContainerContext],
    loads: &mut [crate::execution::context::ComposableNodeContext],
    processes: &ComposableProcesses,
    limits: Option<&crate::execution::cgroup::LimitRules>,
) {
    let keys: Vec<&str> = containers
        .iter()
        .filter_map(|c| c.node_context.model_fqn.as_deref())
        .collect();
    // Which composable has each leaf: two names that sanitize alike
    // (`/a/b`, `/a_b`) would share one, and one's limit the other's.
    let mut taken: std::collections::HashMap<std::path::PathBuf, String> = Default::default();
    for load in loads.iter_mut() {
        let Some(fqn) = load.model_fqn.clone() else {
            continue;
        };
        if !processes.own_process(&fqn) {
            continue;
        }
        let Some(group) = resolve_container(&keys, &load.record.target_container_name)
            .and_then(|key| {
                containers
                    .iter()
                    .find(|c| c.node_context.model_fqn.as_deref() == Some(key))
            })
            .and_then(|c| c.children_group.as_ref())
        else {
            // No split group: no cgroups here (the default), or a split that
            // failed and said so. A limit configured for it is not applied.
            if limits.is_some_and(|r| !r.for_member(&fqn).is_empty())
                && containers.iter().any(|c| c.children_group.is_some())
            {
                tracing::warn!(
                    "cgroups: {fqn}: its container has no group of its own for isolated \
                     composables; the limit configured for it is not applied"
                );
            }
            continue;
        };
        let path = crate::execution::cgroup::CgroupTree::composable_leaf_path(group, &fqn);
        if let Some(other) = taken.get(&path) {
            tracing::warn!(
                "cgroups: {fqn} and {other} would share the cgroup leaf {}; {fqn} runs in \
                 its container's group, without a limit of its own",
                path.display()
            );
            continue;
        }
        let leaf = match crate::execution::cgroup::CgroupTree::composable_leaf(group, &fqn) {
            Ok(leaf) => leaf,
            Err(e) => {
                tracing::warn!(
                    "cgroups: {fqn}: cannot create its leaf {}: {e}; it runs in its \
                     container's group, without a limit of its own",
                    path.display()
                );
                continue;
            }
        };
        taken.insert(leaf.clone(), fqn.clone());
        if let Some(rules) = limits {
            let l = rules.for_member(&fqn);
            if !l.is_empty() {
                let applied = l.apply(&leaf);
                if applied.is_empty() {
                    tracing::warn!("cgroups: no limit could be set for {fqn}");
                } else {
                    tracing::info!("cgroups: {fqn}: {}", applied.join(", "));
                }
            }
        }
        load.record
            .extra_args
            .insert(CGROUP_ARG.to_string(), leaf.to_string_lossy().into_owned());
    }
}

/// Whether the container a composable targets (relative or absolute, as
/// written) forks composables under `processes`: then it runs the isolated
/// manager, whose executor is not the ranked one, for its thread
/// composables too.
pub fn target_forks(model: &SystemModel, target: &str, processes: &ComposableProcesses) -> bool {
    let containers: Vec<&str> = model
        .structure
        .nodes
        .iter()
        .filter(|(_, n)| n.is_container)
        .map(|(k, _)| k.as_str())
        .collect();
    resolve_container(&containers, target)
        .is_some_and(|c| container_boundaries(model, c, processes).0)
}

/// The answer a run spawns under, from its own configuration and the one
/// its model records (`ComposableProcesses::recorded`): a model built under
/// a per-composable policy and spawned without one keeps that policy, so
/// `up <model>` spawns what was checked. A run that states its own policy
/// uses it, and says which composables it moves.
pub fn reconcile(
    model: &SystemModel,
    mode: ContainerMode,
    configured: ComposableProcesses,
    recorded: Option<ComposableProcesses>,
    configured_is_default: bool,
    mode_given_explicitly: bool,
) -> ComposableProcesses {
    let Some(recorded) = recorded else {
        return configured;
    };
    // Containers that are not ours take no boundary at all.
    if matches!(mode, ContainerMode::Stock | ContainerMode::CloneVm) {
        tracing::warn!(
            "container.isolation: the model records a boundary per composable, which \
             --container-mode {} cannot give; every composable runs in its container's \
             process",
            crate::execution::sched_plan::container_mode_flag(mode)
        );
        return ComposableProcesses::None;
    }
    // An explicit `--container-mode` is the run's own answer, as a policy is.
    if configured_is_default && !mode_given_explicitly {
        tracing::info!(
            "container.isolation: spawning each composable with the boundary its model \
             records"
        );
        return recorded;
    }
    let moved: Vec<&str> = model
        .structure
        .nodes
        .iter()
        .filter(|(_, n)| n.plugin.is_some() && n.container.is_some())
        .map(|(k, _)| k.as_str())
        .filter(|k| configured.own_process(k) != recorded.own_process(k))
        .collect();
    if !moved.is_empty() {
        tracing::warn!(
            "container.isolation: this run's configuration or --container-mode gives {} \
             composable(s) another boundary than the model was checked with, and is used: {}",
            moved.len(),
            moved.join(", ")
        );
    }
    configured
}

/// The policy a configuration file states for `mode`, for the verbs that
/// read no other part of it (`check`, `resolve`, the model `launch` builds):
/// `container.isolation` only. No file: the mode alone.
pub fn from_config_file(mode: ContainerMode, path: Option<&std::path::Path>) -> Result<Isolation> {
    Isolation::new(mode, &settings_from_config_file(path)?)
}

/// `container.isolation` as a configuration file writes it; no file, none.
pub fn settings_from_config_file(path: Option<&std::path::Path>) -> Result<IsolationSettings> {
    Ok(match path {
        None => IsolationSettings::default(),
        Some(path) => {
            let text = std::fs::read_to_string(path)
                .map_err(|e| eyre!("reading {}: {e}", path.display()))?;
            serde_yaml_ng::from_str::<crate::cli::config::RuntimeConfig>(&text)
                .map_err(|e| eyre!("parsing {}: {e}", path.display()))?
                .container
                .isolation
        }
    })
}

/// The extra argument naming a composable's boundary in its LoadNode
/// request, under a per-composable policy only: `play_launch.boundary`,
/// read by `play_launch_container`'s isolated manager. Under `All` or
/// `None` a load names none, and its container's mode decides, as before.
pub fn boundary_arg(fqn: &str, processes: &ComposableProcesses) -> Option<(String, String)> {
    let ComposableProcesses::Only(_) = processes else {
        return None;
    };
    let boundary = if processes.own_process(fqn) {
        "process"
    } else {
        "thread"
    };
    Some((BOUNDARY_ARG.to_string(), boundary.to_string()))
}

/// The extra argument `boundary_arg` writes.
pub use ros_launch_resolve::ros::composable_processes::BOUNDARY_ARG;

/// For the container `container` (a model key): whether it forks any
/// composable, and whether it may hold threads beside them (under a
/// per-composable policy, always, so every load names its boundary). A
/// composable names its container absolute, or relative and matched by
/// suffix as the spawn's container matching does.
pub fn container_boundaries(
    model: &SystemModel,
    container: &str,
    processes: &ComposableProcesses,
) -> (bool, bool) {
    match processes {
        ComposableProcesses::None | ComposableProcesses::Stock => (false, false),
        ComposableProcesses::All => (true, false),
        ComposableProcesses::Only(_) => {
            let containers: Vec<&str> = model
                .structure
                .nodes
                .iter()
                .filter(|(_, n)| n.is_container)
                .map(|(k, _)| k.as_str())
                .collect();
            let forks = model.structure.nodes.iter().any(|(key, node)| {
                node.container
                    .as_deref()
                    .and_then(|c| resolve_container(&containers, c))
                    == Some(container)
                    && processes.own_process(key)
            });
            (forks, forks)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn settings(default: Option<Boundary>, isolate: &[&str], inline: &[&str]) -> IsolationSettings {
        IsolationSettings {
            default,
            isolate: isolate.iter().map(|s| s.to_string()).collect(),
            inline: inline.iter().map(|s| s.to_string()).collect(),
        }
    }

    #[test]
    fn the_mode_alone_gives_what_it_always_gave() {
        let empty = IsolationSettings::default();
        let iso = Isolation::new(ContainerMode::Isolated, &empty).unwrap();
        let obs = Isolation::new(ContainerMode::Observable, &empty).unwrap();
        let stock = Isolation::new(ContainerMode::Stock, &empty).unwrap();
        assert_eq!(iso.of("/a"), Some(Boundary::Process));
        assert_eq!(obs.of("/a"), Some(Boundary::Thread));
        assert_eq!(stock.of("/a"), None);
    }

    #[test]
    fn inline_wins_over_isolate_and_both_over_the_default() {
        let s = settings(None, &["/perception/**"], &["/perception/monitor_*"]);
        let p = Isolation::new(ContainerMode::Observable, &s).unwrap();
        assert_eq!(
            p.of("/perception/lidar/centerpoint"),
            Some(Boundary::Process)
        );
        assert_eq!(p.of("/perception/monitor_a"), Some(Boundary::Thread));
        assert_eq!(p.of("/planning/x"), Some(Boundary::Thread));
        let p = Isolation::new(ContainerMode::Stock, &s).unwrap();
        assert_eq!(p.of("/perception/lidar/centerpoint"), None);
    }

    fn model() -> SystemModel {
        SystemModel::from_yaml_str(
            "meta:\n  version: 7\nstructure:\n  nodes:\n    /perception/c:\n      scope: s\n      is_container: true\n    /perception/det:\n      scope: s\n      plugin: p::Det\n      container: c\n    /perception/mon:\n      scope: s\n      plugin: p::Mon\n      container: /perception/c\n    /other/d:\n      scope: s\n      is_container: true\n    /other/x:\n      scope: s\n      plugin: p::X\n      container: /other/d\n",
        )
        .expect("a model")
    }

    #[test]
    fn only_a_container_holding_an_isolated_composable_forks() {
        let s = settings(None, &["/perception/det"], &[]);
        let processes = Isolation::new(ContainerMode::Observable, &s)
            .unwrap()
            .composable_processes();
        let m = model();
        // A relative container name is matched by suffix.
        assert_eq!(
            container_boundaries(&m, "/perception/c", &processes),
            (true, true)
        );
        assert_eq!(
            container_boundaries(&m, "/other/d", &processes),
            (false, false)
        );
        assert_eq!(
            boundary_arg("/perception/det", &processes),
            Some((BOUNDARY_ARG.into(), "process".into()))
        );
        assert_eq!(
            boundary_arg("/perception/mon", &processes),
            Some((BOUNDARY_ARG.into(), "thread".into()))
        );
        // The modes alone name no boundary per load, as before.
        for mode in [ContainerMode::Observable, ContainerMode::Isolated] {
            let p = Isolation::new(mode, &IsolationSettings::default())
                .unwrap()
                .composable_processes();
            assert_eq!(boundary_arg("/perception/det", &p), None);
            assert_eq!(
                container_boundaries(&m, "/perception/c", &p),
                (mode == ContainerMode::Isolated, false)
            );
        }
    }

    #[test]
    fn a_star_matches_across_slashes() {
        let p = Isolation::new(
            ContainerMode::Observable,
            &settings(None, &["/perception/*"], &[]),
        )
        .unwrap();
        assert_eq!(
            p.of("/perception/lidar/centerpoint"),
            Some(Boundary::Process)
        );
    }

    #[test]
    fn a_model_without_a_policy_of_the_run_keeps_its_own() {
        let m = model();
        let recorded =
            || ComposableProcesses::Only(std::sync::Arc::new(|n: &str| n == "/perception/det"));
        // No policy of the run's own: the model's.
        let obs = ContainerMode::Observable;
        let got = reconcile(
            &m,
            obs,
            ComposableProcesses::None,
            Some(recorded()),
            true,
            false,
        );
        assert!(got.own_process("/perception/det"));
        assert!(!got.own_process("/perception/mon"));
        // The run's own policy wins, and so does an explicit mode.
        let got = reconcile(
            &m,
            obs,
            ComposableProcesses::All,
            Some(recorded()),
            false,
            false,
        );
        assert!(got.own_process("/perception/mon"));
        let iso = ContainerMode::Isolated;
        let got = reconcile(
            &m,
            iso,
            ComposableProcesses::All,
            Some(recorded()),
            true,
            true,
        );
        assert!(got.own_process("/perception/mon"));
        // `stock` drops a recorded policy.
        let got = reconcile(
            &m,
            ContainerMode::Stock,
            ComposableProcesses::None,
            Some(recorded()),
            true,
            false,
        );
        assert!(got.none());
        // A model that records none leaves the run's.
        assert!(reconcile(&m, obs, ComposableProcesses::None, None, true, false).none());
    }

    #[test]
    fn a_bad_glob_is_refused_by_name() {
        let err = Isolation::new(ContainerMode::Observable, &settings(None, &["[a"], &[]))
            .unwrap_err()
            .to_string();
        assert!(err.contains("container.isolation.isolate"), "{err}");
    }
}
