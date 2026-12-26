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
            return ComposableProcesses::None;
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

/// The policy a configuration file states for `mode`, for the verbs that
/// read no other part of it (`check`, `resolve`, the model `launch` builds):
/// `container.isolation` only. No file: the mode alone.
pub fn from_config_file(mode: ContainerMode, path: Option<&std::path::Path>) -> Result<Isolation> {
    let settings = match path {
        None => IsolationSettings::default(),
        Some(path) => {
            let text = std::fs::read_to_string(path)
                .map_err(|e| eyre!("reading {}: {e}", path.display()))?;
            serde_yaml_ng::from_str::<crate::cli::config::RuntimeConfig>(&text)
                .map_err(|e| eyre!("parsing {}: {e}", path.display()))?
                .container
                .isolation
        }
    };
    Isolation::new(mode, &settings)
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
pub const BOUNDARY_ARG: &str = "play_launch.boundary";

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
        ComposableProcesses::None => (false, false),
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
    fn a_bad_glob_is_refused_by_name() {
        let err = Isolation::new(ContainerMode::Observable, &settings(None, &["[a"], &[]))
            .unwrap_err()
            .to_string();
        assert!(err.contains("container.isolation.isolate"), "{err}");
    }
}
