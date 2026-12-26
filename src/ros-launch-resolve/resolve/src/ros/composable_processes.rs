//! Which composables run in a process of their own (play_launch #49).
//!
//! Under `--container-mode observable` and `stock` every composable runs in
//! its container's process; under `isolated` every one is forked into its
//! own. play_launch's `container.isolation` names a boundary per
//! composable, so a container may hold some of each: the rules that ask
//! which process a node runs in (`independence`, visibility, the shared
//! memory inversion, the scheduler's executor) ask this, per node.
//!
//! Layer 2 does not read play_launch's configuration: the caller compiles
//! its policy and hands in the decision for a model key.

use ros_launch_manifest_model::SystemModel;
use std::{collections::BTreeSet, sync::Arc};

/// The extra argument a composable's LoadNode request names its boundary
/// in (`process` or `thread`), read by `play_launch_container`'s isolated
/// manager; a model built under a per-composable policy carries it on each
/// composable, so it is spawned as it was checked.
pub const BOUNDARY_ARG: &str = "play_launch.boundary";

/// The line `record` adds to the model's `meta.diagnostics`, so a boundary
/// a launch file wrote itself is not read as a recorded policy.
pub const RECORDED_NOTE: &str =
    "container.isolation: each composable's boundary is recorded as play_launch.boundary";

/// The decision for one composable (a model key): a process of its own?
pub type Decide = Arc<dyn Fn(&str) -> bool + Send + Sync>;

#[derive(Clone, Default)]
pub enum ComposableProcesses {
    /// Every composable runs in its container's process, which is
    /// play_launch's own (`observable`).
    #[default]
    None,
    /// The same with rclcpp's executors, which run nothing by rank and wake no
    /// timer on time (#344): the launch file's own containers (`stock`).
    Stock,
    /// Every composable runs in a process of its own (`isolated`).
    All,
    /// The composables the caller's policy decides run in a process of
    /// their own, the rest in their container's. A function of the model key,
    /// not a set: a model is built under this answer, so its keys are not
    /// known when it is given.
    Only(Decide),
}

impl std::fmt::Debug for ComposableProcesses {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::None => f.write_str("None"),
            Self::Stock => f.write_str("Stock"),
            Self::All => f.write_str("All"),
            Self::Only(_) => f.write_str("Only(..)"),
        }
    }
}

impl ComposableProcesses {
    /// `All` when `per_composable`, else `None`: the answer a container
    /// mode alone gives.
    pub fn from_mode(per_composable: bool) -> Self {
        if per_composable {
            Self::All
        } else {
            Self::None
        }
    }

    /// Whether the composable `node` (a model key) runs in a process of its
    /// own. For a node that is not a composable the question does not arise,
    /// and the answer is irrelevant to every caller.
    pub fn own_process(&self, node: &str) -> bool {
        match self {
            Self::None | Self::Stock => false,
            Self::All => true,
            Self::Only(decide) => decide(node),
        }
    }

    /// Whether every composable runs in a process of its own.
    pub fn all(&self) -> bool {
        matches!(self, Self::All)
    }

    /// Write the answer onto `model`'s composables, under a per-composable
    /// policy only (`BOUNDARY_ARG` in their `extra_args`): the others
    /// write nothing, so such a model is byte for byte what it was.
    pub fn record(&self, model: &mut SystemModel) {
        if !matches!(self, Self::Only(_)) {
            return;
        }
        model.meta.diagnostics.push(RECORDED_NOTE.into());
        for (key, node) in model.structure.nodes.iter_mut() {
            if node.container.is_some() && node.plugin.is_some() {
                let boundary = if self.own_process(key) {
                    "process"
                } else {
                    "thread"
                };
                node.extra_args.insert(BOUNDARY_ARG.into(), boundary.into());
            }
        }
    }

    /// The answer a model was built under, where it records one (`record`):
    /// `Only` the composables marked `process`. `None` when no composable
    /// carries the mark.
    pub fn recorded(model: &SystemModel) -> Option<Self> {
        if !model.meta.diagnostics.iter().any(|d| d == RECORDED_NOTE) {
            return None;
        }
        let mut marked = false;
        let own: BTreeSet<String> = model
            .structure
            .nodes
            .iter()
            .filter_map(|(key, node)| {
                let boundary = node.extra_args.get(BOUNDARY_ARG)?;
                marked = true;
                (boundary == "process").then(|| key.clone())
            })
            .collect();
        marked.then(|| Self::Only(Arc::new(move |n: &str| own.contains(n))))
    }

    /// Whether every composable runs in its container's process. There is
    /// no `PartialEq`: `Only` holds a function, which cannot be compared.
    pub fn none(&self) -> bool {
        matches!(self, Self::None | Self::Stock)
    }

    /// Whether rclcpp's executors run the composables, not play_launch's.
    pub fn stock(&self) -> bool {
        matches!(self, Self::Stock)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model() -> SystemModel {
        SystemModel::from_yaml_str(
            "meta:\n  version: 7\nstructure:\n  nodes:\n    /c:\n      scope: s\n      is_container: true\n    /a:\n      scope: s\n      plugin: p::A\n      container: /c\n    /b:\n      scope: s\n      plugin: p::B\n      container: /c\n",
        )
        .expect("a model")
    }

    #[test]
    fn a_model_records_the_answer_it_was_built_under() {
        let mut m = model();
        // `None` and `All` write nothing, and read back as nothing.
        ComposableProcesses::All.record(&mut m);
        assert!(ComposableProcesses::recorded(&m).is_none());
        ComposableProcesses::Only(Arc::new(|n: &str| n == "/a")).record(&mut m);
        assert_eq!(m.structure.nodes["/a"].extra_args[BOUNDARY_ARG], "process");
        assert_eq!(m.structure.nodes["/b"].extra_args[BOUNDARY_ARG], "thread");
        assert!(
            !m.structure.nodes["/c"]
                .extra_args
                .contains_key(BOUNDARY_ARG)
        );
        let back = ComposableProcesses::recorded(&m).expect("recorded");
        // A boundary a launch file wrote itself is no recorded policy.
        let mut written = model();
        written
            .structure
            .nodes
            .get_mut("/a")
            .unwrap()
            .extra_args
            .insert(BOUNDARY_ARG.into(), "process".into());
        assert!(ComposableProcesses::recorded(&written).is_none());
        assert!(back.own_process("/a") && !back.own_process("/b"));
    }

    #[test]
    fn a_node_runs_in_its_own_process_as_the_policy_says() {
        let only = ComposableProcesses::Only(Arc::new(|n: &str| n == "/a"));
        assert!(only.own_process("/a"));
        assert!(!only.own_process("/b"));
        assert!(ComposableProcesses::All.own_process("/b"));
        assert!(!ComposableProcesses::None.own_process("/a"));
        assert!(ComposableProcesses::from_mode(true).all());
        assert!(ComposableProcesses::from_mode(false).none());
    }
}
