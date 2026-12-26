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

use std::sync::Arc;

/// The decision for one composable (a model key): a process of its own?
pub type Decide = Arc<dyn Fn(&str) -> bool + Send + Sync>;

#[derive(Clone, Default)]
pub enum ComposableProcesses {
    /// Every composable runs in its container's process (`observable`,
    /// `stock`).
    #[default]
    None,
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
            Self::All => f.write_str("All"),
            Self::Only(_) => f.write_str("Only(..)"),
        }
    }
}

impl PartialEq for ComposableProcesses {
    /// `Only` is equal to nothing, itself included: two functions cannot be
    /// compared.
    fn eq(&self, other: &Self) -> bool {
        matches!(
            (self, other),
            (Self::None, Self::None) | (Self::All, Self::All)
        )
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
            Self::None => false,
            Self::All => true,
            Self::Only(decide) => decide(node),
        }
    }

    /// Whether every composable runs in a process of its own.
    pub fn all(&self) -> bool {
        matches!(self, Self::All)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_node_runs_in_its_own_process_as_the_policy_says() {
        let only = ComposableProcesses::Only(Arc::new(|n: &str| n == "/a"));
        assert!(only.own_process("/a"));
        assert!(!only.own_process("/b"));
        assert!(ComposableProcesses::All.own_process("/b"));
        assert!(!ComposableProcesses::None.own_process("/a"));
        assert_eq!(
            ComposableProcesses::from_mode(true),
            ComposableProcesses::All
        );
        assert_eq!(
            ComposableProcesses::from_mode(false),
            ComposableProcesses::None
        );
    }
}
