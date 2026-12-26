//! Real-time composables run their callbacks by rank (premise N5 of
//! `docs/design/linux-guarantee-chain.md`).
//!
//! The container has the executor (`RankedExecutor` in play_launch_container);
//! this gives it the order, from the contract.

use super::sched_plan::SchedPlan;
use crate::cli::options::ContainerMode;
use ros_launch_manifest_model::SystemModel;
use ros_launch_resolve::ros::callback_ranks::CallbackRanks;
use serde::Deserialize;
use std::{collections::HashSet, path::Path};

/// The variable naming the file, read by the container.
pub const ENV: &str = "PLAY_LAUNCH_CALLBACK_RANKS";
pub const FILE_NAME: &str = "callback_ranks.tsv";

/// `realtime.executor`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Executor {
    /// By rank for real-time composables whose contract states their paths,
    /// in play_launch's own container with one thread.
    #[default]
    Auto,
    /// rclcpp's own.
    Stock,
}

/// Where a composable runs (#49).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Runs {
    /// A process of its own, with its own (ranked) executor.
    Process,
    /// A thread of a container that runs the ranked executor.
    Thread,
    /// A thread of a container that forks other composables: the isolated
    /// manager's executor, which does not run by rank.
    ThreadOfForking,
}

/// The composables whose thread the plan makes real-time: with a process of
/// their own by their own task, else by their container's. A real-time
/// thread of a forking container is not ranked and is returned apart, for
/// the caller to report.
fn real_time_composables<'a>(
    composables: impl Iterator<Item = (&'a str, &'a str, Runs)>,
    plan: &SchedPlan,
    mode: ContainerMode,
) -> (HashSet<&'a str>, Vec<&'a str>) {
    let real_time: HashSet<&str> = plan.real_time_nodes().map(|(n, _)| n).collect();
    let mut ranked = HashSet::new();
    let mut unranked = Vec::new();
    if matches!(mode, ContainerMode::Stock | ContainerMode::CloneVm) {
        return (ranked, unranked);
    }
    for (node, container, runs) in composables {
        match runs {
            Runs::Process if real_time.contains(node) => {
                ranked.insert(node);
            }
            Runs::Thread if real_time.contains(container) => {
                ranked.insert(node);
            }
            Runs::ThreadOfForking if real_time.contains(container) => unranked.push(node),
            _ => {}
        }
    }
    (ranked, unranked)
}

/// Write the order into the run directory. `composables` are (node,
/// container). `None` when no real-time composable has one.
pub fn write<'a>(
    setting: Executor,
    model: &SystemModel,
    plan: &SchedPlan,
    composables: impl Iterator<Item = (&'a str, &'a str, Runs)>,
    mode: ContainerMode,
    run_dir: &Path,
) -> eyre::Result<Option<std::path::PathBuf>> {
    if setting == Executor::Stock {
        return Ok(None);
    }
    let (nodes, unranked) = real_time_composables(composables, plan, mode);
    if !unranked.is_empty() {
        tracing::warn!(
            "real-time composables run as threads of a container that forks others \
             (container.isolation), whose executor does not run callbacks by rank, so \
             `check --explain`'s per-callback response times do not hold for them: {}. \
             Give them a process of their own (`isolate`) or keep their container \
             free of isolated composables",
            unranked.join(", ")
        );
    }
    let text = CallbackRanks::of_model(model).to_file(|n| nodes.contains(n));
    if text.is_empty() {
        return Ok(None);
    }
    let path = std::path::absolute(run_dir.join(FILE_NAME))?;
    std::fs::write(&path, text)?;
    Ok(Some(path))
}
