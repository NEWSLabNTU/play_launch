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

/// The composables whose thread the plan makes real-time: with a process of
/// their own by their own task, else by their container's.
fn real_time_composables<'a>(
    composables: impl Iterator<Item = (&'a str, &'a str)>,
    plan: &SchedPlan,
    mode: ContainerMode,
) -> HashSet<&'a str> {
    let real_time: HashSet<&str> = plan.real_time_nodes().map(|(n, _)| n).collect();
    composables
        .filter(|(node, container)| match mode {
            ContainerMode::Isolated => real_time.contains(node),
            ContainerMode::Observable => real_time.contains(container),
            ContainerMode::Stock | ContainerMode::CloneVm => false,
        })
        .map(|(node, _)| node)
        .collect()
}

/// Write the order into the run directory. `composables` are (node,
/// container). `None` when no real-time composable has one.
pub fn write<'a>(
    setting: Executor,
    model: &SystemModel,
    plan: &SchedPlan,
    composables: impl Iterator<Item = (&'a str, &'a str)>,
    mode: ContainerMode,
    run_dir: &Path,
) -> eyre::Result<Option<std::path::PathBuf>> {
    if setting == Executor::Stock {
        return Ok(None);
    }
    let nodes = real_time_composables(composables, plan, mode);
    let text = CallbackRanks::of_model(model).to_file(|n| nodes.contains(n));
    if text.is_empty() {
        return Ok(None);
    }
    let path = std::path::absolute(run_dir.join(FILE_NAME))?;
    std::fs::write(&path, text)?;
    Ok(Some(path))
}
