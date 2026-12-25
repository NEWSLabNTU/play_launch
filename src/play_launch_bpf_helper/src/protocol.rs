//! What play_launch and `play_launch_bpf_helper` say to each other: one JSON
//! value per line, on the helper's stdin and stdout. play_launch compiles this
//! same file (`execution::cpu_watch`).

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum Request {
    /// First, and once: watch these CPUs. Answered by `Ready`.
    Start { cpus: Vec<u32> },
    /// These processes are in the plan, and no others. Answered by `Usage`.
    Read { planned: Vec<u32> },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum Reply {
    Ready,
    Usage(Vec<CpuUsage>),
    Failed(String),
}

/// Totals since the watch started.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct CpuUsage {
    pub cpu: u32,
    /// Time of ordinary threads the plan does not have. They run only when no
    /// real-time thread is ready.
    pub ordinary_ns: u64,
    /// How often, and for how long, a planned real-time thread was ready and
    /// an ordinary thread or nothing ran instead.
    pub displaced: u64,
    pub displaced_ns: u64,
    /// Real-time time of threads there was no room to name, and the longest
    /// such run.
    pub unnamed_ns: u64,
    #[serde(default)]
    pub unnamed_longest_ns: u64,
    pub real_time: Vec<ThreadUsage>,
}

/// A real-time thread the plan does not have.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ThreadUsage {
    pub tid: u32,
    pub process: u32,
    /// The kernel's internal priority: -1 deadline, 0 to 98 for real-time
    /// priority 99 to 1.
    pub kernel_priority: i32,
    pub runs: u32,
    pub ns: u64,
    pub longest_ns: u64,
}
