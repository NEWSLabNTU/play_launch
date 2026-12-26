use clap::{Args, Parser, Subcommand, ValueEnum};
use std::path::PathBuf;

use crate::execution::sched_apply::SchedApplyMode;

/// Parser backend selection
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum ParserBackend {
    /// Use Rust parser (default, no fallback)
    Rust,
    /// Use Python parser
    Python,
}

/// The resolve library's parser selector carries no clap derive on purpose —
/// it must not know a CLI exists. Each CLI keeps its own clap enum and maps
/// into it; `ros-launch-resolve`'s own `options.rs` has the mirror impl.
impl From<ParserBackend> for ros_launch_resolve::verbs::ParserBackend {
    fn from(backend: ParserBackend) -> Self {
        match backend {
            ParserBackend::Rust => Self::Rust,
            ParserBackend::Python => Self::Python,
        }
    }
}

/// What `resolve`/`dump` do with a package the launch tree locates and that
/// is not installed (`--missing-packages`, play_launch #386).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, ValueEnum)]
pub enum MissingPackages {
    /// Fail at the first one (the default).
    #[default]
    Error,
    /// Record every one and keep going; when any is missing, write the
    /// report `<output>.unresolved.yaml` and no model.
    Collect,
}

impl From<MissingPackages> for ros_launch_resolve::verbs::MissingPackages {
    fn from(m: MissingPackages) -> Self {
        match m {
            MissingPackages::Error => Self::Error,
            MissingPackages::Collect => Self::Collect,
        }
    }
}

/// Container mode selection
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum ContainerMode {
    /// Use play_launch_container with ComponentEvent publishing (default):
    /// every composable in its container's one process, as `ros2 launch` runs it
    Observable,
    /// Use play_launch_container with fork+exec per-node isolation
    Isolated,
    /// Use the original container from the launch file (no override)
    Stock,
    /// EXPERIMENTAL, hidden: clone(CLONE_VM) per node -- own PID and signal
    /// disposition, shared address space. Hidden from `--help` because it is
    /// under evaluation, not because it is secret: see
    /// `experiments/clone-vm-rmw/README.md` for what is measured and what is
    /// not. Refuses to start under rmw_cyclonedds_cpp, which segfaults in a
    /// clone child.
    #[value(hide = true)]
    CloneVm,
}

/// Features that can be selectively enabled
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum Feature {
    /// Resource monitoring (CPU, memory, I/O)
    Monitoring,
    /// Diagnostic monitoring (/diagnostics topic)
    Diagnostics,
    /// Web UI for node management
    WebUi,
}

/// Resolve, run, and analyze ROS 2 launch executions with resource monitoring
#[derive(Parser)]
#[command(name = "play_launch")]
#[command(version = env!("PLAY_LAUNCH_LONG_VERSION"))]
#[command(about = "Resolve, run, and analyze ROS 2 launch executions with resource monitoring")]
// HISTORY (a `//` comment, not a doc comment: clap renders doc comments into
// `--help`). RFC-0060 W3 moved `resolve`/`dump`/`check`/`plot`/`contract` out
// to `ros-launch-resolve` and pointed users at that binary. That was wrong on
// both counts: `ros-launch-resolve` is a developer/integration binary users
// never install, and with `resolve` and `dump` both gone NO play_launch verb
// could write the `system_model.yaml` that `up` requires. The five verbs are
// back here as thin wrappers over `ros_launch_resolve::verbs::*` — ONE
// implementation, two callers. No example here may name the other binary.
#[command(after_help = "Examples:\n  \
    play_launch launch demo_nodes_cpp topics/talker_listener.launch.py\n  \
    play_launch run demo_nodes_cpp talker\n  \
    play_launch resolve autoware_launch planning_simulator.launch.xml -o autoware.yaml\n  \
    play_launch up --model autoware.yaml\n  \
    play_launch check autoware_launch planning_simulator.launch.xml\n  \
    play_launch context autoware.yaml --tree\n  \
    play_launch measure play_log/latest --model autoware.yaml")]
#[command(arg_required_else_help = true)]
pub struct Options {
    #[command(subcommand)]
    pub command: Command,
}

#[derive(Subcommand)]
pub enum Command {
    /// Resolve a ROS 2 launch file and bring the system up, in one step
    #[command(after_help = "Examples:\n  \
        play_launch launch demo_nodes_cpp topics/talker_listener.launch.py\n  \
        play_launch launch /path/to/launch.py use_sim_time:=true")]
    Launch(LaunchCommandArgs),

    /// Resolve and run a single ROS 2 node, in one step
    #[command(after_help = "Examples:\n  \
        play_launch run demo_nodes_cpp talker\n  \
        play_launch run demo_nodes_cpp talker --ros-args -p topic:=chatter")]
    Run(RunArgs),

    /// Bring a system up from a resolved SystemModel and supervise it.
    ///
    /// Renamed from `replay` in 0.9.0: it replays nothing. It loads a
    /// declarative artifact and spawns from it — the old name was a fossil
    /// of `record.json`, which Phase 47 removed.
    #[command(after_help = "Examples:\n  \
        play_launch up system_model.yaml\n  \
        play_launch up --model system_model.yaml --disable-all\n  \
        play_launch up system_model.yaml --web-addr 0.0.0.0:8080")]
    Up(UpArgs),

    /// Renamed to `up` in 0.9.0. Hidden; accepts the old arguments so the
    /// error can name the replacement. DELETE AT 1.0.0.
    #[command(hide = true)]
    Replay(UpArgs),

    /// Grant CAP_SYS_PTRACE to the I/O helper (for per-process I/O
    /// monitoring) and CAP_SYS_NICE to the RT helper (for `--sched`).
    /// Granting takes sudo once, and again after every rebuild — a file
    /// capability is bound to the binary's exact contents. NOTE: the main
    /// binary is deliberately NOT capped — a file capability would put it in
    /// secure-execution mode and break ROS library loading. RT scheduling
    /// (`--sched`) is applied THROUGH the capped helper, so the launch itself
    /// runs unprivileged; running as root is only the fallback when no helper
    /// is capped.
    #[command(name = "setcap")]
    Setcap {
        /// Also grant CAP_BPF and CAP_PERFMON to play_launch_bpf_helper, which
        /// watches the real-time nodes' CPUs for unplanned threads. Stronger
        /// than the other two, so it is asked for separately. The helper gives
        /// them up once its one program is attached.
        #[arg(long)]
        watch_cpus: bool,

        /// Also grant CAP_DAC_OVERRIDE to play_launch_partition_helper, which
        /// keeps every other program off the real-time nodes' CPUs while a
        /// launch runs. That capability ignores file permissions, which makes
        /// it close to root, so it is asked for separately. Anyone who can run
        /// the helper can take CPUs from other users of this machine.
        #[arg(long)]
        partition_cpus: bool,
    },

    /// Check capabilities: the I/O helper has CAP_SYS_PTRACE, and the main
    /// binary has none (a capability on it breaks ROS library loading)
    #[command(name = "verify")]
    Verify,

    /// Extract per-node or per-launch-file context from a SystemModel
    /// (`system_model.yaml`) — the launch include tree, per-node origin +
    /// launch fields, and per-include args (Phase 49: reads the model, not the
    /// retired record.json)
    #[command(after_help = "Examples:\n  \
        play_launch context system_model.yaml --tree\n  \
        play_launch context system_model.yaml --node /perception/centerpoint\n  \
        play_launch context system_model.yaml --launch tier4_system_launch system.launch.xml")]
    Context(ContextArgs),

    /// Resolve launch + contracts + scheduling into a SystemModel YAML
    /// (RFC-0050 / docs/design/system-model.md): one fully-resolved,
    /// checked artifact per concrete arg-set. Refuses to emit when the
    /// contract checker reports errors; warnings are embedded in the model.
    /// This is what produces the `system_model.yaml` that `up` spawns from.
    #[command(after_help = "Examples:\n  \
        play_launch resolve demo_pkg pipeline.launch.xml -o system_model.yaml\n  \
        play_launch resolve /path/to/launch.xml --sched system.posix.yaml mode:=velodyne\n  \
        play_launch resolve demo_pkg pipeline.launch.xml -o - | less")]
    Resolve(ResolveArgs),

    /// Write part of a launch tree as a launch file (phase 106). Takes what
    /// `launch` takes, plus the form and a directory; the result runs with
    /// `play_launch launch` or stock `ros2 launch`. `include` writes
    /// `<include>`s of the original files wherever a whole include is
    /// selected, so it follows later edits inside them; `self-contained`
    /// writes every node flat, a snapshot; `command` writes one node's
    /// command line. The written file is resolved again and checked against
    /// the selection.
    #[command(after_help = "Examples:\n  \
        play_launch export autoware_launch autoware.launch.xml map_path:=/maps/x \\\n      \
            --only tier4_sensing_component.launch.xml -o sensing/\n  \
        play_launch export my_pkg bringup.launch.py --exclude /rviz2 --form self-contained -o frozen/\n  \
        play_launch export my_pkg bringup.launch.py --only /lidar/driver --form command -o driver/\n  \
        play_launch export --again sensing/tier4_sensing_component_export.launch.xml")]
    Export(ExportArgs),

    /// Dump launch execution without spawning — emits the SystemModel
    /// (the only dump artifact; Phase 47.B2 retired `record.json`)
    #[command(after_help = "Examples:\n  \
        play_launch dump launch demo_nodes_cpp topics/talker_listener.launch.py\n  \
        play_launch dump --output autoware.yaml launch autoware_launch planning_simulator.launch.xml")]
    Dump(DumpArgs),

    /// Check manifest contracts against a launch file. Exits non-zero when
    /// the checker reports an Error-severity diagnostic, so it is usable as
    /// a CI gate.
    #[command(after_help = "Examples:\n  \
        play_launch check autoware_launch planning_simulator.launch.xml\n  \
        play_launch check autoware_launch planning_simulator.launch.xml --format json --explain\n  \
        play_launch check --contracts ~/contracts /path/to/launch.py arg:=value\n  \
        play_launch check bringup.launch.xml --expect degradation-level-time\n\n\
        Exit status:\n  \
        0  no Error-severity diagnostic (with --expect: exactly the expected rules erred)\n  \
        1  an Error-severity diagnostic, or an --expect mismatch, or the launch file failed\n  \
        3  a contract file was refused (error[manifest-parse]): it was not checked at all")]
    Check(CheckArgs),

    // terms: allow (the next line names the old spellings `migrate` rewrites)
    /// Rewrite contracts from refused or deprecated spellings to current ones
    /// (`acknowledged:` to `deviations:`, a subscriber's `on_violation:` to
    /// `fault_reaction:`, `min_interarrival` into `arrival_curve:`, a timer's
    /// `param:` to `rate: $(param <p>) Hz`; `--list` has them all), and a
    /// `system.toml` from its pre-0.27 scheduling keys to `[tasks.*]` /
    /// `group_tasks`. A realization key (a `mechanism`, `early`, `resume`,
    /// `miss.action`, an input's `budget`) moves to the platform file's
    /// `realization:` by hand; `migrate` names where. Prints the diff;
    /// `--write` applies it. Comments and layout are kept.
    #[command(after_help = "Examples:\n  \
        play_launch migrate --list\n  \
        play_launch migrate bringup.contract.yaml\n  \
        play_launch migrate src/my_bringup/system.toml\n  \
        play_launch migrate src/ --write\n  \
        play_launch migrate . --check\n\n\
        Exit status:\n  \
        0  done, or nothing to rewrite\n  \
        1  with --check: a file would change\n  \
        2  a file could not be read or migrated, or a migrated contract is still\n     \
           refused (the line is named; edit it by hand)")]
    Migrate(MigrateArgs),

    /// Plot resource usage from execution logs
    #[command(after_help = "Examples:\n  \
        play_launch plot\n  \
        play_launch plot --log-dir play_log/2025-10-28_16-17-56\n  \
        play_launch plot --metrics cpu --metrics memory")]
    Plot(PlotArgs),

    /// Turn a recorded run into declared per-node costs (Phase 58 W2).
    ///
    /// Reads the interception layer's per-message record plus the SystemModel
    /// the run came from, and prints a platform-file `overrides:` fragment on
    /// stdout — the observed MAXIMUM thread-CPU time per declared path. It
    /// never writes the platform file: what a node may consume is the
    /// integrator's call.
    #[command(after_help = "Examples:\n  \
        play_launch measure play_log/2026-08-13-04-21-07 --model system_model.yaml\n  \
        play_launch measure play_log/latest --model m.yaml >> pkg/launch/bringup.system.posix.yaml")]
    Measure(crate::commands::measure::MeasureArgs),

    /// Get a contract file to edit: eject a package's own, or capture the
    /// structure of a run that has none (Phase 41.4, design §3.3; issue #0044)
    #[command(after_help = "Examples:\n  \
        play_launch contract eject rt_demo bringup.launch.xml\n  \
        play_launch contract eject rt_demo bringup.launch.xml --into ~/.config/play_launch/contracts\n  \
        play_launch contract capture play_log/latest --model system_model.yaml")]
    Contract(ContractArgs),

    /// List the runs under a log directory and remove old ones, wholly or
    /// by kind of file (#0098).
    Log(LogArgs),
}

/// Arguments for `play_launch log`
#[derive(Args)]
pub struct LogArgs {
    #[command(subcommand)]
    pub subcommand: LogSubcommand,
}

#[derive(Subcommand)]
pub enum LogSubcommand {
    /// One line per run: start time, size, and the size of each kind of
    /// file (diagnostics, metrics, events, interception, node-logs,
    /// launcher-log, params, other). Oldest first.
    List(LogListArgs),

    /// Remove old runs, or only some kinds of file from them. Prints what it
    /// would remove and removes nothing unless `--yes` is given. A run a
    /// play_launch process is still writing is never touched.
    Prune(LogPruneArgs),
}

#[derive(Args)]
pub struct LogListArgs {
    /// The log directory holding the runs.
    #[arg(long, value_name = "PATH", default_value = "play_log")]
    pub log_dir: PathBuf,
}

#[derive(Args)]
pub struct LogPruneArgs {
    /// The log directory holding the runs.
    #[arg(long, value_name = "PATH", default_value = "play_log")]
    pub log_dir: PathBuf,

    /// Select runs that started before this: a date (`2026-11-01`), a run
    /// name (`2026-11-01_08-30-00`), or an age (`30m`, `12h`, `7d`, `2w`).
    #[arg(long, value_name = "WHEN")]
    pub before: Option<String>,

    /// Select all but the newest N runs.
    #[arg(long, value_name = "N")]
    pub keep: Option<usize>,

    /// Select the oldest runs until the rest fit in this many megabytes.
    #[arg(long, value_name = "MB")]
    pub max_total_mb: Option<u64>,

    /// Remove only these kinds of file from the selected runs, keeping the
    /// runs. Repeat for several. `interception` includes `events`.
    #[arg(long = "class", value_name = "CLASS")]
    pub classes: Vec<crate::util::play_log::ItemClass>,

    /// Remove what was selected. Without it, only print it.
    #[arg(long, short = 'y')]
    pub yes: bool,
}

/// Arguments for `play_launch contract`
#[derive(Args)]
pub struct ContractArgs {
    #[command(subcommand)]
    pub subcommand: ContractSubcommand,
}

#[derive(Subcommand)]
pub enum ContractSubcommand {
    /// Copy the resolved provider contract (and target's platform file, if
    /// any) into the overlay tree, ready to edit — editing never touches
    /// `/opt` (design §3.3).
    Eject(ContractEjectArgs),

    /// Write a contract's STRUCTURE from a recorded run, for a system that
    /// has none (issue #0044). Prints to stdout; never writes a contract
    /// file, for the same reason `measure` never writes a platform file.
    ///
    /// It emits `nodes:` with their endpoints and `topics:` with types and
    /// wiring, and NO requirement of any kind — a run can say a topic
    /// published at 9.97 Hz, not whether 10 Hz was required, and a contract
    /// states requirements. Observed numbers go in as comments.
    #[command(after_help = "Examples:\n  \
        play_launch contract capture play_log/latest --model system_model.yaml\n  \
        play_launch contract capture play_log/latest --model m.yaml > contracts/pkg/launch/bringup.contract.yaml")]
    Capture(ContractCaptureArgs),
}

/// Arguments for `play_launch contract eject`
#[derive(Args)]
pub struct ContractEjectArgs {
    /// Package name or path to launch file
    pub package_or_path: String,

    /// Launch file name (if package_or_path is a package name)
    pub launch_file: Option<String>,

    /// Which scheduling target's platform file to eject (`<stem>.system.<target>.yaml`).
    #[arg(long, default_value = "posix")]
    pub target: String,

    /// Overlay root to eject into. Defaults to the discovered overlay root
    /// (same discovery as `check --contracts`: `$PLAY_LAUNCH_CONTRACTS`,
    /// then `$XDG_CONFIG_HOME/play_launch/contracts`, then
    /// `/etc/play_launch/contracts`) — errors if none of those exist yet
    /// and `--into` wasn't given.
    #[arg(long, value_name = "PATH")]
    pub into: Option<PathBuf>,

    /// Overwrite existing overlay files. Without this flag, `eject` refuses
    /// to touch a destination that already exists.
    #[arg(long)]
    pub force: bool,
}

/// Arguments for `play_launch contract capture`
#[derive(Args)]
pub struct ContractCaptureArgs {
    /// Run directory (`play_log/<timestamp>`), or the `interception/` dir
    /// inside one. The wiring comes from `interception/endpoints.tsv`, so
    /// the run must have had interception enabled.
    pub run_dir: PathBuf,

    /// SystemModel the run was launched from — supplies the node keys a
    /// contract has to be written in (issue #0017: a model key is not always
    /// a ROS name, and only the model knows which).
    #[arg(long, value_name = "PATH")]
    pub model: PathBuf,

    /// Keep `/rosout`, `/parameter_events`, `/tf` and friends, which every
    /// node touches and no launch file describes.
    #[arg(long)]
    pub include_infra: bool,
}

/// Arguments for the context extraction command
#[derive(Args)]
pub struct ContextArgs {
    /// Path to a SystemModel (`system_model.yaml`, from `resolve`/`dump`)
    pub model: String,

    /// Show context for a specific node (by FQN)
    #[arg(long)]
    pub node: Option<String>,

    /// Show context for a launch file invocation (PKG FILE)
    #[arg(long, num_args = 2, value_names = ["PKG", "FILE"])]
    pub launch: Option<Vec<String>>,

    /// Show all invocations of a launch file (when a file is included more
    /// than once); otherwise a single match is shown and duplicates are listed.
    #[arg(long)]
    pub all: bool,

    /// Print the launch include tree
    #[arg(long)]
    pub tree: bool,
}

/// Arguments for `play_launch check` — a LIVE verb again.
///
/// History, because this struct has been deleted once and demoted once:
/// issue 0013 deleted it as "dead code" while the verb still existed; the
/// 0.9.0 reshape then removed the verb and kept the struct only so a hidden
/// migration variant could echo the caller's invocation back. Both are over.
/// Arguments for `migrate` (phase 90 G8).
#[derive(Args)]
pub struct MigrateArgs {
    /// Contract files and `system.toml` files, or directories to search for
    /// `*.contract.yaml` and `system.toml` (build, install, log and hidden
    /// directories are skipped).
    #[arg(value_name = "CONTRACT_OR_DIR")]
    pub paths: Vec<std::path::PathBuf>,
    /// Rewrite the files in place. Without it nothing is written and the
    /// diff is printed.
    #[arg(long)]
    pub write: bool,
    /// Exit 1 when any file would change.
    #[arg(long)]
    pub check: bool,
    /// Print the edits only, not the diff.
    #[arg(long, short)]
    pub quiet: bool,
    /// Print the rewrite table and exit.
    #[arg(long)]
    pub list: bool,
    /// A platform file (`<stem>.system.<target>.yaml`) to receive what a
    /// contract can no longer state, such as `fault_reaction.mechanism`;
    /// repeat it for every target. Without it those entries are printed.
    #[arg(long = "platform", value_name = "PLATFORM_FILE")]
    pub platforms: Vec<std::path::PathBuf>,
}

/// `Command::Check` is a real, advertised verb whose handler
/// (`commands::check`) maps these fields onto
/// `ros_launch_resolve::verbs::CheckInputs`. The `--target`/`--format`
/// defaults below are load-bearing: the library deliberately does NOT
/// re-apply them (Task 8), so dropping one hands the checker an empty string.
#[derive(Args)]
pub struct CheckArgs {
    /// The container mode the system runs under. Under `isolated` every
    /// composable is a process of its own, which `independence`'s `process`
    /// and `interference-shared-process` read; the default assumes
    /// composables share their container's process.
    #[arg(long, value_enum, default_value = "observable")]
    pub container_mode: ContainerMode,

    /// The runtime configuration file `launch` and `up` take. Only
    /// `container.isolation` is read: which composables run in a process of
    /// their own (#49), refining `--container-mode`.
    #[arg(long, value_name = "PATH")]
    pub config: Option<PathBuf>,

    /// Package name or path to launch file
    pub package_or_path: String,

    /// Launch file name (if package_or_path is a package name)
    pub launch_file: Option<String>,

    /// Launch arguments in KEY:=VALUE format. Flags may be placed before or
    /// after these (clap parses flags in any position); use `--` to force
    /// remaining tokens to be treated as positional launch arguments.
    pub launch_arguments: Vec<String>,

    /// Overlay root for user-supplied contracts, mirroring the launch tree:
    /// <dir>/<pkg>/launch/<stem>.contract.yaml. Checked before provider
    /// sidecars.
    /// Repeatable (autoware-contract #36): the roots are searched in the
    /// order given and the first that has a file wins, so a deployment's
    /// root given first overrides single files of a shared one given after.
    #[arg(long, value_name = "PATH")]
    pub contracts: Vec<PathBuf>,

    /// Disable the provider-sidecar channel for BOTH contracts
    /// (<stem>.contract.yaml) and scheduling platform files
    /// (<stem>.system.<target>.yaml) shipped next to the launch file.
    /// On by default.
    #[arg(long)]
    pub no_provider_contracts: bool,

    /// Path to a scheduling platform file — v2 `.yaml` schema (mapper +
    /// resources + overrides) or legacy `.toml` (dispatched by extension).
    /// When given, `check` also derives + validates a plan for `--target`.
    #[arg(long)]
    pub sched: Option<std::path::PathBuf>,

    /// Which scheduling target the platform file must declare (`target:` in
    /// the v2 schema; legacy `.toml` always implies `posix`). `posix` is
    /// Linux RT (the only target `play_launch` itself applies); RTOS targets
    /// (`zephyr`, `freertos`, ...) are for nano-ros's own consumption of the
    /// same file format.
    #[arg(long, default_value = "posix")]
    pub target: String,

    /// Do not fail on launch actions this parser does not implement.
    /// An unsupported action is DROPPED together with everything nested
    /// inside it, so by default `check` exits non-zero and names it; this
    /// downgrades that to a warning for a launch tree that knowingly uses
    /// one and wants the contract verdict anyway.
    #[arg(long)]
    pub allow_unsupported_actions: bool,

    /// Phase 91 E5: a worst-case claim Z3 could not decide (a timeout, a
    /// construct beyond the encoding, a build without `smt`) is an error
    /// instead of a warning. A refuted claim is an error either way.
    #[arg(long)]
    pub strict: bool,

    /// Make every finding of this rule an error (repeatable), e.g. `--deny
    /// measured-unsupervised`. A denied finding cannot be a deviation.
    #[arg(long, value_name = "RULE")]
    pub deny: Vec<String>,

    /// Phase 91 E7: refuse any extension or profile resolution other than
    /// the `rlm.lock` beside each contract (a changed file, another version,
    /// an unlocked `use:` entry, or no lock at all).
    #[arg(long, conflicts_with = "update_lock")]
    pub locked: bool,

    /// Phase 91 E7: resolve each `use:` to the highest version it accepts and
    /// write the `rlm.lock` beside each contract that uses any.
    #[arg(long)]
    pub update_lock: bool,

    /// Phase 85 D6: compare each contracted node's declared topic endpoints
    /// with the ones the code created in a recorded run: a `play_log/<ts>`
    /// directory (or its `interception/`) from a run made with
    /// `--interception on`. One `contract-vs-code` diagnostic per endpoint
    /// that only one side has, and per type the two disagree on.
    #[arg(long, value_name = "RUN_DIR")]
    pub against: Option<std::path::PathBuf>,

    /// Issue #0097: with `--against`, warn (`silence-margin`) when a
    /// subscriber's QoS `deadline`, QoS `lease_duration` or `max_age` had
    /// less than this percent left at the run's worst gap or age.
    #[arg(long, value_name = "PCT", default_value_t = 20.0)]
    pub silence_margin: f64,

    /// What the target host adds to the response times: the
    /// `host_model.json` of a run there, a file of measured `terms:`, or both
    /// (repeat the flag). Without it no response time is bounded.
    #[arg(long, value_name = "FILE")]
    pub host: Vec<std::path::PathBuf>,

    /// rlm's Lean checker, which judges the certificate of every proved
    /// response time: rlm's `proofs/` directory (after `lake build
    /// rta-check` there) or the `rta-check` executable. Without it, the
    /// checker of the pinned rlm checkout is used when built; with none,
    /// `check` says the plan was not checked.
    #[arg(long, value_name = "PATH")]
    pub lean: Option<std::path::PathBuf>,

    /// Write the plan's response-time certificates (rlm's `rta-check`
    /// format, JSON Lines) to this file.
    #[arg(long, value_name = "FILE")]
    pub certificates: Option<std::path::PathBuf>,

    /// Output format: terminal (default, with source excerpts) or json
    #[arg(long, default_value = "terminal")]
    pub format: String,

    /// Show only diagnostics from these rules. Repeat to allow multiple.
    /// Example: --rule satisfiability --rule consistency
    #[arg(long, value_name = "RULE_ID")]
    pub rule: Vec<String>,

    /// Print the merged scheduling plan with provenance per node (design
    /// §7): which platform-file override, mapper-derived fact, or default
    /// placement produced each node's final class/priority/core, plus the
    /// platform-file and per-scope contract paths that fed the pipeline.
    /// Only meaningful together with a resolved scheduling platform file
    /// (`--sched`, or one resolved via the overlay/provider channels) — a
    /// no-op note is printed otherwise (not an error).
    ///
    /// When the contract declares hazards, also prints the fault-reaction
    /// budget table, one row per (hazard, degradation level), in ms: HAZARD,
    /// DEGRADATION (the level), ROLE (level, dwell, mrc -- the minimal risk
    /// condition -- or skipped), DETECT (the fault's detection time), DWELLS
    /// (route and minimum dwell of every dwelling level passed on the way),
    /// ROUTE (the reaction route of this level, one number summed over its
    /// hops), SETTLE (time to settle, and how it was obtained), TOTAL
    /// (DETECT + DWELLS + ROUTE + SETTLE), FTTI (the hazard's fault-tolerant
    /// time interval) and SLACK (FTTI - TOTAL).
    #[arg(long)]
    pub explain: bool,

    /// Export the DECLARED causal graph (nodes, topics, pub/sub edges,
    /// node paths and event chains, cycle catalogue) to `<path>` instead of — in
    /// addition to — the normal validation output. Format is picked by
    /// extension: `.json` (default, for tooling) or `.dot` (Graphviz, for
    /// human inspection via `dot -Tsvg`). Extension-less paths are written
    /// as JSON. This is an export, not a validation step — existing rules
    /// and exit codes are unaffected (Phase 42.1).
    #[arg(long, value_name = "PATH")]
    pub export_graph: Option<PathBuf>,

    /// Emit a DERIVED artifact instead of running the checks. Today:
    /// `diagnostics-params` — `diagnostic_updater` FrequencyStatus /
    /// TimeStampStatus parameters restated from every subscriber's
    /// `min_rate_hz` / `max_rate_hz` / `max_age` (phase 71 W5). A
    /// consequence of the contract, printed to stdout, never written back.
    #[arg(long, value_name = "WHAT")]
    pub emit: Option<String>,

    /// Expect the check to FAIL with exactly these rules (repeatable). Exit 0
    /// only when every Error-severity diagnostic is one of them, each of
    /// them fired, and no contract file was refused; otherwise a line names
    /// what differed and the exit is non-zero (1, or 3 for a refusal). For a
    /// CI negative test: an exit-code-only comparison passes on a checker
    /// too old to parse the contract.
    #[arg(long, value_name = "RULE_ID")]
    pub expect: Vec<String>,

    /// ASCII-only output: `->` for the route arrow, `--` for an em dash,
    /// `-`/`|`/`+` for the section rules and source frames. On by itself
    /// when stderr is not a terminal (a pipe, a CI log). ANSI colour is
    /// likewise only emitted on a terminal, and never with NO_COLOR set.
    #[arg(long)]
    pub ascii: bool,

    /// Wrap every output line longer than N characters (at a space; the
    /// continuation is indented). Off by default, so a script's grep sees
    /// each diagnostic on one line.
    #[arg(long, value_name = "N")]
    pub width: Option<usize>,
}

// `CheckArgs::contract_sources` is gone: resolving the overlay/provider
// two-step is checker policy, not argv parsing, so Task 8 moved it onto
// `verbs::CheckInputs` where both CLIs get the identical behaviour.
// `CommonOptions::contract_sources` (below) is a different thing and stays —
// `run`/`launch` still need it for the spawn path.

/// Arguments for `play_launch resolve` — a LIVE verb again.
///
/// Removed in 0.9.0 on the theory that resolution belonged solely to layer 2;
/// that left `up` with no way to obtain the `system_model.yaml` it requires,
/// which is the dead end this amendment exists to close. The handler
/// (`commands::resolve`) maps these fields onto
/// `ros_launch_resolve::verbs::ResolveInputs`; the `--target` and `-o`
/// defaults below are load-bearing (the library does not re-apply them).
#[derive(Args)]
pub struct ResolveArgs {
    /// The container mode the system runs under. Under `isolated` every
    /// composable is a process of its own, which `independence`'s `process`
    /// and `interference-shared-process` read; the default assumes
    /// composables share their container's process.
    #[arg(long, value_enum, default_value = "observable")]
    pub container_mode: ContainerMode,

    /// The runtime configuration file `launch` and `up` take. Only
    /// `container.isolation` is read: which composables run in a process of
    /// their own (#49), refining `--container-mode`.
    #[arg(long, value_name = "PATH")]
    pub config: Option<PathBuf>,

    /// Package name or path to launch file
    pub package_or_path: String,

    /// Launch file name (if package_or_path is a package name)
    pub launch_file: Option<String>,

    /// Launch arguments in KEY:=VALUE format. Flags may be placed before or
    /// after these (clap parses flags in any position); use `--` to force
    /// remaining tokens to be treated as positional launch arguments.
    pub launch_arguments: Vec<String>,

    /// nano-ros issue 0320 — the bringup package root that `meta.inputs[].path`
    /// are recorded relative to. When omitted, falls back to the launch file's
    /// grandparent (`<bringup>/launch/<f>.launch.xml`). Pass it to make model
    /// portability structural rather than inferred from the launch-path layout.
    #[arg(long, value_name = "PATH")]
    pub bringup_root: Option<PathBuf>,

    /// Overlay root for user-supplied contracts (see `check --contracts`).
    /// Repeatable (autoware-contract #36): the roots are searched in the
    /// order given and the first that has a file wins, so a deployment's
    /// root given first overrides single files of a shared one given after.
    #[arg(long, value_name = "PATH")]
    pub contracts: Vec<PathBuf>,

    /// Disable the provider-sidecar channel (see `check`).
    #[arg(long)]
    pub no_provider_contracts: bool,

    /// Accept the contract errors of these rules (play_launch #104), e.g.
    /// `--accept-errors fault-reaction-time`, or `param-declaration` for a
    /// launch parameter a contract's `params:` omits. By default any contract error
    /// refuses the model, so a contract that states a requirement the system
    /// fails can never be run. A rule named here lets the run go ahead under
    /// its errors: each is printed and
    /// written into the model's `meta.diagnostics`. Errors of
    /// any other rule still refuse. Repeatable, or comma-separated.
    #[arg(long, value_name = "RULE", value_delimiter = ',')]
    pub accept_errors: Vec<String>,

    /// Path to a scheduling platform file (v2 `.yaml` or legacy `.toml`).
    #[arg(long)]
    pub sched: Option<std::path::PathBuf>,

    /// R1-P1 — the integrator `system.toml` (deploy placement, transports,
    /// bridges, capability features, domain/locator/rmw fallback order). Fills the
    /// model's execution layer; consumers never parse system.toml
    /// themselves (canonical-path decision).
    #[arg(long, value_name = "system.toml")]
    pub system: Option<std::path::PathBuf>,

    /// Scheduling target the platform file must declare.
    #[arg(long, default_value = "posix")]
    pub target: String,

    /// Parser backend to use for launch file parsing (Phase 46.4).
    /// - rust: Use Rust parser (default, fast)
    /// - python: Use Python parser (maximum compatibility)
    ///
    /// Both produce the full model — the contract/sched layers apply on the
    /// shared scope table regardless of parser (Phase 40.1), so they're
    /// populated whenever a contract sidecar / platform file (or
    /// --contracts/--sched) resolves, and empty only when none does.
    #[arg(long, value_enum, default_value = "rust")]
    pub parser: ParserBackend,

    /// Output path for the SystemModel YAML. `-` writes to stdout.
    #[arg(long, short = 'o', default_value = "system_model.yaml")]
    pub out: String,

    /// What a package the launch tree locates (`$(find-pkg-share x)`,
    /// `FindPackageShare('x')`, `get_package_share_directory('x')`, ...) and
    /// that is not installed does (#386). `error` (default): fail at the
    /// first one. `collect`: record every one with where it is referenced,
    /// skip what depends on it, and when any is missing write
    /// `<output stem>.unresolved.yaml` instead of the model (exit status 1).
    /// Needs `--parser rust`.
    #[arg(long, value_enum, default_value = "error")]
    pub missing_packages: MissingPackages,

    /// Print the merged scheduling plan with provenance per node (Phase
    /// 45.6), rendered from the SystemModel this invocation just built —
    /// same table `check --sched --explain` shows for the same inputs, one
    /// renderer. Only meaningful together with a resolved scheduling
    /// platform file; a no-op note is printed otherwise (not an error).
    ///
    /// With `--only`/`--exclude`, prints instead what a launch with that
    /// selection would start: the marked tree, what each selector matched,
    /// the containers kept for their composables, the inputs the kept nodes
    /// lose, and the warnings. No model is written.
    #[arg(long)]
    pub explain: bool,

    /// Preview a selection (with `--explain`): see `launch --only`.
    #[arg(long, value_name = "SELECTOR")]
    pub only: Vec<String>,

    /// Preview a selection (with `--explain`): see `launch --exclude`.
    #[arg(long, value_name = "SELECTOR")]
    pub exclude: Vec<String>,

    /// Preview a selection (with `--explain`): see `launch --no-deps`.
    #[arg(long)]
    pub no_deps: bool,
}

/// Which members of the launch tree start (phase 106).
#[derive(Args, Clone, Default, Debug)]
pub struct SelectionOptions {
    /// Start only these parts of the launch tree (repeatable; the parts are
    /// combined). The whole tree is still resolved, so every kept node gets
    /// what the full launch gives it; the rest are shown as Excluded and can
    /// be started later from the web UI. A selector is a node (`/sensing/**`,
    /// `node:/rviz2`), a launch file (`sensing.launch.xml`,
    /// `scope:<pkg>/<file>`, `[<arg>=<value>]`, `[under=<pkg>/<file>]` or
    /// `[*]` for a file included more than once), or `pkg:`, `exec:`,
    /// `plugin:`, `container:` with a glob.
    #[arg(long, value_name = "SELECTOR")]
    pub only: Vec<String>,

    /// Do not start these parts (repeatable). Applied after `--only`.
    #[arg(long, value_name = "SELECTOR")]
    pub exclude: Vec<String>,

    /// Do not keep the container of a kept composable node.
    #[arg(long)]
    pub no_deps: bool,

    /// `none` starts nothing: every member is Excluded, to be switched on
    /// from the web UI's Launch page.
    #[arg(long, value_enum, default_value = "all")]
    pub start: StartMode,
}

/// A bounded run and per-run launch prefixes (phase 106 W3).
#[derive(Args, Clone, Default, Debug)]
pub struct RunControlOptions {
    /// End the launch after this long (`90s`, `5m`, `1h`), with the usual
    /// shutdown. With `--fail-on`, the run is a test: exit code 0 when no
    /// condition held, 4 when one did.
    #[arg(long, value_name = "DURATION")]
    pub run_for: Option<String>,

    /// What makes the run a failure (repeatable): `health:<kind>[:<subject
    /// glob>]` (a Health issue opened, e.g. `health:crash_loop:/planning/**`),
    /// `contract` (runtime enforcement reported an error), or `exit:<node
    /// glob>` (a matching node exited other than by a stop). The run exits
    /// with code 4 and the verdict is written to `run_info.json`.
    #[arg(long, value_name = "CONDITION")]
    pub fail_on: Vec<String>,

    /// End the run at the first `--fail-on` condition instead of at
    /// `--run-for`.
    #[arg(long)]
    pub fail_fast: bool,

    /// Run the nodes a selector matches under a command, in place of their
    /// launch prefix (repeatable), e.g. `--prefix '/x/node=xterm -e gdb -ex
    /// run --args'` or `--prefix '/x/**=valgrind'`. A composable node's
    /// prefix goes on its container.
    #[arg(long, value_name = "SELECTOR=COMMAND")]
    pub prefix: Vec<String>,
}

/// `play_launch export` (phase 106 W5).
#[derive(Args)]
pub struct ExportArgs {
    /// Package name or path to launch file (omit with --model or --again)
    pub package_or_path: Option<String>,

    /// Launch file name (if package_or_path is a package name)
    pub launch_file: Option<String>,

    /// Launch arguments in KEY:=VALUE format
    pub launch_arguments: Vec<String>,

    #[command(flatten)]
    pub selection: SelectionOptions,

    /// What to write.
    #[arg(long, value_enum, default_value = "include")]
    pub form: ExportForm,

    /// The directory to write into (created when absent).
    #[arg(long, short = 'o', default_value = ".")]
    pub out: PathBuf,

    /// The file's name, without `.launch.xml` (default: from the first
    /// `--only`).
    #[arg(long)]
    pub name: Option<String>,

    /// Export from a saved SystemModel (a recorded run's
    /// `system_model.yaml`) instead of a launch file; self-contained and
    /// command forms only.
    #[arg(long, value_name = "PATH")]
    pub model: Option<PathBuf>,

    /// Regenerate an exported file from the command in its header, after
    /// the original launch files changed.
    #[arg(long, value_name = "FILE")]
    pub again: Option<PathBuf>,

    /// Parser backend (see `launch --parser`).
    #[arg(long, value_enum, default_value = "rust")]
    pub parser: ParserBackend,

    /// Overlay root for user-supplied contracts (see `check --contracts`).
    /// Repeatable (autoware-contract #36): the roots are searched in the
    /// order given and the first that has a file wins, so a deployment's
    /// root given first overrides single files of a shared one given after.
    #[arg(long, value_name = "PATH")]
    pub contracts: Vec<PathBuf>,

    /// Disable the provider-sidecar channel (see `check`).
    #[arg(long)]
    pub no_provider_contracts: bool,
}

/// `export --form`.
#[derive(clap::ValueEnum, Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExportForm {
    Include,
    SelfContained,
    Command,
}

/// What a launch starts with (`--start`).
#[derive(clap::ValueEnum, Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StartMode {
    #[default]
    All,
    None,
}

impl SelectionOptions {
    /// The parsed selection.
    pub fn spec(&self) -> eyre::Result<ros_launch_resolve::selection::SelectionSpec> {
        ros_launch_resolve::selection::SelectionSpec::parse(
            &self.only,
            &self.exclude,
            self.no_deps,
            self.start == StartMode::None,
        )
    }
}

/// Arguments for launching a launch file
#[derive(Args)]
pub struct LaunchArgs {
    /// Package name or path to launch file
    pub package_or_path: String,

    /// Launch file name (if package_or_path is a package name)
    pub launch_file: Option<String>,

    /// Launch arguments in KEY:=VALUE format. Flags may be placed before or
    /// after these (clap parses flags in any position); use `--` to force
    /// remaining tokens to be treated as positional launch arguments.
    pub launch_arguments: Vec<String>,

    /// Parser backend to use for launch file parsing.
    /// - rust: Use Rust parser (default, fast, no fallback on error)
    /// - python: Use Python parser (slower, maximum compatibility)
    #[arg(long, value_enum, default_value = "rust")]
    pub parser: ParserBackend,

    /// Block $(command ...) substitutions in launch files.
    /// When set, the parser rejects any $(command) with an error.
    #[arg(long)]
    pub block_commands: bool,

    #[command(flatten)]
    pub common: CommonOptions,
}

/// Arguments for the `launch` command: [`LaunchArgs`] plus `--check`.
///
/// `--check` lives HERE and not on `LaunchArgs` because `LaunchArgs` is
/// shared with `dump launch`, which spawns nothing and therefore has nothing
/// for a "validate and exit without spawning" gate to prevent. While the flag
/// sat on the shared struct, `dump launch --help` advertised it with those
/// exact semantics and `commands::dump` never read it: the flag parsed, was
/// discarded, and `dump` wrote its model and exited 0. It was also the only
/// flag `play_launch` accepted that `ros-launch-resolve` did not, for two
/// CLIs that are meant to expose the same surface over one implementation.
///
/// (`dump` validates unconditionally regardless — it delegates to `resolve`,
/// which refuses to emit a model when the checker reports errors. There was
/// never a gate to honour, only an advertisement to withdraw.)
#[derive(Args)]
pub struct LaunchCommandArgs {
    #[command(flatten)]
    pub launch: LaunchArgs,

    #[command(flatten)]
    pub selection: SelectionOptions,

    #[command(flatten)]
    pub run_control: RunControlOptions,

    /// Validate contracts and scheduling, print the diagnostics, and exit
    /// without spawning anything. Exit status is 0 when clean, 1 when the
    /// checker reports errors.
    ///
    /// This is a pass/fail gate. For `--format json`, rule filters,
    /// `--explain` or graph export, use `play_launch check`, which carries
    /// the full diagnostic surface.
    #[arg(long)]
    pub check: bool,
}

/// Arguments for dump command
#[derive(Args)]
pub struct DumpArgs {
    #[command(subcommand)]
    pub subcommand: DumpSubcommand,

    /// Output file for the dump. Defaults to `system_model.yaml`. May be
    /// given before or after the `launch` subcommand and its launch
    /// arguments.
    #[arg(long, short = 'o', global = true)]
    pub output: Option<PathBuf>,

    /// What a package the launch tree locates (`$(find-pkg-share x)`,
    /// `FindPackageShare('x')`, `get_package_share_directory('x')`, ...) and
    /// that is not installed does (#386). `error` (default): fail at the
    /// first one. `collect`: record every one with where it is referenced,
    /// skip what depends on it, and when any is missing write
    /// `<output stem>.unresolved.yaml` instead of the model (exit status 1).
    /// Needs `--parser rust`.
    #[arg(long, value_enum, default_value = "error", global = true)]
    pub missing_packages: MissingPackages,
}

#[derive(Subcommand)]
pub enum DumpSubcommand {
    /// Dump a launch file execution — emits the SystemModel
    /// (`system_model.yaml`), the one dump artifact (Phase 47.B2:
    /// `record.json`/`--format` retired; `dump` always emits the model).
    Launch(LaunchArgs),
}

/// Arguments for plot command
#[derive(Args)]
pub struct PlotArgs {
    /// Specific log directory to plot (e.g., play_log/2025-10-28_16-17-56)
    #[arg(long, value_name = "PATH")]
    pub log_dir: Option<PathBuf>,

    /// Base log directory to search for latest execution
    #[arg(long, value_name = "PATH", default_value = "./play_log")]
    pub base_log_dir: PathBuf,

    /// Output directory for generated plots
    #[arg(long, short = 'o', value_name = "PATH")]
    pub output_dir: Option<PathBuf>,

    /// Metrics to plot (can be specified multiple times)
    #[arg(long, short = 'm', value_name = "METRIC")]
    pub metrics: Vec<String>,

    /// List available metrics and exit
    #[arg(long)]
    pub list_metrics: bool,
}

/// Arguments for running a single node
#[derive(Args)]
pub struct RunArgs {
    /// Package name
    pub package: String,

    /// Executable name
    pub executable: String,

    /// Node arguments
    #[arg(trailing_var_arg = true)]
    pub args: Vec<String>,

    /// Resolve and validate the scheduling platform file for `--target`,
    /// then exit without spawning.
    ///
    /// Contracts are NOT checked and cannot be: they are keyed by launch
    /// file (`<pkg>/launch/<stem>.contract.yaml`), and `run` has no launch
    /// file, so no sidecar can apply. The output says so explicitly rather
    /// than reporting a pass over an empty check.
    #[arg(long)]
    pub check: bool,

    #[command(flatten)]
    pub common: CommonOptions,
}

/// Arguments for the `up` command (renamed from `replay` in 0.9.0)
#[derive(Args, Default)]
pub struct UpArgs {
    /// SystemModel emitted by `play_launch resolve`/`dump` — the sole
    /// spawn source (Phase 47.B3: the deprecated `--input-file
    /// record.json` compat path is retired). May be given positionally or
    /// via `--model`; giving both is an error.
    #[arg(value_name = "MODEL", conflicts_with = "model")]
    pub model_path: Option<PathBuf>,

    /// SystemModel emitted by `play_launch resolve`/`dump`. Equivalent to
    /// passing the path positionally. Spawns directly from the model's
    /// `structure.nodes` — no companion file required (Phase 46.4: the
    /// model↔record binding gate was removed once the model became a
    /// self-sufficient spawn source).
    #[arg(long, value_name = "PATH")]
    pub model: Option<PathBuf>,

    /// Print the merged scheduling plan with provenance per node (Phase
    /// 45.6), rendered from the model's `execution.sched` — same table
    /// `check --sched --explain`/`resolve --explain` show for the same
    /// inputs, one renderer, no re-derive.
    #[arg(long)]
    pub explain: bool,

    /// (removed) The Phase 46 `--input-file record.json` replay flag.
    /// Retained HIDDEN only so `up --input-file ...` produces a helpful
    /// migration error (see `handle_up`) instead of clap's bare
    /// "unexpected argument" — Phase 47.B3 removed record.json replay
    /// entirely. Never used as a value.
    #[arg(long, hide = true, value_name = "PATH")]
    pub input_file: Option<PathBuf>,

    #[command(flatten)]
    pub selection: SelectionOptions,

    #[command(flatten)]
    pub run_control: RunControlOptions,

    #[command(flatten)]
    pub common: CommonOptions,
}

impl UpArgs {
    /// The SystemModel path, however it was given (positional or `--model`).
    /// `clap`'s `conflicts_with` already rejects both being set.
    pub fn model_path(&self) -> Option<&PathBuf> {
        self.model_path.as_ref().or(self.model.as_ref())
    }
}

/// Common options shared across all commands (phase-52.1: grouped into
/// `#[command(flatten)]` concern structs — flag names are unchanged).
#[derive(Args, Clone)]
pub struct CommonOptions {
    /// Log directory for execution outputs
    #[arg(long, default_value = "play_log")]
    pub log_dir: PathBuf,

    /// Runtime configuration file (YAML).
    /// Contains composable node loading, container readiness, monitoring settings, and process control.
    /// Service readiness checking is enabled by default - disable in config if needed.
    #[arg(long, short = 'c', value_name = "PATH")]
    pub config: Option<PathBuf>,

    /// Enable verbose output (INFO level logging).
    /// Without this flag, only warnings and errors are shown.
    /// Use RUST_LOG env var for debug-level logging.
    #[arg(long, short = 'v')]
    pub verbose: bool,

    #[command(flatten)]
    pub features: FeatureOptions,

    #[command(flatten)]
    pub containers: ContainerOptions,

    #[command(flatten)]
    pub web: WebOptions,

    #[command(flatten)]
    pub contract_opts: ContractOptions,

    #[command(flatten)]
    pub sched_opts: SchedOptions,
}

/// Feature toggles (monitoring / diagnostics / web UI)
#[derive(Args, Clone, Default)]
pub struct FeatureOptions {
    /// Enable only specific features. Can be specified multiple times.
    /// When used, only the specified features are enabled (others are disabled).
    /// Available features: monitoring, diagnostics, web-ui
    #[arg(long, value_enum, value_name = "FEATURE")]
    pub enable: Vec<Feature>,

    /// Disable resource monitoring (enabled by default).
    #[arg(long, conflicts_with = "enable")]
    pub disable_monitoring: bool,

    /// Disable diagnostic monitoring (enabled by default).
    #[arg(long, conflicts_with = "enable")]
    pub disable_diagnostics: bool,

    /// Disable web UI (enabled by default).
    #[arg(long, conflicts_with = "enable")]
    pub disable_web_ui: bool,

    /// Disable all features (monitoring, diagnostics, and web UI).
    #[arg(long, conflicts_with = "enable")]
    pub disable_all: bool,

    /// Resource sampling interval in milliseconds (overrides config file).
    #[arg(long, value_name = "MS")]
    pub monitor_interval_ms: Option<u64>,
}

/// Container / composable-node behavior
#[derive(Args, Clone)]
pub struct ContainerOptions {
    /// Run composable nodes in standalone mode instead of loading into containers
    #[arg(long)]
    pub standalone_composable_nodes: bool,

    /// Load composable nodes that have no matching container
    #[arg(long)]
    pub load_orphan_composable_nodes: bool,

    /// Disable automatic respawn even if configured in launch file
    /// (also forces --composable-respawn off)
    #[arg(long)]
    pub disable_respawn: bool,

    /// Reload a composable node into its container when its process crashes
    /// (overrides config `composable_node_loading.composable_respawn`,
    /// default off). The first reload waits the container's respawn_delay;
    /// repeats back off exponentially, and more than
    /// `composable_respawn_max_restarts` (5) crashes within
    /// `composable_respawn_window_secs` (300) leaves the composable Failed.
    #[arg(long, value_enum, value_name = "MODE")]
    pub composable_respawn: Option<crate::cli::config::ComposableRespawn>,

    /// Container mode: which container binary to use for composable nodes.
    /// - observable: use play_launch_container with ComponentEvent publishing (default;
    ///   composables share their container's process, as under `ros2 launch`)
    /// - isolated: use play_launch_container with fork+exec per-node isolation
    /// - stock: use the original container from the launch file (no override)
    #[arg(long, value_enum, default_value = "observable")]
    pub container_mode: ContainerMode,

    /// Phase 52: per-composable total LoadNode budget in SECONDS while a
    /// container is busy (overrides config
    /// `composable_node_loading.load_total_budget_secs`, default 600).
    /// Raise for containers whose composable ctors block for minutes
    /// (e.g. TensorRT engine builds).
    #[arg(long, value_name = "SECS")]
    pub load_total_budget: Option<u64>,

    /// Phase 52: timeout in SECONDS for the first LoadNode call per
    /// composable (overrides config
    /// `composable_node_loading.load_node_timeout_millis`, default 30s).
    #[arg(long, value_name = "SECS")]
    pub load_node_timeout: Option<u64>,

    /// Phase 52: what to do when startup completes with failed members.
    /// `continue`: keep running (web UI shows the failures) — the
    /// pre-phase-52 behavior. `exit`: shut everything down and exit
    /// non-zero, naming the failed members (CI mode).
    #[arg(long, value_enum, default_value = "continue")]
    pub on_startup_failure: OnStartupFailure,
}

/// Web UI options
#[derive(Args, Clone)]
pub struct WebOptions {
    /// Web UI address in IP:PORT format (default: 127.0.0.1:8080).
    /// Use 0.0.0.0:8080 to expose to network (insecure, use with caution).
    #[arg(long, value_name = "IP:PORT", default_value = "127.0.0.1:8080")]
    pub web_addr: String,

    /// Require this token on every web UI request (default:
    /// $PLAY_LAUNCH_WEB_TOKEN, else none). Open the UI once as
    /// http://HOST:PORT/?token=TOKEN; the page then keeps it in a cookie.
    /// Use it whenever the UI is reachable from other hosts.
    #[arg(long, value_name = "TOKEN")]
    pub web_token: Option<String>,
}

/// Contract / runtime-enforcement options
#[derive(Args, Clone)]
pub struct ContractOptions {
    /// Overlay root for user-supplied contracts, mirroring the launch tree:
    /// <dir>/<pkg>/launch/<stem>.contract.yaml. Checked before provider
    /// sidecars.
    /// Repeatable (autoware-contract #36): the roots are searched in the
    /// order given and the first that has a file wins, so a deployment's
    /// root given first overrides single files of a shared one given after.
    #[arg(long, value_name = "PATH")]
    pub contracts: Vec<PathBuf>,

    /// Disable the provider-sidecar channel for BOTH contracts
    /// (<stem>.contract.yaml) and scheduling platform files
    /// (<stem>.system.<target>.yaml) shipped next to the launch file.
    /// On by default.
    #[arg(long)]
    pub no_provider_contracts: bool,

    /// Accept the contract errors of these rules (play_launch #104), e.g.
    /// `--accept-errors fault-reaction-time`, or `param-declaration` for a
    /// launch parameter a contract's `params:` omits. By default any contract error
    /// refuses the model, so a contract that states a requirement the system
    /// fails can never be run. A rule named here lets the run go ahead under
    /// its errors: each is logged at start, written to `run_info.json`, and
    /// shown on the Health page as an open error for the whole run. Errors of
    /// any other rule still refuse. Repeatable, or comma-separated.
    #[arg(long, value_name = "RULE", value_delimiter = ',')]
    pub accept_errors: Vec<String>,

    /// Runtime enforcement mode for manifest contracts (Phase 36.3).
    /// Contracts come from any channel (overlay/provider); with no
    /// contracts resolved the engine has nothing to enforce. Off: no runtime
    /// checks. Warn: log violations to `runtime_violations.jsonl`. Strict:
    /// same, plus end the run non-zero on the first violation at or above
    /// `error` severity (phase 79 W2 — a warning is logged and recorded, and
    /// ends nothing). RecordOnly: evaluate and log rules but write no
    /// `runtime_violations.jsonl`, for an offline pass over
    /// `interception/events.jsonl`.
    ///
    /// PRECONDITION: the engine's only event source is LD_PRELOAD
    /// interception, so any mode but `off` turns `--interception` ON when a
    /// contract resolves or the mode is written explicitly, unless you switch
    /// it off explicitly (phase 79 W1, issue #0031 — it used to enforce
    /// nothing by default and say so nowhere). With no contract and the
    /// default mode there is nothing to enforce and the run has no
    /// interception layer, as under `ros2 launch`. Turning it off under
    /// a non-`off` mode warns; under `strict` it is an error before the
    /// first spawn, because a gate with no event source is green for the
    /// wrong reason.
    ///
    /// NOT AVAILABLE ON `run` (issue #0045): contracts are keyed by launch
    /// file and `run` names a package and an executable, so none can
    /// resolve. Writing any mode but `off` there is an error rather than a
    /// flag that is accepted and then ignored.
    #[arg(long, value_enum, default_value = "warn")]
    pub enforce_rules: EnforceMode,

    /// Force LD_PRELOAD interception on or off for this run without a
    /// --config file. Overrides `interception.enabled` in --config; unset
    /// leaves the decision to --enforce-rules: on when a contract resolved or
    /// the mode was written explicitly (issue #0031).
    ///
    /// ON `run` IT MUST BE ASKED FOR (issue #0053): `run` builds no rule
    /// engine — every enforcing mode is refused there — so nothing implies
    /// interception and unset means off. `--interception on` is honoured, and
    /// the bundle it writes is one `play_launch measure` can read.
    #[arg(long, value_enum, value_name = "on|off")]
    pub interception: Option<Switch>,

    /// Write `interception/events.jsonl`, the per-message record `play_launch
    /// measure` reads, from the start of the run. Off by default because it
    /// costs a JSON line per message; it can also be switched on and off
    /// while the run is going, from the web UI or `POST
    /// /api/interception/events`. Needs interception to be on.
    #[arg(long)]
    pub record_events: bool,

    /// The severity at which a violation ends a `--enforce-rules strict`
    /// run. `error` (the default): warnings such as `graph-deviation-runtime`
    /// are recorded and the run goes on, because that class exists for
    /// claims a launch tree cannot settle. `warning`: any violation ends the
    /// run (issue #0032).
    #[arg(long, value_enum, default_value = "error")]
    pub strict_on: StrictOn,

    /// Phase 36.7: block unauthorized publisher/subscription creation
    /// at the rcl layer. The set of allowed topic FQNs is written from the
    /// merged ManifestIndex (any contract channel) and passed to every child
    /// via env var. Hooked rcl init calls for topics not in the set return
    /// `RCL_RET_TOPIC_INVALID` (1004) — the publisher/subscription is never
    /// created. If NO contract declares any topic, blocking is disabled with
    /// a warning (an empty allowlist would block every endpoint). Off by
    /// default because nodes that don't handle init failure may crash.
    #[arg(long, default_value_t = false)]
    pub block_unauthorized_endpoints: bool,
}

/// Scheduling (Phase 38) options
#[derive(Args, Clone)]
pub struct SchedOptions {
    /// Phase 38: path to a scheduling platform file — v2 `.yaml` schema
    /// (mapper + resources + overrides) or legacy `.toml` (dispatched by
    /// extension; Phase 41.2). When set, the run derives + validates a plan
    /// for `--target` and (per `--sched-apply`) applies SCHED_FIFO/RR +
    /// priority + CPU affinity to each spawned node/container process. Same
    /// file `play_launch check --sched` validates.
    #[arg(long, value_name = "PATH")]
    pub sched: Option<PathBuf>,

    /// Which scheduling target the platform file must declare (`target:` in
    /// the v2 schema; legacy `.toml` always implies `posix`). Only `posix`
    /// (Linux RT) is ever applied by `play_launch` itself.
    #[arg(long, default_value = "posix")]
    pub target: String,

    /// Phase 38: how to apply the scheduling spec. `off` = resolve + report
    /// only (no syscalls). `warn` = apply, log a warning and continue on
    /// failure. `strict` = abort the run on any capability/apply failure.
    /// Only meaningful with `--sched`.
    #[arg(long, value_enum, default_value = "warn")]
    pub sched_apply: SchedApplyMode,
}

/// Policy for a startup that completes with failed members (phase-52.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, clap::ValueEnum)]
pub enum OnStartupFailure {
    /// Keep running; failures stay visible in the web UI and logs.
    Continue,
    /// Initiate shutdown and exit non-zero, naming the failed members.
    Exit,
}

/// A plain on/off switch for a feature that also has a config-file key.
#[derive(Debug, Clone, Copy, PartialEq, Eq, clap::ValueEnum)]
pub enum Switch {
    On,
    Off,
}

impl Switch {
    pub fn is_on(self) -> bool {
        matches!(self, Switch::On)
    }
}

/// The severity threshold of `--enforce-rules strict` (`--strict-on`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, clap::ValueEnum)]
pub enum StrictOn {
    /// Any violation ends the run.
    Warning,
    /// Only an error-severity violation ends the run (default).
    Error,
}

/// Runtime enforcement mode for manifest contracts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, clap::ValueEnum)]
pub enum EnforceMode {
    /// Skip runtime checks entirely.
    Off,
    /// Log violations to `play_log/<ts>/runtime_violations.jsonl`. Never exit early.
    Warn,
    /// First violation at or above `error` severity triggers shutdown and
    /// non-zero exit, naming the rule and the FQN (CI mode).
    Strict,
    /// Evaluate and log rules, but write no `runtime_violations.jsonl`. For
    /// offline analysis of `interception/events.jsonl`.
    RecordOnly,
}

impl Default for CommonOptions {
    fn default() -> Self {
        Self {
            log_dir: PathBuf::from("play_log"),
            config: None,
            verbose: false,
            features: FeatureOptions::default(),
            containers: ContainerOptions::default(),
            web: WebOptions::default(),
            contract_opts: ContractOptions::default(),
            sched_opts: SchedOptions::default(),
        }
    }
}

impl Default for ContainerOptions {
    fn default() -> Self {
        Self {
            standalone_composable_nodes: false,
            load_orphan_composable_nodes: false,
            disable_respawn: false,
            composable_respawn: None,
            container_mode: ContainerMode::Observable,
            load_total_budget: None,
            load_node_timeout: None,
            on_startup_failure: OnStartupFailure::Continue,
        }
    }
}

impl Default for WebOptions {
    fn default() -> Self {
        Self {
            web_addr: "127.0.0.1:8080".to_string(),
            web_token: None,
        }
    }
}

impl Default for ContractOptions {
    fn default() -> Self {
        Self {
            contracts: Vec::new(),
            no_provider_contracts: false,
            accept_errors: Vec::new(),
            enforce_rules: EnforceMode::Warn,
            interception: None,
            record_events: false,
            strict_on: StrictOn::Error,
            block_unauthorized_endpoints: false,
        }
    }
}

impl Default for SchedOptions {
    fn default() -> Self {
        Self {
            sched: None,
            target: "posix".to_string(),
            sched_apply: SchedApplyMode::Warn,
        }
    }
}

impl CommonOptions {
    /// Check if resource monitoring is enabled
    pub fn is_monitoring_enabled(&self) -> bool {
        // If --enable is used, check if monitoring is in the list
        if !self.features.enable.is_empty() {
            return self.features.enable.contains(&Feature::Monitoring);
        }
        // Otherwise, enabled by default unless explicitly disabled
        !self.features.disable_monitoring && !self.features.disable_all
    }

    /// Check if diagnostic monitoring is enabled
    pub fn is_diagnostics_enabled(&self) -> bool {
        // If --enable is used, check if diagnostics is in the list
        if !self.features.enable.is_empty() {
            return self.features.enable.contains(&Feature::Diagnostics);
        }
        // Otherwise, enabled by default unless explicitly disabled
        !self.features.disable_diagnostics && !self.features.disable_all
    }

    /// Check if web UI is enabled
    pub fn is_web_ui_enabled(&self) -> bool {
        // If --enable is used, check if web-ui is in the list
        if !self.features.enable.is_empty() {
            return self.features.enable.contains(&Feature::WebUi);
        }
        // Otherwise, enabled by default unless explicitly disabled
        !self.features.disable_web_ui && !self.features.disable_all
    }

    /// The web UI token: `--web-token`, else `$PLAY_LAUNCH_WEB_TOKEN`; an
    /// empty value is none.
    pub fn web_token(&self) -> Option<String> {
        self.web
            .web_token
            .clone()
            .or_else(|| std::env::var("PLAY_LAUNCH_WEB_TOKEN").ok())
            .filter(|t| !t.is_empty())
    }

    /// Parse web address into (IP, port) tuple. An IPv6 address may be
    /// written in brackets (`[::]:8080`), which are removed.
    pub fn parse_web_addr(&self) -> eyre::Result<(String, u16)> {
        let parts: Vec<&str> = self.web.web_addr.rsplitn(2, ':').collect();
        if parts.len() != 2 {
            return Err(eyre::eyre!(
                "Invalid web address format '{}'. Expected IP:PORT (e.g., 127.0.0.1:8080)",
                self.web.web_addr
            ));
        }

        let port_str = parts[0];
        let ip = parts[1]
            .strip_prefix('[')
            .and_then(|s| s.strip_suffix(']'))
            .unwrap_or(parts[1])
            .to_string();

        let port: u16 = port_str.parse().map_err(|_| {
            eyre::eyre!(
                "Invalid port number '{}' in web address '{}'",
                port_str,
                self.web.web_addr
            )
        })?;

        Ok((ip, port))
    }

    /// Build the two-step `ContractSources` from this command's flags.
    ///
    /// The overlay root is discovered (Phase 41.3 §3.2) when `--contracts`
    /// isn't given: `$PLAY_LAUNCH_CONTRACTS`, then
    /// `$XDG_CONFIG_HOME/play_launch/contracts`, then
    /// `/etc/play_launch/contracts` — first existing wins.
    pub fn contract_sources(
        &self,
    ) -> eyre::Result<ros_launch_resolve::ros::manifest_loader::ContractSources> {
        Ok(ros_launch_resolve::ros::manifest_loader::ContractSources {
            overlays: ros_launch_resolve::ros::manifest_loader::discover_overlay_roots(
                &self.contract_opts.contracts,
            )?,
            provider: !self.contract_opts.no_provider_contracts,
            lock: Default::default(),
            composable_processes: crate::execution::isolation::from_config_file(
                self.containers.container_mode,
                self.config.as_deref(),
            )?
            .composable_processes(),
            supervision: None,
            realization: None,
            target: Default::default(),
        })
    }
}

/// Did the user type `--enforce-rules` for the running subcommand, or is
/// the mode clap's default? An explicit mode always wants its event source;
/// the default `warn` wants one only when a contract resolved (see
/// `InterceptionSettings::decide`). Asked of clap, as `run` does, so a flag
/// meant for a node after `--` is never mistaken for play_launch's.
pub fn enforce_rules_given_explicitly() -> bool {
    given_explicitly("enforce_rules")
}

/// Whether `--container-mode` was written on the command line, rather than
/// taken from its default (issue #0062: strict picks `isolated` only when it
/// was not).
pub fn container_mode_given_explicitly() -> bool {
    given_explicitly("container_mode")
}

/// Whether the subcommand's argument `id` came from the command line (or the
/// environment) rather than its default.
fn given_explicitly(id: &str) -> bool {
    use clap::{CommandFactory, parser::ValueSource};
    match Options::command().try_get_matches_from(std::env::args_os()) {
        Ok(matches) => matches
            .subcommand()
            .and_then(|(_, m)| m.try_get_raw(id).ok().flatten().and(m.value_source(id)))
            .is_some_and(|source| source != ValueSource::DefaultValue),
        Err(_) => false,
    }
}

#[cfg(test)]
mod flag_ordering_tests {
    //! 47.A1/47.A3: `launch_arguments` (`KEY:=VALUE`) used to be declared
    //! `#[arg(trailing_var_arg = true)]`, which made clap swallow *every*
    //! token after the first positional — including recognized flags —
    //! into the `Vec<String>` verbatim. That silently dropped flags placed
    //! after a launch argument (e.g. `dump launch pkg file mode:=v
    //! --output x.yaml` never honored `--output`). Removing
    //! `trailing_var_arg` restores clap's default behavior: a `Vec`-typed
    //! positional stops consuming once it hits a token that matches a
    //! known flag, so flags now parse in any position. These tests pin
    //! that behavior for every affected subcommand, both orders (flags
    //! before vs. after the launch arguments), and confirm an unrecognized
    //! bare flag still produces a clear parse error rather than being
    //! absorbed as a launch argument.
    use super::*;

    fn parse(args: &[&str]) -> Result<Options, clap::Error> {
        let mut full = vec!["play_launch"];
        full.extend_from_slice(args);
        Options::try_parse_from(full)
    }

    /// `--help` must advertise every verb this binary has, and no verb it
    /// lacks.
    ///
    /// This test used to run the other way round: RFC-0060 W3 moved `dump`,
    /// `plot` and `contract` out to `ros-launch-resolve` and it BANNED all
    /// five launch-tree verbs from appearing here. That was the wrong
    /// invariant — `play_launch` is the only binary a user installs, and
    /// with `resolve`/`dump` gone nothing could produce the
    /// `system_model.yaml` that `up` requires. All five are back as thin
    /// wrappers over `ros_launch_resolve::verbs::*`, so the assertion is
    /// inverted: each MUST be a variant and MUST be listed.
    ///
    /// The original point of the test survives the inversion. `pub` items in
    /// a `pub` module are never `dead_code`, so an arg struct with no
    /// `Command` variant to attach to — the residue RFC-0060 W3 left behind —
    /// is invisible to the compiler. Asserting the verb list is the check
    /// that isn't.
    ///
    /// `replay` (0.9.0, renamed to `up`) is the one verb that is a variant
    /// WITHOUT being advertised: hidden on purpose (see
    /// `commands::migrated`) so its error can name `up`.
    #[test]
    fn help_advertises_only_verbs_this_binary_has() {
        use clap::CommandFactory;
        let cmd = Options::command();
        let verbs: Vec<String> = cmd
            .get_subcommands()
            .map(|c| c.get_name().to_string())
            .collect();
        let help = cmd.clone().render_long_help().to_string();

        // The five launch-tree verbs: real, advertised, and reachable.
        for present in ["resolve", "dump", "check", "plot", "contract"] {
            assert!(
                verbs.iter().any(|v| v == present),
                "`{present}` must be a verb of this binary -- it is what a \
                 pip-only user has (see commands::{present})"
            );
            assert!(
                help.contains(&format!("  {present}")),
                "`{present}` must be listed in --help:\n{help}"
            );
        }
        // The rest of the surface, so a future extraction cannot quietly
        // remove one.
        for present in ["launch", "run", "up", "context", "setcap", "verify"] {
            assert!(
                verbs.iter().any(|v| v == present),
                "`{present}` must be a verb of this binary"
            );
        }
        // `replay` is the one verb that is a variant WITHOUT being
        // advertised: hidden on purpose (see `commands::migrated`) so its
        // error can name `up`, so only the help-visibility half applies.
        assert!(
            verbs.iter().any(|v| v == "replay"),
            "`replay` must still be a parseable variant (see commands::migrated) \
             so its error can name the replacement"
        );
        assert!(
            !help.contains("  replay"),
            "`replay` must not be listed in --help:\n{help}"
        );
        // No example may point the user at the developer-only binary. It is
        // not in the wheel; naming it here is advice a pip user cannot take.
        //
        // Checked over the WHOLE tree, hidden subcommands included: the
        // examples that broke this rule lived in per-verb `after_help`, which
        // a top-level-only assertion never renders.
        fn assert_no_developer_binary(cmd: &clap::Command, path: &str, visited: &mut usize) {
            let help = cmd.clone().render_long_help().to_string();
            assert!(
                !help.contains("ros-launch-resolve"),
                "`{path} --help` must never name the developer-only binary:\n{help}"
            );
            *visited += 1;
            for sub in cmd.get_subcommands() {
                assert_no_developer_binary(sub, &format!("{path} {}", sub.get_name()), visited);
            }
        }
        let mut visited = 0usize;
        assert_no_developer_binary(&cmd, "play_launch", &mut visited);
        assert!(
            visited >= 15,
            "the help walk must reach every subcommand; it visited only {visited}"
        );
        for verb in &verbs {
            assert!(!verb.is_empty());
        }
    }

    /// `replay` must still parse -- so `commands::migrated::replay_renamed`
    /// can build a helpful error naming `up` -- while staying invisible to
    /// `--help`. Companion to `help_advertises_only_verbs_this_binary_has`,
    /// which covers the "still not advertised" half generically; this test
    /// pins the "still parses" half explicitly for the one verb where that
    /// matters (issue 0285).
    ///
    /// `check` and `resolve` were covered here while they were hidden
    /// migration variants. They are live verbs again, so their coverage
    /// moved to the "must be advertised" loop above and to
    /// `tests/tests/migrated_verbs.rs`, which runs them for real.
    #[test]
    fn hidden_migration_verbs_parse_but_are_not_advertised() {
        use clap::CommandFactory;
        let help = Options::command().render_long_help().to_string();
        assert!(
            !help.contains("  replay"),
            "`replay` must not be listed in --help"
        );
        assert!(
            parse(&["replay", "m.yaml"]).is_ok(),
            "`replay` must still parse so its error can name the replacement"
        );
    }

    /// The clap-side defaults the resolve library deliberately does NOT
    /// re-apply (Task 8: "defaults live where they lived before"). Omitting
    /// one hands the verb an empty `--target`/`--format` or the wrong output
    /// path, and nothing in the type system notices.
    #[test]
    fn library_facing_defaults_are_declared_on_this_binary() {
        let Command::Resolve(r) = parse(&["resolve", "pkg", "f.launch.xml"])
            .expect("must parse")
            .command
        else {
            panic!("expected Resolve");
        };
        assert_eq!(r.target, "posix");
        assert_eq!(r.out, "system_model.yaml");

        let Command::Check(c) = parse(&["check", "pkg", "f.launch.xml"])
            .expect("must parse")
            .command
        else {
            panic!("expected Check");
        };
        assert_eq!(c.target, "posix");
        assert_eq!(c.format, "terminal");

        let Command::Plot(p) = parse(&["plot"]).expect("must parse").command else {
            panic!("expected Plot");
        };
        assert_eq!(p.base_log_dir, PathBuf::from("./play_log"));

        let Command::Contract(ct) = parse(&["contract", "eject", "pkg", "f.launch.xml"])
            .expect("must parse")
            .command
        else {
            panic!("expected Contract");
        };
        let ContractSubcommand::Eject(e) = ct.subcommand else {
            panic!("expected Eject");
        };
        assert_eq!(e.target, "posix");

        // The second way to get a contract file to edit (issue #0044). Its
        // inputs are a RUN and a model — the same pair `measure` takes, and
        // nothing `check` takes, which is why it is not an `--emit` on that.
        let Command::Contract(ct) = parse(&[
            "contract",
            "capture",
            "play_log/latest",
            "--model",
            "m.yaml",
        ])
        .expect("must parse")
        .command
        else {
            panic!("expected Contract");
        };
        let ContractSubcommand::Capture(c) = ct.subcommand else {
            panic!("expected Capture");
        };
        assert_eq!(c.run_dir, PathBuf::from("play_log/latest"));
        assert_eq!(c.model, PathBuf::from("m.yaml"));
        assert!(!c.include_infra);

        // `dump --output` has NO clap default on purpose: the library
        // applies `system_model.yaml` for `None`. Substituting a default
        // here would be harmless today and wrong the moment the library's
        // fallback changes.
        let Command::Dump(d) = parse(&["dump", "launch", "pkg", "f.launch.xml"])
            .expect("must parse")
            .command
        else {
            panic!("expected Dump");
        };
        assert_eq!(d.output, None);
    }

    /// `dump`'s `--output` is `global = true`, so clap accepts
    /// them on either side of the `launch` subcommand and its positional
    /// launch arguments. The Autoware shape (several `KEY:=VALUE` args, then
    /// a flag) is the case that regressed before.
    #[test]
    fn dump_launch_flag_after_two_launch_arguments() {
        let opts = parse(&[
            "dump",
            "launch",
            "pkg",
            "file.launch.xml",
            "vehicle_model:=sample_vehicle",
            "sensor_model:=sample_sensor_kit",
            "--output",
            "aw.yaml",
        ])
        .expect("--output after KEY:=VALUE launch args must parse (dump's global flags)");
        let Command::Dump(dump_args) = opts.command else {
            panic!("expected Dump");
        };
        assert_eq!(dump_args.output, Some(PathBuf::from("aw.yaml")));
        // Phase 47.B2 retired `dump run`: `DumpSubcommand` has exactly one
        // variant, so this destructure is irrefutable — no `else` arm.
        let DumpSubcommand::Launch(args) = dump_args.subcommand;
        assert_eq!(
            args.launch_arguments,
            vec![
                "vehicle_model:=sample_vehicle".to_string(),
                "sensor_model:=sample_sensor_kit".to_string(),
            ]
        );
    }

    #[test]
    fn dump_launch_flag_before_subcommand_still_works() {
        let opts = parse(&[
            "dump",
            "--output",
            "aw.yaml",
            "launch",
            "pkg",
            "file.launch.xml",
            "vehicle_model:=sample_vehicle",
        ])
        .expect("--output before `launch` must still parse");
        let Command::Dump(dump_args) = opts.command else {
            panic!("expected Dump");
        };
        assert_eq!(dump_args.output, Some(PathBuf::from("aw.yaml")));
    }

    #[test]
    fn launch_flag_after_launch_arguments() {
        let opts = parse(&[
            "launch",
            "pkg",
            "file.launch.xml",
            "mode:=velodyne",
            "--parser",
            "python",
        ])
        .expect("flag after KEY:=VALUE must parse");
        let Command::Launch(args) = opts.command else {
            panic!("expected Launch");
        };
        assert_eq!(
            args.launch.launch_arguments,
            vec!["mode:=velodyne".to_string()]
        );
        assert_eq!(args.launch.parser, ParserBackend::Python);
    }

    #[test]
    fn launch_flag_before_launch_arguments_still_works() {
        let opts = parse(&[
            "launch",
            "pkg",
            "file.launch.xml",
            "--parser",
            "python",
            "mode:=velodyne",
        ])
        .expect("flag before KEY:=VALUE must still parse");
        let Command::Launch(args) = opts.command else {
            panic!("expected Launch");
        };
        assert_eq!(
            args.launch.launch_arguments,
            vec!["mode:=velodyne".to_string()]
        );
        assert_eq!(args.launch.parser, ParserBackend::Python);
    }

    #[test]
    fn resolve_flag_after_launch_arguments() {
        let opts = parse(&[
            "resolve",
            "pkg",
            "file.launch.xml",
            "mode:=velodyne",
            "--sched",
            "system.posix.yaml",
            "-o",
            "model.yaml",
        ])
        .expect("--sched/-o after KEY:=VALUE must parse");
        let Command::Resolve(args) = opts.command else {
            panic!("expected Resolve");
        };
        assert_eq!(args.launch_arguments, vec!["mode:=velodyne".to_string()]);
        assert_eq!(args.sched, Some(PathBuf::from("system.posix.yaml")));
        assert_eq!(args.out, "model.yaml");
    }

    #[test]
    fn check_flag_after_launch_arguments() {
        let opts = parse(&[
            "check",
            "pkg",
            "file.launch.xml",
            "mode:=velodyne",
            "--sched",
            "system.posix.yaml",
        ])
        .expect("--sched after KEY:=VALUE must parse");
        let Command::Check(args) = opts.command else {
            panic!("expected Check");
        };
        assert_eq!(args.launch_arguments, vec!["mode:=velodyne".to_string()]);
        assert_eq!(args.sched, Some(PathBuf::from("system.posix.yaml")));
    }

    #[test]
    fn unrecognized_flag_in_launch_arguments_errors_clearly() {
        // A bare unknown flag among launch arguments must be rejected by
        // clap with a clear error, not silently absorbed into
        // `launch_arguments` (the old trailing_var_arg behavior).
        let result = parse(&[
            "check",
            "pkg",
            "file.launch.xml",
            "mode:=velodyne",
            "--not-a-real-flag",
        ]);
        let err = match result {
            Ok(_) => panic!("unknown flag must not be silently swallowed"),
            Err(err) => err,
        };
        assert_eq!(err.kind(), clap::error::ErrorKind::UnknownArgument);
    }

    #[test]
    fn double_dash_separator_forces_positional_launch_arguments() {
        // `--` still works as an explicit separator: everything after it
        // is treated as a positional launch argument even if it looks
        // like a flag.
        let opts = parse(&[
            "launch",
            "pkg",
            "file.launch.xml",
            "--",
            "--looks-like-flag",
        ])
        .expect("-- separator must force positional parsing");
        let Command::Launch(args) = opts.command else {
            panic!("expected Launch");
        };
        assert_eq!(
            args.launch.launch_arguments,
            vec!["--looks-like-flag".to_string()]
        );
    }

    #[test]
    fn launch_accepts_check_after_launch_arguments() {
        let opts = parse(&[
            "launch",
            "pkg",
            "file.launch.xml",
            "mode:=velodyne",
            "--check",
        ])
        .expect("--check must parse after KEY:=VALUE launch arguments");
        let Command::Launch(args) = opts.command else {
            panic!("expected Launch");
        };
        assert!(args.check, "--check must set the flag");
        assert_eq!(
            args.launch.launch_arguments,
            vec!["mode:=velodyne".to_string()]
        );
    }

    #[test]
    fn launch_check_defaults_off() {
        let opts = parse(&["launch", "pkg", "file.launch.xml"]).expect("must parse");
        let Command::Launch(args) = opts.command else {
            panic!("expected Launch");
        };
        assert!(!args.check, "--check must default to false");
    }

    #[test]
    fn run_accepts_check() {
        let opts =
            parse(&["run", "demo_nodes_cpp", "talker", "--check"]).expect("run --check must parse");
        let Command::Run(args) = opts.command else {
            panic!("expected Run");
        };
        assert!(args.check);
    }

    #[test]
    fn up_takes_a_model_positionally_and_via_flag() {
        let a = parse(&["up", "system_model.yaml"]).expect("positional model must parse");
        let Command::Up(args) = a.command else {
            panic!("expected Up")
        };
        assert_eq!(args.model_path, Some(PathBuf::from("system_model.yaml")));

        let b = parse(&["up", "--model", "system_model.yaml"]).expect("--model must parse");
        let Command::Up(args) = b.command else {
            panic!("expected Up")
        };
        assert_eq!(args.model, Some(PathBuf::from("system_model.yaml")));
    }

    #[test]
    fn replay_still_parses_so_it_can_be_redirected() {
        // Hidden, not deleted: it must accept the old arguments so the error
        // can echo the user's own invocation back in the new form. clap's
        // bare "unrecognized subcommand" is what took down every nano-ros
        // platform's fixture build (issue 0285).
        let opts = parse(&["replay", "system_model.yaml"])
            .expect("`replay` must still PARSE so it can be redirected");
        assert!(matches!(opts.command, Command::Replay(_)));
    }
}
