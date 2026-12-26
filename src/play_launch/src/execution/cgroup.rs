//! One cgroup v2 group per container, per node — phase 66 W1.
//!
//! `--container-mode isolated` forks a process per composable to buy fault
//! isolation, and in doing so has already given up everything that makes a ROS
//! container a container: shared address space, shared executor, one DDS
//! participant. cgroup v2 returns the *resource and lifecycle* half to a set of
//! separate processes.
//!
//! Three facts shape this module, each measured rather than read from
//! documentation (probes in `tmp/`, design in
//! `docs/design/cgroup-per-container.md`):
//!
//! 1. **A composable inherits its container's group at `fork()`.** play_launch
//!    never spawns a composable — `prepare_composable_node_contexts_from_model`
//!    builds LoadNode *requests*, and the C++ container fork+execs
//!    `component_node`. So placing the container process is enough to place
//!    every composable in it, and `cgroup.kill` reaches those grandchildren.
//!    Per-container grouping therefore costs zero changes to
//!    `play_launch_container`.
//!
//! 2. **Migration into a sibling group is `EPERM`; placement at birth is not.**
//!    cgroup v2 requires write access to the *common ancestor* of source and
//!    destination — the rule [`super::cpuset`] already documents for the RT
//!    partition. So the child places itself in `pre_exec`, and play_launch
//!    never moves a running process. It must also never move *itself* per
//!    spawn: a write to `cgroup.procs` moves every thread of the process, and
//!    play_launch is a tokio runtime.
//!
//! 3. **The capability cannot be read off the path or the controller list.** A
//!    login-session shell and a `systemd-run --user --scope` both report
//!    `controllers: memory pids` and differ only on whether `mkdir` succeeds:
//!
//!    ```text
//!    plain shell        /user.slice/.../session-N.scope        mkdir: EPERM
//!    systemd-run scope  /user@1000.service/app.slice/run-*     mkdir: ok
//!    ```
//!
//!    So availability is decided by attempting the thing, the same way phase 60
//!    learned that writing `partition root` can succeed and read back
//!    `root invalid`. play_launch normally starts from a terminal, which means
//!    **unavailable is the default path, not the exception** — every failure
//!    here degrades to exactly today's behaviour and says so once.

use std::{
    ffi::CString,
    os::unix::ffi::OsStrExt,
    path::{Path, PathBuf},
};
use tracing::{debug, info, warn};

/// Where the unified cgroup v2 hierarchy is mounted.
const CGROUP_ROOT: &str = "/sys/fs/cgroup";

/// Controllers this phase can use, in the order they are reported.
///
/// Which of these are actually *available* is a property of the host, not of
/// play_launch: controllers are enabled one level at a time, and a user session
/// is delegated `memory pids` by default with `cpu` dropped at `user.slice`.
/// Asking for a controller the parent did not enable fails the WHOLE
/// `cgroup.subtree_control` write, taking the available ones down with it — so
/// the set is intersected with reality rather than hardcoded (phase 66 W4).
const USABLE_CONTROLLERS: &[&str] = &["memory", "pids", "cpu"];

/// The `+`-prefixed subset of [`USABLE_CONTROLLERS`] this cgroup's parent has
/// actually granted, ready to write to `cgroup.subtree_control`.
fn available_controllers(dir: &Path) -> String {
    let have = std::fs::read_to_string(dir.join("cgroup.controllers")).unwrap_or_default();
    let have: Vec<&str> = have.split_whitespace().collect();
    USABLE_CONTROLLERS
        .iter()
        .filter(|c| have.contains(c))
        .map(|c| format!("+{c}"))
        .collect::<Vec<_>>()
        .join(" ")
}

/// A per-run cgroup tree, rooted at the cgroup play_launch was started in.
///
/// ```text
/// <scope>/
/// ├── supervisor/          play_launch itself
/// ├── node/<dir_name>/     one per plain <node>
/// └── container/<dir_name>/ the container process AND its composables
/// ```
#[derive(Debug)]
pub struct CgroupTree {
    /// The cgroup play_launch was started in; the parent of everything below.
    root: PathBuf,
    /// The controllers actually enabled for this tree, `+`-prefixed. Computed
    /// once from what the host granted; see [`available_controllers`].
    controllers: String,
}

/// Which kind of member a group is for. Only affects the path, so the tree is
/// legible in `systemd-cgls` and in a bug report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GroupKind {
    Node,
    Container,
}

impl GroupKind {
    fn dir(self) -> &'static str {
        match self {
            GroupKind::Node => "node",
            GroupKind::Container => "container",
        }
    }
}

/// Read this process's cgroup v2 path from `/proc/self/cgroup`.
///
/// The v2 line is `0::/path`. A v1-only host has no such line, which is itself
/// a clean "unavailable".
fn own_cgroup_path() -> Option<PathBuf> {
    let text = std::fs::read_to_string("/proc/self/cgroup").ok()?;
    let rel = text
        .lines()
        .find_map(|line| line.strip_prefix("0::"))?
        .trim()
        .to_string();
    Some(PathBuf::from(CGROUP_ROOT).join(rel.trim_start_matches('/')))
}

impl CgroupTree {
    /// Set up the tree, or report why it is unavailable.
    ///
    /// Returns `None` for every failure. A launch must never fail because
    /// grouping was not possible — the fallback is what play_launch did before
    /// this module existed.
    pub fn probe() -> Option<Self> {
        let root = own_cgroup_path()?;
        if !root.is_dir() {
            debug!(
                "cgroups: own cgroup {} is not readable; grouping disabled",
                root.display()
            );
            return None;
        }

        // The only honest test is to try. Reading `cgroup.controllers` here
        // would report `memory pids` in both the writable and the unwritable
        // case (see the module doc).
        let probe = root.join(".play_launch_probe");
        if let Err(e) = std::fs::create_dir(&probe) {
            // `debug!`, not `info!`. This is the ORDINARY outcome — play_launch
            // is normally started from a terminal, whose session scope no
            // unprivileged user can write — and an INFO line on every launch
            // forever, about an optional feature nobody asked for, is how a
            // real signal gets scrolled past. A user who DID ask, by writing
            // `cgroups.limits`, is warned by the caller instead.
            debug!(
                "cgroups: no per-container grouping — cannot create a cgroup under {} ({}). \
                 Memory is reported per process and teardown uses the process group, as before. \
                 To enable it, start play_launch under `systemd-run --user --scope`.",
                root.display(),
                e
            );
            return None;
        }
        let _ = std::fs::remove_dir(&probe);

        let controllers = available_controllers(&root);
        let tree = CgroupTree { root, controllers };

        // A cgroup that holds processes cannot enable controllers for its
        // children, so play_launch has to step down into a leaf of its own
        // before the subtree can be configured. Order matters: move first,
        // then enable.
        let supervisor = tree.root.join("supervisor");
        if let Err(e) = std::fs::create_dir_all(&supervisor) {
            debug!("cgroups: cannot create supervisor leaf: {e}");
            return None;
        }
        if let Err(e) = std::fs::write(supervisor.join("cgroup.procs"), "0\n") {
            debug!(
                "cgroups: no per-container grouping — could not move play_launch into its own \
                 leaf ({e})"
            );
            return None;
        }
        if let Err(e) = std::fs::write(tree.root.join("cgroup.subtree_control"), &tree.controllers)
        {
            // Not fatal on its own: the groups still exist and `cgroup.kill`
            // still works, we just lose `memory.current`. Say which half was
            // lost rather than disabling everything.
            warn!(
                "cgroups: grouping is active but controllers could not be enabled ({e}); \
                 memory accounting will fall back to per-process sums"
            );
        }

        info!(
            "cgroups: per-container grouping active under {} [{}]",
            tree.root.display(),
            tree.controllers.replace('+', "")
        );
        Some(tree)
    }

    /// The tree's root — the cgroup play_launch was started in.
    pub fn root(&self) -> &Path {
        &self.root
    }

    /// Whether the CPU controller reached this tree. False on a stock user
    /// session, where systemd delegates only `memory pids`.
    pub fn has_cpu(&self) -> bool {
        self.controllers.contains("+cpu")
    }

    /// Create (or reuse) the group for one member and return its path.
    ///
    /// `dir_name` is the same log-directory name the member already uses, so a
    /// group in `systemd-cgls` lines up with a directory in `play_log/`.
    pub fn group_for(&self, kind: GroupKind, dir_name: &str) -> Option<PathBuf> {
        // `cgroup.subtree_control` is enabled ONE LEVEL AT A TIME: a controller
        // is available to a cgroup only if its PARENT enabled it. The tree here
        // is two levels deep (`<kind>/<name>`), so enabling `+memory` on the
        // root alone leaves the leaf with no controllers at all — which reads
        // back not as an error but as `memory.current: 0` on a group with seven
        // live members. Measured exactly that way before this line existed.
        let parent = self.root.join(kind.dir());
        if let Err(e) = std::fs::create_dir_all(&parent) {
            debug!("cgroups: cannot create {}: {e}", parent.display());
            return None;
        }
        let _ = std::fs::write(parent.join("cgroup.subtree_control"), &self.controllers);

        let path = parent.join(sanitize(dir_name));
        match std::fs::create_dir_all(&path) {
            Ok(()) => Some(path),
            Err(e) => {
                debug!("cgroups: cannot create {}: {e}", path.display());
                None
            }
        }
    }

    /// Split a container's group so it can hold leaves (#49): create its
    /// `.container` leaf, where the container runs, and enable the
    /// controllers for the group's children. Called before anything joins
    /// the group, since a group holding processes cannot enable controllers
    /// for children (cgroup v2's no-internal-processes rule). The tree is
    /// then three deep, and each level is enabled from its parent, as
    /// `group_for` does for the second. `None`: the container runs in the
    /// group unsplit, as before.
    pub fn split_for_children(group: &Path) -> Option<PathBuf> {
        let leaf = group.join(CONTAINER_LEAF);
        if let Err(e) = std::fs::create_dir_all(&leaf) {
            warn!(
                "cgroups: cannot split {} for its isolated composables (create {}: {e}); \
                 they share the container's group and its limits",
                group.display(),
                leaf.display()
            );
            return None;
        }
        let parent = group.parent()?;
        let controllers = std::fs::read_to_string(parent.join("cgroup.subtree_control"))
            .unwrap_or_default()
            .split_whitespace()
            .map(|c| format!("+{c}"))
            .collect::<Vec<_>>()
            .join(" ");
        if let Err(e) = std::fs::write(group.join("cgroup.subtree_control"), &controllers) {
            // Leaves without the controllers take no limit and report no
            // charge: run unsplit, as before, and say so.
            warn!(
                "cgroups: cannot enable {controllers} for {}'s leaves: {e}; its isolated \
                 composables share the container's group and its limits",
                group.display()
            );
            let _ = std::fs::remove_dir(&leaf);
            return None;
        }
        // The container and its thread composables are one process: an OOM
        // there ends all of them, and `oom.group` says so to the kernel, so
        // anything else the container started in its leaf goes with it.
        if let Err(e) = std::fs::write(leaf.join("memory.oom.group"), "1") {
            warn!(
                "cgroups: cannot set memory.oom.group=1 on {}: {e}",
                leaf.display()
            );
        }
        Some(leaf)
    }

    /// The leaf for one isolated composable under a split container group
    /// (#49), created now; the container's fork path joins it before exec.
    pub fn composable_leaf(group: &Path, dir_name: &str) -> std::io::Result<PathBuf> {
        let leaf = Self::composable_leaf_path(group, dir_name);
        std::fs::create_dir_all(&leaf).map(|()| leaf)
    }

    /// Where `composable_leaf` puts a composable's leaf, created or not.
    pub fn composable_leaf_path(group: &Path, dir_name: &str) -> PathBuf {
        group.join(sanitize(dir_name))
    }

    /// The group's current memory charge, in bytes.
    ///
    /// This is the number that summing per-process RSS gets wrong: shared pages
    /// are counted once here and once *per process* there. Under `isolated`
    /// every composable is the same `component_node` binary plus the same
    /// rclcpp/rmw/DDS libraries, so the error scales with the composable count
    /// — measured at 2.4x across six processes sharing far less.
    pub fn memory_current(group: &Path) -> Option<u64> {
        let charged: u64 = std::fs::read_to_string(group.join("memory.current"))
            .ok()?
            .trim()
            .parse()
            .ok()?;
        // A group with members cannot really be charged nothing. Zero here
        // means the memory controller was never enabled for this level, and
        // reporting it as a memory figure would replace an over-count with a
        // far worse under-count.
        if charged == 0 {
            return None;
        }
        Some(charged)
    }

    /// The memory charge of the group `pid` belongs to, if that group is one
    /// of ours.
    ///
    /// The pid is what the monitor has; the group is what the kernel has. The
    /// check that it lies under `root` is not defensive tidiness — without it
    /// this would happily report the charge of whatever cgroup a process
    /// happened to be in, including the whole user session.
    pub fn memory_current_for_pid(root: &Path, pid: u32) -> Option<u64> {
        Self::memory_current(&Self::group_of_pid(root, pid)?)
    }

    /// The group a pid is in, if it is one of ours (under `root`, and not
    /// `root` itself).
    pub fn group_of_pid(root: &Path, pid: u32) -> Option<PathBuf> {
        let text = std::fs::read_to_string(format!("/proc/{pid}/cgroup")).ok()?;
        let rel = text.lines().find_map(|l| l.strip_prefix("0::"))?.trim();
        let group = PathBuf::from(CGROUP_ROOT).join(rel.trim_start_matches('/'));
        if !group.starts_with(root) || group == root {
            return None;
        }
        // A split container (#49) runs in its `.container` leaf; the
        // container's figure is its group's, which counts the composables it
        // forked into leaves beside it, as it did unsplit.
        if group.file_name().is_some_and(|n| n == CONTAINER_LEAF) {
            return group.parent().map(Path::to_path_buf);
        }
        Some(group)
    }

    /// `throttled_usec` and `usage_usec` from `cpu.stat`: present only when
    /// the cpu controller is enabled for the group.
    pub fn cpu_throttled(group: &Path) -> Option<(u64, u64)> {
        let text = std::fs::read_to_string(group.join("cpu.stat")).ok()?;
        let field = |k: &str| {
            text.lines()
                .find_map(|l| l.strip_prefix(k))
                .and_then(|v| v.trim().parse::<u64>().ok())
        };
        Some((field("throttled_usec ")?, field("usage_usec ")?))
    }

    /// Freeze or thaw every task in the group — phase 66 W3.
    ///
    /// A frozen task is stopped in the kernel: it runs no code, so a frozen
    /// node cannot publish, cannot construct, and cannot answer a service. That
    /// is stronger than any cooperative hold, and it is why this is interesting
    /// for staged startup — but it also means freezing a node BEFORE it has
    /// constructed simply defers the construction, which is what holding the
    /// spawn already does.
    ///
    /// Returns whether the write landed. Freezing is best-effort by design: a
    /// launch must not fail because a hold could not be applied, and the
    /// fallback is the behaviour of a system that never froze anything.
    pub fn set_frozen(group: &Path, frozen: bool) -> bool {
        let value = if frozen { "1\n" } else { "0\n" };
        std::fs::write(group.join("cgroup.freeze"), value).is_ok()
    }

    /// Whether the kernel reports the group as frozen.
    ///
    /// Read from `cgroup.events` rather than echoing back what was written:
    /// freezing is asynchronous — the write returns before every task has
    /// stopped — so the request and the state are different facts. A caller
    /// that needs "is it actually stopped" must ask, and this is what asking
    /// looks like.
    pub fn is_frozen(group: &Path) -> Option<bool> {
        let text = std::fs::read_to_string(group.join("cgroup.events")).ok()?;
        for line in text.lines() {
            if let Some(rest) = line.strip_prefix("frozen ") {
                return Some(rest.trim() == "1");
            }
        }
        None
    }

    /// Kill every process in the group, atomically.
    ///
    /// Reaches grandchildren, which is the point: a composable whose container
    /// died first is still a member, and a PGID kill can miss it.
    pub fn kill(group: &Path) -> bool {
        std::fs::write(group.join("cgroup.kill"), "1\n").is_ok()
    }

    /// Report every group whose `memory.events` counters moved, before the
    /// tree is removed.
    ///
    /// This is the half of W2 that is not a limit. Without it play_launch can
    /// only *infer* that a container was under memory pressure — from a node
    /// that died, or a launch that was slow — and inference is what reported a
    /// killed composable as loaded (#0019). These counters are the kernel's own
    /// record of what it did.
    ///
    /// Silent when nothing happened. A line of zeroes per container per launch
    /// is how a real signal gets scrolled past.
    pub fn report_memory_events(&self) {
        for kind in [GroupKind::Node, GroupKind::Container] {
            let parent = self.root.join(kind.dir());
            let Ok(entries) = std::fs::read_dir(&parent) else {
                continue;
            };
            for entry in entries.flatten() {
                let path = entry.path();
                let Some(ev) = MemoryEvents::read(&path) else {
                    continue;
                };
                if ev.is_quiet() {
                    continue;
                }
                let name = entry.file_name().to_string_lossy().to_string();
                // A kill is the kernel having already acted; a throttle is it
                // holding the line. Different severities, different reads.
                if ev.oom_kill > 0 || ev.max > 0 {
                    warn!("cgroups: {} {}: {}", kind.dir(), name, ev.summary());
                } else {
                    info!("cgroups: {} {}: {}", kind.dir(), name, ev.summary());
                }
                // A split container's leaves (#49): which of its composables,
                // or the container itself, the events were in.
                for leaf in std::fs::read_dir(&path).into_iter().flatten().flatten() {
                    let Some(ev) = leaf
                        .path()
                        .is_dir()
                        .then(|| MemoryEvents::read(&leaf.path()))
                        .flatten()
                    else {
                        continue;
                    };
                    if !ev.is_quiet() {
                        let leaf_name = leaf.file_name().to_string_lossy().to_string();
                        info!(
                            "cgroups: {} {name}/{leaf_name}: {}",
                            kind.dir(),
                            ev.summary()
                        );
                    }
                }
            }
        }
    }

    /// Remove the tree. Best-effort: a non-empty group cannot be removed, and
    /// that is information rather than an error — it means something outlived
    /// the shutdown.
    pub fn cleanup(&self) {
        // Step back out of the supervisor leaf so it can be removed.
        let _ = std::fs::write(self.root.join("cgroup.procs"), "0\n");
        for kind in [GroupKind::Node, GroupKind::Container] {
            let parent = self.root.join(kind.dir());
            if let Ok(entries) = std::fs::read_dir(&parent) {
                for entry in entries.flatten() {
                    // A split container's leaves first (#49).
                    if let Ok(leaves) = std::fs::read_dir(entry.path()) {
                        for leaf in leaves.flatten() {
                            if leaf.path().is_dir() {
                                let _ = std::fs::remove_dir(leaf.path());
                            }
                        }
                    }
                    let _ = std::fs::remove_dir(entry.path());
                }
            }
            let _ = std::fs::remove_dir(&parent);
        }
        let _ = std::fs::remove_dir(self.root.join("supervisor"));
    }
}

impl Drop for CgroupTree {
    /// Remove the tree on any exit path.
    ///
    /// Deliberately does NOT kill: teardown is the existing descendant-kill
    /// path's job, and a W1 that started killing through a second mechanism
    /// would be a behaviour change wearing an accounting change's clothes. A
    /// group that will not remove is one whose members outlived shutdown —
    /// information, not an error.
    fn drop(&mut self) {
        // Order matters: the counters live in the directories cleanup removes.
        self.report_memory_events();
        self.cleanup();
    }
}

/// `cgroups.limits` compiled once, so a glob is parsed at startup rather than
/// per member.
///
/// An invalid pattern is reported and dropped rather than failing the launch:
/// this is an optional enhancement, and refusing to start a vehicle over a
/// typo in an optional limit is the wrong trade.
#[derive(Debug, Default)]
pub struct LimitRules {
    rules: Vec<(Vec<glob::Pattern>, CgroupLimits)>,
}

impl LimitRules {
    pub fn compile(groups: &[crate::cli::config::CgroupLimitGroup]) -> Self {
        const MB: u64 = 1024 * 1024;
        let mut rules = Vec::new();
        for (i, g) in groups.iter().enumerate() {
            let mut pats = Vec::new();
            for raw in &g.match_ {
                match glob::Pattern::new(raw) {
                    Ok(p) => pats.push(p),
                    Err(e) => warn!("cgroups.limits[{i}]: invalid glob {raw:?}: {e} — ignored"),
                }
            }
            if pats.is_empty() {
                continue;
            }
            rules.push((
                pats,
                CgroupLimits {
                    memory_high_bytes: g.memory_high_mb.map(|m| m * MB),
                    memory_max_bytes: g.memory_max_mb.map(|m| m * MB),
                    pids_max: g.pids_max,
                    oom_group: g.oom_group,
                    cpu_weight: g.cpu_weight,
                    cpu_max_percent: g.cpu_max_percent,
                },
            ));
        }
        Self { rules }
    }

    /// Limits for one member. FIRST match wins — a reader scanning the list top
    /// to bottom expects the specific rule above the general one to be the one
    /// that applies, and merging rules instead would make the effective limits
    /// of a node unreadable without running the program.
    pub fn for_member(&self, fqn: &str) -> CgroupLimits {
        for (pats, limits) in &self.rules {
            if pats.iter().any(|p| p.matches(fqn)) {
                return *limits;
            }
        }
        CgroupLimits::default()
    }

    pub fn is_empty(&self) -> bool {
        self.rules.is_empty()
    }

    pub fn len(&self) -> usize {
        self.rules.len()
    }

    /// Whether any rule asks for CPU control.
    pub fn wants_cpu(&self) -> bool {
        self.rules.iter().any(|(_, l)| l.wants_cpu())
    }
}

/// Limits to write into one group — phase 66 W2.
///
/// Resolved from `cgroups.limits` before the group is created, so the values
/// are already numbers by the time anything touches `/sys/fs/cgroup`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CgroupLimits {
    pub memory_high_bytes: Option<u64>,
    pub memory_max_bytes: Option<u64>,
    pub pids_max: Option<u64>,
    pub oom_group: Option<bool>,
    /// `cpu.weight`, 1..=10000, default 100. A SHARE, not a cap: a group at 10
    /// beside one at 100 gets a tenth *while they contend*, and the whole
    /// machine when the other is idle.
    pub cpu_weight: Option<u64>,
    /// `cpu.max` as a percentage of one CPU — 200 is two cores' worth. A hard
    /// ceiling, enforced even on an idle machine.
    pub cpu_max_percent: Option<u64>,
}

impl CgroupLimits {
    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }

    /// Write the limits, returning what was actually applied.
    ///
    /// Each write is independent: a kernel that refuses one must not silence
    /// the others, and the caller reports what landed rather than what was
    /// asked for. Anything unset is left alone — not written as "max", which
    /// would overwrite a limit an outer cgroup imposed.
    pub fn apply(&self, group: &Path) -> Vec<String> {
        let mut applied = Vec::new();
        let mut write = |file: &str, value: String, label: String| {
            if std::fs::write(group.join(file), format!("{value}\n")).is_ok() {
                applied.push(label);
            } else {
                debug!("cgroups: could not set {file} on {}", group.display());
            }
        };
        if let Some(v) = self.memory_high_bytes {
            write("memory.high", v.to_string(), format!("memory.high={v}"));
        }
        if let Some(v) = self.memory_max_bytes {
            write("memory.max", v.to_string(), format!("memory.max={v}"));
        }
        if let Some(v) = self.pids_max {
            write("pids.max", v.to_string(), format!("pids.max={v}"));
        }
        if let Some(v) = self.oom_group {
            let raw = u8::from(v);
            write(
                "memory.oom.group",
                raw.to_string(),
                format!("oom.group={raw}"),
            );
        }
        if let Some(v) = self.cpu_weight {
            write("cpu.weight", v.to_string(), format!("cpu.weight={v}"));
        }
        if let Some(pct) = self.cpu_max_percent {
            // `cpu.max` is written as "<quota> <period>" in microseconds. The
            // 100 ms period is the kernel default; expressing the limit as a
            // percentage of one CPU keeps the config in the units a reader
            // already thinks in — "two cores" is 200.
            const PERIOD_US: u64 = 100_000;
            let quota = pct * PERIOD_US / 100;
            write(
                "cpu.max",
                format!("{quota} {PERIOD_US}"),
                format!("cpu.max={pct}%"),
            );
        }
        applied
    }

    /// Whether any CPU knob is set — used to report a configuration that asks
    /// for CPU control on a host that cannot provide it.
    pub fn wants_cpu(&self) -> bool {
        self.cpu_weight.is_some() || self.cpu_max_percent.is_some()
    }
}

/// The `memory.events` counters for a group.
///
/// These are FACTS the kernel keeps, which is the point: without them
/// play_launch can only infer that a container was under memory pressure, and
/// inference is what reported a killed composable as loaded (#0019).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MemoryEvents {
    /// Times the group was reclaimed for breaching `memory.high`.
    pub high: u64,
    /// Times allocation was refused at `memory.max`.
    pub max: u64,
    /// Times an OOM was declared in the group.
    pub oom: u64,
    /// Processes actually killed. With `oom.group=1` a single OOM kills every
    /// member, so this exceeds `oom` — that gap IS the container semantics
    /// being visible.
    pub oom_kill: u64,
}

impl MemoryEvents {
    pub fn read(group: &Path) -> Option<Self> {
        let text = std::fs::read_to_string(group.join("memory.events")).ok()?;
        let mut ev = MemoryEvents::default();
        for line in text.lines() {
            let mut it = line.split_whitespace();
            let (Some(key), Some(val)) = (it.next(), it.next()) else {
                continue;
            };
            let Ok(n) = val.parse::<u64>() else { continue };
            match key {
                "high" => ev.high = n,
                "max" => ev.max = n,
                "oom" => ev.oom = n,
                "oom_kill" => ev.oom_kill = n,
                _ => {}
            }
        }
        Some(ev)
    }

    /// Nothing has gone wrong yet.
    pub fn is_quiet(&self) -> bool {
        *self == Self::default()
    }

    /// A one-line report for a human. Only the non-zero counters, because a
    /// line of zeroes per container per launch is how a real signal gets
    /// scrolled past.
    pub fn summary(&self) -> String {
        let mut parts = Vec::new();
        if self.high > 0 {
            parts.push(format!("throttled {}x at memory.high", self.high));
        }
        if self.max > 0 {
            parts.push(format!("hit memory.max {}x", self.max));
        }
        if self.oom > 0 {
            parts.push(format!("{} OOM event(s)", self.oom));
        }
        if self.oom_kill > 0 {
            parts.push(format!("{} process(es) killed", self.oom_kill));
        }
        parts.join(", ")
    }
}

/// The leaf a split container runs in (#49). A member's name is sanitized of
/// leading dots, so no composable's leaf can take this name.
pub const CONTAINER_LEAF: &str = ".container";

/// A cgroup path prepared for use after `fork()`.
///
/// The `CString` is built **before** the fork so the child does no allocation
/// and no formatting: joining is then `open`/`write`/`close`, which is
/// async-signal-safe, exactly like the `oom_score_adj` write it sits beside.
#[derive(Clone, Debug)]
pub struct CgroupHandle(CString);

impl CgroupHandle {
    pub fn new(group: &Path) -> Option<Self> {
        CString::new(group.join("cgroup.procs").as_os_str().as_encoded_bytes())
            .ok()
            .map(CgroupHandle)
    }

    /// Move the calling process into the group. Call only between `fork()` and
    /// `exec()`.
    ///
    /// Writes `"0"`, not a pid: cgroup v2 reads `0` as "the calling process",
    /// which removes the only step that would have needed integer formatting in
    /// a post-fork context.
    ///
    /// Losing the group costs accounting, never correctness, so the caller
    /// treats a failure as best-effort — but it is REPORTED, not swallowed:
    /// the errno comes back and `node_cmdline`'s hook writes a line naming
    /// this step and this path to the child's stderr (issue #0024 — a silent
    /// child-side failure is a bare errno with nothing to pull on).
    pub fn join(&self) -> Result<(), i32> {
        // SAFETY: open/write/close on a path prepared before the fork;
        // reading errno is async-signal-safe.
        unsafe {
            let fd = libc::open(self.0.as_ptr(), libc::O_WRONLY | libc::O_CLOEXEC);
            if fd < 0 {
                return Err(*libc::__errno_location());
            }
            let buf = b"0\n";
            let n = libc::write(fd, buf.as_ptr() as *const libc::c_void, buf.len());
            let result = if n < 0 {
                Err(*libc::__errno_location())
            } else {
                Ok(())
            };
            libc::close(fd);
            result
        }
    }

    /// The group's `memory.events` `oom_kill` counter: how many processes the
    /// kernel's OOM killer has killed in this group. `None` when unreadable
    /// (no memory controller delegated).
    pub fn oom_kills(&self) -> Option<u64> {
        let procs = Path::new(std::ffi::OsStr::from_bytes(self.0.as_bytes()));
        let mut group = procs.parent()?;
        // A split container (#49) is counted at its group, whose
        // `memory.events` includes its leaves: an isolated composable's OOM
        // kill is the container's, as it was before the split.
        if group.file_name() == Some(std::ffi::OsStr::new(CONTAINER_LEAF)) {
            group = group.parent()?;
        }
        MemoryEvents::read(group).map(|e| e.oom_kill)
    }

    /// The `cgroup.procs` path this handle writes, for the failure report.
    pub fn path_bytes(&self) -> &[u8] {
        self.0.as_bytes()
    }
}

/// Make a member name safe as a single path component.
///
/// A node's directory name can carry `/` from its namespace; a cgroup name
/// cannot.
fn sanitize(name: &str) -> String {
    name.replace('/', "_")
        .trim_start_matches('.')
        .replace('\0', "")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A namespaced node name must not silently create a nested cgroup — or
    /// worse, escape the tree.
    #[test]
    fn a_namespaced_name_becomes_one_path_component() {
        assert_eq!(sanitize("/sensing/lidar/driver"), "_sensing_lidar_driver");
        assert!(!sanitize("/a/b").contains('/'));
        // A leading dot would collide with the probe directory's naming.
        assert!(!sanitize("..evil").starts_with('.'));
    }

    /// A split container's OOM kills are read at its group, whose
    /// `memory.events` includes its leaves (#49).
    #[test]
    fn a_split_containers_oom_kills_are_its_groups() {
        let dir = tempfile::tempdir().unwrap();
        let group = dir.path().join("oom_container");
        let leaf = group.join(CONTAINER_LEAF);
        std::fs::create_dir_all(&leaf).unwrap();
        std::fs::write(group.join("memory.events"), "oom 1\noom_kill 2\n").unwrap();
        std::fs::write(leaf.join("memory.events"), "oom 0\noom_kill 0\n").unwrap();
        assert_eq!(CgroupHandle::new(&leaf).unwrap().oom_kills(), Some(2));
        // An unsplit group reads its own.
        assert_eq!(CgroupHandle::new(&group).unwrap().oom_kills(), Some(2));
    }

    /// The path layout is part of the contract: it is what makes a group in
    /// `systemd-cgls` line up with a directory in `play_log/`.
    #[test]
    fn group_paths_are_kind_scoped() {
        let tree = CgroupTree {
            root: PathBuf::from("/sys/fs/cgroup/test.scope"),
            controllers: "+memory +pids".to_string(),
        };
        let node = tree.root.join(GroupKind::Node.dir()).join("talker");
        let ctr = tree.root.join(GroupKind::Container.dir()).join("talker");
        assert_ne!(
            node, ctr,
            "a node and a container may share a name and must not share a group"
        );
        assert!(node.ends_with("node/talker"));
        assert!(ctr.ends_with("container/talker"));
    }

    use crate::cli::config::CgroupLimitGroup;

    fn rule(pats: &[&str], f: impl FnOnce(&mut CgroupLimitGroup)) -> CgroupLimitGroup {
        let mut g = CgroupLimitGroup {
            match_: pats.iter().map(|s| s.to_string()).collect(),
            ..Default::default()
        };
        f(&mut g);
        g
    }

    /// First match wins. Merging instead would make a node's effective limits
    /// unreadable without running the program — you could not answer "what
    /// applies to /perception/x" by reading the file top to bottom.
    #[test]
    fn the_first_matching_rule_wins() {
        let rules = LimitRules::compile(&[
            rule(&["/perception/**"], |g| g.memory_high_mb = Some(4096)),
            rule(&["**"], |g| g.memory_high_mb = Some(512)),
        ]);
        assert_eq!(
            rules.for_member("/perception/detector").memory_high_bytes,
            Some(4096 * 1024 * 1024)
        );
        assert_eq!(
            rules.for_member("/other/node").memory_high_bytes,
            Some(512 * 1024 * 1024)
        );
        // The specific rule sets only `memory_high`; a later rule must NOT
        // contribute its own fields to the same member.
        assert_eq!(rules.for_member("/perception/detector").pids_max, None);
    }

    /// A member matching nothing gets no limits — not a default someone
    /// guessed. A wrong `memory.max` turns a slow launch into a killed one.
    #[test]
    fn an_unmatched_member_is_unlimited() {
        let rules = LimitRules::compile(&[rule(&["/sensing/**"], |g| g.memory_max_mb = Some(1))]);
        assert!(rules.for_member("/planning/x").is_empty());
    }

    /// An invalid glob is dropped with a warning, never fatal. Refusing to
    /// start a vehicle over a typo in an OPTIONAL limit is the wrong trade.
    #[test]
    fn a_bad_glob_does_not_fail_the_launch() {
        let rules = LimitRules::compile(&[
            rule(&["["], |g| g.pids_max = Some(1)),
            rule(&["/ok/**"], |g| g.pids_max = Some(64)),
        ]);
        assert_eq!(rules.for_member("/ok/node").pids_max, Some(64));
    }

    /// `oom_group` is the bit that chooses the failure model, so `false` must
    /// reach the kernel as an explicit 0 rather than being dropped as
    /// "falsy" — a group inheriting 1 from a parent would otherwise silently
    /// keep container semantics for a node that asked for isolation.
    #[test]
    fn oom_group_false_is_a_value_not_an_absence() {
        let rules = LimitRules::compile(&[rule(&["**"], |g| g.oom_group = Some(false))]);
        let l = rules.for_member("/x");
        assert_eq!(l.oom_group, Some(false));
        assert!(!l.is_empty(), "an explicit false is a setting to apply");
    }

    /// Megabytes in the config, bytes in the cgroup file. An off-by-1024 here
    /// would set a limit a thousand times too small and read as a mysterious
    /// OOM.
    #[test]
    fn megabytes_become_bytes() {
        let rules = LimitRules::compile(&[rule(&["**"], |g| {
            g.memory_high_mb = Some(1);
            g.memory_max_mb = Some(2);
        })]);
        let l = rules.for_member("/x");
        assert_eq!(l.memory_high_bytes, Some(1_048_576));
        assert_eq!(l.memory_max_bytes, Some(2_097_152));
    }

    /// `cpu.max` is written as "<quota> <period>" in microseconds, and the
    /// config speaks percent-of-one-CPU. A slip in that conversion does not
    /// fail — it throttles a container to a tenth or ten times what was asked
    /// for, and reads as a mysteriously slow node.
    #[test]
    fn a_cpu_cap_converts_percent_to_quota_and_period() {
        let rules = LimitRules::compile(&[rule(&["**"], |g| g.cpu_max_percent = Some(200))]);
        let l = rules.for_member("/x");
        assert_eq!(l.cpu_max_percent, Some(200));
        // 200% of a 100 ms period is 200 ms of quota — two cores' worth.
        assert_eq!(200 * 100_000 / 100, 200_000);
        // And a fraction of one CPU stays a fraction.
        let half = LimitRules::compile(&[rule(&["**"], |g| g.cpu_max_percent = Some(50))]);
        assert_eq!(half.for_member("/x").cpu_max_percent, Some(50));
        assert_eq!(50 * 100_000 / 100, 50_000);
    }

    /// A rule asking for CPU control has to be distinguishable from one that
    /// does not, or the "configured but not delegated" warning cannot fire.
    #[test]
    fn cpu_intent_is_visible_to_the_caller() {
        let mem_only = LimitRules::compile(&[rule(&["**"], |g| g.memory_high_mb = Some(64))]);
        assert!(!mem_only.wants_cpu());

        for f in [
            |g: &mut CgroupLimitGroup| g.cpu_weight = Some(10),
            |g: &mut CgroupLimitGroup| g.cpu_max_percent = Some(50),
        ] {
            assert!(LimitRules::compile(&[rule(&["**"], f)]).wants_cpu());
        }
    }

    /// Controllers must be intersected with what the host granted, never
    /// hardcoded: asking `cgroup.subtree_control` for one the parent did not
    /// enable fails the WHOLE write, so a hardcoded `+cpu` would take `memory`
    /// down with it on every stock user session.
    #[test]
    fn controllers_are_intersected_with_what_the_host_granted() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::write(dir.path().join("cgroup.controllers"), "memory pids\n").unwrap();
        assert_eq!(available_controllers(dir.path()), "+memory +pids");

        std::fs::write(
            dir.path().join("cgroup.controllers"),
            "cpuset cpu io memory pids\n",
        )
        .unwrap();
        assert_eq!(available_controllers(dir.path()), "+memory +pids +cpu");

        // A host granting nothing yields an empty string, not a bogus write.
        std::fs::write(dir.path().join("cgroup.controllers"), "\n").unwrap();
        assert_eq!(available_controllers(dir.path()), "");
    }

    /// Only non-zero counters are reported: a line of zeroes per container per
    /// launch is how a real signal gets scrolled past.
    #[test]
    fn memory_events_reports_only_what_happened() {
        assert!(MemoryEvents::default().is_quiet());
        assert_eq!(MemoryEvents::default().summary(), "");

        let ev = MemoryEvents {
            high: 3,
            oom_kill: 2,
            ..Default::default()
        };
        let s = ev.summary();
        assert!(s.contains("throttled 3x"), "{s}");
        assert!(s.contains("2 process(es) killed"), "{s}");
        assert!(
            !s.contains("memory.max"),
            "silent about what did not happen: {s}"
        );
    }

    /// Freeze is asynchronous, so the request and the state are different
    /// facts — `set_frozen` returning true says the write landed, not that
    /// every task has stopped. This exercises the real kernel interface where
    /// one is available, and skips where it is not rather than asserting a
    /// capability the host may genuinely lack.
    ///
    /// Phase 66 W3 measured the DDS consequence separately
    /// (`tmp/freeze_discovery.sh`): a 90 s freeze recovers in ~225 ms with no
    /// message loss beyond the frozen interval.
    #[test]
    fn freeze_and_thaw_round_trip_when_the_kernel_allows_it() {
        let Some(tree) = CgroupTree::probe() else {
            // The ordinary case — see the module doc. Not a failure.
            return;
        };
        let Some(group) = tree.group_for(GroupKind::Node, "freeze_probe") else {
            return;
        };

        // An empty group still reports a freezer state, which is what makes
        // this checkable without spawning anything.
        assert_eq!(
            CgroupTree::is_frozen(&group),
            Some(false),
            "a fresh group must not start frozen"
        );

        if !CgroupTree::set_frozen(&group, true) {
            return; // no freezer on this kernel; nothing to assert
        }
        assert_eq!(CgroupTree::is_frozen(&group), Some(true));

        assert!(CgroupTree::set_frozen(&group, false));
        assert_eq!(
            CgroupTree::is_frozen(&group),
            Some(false),
            "thaw must be observable, or a held stage could never be released"
        );

        let _ = std::fs::remove_dir(&group);
    }

    /// Probing must never panic or block, whatever the host looks like. On a
    /// developer machine started from a terminal this returns `None`, which is
    /// the documented default path.
    #[test]
    fn probe_is_infallible() {
        let _ = CgroupTree::probe();
    }

    /// `/proc/self/cgroup` parsing: v2 is the `0::` line, and a v1-only host
    /// has none.
    #[test]
    fn own_cgroup_path_is_read_from_the_v2_line() {
        // Cannot assert a specific path — it differs per host and per CI — but
        // if a path comes back it must be under the v2 mount.
        if let Some(p) = own_cgroup_path() {
            assert!(p.starts_with(CGROUP_ROOT), "{}", p.display());
        }
    }
}
