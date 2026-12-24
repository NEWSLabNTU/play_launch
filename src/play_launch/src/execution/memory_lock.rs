//! Locking the memory of real-time nodes (premise N4 of
//! `docs/design/linux-guarantee-chain.md`).
//!
//! The lock is taken inside the node, by `libplay_launch_memlock.so`, since
//! `execve(2)` drops one taken earlier. `execution::sched_audit` reads back
//! whether it holds.

use super::sched_plan::SchedPlan;
use serde::Deserialize;
use std::{collections::HashMap, path::PathBuf, sync::OnceLock};

const SO_NAME: &str = "libplay_launch_memlock.so";
const SO_ENV: &str = "PLAY_LAUNCH_MEMLOCK_SO";
const ENV: &str = "PLAY_LAUNCH_MEMLOCK";

/// The `realtime:` section of `--config`.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RealtimeSettings {
    #[serde(default)]
    pub lock_memory: LockMemory,
    /// Watch the real-time nodes' CPUs for threads the plan does not have.
    #[serde(default)]
    pub watch_cpus: super::cpu_watch::WatchCpus,
    /// Keep other programs off the real-time nodes' CPUs.
    #[serde(default)]
    pub partition_cpus: super::partition::PartitionCpus,
    /// Ask the running nodes for their parameters, to compare with the launch.
    #[serde(default)]
    pub check_parameters: crate::health::params::Check,
    /// How real-time composables run their callbacks.
    #[serde(default)]
    pub executor: super::callback_order::Executor,
    /// Judge the contract on a thread above the real-time nodes.
    #[serde(default)]
    pub monitor: MonitorPriority,
    /// The longest a violation may wait to be judged before the run says so.
    #[serde(default)]
    pub monitor_delay_ms: Option<u64>,
}

impl RealtimeSettings {
    pub fn monitor_delay(&self) -> std::time::Duration {
        let ms = self
            .monitor_delay_ms
            .unwrap_or(crate::interception::monitor::DELAY_BOUND_MS);
        std::time::Duration::from_millis(ms)
    }
}

/// `realtime.monitor`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum MonitorPriority {
    /// Real-time priority when the plan has real-time nodes, a contract is
    /// enforced and the scheduling helper has its capability.
    #[default]
    Auto,
    Off,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum LockMemory {
    /// Lock when `RLIMIT_MEMLOCK` is unlimited. With a limit, a node that
    /// reaches it has its allocations refused, which can stop it.
    #[default]
    Auto,
    /// Lock whatever the limit is.
    On,
    Off,
}

/// Why this run's real-time nodes are, or are not, locked.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Decision {
    Lock,
    Skip(String),
}

pub fn decide(setting: LockMemory, hard_limit: Option<u64>) -> Decision {
    match (setting, hard_limit) {
        (LockMemory::Off, _) => Decision::Skip("`realtime.lock_memory` is off".into()),
        (LockMemory::On, _) | (LockMemory::Auto, None) => Decision::Lock,
        (LockMemory::Auto, Some(bytes)) => Decision::Skip(format!(
            "the locked-memory limit is {} MiB, and a node that reached it would have its \
             allocations refused. Set `memlock unlimited` for this user in \
             /etc/security/limits.d and log in again, or set `realtime.lock_memory: on`",
            bytes / (1 << 20)
        )),
    }
}

/// The hard `RLIMIT_MEMLOCK` in bytes, `None` for unlimited.
pub fn hard_limit() -> Option<u64> {
    let mut l = libc::rlimit {
        rlim_cur: 0,
        rlim_max: 0,
    };
    // SAFETY: getrlimit fills the struct it is given.
    unsafe { libc::getrlimit(libc::RLIMIT_MEMLOCK, &mut l) };
    (l.rlim_max != libc::RLIM_INFINITY).then_some(l.rlim_max)
}

static ENABLED: OnceLock<bool> = OnceLock::new();

/// Whether this run locks its real-time nodes, so the audit expects a lock.
pub fn enabled() -> bool {
    ENABLED.get().copied().unwrap_or(false)
}

/// The library and the nodes it locks.
pub struct MemoryLock {
    library: PathBuf,
    nodes: Vec<String>,
}

impl MemoryLock {
    /// `Err` says why nothing is locked. Only call for a plan that has a
    /// real-time node.
    pub fn new(setting: LockMemory, plan: &SchedPlan) -> Result<Self, String> {
        if let Decision::Skip(why) = decide(setting, hard_limit()) {
            return Err(why);
        }
        let library = find_library().ok_or_else(|| {
            format!(
                "{SO_NAME} was not found ({})",
                crate::util::preload_library::not_found(SO_ENV, "just build-memlock")
            )
        })?;
        let _ = ENABLED.set(true);
        Ok(Self {
            library,
            nodes: plan
                .real_time_nodes()
                .map(|(fqn, _)| fqn.to_string())
                .collect(),
        })
    }

    /// A plain node: one process, one node.
    pub fn inject_node(&self, fqn: Option<&str>, env: &mut HashMap<String, String>) {
        if fqn.is_some_and(|f| self.nodes.iter().any(|n| n == f)) {
            self.inject(env, "all".into());
        }
    }

    /// A container, whose composables inherit its environment. `members` are
    /// the container itself and its composables.
    pub fn inject_container<'a>(
        &self,
        members: impl Iterator<Item = &'a str>,
        env: &mut HashMap<String, String>,
    ) {
        let locked: Vec<&str> = members
            .filter(|m| self.nodes.iter().any(|n| n == m))
            .collect();
        if !locked.is_empty() {
            self.inject(env, locked.join(","));
        }
    }

    /// Last in `LD_PRELOAD`: the interceptor's place is fixed, and this
    /// library hooks nothing.
    fn inject(&self, env: &mut HashMap<String, String>, value: String) {
        let lib = self.library.display().to_string();
        let preload = match env.get("LD_PRELOAD") {
            Some(existing) if !existing.is_empty() => format!("{existing}:{lib}"),
            _ => lib,
        };
        env.insert("LD_PRELOAD".into(), preload);
        env.insert(ENV.into(), value);
    }
}

fn find_library() -> Option<PathBuf> {
    crate::util::preload_library::find(SO_ENV, SO_NAME, "play_launch_memlock")
}

/// Keep play_launch's own pages in RAM once they are used, for its monitor
/// thread. The whole process, since the thread reads what others allocate;
/// `MCL_ONFAULT` locks no page that nobody touched. A child starts unlocked.
pub fn lock_own_used_pages() -> std::io::Result<()> {
    let flags = libc::MCL_CURRENT | libc::MCL_FUTURE | libc::MCL_ONFAULT;
    // SAFETY: mlockall takes flags only.
    match unsafe { libc::mlockall(flags) } {
        0 => Ok(()),
        _ => Err(std::io::Error::last_os_error()),
    }
}

/// Bytes `pid` has locked (`VmLck`).
pub fn locked_bytes(pid: u32) -> Option<u64> {
    let status = std::fs::read_to_string(format!("/proc/{pid}/status")).ok()?;
    let line = status.lines().find_map(|l| l.strip_prefix("VmLck:"))?;
    let kib: u64 = line.split_whitespace().next()?.parse().ok()?;
    Some(kib * 1024)
}

/// Page faults of `pid` that waited for the disk since it started, all its
/// threads together (`majflt`, field 12 of `/proc/<pid>/stat`).
pub fn disk_faults(pid: u32) -> Option<u64> {
    let stat = std::fs::read_to_string(format!("/proc/{pid}/stat")).ok()?;
    let after_name = &stat[stat.rfind(')')? + 1..];
    after_name.split_whitespace().nth(9)?.parse().ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_finite_limit_is_not_used_unless_asked() {
        let g = Some(64 << 20);
        assert_eq!(decide(LockMemory::Auto, None), Decision::Lock);
        assert_eq!(decide(LockMemory::On, g), Decision::Lock);
        assert!(matches!(decide(LockMemory::Off, None), Decision::Skip(_)));
        let Decision::Skip(why) = decide(LockMemory::Auto, g) else {
            panic!("a finite limit must not be locked against by default");
        };
        assert!(why.contains("64 MiB"), "{why}");
    }

    #[test]
    fn only_real_time_members_are_named_and_the_preload_order_is_kept() {
        let lock = MemoryLock {
            library: "/l/lock.so".into(),
            nodes: vec!["/a".into(), "/c/x".into()],
        };
        let mut env = HashMap::from([("LD_PRELOAD".to_string(), "/l/i.so".to_string())]);
        lock.inject_container(["/c", "/c/x", "/c/y"].into_iter(), &mut env);
        assert_eq!(env["LD_PRELOAD"], "/l/i.so:/l/lock.so");
        assert_eq!(env[ENV], "/c/x");
        let mut env = HashMap::new();
        lock.inject_node(Some("/b"), &mut env);
        lock.inject_container(["/d"].into_iter(), &mut env);
        assert!(env.is_empty());
        lock.inject_node(Some("/a"), &mut env);
        assert_eq!(env[ENV], "all");
    }

    /// A page dropped from the cache and read again is a disk fault.
    #[test]
    fn a_page_read_back_from_disk_is_counted() {
        use std::{io::Write, os::fd::AsRawFd};
        let mut f = tempfile::tempfile_in(env!("CARGO_MANIFEST_DIR")).unwrap();
        let len = 4 << 20;
        f.write_all(&vec![1u8; len]).unwrap();
        f.sync_all().unwrap();
        let before = disk_faults(std::process::id()).unwrap();
        // SAFETY: a private read-only map of a file held open.
        unsafe {
            assert_eq!(
                libc::posix_fadvise(f.as_raw_fd(), 0, 0, libc::POSIX_FADV_DONTNEED),
                0
            );
            let p = libc::mmap(
                std::ptr::null_mut(),
                len,
                libc::PROT_READ,
                libc::MAP_PRIVATE,
                f.as_raw_fd(),
                0,
            );
            assert_ne!(p, libc::MAP_FAILED);
            assert_eq!(std::ptr::read_volatile(p as *const u8), 1);
            libc::munmap(p, len);
        }
        assert!(disk_faults(std::process::id()).unwrap() > before);
    }
}
