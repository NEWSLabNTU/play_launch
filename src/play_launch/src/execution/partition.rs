//! Keeping the real-time nodes' CPUs from every other program (premise N3 of
//! `docs/design/linux-guarantee-chain.md`).
//!
//! `play_launch_partition_helper` makes one CPU partition for the run and takes
//! it down when its stdin closes, so play_launch only has to keep that open. A
//! planned node is started THROUGH the helper, which moves itself in, gives up
//! its capability and becomes the node.

use super::{
    cpuset::{self, PartitionState},
    sched_plan::SchedPlan,
};
use play_launch::sched::{CpuSet, SchedApplyError};
use serde::Deserialize;
use std::{
    collections::BTreeSet,
    ffi::OsString,
    path::{Path, PathBuf},
    process::Stdio,
    sync::OnceLock,
    time::Duration,
};
use tokio::{
    io::{AsyncBufReadExt, AsyncWriteExt, BufReader},
    process::{Child, ChildStdin, Command},
};

pub const HELPER: &str = "play_launch_partition_helper";
/// What the helper needs, as `setcap` spells it.
pub const CAPS: &str = "cap_dac_override";
const ANSWER_TIMEOUT: Duration = Duration::from_secs(5);

/// `realtime.partition_cpus` in `--config`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PartitionCpus {
    /// When the helper has its capability, which only
    /// `play_launch setcap --partition-cpus` grants.
    #[default]
    Auto,
    Off,
}

struct Active {
    cpus: CpuSet,
    dir: PathBuf,
    entry: Entry,
    /// The partition lasts as long as the helper's stdin.
    _hold: (Child, ChildStdin),
}

static ACTIVE: OnceLock<Active> = OnceLock::new();

/// How a node gets into the partition.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Entry {
    pub(super) helper: PathBuf,
    pub(super) number: String,
}

/// What the dynamic loader removes from the environment of a program with a
/// capability, and so from the node the helper becomes.
fn is_removed(name: &str) -> bool {
    ["LD_", "MALLOC_", "GLIBC_"]
        .iter()
        .any(|p| name.starts_with(p))
        || [
            "GCONV_PATH",
            "GETCONF_DIR",
            "HOSTALIASES",
            "LOCALDOMAIN",
            "LOCPATH",
            "NIS_PATH",
            "NLSPATH",
            "RESOLV_HOST_CONF",
            "RES_OPTIONS",
            "TMPDIR",
            "TZDIR",
        ]
        .contains(&name)
}

impl Entry {
    /// The words in front of a node's own command. `env(1)` puts back what the
    /// loader removed, from `environment`, the node's. They are in the command
    /// line, which every user can read, until `env` starts the node.
    pub fn words(&self, environment: impl Iterator<Item = (OsString, OsString)>) -> Vec<OsString> {
        let mut kept: Vec<OsString> = environment
            .filter(|(name, _)| name.to_str().is_some_and(is_removed))
            .map(|(mut name, value)| {
                name.push("=");
                name.push(value);
                name
            })
            .collect();
        kept.sort();
        let mut words: Vec<OsString> = vec![
            self.helper.clone().into(),
            "join".into(),
            self.number.clone().into(),
        ];
        if !kept.is_empty() {
            words.push("/usr/bin/env".into());
            words.extend(kept);
        }
        words
    }
}

async fn create(path: &Path, cpus: &CpuSet) -> Result<(String, (Child, ChildStdin)), String> {
    let mut child = Command::new(path)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit())
        // Out of the terminal's group, and not killed with this program: it
        // still has the partition to take down.
        .process_group(0)
        .spawn()
        .map_err(|e| format!("cannot start {}: {e}", path.display()))?;
    let mut to = child.stdin.take().expect("piped");
    let mut from = BufReader::new(child.stdout.take().expect("piped"));
    let list: Vec<String> = cpus.iter().map(|c| c.to_string()).collect();
    let exchange = async {
        to.write_all(format!("create {}\n", list.join(",")).as_bytes())
            .await?;
        let mut answer = String::new();
        from.read_line(&mut answer).await?;
        Ok::<_, std::io::Error>(answer)
    };
    let answer = tokio::time::timeout(ANSWER_TIMEOUT, exchange)
        .await
        .map_err(|_| "the partition helper does not answer".to_string())?
        .map_err(|e| format!("the partition helper: {e}"))?;
    match answer.trim_end().split_once(' ') {
        Some(("ok", name)) => Ok((name.to_string(), (child, to))),
        Some(("error", why)) => Err(why.to_string()),
        _ => Err("the partition helper ended".into()),
    }
}

/// Where the helper is: `PLAY_LAUNCH_PARTITION_HELPER`, then beside this
/// program.
pub fn find_helper() -> Option<PathBuf> {
    let beside = std::env::current_exe()
        .ok()
        .and_then(|e| Some(e.parent()?.join(HELPER)));
    [
        std::env::var_os("PLAY_LAUNCH_PARTITION_HELPER").map(PathBuf::from),
        beside,
    ]
    .into_iter()
    .flatten()
    .find(|p| p.exists())
}

pub fn has_capability(helper: &Path) -> bool {
    crate::commands::cap_status::getcap_command()
        .arg(helper)
        .output()
        .is_ok_and(|o| String::from_utf8_lossy(&o.stdout).contains(CAPS))
}

/// The CPUs a partition for this plan owns, or why it cannot have one.
/// `own_process` has each composable that runs in a process of its own, with
/// the container that starts it.
fn cpus_for(plan: &SchedPlan, own_process: &[(&str, &str)]) -> Result<CpuSet, String> {
    let cpus = plan
        .real_time_cpus()
        .ok_or("a real-time node has no CPU list")?;
    // Such a process starts where its container is.
    let inside = |fqn: &str| {
        let theirs = plan.for_fqn(fqn).and_then(|t| t.cpus.as_ref());
        theirs.map(|c| c.iter().any(|c| cpus.contains(&c)))
    };
    for (composable, container) in own_process {
        let there = inside(container).unwrap_or(false);
        if inside(composable).is_some_and(|here| here != there) {
            return Err(format!(
                "{composable} and its container {container} are not planned on the same side"
            ));
        }
    }
    let tasks = plan
        .tasks()
        .filter_map(|(fqn, t)| Some((fqn, t.cpus.as_ref()?)));
    match straddles(&cpus, tasks) {
        Some((fqn, theirs)) => Err(format!(
            "{fqn} is planned on CPUs {theirs}, only some of which are real-time CPUs"
        )),
        None => Ok(CpuSet::new(cpus)),
    }
}

/// A node planned both inside and outside `cpus`. Outside the partition it
/// could not use its CPUs there, and inside it no others.
fn straddles<'a>(
    cpus: &BTreeSet<u32>,
    mut tasks: impl Iterator<Item = (&'a str, &'a CpuSet)>,
) -> Option<(&'a str, &'a CpuSet)> {
    tasks.find(|(_, theirs)| {
        let inside = theirs.iter().filter(|c| cpus.contains(c)).count();
        inside != 0 && inside != theirs.cpus().len()
    })
}

/// Make the run's partition. `Ok(None)`: not asked for.
pub async fn start(
    setting: PartitionCpus,
    plan: &SchedPlan,
    own_process: &[(&str, &str)],
    memory_limits: bool,
) -> Result<Option<&'static CpuSet>, String> {
    let Some(helper) =
        find_helper().filter(|p| setting == PartitionCpus::Auto && has_capability(p))
    else {
        return Ok(None);
    };
    if cpuset::reservation_readiness().is_ready() {
        // play_launch was started in a partition, and its nodes are born there.
        return Ok(None);
    }
    if memory_limits {
        // A process is in one cgroup, so a node in the partition would lose them.
        return Err("`cgroups.limits` is set, and a node cannot have both".into());
    }
    let cpus = cpus_for(plan, own_process)?;
    let own = play_launch::sched::read_affinity(0).map_err(|e| format!("own CPUs: {e}"))?;
    if own.iter().all(|c| cpus.cpus().contains(&c)) {
        // The kernel would let this program and its other nodes onto every CPU
        // outside, whatever `taskset` said.
        return Err(format!(
            "play_launch itself may only run on CPUs {own}, which would all be taken"
        ));
    }
    let (name, hold) = create(&helper, &cpus).await?;
    let number = name
        .rsplit_once('-')
        .map(|(_, n)| n.to_string())
        .ok_or_else(|| format!("the partition helper answered {name:?}"))?;
    let active = Active {
        cpus,
        dir: Path::new("/sys/fs/cgroup").join(name),
        entry: Entry { helper, number },
        _hold: hold,
    };
    Ok(Some(&ACTIVE.get_or_init(|| active).cpus))
}

/// The partition, when it is where a node with these CPUs belongs. `cpus_for`
/// made sure that one of them means all of them.
fn of(cpus: Option<&CpuSet>) -> Option<&'static Active> {
    let active = ACTIVE.get()?;
    cpus?
        .iter()
        .any(|c| active.cpus.cpus().contains(&c))
        .then_some(active)
}

/// How to start a node with these CPUs: `None` for one that belongs outside,
/// or when the partition is gone (the helper would not start it).
pub fn entry(cpus: Option<&CpuSet>) -> Option<Entry> {
    let active = of(cpus)?;
    lost().is_none().then(|| active.entry.clone())
}

/// Wait until a node just started is in the partition: until then its CPUs
/// cannot be set.
pub async fn wait_inside(pid: u32, cpus: Option<&CpuSet>) -> Result<(), SchedApplyError> {
    let Some(active) = of(cpus) else {
        return Ok(());
    };
    let until = std::time::Instant::now() + ANSWER_TIMEOUT;
    loop {
        let refused = |reason: &str| {
            Err(SchedApplyError::Refused {
                pid,
                reason: reason.to_string(),
            })
        };
        let Ok(at) = std::fs::read_to_string(format!("/proc/{pid}/cgroup")) else {
            return refused("it ended before it was in the CPU partition");
        };
        let inside = at
            .trim()
            .strip_prefix("0::/")
            .is_some_and(|p| Path::new("/sys/fs/cgroup").join(p) == active.dir);
        if inside {
            return Ok(());
        }
        if std::time::Instant::now() > until {
            return refused("it is not in the CPU partition");
        }
        tokio::time::sleep(Duration::from_millis(1)).await;
    }
}

/// Why the partition no longer keeps other programs off, if it does not: the
/// kernel gives one up when, for example, its CPUs go offline.
pub fn lost() -> Option<String> {
    let active = ACTIVE.get()?;
    match cpuset::partition_state(&active.dir) {
        PartitionState::Root => {
            let now = cpuset::effective_cpus(&active.dir).unwrap_or_default();
            let made = active.cpus.cpus();
            (now != made).then(|| format!("it has CPUs {now:?} instead of {made:?}"))
        }
        PartitionState::Invalid(why) => Some(format!("the kernel gave it up: {why}")),
        PartitionState::Member => Some("it was turned into an ordinary group".into()),
        PartitionState::NoCpusetController => Some("it was removed".into()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_node_half_on_the_real_time_cpus_prevents_a_partition() {
        let cpus = BTreeSet::from([4, 6]);
        let (inside, outside, half) = (CpuSet::single(4), CpuSet::new([0, 1]), CpuSet::new([0, 4]));
        let ok = [("/a", &inside), ("/b", &outside)];
        assert_eq!(straddles(&cpus, ok.into_iter()), None);
        let bad = [("/a", &inside), ("/c", &half)];
        assert_eq!(straddles(&cpus, bad.into_iter()), Some(("/c", &half)));
    }

    #[test]
    fn a_node_keeps_the_environment_the_loader_would_remove() {
        let entry = Entry {
            helper: "/h".into(),
            number: "0".into(),
        };
        let words = |env: &[(&str, &str)]| -> Vec<String> {
            let env = env.iter().map(|(k, v)| (k.into(), v.into()));
            let words = entry.words(env).into_iter();
            words.map(|w| w.into_string().unwrap()).collect()
        };
        assert_eq!(words(&[("HOME", "/x")]), ["/h", "join", "0"]);
        assert_eq!(
            words(&[
                ("LD_PRELOAD", "/a:/b"),
                ("HOME", "/x"),
                ("LD_LIBRARY_PATH", "/l")
            ]),
            [
                "/h",
                "join",
                "0",
                "/usr/bin/env",
                "LD_LIBRARY_PATH=/l",
                "LD_PRELOAD=/a:/b"
            ]
        );
    }

    #[tokio::test]
    async fn without_a_partition_a_node_starts_as_before() {
        let cpus = CpuSet::single(0);
        assert_eq!(entry(Some(&cpus)), None);
        assert_eq!(wait_inside(1, Some(&cpus)).await, Ok(()));
        assert_eq!(lost(), None);
    }
}
