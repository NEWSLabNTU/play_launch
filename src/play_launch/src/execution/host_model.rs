//! What this host is, as far as real-time scheduling depends on it
//! (`docs/design/host-model-and-rta.md`, D1).
//!
//! Reads `/proc` and `/sys` only: no privilege, no writes. Every fact carries
//! where it was read, or why it could not be. Absent is never zero.

use super::{cpuset::parse_cpu_list, memory_lock};
use serde::Serialize;
use std::{
    collections::{BTreeMap, BTreeSet},
    path::Path,
};

pub const FILE_NAME: &str = "host_model.json";

/// Slower than this to wake from idle and the wake-up itself is a visible part
/// of a millisecond deadline.
const DEEP_IDLE_US: u64 = 100;

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Fact {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub value: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unreadable: Option<String>,
    pub from: String,
}

/// An interrupt line and the CPUs it can run on.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Interrupt {
    pub irq: u32,
    pub name: String,
    pub cpus: Vec<u32>,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct HostModel {
    pub facts: BTreeMap<&'static str, Fact>,
    /// Per-CPU facts, as value to CPUs.
    pub governor: BTreeMap<String, Vec<u32>>,
    /// Longest time to leave an enabled idle state, in microseconds, to CPUs.
    pub idle_exit_us: BTreeMap<u64, Vec<u32>>,
    /// CPUs that share a core, where more than one does.
    pub core_siblings: Vec<Vec<u32>>,
    /// The CPUs of each core type, where the host has more than one: a thread
    /// that may run on both has no single speed (#113).
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub core_types: BTreeMap<String, Vec<u32>>,
    /// Interrupts that have fired since boot.
    pub interrupts: Vec<Interrupt>,
}

/// One way the host is weaker than a real-time bound needs.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Weakness {
    pub premise: &'static str,
    pub text: String,
}

/// Read this host.
pub fn probe() -> HostModel {
    let mut m = read(Path::new("/"));
    // The CPUs a SCHED_DEADLINE thread started here may use: its partition's
    // (#0129). The analysis of reservations needs their number.
    m.facts.insert(
        "reservation_partition_cpus",
        match super::cpuset::reservation_readiness() {
            super::cpuset::ReservationReadiness::Ready { cgroup, cpus } => Fact {
                value: Some(
                    cpus.iter()
                        .map(ToString::to_string)
                        .collect::<Vec<_>>()
                        .join(","),
                ),
                unreadable: None,
                from: format!("{}/cpuset.cpus.effective", cgroup.display()),
            },
            super::cpuset::ReservationReadiness::NotReady { reason } => Fact {
                value: None,
                unreadable: Some(reason),
                from: "cpuset.cpus.partition of this process's cgroups".into(),
            },
        },
    );
    m
}

/// Read the host rooted at `root` (`/` but in tests).
pub(crate) fn read(root: &Path) -> HostModel {
    let mut m = HostModel::default();
    let get = |p: &str| std::fs::read_to_string(root.join(p));
    let mut file = |name: &'static str, path: &str| {
        let r = get(path);
        m.facts.insert(
            name,
            Fact {
                value: r.as_ref().ok().map(|s| s.trim().to_string()),
                unreadable: r.err().map(|e| e.kind().to_string()),
                from: format!("/{path}"),
            },
        );
    };
    file("kernel_release", "proc/sys/kernel/osrelease");
    file("kernel_version", "proc/sys/kernel/version");
    file("preempt_rt", "sys/kernel/realtime");
    file("rt_runtime_us", "proc/sys/kernel/sched_rt_runtime_us");
    file("rt_period_us", "proc/sys/kernel/sched_rt_period_us");
    file("rr_timeslice_ms", "proc/sys/kernel/sched_rr_timeslice_ms");
    file("boot_arguments", "proc/cmdline");
    file("cpus_online", "sys/devices/system/cpu/online");
    file("cpus_isolated", "sys/devices/system/cpu/isolated");
    file("cpus_nohz_full", "sys/devices/system/cpu/nohz_full");
    file("huge_pages", "sys/kernel/mm/transparent_hugepage/enabled");
    file("cgroup_controllers", "sys/fs/cgroup/cgroup.controllers");
    file("swap", "proc/swaps");
    m.facts.insert(
        "locked_memory_limit",
        Fact {
            value: Some(match memory_lock::hard_limit() {
                None => "unlimited".into(),
                Some(b) => b.to_string(),
            }),
            unreadable: None,
            from: "getrlimit(RLIMIT_MEMLOCK)".into(),
        },
    );

    let cpus = m
        .value("cpus_online")
        .and_then(parse_cpu_list)
        .unwrap_or_default();
    let mut siblings = BTreeSet::new();
    for &c in &cpus {
        let cpu = format!("sys/devices/system/cpu/cpu{c}");
        if let Ok(g) = get(&format!("{cpu}/cpufreq/scaling_governor")) {
            m.governor.entry(g.trim().into()).or_default().push(c);
        }
        if let Some(list) = get(&format!("{cpu}/topology/thread_siblings_list"))
            .ok()
            .and_then(|s| parse_cpu_list(&s))
            && list.len() > 1
        {
            siblings.insert(list);
        }
        let deepest = (0..16)
            .map_while(|i| {
                let state = format!("{cpu}/cpuidle/state{i}");
                let us: u64 = get(&format!("{state}/latency")).ok()?.trim().parse().ok()?;
                let off = get(&format!("{state}/disable")).is_ok_and(|d| d.trim() != "0");
                Some(if off { 0 } else { us })
            })
            .max();
        if let Some(us) = deepest {
            m.idle_exit_us.entry(us).or_default().push(c);
        }
    }
    m.core_siblings = siblings.into_iter().collect();
    m.core_types = core_types(&cpus, get);
    m.interrupts = get("proc/interrupts")
        .map(|t| fired_interrupts(&t))
        .unwrap_or_default()
        .into_iter()
        .filter_map(|(irq, name)| {
            // The CPUs the hardware uses, else those it is allowed.
            let list = ["effective_affinity_list", "smp_affinity_list"]
                .iter()
                .find_map(|f| {
                    let s = get(&format!("proc/irq/{irq}/{f}")).ok()?;
                    parse_cpu_list(&s).filter(|l| !l.is_empty())
                })?;
            Some(Interrupt {
                irq,
                name,
                cpus: list,
            })
        })
        .collect();
    m
}

/// The CPUs of each core type; empty where they are all alike or nothing says.
/// Intel names its two types; elsewhere (Arm) each CPU states its capacity,
/// 1024 for the fastest.
fn core_types(
    cpus: &[u32],
    get: impl Fn(&str) -> std::io::Result<String>,
) -> BTreeMap<String, Vec<u32>> {
    let mut out: BTreeMap<String, Vec<u32>> = BTreeMap::new();
    for (name, dir) in [("performance", "cpu_core"), ("efficiency", "cpu_atom")] {
        let of_type = get(&format!("sys/devices/{dir}/cpus"))
            .ok()
            .and_then(|s| parse_cpu_list(&s))
            .filter(|l| !l.is_empty());
        if let Some(list) = of_type {
            out.insert(name.into(), list);
        }
    }
    if out.is_empty() {
        for &c in cpus {
            if let Ok(v) = get(&format!("sys/devices/system/cpu/cpu{c}/cpu_capacity")) {
                out.entry(format!("capacity {}", v.trim()))
                    .or_default()
                    .push(c);
            }
        }
    }
    if out.len() < 2 {
        out.clear();
    }
    out
}

/// (number, name) of the numbered lines in `/proc/interrupts` with a count.
fn fired_interrupts(text: &str) -> Vec<(u32, String)> {
    let mut lines = text.lines();
    let columns = lines.next().map_or(0, |h| h.split_whitespace().count());
    lines
        .filter_map(|l| {
            let (irq, rest) = l.split_once(':')?;
            let irq = irq.trim().parse().ok()?;
            let words: Vec<&str> = rest.split_whitespace().collect();
            let fired = words
                .iter()
                .take(columns)
                .any(|w| w.parse::<u64>().is_ok_and(|n| n > 0));
            fired.then(|| (irq, words.last().unwrap_or(&"").to_string()))
        })
        .collect()
}

impl HostModel {
    fn value(&self, name: &str) -> Option<&str> {
        self.facts.get(name)?.value.as_deref()
    }

    pub fn preempt_rt(&self) -> bool {
        self.value("preempt_rt") == Some("1")
            || self
                .value("kernel_version")
                .is_some_and(|v| v.contains("PREEMPT_RT"))
    }

    fn swap_on(&self) -> bool {
        self.value("swap").is_some_and(|s| s.lines().count() > 1)
    }

    /// What real-time work on `cpus` cannot rely on here. `cpus` is `None`
    /// when the work is not confined to any.
    pub fn weaknesses(&self, cpus: Option<&BTreeSet<u32>>, locked: bool) -> Vec<Weakness> {
        let uses = |c: &u32| cpus.is_none_or(|s| s.contains(c));
        let mut out = Vec::new();
        let mut add = |premise, text| out.push(Weakness { premise, text });

        if !self.preempt_rt() {
            add(
                "kernel",
                format!(
                    "the kernel ({}) is not PREEMPT_RT, so nothing bounds how long it can \
                     delay a real-time thread",
                    self.value("kernel_release").unwrap_or("unknown release")
                ),
            );
        }
        let scaled: Vec<String> = self
            .governor
            .iter()
            .filter(|(g, c)| *g != "performance" && c.iter().any(uses))
            .map(|(g, c)| format!("{g} on CPU {}", list(c.iter().filter(|c| uses(c)))))
            .collect();
        if !scaled.is_empty() {
            add(
                "frequency",
                format!(
                    "the CPU frequency changes with load ({}), so an execution time measured \
                     at one frequency does not hold at another",
                    scaled.join("; ")
                ),
            );
        }
        if let Some((us, _)) = self
            .idle_exit_us
            .iter()
            .rev()
            .find(|(_, c)| c.iter().any(uses))
            && *us > DEEP_IDLE_US
        {
            add(
                "idle",
                format!("a CPU can take {us} us to leave its deepest idle state"),
            );
        }
        // Two real-time CPUs of one core slow each other as other work does, so
        // a core used only by real-time work is named too.
        let shared: Vec<String> = self
            .core_siblings
            .iter()
            .filter(|s| s.iter().any(uses))
            .map(|s| format!("CPU {}", list(s.iter())))
            .collect();
        if !shared.is_empty() {
            add(
                "core sharing",
                format!(
                    "another thread can run on the same core as a real-time one and slow it, \
                     which no execution time accounts for ({}); take one CPU of each offline",
                    shared.join("; ")
                ),
            );
        }
        // Nodes confined to CPUs of different types can each keep to one, so
        // only work that may run anywhere is named here. `check` judges each
        // node.
        if cpus.is_none() && !self.core_types.is_empty() {
            add(
                "core types",
                format!(
                    "the CPUs are not all alike ({}), so work that may run on any of them has no \
                     single execution time",
                    self.core_types
                        .iter()
                        .map(|(t, c)| format!("{t}: CPU {}", list(c.iter())))
                        .collect::<Vec<_>>()
                        .join("; ")
                ),
            );
        }
        if let Some(cpus) = cpus {
            let hits: Vec<&Interrupt> = self
                .interrupts
                .iter()
                .filter(|i| i.cpus.iter().any(|c| cpus.contains(c)))
                .collect();
            if !hits.is_empty() {
                let names: Vec<&str> = hits.iter().take(4).map(|i| i.name.as_str()).collect();
                add(
                    "interrupts",
                    format!(
                        "{} device interrupt{} can run on the real-time CPUs ({}{})",
                        hits.len(),
                        if hits.len() == 1 { "" } else { "s" },
                        names.join(", "),
                        if hits.len() > 4 { ", ..." } else { "" }
                    ),
                );
            }
        }
        if !locked {
            add(
                "memory",
                format!(
                    "real-time nodes' memory is not locked{}, so a thread can wait for the disk",
                    if self.swap_on() {
                        " and swap is on"
                    } else {
                        ""
                    }
                ),
            );
        }
        if self
            .value("huge_pages")
            .is_some_and(|v| v.contains("[always]"))
        {
            add(
                "huge pages",
                "transparent huge pages are on for every process, and building one can stall \
                 an allocation"
                    .into(),
            );
        }
        out
    }
}

/// `0-3,7`.
fn list<'a>(cpus: impl Iterator<Item = &'a u32>) -> String {
    let mut runs: Vec<(u32, u32)> = Vec::new();
    for &c in cpus {
        match runs.last_mut() {
            Some((_, hi)) if *hi + 1 == c => *hi = c,
            _ => runs.push((c, c)),
        }
    }
    runs.iter()
        .map(|(a, b)| {
            if a == b {
                a.to_string()
            } else {
                format!("{a}-{b}")
            }
        })
        .collect::<Vec<_>>()
        .join(",")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn host(files: &[(&str, &str)]) -> HostModel {
        let dir = tempfile::tempdir().unwrap();
        for (path, text) in files {
            let p = dir.path().join(path);
            std::fs::create_dir_all(p.parent().unwrap()).unwrap();
            std::fs::write(p, text).unwrap();
        }
        read(dir.path())
    }

    const CPU: &str = "sys/devices/system/cpu";

    fn names(w: &[Weakness]) -> Vec<&str> {
        w.iter().map(|w| w.premise).collect()
    }

    #[test]
    fn a_tuned_host_has_no_weakness_and_a_stock_one_names_each() {
        let tuned = host(&[
            ("sys/kernel/realtime", "1\n"),
            (&format!("{CPU}/online"), "0-1\n"),
            (
                &format!("{CPU}/cpu1/cpufreq/scaling_governor"),
                "performance\n",
            ),
            (&format!("{CPU}/cpu1/cpuidle/state0/latency"), "2\n"),
            ("proc/swaps", "Filename Type\n"),
        ]);
        assert_eq!(tuned.weaknesses(Some(&[1].into()), true), []);
        // Read, and absent: not the same as zero.
        assert!(tuned.facts["rt_runtime_us"].unreadable.is_some());

        let stock = host(&[
            ("proc/sys/kernel/version", "#1 SMP PREEMPT_DYNAMIC\n"),
            (&format!("{CPU}/online"), "0-3\n"),
            (
                &format!("{CPU}/cpu1/cpufreq/scaling_governor"),
                "ondemand\n",
            ),
            (
                &format!("{CPU}/cpu1/topology/thread_siblings_list"),
                "1,3\n",
            ),
            (&format!("{CPU}/cpu1/cpuidle/state0/latency"), "2\n"),
            (&format!("{CPU}/cpu1/cpuidle/state1/latency"), "350\n"),
            ("proc/swaps", "Filename Type\n/swap.img file\n"),
            (
                "sys/kernel/mm/transparent_hugepage/enabled",
                "[always] madvise never\n",
            ),
            (
                "proc/interrupts",
                "      CPU0 CPU1 CPU2 CPU3\n 9: 0 0 0 0 IO-APIC acpi\n 40: 0 7 0 0 PCI nvme0q1\n\
                 41: 0 7 0 0 PCI eth0\nNMI: 1 1 1 1 Non-maskable\n",
            ),
            ("proc/irq/9/smp_affinity_list", "0-3\n"),
            ("proc/irq/40/effective_affinity_list", "1\n"),
            ("proc/irq/41/effective_affinity_list", "\n"),
            ("proc/irq/41/smp_affinity_list", "2\n"),
        ]);
        let on_1 = stock.weaknesses(Some(&[1].into()), false);
        assert_eq!(
            names(&on_1),
            [
                "kernel",
                "frequency",
                "idle",
                "core sharing",
                "interrupts",
                "memory",
                "huge pages"
            ]
        );
        let text = |p: &str| &on_1.iter().find(|w| w.premise == p).unwrap().text;
        assert!(text("interrupts").contains("1 device interrupt can run"));
        assert!(text("interrupts").contains("nvme0q1"));
        assert!(text("memory").contains("swap is on"));
        assert!(text("frequency").contains("ondemand on CPU 1"));
        // CPU 0 has none of CPU 1's problems.
        assert_eq!(
            names(&stock.weaknesses(Some(&[0].into()), true)),
            ["kernel", "huge pages"]
        );
        // A core used only by real-time work is shared all the same.
        assert!(names(&stock.weaknesses(Some(&[1, 3].into()), true)).contains(&"core sharing"));
    }

    #[test]
    fn core_types_are_read_and_named_for_work_that_may_run_anywhere() {
        let rt = ("sys/kernel/realtime", "1\n");
        let intel = host(&[
            rt,
            (&format!("{CPU}/online"), "0,2,4-5\n"),
            // An offline sibling: the kernel lists the online CPU alone.
            (&format!("{CPU}/cpu0/topology/thread_siblings_list"), "0\n"),
            ("sys/devices/cpu_core/cpus", "0,2\n"),
            ("sys/devices/cpu_atom/cpus", "4-5\n"),
        ]);
        assert_eq!(intel.core_types["performance"], [0, 2]);
        assert_eq!(intel.core_types["efficiency"], [4, 5]);
        let anywhere = intel.weaknesses(None, true);
        assert_eq!(names(&anywhere), ["core types"]);
        assert!(anywhere[0].text.contains("efficiency: CPU 4-5"));
        assert_eq!(intel.weaknesses(Some(&[0, 4].into()), true), []);

        let arm = host(&[
            rt,
            (&format!("{CPU}/online"), "0-1\n"),
            (&format!("{CPU}/cpu0/cpu_capacity"), "446\n"),
            (&format!("{CPU}/cpu1/cpu_capacity"), "1024\n"),
        ]);
        assert_eq!(arm.core_types["capacity 446"], [0]);
        // All alike: not a type worth naming.
        let alike = host(&[
            rt,
            (&format!("{CPU}/online"), "0-1\n"),
            (&format!("{CPU}/cpu0/cpu_capacity"), "1024\n"),
            (&format!("{CPU}/cpu1/cpu_capacity"), "1024\n"),
        ]);
        assert!(alike.core_types.is_empty());
    }

    #[test]
    fn cpu_lists_are_written_as_ranges() {
        assert_eq!(list([0, 1, 2, 5, 7, 8].iter()), "0-2,5,7-8");
    }
}
