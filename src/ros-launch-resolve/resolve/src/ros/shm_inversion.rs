//! Real-time nodes of different priorities on one CPU, over Fast DDS's
//! shared memory (play_launch #124).
//!
//! That transport's mutexes are shared between processes and have no
//! priority inheritance. A sender wakes the receiver while it holds one. A
//! more urgent receiver on the same CPU preempts it, asks for the mutex, and
//! waits for the less urgent sender: once per message, measured
//! (`docs/research/linux-rt-study.md`, section 6). A node of a priority
//! between the two extends the wait for as long as it runs.
//!
//! It reports; it never changes a transport.

use super::dds_env;
use ros_launch_manifest_check::{Diagnostic, Severity};
use ros_launch_manifest_model::{NodeInstance, SystemModel};
use ros_launch_manifest_sched::ResolvedTaskTable;
use std::collections::{BTreeMap, BTreeSet};

pub const RULE: &str = "shm-priority-inversion";

/// A real-time node confined to one CPU.
pub struct Placed<'a> {
    pub node: &'a str,
    pub cpu: u32,
    pub priority: i64,
}

/// The fixed-priority nodes of a plan that are confined to one CPU.
fn placed(plan: &ResolvedTaskTable) -> impl Iterator<Item = Placed<'_>> {
    plan.tasks
        .iter()
        .filter(|t| matches!(t.sched_class.as_deref(), Some("SCHED_FIFO" | "SCHED_RR")))
        .filter_map(|t| Some((t, super::sched_rta::cpu_of(t)?, t.priority.level()?)))
        .flat_map(|(t, cpu, priority)| {
            t.members.iter().map(move |node| Placed {
                node,
                cpu,
                priority,
            })
        })
}

/// `check`'s findings, against the environment `check` runs in.
pub fn check(
    model: &SystemModel,
    plan: &ResolvedTaskTable,
    process_per_composable: bool,
) -> Vec<Diagnostic> {
    let found = find(model, placed(plan), process_per_composable, |k| {
        std::env::var(k).ok()
    });
    found
        .iter()
        .map(|i| Diagnostic {
            rule_id: RULE.into(),
            severity: Severity::Warning,
            message: i.message(),
            path: format!("nodes.{}", i.nodes[0].0),
            span: None,
        })
        .collect()
}

/// Processes of different priorities on one CPU that use shared memory.
#[derive(Debug, PartialEq, Eq)]
pub struct Inversion {
    pub cpu: u32,
    /// The most urgent first.
    pub nodes: Vec<(String, i64)>,
    /// Some of them name a Fast DDS profile file, which was not read.
    pub profile_file: bool,
}

/// Whether a process with this environment may use Fast DDS's shared memory.
/// An RMW that is not Fast DDS does not; nor does Fast DDS told to use only
/// network transports. A profile file can do that too, and is not read.
fn may_share_memory(env: &impl Fn(&str) -> Option<String>) -> bool {
    let set = |var| env(var).filter(|v| !v.is_empty());
    let rmw = set("RMW_IMPLEMENTATION");
    let rmw = rmw.as_deref().or(dds_env::default_of("RMW_IMPLEMENTATION"));
    if !rmw.is_some_and(|r| r.contains("fastrtps") || r.contains("fastdds")) {
        return false;
    }
    let transports = set("FASTDDS_BUILTIN_TRANSPORTS").unwrap_or_default();
    // `LARGE_DATA?max_msg_size=...` carries options.
    let transports = transports.split('?').next().unwrap_or_default();
    !matches!(transports, "UDPv4" | "UDPv6" | "NONE")
}

/// `inherited` reads the environment the launch starts from.
/// `process_per_composable`: each composable is a process of its own
/// (`--container-mode isolated`).
pub fn find<'a>(
    model: &SystemModel,
    placed: impl IntoIterator<Item = Placed<'a>>,
    process_per_composable: bool,
    inherited: impl Fn(&str) -> Option<String>,
) -> Vec<Inversion> {
    let nodes = &model.structure.nodes;
    // Per CPU and domain, each process with its most urgent priority.
    let mut groups: BTreeMap<(u32, String), BTreeMap<&str, i64>> = BTreeMap::new();
    let mut with_file = BTreeSet::new();
    for p in placed {
        // A composable has its container's environment.
        let container = nodes
            .get_key_value(p.node)
            .and_then(|(_, n)| nodes.get_key_value(n.container.as_deref()?));
        let owner = container.map(|(_, c)| c).or_else(|| nodes.get(p.node));
        let env = |var: &str| match owner.and_then(|n| declared(n, var)) {
            Some(own) => own,
            None => inherited(var),
        };
        if !may_share_memory(&env) {
            continue;
        }
        let process = match container {
            Some((name, _)) if !process_per_composable => name.as_str(),
            _ => p.node,
        };
        if PROFILE_FILES
            .iter()
            .any(|v| env(v).is_some_and(|f| !f.is_empty()))
        {
            with_file.insert(process.to_string());
        }
        let domain = env("ROS_DOMAIN_ID")
            .filter(|d| !d.is_empty())
            .unwrap_or_else(|| "0".into());
        let of_cpu = groups.entry((p.cpu, domain)).or_default();
        let most = of_cpu.entry(process).or_insert(p.priority);
        *most = p.priority.max(*most);
    }
    groups
        .into_iter()
        .filter(|(_, g)| g.values().collect::<BTreeSet<_>>().len() > 1)
        .map(|((cpu, _), g)| {
            let mut nodes: Vec<(String, i64)> =
                g.into_iter().map(|(n, p)| (n.to_string(), p)).collect();
            nodes.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
            Inversion {
                cpu,
                profile_file: nodes.iter().any(|n| with_file.contains(&n.0)),
                nodes,
            }
        })
        .collect()
}

const PROFILE_FILES: [&str; 2] = [
    "FASTRTPS_DEFAULT_PROFILES_FILE",
    "FASTDDS_DEFAULT_PROFILES_FILE",
];

/// What the launch file makes of `var` for this process: `Some(None)` where
/// it unsets it, `None` where it says nothing.
fn declared(node: &NodeInstance, var: &str) -> Option<Option<String>> {
    if let Some(e) = node.env.iter().rfind(|e| e.name == var) {
        return Some(Some(e.value.clone()));
    }
    node.env_unset.iter().any(|v| v == var).then_some(None)
}

impl Inversion {
    pub fn message(&self) -> String {
        let named: Vec<String> = self
            .nodes
            .iter()
            .take(6)
            .map(|(n, p)| format!("{n} ({p})"))
            .collect();
        let more = match self.nodes.len().saturating_sub(6) {
            0 => String::new(),
            n => format!(" and {n} more"),
        };
        let file = if self.profile_file {
            " A Fast DDS profile file is set and was not read; if it turns shared memory off, \
             this does not apply."
        } else {
            ""
        };
        format!(
            "real-time nodes of different priorities share CPU {} and may exchange messages \
             through Fast DDS's shared memory: {}{more}. A more urgent receiver can then wait \
             for a less urgent sender, for as long as any node between them runs. Set \
             FASTDDS_BUILTIN_TRANSPORTS=UDPv4 for all of them (what it costs is not measured), \
             give each priority its own CPU, or use Cyclone DDS.{file}",
            self.cpu,
            named.join(", "),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model(nodes: &str) -> SystemModel {
        let mut m = SystemModel::default();
        m.structure.nodes = serde_yaml_ng::from_str(nodes).unwrap();
        m
    }

    fn at(node: &str, cpu: u32, priority: i64) -> Placed<'_> {
        Placed {
            node,
            cpu,
            priority,
        }
    }

    const TWO: &str = "/a: { scope: s }\n/b: { scope: s }\n";

    #[test]
    fn two_priorities_on_one_cpu_are_named_the_most_urgent_first() {
        let m = model(TWO);
        let got = find(&m, [at("/a", 4, 20), at("/b", 4, 22)], false, |_| None);
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].nodes, [("/b".into(), 22), ("/a".into(), 20)]);
        let text = got[0].message();
        assert!(text.contains("CPU 4") && text.contains("UDPv4"), "{text}");
        // One priority, or a CPU each: nobody waits for a less urgent one.
        assert!(find(&m, [at("/a", 4, 20), at("/b", 4, 20)], false, |_| None).is_empty());
        assert!(find(&m, [at("/a", 4, 20), at("/b", 6, 22)], false, |_| None).is_empty());
    }

    #[test]
    fn only_fast_dds_with_shared_memory_counts() {
        let m = model(TWO);
        let with = |var: &'static str, value: &'static str| {
            let two = [at("/a", 4, 20), at("/b", 4, 22)];
            find(&m, two, false, |v| (v == var).then(|| value.into())).len()
        };
        assert_eq!(with("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"), 0);
        assert_eq!(with("RMW_IMPLEMENTATION", "rmw_zenoh_cpp"), 0);
        assert_eq!(with("RMW_IMPLEMENTATION", "rmw_fastrtps_dynamic_cpp"), 1);
        assert_eq!(with("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"), 0);
        assert_eq!(with("FASTDDS_BUILTIN_TRANSPORTS", "UDPv6"), 0);
        assert_eq!(with("FASTDDS_BUILTIN_TRANSPORTS", "SHM"), 1);
        assert_eq!(
            with("FASTDDS_BUILTIN_TRANSPORTS", "LARGE_DATA?sockets_size=1MB"),
            1
        );
    }

    #[test]
    fn a_nodes_own_environment_wins_over_the_inherited_one() {
        let m = model(
            "/a: { scope: s, env: [{ name: FASTDDS_BUILTIN_TRANSPORTS, value: UDPv4 }] }\n\
             /b: { scope: s }\n/c: { scope: s, env_unset: [RMW_IMPLEMENTATION] }\n",
        );
        let cyclone = |v: &str| (v == "RMW_IMPLEMENTATION").then(|| "rmw_cyclonedds_cpp".into());
        let all = || [at("/a", 4, 20), at("/b", 4, 21), at("/c", 4, 22)];
        // /a is off shared memory; /b and /c are left.
        let got = find(&m, all(), false, |_| None);
        assert_eq!(got[0].nodes, [("/c".into(), 22), ("/b".into(), 21)]);
        // Under Cyclone only /c, which unsets it, runs Fast DDS.
        assert!(find(&m, all(), false, cyclone).is_empty());
    }

    #[test]
    fn composables_of_one_process_share_no_mutex_between_processes() {
        let m = model(
            "/box: { scope: s }\n/x: { scope: s, container: /box }\n\
             /y: { scope: s, container: /box }\n",
        );
        let two = || [at("/x", 4, 20), at("/y", 4, 22)];
        assert!(find(&m, two(), false, |_| None).is_empty());
        assert_eq!(find(&m, two(), true, |_| None).len(), 1);
    }

    #[test]
    fn another_domain_shares_nothing_and_a_profile_file_is_named() {
        let m = model(
            "/a: { scope: s, env: [{ name: ROS_DOMAIN_ID, value: '7' }] }\n/b: { scope: s }\n",
        );
        let two = || [at("/a", 4, 20), at("/b", 4, 22)];
        assert!(find(&m, two(), false, |_| None).is_empty());
        let file = |v: &str| (v == "FASTRTPS_DEFAULT_PROFILES_FILE").then(|| "/p.xml".into());
        let got = find(&model(TWO), two(), false, file);
        assert!(got[0].message().contains("was not read"));
    }
}
