//! The CPU partition a plan asks for, judged before the run (#235, ledger
//! row H2).
//!
//! On `launch` and `up`, play_launch keeps other programs off the real-time
//! nodes' CPUs by making a CPU partition of them for the run
//! (`play_launch setcap --partition-cpus`). Whether it can is decided by the
//! plan, and partly by the host: every real-time node needs a CPU list, no
//! node may be planned on CPUs some of which are real-time ones and some not,
//! and on the host the real-time CPUs must be online and leave at least one
//! CPU for everything else. The run refuses such a partition; this says so
//! before it.
//!
//! A `SCHED_DEADLINE` node runs in a partition provisioned for it
//! (`scripts/provision_rt_cpuset.sh`), not this one, and is not judged here.

use super::{host_terms::Host, independence::node_cpus, sched_loader::DerivedSchedPlan};
use ros_launch_manifest_check::{Diagnostic, Severity};
use std::collections::BTreeSet;

/// A node planned both inside and outside `cpus`. Outside the partition it
/// could not use its CPUs there, and inside it no others.
pub fn straddles<'a, C>(
    cpus: &BTreeSet<u32>,
    tasks: impl IntoIterator<Item = (&'a str, C)>,
) -> Option<(&'a str, C)>
where
    C: AsRef<[u32]>,
{
    tasks.into_iter().find(|(_, theirs)| {
        let theirs = theirs.as_ref();
        let inside = theirs.iter().filter(|c| cpus.contains(c)).count();
        inside != 0 && inside != theirs.len()
    })
}

pub fn check(derived: &DerivedSchedPlan, host: &Host) -> Vec<Diagnostic> {
    if !matches!(derived.target.as_str(), "posix" | "native") {
        return Vec::new();
    }
    let placed = node_cpus(&derived.plan);
    let mut real_time: Vec<(&str, Option<&BTreeSet<u32>>)> = Vec::new();
    for task in &derived.plan.tasks {
        if matches!(task.sched_class.as_deref(), Some("SCHED_FIFO" | "SCHED_RR")) {
            for node in &task.members {
                real_time.push((node, placed.get(node).and_then(Option::as_ref)));
            }
        }
    }
    if real_time.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::new();
    let mut say = |rule: &str, severity, path: String, message: String| {
        out.push(Diagnostic {
            rule_id: rule.into(),
            severity,
            message,
            path,
            span: None,
        });
    };

    let unplaced: Vec<&str> = real_time
        .iter()
        .filter(|(_, c)| c.is_none())
        .map(|(n, _)| *n)
        .collect();
    if let Some(first) = unplaced.first() {
        say(
            "partition-unplaced",
            Severity::Info,
            format!("nodes.{first}"),
            format!(
                "no CPU partition can be made for this plan: {} real-time and may run on any \
                 CPU, so other programs share the CPUs {} threads run on. Give every real-time \
                 node a CPU list (`cpus:` in `overrides:`)",
                match unplaced.as_slice() {
                    [one] => format!("{one} is"),
                    many => format!("{} are", many.join(", ")),
                },
                if unplaced.len() == 1 { "its" } else { "their" }
            ),
        );
        return out;
    }
    let cpus: BTreeSet<u32> = real_time
        .iter()
        .flat_map(|(_, c)| c.iter().flat_map(|s| s.iter().copied()))
        .collect();
    let lists: Vec<(&str, Vec<u32>)> = placed
        .iter()
        .filter_map(|(n, c)| Some((n.as_str(), c.as_ref()?.iter().copied().collect())))
        .collect();
    if let Some((node, theirs)) = straddles(&cpus, lists) {
        say(
            "partition-straddles",
            Severity::Warning,
            format!("nodes.{node}"),
            format!(
                "no CPU partition can be made for this plan: {node} is planned on CPUs {}, only \
                 some of which are real-time CPUs ({}). Plan it on real-time CPUs only or on \
                 none",
                join(&theirs),
                join(&cpus.iter().copied().collect::<Vec<_>>())
            ),
        );
    }
    if let Some(online) = host.cpus() {
        let offline: Vec<u32> = cpus
            .iter()
            .copied()
            .filter(|c| !online.contains(c))
            .collect();
        if !offline.is_empty() {
            say(
                "partition-cpu-offline",
                Severity::Warning,
                "overrides".into(),
                format!(
                    "the plan's real-time CPU{} {} {} not online on this host (online: {}), so \
                     no partition of them can be made",
                    if offline.len() == 1 { "" } else { "s" },
                    join(&offline),
                    if offline.len() == 1 { "is" } else { "are" },
                    join(&online)
                ),
            );
        } else if online.iter().all(|c| cpus.contains(c)) {
            say(
                "partition-no-room",
                Severity::Warning,
                "overrides".into(),
                format!(
                    "the plan's real-time CPUs ({}) are every CPU online on this host, so a \
                     partition of them would leave none for play_launch and every other \
                     program. Leave at least one CPU out",
                    join(&online)
                ),
            );
        }
    }
    out
}

fn join(cpus: &[u32]) -> String {
    cpus.iter()
        .map(u32::to_string)
        .collect::<Vec<_>>()
        .join(",")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ros::host_terms::tests::host;
    use ros_launch_manifest_sched::{
        PosixAffinity, PosixPlacement, PosixSched, ResolvedTask, ResolvedTaskTable,
    };

    fn task(name: &str, class: &str, cpus: Option<&[u32]>) -> ResolvedTask {
        ResolvedTask {
            name: name.into(),
            sched_class: Some(class.into()),
            members: vec![format!("/{name}")],
            posix: cpus.map(|c| PosixPlacement {
                sched: PosixSched::Fifo { priority: 10 },
                affinity: PosixAffinity::Cpus { cpus: c.to_vec() },
                uclamp: None,
            }),
            ..Default::default()
        }
    }

    fn rules(tasks: Vec<ResolvedTask>, host: &Host) -> Vec<String> {
        let plan = DerivedSchedPlan {
            plan: ResolvedTaskTable { tasks },
            target: "posix".into(),
            mapper: "manual".into(),
            warnings: vec![],
            notes: vec![],
            provenance: Default::default(),
            chain_member_nodes: Default::default(),
            suppressed_contradictions: 0,
        };
        check(&plan, host).into_iter().map(|d| d.rule_id).collect()
    }

    fn online(list: &str) -> Host {
        host(&[&format!(
            "{{\"host\":{{\"facts\":{{\"cpus_online\":{{\"value\":\"{list}\"}}}}}}}}"
        )])
        .unwrap()
    }

    #[test]
    fn a_partition_the_run_would_refuse_is_named_before_it() {
        let none = online("0-3");
        // Negative control: real-time on 2-3, the rest on 0-1.
        assert!(
            rules(
                vec![
                    task("a", "SCHED_FIFO", Some(&[2])),
                    task("b", "SCHED_RR", Some(&[3])),
                    task("c", "SCHED_OTHER", Some(&[0, 1])),
                ],
                &none
            )
            .is_empty()
        );
        assert_eq!(
            rules(
                vec![
                    task("a", "SCHED_FIFO", Some(&[2])),
                    task("b", "SCHED_FIFO", None)
                ],
                &none
            ),
            ["partition-unplaced"]
        );
        assert_eq!(
            rules(
                vec![
                    task("a", "SCHED_FIFO", Some(&[2])),
                    task("c", "SCHED_OTHER", Some(&[1, 2])),
                ],
                &none
            ),
            ["partition-straddles"]
        );
        assert_eq!(
            rules(vec![task("a", "SCHED_FIFO", Some(&[5]))], &none),
            ["partition-cpu-offline"]
        );
        assert_eq!(
            rules(vec![task("a", "SCHED_FIFO", Some(&[0, 1, 2, 3]))], &none),
            ["partition-no-room"]
        );
        // No host model: only the plan is judged.
        let unread = Host::default();
        assert!(rules(vec![task("a", "SCHED_FIFO", Some(&[5]))], &unread).is_empty());
        // No real-time node: nothing asks for a partition.
        assert!(rules(vec![task("c", "SCHED_OTHER", None)], &none).is_empty());
    }
}
