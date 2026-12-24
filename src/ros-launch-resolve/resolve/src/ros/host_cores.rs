//! The cores a real-time node runs on, judged on the target host (#113; rows
//! R11 and R12 of `docs/design/linux-realization-map.md`).
//!
//! The analysis takes one execution time per callback and no other work on the
//! core. A node whose CPUs are of different types has no single execution time,
//! and a thread on the other half of its core slows it. Neither is a term, so
//! each is a warning. Without `--host` neither is judged.

use super::{host_terms::Host, independence::node_cpus, sched_loader::DerivedSchedPlan};
use ros_launch_manifest_check::{Diagnostic, Severity};
use std::collections::BTreeSet;

pub fn check(derived: &DerivedSchedPlan, host: &Host) -> Vec<Diagnostic> {
    if !matches!(derived.target.as_str(), "posix" | "native") {
        return Vec::new();
    }
    let placed = node_cpus(&derived.plan);
    let mut out = Vec::new();
    for task in &derived.plan.tasks {
        let reserved = task.sched_class.as_deref() == Some("SCHED_DEADLINE");
        if !reserved && !matches!(task.sched_class.as_deref(), Some("SCHED_FIFO" | "SCHED_RR")) {
            continue;
        }
        for node in &task.members {
            // A reserved node runs on its partition's CPUs. Where the host
            // model does not name them, nothing is claimed about them.
            let cpus = match (placed.get(node).cloned().flatten(), reserved) {
                (_, true) => match host.partition_cpus() {
                    Some(c) => Some(c),
                    None => continue,
                },
                (stated, false) => stated,
            };
            judge(node, cpus.as_ref(), host, &mut out);
        }
    }
    out
}

/// `cpus` is `None` where the node may run on any.
fn judge(node: &str, cpus: Option<&BTreeSet<u32>>, host: &Host, out: &mut Vec<Diagnostic>) {
    let uses = |c: &u32| cpus.is_none_or(|s| s.contains(c));
    let place = match cpus {
        Some(_) => "and its CPUs are",
        None => "and may run on any CPU, and this host's are",
    };
    let mut warn = |rule: &str, message: String| {
        out.push(Diagnostic {
            rule_id: rule.into(),
            severity: Severity::Warning,
            message,
            path: format!("nodes.{node}"),
            span: None,
        });
    };
    let types: Vec<String> = host
        .core_types()
        .iter()
        .filter_map(|(name, c)| {
            let c: Vec<u32> = c.iter().copied().filter(uses).collect();
            (!c.is_empty()).then(|| format!("{name}: CPU {}", join(&c)))
        })
        .collect();
    if types.len() > 1 {
        warn(
            "core-types-mixed",
            format!(
                "{node} is real-time {place} of different types ({}), so an execution time \
                 measured on one does not hold on another; give it CPUs of one type and measure \
                 its budget there",
                types.join("; ")
            ),
        );
    }
    let shared: Vec<String> = host
        .core_siblings()
        .iter()
        .filter(|s| s.len() > 1 && s.iter().any(uses))
        .map(|s| join(s))
        .collect();
    if !shared.is_empty() {
        warn(
            "core-shared",
            format!(
                "{node} is real-time and can run on a core with two CPUs online ({}); a thread on \
                 the other one slows it, and no response time accounts for that. Take one CPU of \
                 each core offline",
                shared
                    .iter()
                    .map(|s| format!("CPU {s}"))
                    .collect::<Vec<_>>()
                    .join("; ")
            ),
        );
    }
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

    /// The rules reported for one node of `class` on `cpus`.
    fn rules(class: &str, cpus: Option<&[u32]>, host: &Host) -> Vec<String> {
        let task = ResolvedTask {
            name: "a".into(),
            sched_class: Some(class.into()),
            members: vec!["/a".into()],
            posix: cpus.map(|c| PosixPlacement {
                sched: PosixSched::Fifo { priority: 10 },
                affinity: PosixAffinity::Cpus { cpus: c.to_vec() },
                uclamp: None,
            }),
            ..Default::default()
        };
        let plan = DerivedSchedPlan {
            plan: ResolvedTaskTable { tasks: vec![task] },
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

    /// Two P-cores with their siblings (0-3) and two E-cores (4, 5).
    fn hybrid(siblings: &str, partition: &str) -> Host {
        host(&[&format!(
            "{{\"host\":{{\"facts\":{{\"reservation_partition_cpus\":{{\"value\":{partition}}}}},\
             \"core_types\":{{\"performance\":[0,1,2,3],\"efficiency\":[4,5]}},\
             \"core_siblings\":{siblings}}}}}"
        )])
        .unwrap()
    }

    #[test]
    fn a_node_that_can_change_core_type_is_named_and_a_pinned_one_is_not() {
        let h = hybrid("[]", "null");
        assert_eq!(rules("SCHED_FIFO", None, &h), ["core-types-mixed"]);
        assert_eq!(rules("SCHED_RR", Some(&[2, 4]), &h), ["core-types-mixed"]);
        assert!(rules("SCHED_FIFO", Some(&[0, 2]), &h).is_empty());
        assert!(rules("SCHED_FIFO", Some(&[4]), &h).is_empty());
        assert!(rules("SCHED_OTHER", None, &h).is_empty());
    }

    #[test]
    fn an_online_sibling_is_named_even_when_both_run_real_time_work() {
        let h = hybrid("[[0,1],[2,3]]", "null");
        assert_eq!(rules("SCHED_FIFO", Some(&[0]), &h), ["core-shared"]);
        assert_eq!(rules("SCHED_FIFO", Some(&[0, 1]), &h), ["core-shared"]);
        assert!(rules("SCHED_FIFO", Some(&[4]), &h).is_empty());
    }

    #[test]
    fn a_reserved_node_is_judged_on_its_partition_or_not_at_all() {
        let of = |partition| rules("SCHED_DEADLINE", None, &hybrid("[]", partition));
        assert_eq!(of("\"2,4\""), ["core-types-mixed"]);
        assert!(of("\"0,2\"").is_empty());
        assert!(of("null").is_empty());
    }

    #[test]
    fn a_host_nobody_described_is_not_judged() {
        assert!(rules("SCHED_FIFO", None, &Host::default()).is_empty());
    }
}
