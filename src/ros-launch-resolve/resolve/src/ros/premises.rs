//! What a real-time guarantee on Linux assumes, and what backs each
//! assumption in this plan (`docs/design/linux-guarantee-chain.md`,
//! section 2). `check --explain` prints it. The rule: every assumption is
//! enforced, monitored or named as assumed.

use super::sched_loader::{DerivedSchedPlan, budget_for};
use std::collections::BTreeMap;

/// How an assumption is backed, strongest first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Backing {
    /// The kernel or play_launch makes it true, and play_launch reads it back.
    Enforced,
    /// It can become false; the run reports that.
    Monitored,
    /// Nothing checks it.
    Assumed,
}

impl Backing {
    fn name(self) -> &'static str {
        match self {
            Backing::Enforced => "enforced",
            Backing::Monitored => "monitored",
            Backing::Assumed => "ASSUMED",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Premise {
    pub claim: &'static str,
    pub backing: Backing,
    pub by: String,
}

/// The premises of `derived`, empty when it has no real-time node or is not
/// for Linux.
pub fn premises(derived: &DerivedSchedPlan, budgets: &BTreeMap<String, u64>) -> Vec<Premise> {
    if !matches!(derived.target.as_str(), "posix" | "native") {
        return Vec::new();
    }
    let real_time: Vec<_> = derived
        .plan
        .tasks
        .iter()
        .filter(|t| {
            matches!(
                t.sched_class.as_deref(),
                Some("SCHED_FIFO" | "SCHED_RR" | "SCHED_DEADLINE")
            )
        })
        .collect();
    let nodes: Vec<&String> = real_time.iter().flat_map(|t| &t.members).collect();
    if nodes.is_empty() {
        return Vec::new();
    }
    let total = nodes.len();
    let stated = nodes
        .iter()
        .filter(|n| budget_for(budgets, n).is_some())
        .count();
    let reserved = real_time
        .iter()
        .any(|t| t.sched_class.as_deref() == Some("SCHED_DEADLINE"));
    let pinned = real_time
        .iter()
        .filter(|t| t.core.is_some())
        .map(|t| t.members.len())
        .sum::<usize>();
    let p = |claim, backing, by: String| Premise { claim, backing, by };
    vec![
        p(
            "each thread runs with the planned policy, priority and CPUs",
            Backing::Monitored,
            "applied, read back from the kernel, and compared every 5 s".into(),
        ),
        p(
            "no callback runs longer than its stated execution time",
            if stated == total {
                Backing::Monitored
            } else {
                Backing::Assumed
            },
            format!(
                "{stated} of {total} real-time nodes state one (`budget`), and each callback's \
                 CPU time is compared with it when interception is on{}",
                if reserved {
                    "; a reservation protects the other nodes from an overrun, not the node itself"
                } else {
                    ""
                }
            ),
        ),
        p(
            "no callback blocks or sleeps, except where the contract says so",
            Backing::Monitored,
            "a thread that gives up the CPU inside a callback is reported when interception is \
             on; with a multi-threaded executor that cannot be told"
                .into(),
        ),
        p(
            "nothing unplanned runs above a real-time node on its CPUs",
            if reserved {
                Backing::Enforced
            } else if pinned == total {
                Backing::Monitored
            } else {
                Backing::Assumed
            },
            if reserved {
                "the CPU partition a reservation needs; interrupts are not covered".into()
            } else if pinned == total {
                "every other real-time thread on their CPUs is reported, once `play_launch setcap \
                 --watch-cpus` allows it; interrupts are not covered"
                    .into()
            } else {
                format!(
                    "{pinned} of {total} real-time nodes are pinned; nodes that may run on any \
                     CPU have none to watch"
                )
            },
        ),
        p(
            "a real-time thread never waits for memory to be read from disk",
            Backing::Monitored,
            "memory is locked where the host's limit allows; disk page faults are counted".into(),
        ),
        p(
            "callbacks run in the order the analysis takes",
            Backing::Assumed,
            "the stock ROS 2 executor uses another order".into(),
        ),
        p(
            "monitors and reactions run on time under overload",
            Backing::Assumed,
            "play_launch's monitors run at normal priority (issue #0136)".into(),
        ),
        p(
            "the host's kernel, frequency and interrupts are what the plan was made for",
            Backing::Assumed,
            "recorded and reviewed at launch, not compared; see `play_launch verify` on the target"
                .into(),
        ),
    ]
}

/// The table `check --explain` prints; empty without premises.
pub fn render(premises: &[Premise]) -> String {
    if premises.is_empty() {
        return String::new();
    }
    let mut out =
        String::from("\n-- What the real-time guarantees assume on Linux (--explain) --\n");
    for p in premises {
        out.push_str(&format!(
            "  {:<9}  {}\n             {}\n",
            p.backing.name(),
            p.claim,
            p.by
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use ros_launch_manifest_sched::{ResolvedTask, ResolvedTaskTable};

    fn derived(target: &str, classes: &[(&str, &str)]) -> DerivedSchedPlan {
        DerivedSchedPlan {
            plan: ResolvedTaskTable {
                tasks: classes
                    .iter()
                    .map(|(node, class)| ResolvedTask {
                        name: node.to_string(),
                        sched_class: Some(class.to_string()),
                        members: vec![node.to_string()],
                        ..Default::default()
                    })
                    .collect(),
            },
            target: target.into(),
            mapper: "manual".into(),
            warnings: vec![],
            provenance: Default::default(),
            chain_member_nodes: Default::default(),
            suppressed_contradictions: 0,
        }
    }

    #[test]
    fn only_a_reservation_enforces_the_cpus_and_a_missing_budget_is_counted() {
        let isolation = |plan: &DerivedSchedPlan| {
            let budgets = [("/a".to_string(), 5000)].into();
            let p = premises(plan, &budgets);
            assert!(p[1].by.starts_with("1 of 2"), "{}", p[1].by);
            p[3].backing
        };
        let fifo = derived("posix", &[("/a", "SCHED_FIFO"), ("/b", "SCHED_RR")]);
        assert_eq!(isolation(&fifo), Backing::Assumed);
        let mut pinned = derived("posix", &[("/a", "SCHED_FIFO"), ("/b", "SCHED_RR")]);
        pinned.plan.tasks[0].core = Some(1);
        assert_eq!(isolation(&pinned), Backing::Assumed, "one may run anywhere");
        pinned.plan.tasks[1].core = Some(2);
        assert_eq!(isolation(&pinned), Backing::Monitored);
        let edf = derived("posix", &[("/a", "SCHED_DEADLINE"), ("/b", "SCHED_FIFO")]);
        assert_eq!(isolation(&edf), Backing::Enforced);
        assert!(render(&premises(&fifo, &BTreeMap::new())).contains("ASSUMED"));
    }

    #[test]
    fn a_plan_with_no_real_time_node_or_for_another_kernel_has_none() {
        let none = BTreeMap::new();
        assert!(premises(&derived("posix", &[("/a", "SCHED_OTHER")]), &none).is_empty());
        assert!(premises(&derived("zephyr", &[("/a", "SCHED_FIFO")]), &none).is_empty());
        assert_eq!(render(&[]), "");
    }
}
