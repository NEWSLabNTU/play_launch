//! What a real-time guarantee on Linux assumes, and what backs each
//! assumption in this plan (`docs/design/linux-guarantee-chain.md`,
//! section 2). `check --explain` prints it. The rule: every assumption is
//! enforced, monitored or named as assumed.

use super::{
    manifest_loader::ManifestIndex,
    sched_loader::{Costs, DerivedSchedPlan},
};
use std::collections::BTreeSet;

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

/// The nodes that carry out a hazard's reaction, on any degradation level.
pub fn reacting_nodes(index: &ManifestIndex) -> BTreeSet<String> {
    index
        .budgets
        .iter()
        .flat_map(|row| row.route_nodes.iter().cloned())
        .collect()
}

/// The premises of `derived`, empty when it has no real-time node or is not
/// for Linux. `reacting` are the nodes a hazard's reaction runs through.
pub fn premises(
    derived: &DerivedSchedPlan,
    costs: &Costs,
    reacting: &BTreeSet<String>,
    by_rank: &dyn Fn(&str) -> bool,
) -> Vec<Premise> {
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
    let stated = nodes.iter().filter(|n| costs.longest(n).is_some()).count();
    // The model has one figure for a node, its longest.
    let several = nodes.iter().filter(|n| costs.all(n).len() > 1).count();
    let reserved = real_time
        .iter()
        .any(|t| t.sched_class.as_deref() == Some("SCHED_DEADLINE"));
    let pinned = real_time
        .iter()
        .filter(|t| t.core.is_some())
        .map(|t| t.members.len())
        .sum::<usize>();
    let by_rank: Vec<_> = nodes.iter().filter(|n| by_rank(n)).collect();
    // Threads free on several CPUs, analysed by global fixed priority.
    let free = real_time
        .iter()
        .filter(|t| t.core.is_none() && t.sched_class.as_deref() != Some("SCHED_DEADLINE"))
        .filter(|t| {
            matches!(
                t.posix.as_ref().map(|p| &p.affinity),
                Some(ros_launch_manifest_sched::posix::PosixAffinity::Cpus { cpus }) if cpus.len() > 1
            )
        })
        .map(|t| t.members.len())
        .sum::<usize>();
    let p = |claim, backing, by: String| Premise { claim, backing, by };
    let mut out = vec![
        p(
            "each thread runs with the planned policy, priority and CPUs",
            Backing::Monitored,
            "applied, read back from the kernel, and compared every 5 s".into(),
        ),
        p(
            "no callback runs longer than its stated execution time",
            if stated == total && several == 0 {
                Backing::Monitored
            } else {
                Backing::Assumed
            },
            format!(
                "{stated} of {total} real-time nodes state one (`budget`), and each callback's \
                 CPU time is compared with it when interception is on{}{}",
                if several > 0 {
                    format!(
                        ". Nodes that state several figures (`budgets`): {several}. There each callback is \
                         compared with the longest only"
                    )
                } else {
                    String::new()
                },
                if reserved {
                    "; a reservation protects the other nodes from an overrun, not the node itself"
                } else {
                    ""
                }
            ),
        ),
        p(
            "the stated costs include the executor's work between callbacks",
            Backing::Assumed,
            "an executor rebuilds its wait set, waits and picks the next callback after each \
             one, longer with more nodes in the container. A budget from `play_launch measure` \
             holds that for the container it was measured in; nothing checks one written by hand"
                .into(),
        ),
        p(
            "an executor wakes up only for a callback",
            Backing::Assumed,
            "waking up, finding nothing to run and waiting again takes CPU time that is in no \
             callback's cost. `callbacks.json` of a run counts such wake-ups and the most CPU time \
             one took, when interception is on"
                .into(),
        ),
        p(
            "the runs of a callback start in the order they were released",
            Backing::Assumed,
            "a figure below the busy window counts them one by one. An executor keeps this with \
             one thread: a timer has at most one run waiting, and a subscription takes its \
             oldest message. DDS hands over each writer's messages in the order they were sent"
                .into(),
        ),
        p(
            "a run of a callback publishes at most one message on a topic",
            Backing::Monitored,
            "the analysis releases a subscriber once for each run of what publishes to it. With \
             interception on, a real-time callback that publishes more in a run is reported; not \
             seen are messages from another thread and those inside one process"
                .into(),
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
            if by_rank.len() == total {
                Backing::Enforced
            } else {
                Backing::Assumed
            },
            format!(
                "play_launch's executor runs the most urgent ready one first, for {} of {total} \
                 real-time nodes{}",
                by_rank.len(),
                if by_rank.len() == total {
                    ""
                } else {
                    "; for the others rclcpp's may pick any, and the analysis allows for that"
                }
            ),
        ),
        p(
            "the middleware's threads take no more CPU time than is stated for them",
            Backing::Assumed,
            "each runs at its own node's priority and on its CPUs: it delays the less urgent \
             nodes there, and waits for more urgent ones and for its node's running callback. The \
             analysis charges `terms.middleware_threads` above every node, and that wait is \
             inside the callback's response time"
                .into(),
        ),
        p(
            "a violation is judged on time while the CPUs are overloaded",
            Backing::Monitored,
            "the monitor runs above every real-time node, for at most 2 ms of each 10 ms, and \
             the run reports when it was late; needs interception and the scheduling helper"
                .into(),
        ),
        p(
            "the host's kernel, frequency and interrupts are what the plan was made for",
            Backing::Assumed,
            "recorded and reviewed at launch, not compared; see `play_launch verify` on the target"
                .into(),
        ),
    ];
    if free > 0 {
        out.push(p(
            "threads free on several CPUs are scheduled as global fixed priority with eager \
             preemption, and no kernel section that no thread preempts is longer than stated",
            Backing::Assumed,
            format!(
                "{free} real-time nodes may run on several CPUs. Linux sends a woken thread to \
                 the CPU running the least urgent work and waits for that CPU's next preemption \
                 point; a CPU a finished thread frees can first start less urgent work, which \
                 can enter a new section while a more urgent thread waits (#407). The sections \
                 are the platform file's `kernel_blocking` and `interrupts_off_max`"
            ),
        ));
    }
    if !reacting.is_empty() {
        let ordinary: Vec<&str> = reacting
            .iter()
            .filter(|n| !nodes.iter().any(|rt| rt == n))
            .map(String::as_str)
            .collect();
        out.push(p(
            "the nodes that react to a hazard run on time while the CPUs are overloaded",
            if ordinary.is_empty() {
                Backing::Monitored
            } else {
                Backing::Assumed
            },
            if ordinary.is_empty() {
                format!(
                    "all {} are real-time nodes, and each reaction is judged against its bound",
                    reacting.len()
                )
            } else {
                format!(
                    "{} of {} are not real-time nodes, so real-time work can delay them without \
                     limit: {}",
                    ordinary.len(),
                    reacting.len(),
                    ordinary.join(", ")
                )
            },
        ));
    }
    out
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
            notes: vec![],
            provenance: Default::default(),
            chain_member_nodes: Default::default(),
            suppressed_contradictions: 0,
        }
    }

    /// #134, #407: global analysis with sections rests on eager preemption,
    /// which nothing checks; it is listed only where a thread is free on
    /// several CPUs.
    #[test]
    fn threads_free_on_several_cpus_assume_eager_preemption() {
        let eager = |plan: &DerivedSchedPlan| {
            premises(plan, &Costs::default(), &BTreeSet::new(), &|_| false)
                .into_iter()
                .find(|p| p.claim.contains("eager preemption"))
        };
        let mut plan = derived("posix", &[("/a", "SCHED_FIFO"), ("/b", "SCHED_FIFO")]);
        assert_eq!(eager(&plan), None, "no CPU set: nothing analysed globally");
        plan.plan.tasks[0].posix = Some(
            ros_launch_manifest_sched::posix::PosixPlacement::new(
                ros_launch_manifest_sched::posix::PosixSched::Fifo { priority: 50 },
                ros_launch_manifest_sched::posix::PosixAffinity::Cpus { cpus: vec![2, 3] },
            )
            .unwrap(),
        );
        let p = eager(&plan).expect("listed");
        assert_eq!(p.backing, Backing::Assumed);
        assert!(
            p.by.starts_with("1 real-time nodes") && p.by.contains("#407"),
            "{}",
            p.by
        );
        plan.plan.tasks[0].core = Some(2);
        assert_eq!(eager(&plan), None, "pinned");
    }

    #[test]
    fn only_a_reservation_enforces_the_cpus_and_a_missing_budget_is_counted() {
        let isolation = |plan: &DerivedSchedPlan| {
            let budgets = std::collections::BTreeMap::from([("/a".to_string(), 5000)]).into();
            let p = premises(plan, &budgets, &BTreeSet::new(), &|_| false);
            let find = |claim: &str| p.iter().find(|p| p.claim.contains(claim)).unwrap();
            let budget = &find("longer than its stated execution time").by;
            assert!(budget.starts_with("1 of 2"), "{budget}");
            assert_eq!(find("executor's work").backing, Backing::Assumed);
            find("nothing unplanned runs above").backing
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
        assert!(
            render(&premises(
                &fifo,
                &Costs::default(),
                &BTreeSet::new(),
                &|_| false
            ))
            .contains("ASSUMED")
        );
    }

    #[test]
    fn the_order_is_enforced_only_when_every_node_has_our_executor() {
        let plan = derived("posix", &[("/a", "SCHED_FIFO"), ("/b", "SCHED_FIFO")]);
        let order = |by_rank: &dyn Fn(&str) -> bool| {
            premises(&plan, &Costs::default(), &BTreeSet::new(), by_rank)
                .into_iter()
                .find(|p| p.claim.contains("order the analysis takes"))
                .unwrap()
        };
        assert_eq!(order(&|_| true).backing, Backing::Enforced);
        let one = order(&|n| n == "/a");
        assert_eq!(one.backing, Backing::Assumed);
        assert!(one.by.contains("1 of 2"), "{}", one.by);
    }

    #[test]
    fn an_ordinary_node_on_a_reaction_route_is_named() {
        let plan = derived("posix", &[("/a", "SCHED_FIFO"), ("/b", "SCHED_OTHER")]);
        let last = |nodes: &[&str]| {
            let reacting = nodes.iter().map(|n| n.to_string()).collect();
            premises(&plan, &Costs::default(), &reacting, &|_| false)
                .pop()
                .unwrap()
        };
        assert_eq!(last(&["/a"]).backing, Backing::Monitored);
        let both = last(&["/a", "/b"]);
        assert_eq!(both.backing, Backing::Assumed);
        assert!(
            both.by.starts_with("1 of 2") && both.by.ends_with(": /b"),
            "{}",
            both.by
        );
    }

    #[test]
    fn a_plan_with_no_real_time_node_or_for_another_kernel_has_none() {
        let none = Costs::default();
        assert!(
            premises(
                &derived("posix", &[("/a", "SCHED_OTHER")]),
                &none,
                &BTreeSet::new(),
                &|_| false
            )
            .is_empty()
        );
        assert!(
            premises(
                &derived("zephyr", &[("/a", "SCHED_FIFO")]),
                &none,
                &BTreeSet::new(),
                &|_| false
            )
            .is_empty()
        );
        assert_eq!(render(&[]), "");
    }
}
