//! Scheduling that is not what the plan gives (`execution::sched_audit`).

use super::{Condition, Severity, Subject};
use crate::{
    execution::{
        cpu_watch::Finding as CpuFinding,
        host_model::Weakness,
        sched_audit::{Finding, MemoryFinding, MemoryProblem, describe},
        thread_record::Kind,
    },
    interception::{jobs::CallbackUse, monitor},
    sched::Shift,
};

/// The memory of real-time processes, and the host they run on.
pub fn memory_and_host_conditions(memory: &[MemoryFinding], host: &[Weakness]) -> Vec<Condition> {
    let mut out: Vec<Condition> = memory
        .iter()
        .map(|f| {
            let (kind, title, detail) = match f.problem {
                MemoryProblem::NotLocked => (
                    "rt_memory_not_locked",
                    "a real-time node's memory is not locked".to_string(),
                    "this run locks real-time nodes, but the kernel holds no lock for this \
                     one. Its `err` file says why"
                        .to_string(),
                ),
                MemoryProblem::DiskFaults(n) => (
                    "rt_disk_fault",
                    format!(
                        "a real-time node waited for the disk {n} time{} since it started up",
                        if n == 1 { "" } else { "s" }
                    ),
                    "a page of its memory was not in RAM. Lock its memory \
                     (`realtime.lock_memory`) or free some"
                        .to_string(),
                ),
            };
            Condition {
                key: format!("{kind}:{}", f.member),
                kind,
                severity: Severity::Warning,
                subject: Subject {
                    kind: "member",
                    name: f.member.clone(),
                },
                title,
                detail: format!("pid {}: {detail}", f.pid),
                link: None,
            }
        })
        .collect();
    if !host.is_empty() {
        out.push(Condition {
            key: "rt_host".to_string(),
            kind: "rt_host",
            severity: Severity::Info,
            subject: Subject {
                kind: "host",
                name: "host".to_string(),
            },
            title: format!(
                "this host weakens the real-time plan in {} way{}",
                host.len(),
                if host.len() == 1 { "" } else { "s" }
            ),
            detail: host
                .iter()
                .map(|w| w.text.as_str())
                .collect::<Vec<_>>()
                .join(". "),
            link: None,
        });
    }
    out
}

/// Real-time callbacks that ran longer than the node's stated `budget`, or
/// blocked. One issue per node; the callback with the most of it is named.
pub fn callback_conditions(rows: &[CallbackUse]) -> Vec<Condition> {
    let mut nodes: Vec<&str> = rows.iter().map(|r| r.node.as_str()).collect();
    nodes.dedup();
    let condition = |node: &str, kind: &'static str, severity, title: &str, detail| Condition {
        key: format!("{kind}:{node}"),
        kind,
        severity,
        subject: Subject {
            kind: "member",
            name: node.to_string(),
        },
        title: title.to_string(),
        detail,
        link: None,
    };
    let mut out = Vec::new();
    for node in nodes {
        let of_node = || rows.iter().filter(|r| r.node == node);
        if let Some(r) = of_node()
            .filter(|r| r.over_budget > 0)
            .max_by(|a, b| a.cost_max_us.total_cmp(&b.cost_max_us))
        {
            out.push(condition(
                node,
                "rt_budget_exceeded",
                Severity::Warning,
                "a real-time callback ran longer than its stated execution time",
                format!(
                    "{}: {} of {} runs used more CPU time than stated ({:.0} us, the longest of its `budget` and `budgets`), at most \
                     {:.0} us with the executor's work before them",
                    r.callback,
                    r.over_budget,
                    r.runs,
                    r.budget_us.unwrap_or_default(),
                    r.cost_max_us
                ),
            ));
        }
        if let Some(r) = of_node()
            .filter(|r| r.out_of_order > 0)
            .max_by_key(|r| r.out_of_order)
        {
            out.push(condition(
                node,
                "rt_out_of_order",
                Severity::Warning,
                "a real-time callback ran for an older message after a newer one",
                format!(
                    "{}: {} of {} messages came after one that the same sender published later. \
                     Response times shorter than the busy window are analysed as if this never \
                     happens",
                    r.callback, r.out_of_order, r.order_judged
                ),
            ));
        }
        if let Some((r, s)) = of_node()
            .flat_map(|r| r.sent_several.iter().map(move |s| (r, s)))
            .max_by_key(|(_, s)| s.runs)
        {
            out.push(condition(
                node,
                "rt_sent_several",
                Severity::Warning,
                "a real-time callback published several messages on a topic in one run",
                format!(
                    "{}: {} of {} runs published more than one message on {}, at most {}. Each \
                     releases its real-time subscribers, and response times are analysed as if a \
                     run published one",
                    r.callback, s.runs, r.runs, s.topic, s.most
                ),
            ));
        }
        if let Some((r, n)) = of_node()
            .filter_map(|r| Some((r, r.blocked.filter(|&n| n > 0)?)))
            .max_by(|a, b| {
                let longest = |r: &CallbackUse| r.blocked_longest_us.unwrap_or_default();
                longest(a.0).total_cmp(&longest(b.0))
            })
        {
            out.push(condition(
                node,
                "rt_callback_blocked",
                Severity::Info,
                "a real-time callback gave up the CPU while it ran",
                format!(
                    "{}: {n} of {} runs waited for something (a sleep, a lock, a file, a \
                     device); the longest took {:.0} us with {:.0} us of CPU time. Response \
                     times are analysed as if this never happens",
                    r.callback,
                    r.runs,
                    r.blocked_longest_us.unwrap_or_default(),
                    r.blocked_longest_cpu_us.unwrap_or_default()
                ),
            ));
        }
    }
    out
}

/// The thread that judges the contract was late, or lost its priority.
pub fn monitor_conditions(findings: &[monitor::Finding]) -> Vec<Condition> {
    let condition = |kind: &'static str, severity, title: &str, detail| Condition {
        key: kind.to_string(),
        kind,
        severity,
        subject: Subject {
            kind: "run",
            name: "run".to_string(),
        },
        title: title.to_string(),
        detail,
        link: None,
    };
    findings
        .iter()
        .map(|f| match f {
            monitor::Finding::Late {
                delay,
                bound,
                real_time,
                worst,
                late,
                sweeps,
            } => condition(
                "monitor_late",
                // play_launch #142: a material share of late sweeps means
                // detection time is not bounded for much of the run, on an
                // ordinary thread as much as on a real-time one.
                if *real_time
                    || f.late_share()
                        .is_some_and(|s| s >= monitor::LATE_SHARE_MATERIAL)
                {
                    Severity::Warning
                } else {
                    Severity::Info
                },
                "a contract violation could have waited too long to be reported",
                format!(
                    "Up to {} ms passed before an event was judged, over the {} ms of \
                     `realtime.monitor_delay_ms`; over the run, {late} of {sweeps} sweeps \
                     ({:.0}%) were late, the longest {} ms, so detection time is not bounded. \
                     {}",
                    delay.as_millis(),
                    bound.as_millis(),
                    f.late_share().unwrap_or_default() * 100.0,
                    worst.as_millis(),
                    if *real_time {
                        "The monitor runs above the real-time nodes, so it had more to read \
                         than its share of the CPU allows, or the kernel kept it waiting"
                    } else {
                        "The monitor is an ordinary thread in this run and shares the CPU \
                         with everything else"
                    }
                ),
            ),
            monitor::Finding::NotScheduled(how) => condition(
                "monitor_not_scheduled",
                Severity::Warning,
                "the contract is judged without the planned real-time priority",
                format!(
                    "{how}. Real-time nodes can delay the report of a violation. \
                     `play_launch verify` says whether the scheduling helper has its capability"
                ),
            ),
        })
        .collect()
}

/// Other programs can run on the real-time CPUs again.
pub fn partition_condition(why: String) -> Condition {
    Condition {
        key: "rt_partition_lost".to_string(),
        kind: "rt_partition_lost",
        severity: Severity::Error,
        subject: Subject {
            kind: "host",
            name: "CPU partition".to_string(),
        },
        title: "other programs are no longer kept off the real-time CPUs".to_string(),
        detail: format!("The partition does not hold: {why}. Restart the launch to make it again"),
        link: None,
    }
}

/// Real-time CPUs doing work the plan does not have: one issue per process and
/// CPU, one per CPU for such work the watch could not name, one per CPU
/// whose planned threads were kept off it, and one when a granted watch does
/// not run.
pub fn cpu_conditions(findings: &[CpuFinding]) -> Vec<Condition> {
    findings
        .iter()
        .map(|f| {
            let (key, kind, name, title, detail) = match f {
                CpuFinding::Foreign {
                    cpu,
                    process,
                    name,
                    priority,
                    share,
                    longest,
                } => (
                    format!("rt_foreign_thread:{cpu}:{process}"),
                    "rt_foreign_thread",
                    name.clone(),
                    format!("a real-time process the plan does not have ran on CPU {cpu}"),
                    format!(
                        "{name} (pid {process}, {priority}) took {:.1}% of the CPU over 5 s, \
                         longest run {} us. Move it to another CPU, or give the plan CPUs of \
                         its own",
                        share * 100.0,
                        longest.as_micros()
                    ),
                ),
                CpuFinding::Unnamed {
                    cpu,
                    share,
                    longest,
                } => (
                    format!("rt_foreign_unnamed:{cpu}"),
                    "rt_foreign_unnamed",
                    format!("CPU {cpu}"),
                    format!("real-time threads the CPU watch could not name ran on CPU {cpu}"),
                    format!(
                        "They took {:.1}% of the CPU over 5 s, longest run {} us. The watch \
                         had no room left to name them, so it cannot tell a process the plan \
                         does not have from a node that ran before its schedule was set; see \
                         unplanned_real_time_unnamed_ms in rt_cpus.json",
                        share * 100.0,
                        longest.as_micros()
                    ),
                ),
                CpuFinding::NotWatched { why } => (
                    "rt_cpus_not_watched".to_string(),
                    "rt_cpus_not_watched",
                    "CPU watch".to_string(),
                    "the real-time CPUs are not watched for unplanned threads".to_string(),
                    format!(
                        "The watch was granted (play_launch setcap --watch-cpus) and does not \
                         run: {why}. No rt_foreign_thread or rt_displaced issue can be raised \
                         in this run, so their absence says nothing"
                    ),
                ),
                CpuFinding::Displaced { cpu, times, total } => (
                    format!("rt_displaced:{cpu}"),
                    "rt_displaced",
                    format!("CPU {cpu}"),
                    "a real-time node was ready and the kernel kept it off its CPU".to_string(),
                    format!(
                        "CPU {cpu}: {times} time{} in this run, {:.1} ms in all. Real-time \
                         threads used up the share of a CPU that kernel.sched_rt_runtime_us \
                         allows them",
                        if *times == 1 { "" } else { "s" },
                        total.as_secs_f64() * 1e3
                    ),
                ),
            };
            Condition {
                key,
                kind,
                severity: Severity::Warning,
                subject: Subject { kind: "host", name },
                title,
                detail,
                link: None,
            }
        })
        .collect()
}

/// What it means that a middleware thread left the plan while its node's first
/// thread did not (#263); empty when no known one did.
fn middleware_meaning(f: &Finding) -> String {
    if f.deviations.iter().any(|d| d.tid == f.pid) {
        return String::new();
    }
    let moved = f
        .deviations
        .iter()
        .filter(|d| Kind::of(&d.comm, false) == Kind::Middleware)
        .find_map(|d| Some((&d.comm, d.shift?)));
    match moved {
        None => String::new(),
        Some((name, Shift::Raised { .. })) => {
            let whom = if f.overtakes.is_empty() {
                String::new()
            } else {
                format!(
                    " and can delay {}, which the plan puts above it",
                    f.overtakes.join(", ")
                )
            };
            format!(". {name} is a middleware thread: it interrupts the node's own callbacks{whom}")
        }
        Some((name, Shift::Lowered | Shift::Ordinary)) => format!(
            ". {name} is a middleware thread: messages and events it handles for this node now \
             wait for work the plan puts below the node"
        ),
    }
}

/// One issue per process that lost its schedule; one for the run when
/// schedules were never applied, since that has one cause.
pub fn conditions(findings: &[Finding]) -> Vec<Condition> {
    let (lost, never): (Vec<_>, Vec<_>) = findings.iter().partition(|f| f.was_held);
    let mut out: Vec<Condition> = lost
        .iter()
        .map(|f| Condition {
            key: format!("sched_changed:{}", f.member),
            kind: "sched_changed",
            severity: Severity::Error,
            subject: Subject {
                kind: "member",
                name: f.member.clone(),
            },
            title: format!(
                "{} thread{} no longer run{} as planned (task '{}')",
                f.deviations.len(),
                if f.deviations.len() == 1 { "" } else { "s" },
                if f.deviations.len() == 1 { "s" } else { "" },
                f.task_name
            ),
            detail: format!(
                "pid {}: {}{}. The node changed it, another program did, or a new thread \
                 did not inherit it",
                f.pid,
                describe(&f.deviations),
                middleware_meaning(f)
            ),
            link: None,
        })
        .collect();
    if let Some(first) = never.first() {
        let names: Vec<&str> = never.iter().map(|f| f.member.as_str()).collect();
        out.push(Condition {
            key: "sched_not_applied".to_string(),
            kind: "sched_not_applied",
            severity: Severity::Warning,
            subject: Subject {
                kind: "run",
                name: "run".to_string(),
            },
            title: format!(
                "{} process{} without the scheduling the plan gives {}",
                never.len(),
                if never.len() == 1 { "" } else { "es" },
                if never.len() == 1 { "it" } else { "them" },
            ),
            detail: format!(
                "{}. For example {}: {}. `play_launch verify` says whether the \
                 scheduling helper has its capability",
                names.join(", "),
                first.member,
                describe(&first.deviations)
            ),
            link: None,
        });
    }
    out
}

#[cfg(test)]
mod middleware_tests {
    use super::*;
    use crate::sched::Deviation;

    fn text(comm: &str, tid: u32, shift: Shift, overtakes: &[&str]) -> String {
        conditions(&[Finding {
            member: "/n".into(),
            pid: 10,
            task_name: "t".into(),
            was_held: true,
            deviations: vec![Deviation {
                tid,
                comm: comm.into(),
                held: "SCHED_FIFO 30".into(),
                planned: "SCHED_FIFO 20".into(),
                shift: Some(shift),
            }],
            overtakes: overtakes.iter().map(|s| s.to_string()).collect(),
        }])[0]
            .detail
            .clone()
    }

    #[test]
    fn a_middleware_thread_out_of_the_plan_is_explained() {
        let up = Shift::Raised { from: 20, to: 30 };
        let raised = text("dds.udp.7400", 11, up, &["/m"]);
        assert!(
            raised.contains("interrupts the node's own callbacks and can delay /m"),
            "{raised}"
        );
        assert!(!text("dds.udp.7400", 11, up, &[]).contains("can delay"));
        let low = text("recvUC", 11, Shift::Ordinary, &[]);
        assert!(low.contains("wait for work the plan puts below the node"));
        // An unknown thread, and a node changed as a whole.
        assert!(!text("worker", 11, up, &[]).contains("middleware"));
        assert!(!text("dds.udp.7400", 10, up, &[]).contains("middleware"));
    }
}

#[cfg(test)]
mod cpu_watch_tests {
    use super::*;

    /// #229: a granted watch that does not run is a warning on the Health
    /// page, so a run that is not watched never reads as one that found
    /// nothing.
    #[test]
    fn a_granted_watch_that_does_not_run_is_an_issue() {
        let c = cpu_conditions(&[CpuFinding::NotWatched {
            why: "the kernel refused the program".into(),
        }]);
        assert_eq!(c.len(), 1);
        assert_eq!(
            (c[0].kind, c[0].key.as_str(), c[0].severity),
            (
                "rt_cpus_not_watched",
                "rt_cpus_not_watched",
                Severity::Warning
            )
        );
        assert!(c[0].detail.contains("the kernel refused the program"));
    }
}
