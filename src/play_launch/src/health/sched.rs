//! Scheduling that is not what the plan gives (`execution::sched_audit`).

use super::{Condition, Severity, Subject};
use crate::execution::{
    cpu_watch::Finding as CpuFinding,
    host_model::Weakness,
    sched_audit::{Finding, MemoryFinding, MemoryProblem, describe},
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

/// Real-time CPUs doing work the plan does not have: one issue per process and
/// CPU, and one per CPU whose planned threads were kept off it.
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
                "pid {}: {}. The node changed it, another program did, or a new thread \
                 did not inherit it",
                f.pid,
                describe(&f.deviations)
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
