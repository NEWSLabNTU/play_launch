//! Scheduling that is not what the plan gives (`execution::sched_audit`).

use super::{Condition, Severity, Subject};
use crate::execution::sched_audit::{Finding, describe};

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
