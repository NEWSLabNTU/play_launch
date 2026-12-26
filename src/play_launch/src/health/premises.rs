//! The premises of the response-time proof, read on the run
//! (`docs/design/linux-realization-map.md`, sections 3 and 5.3).
//!
//! `check --explain` calls a bound proved when its configuration's row names
//! rlm's `answer_sound` and the plan meets every premise it can show. Four
//! premises only a run can show: the kernel holds the planned priorities, no
//! budget limits real-time work, no callback suspends partway through, and no
//! run of one publishes several messages on a topic that releases another.
//! Each is held, failed or unknown, and unknown is not held: a premise
//! nothing read lowers a proved bound just as a failed one does.
//!
//! The Health task writes them to `premises.json` with the window they were
//! read over, and opens an issue for each one that is not held.
//! `check --explain --against <run>` reads the file and lowers each proved
//! bound to bounded, naming the premise, or says it is backed for that run's
//! window only.

use super::{Condition, Severity, Subject};
use crate::{execution::sched_audit::Finding, interception::jobs::CallbackUse};
use serde::Serialize;
use std::path::Path;

pub const FILE_NAME: &str = "premises.json";
/// The version of the file's layout, which `check --against` reads.
pub const FORMAT: u32 = 1;

/// The host reads the throttling premise needs, from the host model.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct HostReads {
    pub kernel_release: Option<String>,
    pub rt_runtime_us: Option<i64>,
    pub rt_period_us: Option<i64>,
}

impl HostReads {
    /// The reads from a host model.
    pub fn of(host: &crate::execution::host_model::HostModel) -> Self {
        let read = |name: &str| host.facts.get(name).and_then(|f| f.value.clone());
        HostReads {
            kernel_release: read("kernel_release"),
            rt_runtime_us: read("rt_runtime_us").and_then(|v| v.trim().parse().ok()),
            rt_period_us: read("rt_period_us").and_then(|v| v.trim().parse().ok()),
        }
    }

    /// Whether these reads leave the throttling premise worse off than
    /// `other`'s: failed is worse than unknown, unknown than held.
    pub fn worse_than(&self, other: &HostReads) -> bool {
        let rank = |r: &HostReads| match throttling(Some(r)).status {
            Status::Held => 0,
            Status::Unknown => 1,
            Status::Failed => 2,
        };
        rank(self) > rank(other)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Status {
    Held,
    Failed,
    Unknown,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Premise {
    /// `priorities`, `throttling`, `suspension`, `single_publish` or
    /// `message_order`.
    pub premise: &'static str,
    pub status: Status,
    /// What was read, in a sentence.
    pub detail: String,
}

#[derive(Debug, Serialize)]
struct File<'a> {
    format: u32,
    /// The window the premises were read over, in ms since the epoch: from
    /// the Health task's start to this write. A premise held in it says
    /// nothing of another run.
    run: Window,
    premises: &'a [Premise],
}

#[derive(Debug, Serialize)]
struct Window {
    start_unix_ms: u64,
    end_unix_ms: u64,
}

/// The premises, from one audit.
///
/// `planned` counts the real-time processes the audit compares; `expected`
/// is the real-time nodes whose callbacks the interceptor reports, `None`
/// when it reports none (interception off).
pub fn judge(
    findings: &[Finding],
    planned: usize,
    host: Option<&HostReads>,
    rows: &[CallbackUse],
    expected: Option<&[String]>,
) -> Vec<Premise> {
    vec![
        priorities(findings, planned),
        throttling(host),
        suspension(rows, expected),
        single_publish(rows, expected),
        message_order(rows, expected),
    ]
}

fn priorities(findings: &[Finding], planned: usize) -> Premise {
    let (status, detail) = if !findings.is_empty() {
        let members: Vec<&str> = findings.iter().map(|f| f.member.as_str()).collect();
        (
            Status::Failed,
            format!(
                "the kernel does not hold the planned schedule of {}",
                members.join(", ")
            ),
        )
    } else if planned == 0 {
        (
            Status::Unknown,
            "no real-time process has been compared with the plan yet".to_string(),
        )
    } else {
        (
            Status::Held,
            format!("all {planned} real-time process(es) hold their planned policy and priority"),
        )
    };
    Premise {
        premise: "priorities",
        status,
        detail,
    }
}

/// The release as (major, minor).
fn release(text: &str) -> Option<(u32, u32)> {
    let mut parts = text.split(|c: char| !c.is_ascii_digit());
    Some((parts.next()?.parse().ok()?, parts.next()?.parse().ok()?))
}

fn throttling(host: Option<&HostReads>) -> Premise {
    let (status, detail) = match host {
        None => (
            Status::Unknown,
            "the host model was not read, so whether a budget limits real-time work is not \
             known"
                .to_string(),
        ),
        Some(h) => match (
            h.kernel_release.as_deref().and_then(release),
            h.rt_runtime_us,
            h.rt_period_us,
        ) {
            (Some(r), _, _) if r >= (6, 12) => (
                Status::Failed,
                format!(
                    "kernel {}: its server for ordinary work is a budget on real-time work, and \
                     it was not read as off",
                    h.kernel_release.as_deref().unwrap_or("?")
                ),
            ),
            (Some(_), Some(-1), _) => (
                Status::Held,
                "real-time throttling is off (sched_rt_runtime_us = -1)".to_string(),
            ),
            (Some(_), Some(rt), Some(p)) if rt >= p => (
                Status::Held,
                format!("real-time throttling never engages (sched_rt_runtime_us {rt} of {p})"),
            ),
            (Some(_), Some(rt), Some(p)) => (
                Status::Failed,
                format!(
                    "real-time throttling is on (sched_rt_runtime_us {rt} of {p}); whether it \
                     engaged is not read"
                ),
            ),
            _ => (
                Status::Unknown,
                "the kernel release or sched_rt_runtime_us could not be read".to_string(),
            ),
        },
    };
    Premise {
        premise: "throttling",
        status,
        detail,
    }
}

fn suspension(rows: &[CallbackUse], expected: Option<&[String]>) -> Premise {
    let make = |status, detail| Premise {
        premise: "suspension",
        status,
        detail,
    };
    let Some(expected) = expected else {
        return make(
            Status::Unknown,
            "the interceptor reports no callbacks (interception is off), so whether one \
             suspended is not known"
                .to_string(),
        );
    };
    // An executor's wake-ups with nothing to run are no callback's (#280).
    let rows: Vec<&CallbackUse> = rows
        .iter()
        .filter(|r| r.callback != crate::interception::jobs::NOTHING)
        .collect();
    let blocked: Vec<String> = rows
        .iter()
        .filter(|r| r.blocked.is_some_and(|n| n > 0))
        .map(|r| format!("{} {}", r.node, r.callback))
        .collect();
    if !blocked.is_empty() {
        return make(
            Status::Failed,
            format!(
                "callbacks gave up the CPU while they ran: {}",
                blocked.join(", ")
            ),
        );
    }
    let mut unknown: Vec<String> = rows
        .iter()
        .filter(|r| r.blocked.is_none())
        .map(|r| format!("{} (an executor with several threads)", r.node))
        .collect();
    unknown.extend(
        expected
            .iter()
            .filter(|n| !rows.iter().any(|r| &r.node == *n && r.runs > 0))
            .map(|n| format!("{n} (no callback ran)")),
    );
    unknown.dedup();
    if !unknown.is_empty() {
        return make(
            Status::Unknown,
            format!("not shown for {}", unknown.join(", ")),
        );
    }
    let runs: u64 = rows.iter().map(|r| r.runs).sum();
    make(
        Status::Held,
        format!("no callback of a real-time node gave up the CPU in {runs} runs"),
    )
}

/// A run releases a subscriber once (#393). A message from another thread than
/// the callback's, or inside one process, is not seen; the detail says so.
fn single_publish(rows: &[CallbackUse], expected: Option<&[String]>) -> Premise {
    let make = |status, detail| Premise {
        premise: "single_publish",
        status,
        detail,
    };
    let Some(expected) = expected else {
        return make(
            Status::Unknown,
            "the interceptor reports no callbacks (interception is off), so how many messages \
             a run published is not known"
                .to_string(),
        );
    };
    let several: Vec<String> = rows
        .iter()
        .flat_map(|r| r.sent_several.iter().map(move |s| (r, s)))
        .map(|(r, s)| format!("{} {}, {} on {}", r.node, r.callback, s.most, s.topic))
        .collect();
    if !several.is_empty() {
        return make(
            Status::Failed,
            format!(
                "callbacks published several messages in a run: {}",
                several.join("; ")
            ),
        );
    }
    let quiet: Vec<&str> = expected
        .iter()
        .filter(|n| {
            !rows.iter().any(|r| {
                &r.node == *n && r.runs > 0 && r.callback != crate::interception::jobs::NOTHING
            })
        })
        .map(String::as_str)
        .collect();
    if !quiet.is_empty() {
        return make(
            Status::Unknown,
            format!("not shown for {} (no callback ran)", quiet.join(", ")),
        );
    }
    make(
        Status::Held,
        "no run of a real-time callback published more than one message on a topic that releases \
         a real-time node; messages from another thread or inside one process are not seen"
            .to_string(),
    )
}

const MESSAGE_ORDER: &str = "message_order";

/// A subscription takes a sender's messages in the order they were sent (#359).
/// No proof needs it: the figures that count runs one by one do.
fn message_order(rows: &[CallbackUse], expected: Option<&[String]>) -> Premise {
    let make = |status, detail| Premise {
        premise: MESSAGE_ORDER,
        status,
        detail,
    };
    if expected.is_none() {
        return make(
            Status::Unknown,
            "the interceptor reports no callbacks (interception is off), so in which order \
             messages were taken is not known"
                .to_string(),
        );
    }
    let of_messages = || {
        rows.iter()
            .filter(|r| r.callback.starts_with("message on ") && r.runs > 0)
    };
    let names = |rows: Vec<&CallbackUse>| {
        let names: Vec<String> = rows
            .iter()
            .map(|r| format!("{} {}", r.node, r.callback))
            .collect();
        names.join(", ")
    };
    let out: Vec<_> = of_messages().filter(|r| r.out_of_order > 0).collect();
    if !out.is_empty() {
        return make(
            Status::Failed,
            format!("messages were taken after later ones: {}", names(out)),
        );
    }
    let lost: Vec<_> = of_messages().filter(|r| r.order_lost).collect();
    if !lost.is_empty() {
        return make(
            Status::Unknown,
            format!(
                "events of the run were lost, so the order is not known for {}",
                names(lost)
            ),
        );
    }
    let forgotten: Vec<_> = of_messages().filter(|r| r.order_forgotten > 0).collect();
    if !forgotten.is_empty() {
        return make(
            Status::Unknown,
            format!(
                "more senders started than play_launch remembers, so the order is not known for {}",
                names(forgotten)
            ),
        );
    }
    let unjudged: Vec<_> = of_messages().filter(|r| r.order_judged == 0).collect();
    if !unjudged.is_empty() {
        return make(
            Status::Unknown,
            format!("no message could be judged for {}", names(unjudged)),
        );
    }
    let judged: u64 = rows.iter().map(|r| r.order_judged).sum();
    if judged == 0 {
        return make(
            Status::Unknown,
            "no message of a real-time callback was judged".to_string(),
        );
    }
    let left: u64 = rows.iter().map(|r| r.order_unjudged).sum();
    make(
        Status::Held,
        format!(
            "{judged} messages were taken in the order their senders sent them; {left} could not \
             be judged"
        ),
    )
}

/// One Health issue per premise not held.
pub fn conditions(premises: &[Premise]) -> Vec<Condition> {
    premises
        .iter()
        .filter(|p| p.status != Status::Held)
        .map(|p| {
            let (kind, severity, verb) = match p.status {
                Status::Failed => ("premise_failed", Severity::Warning, "does not hold"),
                _ => ("premise_unknown", Severity::Info, "is not shown"),
            };
            let effect = if p.premise == MESSAGE_ORDER {
                "Response times that count runs one by one are not backed by this run"
            } else {
                "A bound `check --explain` calls proved is only bounded for this run"
            };
            Condition {
                key: format!("{kind}:{}", p.premise),
                kind,
                severity,
                subject: Subject {
                    kind: "host",
                    name: "host".to_string(),
                },
                title: format!(
                    "a premise of the response times {verb} on this run: {}",
                    p.premise
                ),
                detail: format!(
                    "{}. {effect} (`check --explain --against` names it)",
                    p.detail
                ),
                link: None,
            }
        })
        .collect()
}

/// Write `premises.json`: best effort, as the other files of a run.
pub fn write(log_dir: &Path, start_unix_ms: u64, end_unix_ms: u64, premises: &[Premise]) {
    let file = File {
        format: FORMAT,
        run: Window {
            start_unix_ms,
            end_unix_ms,
        },
        premises,
    };
    match serde_json::to_string_pretty(&file) {
        Ok(text) => {
            let path = log_dir.join(FILE_NAME);
            let tmp = log_dir.join(format!("{FILE_NAME}.tmp"));
            if std::fs::write(&tmp, text).is_ok() {
                let _ = std::fs::rename(&tmp, &path);
            }
        }
        Err(e) => tracing::debug!("could not write {FILE_NAME}: {e}"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn host(release: &str, runtime: i64) -> HostReads {
        HostReads {
            kernel_release: Some(release.into()),
            rt_runtime_us: Some(runtime),
            rt_period_us: Some(1_000_000),
        }
    }

    fn row(node: &str, runs: u64, blocked: Option<u64>) -> CallbackUse {
        CallbackUse {
            node: node.into(),
            callback: "timer".into(),
            runs,
            blocked,
            ..Default::default()
        }
    }

    fn status(p: &[Premise], name: &str) -> Status {
        p.iter().find(|p| p.premise == name).unwrap().status
    }

    #[test]
    fn each_premise_is_held_only_where_something_shows_it() {
        let nodes = vec!["/lidar".to_string()];
        let ok = judge(
            &[],
            1,
            Some(&host("6.8.0-rt", -1)),
            &[
                row("/lidar", 10, Some(0)),
                CallbackUse {
                    callback: "message on /scan".into(),
                    order_judged: 10,
                    ..row("/lidar", 10, Some(0))
                },
            ],
            Some(&nodes),
        );
        assert!(ok.iter().all(|p| p.status == Status::Held), "{ok:?}");
        assert!(conditions(&ok).is_empty());

        // Nothing read: every premise unknown, none held.
        let none = judge(&[], 0, None, &[], None);
        assert!(none.iter().all(|p| p.status == Status::Unknown), "{none:?}");
        assert_eq!(conditions(&none).len(), 5);

        // Throttling: on, the fair server, and a runtime of the whole period.
        let on = |h: HostReads| status(&judge(&[], 1, Some(&h), &[], None), "throttling");
        assert_eq!(on(host("6.8.0-rt", 950_000)), Status::Failed);
        assert_eq!(on(host("6.12.3-rt", -1)), Status::Failed);
        assert_eq!(on(host("6.8.0-rt", 1_000_000)), Status::Held);
        assert_eq!(
            on(HostReads {
                kernel_release: Some("6.8.0".into()),
                ..Default::default()
            }),
            Status::Unknown
        );

        // Suspension: a blocked run fails it; a node with no run, or several
        // threads, leaves it unknown.
        let s =
            |rows: &[CallbackUse]| status(&judge(&[], 1, None, rows, Some(&nodes)), "suspension");
        assert_eq!(s(&[row("/lidar", 10, Some(2))]), Status::Failed);
        assert_eq!(s(&[row("/lidar", 10, None)]), Status::Unknown);
        assert_eq!(s(&[]), Status::Unknown);
        assert_eq!(s(&[row("/lidar", 0, Some(0))]), Status::Unknown);
        // Wake-ups with nothing to run say nothing of a callback, either way.
        let mut nothing = row("/lidar", 5, None);
        nothing.callback = crate::interception::jobs::NOTHING.into();
        assert_eq!(s(std::slice::from_ref(&nothing)), Status::Unknown);
        assert_eq!(s(&[nothing, row("/lidar", 10, Some(0))]), Status::Held);

        // Several messages in a run fail their own premise only.
        let mut twice = row("/lidar", 10, Some(0));
        twice.sent_several = vec![crate::interception::jobs::SentSeveral {
            topic: "/scan".into(),
            runs: 1,
            most: 2,
        }];
        let p = judge(&[], 1, None, &[twice], Some(&nodes));
        assert_eq!(status(&p, "single_publish"), Status::Failed);
        assert_eq!(status(&p, "suspension"), Status::Held);
        let p = judge(&[], 1, None, &[row("/lidar", 0, Some(0))], Some(&nodes));
        assert_eq!(status(&p, "single_publish"), Status::Unknown);

        // The order of messages: judged, out of order, lost, and never judged.
        let took = |judged, out, lost| CallbackUse {
            callback: "message on /scan".into(),
            order_judged: judged,
            out_of_order: out,
            order_unjudged: 1,
            order_lost: lost,
            ..row("/lidar", 10, Some(0))
        };
        for (row, want) in [
            (took(9, 0, false), Status::Held),
            (took(9, 1, false), Status::Failed),
            (took(0, 0, true), Status::Unknown),
            // By number, some are known all the same.
            (took(9, 0, true), Status::Unknown),
            (took(0, 0, false), Status::Unknown),
            (
                CallbackUse {
                    order_forgotten: 1,
                    ..took(9, 0, false)
                },
                Status::Unknown,
            ),
        ] {
            let p = judge(&[], 1, None, std::slice::from_ref(&row), Some(&nodes));
            assert_eq!(status(&p, "message_order"), want, "{row:?}");
            assert_eq!(status(&p, "suspension"), Status::Held);
        }
        // Timers only.
        let p = judge(&[], 1, None, &[row("/lidar", 10, Some(0))], Some(&nodes));
        assert_eq!(status(&p, "message_order"), Status::Unknown);

        // A process that lost its schedule.
        let lost = Finding {
            member: "lidar".into(),
            pid: 7,
            task_name: "lidar".into(),
            was_held: true,
            deviations: vec![],
            overtakes: vec![],
        };
        let p = judge(&[lost], 1, None, &[], None);
        assert_eq!(status(&p, "priorities"), Status::Failed);
        assert!(
            conditions(&p)
                .iter()
                .any(|c| c.key == "premise_failed:priorities")
        );
    }
}
