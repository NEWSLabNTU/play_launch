//! The host, read again while the run goes (#235).
//!
//! The host model is read at launch, and what it found then is the `rt_host`
//! issue. A host can change after that: a governor set back to `powersave`,
//! real-time throttling turned on, an interrupt moved onto a real-time CPU,
//! swap turned on. Each read here is compared with the launch read, and each
//! premise that is weaker now than it was then is a `rt_host_changed` issue,
//! open for as long as the change lasts. The throttling reads also go to the
//! proof's premises (`sched_audit::note_host_reads`), which keep the worst
//! read of the run.
//!
//! A CPU partition that stops holding is `rt_partition_lost`
//! (`execution::partition`), read every audit; it is not repeated here.

use super::{Condition, Severity, Subject};
use crate::{
    execution::{
        host_model::{self, HostModel, Weakness},
        sched_audit::{self, HostContext},
    },
    health::premises::HostReads,
};

/// One read of the host, against the launch read's context.
#[derive(Debug, Clone)]
pub struct Reread {
    pub weaknesses: Vec<Weakness>,
    pub reads: HostReads,
}

/// Read the host again, on a run with a real-time plan; `None` otherwise.
/// Reads `/proc` and `/sys`, so call it on a blocking thread.
pub fn reread() -> Option<Reread> {
    let context = sched_audit::host_context()?;
    let read = of(&host_model::probe(), &context);
    sched_audit::note_host_reads(read.reads.clone());
    Some(read)
}

fn of(host: &HostModel, context: &HostContext) -> Reread {
    Reread {
        weaknesses: host.weaknesses(context.cpus.as_ref(), context.locked),
        reads: HostReads::of(host),
    }
}

/// One issue per premise weaker now than at launch.
pub fn changes(
    launch: &[Weakness],
    launch_reads: Option<&HostReads>,
    now: &Reread,
) -> Vec<Condition> {
    let mut out: Vec<Condition> = now
        .weaknesses
        .iter()
        .filter(|w| !launch.contains(w))
        .map(|w| {
            let before = launch.iter().find(|l| l.premise == w.premise).map_or_else(
                || "At launch it held".to_string(),
                |l| format!("At launch: {}", l.text),
            );
            changed(w.premise, format!("{}. {before}", w.text))
        })
        .collect();
    if let Some(before) = launch_reads
        && now.reads.worse_than(before)
    {
        let value = |v: Option<i64>| v.map_or("unreadable".to_string(), |v| v.to_string());
        out.push(changed(
            "throttling",
            format!(
                "sched_rt_runtime_us is {} of {} now, {} of {} at launch, so a budget can limit \
                 real-time work",
                value(now.reads.rt_runtime_us),
                value(now.reads.rt_period_us),
                value(before.rt_runtime_us),
                value(before.rt_period_us),
            ),
        ));
    }
    out
}

fn changed(premise: &str, detail: String) -> Condition {
    Condition {
        key: format!("rt_host_changed:{premise}"),
        kind: "rt_host_changed",
        severity: Severity::Warning,
        subject: Subject {
            kind: "host",
            name: "host".to_string(),
        },
        title: format!("the host changed during the run: {premise}"),
        detail: format!(
            "{detail}. A response time `check --explain` gave for this host does not hold \
             while this lasts"
        ),
        link: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    const CPU: &str = "sys/devices/system/cpu";

    fn write(root: &std::path::Path, files: &[(&str, &str)]) {
        for (path, text) in files {
            let p = root.join(path);
            std::fs::create_dir_all(p.parent().unwrap()).unwrap();
            std::fs::write(p, text).unwrap();
        }
    }

    fn context() -> HostContext {
        HostContext {
            cpus: Some(BTreeSet::from([1])),
            locked: true,
            reads: None,
        }
    }

    fn kinds(c: &[Condition]) -> Vec<&str> {
        c.iter().map(|c| c.key.as_str()).collect()
    }

    #[test]
    fn a_host_change_during_the_run_is_reported() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        let online = format!("{CPU}/online");
        let gov0 = format!("{CPU}/cpu0/cpufreq/scaling_governor");
        let gov1 = format!("{CPU}/cpu1/cpufreq/scaling_governor");
        let tuned = [
            ("sys/kernel/realtime", "1\n"),
            ("proc/sys/kernel/osrelease", "6.8.1-rt\n"),
            ("proc/sys/kernel/sched_rt_runtime_us", "-1\n"),
            ("proc/sys/kernel/sched_rt_period_us", "1000000\n"),
            (online.as_str(), "0-1\n"),
            (gov0.as_str(), "performance\n"),
            (gov1.as_str(), "performance\n"),
        ];
        write(root, &tuned);
        let launch = of(&host_model::read(root), &context());
        let launch_weak = launch.weaknesses.clone();

        // Negative control: the same host read again changes nothing.
        let again = of(&host_model::read(root), &context());
        assert!(changes(&launch_weak, Some(&launch.reads), &again).is_empty());

        // The real-time CPU's governor and the throttle change.
        write(
            root,
            &[
                (gov1.as_str(), "powersave\n"),
                ("proc/sys/kernel/sched_rt_runtime_us", "950000\n"),
            ],
        );
        let now = of(&host_model::read(root), &context());
        let found = changes(&launch_weak, Some(&launch.reads), &now);
        assert_eq!(
            kinds(&found),
            ["rt_host_changed:frequency", "rt_host_changed:throttling"]
        );
        assert!(
            found[0].detail.contains("powersave on CPU 1"),
            "{}",
            found[0].detail
        );
        assert!(found[0].detail.contains("At launch it held"));
        assert!(
            found[1]
                .detail
                .contains("950000 of 1000000 now, -1 of 1000000")
        );

        // A governor change on a CPU no real-time work uses is not one.
        write(
            root,
            &[
                (gov1.as_str(), "performance\n"),
                (gov0.as_str(), "powersave\n"),
                ("proc/sys/kernel/sched_rt_runtime_us", "-1\n"),
            ],
        );
        let elsewhere = of(&host_model::read(root), &context());
        assert!(changes(&launch_weak, Some(&launch.reads), &elsewhere).is_empty());
    }

    #[test]
    fn the_premises_keep_the_worst_throttling_read() {
        let off = HostReads {
            kernel_release: Some("6.8.1".into()),
            rt_runtime_us: Some(-1),
            rt_period_us: Some(1_000_000),
        };
        let on = HostReads {
            rt_runtime_us: Some(950_000),
            ..off.clone()
        };
        assert!(on.worse_than(&off));
        assert!(!off.worse_than(&on));
        assert!(!off.worse_than(&off));
    }
}
