//! Best-effort threads kept from running by real-time work (#257, ledger
//! row P13).
//!
//! On a run with a real-time plan, every audit the Health task reads each
//! best-effort member's threads' `/proc/<pid>/task/<tid>/schedstat`: the time
//! a thread ran and the time it waited runnable, in nanoseconds. A thread that
//! waited runnable for most of the window and ran almost none of it was
//! starved: something of higher priority held its CPU. With the real-time
//! throttle on, a best-effort thread on a CPU real-time work fills still gets
//! the rest of each period (5% by default), which is not starvation by this
//! test; with it off, it gets nothing.
//!
//! The kernel offers no counter of throttling (only a log line), and the CPU
//! watch counts real-time threads, so this file read is the run-time half.

use super::{Condition, Severity, Subject};
use crate::execution::cpuset::parse_cpu_list;
use std::{
    collections::{BTreeSet, HashMap},
    path::Path,
    time::Duration,
};

/// Waited runnable for at least this share of the window...
const WAITED: f64 = 0.9;
/// ...and ran for at most this share of it.
const RAN: f64 = 0.01;

/// A thread's run and wait time, in nanoseconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sample {
    pub run_ns: u64,
    pub wait_ns: u64,
}

/// `<run ns> <wait ns> <slices>`.
pub fn parse(text: &str) -> Option<Sample> {
    let mut words = text.split_whitespace();
    Some(Sample {
        run_ns: words.next()?.parse().ok()?,
        wait_ns: words.next()?.parse().ok()?,
    })
}

/// Whether a thread that went from `before` to `after` over `window` was
/// starved.
pub fn starved(before: Sample, after: Sample, window: Duration) -> bool {
    let w = window.as_nanos() as f64;
    if w <= 0.0 {
        return false;
    }
    let waited = after.wait_ns.saturating_sub(before.wait_ns) as f64;
    let ran = after.run_ns.saturating_sub(before.run_ns) as f64;
    waited >= WAITED * w && ran <= RAN * w
}

/// A starved thread, for its member's issue.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Starved {
    pub member: String,
    pub pid: u32,
    pub tid: u32,
    pub thread: String,
}

/// What one audit read.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct Read {
    pub starved: Vec<Starved>,
    /// Processes judged: best-effort members that may run on a real-time CPU.
    pub processes: usize,
    pub threads: usize,
    /// Why the threads' wait time could not be read, when it could not: the
    /// monitor is not running, which is not "no starvation".
    pub unwatched: Option<String>,
}

/// The last sample of each (pid, tid).
#[derive(Debug, Default)]
pub struct Watch {
    last: HashMap<(u32, u32), Sample>,
}

/// Whether the process may run on one of `cpus` (`None`: real-time work is
/// confined to no CPUs, so every CPU is one).
fn may_share(proc: &Path, pid: u32, cpus: Option<&BTreeSet<u32>>) -> bool {
    let Some(cpus) = cpus else { return true };
    let Ok(status) = std::fs::read_to_string(proc.join(format!("{pid}/status"))) else {
        return false;
    };
    status
        .lines()
        .find_map(|l| l.strip_prefix("Cpus_allowed_list:"))
        .and_then(|l| parse_cpu_list(l.trim()))
        .is_none_or(|own| own.iter().any(|c| cpus.contains(c)))
}

impl Watch {
    /// Read the threads of each best-effort member process under `proc` that
    /// may run on a real-time CPU, against the last read `window` ago. A
    /// thread first seen now is only recorded.
    pub fn sample<'a>(
        &mut self,
        proc: &Path,
        members: impl IntoIterator<Item = (&'a str, u32)>,
        real_time_cpus: Option<&BTreeSet<u32>>,
        window: Duration,
    ) -> Read {
        let mut next = HashMap::new();
        let mut read = Read::default();
        let (mut unreadable, mut ran, mut waited) = (0usize, 0u64, 0u64);
        for (member, pid) in members {
            if !may_share(proc, pid, real_time_cpus) {
                continue;
            }
            let Ok(tasks) = std::fs::read_dir(proc.join(format!("{pid}/task"))) else {
                continue;
            };
            read.processes += 1;
            for task in tasks.flatten() {
                let Some(tid) = task.file_name().to_str().and_then(|t| t.parse().ok()) else {
                    continue;
                };
                let Some(now) = std::fs::read_to_string(task.path().join("schedstat"))
                    .ok()
                    .as_deref()
                    .and_then(parse)
                else {
                    unreadable += 1;
                    continue;
                };
                read.threads += 1;
                if let Some(&before) = self.last.get(&(pid, tid)) {
                    ran += now.run_ns.saturating_sub(before.run_ns);
                    waited += now.wait_ns.saturating_sub(before.wait_ns);
                    if starved(before, now, window) {
                        let thread = std::fs::read_to_string(task.path().join("comm"))
                            .map(|c| c.trim().to_string())
                            .unwrap_or_default();
                        read.starved.push(Starved {
                            member: member.to_string(),
                            pid,
                            tid,
                            thread,
                        });
                    }
                }
                next.insert((pid, tid), now);
            }
        }
        if read.threads == 0 && unreadable > 0 {
            read.unwatched = Some(format!(
                "/proc/<pid>/task/<tid>/schedstat could not be read for {unreadable} thread(s); \
                 the kernel may lack CONFIG_SCHED_INFO"
            ));
        } else if ran > 0 && waited == 0 && !self.last.is_empty() {
            // Threads that ran and never once waited: the wait time is not
            // kept, and reads as zero.
            read.unwatched = Some(
                "every thread's wait time in schedstat reads 0 while they ran, so the kernel \
                 does not keep it"
                    .to_string(),
            );
        }
        self.last = next;
        read
    }
}

/// The monitor could not read what it needs.
pub fn unwatched_condition(why: &str) -> Condition {
    Condition {
        key: "be_starvation_unwatched".to_string(),
        kind: "be_starvation_unwatched",
        severity: Severity::Info,
        subject: Subject {
            kind: "host",
            name: "host".to_string(),
        },
        title: "best-effort starvation is not watched on this run".to_string(),
        detail: format!("{why}. No `be_starved` issue here does not mean none was starved"),
        link: None,
    }
}

/// One issue per member with a starved thread.
pub fn conditions(found: &[Starved], window: Duration) -> Vec<Condition> {
    let mut by_member: Vec<(&str, u32, Vec<String>)> = Vec::new();
    for s in found {
        let name = if s.thread.is_empty() {
            s.tid.to_string()
        } else {
            format!("{} ({})", s.thread, s.tid)
        };
        match by_member.iter_mut().find(|(m, _, _)| *m == s.member) {
            Some((_, _, threads)) => threads.push(name),
            None => by_member.push((&s.member, s.pid, vec![name])),
        }
    }
    by_member
        .into_iter()
        .map(|(member, pid, threads)| Condition {
            key: format!("be_starved:{member}"),
            kind: "be_starved",
            severity: Severity::Warning,
            subject: Subject {
                kind: "member",
                name: member.to_string(),
            },
            title: format!(
                "a best-effort node was kept from running for {} s",
                window.as_secs()
            ),
            detail: format!(
                "pid {pid}: thread{} {} waited to run for at least {:.0}% of the last {} s and \
                 ran for at most {:.0}% of it. Real-time work holds its CPU: give the real-time \
                 nodes CPUs of their own, or turn the real-time throttle on \
                 (sched_rt_runtime_us)",
                if threads.len() == 1 { "" } else { "s" },
                threads.join(", "),
                WAITED * 100.0,
                window.as_secs(),
                RAN * 100.0,
            ),
            link: None,
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const W: Duration = Duration::from_secs(5);

    fn write(root: &Path, pid: u32, tid: u32, run: u64, wait: u64) {
        let dir = root.join(format!("{pid}/task/{tid}"));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("schedstat"), format!("{run} {wait} 7\n")).unwrap();
        std::fs::write(dir.join("comm"), "worker\n").unwrap();
    }

    #[test]
    fn a_thread_that_waited_and_did_not_run_is_starved() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        let mut watch = Watch::default();
        write(root, 10, 10, 1_000, 0);
        write(root, 10, 11, 1_000, 0);
        assert!(
            watch
                .sample(root, [("/be", 10)], None, W)
                .starved
                .is_empty(),
            "first read"
        );

        // Thread 11 waited 4.8 s and ran 10 ms; thread 10 ran 4 s.
        write(root, 10, 10, 4_000_001_000, 100_000_000);
        write(root, 10, 11, 10_001_000, 4_800_000_000);
        let found = watch.sample(root, [("/be", 10)], None, W).starved;
        assert_eq!(found.len(), 1);
        assert_eq!((found[0].tid, found[0].thread.as_str()), (11, "worker"));
        let c = conditions(&found, W);
        assert_eq!(c[0].key, "be_starved:/be");
        assert!(c[0].detail.contains("worker (11)"), "{}", c[0].detail);

        // Negative control: throttled to 5%, it ran 250 ms of the window.
        write(root, 10, 11, 260_001_000, 9_550_000_000);
        assert!(
            watch
                .sample(root, [("/be", 10)], None, W)
                .starved
                .is_empty()
        );
        // Nor is an idle thread, which waits for nothing.
        assert!(
            watch
                .sample(root, [("/be", 10)], None, W)
                .starved
                .is_empty()
        );
    }

    #[test]
    fn a_member_off_the_real_time_cpus_is_not_read_and_missing_is_not_zero() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        write(root, 10, 10, 1_000, 0);
        std::fs::write(root.join("10/status"), "Cpus_allowed_list:\t0-1\n").unwrap();
        let mut watch = Watch::default();
        let rt = BTreeSet::from([2, 3]);
        let read = watch.sample(root, [("/be", 10)], Some(&rt), W);
        assert_eq!((read.processes, read.threads), (0, 0));
        assert_eq!(read.unwatched, None);
        let rt = BTreeSet::from([1]);
        assert_eq!(watch.sample(root, [("/be", 10)], Some(&rt), W).processes, 1);

        // No schedstat: the monitor says it is not running.
        std::fs::remove_file(root.join("10/task/10/schedstat")).unwrap();
        let read = watch.sample(root, [("/be", 10)], None, W);
        assert!(read.unwatched.unwrap().contains("CONFIG_SCHED_INFO"));

        // A wait time that stays 0 while the thread runs is not kept either.
        write(root, 10, 10, 1_000, 0);
        watch.sample(root, [("/be", 10)], None, W);
        write(root, 10, 10, 2_000_000_000, 0);
        assert!(
            watch
                .sample(root, [("/be", 10)], None, W)
                .unwatched
                .is_some()
        );
    }

    /// The cost of one audit's read, measured over every process on this
    /// host: `cargo test -p play_launch starvation_cost -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn starvation_cost_over_every_process_on_this_host() {
        let pids: Vec<u32> = std::fs::read_dir("/proc")
            .unwrap()
            .flatten()
            .filter_map(|e| e.file_name().to_str()?.parse().ok())
            .collect();
        let members: Vec<(String, u32)> = pids.iter().map(|p| (p.to_string(), *p)).collect();
        let mut watch = Watch::default();
        let cpu = || {
            let mut t = libc::timespec {
                tv_sec: 0,
                tv_nsec: 0,
            };
            unsafe { libc::clock_gettime(libc::CLOCK_THREAD_CPUTIME_ID, &mut t) };
            t.tv_sec as u64 * 1_000_000_000 + t.tv_nsec as u64
        };
        let rt = BTreeSet::from([0]);
        for cpus in [None, Some(&rt)] {
            watch.sample(
                Path::new("/proc"),
                members.iter().map(|(m, p)| (m.as_str(), *p)),
                cpus,
                W,
            );
            let start = cpu();
            let read = watch.sample(
                Path::new("/proc"),
                members.iter().map(|(m, p)| (m.as_str(), *p)),
                cpus,
                W,
            );
            let ns = cpu() - start;
            eprintln!(
                "real-time CPUs {cpus:?}: {} processes, {} threads read, {:.2} ms CPU, {:.1} us a thread",
                read.processes,
                read.threads,
                ns as f64 / 1e6,
                ns as f64 / 1e3 / read.threads.max(1) as f64
            );
        }
    }

    #[test]
    fn this_kernel_s_schedstat_reads() {
        let text = std::fs::read_to_string("/proc/self/schedstat").unwrap();
        assert!(parse(&text).is_some(), "{text}");
    }
}
