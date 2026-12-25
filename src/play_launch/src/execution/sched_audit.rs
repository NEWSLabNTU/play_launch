//! Does the kernel still hold the schedule the plan gave each process?
//!
//! `apply_sched` is the one place a schedule is applied. It enters every
//! process here, and the Health task compares each one with the kernel every
//! [`AUDIT_PERIOD`]. The comparison reads `sched_getattr(2)`, so it does not
//! rest on what the helper reported, and it needs no privilege.
//!
//! What it finds: an apply that failed, a thread that changed its own policy,
//! another program that changed it, a CPU set the kernel narrowed (a cpuset, an
//! offline CPU), and a thread that did not inherit its creator's policy.

use super::{host_model::Weakness, memory_lock, thread_record::Process};
use crate::{
    health::premises::HostReads,
    sched::{AppliedTask, CpuSet, Deviation, Shift, deviations, proc_start_time, urgency},
};
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::Mutex,
    time::{Duration, Instant},
};

/// How often every planned process is compared, and so the longest a change
/// goes unreported, plus the time the Health task itself is delayed.
pub const AUDIT_PERIOD: Duration = Duration::from_secs(5);

/// A process the plan gave a schedule.
#[derive(Debug, Clone)]
struct Planned {
    member: String,
    task: AppliedTask,
    /// Tells this process from a later one with the same pid.
    start_time: u64,
    /// The kernel has held the plan at least once.
    held: bool,
    since: Instant,
    memory: Memory,
}

/// How long after a process starts its disk faults count: until then it is
/// loading its libraries.
const STARTUP: Duration = Duration::from_secs(60);
/// How long a burst of disk faults stays reported.
const FAULT_SHOWN: Duration = Duration::from_secs(60);

/// What the audit remembers about a process's memory.
#[derive(Debug, Clone, Default)]
struct Memory {
    /// Sweeps in a row that found no lock.
    unlocked: u32,
    /// The disk-fault count at the last sweep.
    faults: Option<u64>,
    /// Faults since startup ended, and when the last ones came.
    late: u64,
    last: Option<Duration>,
}

impl Memory {
    /// One sweep at `age`; returns what to report.
    fn observe(
        &mut self,
        age: Duration,
        expect_lock: bool,
        locked: Option<u64>,
        faults: Option<u64>,
    ) -> Option<MemoryProblem> {
        // Twice, since the first can fall before the node's own code ran.
        self.unlocked = if expect_lock && locked == Some(0) {
            self.unlocked + 1
        } else {
            0
        };
        if let (Some(before), Some(now)) = (self.faults, faults)
            && age >= STARTUP
            && now > before
        {
            self.late += now - before;
            self.last = Some(age);
        }
        self.faults = faults.or(self.faults);
        if self.unlocked >= 2 {
            return Some(MemoryProblem::NotLocked);
        }
        self.last
            .filter(|&t| age.saturating_sub(t) < FAULT_SHOWN)
            .map(|_| MemoryProblem::DiskFaults(self.late))
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MemoryProblem {
    /// The run locks real-time nodes and this one is not.
    NotLocked,
    /// Page faults that waited for the disk, since startup ended.
    DiskFaults(u64),
}

/// A real-time process and what is wrong with its memory.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MemoryFinding {
    pub member: String,
    pub pid: u32,
    pub problem: MemoryProblem,
}

static HOST: Mutex<Vec<Weakness>> = Mutex::new(Vec::new());

/// What the host probe found at launch, for the Health page.
pub fn set_host_weaknesses(w: Vec<Weakness>) {
    *HOST.lock().unwrap() = w;
}

pub fn host_weaknesses() -> Vec<Weakness> {
    HOST.lock().unwrap().clone()
}

static HOST_READS: Mutex<Option<HostReads>> = Mutex::new(None);

/// What the host probe read of real-time throttling, for the premises.
pub fn set_host_reads(r: HostReads) {
    *HOST_READS.lock().unwrap() = Some(r);
}

/// `None` until a run with a real-time plan read the host.
pub fn host_reads() -> Option<HostReads> {
    HOST_READS.lock().unwrap().clone()
}

/// A read of the host during the run, kept where it leaves the throttling
/// premise worse off than every read before it, so a budget that engaged for
/// a while is not forgotten when it is taken away again.
pub fn note_host_reads(r: HostReads) {
    let mut kept = HOST_READS.lock().unwrap();
    if kept.as_ref().is_none_or(|k| r.worse_than(k)) {
        *kept = Some(r);
    }
}

/// What the host is read against during the run: the real-time CPUs and
/// whether their memory is locked, as at launch.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HostContext {
    pub cpus: Option<BTreeSet<u32>>,
    pub locked: bool,
    /// The throttling reads at launch, for a change to name.
    pub reads: Option<HostReads>,
}

static HOST_CONTEXT: Mutex<Option<HostContext>> = Mutex::new(None);

/// Set at launch, after the first read, on a run with a real-time plan.
pub fn set_host_context(cpus: Option<BTreeSet<u32>>, locked: bool) {
    let reads = host_reads();
    *HOST_CONTEXT.lock().unwrap() = Some(HostContext {
        cpus,
        locked,
        reads,
    });
}

/// `None` on a run with no real-time plan, which reads no host.
pub fn host_context() -> Option<HostContext> {
    HOST_CONTEXT.lock().unwrap().clone()
}

/// Every process given a schedule, by pid.
#[derive(Debug, Default)]
pub struct Audit {
    planned: BTreeMap<u32, Planned>,
}

/// One process whose threads differ from the plan.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Finding {
    pub member: String,
    pub pid: u32,
    pub task_name: String,
    /// False when the plan was never in effect: the apply failed.
    pub was_held: bool,
    pub deviations: Vec<Deviation>,
    /// The other real-time members that a raised thread now runs before or
    /// beside, though the plan puts it below them on a CPU they share.
    pub overtakes: Vec<String>,
}

static AUDIT: Mutex<Audit> = Mutex::new(Audit {
    planned: BTreeMap::new(),
});

/// Enter `pid`, whether or not applying its schedule succeeded.
pub fn register(member: &str, pid: u32, task: &AppliedTask, held: bool) {
    // Already gone: nothing to compare.
    if let Some(start_time) = proc_start_time(pid) {
        AUDIT.lock().unwrap().planned.insert(
            pid,
            Planned {
                member: member.to_string(),
                task: task.clone(),
                start_time,
                held,
                since: Instant::now(),
                memory: Memory::default(),
            },
        );
    }
}

/// The real-time processes entered so far that still run.
pub fn real_time_processes() -> Vec<u32> {
    let audit = AUDIT.lock().unwrap();
    audit
        .planned
        .iter()
        .filter(|(pid, p)| {
            p.task.policy.is_real_time() && proc_start_time(**pid) == Some(p.start_time)
        })
        .map(|(&pid, _)| pid)
        .collect()
}

/// Compare every process entered so far.
pub fn sweep() -> Vec<Finding> {
    AUDIT.lock().unwrap().sweep()
}

/// The threads of every process entered so far that still runs, by member.
pub fn threads() -> BTreeMap<String, Process> {
    let audit = AUDIT.lock().unwrap();
    audit
        .planned
        .iter()
        .filter(|(pid, p)| proc_start_time(**pid) == Some(p.start_time))
        .filter_map(|(&pid, p)| Some((p.member.clone(), Process::read(pid, &p.task)?)))
        .collect()
}

/// Look at the memory of every real-time process entered so far.
pub fn sweep_memory() -> Vec<MemoryFinding> {
    let mut audit = AUDIT.lock().unwrap();
    let expect = memory_lock::enabled();
    audit
        .planned
        .iter_mut()
        .filter(|(_, p)| p.task.policy.is_real_time())
        .filter_map(|(&pid, p)| {
            let problem = p.memory.observe(
                p.since.elapsed(),
                expect,
                memory_lock::locked_bytes(pid),
                memory_lock::disk_faults(pid),
            )?;
            Some(MemoryFinding {
                member: p.member.clone(),
                pid,
                problem,
            })
        })
        .collect()
}

impl Audit {
    fn sweep(&mut self) -> Vec<Finding> {
        self.planned
            .retain(|&pid, p| proc_start_time(pid) == Some(p.start_time));
        let mut found = Vec::new();
        let others: Vec<(String, i32, Option<CpuSet>)> = self
            .planned
            .values()
            .filter(|p| p.task.policy.is_real_time())
            .map(|p| {
                let level = urgency(p.task.policy, p.task.priority);
                (p.member.clone(), level, p.task.cpus.clone())
            })
            .collect();
        for (&pid, p) in &mut self.planned {
            let deviations = deviations(pid, &p.task);
            if deviations.is_empty() {
                p.held = true;
                continue;
            }
            let overtaken = |level: i32| {
                deviations.iter().any(|d| {
                    matches!(d.shift, Some(Shift::Raised { from, to }) if (from + 1..=to).contains(&level))
                })
            };
            let overtakes = others
                .iter()
                .filter(|(member, level, cpus)| {
                    *member != p.member && overtaken(*level) && share_a_cpu(cpus, &p.task.cpus)
                })
                .map(|(member, ..)| member.clone())
                .collect();
            found.push(Finding {
                overtakes,
                member: p.member.clone(),
                pid,
                task_name: p.task.task_name.clone(),
                was_held: p.held,
                deviations,
            });
        }
        found
    }
}

/// Whether two tasks may meet on a CPU; one without a set runs on any.
fn share_a_cpu(a: &Option<CpuSet>, b: &Option<CpuSet>) -> bool {
    match (a, b) {
        (Some(a), Some(b)) => a.iter().any(|c| b.iter().any(|d| c == d)),
        _ => true,
    }
}

/// The threads, the first few by name.
pub fn describe(deviations: &[Deviation]) -> String {
    const SHOWN: usize = 3;
    let mut text = deviations
        .iter()
        .take(SHOWN)
        .map(ToString::to_string)
        .collect::<Vec<_>>()
        .join("; ");
    if deviations.len() > SHOWN {
        text.push_str(&format!("; and {} more", deviations.len() - SHOWN));
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disk_faults_count_only_after_startup_and_a_lock_is_expected_twice() {
        let s = Duration::from_secs;
        let mut m = Memory::default();
        assert_eq!(m.observe(s(5), false, Some(0), Some(100)), None);
        assert_eq!(m.observe(s(55), false, Some(0), Some(900)), None);
        assert_eq!(m.observe(s(65), false, Some(0), Some(900)), None);
        let faults = |n| Some(MemoryProblem::DiskFaults(n));
        assert_eq!(m.observe(s(70), false, Some(0), Some(903)), faults(3));
        assert_eq!(m.observe(s(100), false, Some(0), Some(903)), faults(3));
        assert_eq!(m.observe(s(130), false, Some(0), Some(903)), None);

        let mut m = Memory::default();
        assert_eq!(m.observe(s(0), true, Some(0), Some(0)), None);
        assert_eq!(
            m.observe(s(5), true, Some(0), Some(0)),
            Some(MemoryProblem::NotLocked)
        );
        assert_eq!(m.observe(s(10), true, Some(4096), Some(0)), None);
    }
    use crate::{
        health::sched::conditions,
        sched::{SchedPolicy, apply_task},
    };

    fn task(policy: SchedPolicy, nice: i32, cpus: Option<CpuSet>) -> AppliedTask {
        AppliedTask {
            policy,
            priority: 0,
            nice,
            cpus,
            uclamp: None,
            reservation: None,
            task_name: "bg".into(),
        }
    }

    struct Child(std::process::Child);
    impl Drop for Child {
        fn drop(&mut self) {
            let _ = self.0.kill();
            let _ = self.0.wait();
        }
    }
    fn child() -> Child {
        Child(
            std::process::Command::new("sleep")
                .arg("30")
                .spawn()
                .unwrap(),
        )
    }
    fn audit_of(pid: u32, task: &AppliedTask, held: bool) -> Audit {
        let planned = Planned {
            member: "/n".into(),
            task: task.clone(),
            start_time: proc_start_time(pid).unwrap(),
            held,
            since: Instant::now(),
            memory: Memory::default(),
        };
        Audit {
            planned: [(pid, planned)].into(),
        }
    }

    /// SCHED_BATCH at nice 19 needs no privilege, so the whole path runs for an
    /// ordinary user: applied, held, changed behind our back, found.
    #[test]
    fn a_change_after_applying_is_found() {
        let c = child();
        let pid = c.0.id();
        let plan = task(SchedPolicy::Batch, 19, None);
        apply_task(pid, &plan).unwrap();
        let mut audit = audit_of(pid, &plan, false);
        assert_eq!(audit.sweep(), vec![], "held as applied");

        apply_task(pid, &task(SchedPolicy::Idle, 0, None)).unwrap();
        let found = audit.sweep();
        assert_eq!(found.len(), 1);
        assert!(found[0].was_held, "the first sweep saw it held");
        let conds = conditions(&found);
        assert_eq!(conds[0].kind, "sched_changed");
        assert!(
            conds[0].detail.contains("SCHED_IDLE") && conds[0].detail.contains("SCHED_BATCH"),
            "{}",
            conds[0].detail
        );
    }

    #[test]
    fn a_plan_never_in_effect_is_one_issue_for_the_run() {
        let (a, b) = (child(), child());
        let plan = task(SchedPolicy::Batch, 19, None);
        let mut audit = audit_of(a.0.id(), &plan, false);
        audit
            .planned
            .extend(audit_of(b.0.id(), &plan, false).planned);
        let conds = conditions(&audit.sweep());
        assert_eq!(conds.len(), 1, "{conds:?}");
        assert_eq!(conds[0].kind, "sched_not_applied");
        assert!(conds[0].title.starts_with("2 processes"));
    }

    #[test]
    fn a_process_that_ended_is_dropped() {
        let mut c = child();
        let plan = task(SchedPolicy::Batch, 19, None);
        let mut audit = audit_of(c.0.id(), &plan, false);
        c.0.kill().unwrap();
        c.0.wait().unwrap();
        assert_eq!(audit.sweep(), vec![]);
        assert!(audit.planned.is_empty());
    }
}
