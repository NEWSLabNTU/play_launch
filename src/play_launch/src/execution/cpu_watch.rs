//! Threads the plan does not have on the CPUs real-time nodes use (premise N3
//! of `docs/design/linux-guarantee-chain.md`).
//!
//! `play_launch_bpf_helper` counts them at every context switch. This side
//! tells it which processes are planned, reads the totals every
//! [`AUDIT_PERIOD`], names the threads and judges them.

use super::sched_audit::{self, AUDIT_PERIOD};
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet, HashMap},
    path::{Path, PathBuf},
    process::Stdio,
    sync::Mutex,
    time::{Duration, Instant},
};
use tokio::{
    io::{AsyncBufReadExt, AsyncWriteExt, BufReader},
    process::{Child, ChildStdin, ChildStdout, Command},
};
use tracing::{debug, warn};

/// The helper's own file, so the two sides cannot differ.
#[path = "../../../play_launch_bpf_helper/src/protocol.rs"]
mod protocol;
use protocol::{CpuUsage, Reply, Request, ThreadUsage};

pub const HELPER: &str = "play_launch_bpf_helper";
/// What the helper needs, as `setcap` spells it.
pub const CAPS: &str = "cap_bpf,cap_perfmon";
pub const FILE_NAME: &str = "rt_cpus.json";

/// An unplanned real-time thread is reported when one run lasts this long, or
/// it takes this share of a CPU between two readings. The kernel's own threads
/// (`migration/N`) run for some microseconds now and then.
const LONG_RUN: Duration = Duration::from_micros(100);
const SHARE: f64 = 0.01;
/// How long a finding stays reported after its last occurrence.
const SHOWN: Duration = Duration::from_secs(60);
const ANSWER_TIMEOUT: Duration = Duration::from_secs(5);

/// `realtime.watch_cpus` in `--config`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum WatchCpus {
    /// Watch when the helper has its capabilities.
    #[default]
    Auto,
    Off,
}

/// What broke the premise on one CPU.
#[derive(Debug, Clone, PartialEq)]
pub enum Finding {
    /// One process, which can have several such threads.
    Foreign {
        cpu: u32,
        process: u32,
        name: String,
        priority: String,
        /// Share of the CPU between the last two readings.
        share: f64,
        longest: Duration,
    },
    /// Real-time time on the CPU from threads the helper had no room to name,
    /// judged by the same limits as a named one. It may be a node that ran
    /// before its schedule was set and so entered the plan late, which is
    /// why it cannot be told from a foreign process.
    Unnamed {
        cpu: u32,
        share: f64,
        longest: Duration,
    },
    /// The watch was asked for (the helper holds its capabilities) and does
    /// not run: the kernel refused the program, or the helper stopped. A run
    /// that is not watched is never reported as one that found nothing
    /// (play_launch #229).
    NotWatched { why: String },
    /// A planned real-time thread was ready and did not get the CPU, though
    /// nothing more urgent ran.
    Displaced {
        cpu: u32,
        times: u64,
        total: Duration,
    },
}

static FINDINGS: Mutex<Vec<Finding>> = Mutex::new(Vec::new());

/// What the last reading found, for the Health page.
pub fn findings() -> Vec<Finding> {
    FINDINGS.lock().unwrap().clone()
}

struct Helper {
    _child: Child,
    to: ChildStdin,
    from: BufReader<ChildStdout>,
}

impl Helper {
    async fn start(path: &Path, cpus: &BTreeSet<u32>) -> Result<Self, String> {
        let mut child = Command::new(path)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            // Out of the terminal's group: Ctrl-C is for play_launch, and the
            // helper ends when its stdin closes.
            .process_group(0)
            .kill_on_drop(true)
            .spawn()
            .map_err(|e| format!("cannot start {}: {e}", path.display()))?;
        let to = child.stdin.take().expect("piped");
        let from = BufReader::new(child.stdout.take().expect("piped"));
        let mut helper = Self {
            _child: child,
            to,
            from,
        };
        let cpus = cpus.iter().copied().collect();
        match helper.ask(&Request::Start { cpus }).await? {
            Reply::Ready => Ok(helper),
            other => Err(format!("unexpected answer {other:?}")),
        }
    }

    async fn ask(&mut self, request: &Request) -> Result<Reply, String> {
        let mut line = serde_json::to_string(request).map_err(|e| e.to_string())?;
        line.push('\n');
        let exchange = async {
            self.to.write_all(line.as_bytes()).await?;
            self.to.flush().await?;
            let mut answer = String::new();
            self.from.read_line(&mut answer).await?;
            Ok::<_, std::io::Error>(answer)
        };
        let answer = tokio::time::timeout(ANSWER_TIMEOUT, exchange)
            .await
            .map_err(|_| "it does not answer".to_string())?
            .map_err(|e| e.to_string())?;
        if answer.is_empty() {
            return Err("it ended".into());
        }
        match serde_json::from_str(&answer) {
            Ok(Reply::Failed(why)) => Err(why),
            Ok(reply) => Ok(reply),
            Err(e) => Err(format!("unreadable answer: {e}")),
        }
    }
}

/// Where the helper is: `PLAY_LAUNCH_BPF_HELPER`, then beside this program.
pub fn find_helper() -> Option<PathBuf> {
    let beside = std::env::current_exe()
        .ok()
        .and_then(|e| Some(e.parent()?.join(HELPER)));
    [
        std::env::var_os("PLAY_LAUNCH_BPF_HELPER").map(PathBuf::from),
        beside,
    ]
    .into_iter()
    .flatten()
    .find(|p| p.exists())
}

/// Why nothing is watched, and whether it was asked for: the helper holds
/// its capabilities (`play_launch setcap --watch-cpus`), so `auto` meant to
/// watch. One not found, or without them, is the ordinary unwatched state.
pub struct NotStarted {
    pub why: String,
    pub asked: bool,
}

/// Watch `cpus` until play_launch ends. `Err` says why nothing is watched;
/// when it was asked for, the Health page says so too ([`Finding::NotWatched`]).
pub async fn start(cpus: &BTreeSet<u32>, log_dir: PathBuf) -> Result<(), NotStarted> {
    let Some(path) = find_helper() else {
        return Err(NotStarted {
            why: format!("{HELPER} was not found"),
            asked: false,
        });
    };
    let mut helper = match Helper::start(&path, cpus).await {
        Ok(h) => h,
        Err(why) => {
            let asked = has_capabilities(&path);
            if asked {
                *FINDINGS.lock().unwrap() = vec![Finding::NotWatched { why: why.clone() }];
            }
            return Err(NotStarted { why, asked });
        }
    };
    tokio::spawn(async move {
        let mut judge = Judge::default();
        let mut tick = tokio::time::interval(AUDIT_PERIOD);
        loop {
            tick.tick().await;
            let mut planned = sched_audit::real_time_processes();
            // The monitor thread is part of the plan too.
            planned.push(std::process::id());
            let read = Request::Read {
                planned: planned.clone(),
            };
            let usage = match helper.ask(&read).await {
                Ok(Reply::Usage(usage)) => usage,
                other => {
                    let why = match other {
                        Err(e) => e,
                        Ok(r) => format!("unexpected answer {r:?}"),
                    };
                    warn!("The real-time CPUs are no longer watched for unplanned threads: {why}");
                    *FINDINGS.lock().unwrap() = vec![Finding::NotWatched {
                        why: format!("the watch stopped: {why}"),
                    }];
                    return;
                }
            };
            judge.observe(Instant::now(), &planned, usage, &thread_name);
            *FINDINGS.lock().unwrap() = judge.findings(Instant::now());
            let file = log_dir.join(FILE_NAME);
            if let Ok(text) = serde_json::to_string_pretty(&judge.report())
                && let Err(e) = tokio::fs::write(&file, text).await
            {
                debug!("could not write {}: {e}", file.display());
            }
        }
    });
    Ok(())
}

/// Whether the helper's file holds the capabilities it needs, as `getcap`
/// reads them.
fn has_capabilities(path: &Path) -> bool {
    crate::commands::cap_status::getcap_command()
        .arg(path)
        .output()
        .ok()
        .map(|o| String::from_utf8_lossy(&o.stdout).into_owned())
        .is_some_and(|c| CAPS.split(',').all(|cap| c.contains(cap)))
}

/// The thread's name, read without privilege. `None` once it is gone.
fn thread_name(t: &ThreadUsage) -> Option<String> {
    let comm = std::fs::read_to_string(format!("/proc/{}/task/{}/comm", t.process, t.tid)).ok()?;
    Some(comm.trim_end().to_string())
}

/// As `chrt` shows it.
fn priority(kernel: i32) -> String {
    match kernel {
        ..=-1 => "SCHED_DEADLINE".into(),
        p => format!("real-time priority {}", 99 - p),
    }
}

#[derive(Debug, Clone, Serialize)]
struct ReportedCpu {
    cpu: u32,
    unplanned_ordinary_ms: f64,
    planned_displaced: u64,
    planned_displaced_ms: f64,
    unplanned_real_time_unnamed_ms: f64,
    unplanned_real_time_unnamed_longest_us: f64,
    unplanned_real_time: Vec<ReportedThread>,
}

#[derive(Debug, Clone, Serialize)]
struct ReportedThread {
    name: String,
    tid: u32,
    process: u32,
    priority: String,
    runs: u32,
    total_ms: f64,
    longest_us: f64,
}

#[derive(Default)]
struct Judge {
    /// Every process that was in the plan at some reading. One that ended
    /// still has its time in the helper's totals.
    ever_planned: BTreeSet<u32>,
    /// By process and thread, since a thread id is reused.
    names: HashMap<(u32, u32), String>,
    /// The reading before the last, and the last. A process is judged one
    /// reading late, since a node is on the CPU before its schedule, and so its
    /// place in the plan, is set.
    before: Option<(Instant, Vec<CpuUsage>)>,
    last: Option<(Instant, Vec<CpuUsage>)>,
    shown: HashMap<(u32, Shown), (Instant, Finding)>,
    /// What each unplanned thread took, by CPU, process and thread, added up
    /// from reading to reading. The helper gives a slot to another thread
    /// once its process enters the plan or its thread stops running, so its
    /// own totals forget a thread that this keeps.
    totals: BTreeMap<(u32, u32, u32), Total>,
}

/// What a finding on one CPU is about.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum Shown {
    Process(u32),
    Unnamed,
    Displaced,
}

#[derive(Debug, Clone, Default)]
struct Total {
    kernel_priority: i32,
    runs: u32,
    ns: u64,
    longest_ns: u64,
}

/// What `t` took since `old`. A total below the old one is a slot the helper
/// gave back and then to this thread again, counting from zero.
fn since(t: &ThreadUsage, old: Option<&ThreadUsage>) -> (u32, u64) {
    match old {
        Some(o) if t.ns >= o.ns => (t.runs.saturating_sub(o.runs), t.ns - o.ns),
        _ => (t.runs, t.ns),
    }
}

fn previous<'a>(old: &'a CpuUsage, t: &ThreadUsage) -> Option<&'a ThreadUsage> {
    old.real_time
        .iter()
        .find(|o| o.tid == t.tid && o.process == t.process)
}

impl Judge {
    fn observe(
        &mut self,
        now: Instant,
        planned: &[u32],
        usage: Vec<CpuUsage>,
        name: &dyn Fn(&ThreadUsage) -> Option<String>,
    ) {
        self.ever_planned.extend(planned);
        for c in &usage {
            for t in &c.real_time {
                let key = (t.process, t.tid);
                if let std::collections::hash_map::Entry::Vacant(e) = self.names.entry(key)
                    && let Some(n) = name(t)
                {
                    e.insert(n);
                }
            }
        }
        let empty = CpuUsage::default();
        for c in &usage {
            let old = self
                .last
                .as_ref()
                .and_then(|(_, l)| l.iter().find(|o| o.cpu == c.cpu))
                .unwrap_or(&empty);
            for t in &c.real_time {
                let (runs, ns) = since(t, previous(old, t));
                let total = self.totals.entry((c.cpu, t.process, t.tid)).or_default();
                total.kernel_priority = t.kernel_priority;
                total.runs += runs;
                total.ns += ns;
                total.longest_ns = total.longest_ns.max(t.longest_ns);
            }
        }
        if let Some((end, last)) = &self.last {
            let found = self.compare(*end, last);
            for (key, f) in found {
                self.shown.insert(key, (now, f));
            }
        }
        self.before = self.last.take();
        self.last = Some((now, usage));
    }

    /// `last` against the reading before it.
    fn compare(&self, end: Instant, last: &[CpuUsage]) -> Vec<((u32, Shown), Finding)> {
        let empty = CpuUsage::default();
        let mut out = Vec::new();
        for c in last {
            let before = self.before.as_ref();
            let old = before
                .and_then(|(_, b)| b.iter().find(|o| o.cpu == c.cpu))
                .unwrap_or(&empty);
            let window = before
                .map_or(AUDIT_PERIOD, |(start, _)| end.duration_since(*start))
                .as_nanos() as f64;
            // Per process: time taken, longest run, whether that is new.
            let mut foreign: BTreeMap<u32, (u64, u64, bool, i32)> = BTreeMap::new();
            for t in &c.real_time {
                if self.ever_planned.contains(&t.process) {
                    continue;
                }
                let o = previous(old, t);
                let (_, ns) = since(t, o);
                let o_longest = o.filter(|o| t.ns >= o.ns).map_or(0, |o| o.longest_ns);
                let p = foreign
                    .entry(t.process)
                    .or_insert((0, 0, false, t.kernel_priority));
                p.0 += ns;
                p.1 = p.1.max(t.longest_ns);
                p.2 |= t.longest_ns > o_longest && t.longest_ns >= LONG_RUN.as_nanos() as u64;
                p.3 = p.3.min(t.kernel_priority);
            }
            for (process, (ns, longest, long_run, prio)) in foreign {
                let share = ns as f64 / window;
                if share >= SHARE || long_run {
                    out.push((
                        (c.cpu, Shown::Process(process)),
                        Finding::Foreign {
                            cpu: c.cpu,
                            process,
                            name: self.process_name(process),
                            priority: priority(prio),
                            share,
                            longest: Duration::from_nanos(longest),
                        },
                    ));
                }
            }
            // Time no slot could hold: the same limits, with no process to
            // name. Its longest run is a maximum since the start, so a run is
            // new only when that grew.
            let unnamed = c.unnamed_ns.saturating_sub(old.unnamed_ns) as f64 / window;
            let long_run = c.unnamed_longest_ns > old.unnamed_longest_ns
                && c.unnamed_longest_ns >= LONG_RUN.as_nanos() as u64;
            if unnamed >= SHARE || long_run {
                out.push((
                    (c.cpu, Shown::Unnamed),
                    Finding::Unnamed {
                        cpu: c.cpu,
                        share: unnamed,
                        longest: Duration::from_nanos(c.unnamed_longest_ns),
                    },
                ));
            }
            if c.displaced > old.displaced {
                out.push((
                    (c.cpu, Shown::Displaced),
                    Finding::Displaced {
                        cpu: c.cpu,
                        times: c.displaced,
                        total: Duration::from_nanos(c.displaced_ns),
                    },
                ));
            }
        }
        out
    }

    /// The main thread's name, else that of any thread seen.
    fn process_name(&self, process: u32) -> String {
        self.names
            .get(&(process, process))
            .or_else(|| self.names.iter().find(|(k, _)| k.0 == process).map(|e| e.1))
            .cloned()
            .unwrap_or_else(|| "a process that ended before it could be named".into())
    }

    fn findings(&mut self, now: Instant) -> Vec<Finding> {
        self.shown
            .retain(|_, (at, _)| now.duration_since(*at) < SHOWN);
        let mut out: Vec<Finding> = self.shown.values().map(|(_, f)| f.clone()).collect();
        let taken = |f: &Finding| match f {
            Finding::Foreign { longest, .. } | Finding::Unnamed { longest, .. } => *longest,
            Finding::Displaced { total, .. } => *total,
            Finding::NotWatched { .. } => Duration::MAX,
        };
        out.sort_by_key(|f| std::cmp::Reverse(taken(f)));
        out
    }

    /// Everything counted so far, below the reporting thresholds too.
    fn report(&self) -> Vec<ReportedCpu> {
        let ms = |ns: u64| ns as f64 / 1e6;
        let Some((_, last)) = &self.last else {
            return Vec::new();
        };
        last.iter()
            .map(|c| ReportedCpu {
                cpu: c.cpu,
                unplanned_ordinary_ms: ms(c.ordinary_ns),
                planned_displaced: c.displaced,
                planned_displaced_ms: ms(c.displaced_ns),
                unplanned_real_time_unnamed_ms: ms(c.unnamed_ns),
                unplanned_real_time_unnamed_longest_us: c.unnamed_longest_ns as f64 / 1e3,
                unplanned_real_time: self
                    .totals
                    .range((c.cpu, 0, 0)..=(c.cpu, u32::MAX, u32::MAX))
                    .filter(|((_, process, _), _)| !self.ever_planned.contains(process))
                    .map(|(&(_, process, tid), t)| ReportedThread {
                        name: self.names.get(&(process, tid)).cloned().unwrap_or_default(),
                        tid,
                        process,
                        priority: priority(t.kernel_priority),
                        runs: t.runs,
                        total_ms: ms(t.ns),
                        longest_us: t.longest_ns as f64 / 1e3,
                    })
                    .collect(),
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn thread(tid: u32, ns: u64, longest_ns: u64) -> ThreadUsage {
        ThreadUsage {
            tid,
            process: tid,
            kernel_priority: 49,
            runs: 1,
            ns,
            longest_ns,
        }
    }
    fn cpu(real_time: Vec<ThreadUsage>) -> Vec<CpuUsage> {
        vec![CpuUsage {
            cpu: 2,
            real_time,
            ..Default::default()
        }]
    }
    fn named(_: &ThreadUsage) -> Option<String> {
        Some("irq/7-can0".into())
    }

    #[test]
    fn a_long_run_is_reported_and_a_short_one_only_recorded() {
        let t0 = Instant::now();
        let at = |s| t0 + Duration::from_secs(s);
        let mut j = Judge::default();
        j.observe(at(0), &[], cpu(vec![thread(9, 5_000, 5_000)]), &named);
        j.observe(at(5), &[], cpu(vec![thread(9, 9_000, 5_000)]), &named);
        j.observe(at(10), &[], cpu(vec![thread(9, 309_000, 300_000)]), &named);
        assert_eq!(j.findings(at(10)), vec![]);
        assert_eq!(j.report()[0].unplanned_real_time.len(), 1);
        // The reading at 10 s is judged at the next one.
        j.observe(at(15), &[], cpu(vec![thread(9, 309_000, 300_000)]), &named);
        let found = j.findings(at(15));
        let [Finding::Foreign { name, priority, .. }] = &found[..] else {
            panic!("{found:?}");
        };
        assert_eq!(
            (&name[..], &priority[..]),
            ("irq/7-can0", "real-time priority 50")
        );
        assert_eq!(j.findings(at(80)), vec![], "shown for a minute");
    }

    #[test]
    fn a_share_of_the_cpu_is_reported_without_a_long_run() {
        let t0 = Instant::now();
        let mut j = Judge::default();
        for s in 0..3 {
            let now = t0 + Duration::from_secs(5 * s);
            j.observe(
                now,
                &[],
                cpu(vec![thread(9, s * 100_000_000, 50_000)]),
                &named,
            );
        }
        let found = j.findings(t0 + Duration::from_secs(10));
        assert!(
            matches!(found[..], [Finding::Foreign { share, .. }] if (0.019..0.021).contains(&share)),
            "{found:?}"
        );
    }

    #[test]
    fn a_node_seen_before_it_was_entered_in_the_plan_is_not_foreign() {
        let t0 = Instant::now();
        let at = |s| t0 + Duration::from_secs(s);
        let mut j = Judge::default();
        j.observe(at(0), &[], cpu(vec![thread(9, 1 << 30, 1 << 30)]), &named);
        j.observe(at(5), &[9], cpu(vec![thread(9, 1 << 30, 1 << 30)]), &named);
        j.observe(at(10), &[], cpu(vec![thread(9, 1 << 30, 1 << 30)]), &named);
        assert_eq!(j.findings(at(10)), vec![]);
        assert!(j.report()[0].unplanned_real_time.is_empty());
    }

    #[test]
    fn a_planned_thread_that_lost_its_cpu_is_reported() {
        let t0 = Instant::now();
        let mut j = Judge::default();
        let mut usage = cpu(vec![]);
        j.observe(t0, &[], usage.clone(), &named);
        (usage[0].displaced, usage[0].displaced_ns) = (1, 50_000_000);
        for s in [5, 10] {
            j.observe(t0 + Duration::from_secs(s), &[], usage.clone(), &named);
        }
        assert_eq!(
            j.findings(t0 + Duration::from_secs(10)),
            vec![Finding::Displaced {
                cpu: 2,
                times: 1,
                total: Duration::from_millis(50)
            }]
        );
    }

    #[test]
    fn time_no_slot_could_name_is_reported_at_the_same_limits() {
        let t0 = Instant::now();
        let at = |s| t0 + Duration::from_secs(s);
        let mut j = Judge::default();
        let unnamed = |ns, longest_ns| {
            vec![CpuUsage {
                cpu: 2,
                unnamed_ns: ns,
                unnamed_longest_ns: longest_ns,
                ..Default::default()
            }]
        };
        // Below both limits: recorded only.
        j.observe(at(0), &[], unnamed(0, 0), &named);
        j.observe(at(5), &[], unnamed(10_000, 10_000), &named);
        j.observe(at(10), &[], unnamed(20_000, 10_000), &named);
        assert_eq!(j.findings(at(10)), vec![]);
        // 1.9 s of a 5 s window, as #217 saw: reported, one reading late.
        j.observe(at(15), &[], unnamed(1_900_020_000, 50_000), &named);
        j.observe(at(20), &[], unnamed(1_900_020_000, 50_000), &named);
        let found = j.findings(at(20));
        assert!(
            matches!(found[..], [Finding::Unnamed { cpu: 2, share, .. }] if share > 0.3),
            "{found:?}"
        );
        // One long run is enough, as for a named thread.
        let mut j = Judge::default();
        j.observe(at(0), &[], unnamed(0, 0), &named);
        j.observe(at(5), &[], unnamed(300_000, 300_000), &named);
        j.observe(at(10), &[], unnamed(300_000, 300_000), &named);
        let found = j.findings(at(10));
        assert!(
            matches!(found[..], [Finding::Unnamed { longest, .. }] if longest == Duration::from_micros(300)),
            "{found:?}"
        );
        assert_eq!(j.report()[0].unplanned_real_time_unnamed_longest_us, 300.0);
    }

    #[test]
    fn a_slot_given_back_keeps_what_its_thread_took() {
        let t0 = Instant::now();
        let at = |s| t0 + Duration::from_secs(s);
        let mut j = Judge::default();
        j.observe(at(0), &[], cpu(vec![thread(9, 30_000_000, 1_000)]), &named);
        // The thread stopped running and its slot went to thread 10.
        j.observe(at(5), &[], cpu(vec![thread(10, 2_000, 1_000)]), &named);
        // Thread 9 ran again and was given a slot counting from zero.
        j.observe(
            at(10),
            &[],
            cpu(vec![thread(10, 2_000, 1_000), thread(9, 1_000_000, 1_000)]),
            &named,
        );
        let threads = &j.report()[0].unplanned_real_time;
        let total = |tid| threads.iter().find(|t| t.tid == tid).unwrap().total_ms;
        assert_eq!((threads.len(), total(9), total(10)), (2, 31.0, 0.002));
        // The restart is 1 ms in 5 s, not a negative or a whole total again.
        assert_eq!(j.findings(at(10)), vec![]);
    }
}
