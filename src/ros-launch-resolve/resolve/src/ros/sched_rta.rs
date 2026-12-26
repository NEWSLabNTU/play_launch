//! Response times of the plan's real-time callbacks on Linux (issue #0130):
//! the threads and loads of each CPU, from the contract, the plan and the host,
//! analysed by `ros-launch-rt-engine`.
//!
//! **One thread per executor.** A node is a process with one executor thread;
//! composables share their container's unless each has a process of its own.
//! The node's other threads belong to the middleware and are a host term.
//!
//! **One callback per timer path and per subscription** a path is triggered by:
//! two paths triggered by one subscription are the same rclcpp callback. Its
//! cost is the node's `budget`, the CPU time none of the node's callbacks may
//! pass, which a run compares with each one (`rt_budget_exceeded`).
//!
//! **Composables run by rank** in play_launch's own container
//! (`callback_ranks`), so each of their callbacks has a response time of its
//! own. A node with its own `main()` has rclcpp's executor, and one for all.
//!
//! **A message arrives when its publisher ran**: the engine follows it back to
//! what released the publisher.

use super::{
    callback_ranks::{self, CallbackRanks, UNRANKED},
    host_terms::{FAIR_SERVER_NAME, Host},
    manifest_graph::{
        GlobalDataflowGraph, build_global_graph, critical_path, subgraph_for_scope_path,
        subtree_scope_ids,
    },
    manifest_loader::ManifestIndex,
    sched_loader::{Containers, Costs, DerivedSchedPlan},
};
use ros_launch_manifest_check::{Diagnostic, Severity};
use ros_launch_manifest_sched::{ResolvedTask, ResolvedTaskTable, posix::PosixAffinity};
use ros_launch_manifest_types::{
    CallMode, ChainRoute, EffectiveTrigger, bound::spelled, field_table::Context,
};
use ros_launch_rt_engine::{
    Arrival, Callback, Core, Dispatch, Fact, Load, Ns, Outcome, Release, Share, Thread, Verdict,
    analyse_timers,
    certificate::{self, Case, Premises, Producer},
    cluster,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    path::{Path, PathBuf},
};

const MS: f64 = 1e6;

/// What "proved" rests on beyond the plan, at the end of the table.
const PROVED_NOTE: &str = "  Proved: the row names ros-contract's theorem answer_sound, and the plan \
    meets its premises. The premises of a run (no callback suspends or yields partway through, \
    priorities as planned, no throttling engaged, at most one message on a topic in a run) are checked while it runs (Health). That the \
    stated costs include the executor's own work, and that it wakes up only for a callback, is \
    not checked.\n";

/// What every bound assumes: an executor, rclcpp's or
/// play_launch's, works between two callbacks: it rebuilds its wait set, waits
/// and picks the next. A budget from `measure` holds this for the container it
/// was measured in; nothing checks a budget written by hand.
/// Nor does a cost hold a wake-up that runs no callback (#280).
const GIVEN: &str = "given that the stated costs include the executor's work between callbacks and \
                     that it wakes up only for a callback";

/// What a response time lacks that others keep raising ([`Outcome::Unsettled`]).
const UNSETTLED: &str = "a response time that settles";

/// Where `check` finds ros-contract's Lean checker, `rta-check`, or why it did not.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Checker {
    Found(PathBuf),
    Absent(String),
}

/// The checker inside an rlm `proofs/` directory, once `lake build rta-check`
/// has run there.
fn in_proofs(dir: &Path) -> PathBuf {
    dir.join(".lake/build/bin/rta-check")
}

/// ros-contract's checker: `explicit` (`--lean`: the `proofs/` directory or the
/// executable) when given, which must exist; else `$RTA_CHECK`, `$RLM_PROOFS`,
/// or the `proofs/` of the ros-contract checkout this checker was built from.
pub fn find_checker(explicit: Option<&Path>) -> eyre::Result<Checker> {
    if let Some(p) = explicit {
        let exe = if p.is_dir() {
            in_proofs(p)
        } else {
            p.to_path_buf()
        };
        if !exe.is_file() {
            eyre::bail!(
                "--lean {}: no rta-check executable at {} (run `lake build rta-check` in ros-contract's \
                 proofs/ directory)",
                p.display(),
                exe.display()
            );
        }
        return Ok(Checker::Found(exe));
    }
    let pinned = pinned_proofs();
    Ok(find_checker_in(
        std::env::var_os("RTA_CHECK").map(PathBuf::from),
        std::env::var_os("RLM_PROOFS").map(PathBuf::from),
        pinned,
    ))
}

/// [`find_checker`] without `--lean`, from what the environment gives.
fn find_checker_in(
    rta_check: Option<PathBuf>,
    rlm_proofs: Option<PathBuf>,
    pinned: Option<PathBuf>,
) -> Checker {
    let candidates = rta_check
        .into_iter()
        .chain(rlm_proofs.as_deref().map(in_proofs))
        .chain(pinned.as_deref().map(in_proofs));
    for exe in candidates {
        if exe.is_file() {
            return Checker::Found(exe);
        }
    }
    Checker::Absent(
        "no rta-check executable was found: pass --lean <ros-contract's proofs/ directory>, after \
         `lake build rta-check` there"
            .into(),
    )
}

/// The `proofs/` of the ros-contract checkout cargo keeps for the pinned
/// revision, when there is one.
fn pinned_proofs() -> Option<PathBuf> {
    let rev = crate::producer::RLM_REV;
    let short = rev.get(..7)?;
    let home = std::env::var_os("CARGO_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".cargo")))?;
    let checkouts = std::fs::read_dir(home.join("git/checkouts")).ok()?;
    checkouts
        .flatten()
        .filter(|e| e.file_name().to_string_lossy().starts_with("ros-contract-"))
        .map(|e| e.path().join(short).join("proofs"))
        .find(|p| p.is_dir())
}

/// Why a client's bound can look loose (GitHub #35).
pub const CLIENT_RESPONSE_PREMISE: &str = "a client's response callback is released once for \
    every run of each server of its service, though a server answers one client per run, so \
    with several clients of one server its bound counts responses meant for the others";

fn up(ms: f64) -> Ns {
    (ms * MS).ceil() as Ns
}

/// For a lower bound: rounded down.
fn down(ms: f64) -> Ns {
    (ms * MS).floor().max(0.0) as Ns
}

/// play_launch's own monitor thread runs above the nodes when they leave it no
/// CPU: 2 ms of CPU time each 10 ms, and what one batch and the check for
/// silence can add.
const MONITOR: (Ns, Ns) = (2_500_000, 10_000_000);

/// What backs a response time: the realization map's section 2
/// (`docs/design/linux-realization-map.md`). A row of its section 4 names the
/// configuration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Kind {
    /// The configuration's row names a theorem, ros-contract's `answer_sound`, and the
    /// plan meets every premise it can show. Proved once Lean accepts the
    /// certificate and the run keeps the premises the plan cannot show: no
    /// callback suspends, priorities as planned, no throttling engaged.
    Proved { row: &'static str },
    /// Sound by standard response-time analysis, not proved, and why.
    Bounded { row: &'static str, why: String },
    /// No response time: a fact is missing, or the CPU is full.
    NotBounded,
}

impl Kind {
    /// How `check --explain` names it.
    pub fn describe(&self) -> String {
        match self {
            // Never the bare word: until Lean accepts the certificate
            // (`PathResponse::describe`) it is not yet a proof.
            Kind::Proved { row } => format!(
                "not yet proved ({row}): proved, {GIVEN}, once ros-contract's Lean checker accepts its \
                 certificate and the run keeps the premises"
            ),
            Kind::Bounded { row, why } => format!("bounded, not proved ({row}): {why}"),
            Kind::NotBounded => "NOT BOUNDED".into(),
        }
    }
}

/// One path of a real-time node.
#[derive(Debug, Clone)]
pub struct PathResponse {
    pub node: String,
    pub path: String,
    pub cpu: Option<u32>,
    pub priority: i64,
    pub max_latency_ms: Option<f64>,
    pub outcome: Outcome,
    pub shares: Vec<Share>,
    /// No run ends sooner than this after its release (#0128); 0 unless
    /// every callback that runs it has a stated best case.
    pub best: Ns,
    /// The path's `max_jitter`, if it states one.
    pub max_jitter_ms: Option<f64>,
    /// What backs `outcome`.
    pub kind: Kind,
    /// The engine's callbacks that make the path.
    pub callbacks: Vec<String>,
    /// ros-contract's Lean checker accepted every claim of this path's certificate.
    pub lean: bool,
    /// The one thing between a bounded path and a proof is a callback on its
    /// CPU that a message releases (#234).
    pub message: Option<Message>,
    /// The clients, as `<node>/cli.<endpoint>`, that the bound takes not to
    /// wait for their answer, though no contract says so (#265).
    pub assumes: Vec<String>,
}

/// What the certificate says of a bound on a CPU where a message releases a
/// callback.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Message {
    /// It claims the bound, from a period and a jitter for that callback.
    Claimed,
    /// It cannot claim it: the analysis counts the message with what sends it,
    /// which a period and a jitter do not say.
    Unstated,
}

impl PathResponse {
    /// How `check --explain` names what backs it.
    pub fn describe(&self) -> String {
        match &self.kind {
            Kind::Proved { row } if self.lean => format!(
                "proved ({row}), {GIVEN}: ros-contract's Lean checker accepted its certificate; the run \
                 must keep the premises"
            ),
            k => match self.message {
                Some(Message::Claimed) if self.lean => format!(
                    "{}. ros-contract's Lean checker accepted the arithmetic",
                    k.describe()
                ),
                Some(Message::Unstated) => format!(
                    "{}. The certificate leaves this bound out: it counts messages with \
                     what sends them",
                    k.describe()
                ),
                _ => k.describe(),
            },
        }
    }
}

/// One event chain, with each hop charged its response time.
#[derive(Debug, Clone)]
pub struct ChainResponse {
    pub scope_id: usize,
    pub name: String,
    pub max_latency_ms: f64,
    pub route: Vec<String>,
    /// The paths on the route that are charged: not the stimulus.
    pub hops: Vec<(String, String)>,
    /// The sum, over the hops that have a response time and the declared
    /// latency of the others.
    pub total_ms: f64,
    /// Empty when the total is a bound.
    pub missing: Vec<String>,
    /// The least time the chain takes on its route (#0128): each hop's best
    /// case, and nothing for transport or a wait for a clock. `None` on an
    /// earliest route, where another branch may deliver sooner, so the best
    /// case is 0 there.
    pub best_ms: Option<f64>,
    /// The chain's `max_jitter`, if it states one.
    pub max_jitter_ms: Option<f64>,
    /// As [`PathResponse::assumes`].
    pub assumes: Vec<String>,
}

#[derive(Debug, Clone, Default)]
pub struct Responses {
    pub paths: Vec<PathResponse>,
    pub chains: Vec<ChainResponse>,
    /// What the bounds rest on besides the facts given, beyond what every
    /// one does (the closing note of `render`).
    pub premises: BTreeSet<String>,
    /// Where the cost of the parameter services was stated, if it was.
    pub parameter_services: Option<String>,
    /// The run whose premises back the proved bounds, and its window, from
    /// [`Self::against_run`].
    pub backed_by: Option<String>,
    /// Each CPU's certificate and the callback of each task.
    pub cases: Vec<(Case, Vec<String>)>,
    /// What [`Self::check_with_lean`] found, for the closing note.
    pub lean: Option<String>,
    /// Claims ros-contract's checker did not accept, and checker failures: errors.
    pub lean_rejected: Vec<(String, String)>,
    /// What real-time work leaves of each CPU for best-effort work (P13).
    pub shares: Vec<CpuShare>,
}

/// What the real-time work of one CPU leaves of a period for best-effort
/// threads (#257, P13), against the host's limit on real-time work.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CpuShare {
    /// `None`: the threads confined to no CPU of their own, analysed as one.
    pub cpu: Option<u32>,
    pub verdict: ShareVerdict,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ShareVerdict {
    /// Real-time work can take a whole period, or more, and nothing in the
    /// kernel keeps any of it for best-effort threads.
    Starves { most: Option<Ns>, period: Ns },
    /// The kernel's limit stops real-time work at its share of a period, and
    /// the work here can reach it: a real-time node is cut short (P20).
    Throttled { runtime: Ns, period: Ns },
    /// Not bounded: these facts are missing.
    Unbounded { missing: Vec<String> },
    /// Not judged: the host's limit on real-time work was not read, so
    /// whether anything keeps a share for best-effort threads is unknown.
    Unread,
}

/// The premises only a run can show, by their names in `premises.json`.
const RUN_PREMISES: [&str; 4] = ["priorities", "throttling", "suspension", "single_publish"];

/// `premises.json` of a run (play_launch's `health::premises`, format 1).
#[derive(Debug, serde::Deserialize)]
struct RunPremises {
    format: u32,
    run: RunWindow,
    premises: Vec<RunPremise>,
}

#[derive(Debug, serde::Deserialize)]
struct RunWindow {
    start_unix_ms: i64,
    end_unix_ms: i64,
}

#[derive(Debug, serde::Deserialize)]
struct RunPremise {
    premise: String,
    status: String,
    detail: String,
}

fn utc(ms: i64) -> String {
    chrono::DateTime::from_timestamp_millis(ms)
        .map(|t| t.format("%Y-%m-%d %H:%M:%S UTC").to_string())
        .unwrap_or_else(|| format!("{ms} ms"))
}

/// A reservation's runtime, deadline and period, in nanoseconds.
type Server = (Ns, Ns, Ns);

struct Placed<'a> {
    task: &'a ResolvedTask,
    /// The one CPU it is confined to.
    cpu: Option<u32>,
    /// The CPUs it is free on, when the plan gives several (#98): a cluster
    /// analysed by global fixed priority.
    cluster: Option<Vec<u32>>,
    reserved: bool,
}

/// The one CPU a task is confined to.
pub(super) fn cpu_of(task: &ResolvedTask) -> Option<u32> {
    task.core.or_else(|| match &task.posix.as_ref()?.affinity {
        PosixAffinity::Cpus { cpus } if cpus.len() == 1 => Some(cpus[0]),
        _ => None,
    })
}

fn real_time(plan: &ResolvedTaskTable) -> BTreeMap<&str, Placed<'_>> {
    let mut out = BTreeMap::new();
    for task in &plan.tasks {
        let class = task.sched_class.as_deref();
        if !matches!(class, Some("SCHED_FIFO" | "SCHED_RR" | "SCHED_DEADLINE")) {
            continue;
        }
        let cpu = cpu_of(task);
        let cluster = match (cpu, &task.posix.as_ref().map(|p| &p.affinity)) {
            (None, Some(PosixAffinity::Cpus { cpus })) if cpus.len() > 1 => {
                let mut c = cpus.clone();
                c.sort_unstable();
                c.dedup();
                Some(c)
            }
            _ => None,
        };
        for m in &task.members {
            let reserved = class == Some("SCHED_DEADLINE");
            out.insert(
                m.as_str(),
                Placed {
                    task,
                    cpu,
                    cluster: cluster.clone(),
                    reserved,
                },
            );
        }
    }
    out
}

/// A callback of `node`: what releases it, and the paths it runs.
struct Released {
    name: String,
    by: By,
    paths: Vec<String>,
}

enum By {
    Timer(Arrival),
    /// A subscription, by endpoint.
    Topic(String),
    Unknown(String),
}

struct Builder<'a> {
    graph: &'a GlobalDataflowGraph,
    index: &'a ManifestIndex,
    placed: BTreeMap<&'a str, Placed<'a>>,
    costs: &'a Costs,
    host: &'a Host,
    containers: &'a Containers,
    ranks: &'a CallbackRanks,
    /// Topic a subscription endpoint takes from.
    topic_of: BTreeMap<(&'a str, &'a str), &'a str>,
    callbacks: BTreeMap<&'a str, Vec<Released>>,
    /// The threads free on several CPUs, by their set, as [`Self::cores`]
    /// found them (#98).
    clustered: std::cell::RefCell<Vec<(Vec<u32>, Thread)>>,
    /// Their timers' alarms (#344), each with its set of CPUs and its priority.
    cluster_alarms: std::cell::RefCell<Vec<(Vec<u32>, i32, Load)>>,
    /// Each callback's row of the realization map, and why it is not proved
    /// where it is not, as [`Self::solve`] found its CPU.
    rows: std::cell::RefCell<BTreeMap<String, (&'static str, Option<String>)>>,
    /// Callbacks bounded and not proved for a message alone.
    messages: std::cell::RefCell<BTreeMap<String, Message>>,
    /// Each CPU's certificate, with the callback each claim's task is.
    cases: std::cell::RefCell<Vec<(Case, Vec<String>)>>,
    shares: std::cell::RefCell<Vec<CpuShare>>,
}

impl<'a> Builder<'a> {
    fn new(
        graph: &'a GlobalDataflowGraph,
        index: &'a ManifestIndex,
        plan: &'a ResolvedTaskTable,
        costs: &'a Costs,
        host: &'a Host,
        containers: &'a Containers,
        ranks: &'a CallbackRanks,
    ) -> Self {
        let placed = real_time(plan);
        let topic_of = graph
            .topic_sub_endpoints
            .iter()
            .flat_map(|(t, subs)| {
                subs.iter()
                    .map(|(n, e, _)| ((n.as_str(), e.as_str()), t.as_str()))
            })
            .collect();
        // A container's thread runs every composable in it, whatever the plan
        // says of each.
        let real_time_container = |c: &String| {
            placed.contains_key(c.as_str())
                || index
                    .executor_of
                    .iter()
                    .any(|(n, d)| d == c && placed.contains_key(n.as_str()))
        };
        let shared = index
            .executor_of
            .iter()
            .filter(|(n, c)| !index.composable_processes.own_process(n) && real_time_container(c))
            .map(|(node, _)| node.as_str());
        let callbacks = placed
            .keys()
            .copied()
            .chain(shared)
            .map(|n| (n, released(graph, n)))
            .collect();
        Self {
            graph,
            index,
            placed,
            costs,
            host,
            containers,
            ranks,
            topic_of,
            callbacks,
            clustered: Default::default(),
            cluster_alarms: Default::default(),
            rows: Default::default(),
            messages: Default::default(),
            cases: Default::default(),
            shares: Default::default(),
        }
    }

    /// The policy of the thread named `executor`.
    fn class_of(&self, executor: &str) -> Option<&str> {
        self.placed
            .get(executor)
            .or_else(|| {
                self.index
                    .executor_of
                    .iter()
                    .filter(|(_, c)| c.as_str() == executor)
                    .find_map(|(n, _)| self.placed.get(n.as_str()))
            })
            .and_then(|p| p.task.sched_class.as_deref())
    }

    /// What each CPU's real-time work leaves for best-effort threads (#257).
    /// Judged only where the host's limit on real-time work was read: off
    /// (`sched_rt_runtime_us` -1) it may leave nothing; on, it reaches the
    /// CPUs in `limited`. A kernel with a server for ordinary work (6.12 and
    /// later) keeps a share for it whatever the real-time work does.
    fn shares_of(
        &self,
        cpus: &[Option<u32>],
        cores: &[Core],
        found: &ros_launch_rt_engine::Analysis,
        limited: &BTreeSet<usize>,
    ) -> Vec<CpuShare> {
        let mut out = Vec::new();
        if let Some((runtime, period)) = self.host.throttle() {
            for &c in limited {
                out.push(CpuShare {
                    cpu: cpus[c],
                    verdict: ShareVerdict::Throttled { runtime, period },
                });
            }
            return out;
        }
        match self.host.fact("rt_runtime_us").map(str::trim) {
            Some("-1") => {}
            // Unread: said once, unless the kernel keeps a share anyway.
            None if !cores.is_empty()
                && !cores
                    .iter()
                    .any(|c| c.loads.iter().any(|l| l.name == FAIR_SERVER_NAME)) =>
            {
                out.push(CpuShare {
                    cpu: None,
                    verdict: ShareVerdict::Unread,
                });
                return out;
            }
            _ => return out,
        }
        let period = self
            .host
            .fact("rt_period_us")
            .and_then(|p| p.trim().parse::<u64>().ok())
            .filter(|&p| p > 0)
            .map_or(1_000_000_000, |p| p * 1_000);
        for (c, core) in cores.iter().enumerate() {
            if core.loads.iter().any(|l| l.name == FAIR_SERVER_NAME) {
                continue;
            }
            let verdicts = &found.verdicts[c];
            let overloaded = verdicts
                .iter()
                .any(|v| matches!(v.outcome, Outcome::Overloaded));
            let missing: BTreeSet<String> = verdicts
                .iter()
                .flat_map(|v| match &v.outcome {
                    Outcome::Unbounded { missing, .. } => missing.clone(),
                    Outcome::Unsettled => vec![format!("{} for {}", UNSETTLED, v.callback)],
                    _ => Vec::new(),
                })
                .collect();
            let most = found.most_work(c, period);
            let verdict = if overloaded || most.is_some_and(|w| w >= period) {
                ShareVerdict::Starves { most, period }
            } else if !missing.is_empty() {
                ShareVerdict::Unbounded {
                    missing: missing.into_iter().collect(),
                }
            } else {
                continue;
            };
            out.push(CpuShare {
                cpu: cpus[c],
                verdict,
            });
        }
        out
    }

    /// Each callback's row on one CPU (realization map, section 4). The
    /// certificate states a CPU whole, so what one thread lacks keeps every
    /// thread there from being proved; `throttled` says the kernel's limit on
    /// real-time work was found to reach this CPU, and `message` the callback
    /// that a message releases and `core` states by a period and a jitter, and
    /// `late` one whose timer can be set late (#336).
    fn note_rows(&self, core: &Core, throttled: bool, message: Option<&str>, late: Option<&str>) {
        // What the certificate can state (`certificate::case`): callbacks
        // released periodically, of a known cost, one per thread or ordered
        // by rank on a priority of the thread's own.
        let several = |t: &Thread| t.callbacks.len() > 1;
        let unfit = core.threads.iter().find_map(|t| {
            if several(t) && t.dispatch != Dispatch::Ranked {
                return Some(format!(
                    "{} runs several callbacks in rclcpp's order, and the certificate states \
                     one per thread, or several that run by rank",
                    t.name
                ));
            }
            let equal = core
                .threads
                .iter()
                .find(|o| o.name != t.name && o.priority == t.priority);
            let ordered = t.callbacks.iter().any(|c| c.rank != t.callbacks[0].rank);
            if let (true, Some(o)) = (ordered, equal) {
                return Some(format!(
                    "{} runs its callbacks by rank at the priority of {}, and no rank relates \
                     the two",
                    t.name, o.name
                ));
            }
            t.callbacks
                .iter()
                .find_map(|c| match c.releases.as_slice() {
                    [Release::Every(Fact::Known(_))] if matches!(c.cost, Fact::Known(_)) => None,
                    _ => Some(format!(
                        "{} is released by several streams, and the certificate states one \
                         period and jitter for each callback",
                        c.name
                    )),
                })
        });
        // ros-contract's theorem takes the releases of every task on the CPU as given,
        // so one such callback keeps the less and the more urgent ones there
        // from being proved.
        let by_message = message.map(|name| {
            format!(
                "{name} is released by a message, and no proof shows yet that a run keeps the \
                 period and jitter this gives it"
            )
        });
        let by_timer = late.map(|name| {
            format!(
                "the timer of {name} can be set late (`sleep_setup`), and no proof shows \
                 yet that it is no later than calculated"
            )
        });
        let server = core.loads.iter().any(|l| l.name == FAIR_SERVER_NAME);
        let lock = core
            .blocking
            .iter()
            .find(|b| matches!(b.longest, Fact::Known(x) if x > 0));
        for t in &core.threads {
            let equals: Vec<&Thread> = core
                .threads
                .iter()
                .filter(|o| o.name != t.name && o.priority == t.priority)
                .collect();
            let row = match (several(t), equals.is_empty()) {
                (true, _) => "R8",
                (false, true) => "R1",
                (false, false) => "R2",
            };
            let rr = |th: &Thread| self.class_of(&th.name) == Some("SCHED_RR");
            let (row, why) = if !equals.is_empty() && (rr(t) || equals.iter().any(|o| rr(o))) {
                (
                    "R3",
                    Some(
                        "SCHED_RR at an equal priority: a slice that expires requeues a running \
                         thread behind its equals, which the proof does not model"
                            .to_string(),
                    ),
                )
            } else if throttled {
                (
                    "R4",
                    Some(
                        "the kernel's limit on real-time work (sched_rt_runtime_us) can engage, \
                         and a budget is outside the proof"
                            .to_string(),
                    ),
                )
            } else if server {
                (
                    "R5",
                    Some(
                        "the kernel's server for ordinary work (6.12 and later) is a budget, \
                         outside the proof"
                            .to_string(),
                    ),
                )
            } else if let Some(b) = lock {
                (
                    "R10",
                    Some(format!(
                        "{} is charged as blocking, which the proof does not model",
                        b.name
                    )),
                )
            } else {
                if unfit.is_none() && by_timer.is_none() && by_message.is_some() {
                    let mut messages = self.messages.borrow_mut();
                    messages.extend(
                        t.callbacks
                            .iter()
                            .map(|c| (c.name.clone(), Message::Claimed)),
                    );
                }
                (
                    row,
                    unfit.clone().or(by_timer.clone()).or(by_message.clone()),
                )
            };
            let mut rows = self.rows.borrow_mut();
            for c in &t.callbacks {
                rows.insert(c.name.clone(), (row, why.clone()));
            }
        }
    }

    /// The CPU set of the thread named `executor`, when the plan gives it
    /// several.
    fn cluster_of(&self, executor: &str) -> Option<Vec<u32>> {
        self.placed
            .get(executor)
            .or_else(|| {
                self.index
                    .executor_of
                    .iter()
                    .filter(|(_, c)| c.as_str() == executor)
                    .find_map(|(n, _)| self.placed.get(n.as_str()))
            })
            .and_then(|p| p.cluster.clone())
    }

    /// Threads free on several CPUs, by global fixed priority (#98, ros-contract's
    /// timing note section 11.2): each cluster of threads that share one set
    /// of CPUs, with nothing pinned to a CPU of it and no other set
    /// overlapping it, through `cluster::global_fp`. Anything else, and any
    /// fact the analysis lacks, is named.
    fn solve_clusters(&self, pinned: &BTreeSet<u32>) -> Vec<(String, Verdict)> {
        let clustered = self.clustered.borrow();
        let mut sets: Vec<&Vec<u32>> = clustered.iter().map(|(s, _)| s).collect();
        sets.sort();
        sets.dedup();
        let mut out = Vec::new();
        let timers = self.timers();
        for set in sets {
            let threads: Vec<&Thread> = clustered
                .iter()
                .filter(|(s, _)| s == set)
                .map(|(_, t)| t)
                .collect();
            let mut shared = Vec::new();
            if let Some(c) = set.iter().find(|c| pinned.contains(c)) {
                shared.push(format!(
                    "the CPUs {set:?} to themselves: a thread is pinned to CPU {c}, and global \
                     analysis covers only threads whose set is the whole cluster"
                ));
            }
            if let Some(other) = clustered
                .iter()
                .map(|(s, _)| s)
                .find(|s| *s != set && s.iter().any(|c| set.contains(c)))
            {
                shared.push(format!(
                    "the CPUs {set:?} to themselves: the set {other:?} overlaps it"
                ));
            }
            for b in self.host.blocking() {
                match b.longest {
                    Fact::Known(0) => {}
                    Fact::Known(_) => shared.push(format!(
                        "{} under global scheduling: a section that cannot be preempted is \
                         not analysed on a cluster",
                        b.name
                    )),
                    Fact::Missing(m) => shared.push(m),
                }
            }
            let m = set.len() as u32;
            let mut tasks = Vec::new();
            // Work the host puts on the CPUs, above every thread: global
            // analysis has no term for it, so any that costs anything is
            // named.
            let mut keys: Vec<Option<u32>> = pinned.iter().map(|c| Some(*c)).collect();
            keys.extend(
                clustered
                    .iter()
                    .flat_map(|(s, _)| s.iter().map(|c| Some(*c))),
            );
            for l in self.host.loads().into_iter().chain(self.monitor(&keys)) {
                match l.work {
                    Fact::Known((0, _)) => {}
                    Fact::Known(_) => shared.push(format!(
                        "{} under global scheduling: work above the threads is not analysed \
                         on a cluster",
                        l.name
                    )),
                    Fact::Missing(what) => shared.push(what),
                }
            }
            let mut own: Vec<(usize, &Thread, Vec<String>)> = Vec::new();
            for t in &threads {
                let mut missing = t.missing.clone();
                let (cost, arrival) = match t.callbacks.as_slice() {
                    [cb] => (
                        cb.cost.clone(),
                        match cb.releases.as_slice() {
                            [Release::Every(a)] => a.clone(),
                            _ => Fact::Missing(format!(
                                "a period for {}: global analysis takes a callback released \
                                 at a stated rate, not by another's message",
                                cb.name
                            )),
                        },
                    ),
                    _ => {
                        missing.push(format!(
                            "one callback in {}: global analysis treats a thread as one task",
                            t.name
                        ));
                        (Fact::Missing(String::new()), Fact::Missing(String::new()))
                    }
                };
                own.push((tasks.len(), t, missing));
                tasks.push(cluster::Task {
                    name: t.name.clone(),
                    priority: t.priority,
                    cost,
                    arrival,
                    section: match t.callbacks.as_slice() {
                        [cb] => timers.get(&cb.name).cloned(),
                        _ => None,
                    },
                });
            }
            for (_, priority, l) in self
                .cluster_alarms
                .borrow()
                .iter()
                .filter(|(s, ..)| s == set)
            {
                let (cost, arrival) = match &l.work {
                    Fact::Known((0, _)) => continue,
                    Fact::Known((c, a)) => (Fact::Known(*c), Fact::Known(*a)),
                    // Named with the timer's own cost.
                    Fact::Missing(_) => continue,
                };
                tasks.push(cluster::Task {
                    name: l.name.clone(),
                    priority: *priority,
                    cost,
                    arrival,
                    section: None,
                });
            }
            let verdicts = cluster::global_fp(m, &tasks);
            for (k, t, mut missing) in own {
                missing.extend(shared.iter().cloned());
                missing.retain(|m| !m.is_empty());
                let outcome = match (verdicts[k].outcome.clone(), missing.is_empty()) {
                    (o, true) => o,
                    (Outcome::Unbounded { missing: m, known }, false) => {
                        missing.extend(m);
                        missing.sort();
                        missing.dedup();
                        Outcome::Unbounded { missing, known }
                    }
                    (o, false) => Outcome::Unbounded {
                        missing,
                        known: match o {
                            Outcome::Bounded(x) => Some(x),
                            _ => None,
                        },
                    },
                };
                for cb in &t.callbacks {
                    out.push((
                        cb.name.clone(),
                        Verdict {
                            callback: cb.name.clone(),
                            outcome: outcome.clone(),
                            best: cb.best.unwrap_or(0),
                            shares: vec![],
                        },
                    ));
                }
            }
        }
        out
    }

    fn rank(&self, node: &str, callback: &Released) -> i64 {
        let at = match &callback.by {
            By::Timer(a) => {
                // As the file for the executor spells it.
                callback_ranks::Callback::Timer(a.period)
            }
            By::Topic(e) => match self.topic_of.get(&(node, e.as_str())) {
                Some(t) => callback_ranks::Callback::Subscription(t.to_string()),
                None => return UNRANKED,
            },
            By::Unknown(_) => return UNRANKED,
        };
        self.ranks.get(node, &at)
    }

    /// The services and actions whose answer a callback of `node` waits for
    /// (`call: blocking`), each as what is missing for a bound (#265). The wait
    /// is no execution time, so no budget holds it, and a thread that sleeps
    /// partway through a callback can delay the threads below it by more than
    /// its execution time says.
    fn waits(&self, node: &str) -> Vec<String> {
        let what = |ep: &str| wait_of(node, ep);
        let clients = self.graph.nodes.get(node).map(|n| &n.clients);
        let services = clients
            .into_iter()
            .flatten()
            .filter(|(_, p)| p.call == Some(CallMode::Blocking))
            .map(|(ep, _)| what(ep));
        let actions = self.index.actions.values().flat_map(|a| &a.client_calls);
        let actions = actions
            .filter(|(_, c)| **c == CallMode::Blocking)
            .filter_map(|(r, _)| r.rsplit_once('/'))
            .filter(|(n, _)| *n == node)
            .map(|(_, ep)| what(ep));
        services.chain(actions).collect()
    }

    /// The process whose executor runs `node`.
    fn executor(&self, node: &str) -> String {
        match self.index.executor_of.get(node) {
            Some(c) if !self.index.composable_processes.own_process(node) => c.clone(),
            _ => node.to_string(),
        }
    }

    /// The schedule of the thread that runs `node`: its container's, or where
    /// the plan gives that none, what the plan says of the composables.
    fn place(&self, node: &str) -> Option<&Placed<'a>> {
        let executor = self.executor(node);
        let in_container = || {
            self.index
                .executor_of
                .iter()
                .filter(|(_, c)| **c == executor)
                .find_map(|(n, _)| self.placed.get(n.as_str()))
        };
        self.placed
            .get(executor.as_str())
            .or_else(|| self.placed.get(node))
            .or_else(in_container)
    }

    /// What releases a subscription's callback.
    /// When responses reach client `node/endpoint`: at most once for each run
    /// of the callback of a server of its service, the client's link's
    /// `max_transport` after it ends. Each server run counts for every client,
    /// though it answers one: never fewer releases than there are, and exact
    /// with one client.
    fn responses(
        &self,
        node: &str,
        endpoint: &str,
        props: &ros_launch_manifest_types::EndpointProps,
    ) -> Vec<Release> {
        let missing = |what: String| Release::Every(Fact::Missing(what));
        let me = format!("{node}/{endpoint}");
        let servers: Vec<&String> = self
            .index
            .services
            .values()
            .filter(|s| s.clients.contains(&me))
            .flat_map(|s| &s.servers)
            .collect();
        if servers.is_empty() {
            return vec![missing(format!(
                "when a response comes back to {me}: no server of its service is in the launch \
                 tree"
            ))];
        }
        let transit = match props.max_transport.as_ref().and_then(|b| b.ms()) {
            Some(ms) => Fact::Known(up(ms)),
            None => Fact::Missing(format!(
                "how long a response takes to reach {me}: its link's `max_transport` \
                 (`cli.{endpoint}.link`)"
            )),
        };
        servers
            .into_iter()
            .map(|server| {
                let (snode, _) = server.rsplit_once('/').unwrap_or((server, ""));
                if self.callbacks.contains_key(snode) {
                    Release::After {
                        callback: server.clone(),
                        transit: transit.clone(),
                    }
                } else {
                    missing(format!(
                        "when {server} answers {me}: {snode} is not a real-time node, so its \
                         response time has no bound"
                    ))
                }
            })
            .collect()
    }

    fn releases(&self, node: &str, endpoint: &str) -> Vec<Release> {
        let missing = |what: String| Release::Every(Fact::Missing(what));
        let curve = self
            .graph
            .nodes
            .get(node)
            .and_then(|n| n.subscribers.get(endpoint))
            .and_then(|s| s.arrival_curve.as_ref());
        if let Some(c) = curve.filter(|c| c.rate_hz > 0.0) {
            let period = (1e9 / c.rate_hz) as Ns;
            return vec![Release::Every(Fact::Known(Arrival {
                period,
                jitter: period * u64::from(c.burst.max(1) - 1),
            }))];
        }
        let Some(&topic) = self.topic_of.get(&(node, endpoint)) else {
            return vec![missing(format!("the topic {node}/{endpoint} takes from"))];
        };
        let mut out = Vec::new();
        let publishers = self.graph.topic_pub_endpoints.get(topic);
        for (publisher, ep) in publishers.into_iter().flatten() {
            let Some(callbacks) = self.callbacks.get(publisher.as_str()) else {
                out.push(missing(format!(
                    "when {topic} is published: {publisher} is not a real-time node, so its \
                     response time has no bound (or state `arrival_curve` on {node}/{endpoint})"
                )));
                continue;
            };
            let transit = match transport(self.graph, publisher, node, Some(topic)) {
                (_, Some(unstated)) => Fact::Missing(unstated),
                (ms, None) => Fact::Known(up(ms)),
            };
            let paths = self
                .graph
                .nodes
                .get(publisher)
                .map(|n| n.paths_producing(ep))
                .unwrap_or_default();
            let before = out.len();
            out.extend(
                callbacks
                    .iter()
                    .filter(|c| c.paths.iter().any(|p| paths.contains(&p.as_str())))
                    .map(|c| Release::After {
                        callback: format!("{publisher}/{}", c.name),
                        transit: transit.clone(),
                    }),
            );
            if out.len() == before {
                out.push(missing(format!(
                    "when {publisher} publishes {topic}: no path of it does"
                )));
            }
        }
        if out.is_empty() {
            out.push(missing(format!(
                "how often {topic} is published: state `arrival_curve` on {node}/{endpoint}"
            )));
        }
        out
    }

    /// Every CPU's threads and loads. `None` holds the threads confined to no
    /// single CPU.
    fn cores(&self) -> BTreeMap<Option<u32>, Core> {
        let mut out: BTreeMap<Option<u32>, Core> = BTreeMap::new();
        let mut threads: BTreeMap<String, (Option<u32>, Thread)> = BTreeMap::new();

        for (&node, callbacks) in &self.callbacks {
            let executor = self.executor(node);
            let shared = executor != node;
            let is_container = self.index.executor_of.values().any(|c| c == node);
            let Some(place) = self.place(node) else {
                continue;
            };
            // A reserved node is analysed with its partition (`reserved`), and
            // delays the others by its reservation (below).
            if place.reserved && !shared {
                continue;
            }
            // Of one callback: its paths' own, else the node's (#291). One that no
            // path names, such as a service's, has the node's.
            let cost = |paths: &[String]| match self.costs.callback(node, paths) {
                Some(us) => Fact::Known(us * 1_000),
                None => Fact::Missing(format!(
                    "the execution time of {node}'s callbacks: `overrides.{node}.budget` in the \
                     platform file (`play_launch measure` prints one)"
                )),
            };
            let mut missing = BTreeSet::new();
            if shared && !self.placed.contains_key(executor.as_str()) {
                missing.insert(format!(
                    "a real-time schedule for {executor}: its composables run on its thread, so \
                     give the container one, or run them with `--container-mode isolated`"
                ));
            }
            // `shared` already means the node runs on its container's
            // thread; a container runs composables unless every one is a
            // process of its own.
            if (shared || (is_container && !self.index.composable_processes.all()))
                && !self.containers.single_threaded.contains(&executor)
            {
                missing.insert(format!(
                    "a single thread for the composables of {executor}: only \
                     `component_container` has one"
                ));
            }
            if place.reserved {
                missing.insert(format!(
                    "a response time for {node} under SCHED_DEADLINE in a shared container: \
                     only a reservation of its own process is analysed"
                ));
            }
            if self
                .graph
                .nodes
                .get(node)
                .is_some_and(|n| n.concurrency.is_some())
            {
                missing.insert(format!(
                    "the threads of {node}: it states `concurrency:`, and an executor with \
                     several is not analysed"
                ));
            }
            missing.extend(self.waits(node));
            if callbacks.is_empty() && !is_container {
                missing.insert(format!(
                    "the callbacks of {node}: no contract states a path of it"
                ));
            }
            let clients = self.graph.nodes.get(node).map(|n| &n.clients);
            let servers = self.graph.nodes.get(node).map(|n| &n.servers);
            let mut mine: Vec<Callback> = callbacks
                .iter()
                .map(|c| Callback {
                    name: format!("{node}/{}", c.name),
                    cost: cost(&c.paths),
                    best: self.best(node, c),
                    rank: self.rank(node, c),
                    releases: match &c.by {
                        By::Timer(a) => vec![Release::Every(Fact::Known(*a))],
                        By::Topic(e) => self.releases(node, e),
                        By::Unknown(why) => {
                            vec![Release::Every(Fact::Missing(why.clone()))]
                        }
                    },
                })
                .collect();

            // Every rclcpp node answers its parameter services on its own
            // executor; counted where a term states what that costs.
            if let Some((cost, arrival, _)) = self.host.parameter_services() {
                mine.push(Callback {
                    name: format!("{node}/parameter services"),
                    cost: Fact::Known(cost),
                    best: None,
                    rank: UNRANKED,
                    releases: vec![Release::Every(Fact::Known(arrival))],
                });
            }
            mine.extend(servers.into_iter().flatten().map(|(ep, s)| Callback {
                name: format!("{node}/{ep}"),
                cost: cost(&[]),
                best: None,
                rank: UNRANKED,
                releases: vec![Release::Every(
                    match s.min_interarrival.filter(|d| d.as_nanos() > 0) {
                        Some(d) => Fact::Known(Arrival {
                            period: d.as_nanos() as Ns,
                            jitter: 0,
                        }),
                        None => Fact::Missing(format!(
                            "how often {node}/{ep} is called: `min_interarrival`"
                        )),
                    },
                )],
            }));
            // A response is taken on the client's own executor and runs its
            // callback (or completes its future) there (GitHub #35).
            mine.extend(clients.into_iter().flatten().map(|(ep, props)| Callback {
                name: format!("{node}/{ep} response"),
                cost: cost(&[]),
                best: None,
                rank: UNRANKED,
                releases: self.responses(node, ep, props),
            }));
            let entry = threads.entry(executor.clone()).or_insert_with(|| {
                (
                    place.cpu,
                    Thread {
                        name: executor,
                        priority: place.task.priority.level().unwrap_or(0) as i32,
                        dispatch: if self.containers.run_by_rank(node, self.index) {
                            Dispatch::Ranked
                        } else {
                            Dispatch::AnyOrder
                        },
                        callbacks: vec![],
                        missing: vec![],
                    },
                )
            });
            for c in &mut mine {
                self.woken_late(&mut c.releases);
            }
            entry.1.callbacks.extend(mine);
            entry.1.missing.extend(missing);
        }
        let timers = self.timers();
        for (key, (cpu, mut t)) in threads {
            let alarms = self.alarms(&t, &timers);
            if let Some(set) = self.cluster_of(&key) {
                self.alarms_on_a_cluster(&mut t, alarms, &set);
                self.clustered.borrow_mut().push((set, t));
                continue;
            }
            if cpu.is_none() {
                t.missing.push(no_cpu(&t.name));
            }
            let core = out.entry(cpu).or_default();
            core.threads.push(t);
            core.loads.extend(alarms.into_iter().map(|(_, l)| l));
        }
        // A thread confined to no CPU may run on every one.
        let roaming = out.get(&None).map(|c| c.threads.clone());
        let monitor = self.monitor(&out.keys().copied().collect::<Vec<_>>());
        let mut reservations = self.reservation_loads();
        reservations.extend(self.reserved_alarms());
        for (cpu, core) in &mut out {
            core.blocking = self.host.blocking();
            core.loads.extend(self.host.loads());
            core.loads.extend(monitor.clone());
            core.loads.extend(reservations.iter().cloned());
            if let Some(c) = cpu {
                core.loads.extend(roaming.iter().flatten().map(|t| Load {
                    name: t.name.clone(),
                    above: Some(t.priority),
                    also: Vec::new(),
                    work: Fact::Missing(no_cpu(&t.name)),
                }));
                // A thread free on a set holding this CPU can run here too;
                // global analysis does not tell how much (#98).
                core.loads.extend(
                    self.clustered
                        .borrow()
                        .iter()
                        .filter(|(set, _)| set.contains(c))
                        .map(|(set, t)| Load {
                            name: t.name.clone(),
                            above: Some(t.priority),
                            also: Vec::new(),
                            work: Fact::Missing(format!(
                                "how much of CPU {c} {} takes: it is free on CPUs {set:?}, \
                                 which global analysis bounds only where nothing is pinned",
                                t.name
                            )),
                        }),
                );
            }
        }
        out
    }

    /// The least time one run of `callback` takes (#0128): the smallest
    /// `min_latency` of the paths it runs, a measured best case folded in from
    /// the target's platform file or one the contract states. `None` when one
    /// of them states none, since that path may then end sooner.
    fn best(&self, node: &str, callback: &Released) -> Option<Ns> {
        let n = self.graph.nodes.get(node)?;
        callback
            .paths
            .iter()
            .map(|p| {
                let ms = n.paths.get(p)?.min_latency.as_ref()?.ms()?;
                Some(down(ms))
            })
            .try_fold(Ns::MAX, |least, b| Some(least.min(b?)))
            .filter(|&b| b != Ns::MAX)
    }

    /// The callbacks a timer releases, on threads with a fixed priority.
    /// With each, how long its executor takes from reading the clock to its sleep.
    /// play_launch's own sleeps until a point in time, so none, unless one is stated.
    fn timers(&self) -> BTreeMap<String, Fact<Ns>> {
        self.callbacks
            .iter()
            .flat_map(|(node, cs)| {
                cs.iter()
                    .filter(|c| matches!(c.by, By::Timer(_)))
                    .map(move |c| {
                        let setup = match self.stated_sleep(node) {
                            None if self.containers.run_by_rank(node, self.index) => Fact::Known(0),
                            _ => self.sleep_setup(node),
                        };
                        (format!("{node}/{}", c.name), setup)
                    })
            })
            .collect()
    }

    /// The `sleep_setup` of the executor that runs `node`, which every node on it
    /// has (#344); `None` where none of them states one.
    fn stated_sleep(&self, node: &str) -> Option<Fact<Ns>> {
        let own_process = |n: &str| self.index.composable_processes.own_process(n);
        let executor = (!own_process(node))
            .then(|| self.index.executor_of.get(node))
            .flatten();
        let on_it = self
            .index
            .executor_of
            .iter()
            .filter(|(n, e)| Some(*e) == executor && !own_process(n))
            .map(|(n, _)| n.as_str())
            .chain(executor.map(String::as_str))
            .chain([node]);
        let stated: BTreeMap<Ns, &str> = on_it
            .filter_map(|n| Some((self.costs.sleep_setup(n)?, n)))
            .collect();
        let mut each = stated.iter();
        Some(match (each.next()?, each.next_back()) {
            ((s, _), None) => Fact::Known(*s),
            ((least, a), Some((most, b))) => Fact::Missing(format!(
                "one `sleep_setup` for the executor of {}: it is one executor, and {a} states \
                 {least} ns, {b} {most} ns",
                executor.map_or(node, String::as_str)
            )),
        })
    }

    fn sleep_setup(&self, node: &str) -> Fact<Ns> {
        self.stated_sleep(node).unwrap_or_else(|| {
            Fact::Missing(format!(
                "how long {node}'s executor takes to go to sleep until its next timer: what runs \
                 in between makes the timer late. State `overrides.{node}.sleep_setup` in the \
                 platform file (`0us`: it sleeps until a point in time)"
            ))
        })
    }

    /// What wakes the executor of `thread` for each of its timers (#344), for one
    /// that runs by rank: a thread of the same priority on the same CPU, and a
    /// round of the executor that finds nothing. Each comes once a release. With
    /// each, the timer's callback.
    fn alarms(&self, thread: &Thread, timers: &BTreeMap<String, Fact<Ns>>) -> Vec<(String, Load)> {
        if thread.dispatch != Dispatch::Ranked {
            return vec![];
        }
        let (cost, name) = self.host.release_overhead();
        let of = thread
            .callbacks
            .iter()
            .filter(|c| timers.contains_key(&c.name));
        of.filter_map(|c| {
            let work = match (&cost, c.releases.first()?) {
                (Fact::Known(cost), Release::Every(Fact::Known(a))) => Fact::Known((*cost, *a)),
                (Fact::Missing(what), _) | (_, Release::Every(Fact::Missing(what))) => {
                    Fact::Missing(what.clone())
                }
                (_, Release::After { .. }) => return None,
            };
            let load = Load {
                name: format!("{name}, for {}", c.name),
                above: Some(thread.priority),
                also: Vec::new(),
                work,
            };
            Some((c.name.clone(), load))
        })
        .collect()
    }

    /// On several CPUs. The timer's own run comes after its alarm, so it is that
    /// much longer. And the alarm is a thread of its own, which can run on
    /// another CPU than the executor and at the same time.
    fn alarms_on_a_cluster(&self, t: &mut Thread, alarms: Vec<(String, Load)>, set: &[u32]) {
        for (timer, l) in alarms {
            add_to(&mut t.callbacks, &timer, &l.work);
            self.cluster_alarms
                .borrow_mut()
                .push((set.to_vec(), t.priority, l));
        }
    }

    /// What its alarm costs reserved `node` itself, in one run.
    fn reserved_round(&self, node: &str, callbacks: &[Released]) -> Fact<Ns> {
        let timer = callbacks.iter().any(|c| matches!(c.by, By::Timer(_)));
        if timer && self.containers.run_by_rank(node, self.index) {
            self.host.release_overhead().0
        } else {
            Fact::Known(0)
        }
    }

    /// The same for reserved nodes. Their first thread is reserved, and their
    /// alarm has the fixed priority of their other threads, so it does not wake
    /// them in time: they keep the delay, and the alarm takes CPU time from the
    /// threads at its priority and below.
    fn reserved_alarms(&self) -> Vec<Load> {
        let (cost, name) = self.host.release_overhead();
        let mut out = Vec::new();
        for (node, _) in self.reserved() {
            let priority = self
                .placed
                .get(node)
                .and_then(|p| p.task.priority.level())
                .unwrap_or(0) as i32;
            if priority < 1 || !self.containers.run_by_rank(node, self.index) {
                continue;
            }
            for c in &self.callbacks[node] {
                if let By::Timer(a) = &c.by {
                    out.push(Load {
                        name: format!("{name}, for {node}/{}", c.name),
                        above: Some(priority),
                        also: Vec::new(),
                        work: match &cost {
                            Fact::Known(c) => Fact::Known((*c, *a)),
                            Fact::Missing(m) => Fact::Missing(m.clone()),
                        },
                    });
                }
            }
        }
        out
    }

    /// The kernel's release latency, where it is known.
    fn latency(&self) -> Option<Ns> {
        match self.host.release_latency() {
            Fact::Known(l) if l > 0 => Some(l),
            _ => None,
        }
    }

    /// A thread is woken up to the kernel's release latency after what
    /// releases it, so each release may be that much later (and so closer to
    /// the next): release jitter for a stream, more time on the way for a
    /// message.
    fn woken_late(&self, releases: &mut [Release]) {
        let Some(l) = self.latency() else {
            return;
        };
        for r in releases {
            match r {
                Release::Every(Fact::Known(a)) => a.jitter = a.jitter.saturating_add(l),
                Release::After {
                    transit: Fact::Known(t),
                    ..
                } => *t = t.saturating_add(l),
                _ => {}
            }
        }
    }

    /// Reserved nodes that own their process, with their reservation
    /// `(runtime, deadline, period)` in nanoseconds where the plan has one.
    fn reserved(&self) -> Vec<(&'a str, Option<Server>)> {
        self.callbacks
            .keys()
            .copied()
            .filter(|&n| self.executor(n) == n)
            .filter_map(|n| {
                let place = self.placed.get(n)?;
                place.reserved.then(|| {
                    let t = place.task;
                    let r = match (t.budget_us, t.period_us) {
                        (Some(q), Some(p)) if q > 0 && p > 0 => {
                            Some((q * 1_000, t.deadline_us.unwrap_or(p) * 1_000, p * 1_000))
                        }
                        _ => None,
                    };
                    (n, r)
                })
            })
            .collect()
    }

    /// What reserved nodes take from every thread below them: their runtime in
    /// each period, as late in one and as early in the next as the kernel
    /// allows, a budget that itself came late included. A reservation is above
    /// every fixed priority.
    fn reservation_loads(&self) -> Vec<Load> {
        let late = self.latency().unwrap_or(0);
        self.reserved()
            .into_iter()
            .map(|(node, r)| Load {
                name: format!("{node}'s reservation"),
                above: None,
                also: Vec::new(),
                work: match r {
                    Some((q, _, p)) => Fact::Known((
                        q,
                        Arrival {
                            period: p,
                            jitter: p - q.min(p) + late,
                        },
                    )),
                    None => {
                        Fact::Missing(format!("the runtime and period of {node}'s reservation"))
                    }
                },
            })
            .collect()
    }

    /// Response times of the reserved nodes, by earliest deadline in their
    /// partition (#0129): a node's one callback ends within its reservation's
    /// deadline, and what its release can be late or early by (#263), when
    /// every server of the partition keeps its deadlines and a run fits the
    /// runtime and comes once a period on average.
    fn solve_reserved(&self) -> Vec<(String, Verdict)> {
        let reserved = self.reserved();
        if reserved.is_empty() {
            return vec![];
        }
        let mut servers = Vec::new();
        // Per server: its callbacks, what keeps it from a bound beside the
        // partition's verdict, and how late it can set its timer.
        let mut of: Vec<(Vec<String>, Vec<String>, Ns)> = Vec::new();
        let mut host = Vec::new();
        // How late the kernel wakes a thread, or gives a reservation its
        // next budget: each is a timer or an interrupt it serves.
        let late = self.latency().unwrap_or(0);
        if let Fact::Missing(what) = self.host.release_latency() {
            host.push(what);
        }
        if self.host.has_fair_server() {
            host.push(format!(
                "what {} takes from the reservations: it is one more reservation on each CPU, \
                 on 6.12 and later, and the partition's test does not count it",
                FAIR_SERVER_NAME
            ));
        }
        // A reserved thread that waits for a lock is ready and not running,
        // which the test does not count.
        for b in self.host.blocking() {
            match b.longest {
                Fact::Known(0) => {}
                Fact::Known(_) => host.push(format!(
                    "how long a reserved thread waits for {}: the partition's test counts no \
                     such wait",
                    b.name
                )),
                Fact::Missing(what) => host.push(what),
            }
        }
        host.sort();
        host.dedup();
        for (node, r) in &reserved {
            let callbacks = &self.callbacks[node];
            let names: Vec<String> = callbacks
                .iter()
                .map(|c| format!("{node}/{}", c.name))
                .collect();
            let mut missing = self.waits(node);
            missing.extend(host.iter().cloned());
            if callbacks.len() != 1 {
                missing.push(format!(
                    "one callback per reservation: {node} runs {} under one, so their runs \
                     share its runtime",
                    callbacks.len()
                ));
            }
            if self
                .graph
                .nodes
                .get(*node)
                .is_some_and(|n| !n.servers.is_empty())
            {
                missing.push(format!(
                    "how often {node}'s services are called under its reservation"
                ));
            }
            let arrival = match callbacks.first().map(|c| &c.by) {
                Some(By::Timer(a)) => Fact::Known(*a),
                Some(By::Topic(e)) => match self.releases(node, e).as_mut_slice() {
                    [Release::Every(a)] => a.clone(),
                    _ => Fact::Missing(format!(
                        "how often {node}/{e} is released, as an `arrival_curve` on the \
                         subscription: a reservation is analysed for a stream it is told"
                    )),
                },
                Some(By::Unknown(why)) => Fact::Missing(why.clone()),
                None => Fact::Missing(format!("the callbacks of {node}")),
            };
            // Only the node's first thread is reserved. The thread that
            // receives its messages has a fixed priority, below every
            // reservation, so a message waits there first (#263).
            let release_delay = match callbacks.first().map(|c| &c.by) {
                Some(By::Topic(e)) => match self.hand_over(node) {
                    Ok(wait) => wait.saturating_add(late),
                    Err(why) => {
                        missing.extend(why.into_iter().map(|w| {
                            format!(
                                "{w} (for the receiving thread of {node}, which hands over {e})"
                            )
                        }));
                        late
                    }
                },
                _ => late,
            };
            let (runtime, deadline, period) = r.unwrap_or((0, 0, 0));
            if r.is_none() {
                missing.push(format!("the runtime and period of {node}'s reservation"));
            }
            let mut server = cluster::Reservation {
                name: node.to_string(),
                runtime,
                deadline,
                period,
                cost: match self
                    .costs
                    .callback(node, callbacks.first().map_or(&[], |c| &c.paths))
                {
                    // Its alarm wakes the executor for one more round, which
                    // the reservation pays (#344).
                    Some(us) => match self.reserved_round(node, callbacks) {
                        Fact::Known(round) => Fact::Known(us * 1_000 + round),
                        missing => missing,
                    },
                    None => Fact::Missing(format!(
                        "the execution time of {node}'s callbacks: `overrides.{node}.budget`"
                    )),
                },
                arrival,
                release_delay,
            };
            let mut set_late = 0;
            // Its executor sets the next timer inside the reservation (#336).
            let section = match self.sleep_setup(node) {
                Fact::Known(s) => Some(s),
                // Part of a run, which has to fit the runtime.
                Fact::Missing(_) => None,
            };
            if matches!(callbacks.first().map(|c| &c.by), Some(By::Timer(_))) && section != Some(0)
            {
                if let Some(l) = server.set_late(section, late) {
                    server.release_delay = server.release_delay.saturating_add(l);
                    set_late = l;
                } else if let Some(s) = section.filter(|s| r.is_some() && *s > runtime) {
                    missing.push(format!(
                        "a runtime for {node} of at least its `sleep_setup`, {s} ns: going to \
                         sleep is part of a run, and one longer than its budget has no end"
                    ));
                }
            }
            servers.push(server);
            of.push((names, missing, set_late));
        }
        let verdicts = match self.host.reservation_cpus() {
            Fact::Known((m, _)) => {
                cluster::global_edf(m, &servers, &self.host.interrupt_loads(), late)
            }
            Fact::Missing(what) => servers
                .iter()
                .map(|s| cluster::Verdict {
                    name: s.name.clone(),
                    outcome: Outcome::Unbounded {
                        missing: vec![what.clone()],
                        known: None,
                    },
                    premises: vec![cluster::GLOBAL_EDF_PREMISE.into()],
                })
                .collect(),
        };
        let mut out = Vec::new();
        for (v, (names, extra, set_late)) in verdicts.into_iter().zip(of) {
            let outcome = match (v.outcome, extra.is_empty()) {
                (o, true) => o,
                (Outcome::Unbounded { mut missing, known }, false) => {
                    missing.extend(extra);
                    Outcome::Unbounded { missing, known }
                }
                (o, false) => Outcome::Unbounded {
                    missing: extra,
                    known: match o {
                        Outcome::Bounded(x) => Some(x),
                        _ => None,
                    },
                },
            };
            for (name, c) in names.iter().zip(&self.callbacks[v.name.as_str()]) {
                out.push((
                    name.clone(),
                    Verdict {
                        callback: name.clone(),
                        outcome: outcome.clone(),
                        best: self.best(&v.name, c).unwrap_or(0),
                        shares: self
                            .latency()
                            .map(|l| Share {
                                name: self.host.release_latency_name(),
                                times: 1,
                                total: l,
                            })
                            .into_iter()
                            .chain((set_late > 0).then(|| Share {
                                name: "a timer set late inside the reservation".into(),
                                times: 1,
                                total: set_late,
                            }))
                            .collect(),
                    },
                ));
            }
        }
        out
    }

    /// The longest from a message's arrival until the middleware's thread has
    /// handed it to reserved `node`, or what is missing for that.
    fn hand_over(&self, node: &str) -> Result<Ns, Vec<String>> {
        let Fact::Known((cpus, _)) = self.host.reservation_cpus() else {
            // Named with the partition's verdict.
            return Err(vec![]);
        };
        let level = |p: &Placed| p.task.priority.level().unwrap_or(0);
        let priority = self.placed.get(node).map_or(0, level);
        let mut missing = Vec::new();
        if priority < 1 {
            missing.push(format!(
                "a real-time priority for {node}'s other threads: they stay ordinary"
            ));
        }
        // What is not reserved and as urgent runs in the partition as well.
        missing.extend(
            self.placed
                .iter()
                .filter(|(_, p)| !p.reserved && level(p) >= priority)
                .map(|(other, _)| {
                    format!(
                        "how much CPU time {other} takes: it has a fixed priority at or above \
                         {node}'s other threads"
                    )
                }),
        );
        let mut above = self.reservation_loads();
        above.extend(self.reserved_alarms());
        above.extend(self.monitor(&[None]));
        let (interrupts, middleware) = (self.host.interrupt_loads(), [self.host.middleware_load()]);
        // Before 6.12 the kernel can stop fixed-priority threads that used
        // their share of a period, the reservations' time counted in.
        if let Some((runtime, period)) = self.host.throttle() {
            let most = |l: &Load, times: Ns| match &l.work {
                Fact::Known((cost, a)) => a
                    .eta(period)
                    .and_then(|n| n.checked_mul(*cost)?.checked_mul(times)),
                Fact::Missing(_) => Some(0),
            };
            let work = above
                .iter()
                .map(|l| most(l, 1))
                .chain(middleware.iter().map(|l| most(l, Ns::from(cpus))))
                .try_fold(0, |sum: Ns, w| sum.checked_add(w?));
            if work.is_none_or(|w| w >= runtime) {
                missing.push(
                    "room below the kernel's limit on real-time work (sched_rt_runtime_us): the \
                     reservations and the middleware can reach it, and it stops the receiving \
                     threads"
                        .into(),
                );
            }
        }
        match cluster::hand_over(
            cpus,
            &interrupts,
            &middleware,
            &above,
            self.latency().unwrap_or(0),
        ) {
            Ok(wait) if missing.is_empty() => Ok(wait),
            Ok(_) => Err(missing),
            Err(why) => {
                missing.extend(why);
                Err(missing)
            }
        }
    }

    /// play_launch's monitor thread, where the nodes leave it no CPU.
    fn monitor(&self, cpus: &[Option<u32>]) -> Option<Load> {
        // Without the host's CPUs, `Host::blocking` says the host is missing.
        let has = self.host.cpus()?;
        if !cpus.contains(&None) && has.iter().any(|c| !cpus.contains(&Some(*c))) {
            return None;
        }
        let (cost, period) = MONITOR;
        Some(Load {
            name: "play_launch's monitor (no CPU is left for it alone)".into(),
            above: None,
            also: Vec::new(),
            work: Fact::Known((
                cost,
                Arrival {
                    period,
                    jitter: period - cost,
                },
            )),
        })
    }

    /// The verdict of every callback, by its name.
    ///
    /// Before 6.12 the kernel stops the real-time work that used its share of
    /// a period on a CPU. That is charged only where the work can reach it,
    /// which the response times without it tell.
    fn solve(&self) -> BTreeMap<String, (Option<u32>, Verdict)> {
        let (cpus, mut cores): (Vec<_>, Vec<_>) = self.cores().into_iter().unzip();
        let mut limited = BTreeSet::new();
        let timers = self.timers();
        let timed = loop {
            let timed = analyse_timers(&cores, &timers);
            let found = &timed.analysis;
            let Some((runtime, period)) = self.host.throttle() else {
                break timed;
            };
            let reaches: Vec<usize> = (0..cores.len())
                .filter(|c| !limited.contains(c))
                .filter(|&c| found.most_work(c, period).is_none_or(|w| w >= runtime))
                .collect();
            if reaches.is_empty() {
                break timed;
            }
            for c in reaches {
                limited.insert(c);
                cores[c].loads.push(Load {
                    name: "the kernel's limit on real-time work (sched_rt_runtime_us)".into(),
                    above: None,
                    also: Vec::new(),
                    work: Fact::Known((period - runtime, Arrival { period, jitter: 0 })),
                });
            }
        };
        // From here on with each timer as late as its executor can set it.
        let (cores, found) = (&timed.cores, &timed.analysis);
        for (c, core) in cores.iter().enumerate() {
            let stated = found.stated(core);
            let late = core
                .threads
                .iter()
                .flat_map(|t| &t.callbacks)
                .find(|cb| timed.late.contains_key(&cb.name))
                .map(|cb| cb.name.as_str());
            let changed = stated
                .threads
                .iter()
                .zip(&core.threads)
                .flat_map(|(s, t)| s.callbacks.iter().zip(&t.callbacks))
                .find(|(s, c)| s.releases != c.releases)
                .map(|(_, c)| c.name.as_str());
            self.note_rows(&stated, limited.contains(&c), changed, late);
            // A response counted run by run is below the window that a certificate
            // states. A window that is proved is kept.
            let shorter: BTreeSet<&str> = {
                let rows = self.rows.borrow();
                let proved = |name: &str| rows.get(name).is_some_and(|(_, why)| why.is_none());
                let v = found.verdicts[c].iter();
                v.filter(|v| found.shorter(v).is_some() && !proved(&v.callback))
                    .map(|v| v.callback.as_str())
                    .collect()
            };
            for name in &shorter {
                if let Some(m) = self.messages.borrow_mut().get_mut(*name) {
                    *m = Message::Unstated;
                }
            }
            let core = &stated;
            // A host term of several windows (#161) is charged the least of
            // its pairs. One pair is what the proof's task states, so a core
            // whose verdicts no single pair gives is bounded, not proved.
            if core.loads.iter().any(|l| !l.also.is_empty())
                && let Err(ros_launch_rt_engine::certificate::Unfit::SeveralPairs(name)) =
                    ros_launch_rt_engine::certificate::case(
                        core,
                        &found.verdicts[c],
                        "",
                        ros_launch_rt_engine::certificate::Producer {
                            name: String::new(),
                            version: String::new(),
                        },
                        ros_launch_rt_engine::certificate::Premises {
                            budgeted: false,
                            suspends: false,
                        },
                    )
            {
                let mut rows = self.rows.borrow_mut();
                for cb in core.threads.iter().flat_map(|t| &t.callbacks) {
                    if let Some((_, why)) = rows.get_mut(&cb.name)
                        && why.is_none()
                    {
                        *why = Some(format!(
                            "{name} is charged the least of several windows, and no one of them \
                             gives the same bound, while the proof's task is one"
                        ));
                    }
                }
            }
            // The bounded verdicts as a case ros-contract's Lean checker reads: the
            // premises are the run's to keep, so stated false here.
            let producer = Producer {
                name: "play_launch check".into(),
                version: crate::producer::DEFAULT_VERSION.into(),
            };
            let premises = Premises {
                budgeted: false,
                suspends: false,
            };
            if late.is_some() {
                // Its releases are calculated, and no proof covers that yet.
                continue;
            }
            if let Ok(mut case) = certificate::case(
                core,
                &found.verdicts[c],
                &format!("cpu-{c}"),
                producer,
                premises,
            ) {
                // `case` lists the callbacks first, in order.
                let names: Vec<String> = core
                    .threads
                    .iter()
                    .flat_map(|t| &t.callbacks)
                    .map(|c| c.name.clone())
                    .collect();
                if changed.is_some() {
                    let mut messages = self.messages.borrow_mut();
                    for task in case.drop_unstated() {
                        if let Some(m) = names.get(task).and_then(|n| messages.get_mut(n)) {
                            *m = Message::Unstated;
                        }
                    }
                }
                case.claims
                    .retain(|c| names.get(c.task).is_none_or(|n| !shorter.contains(&**n)));
                if !case.claims.is_empty() {
                    self.cases.borrow_mut().push((case, names));
                }
            } else if changed.is_some() {
                // Several windows of a host term that no one task states.
                self.messages.borrow_mut().retain(|n, _| {
                    !core
                        .threads
                        .iter()
                        .any(|t| t.callbacks.iter().any(|c| &c.name == n))
                });
            }
        }
        *self.shares.borrow_mut() = self.shares_of(&cpus, cores, found, &limited);
        let mut out: BTreeMap<String, (Option<u32>, Verdict)> = cpus
            .iter()
            .zip(&found.verdicts)
            .flat_map(|(cpu, v)| v.iter().map(|v| (v.callback.clone(), (*cpu, v.clone()))))
            .collect();
        // A timer's callback is timed from the timer's own time.
        for (name, (_, v)) in &mut out {
            let Some(late) = timed.late.get(name) else {
                let unproved = self
                    .rows
                    .borrow()
                    .get(name)
                    .is_none_or(|(_, why)| why.is_some());
                if let (true, Some(run)) = (unproved, found.shorter(v)) {
                    v.shares = run.shares.clone();
                    match &mut v.outcome {
                        Outcome::Unbounded { known, .. } => *known = Some(run.end),
                        o => *o = Outcome::Bounded(run.end),
                    }
                }
                continue;
            };
            let known = match &v.outcome {
                Outcome::Bounded(x) => Some(*x),
                Outcome::Unbounded { known, .. } => *known,
                Outcome::Overloaded | Outcome::Unsettled => None,
            };
            let Some(x) = known else { continue };
            let ros_launch_rt_engine::End {
                end: x,
                shares,
                holds_late,
            } = timed.from_timer(v, x);
            v.shares = shares;
            match &mut v.outcome {
                Outcome::Bounded(b) => *b = x,
                Outcome::Unbounded { known, .. } => *known = Some(x),
                Outcome::Overloaded | Outcome::Unsettled => {}
            }
            if !holds_late {
                v.shares.push(Share {
                    name: "a timer set late by more urgent work".into(),
                    times: 1,
                    total: *late,
                });
            }
        }
        let pinned: BTreeSet<u32> = cpus.iter().flatten().copied().collect();
        out.extend(
            self.solve_clusters(&pinned)
                .into_iter()
                .map(|(name, v)| (name, (None, v))),
        );
        // Each job also waits for its own thread to be woken.
        if let Some(l) = self.latency() {
            for (_, v) in out.values_mut() {
                v.outcome = match std::mem::replace(&mut v.outcome, Outcome::Overloaded) {
                    Outcome::Bounded(x) => Outcome::Bounded(x.saturating_add(l)),
                    Outcome::Unbounded { missing, known } => Outcome::Unbounded {
                        missing,
                        known: known.map(|x| x.saturating_add(l)),
                    },
                    none @ (Outcome::Overloaded | Outcome::Unsettled) => none,
                };
                v.shares.push(Share {
                    name: self.host.release_latency_name(),
                    times: 1,
                    total: l,
                });
            }
        }
        // A reservation's response holds its own wake-up, which can also
        // make it wait for a budget.
        out.extend(
            self.solve_reserved()
                .into_iter()
                .map(|(name, v)| (name, (None, v))),
        );
        out
    }
}

fn no_cpu(executor: &str) -> String {
    format!(
        "one CPU for {executor}: `core` in the platform file. It may run on any, and so delay \
         every thread"
    )
}

/// What is missing where a callback of `node` waits for client `ep`'s answer.
fn wait_of(node: &str, ep: &str) -> String {
    format!(
        "how long {node} waits for the answer of `cli.{ep}`: its contract says `call: \
         blocking`, and a wait inside a callback is not analysed"
    )
}

/// The longest a message from `from` takes to `to`, and what is missing for
/// that to be a bound.
fn transport(
    graph: &GlobalDataflowGraph,
    from: &str,
    to: &str,
    topic: Option<&str>,
) -> (f64, Option<String>) {
    let mut longest = 0.0;
    let mut unstated = None;
    for e in &graph.edges {
        if e.from != from || e.to != to || topic.is_some_and(|t| t != e.topic) {
            continue;
        }
        match e.max_transport_ms {
            Some(ms) => longest = f64::max(longest, ms),
            None => {
                unstated = Some(format!(
                    "how long {} takes from {from} to {to}: a link's `max_transport`",
                    e.topic
                ));
            }
        }
    }
    (longest, unstated)
}

/// The callbacks the contract states for `node`: one per timer path, and one
/// per subscription whether or not a path is triggered by it.
fn released(graph: &GlobalDataflowGraph, node: &str) -> Vec<Released> {
    let mut out: Vec<Released> = Vec::new();
    let Some(n) = graph.nodes.get(node) else {
        return out;
    };
    for (name, decl) in &n.paths {
        let mut push = |callback: String, by: By| match out.iter_mut().find(|c| c.name == callback)
        {
            Some(c) => c.paths.push(name.clone()),
            None => out.push(Released {
                name: callback,
                by,
                paths: vec![name.clone()],
            }),
        };
        match decl.effective_trigger() {
            EffectiveTrigger::Timer { rate_hz } if rate_hz > 0.0 => {
                let jitter = decl.timer_jitter().and_then(|j| j.ms()).unwrap_or(0.0);
                push(
                    name.clone(),
                    By::Timer(Arrival {
                        period: callback_ranks::period_ns(rate_hz),
                        jitter: up(jitter),
                    }),
                );
            }
            EffectiveTrigger::Input(endpoints) => {
                for e in endpoints {
                    push(e.clone(), By::Topic(e));
                }
            }
            // At start-up, before the system is judged.
            EffectiveTrigger::Once => {}
            _ => push(
                name.clone(),
                By::Unknown(format!(
                    "how often {node}/{name} runs: its trigger states no rate"
                )),
            ),
        }
    }
    for e in n.subscribers.keys() {
        if !out.iter().any(|c| matches!(&c.by, By::Topic(t) if t == e)) {
            out.push(Released {
                name: e.clone(),
                by: By::Topic(e.clone()),
                paths: vec![],
            });
        }
    }
    out
}

/// The response times of every path that a real-time thread runs, and of the event
/// chains. Empty when the plan has none or is not for Linux. `ranks`
/// is the order in which play_launch's containers run their callbacks.
pub fn responses(
    index: &ManifestIndex,
    plan: &DerivedSchedPlan,
    costs: &Costs,
    host: &Host,
    containers: &Containers,
    ranks: &CallbackRanks,
) -> Responses {
    let graph = build_global_graph(index);
    let of = |index: &ManifestIndex, graph: &GlobalDataflowGraph| {
        let (plan, target) = (&plan.plan, &plan.target);
        responses_of(index, graph, plan, target, costs, host, containers, ranks)
    };
    let mut out = of(index, &graph);
    let (index, graph, unstated) = as_if_waiting(index, graph);
    if !unstated.is_empty() && !out.paths.is_empty() {
        out.name_unstated_calls(&of(&index, &graph), &unstated);
    }
    out
}

/// The same contracts with every client that states no `call` made to wait,
/// and what is then missing for each, with the client's name.
fn as_if_waiting(
    index: &ManifestIndex,
    mut graph: GlobalDataflowGraph,
) -> (ManifestIndex, GlobalDataflowGraph, BTreeMap<String, String>) {
    let mut index = index.clone();
    let mut unstated = BTreeMap::new();
    let mut note = |node: &str, ep: &str| {
        unstated.insert(wait_of(node, ep), format!("{node}/cli.{ep}"));
    };
    for (fqn, n) in &mut graph.nodes {
        for (ep, c) in n.clients.iter_mut().filter(|(_, c)| c.call.is_none()) {
            c.call = Some(CallMode::Blocking);
            note(fqn, ep);
        }
    }
    for action in index.actions.values_mut() {
        for client in &action.clients {
            if let Some((node, ep)) = client.rsplit_once('/')
                && !action.client_calls.contains_key(client)
            {
                action
                    .client_calls
                    .insert(client.clone(), CallMode::Blocking);
                note(node, ep);
            }
        }
    }
    (index, graph, unstated)
}

/// The same for a plan that is still a candidate (`sched_search`).
#[allow(clippy::too_many_arguments)]
pub(super) fn responses_of(
    index: &ManifestIndex,
    graph: &GlobalDataflowGraph,
    plan: &ResolvedTaskTable,
    target: &str,
    costs: &Costs,
    host: &Host,
    containers: &Containers,
    ranks: &CallbackRanks,
) -> Responses {
    if !matches!(target, "posix" | "native") || real_time(plan).is_empty() {
        return Responses::default();
    }
    let builder = Builder::new(graph, index, plan, costs, host, containers, ranks);
    let verdicts = builder.solve();
    let mut out = Responses::default();
    for (&node, callbacks) in &builder.callbacks {
        let Some(place) = builder.place(node) else {
            continue;
        };
        for (path, decl) in graph.nodes.get(node).iter().flat_map(|n| &n.paths) {
            // A path that several messages release takes as long as the slowest.
            let slowest = callbacks
                .iter()
                .filter(|c| c.paths.contains(path))
                .filter_map(|c| verdicts.get(&format!("{node}/{}", c.name)))
                .max_by_key(|(_, v)| match &v.outcome {
                    Outcome::Bounded(x) => (0, *x),
                    Outcome::Unbounded { known, .. } => (1, known.unwrap_or(Ns::MAX)),
                    Outcome::Overloaded | Outcome::Unsettled => (2, 0),
                });
            let Some((cpu, v)) = slowest else {
                continue;
            };
            // The soonest any of them can end.
            let best = callbacks
                .iter()
                .filter(|c| c.paths.contains(path))
                .filter_map(|c| verdicts.get(&format!("{node}/{}", c.name)))
                .map(|(_, v)| v.best)
                .min()
                .unwrap_or(0);
            let kind = match &v.outcome {
                Outcome::Bounded(_) if place.reserved => Kind::Bounded {
                    row: "R6",
                    why: "a reservation is a budget, outside the proof; its partition passes \
                          a density test"
                        .into(),
                },
                Outcome::Bounded(_) if place.cluster.is_some() => Kind::Bounded {
                    row: "R7",
                    why: "free on several CPUs, bounded by global fixed priority \
                          (Bertogna-Cirinei), standard analysis"
                        .into(),
                },
                Outcome::Bounded(_) => {
                    let rows = builder.rows.borrow();
                    let mine: Vec<&(&'static str, Option<String>)> = callbacks
                        .iter()
                        .filter(|c| c.paths.contains(path))
                        .filter_map(|c| rows.get(&format!("{node}/{}", c.name)))
                        .collect();
                    match mine
                        .iter()
                        .find_map(|(row, why)| Some((*row, why.clone()?)))
                    {
                        Some((row, why)) => Kind::Bounded { row, why },
                        None => match mine.first() {
                            Some((row, None)) => Kind::Proved { row },
                            _ => Kind::Bounded {
                                row: "-",
                                why: "no row of the realization map names it".into(),
                            },
                        },
                    }
                }
                _ => Kind::NotBounded,
            };
            let names: Vec<String> = callbacks
                .iter()
                .filter(|c| c.paths.contains(path))
                .map(|c| format!("{node}/{}", c.name))
                .collect();
            let of_message = {
                let messages = builder.messages.borrow();
                let mine: Option<Vec<Message>> =
                    names.iter().map(|n| messages.get(n).copied()).collect();
                mine.filter(|m| !m.is_empty() && matches!(kind, Kind::Bounded { .. }))
                    .map(|m| {
                        if m.contains(&Message::Unstated) {
                            Message::Unstated
                        } else {
                            Message::Claimed
                        }
                    })
            };
            out.paths.push(PathResponse {
                callbacks: names,
                lean: false,
                message: of_message,
                assumes: Vec::new(),
                node: node.to_string(),
                path: path.clone(),
                cpu: *cpu,
                priority: place.task.priority.level().unwrap_or(0),
                max_latency_ms: decl.max_latency.as_ref().and_then(|b| b.ms()),
                outcome: v.outcome.clone(),
                shares: v.shares.clone(),
                best,
                max_jitter_ms: decl.max_jitter.as_ref().and_then(|b| b.ms()),
                kind,
            });
        }
    }
    if builder
        .callbacks
        .keys()
        .any(|n| graph.nodes.get(*n).is_some_and(|g| !g.clients.is_empty()))
    {
        out.premises.insert(CLIENT_RESPONSE_PREMISE.to_string());
    }
    out.chains = chains(index, graph, &out.paths);
    out.cases = builder.cases.take();
    out.shares = builder.shares.take();
    out.parameter_services = host.parameter_services().map(|(_, _, from)| from);
    if builder.placed.values().any(|p| p.cluster.is_some()) {
        out.premises.insert(cluster::GLOBAL_FP_PREMISE.to_string());
    }
    if !builder.reserved().is_empty() {
        out.premises.insert(cluster::GLOBAL_EDF_PREMISE.to_string());
        if let Fact::Known((m, from)) = host.reservation_cpus() {
            out.premises
                .insert(format!("the reservation partition has {m} CPU(s) ({from})"));
        }
    }
    out
}

/// Each event chain on the route its budget is judged on, with every path's
/// declared `max_latency` replaced by its response time.
fn chains(
    index: &ManifestIndex,
    graph: &GlobalDataflowGraph,
    paths: &[PathResponse],
) -> Vec<ChainResponse> {
    let of: BTreeMap<(&str, &str), &PathResponse> = paths
        .iter()
        .map(|p| ((p.node.as_str(), p.path.as_str()), p))
        .collect();
    let mut analysed = graph.clone();
    for (fqn, n) in &mut analysed.nodes {
        for (name, decl) in &mut n.paths {
            let window = of
                .get(&(fqn.as_str(), name.as_str()))
                .and_then(|p| match &p.outcome {
                    Outcome::Bounded(x) => Some(*x),
                    Outcome::Unbounded { known, .. } => *known,
                    Outcome::Overloaded | Outcome::Unsettled => None,
                });
            if let Some(x) = window {
                let value = ros_launch_manifest_types::duration::Duration::from_nanos(x as i64);
                decl.max_latency = Some(spelled(Context::Path, "max_latency", value));
            }
        }
    }
    let mut out = Vec::new();
    for sp in &index.scope_paths {
        let Some(max_latency_ms) = sp.path.max_latency.as_ref().and_then(|b| b.ms()) else {
            continue;
        };
        let moded = analysed.running_in(&sp.path.in_mode);
        let subgraph = subgraph_for_scope_path(
            &moded,
            subtree_scope_ids(index, sp.scope_id),
            &sp.input_topics,
            &sp.output_topics,
        );
        let Some(cp) = critical_path(&subgraph, sp.path.chain_route()) else {
            continue;
        };
        let mut missing = BTreeSet::new();
        let mut any = false;
        // Every branch the total was decided over, not the route alone: the
        // search reads an unstated step as 0, so its branch loses to a stated
        // one and can still be the longer.
        for (node, path) in &cp.decided.vertices {
            match path.as_deref().and_then(|p| of.get(&(node.as_str(), p))) {
                Some(p) => {
                    any = true;
                    match &p.outcome {
                        Outcome::Bounded(_) => {}
                        Outcome::Unbounded { missing: m, .. } => missing.extend(m.iter().cloned()),
                        Outcome::Overloaded => {
                            missing.insert(format!("a free CPU for {node}: it is overloaded"));
                        }
                        Outcome::Unsettled => {
                            missing.insert(format!("{UNSETTLED} for {node}"));
                        }
                    }
                }
                None => {
                    missing.insert(format!(
                        "a response time for {node}: it is not a real-time node"
                    ));
                }
            }
        }
        for (from, to) in &cp.decided.hops {
            missing.extend(transport(&moded, from, to, None).1);
        }
        // No hop was analysed: `chain-latency` says all there is.
        if !any {
            continue;
        }
        missing.extend(
            cp.decided
                .unknown_reads
                .iter()
                .map(|r| format!("how long {r} waits for its trigger")),
        );
        // The best case on the route: a hop's best case, nothing for the
        // stimulus (the chain starts at its publication), a link or a clock.
        // On an earliest route another branch may deliver sooner.
        let best_ms = (sp.path.chain_route() == ChainRoute::Latest).then(|| {
            let ns: Ns = cp
                .vertices
                .iter()
                .filter(|v| !subgraph.stimulus_paths.contains(*v))
                .map(|(node, path)| {
                    let Some(path) = path.as_deref() else {
                        return 0;
                    };
                    match of.get(&(node.as_str(), path)) {
                        Some(p) => p.best,
                        None => graph
                            .nodes
                            .get(node)
                            .and_then(|n| n.paths.get(path))
                            .and_then(|d| d.min_latency.as_ref()?.ms())
                            .map_or(0, down),
                    }
                })
                .sum();
            ns as f64 / MS
        });
        out.push(ChainResponse {
            scope_id: sp.scope_id,
            name: sp.path_name.clone(),
            max_latency_ms,
            hops: cp
                .vertices
                .iter()
                .filter(|v| !subgraph.stimulus_paths.contains(*v))
                .filter_map(|(node, path)| Some((node.clone(), path.clone()?)))
                .collect(),
            route: cp.nodes,
            total_ms: cp.total_ms,
            missing: missing.into_iter().collect(),
            best_ms,
            max_jitter_ms: sp.path.max_jitter.as_ref().and_then(|b| b.ms()),
            assumes: Vec::new(),
        });
    }
    out
}

impl Responses {
    /// Judge the proved bounds against the premises a recorded run read
    /// (`premises.json`; realization map 5.3). Every premise must read held:
    /// one that failed or was not shown lowers each proved bound to bounded,
    /// naming it, and so does a run that recorded none. Where all held, the
    /// bounds stay proved for that run's window only.
    pub fn against_run(&mut self, run: &std::path::Path) {
        let file = run.join("premises.json");
        let read: Result<RunPremises, String> = std::fs::read_to_string(&file)
            .map_err(|e| format!("{} could not be read ({e})", file.display()))
            .and_then(|t| {
                serde_json::from_str(&t)
                    .map_err(|e| format!("{} is unreadable ({e})", file.display()))
            })
            .and_then(|p: RunPremises| {
                if p.format == 1 {
                    Ok(p)
                } else {
                    Err(format!("{} has format {}, not 1", file.display(), p.format))
                }
            });
        let why = match &read {
            Err(e) => Some(format!("the run's premises were not read: {e}")),
            Ok(p) => {
                let window = format!(
                    "the run at {} ({} to {})",
                    run.display(),
                    utc(p.run.start_unix_ms),
                    utc(p.run.end_unix_ms)
                );
                let not_held: Vec<String> = p
                    .premises
                    .iter()
                    .filter(|q| q.status != "held")
                    .map(|q| format!("{} {} ({})", q.premise, q.status, q.detail))
                    .collect();
                let missing: Vec<&str> = RUN_PREMISES
                    .into_iter()
                    .filter(|n| !p.premises.iter().any(|q| q.premise == *n))
                    .collect();
                if not_held.is_empty() && missing.is_empty() {
                    self.backed_by = Some(format!(
                        "every premise a run can show held on {window}; the proved bounds are \
                         backed for that run only"
                    ));
                    None
                } else {
                    let mut parts = not_held;
                    parts.extend(missing.iter().map(|m| format!("{m} not recorded")));
                    Some(format!("on {window}: {}", parts.join("; ")))
                }
            }
        };
        let Some(why) = why else {
            return;
        };
        for p in &mut self.paths {
            if let Kind::Proved { row } = p.kind {
                p.kind = Kind::Bounded {
                    row,
                    why: format!("a premise was not shown to hold {why}"),
                };
            }
        }
    }

    /// What the plan does not keep. A warning and never an error: a response
    /// time is an upper bound, so one past its limit shows that the limit is
    /// not proved, not that it will be missed.
    /// The certificates as JSON Lines, ros-contract's `rta-check` format.
    pub fn certificates(&self) -> String {
        self.cases
            .iter()
            .map(|(c, _)| serde_json::to_string(c).expect("a case serializes") + "\n")
            .collect()
    }

    /// Have ros-contract's Lean checker judge the certificate of every proved bound:
    /// a path is accepted only when every claim of its callbacks is answered
    /// `bounded`. A claim it does not accept makes the path bounded, not
    /// proved, and is an error; with no checker, the closing note says the
    /// plan was not checked.
    pub fn check_with_lean(&mut self, checker: &Checker) {
        if !self
            .paths
            .iter()
            .any(|p| matches!(p.kind, Kind::Proved { .. }) || p.message == Some(Message::Claimed))
        {
            return;
        }
        let exe = match checker {
            Checker::Absent(why) => {
                self.lean = Some(format!(
                    "Lean: the certificates of this plan were not checked ({why}), so no bound \
                     is reported as accepted"
                ));
                return;
            }
            Checker::Found(exe) => exe,
        };
        let answers = match run_checker(exe, &self.certificates()) {
            Ok(a) => a,
            Err(e) => {
                self.lean_rejected
                    .push(("rta-check".into(), format!("{}: {e}", exe.display())));
                self.lower_proved("ros-contract's Lean checker could not be run");
                return;
            }
        };
        // (callback, answer)
        let mut by_callback: BTreeMap<&str, String> = BTreeMap::new();
        for (case, names) in &self.cases {
            for claim in &case.claims {
                let answer = answers
                    .get(&(case.id.clone(), claim.task))
                    .cloned()
                    .unwrap_or_else(|| "no answer".into());
                if let Some(n) = names.get(claim.task) {
                    by_callback.insert(n, answer);
                }
            }
        }
        // Of proved bounds, and of those with a message on their CPU.
        let (mut accepted, mut claimed) = ([0, 0], [0, 0]);
        for p in &mut self.paths {
            let (row, of) = match (&p.kind, p.message) {
                (Kind::Proved { row }, _) => (*row, 0),
                (Kind::Bounded { row, .. }, Some(Message::Claimed)) => (*row, 1),
                _ => continue,
            };
            let answered: Vec<(&String, Option<&String>)> = p
                .callbacks
                .iter()
                .map(|c| (c, by_callback.get(c.as_str())))
                .collect();
            claimed[of] += answered.len();
            let refused: Vec<String> = answered
                .iter()
                .filter(|(_, a)| a.is_some_and(|a| a != "bounded") || a.is_none())
                .map(|(c, a)| format!("{c}: {}", a.map_or("no claim", |a| a.as_str())))
                .collect();
            if refused.is_empty() {
                p.lean = true;
                accepted[of] += answered.len();
                continue;
            }
            self.lean_rejected.push((
                format!("nodes.{}.paths.{}", p.node, p.path),
                format!(
                    "{}/{}: ros-contract's Lean checker did not accept its certificate ({})",
                    p.node,
                    p.path,
                    refused.join(", ")
                ),
            ));
            p.kind = Kind::Bounded {
                row,
                why: "ros-contract's Lean checker did not accept its certificate".into(),
            };
        }
        let mut note = format!(
            "Lean: ros-contract's checker ({}) accepted {} of {} claims of the proved bounds",
            exe.display(),
            accepted[0],
            claimed[0]
        );
        if claimed[1] > 0 {
            note += &format!(
                ", and the arithmetic of {} of {} claims beside a message",
                accepted[1], claimed[1]
            );
        }
        self.lean = Some(note);
    }

    fn lower_proved(&mut self, why: &str) {
        for p in &mut self.paths {
            if let Kind::Proved { row } = p.kind {
                p.kind = Kind::Bounded {
                    row,
                    why: why.into(),
                };
            }
        }
    }

    /// The other callbacks whose response time does not settle, for `p`'s row.
    fn unsettled_with(&self, p: &PathResponse) -> String {
        let others: Vec<String> = self
            .paths
            .iter()
            .filter(|o| matches!(o.outcome, Outcome::Unsettled))
            .filter(|o| (&o.node, &o.path) != (&p.node, &p.path))
            .map(|o| format!("{}/{}", o.node, o.path))
            .collect();
        if others.is_empty() {
            String::new()
        } else {
            format!(", together with {}", others.join(", "))
        }
    }

    pub fn diagnostics(&self) -> Vec<Diagnostic> {
        let warning = |rule: &str, path: String, message: String| Diagnostic {
            rule_id: rule.into(),
            severity: Severity::Warning,
            message,
            path,
            span: None,
        };
        let mut out = Vec::new();
        for share in &self.shares {
            let cpu = share.cpu.map_or_else(
                || "the CPUs of the real-time threads with no CPU of their own".to_string(),
                |c| format!("CPU {c}"),
            );
            let ms = |ns: Ns| ns as f64 / MS;
            out.push(match &share.verdict {
                ShareVerdict::Starves { most, period } => warning(
                    "best-effort-starved",
                    "overrides".into(),
                    format!(
                        "real-time work on {cpu} can take {} of every {:.0} ms, and the host's \
                         limit on real-time work is off (sched_rt_runtime_us -1), so a \
                         best-effort thread there can get no time at all. Move best-effort work \
                         off it (a CPU partition), or turn the limit on",
                        most.map_or("all".to_string(), |w| format!("{:.2} ms", ms(w))),
                        ms(*period)
                    ),
                ),
                ShareVerdict::Throttled { runtime, period } => warning(
                    "rt-throttle-engages",
                    "overrides".into(),
                    format!(
                        "real-time work on {cpu} can use more than the host's limit on it, \
                         {:.0} ms of every {:.0} ms (sched_rt_runtime_us), so the kernel can \
                         stop a real-time node partway and give the rest of the period to \
                         best-effort threads",
                        ms(*runtime),
                        ms(*period)
                    ),
                ),
                ShareVerdict::Unread => Diagnostic {
                    rule_id: "best-effort-share-unread".into(),
                    severity: Severity::Info,
                    path: "overrides".into(),
                    span: None,
                    message: "what real-time work leaves for best-effort threads is not judged: \
                              the host's limit on real-time work (sched_rt_runtime_us) was not \
                              read. Pass `--host` with the host_model.json of a run on the \
                              target"
                        .into(),
                },
                ShareVerdict::Unbounded { missing } => Diagnostic {
                    rule_id: "best-effort-share-unbounded".into(),
                    severity: Severity::Info,
                    path: "overrides".into(),
                    span: None,
                    message: format!(
                        "what real-time work on {cpu} leaves for best-effort threads is NOT \
                         BOUNDED, and the host's limit on real-time work is off: missing {}",
                        missing.join(", ")
                    ),
                },
            });
        }
        for (path, message) in &self.lean_rejected {
            out.push(Diagnostic {
                rule_id: "response-certificate-rejected".into(),
                severity: Severity::Error,
                message: message.clone(),
                path: path.clone(),
                span: None,
            });
        }
        for p in &self.paths {
            let at = format!("nodes.{}.paths.{}.max_latency", p.node, p.path);
            let reasons = || {
                let parts: Vec<String> = p.shares.iter().take(4).map(share).collect();
                parts.join(", ")
            };
            match &p.outcome {
                Outcome::Overloaded => out.push(warning(
                    "response-time",
                    at,
                    format!(
                        "{}/{} has no response time: the real-time work at its priority and \
                         above needs a whole CPU or more ({})",
                        p.node,
                        p.path,
                        reasons()
                    ),
                )),
                Outcome::Unsettled => out.push(warning(
                    "response-time",
                    at,
                    format!(
                        "{}/{} has no response time: the calculation does not settle{}. The CPU \
                         need not be full. The calculation counts the time a message is on its way \
                         as CPU time, and nodes that wait for each other's messages and also delay \
                         each other raise each other's figures ({})",
                        p.node,
                        p.path,
                        self.unsettled_with(p),
                        reasons()
                    ),
                )),
                Outcome::Bounded(x) | Outcome::Unbounded { known: Some(x), .. } => {
                    if let Some(max) = p.max_latency_ms
                        && *x as f64 / MS > max
                    {
                        out.push(warning(
                            "response-time",
                            at,
                            format!(
                                "{}/{} can take {:.2} ms from its release, past its max_latency \
                                 {max} ms{}{}",
                                p.node,
                                p.path,
                                *x as f64 / MS,
                                Some(reasons())
                                    .filter(|r| !r.is_empty())
                                    .map_or(String::new(), |r| format!(": {r}")),
                                if matches!(p.outcome, Outcome::Unbounded { .. }) {
                                    ". Facts are missing, so it can take longer still"
                                } else {
                                    ""
                                }
                            ),
                        ));
                    }
                }
                Outcome::Unbounded { known: None, .. } => {}
            }
        }
        // What backs each bound (realization map, section 2), so that
        // `--format json` carries the kind beside the table's.
        for p in &self.paths {
            if p.kind == Kind::NotBounded {
                continue;
            }
            out.push(Diagnostic {
                rule_id: "response-kind".into(),
                severity: Severity::Info,
                message: format!("{}/{}: {}", p.node, p.path, p.describe()),
                path: format!("nodes.{}.paths.{}", p.node, p.path),
                span: None,
            });
        }
        // #0128: a bounded response time and a best case bound how much it
        // varies. Past `max_jitter` that bound proves nothing, so a warning.
        for p in &self.paths {
            let (Outcome::Bounded(x), Some(max)) = (&p.outcome, p.max_jitter_ms) else {
                continue;
            };
            let spread = x.saturating_sub(p.best) as f64 / MS;
            if spread > max {
                out.push(warning(
                    "response-jitter",
                    format!("nodes.{}.paths.{}.max_jitter", p.node, p.path),
                    format!(
                        "{}/{}'s response time can vary by up to {spread:.2} ms (from {:.2} ms \
                         to {:.2} ms), past its max_jitter {max} ms{}",
                        p.node,
                        p.path,
                        p.best as f64 / MS,
                        *x as f64 / MS,
                        if p.best == 0 {
                            "; with no min_latency its best case is taken as 0"
                        } else {
                            ""
                        }
                    ),
                ));
            }
        }
        for c in &self.chains {
            let (true, Some(max)) = (c.missing.is_empty(), c.max_jitter_ms) else {
                continue;
            };
            let best = c.best_ms.unwrap_or(0.0);
            let spread = c.total_ms - best;
            if spread > max + 1e-9 {
                out.push(warning(
                    "chain-response-jitter",
                    format!("event_chains.{}.max_jitter", c.name),
                    format!(
                        "event chain '{}' (scope {}) can vary by up to {spread:.2} ms with each \
                         hop's response time (from {best:.2} ms to {:.2} ms), past its \
                         max_jitter {max} ms{}",
                        c.name,
                        c.scope_id,
                        c.total_ms,
                        match c.best_ms {
                            None => "; on an earliest route its best case is taken as 0",
                            Some(0.0) => {
                                "; with no min_latency on its hops its best case is taken as 0"
                            }
                            Some(_) => "",
                        }
                    ),
                ));
            }
        }
        for c in self.chains.iter().filter(|c| c.total_ms > c.max_latency_ms) {
            out.push(warning(
                "chain-response-time",
                format!("event_chains.{}", c.name),
                format!(
                    "event chain '{}' (scope {}) can take {:.2} ms with each hop's response \
                     time, past its max_latency {} ms: {}",
                    c.name,
                    c.scope_id,
                    c.total_ms,
                    c.max_latency_ms,
                    c.route.join(" -> ")
                ),
            ));
        }
        out
    }

    /// Name, on each bound, the unstated calls it rests on: those without which
    /// `waiting`, where they all wait, has none.
    fn name_unstated_calls(&mut self, waiting: &Responses, unstated: &BTreeMap<String, String>) {
        let named = |missing: &[String]| -> Vec<String> {
            missing
                .iter()
                .filter_map(|m| unstated.get(m).cloned())
                .collect()
        };
        for (p, w) in self.paths.iter_mut().zip(&waiting.paths) {
            if let (Outcome::Bounded(_), Outcome::Unbounded { missing, .. }) =
                (&p.outcome, &w.outcome)
            {
                p.assumes = named(missing);
            }
        }
        for (c, w) in self.chains.iter_mut().zip(&waiting.chains) {
            if c.missing.is_empty() {
                c.assumes = named(&w.missing);
            }
        }
    }

    /// The table `check --explain` prints; empty without a real-time path.
    pub fn render(&self) -> String {
        if self.paths.is_empty() {
            return String::new();
        }
        let assumed = |clients: &[String]| match clients {
            [] => String::new(),
            c => format!(
                "             assumes that no callback waits for the answer of {}: state `call`\n",
                c.join(", ")
            ),
        };
        let mut notes: Vec<&String> = Vec::new();
        for m in self
            .paths
            .iter()
            .filter_map(|p| match &p.outcome {
                Outcome::Unbounded { missing, .. } => Some(missing),
                _ => None,
            })
            .chain(self.chains.iter().map(|c| &c.missing))
            .flatten()
        {
            if !notes.contains(&m) {
                notes.push(m);
            }
        }
        let cite = |missing: &[String]| {
            let mut n: Vec<usize> = missing
                .iter()
                .filter_map(|m| notes.iter().position(|n| *n == m))
                .map(|i| i + 1)
                .collect();
            n.sort_unstable();
            let n: Vec<String> = n.iter().map(ToString::to_string).collect();
            format!("NOT BOUNDED: missing {}", n.join(", "))
        };
        let limit = |x: f64, max: Option<f64>| match max {
            Some(m) if x > m => format!("LATE, past {m} ms"),
            Some(m) => format!("within {m} ms"),
            None => "no max_latency to judge".into(),
        };
        let jitter = |spread: f64, max: f64| {
            if spread > max + 1e-9 {
                format!("; varies by up to {spread:.2} ms, past max_jitter {max} ms")
            } else {
                format!("; varies by at most {spread:.2} ms, within max_jitter {max} ms")
            }
        };
        let mut out =
            String::from("\n-- Response times of the real-time callbacks (--explain) --\n");
        for p in &self.paths {
            let place = match p.cpu {
                Some(c) => format!("CPU {c}, priority {}", p.priority),
                None => format!("any CPU, priority {}", p.priority),
            };
            let (time, verdict) = match &p.outcome {
                Outcome::Bounded(x) => {
                    let ms = *x as f64 / MS;
                    let mut verdict = limit(ms, p.max_latency_ms);
                    if let Some(j) = p.max_jitter_ms {
                        verdict.push_str(&jitter(x.saturating_sub(p.best) as f64 / MS, j));
                    }
                    (format!("{ms:.2} ms"), verdict)
                }
                Outcome::Unbounded { missing, known } => (
                    known.map_or("?".into(), |x| format!("over {:.2} ms", x as f64 / MS)),
                    cite(missing),
                ),
                Outcome::Overloaded => ("?".into(), "OVERLOADED: the CPU is full".into()),
                Outcome::Unsettled => (
                    "?".into(),
                    format!(
                        "NOT BOUNDED: the calculation does not settle{}, though the CPU need not \
                         be full",
                        self.unsettled_with(p)
                    ),
                ),
            };
            out.push_str(&format!(
                "  {}/{}  [{place}]\n             {time}  {verdict}\n",
                p.node, p.path
            ));
            if p.kind != Kind::NotBounded {
                out.push_str(&format!("             {}\n", p.describe()));
            }
            out.push_str(&assumed(&p.assumes));
            let shares: Vec<String> = p.shares.iter().map(share).collect();
            if !shares.is_empty() {
                out.push_str(&format!("             = {}\n", shares.join(" + ")));
            }
        }
        for c in &self.chains {
            let verdict = if c.missing.is_empty() {
                format!(
                    "{:.2} ms  {}{}",
                    c.total_ms,
                    limit(c.total_ms, Some(c.max_latency_ms)),
                    c.max_jitter_ms.map_or(String::new(), |j| jitter(
                        c.total_ms - c.best_ms.unwrap_or(0.0),
                        j
                    ))
                )
            } else {
                format!("over {:.2} ms  {}", c.total_ms, cite(&c.missing))
            };
            out.push_str(&format!(
                "  event chain {}\n             {verdict}\n{}",
                c.name,
                assumed(&c.assumes)
            ));
        }
        if !notes.is_empty() {
            out.push_str("  Missing:\n");
            for (i, n) in notes.iter().enumerate() {
                out.push_str(&format!("  {:>4}. {n}\n", i + 1));
            }
        }
        out.push_str(&format!(
            "  Taken as given: callbacks do not block, a node runs one executor thread and publishes \
             once per run, and it has no callback the contract does not state. Its executor wakes \
             up only for a callback. The stated costs \
             include the whole callback and the executor's own work until the next one. A budget \
             from `play_launch measure` holds that for the container it was measured in; one \
             written by hand, or measured before 0.47, has to. {} \
             `callbacks.json` of a run lists every callback and each one that blocked.\n",
            match &self.parameter_services {
                Some(from) => format!(
                    "Counted: each node's parameter services ({from}). Not counted: \
                     /parameter_events, where a node subscribes to it."
                ),
                None => "Not counted: the parameter services and /parameter_events, which \
                         every rclcpp node also answers (state `terms.parameter_services` to \
                         count them)."
                    .to_string(),
            }
        ));
        for p in &self.premises {
            out.push_str(&format!("  Taken as given too: {p}.\n"));
        }
        if self
            .paths
            .iter()
            .any(|p| matches!(p.kind, Kind::Proved { .. }))
        {
            out.push_str(PROVED_NOTE);
        }
        if let Some(l) = &self.lean {
            out.push_str(&format!("  {l}.\n"));
        }
        if let Some(b) = &self.backed_by {
            out.push_str(&format!("  Against a run: {b}.\n"));
        }
        out
    }
}

/// Run `rta-check` on `input`: each claim's answer by (case id, task), an
/// `unanalysable` reason as `unanalysable: <why>`.
fn run_checker(exe: &Path, input: &str) -> eyre::Result<BTreeMap<(String, usize), String>> {
    use std::io::Write;
    let mut child = std::process::Command::new(exe)
        .stdin(std::process::Stdio::piped())
        .stdout(std::process::Stdio::piped())
        .spawn()?;
    // Written from a thread: the checker answers as it reads.
    let mut stdin = child.stdin.take().expect("piped");
    let owned = input.to_string();
    let writer = std::thread::spawn(move || stdin.write_all(owned.as_bytes()));
    let out = child.wait_with_output()?;
    writer
        .join()
        .map_err(|_| eyre::eyre!("writing to it panicked"))??;
    let text = String::from_utf8_lossy(&out.stdout);
    let mut answers = BTreeMap::new();
    for line in text.lines() {
        let v: serde_json::Value = serde_json::from_str(line)?;
        if let Some(e) = v.get("error") {
            eyre::bail!("it refused a case: {e}");
        }
        let id = v["id"].as_str().unwrap_or_default().to_string();
        let task = v["task"].as_u64().unwrap_or(u64::MAX) as usize;
        let answer = match &v["answer"] {
            serde_json::Value::String(s) => s.clone(),
            serde_json::Value::Object(o) => o
                .iter()
                .map(|(k, why)| format!("{k}: {}", why.as_str().unwrap_or_default()))
                .collect(),
            other => other.to_string(),
        };
        answers.insert((id, task), answer);
    }
    if !out.status.success() {
        eyre::bail!("it exited with {}", out.status);
    }
    Ok(answers)
}

fn share(s: &Share) -> String {
    let ms = s.total as f64 / MS;
    if s.times > 1 {
        format!("{} {ms:.2} ms in {} runs", s.name, s.times)
    } else {
        format!("{} {ms:.2} ms", s.name)
    }
}

/// Make each run of callback `name` as much longer as `work` costs.
fn add_to(callbacks: &mut [Callback], name: &str, work: &Fact<(Ns, Arrival)>) {
    for c in callbacks.iter_mut().filter(|c| c.name == name) {
        c.cost = match (&c.cost, work) {
            (Fact::Known(c), Fact::Known((l, _))) => Fact::Known(c + l),
            (Fact::Missing(m), _) | (_, Fact::Missing(m)) => Fact::Missing(m.clone()),
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ros::{host_terms::tests as hosts, launch_dump::LaunchDump, sched_loader};

    const LAUNCH: &str = r#"<launch>
  <node pkg="p" exec="lidar" name="lidar"/>
  <node pkg="p" exec="detect" name="detect"/>
  <node pkg="p" exec="brake" name="brake"/>
</launch>"#;

    /// lidar 2 ms each 20 ms, then detect 8 ms, then brake 3 ms.
    const CONTRACT: &str = r#"
nodes:
  lidar:
    pub: { scan: {} }
    paths:
      sample: { trigger: { timer: { rate: 50Hz } }, output: [scan], max_latency: 5ms }
  detect:
    sub: { scan: { link: local } }
    pub: { obstacles: {} }
    paths:
      detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }
  brake:
    sub: { obstacles: { link: local } }
    pub: { cmd: {} }
    paths:
      brake: { trigger: { input: [obstacles] }, output: [cmd], max_latency: 15ms }
event_chains:
  stop: { trigger: { input: [/scan] }, output: [/cmd], max_latency: 60ms }
links:
  local: { max_transport: 1ms }
topics:
  /scan: { type: std_msgs/msg/Header, pub: [lidar/scan], sub: [detect/scan] }
  /obstacles: { type: std_msgs/msg/Header, pub: [detect/obstacles], sub: [brake/obstacles] }
  /cmd: { type: std_msgs/msg/Header, pub: [brake/cmd] }
"#;

    const PLAN: &str = r#"
target: posix
priority_assignment: manual
resources: { rt_priority_band: { min: 10, max: 40 } }
overrides:
  lidar: { sched_class: SCHED_FIFO, priority: 30, core: 2, budget: 2ms }
  detect: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 8ms }
  brake: { sched_class: SCHED_FIFO, priority: 25, core: 2, budget: 3ms }
"#;

    /// A PREEMPT_RT host with nothing else to charge.
    const QUIET: &str = "terms:\n  \
         kernel_blocking: { longest: 0us, source: test }\n  \
         interrupts: { cost: 0us, period: 10ms, source: test }\n  \
         middleware_threads: { cost: 0us, period: 10ms, source: test }\n  \
         middleware_locks: { longest: 0us, source: test, protocol: ceiling }\n  \
         release_overhead: { longest: 0us, source: test }\n";

    fn run(launch: &str, contract: &str, plan: &str, host: &[&str], isolated: bool) -> Responses {
        run_in(launch, contract, plan, host, isolated, false)
    }

    fn run_in(
        launch: &str,
        contract: &str,
        plan: &str,
        host: &[&str],
        isolated: bool,
        stock: bool,
    ) -> Responses {
        run_with(
            launch,
            contract,
            plan,
            host,
            crate::ros::composable_processes::ComposableProcesses::from_mode(isolated),
            stock,
        )
    }

    fn run_with(
        launch: &str,
        contract: &str,
        plan: &str,
        host: &[&str],
        processes: crate::ros::composable_processes::ComposableProcesses,
        stock: bool,
    ) -> Responses {
        let dir = tempfile::tempdir().unwrap();
        let at = |name: &str, text: &str| {
            let p = dir.path().join(name);
            std::fs::write(&p, text).unwrap();
            p
        };
        let launch = at("bringup.launch.xml", launch);
        at("bringup.contract.yaml", contract);
        let platform = at("bringup.system.posix.yaml", plan);
        let record = crate::verbs::parse_launch_file(&launch, Default::default()).unwrap();
        let dump: LaunchDump =
            serde_json::from_str(&serde_json::to_string(&record).unwrap()).unwrap();
        let index = crate::ros::manifest_loader::load_manifests(
            &dump,
            &crate::ros::manifest_loader::ContractSources {
                target: Default::default(),
                overlays: Vec::new(),
                provider: true,
                lock: Default::default(),
                composable_processes: processes,
                supervision: None,
                realization: None,
            },
        )
        .unwrap();
        assert!(
            index.load_diagnostics.is_empty(),
            "{:?}",
            index.load_diagnostics
        );
        let derived = sched_loader::check_sched(&dump, Some(&index), &platform, "posix").unwrap();
        let mut costs =
            Costs::of(&ros_launch_manifest_sched::parse_platform_file(&platform).unwrap());
        if !plan.contains("sleep_setup") {
            costs = costs.punctual(build_global_graph(&index).nodes.keys());
        }
        responses(
            &index,
            &derived,
            &costs,
            &hosts::host(host).unwrap(),
            &Containers::of(&dump, stock),
            &CallbackRanks::of_model(&super::super::sched_derive::pre_sched_model(
                &dump,
                Some(&index),
            )),
        )
    }

    fn quiet() -> Vec<String> {
        vec![hosts::model("6.8.0-rt", true, -1), QUIET.into()]
    }
    fn on_quiet(contract: &str, plan: &str) -> Responses {
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        run(LAUNCH, contract, plan, &q, false)
    }
    fn ms(r: &Responses, node: &str) -> Option<f64> {
        let p = r.paths.iter().find(|p| p.node == node).unwrap();
        match p.outcome {
            Outcome::Bounded(x) => Some(x as f64 / MS),
            _ => None,
        }
    }
    fn missing<'a>(r: &'a Responses, node: &str) -> Vec<&'a str> {
        let p = r.paths.iter().find(|p| p.node == node).unwrap();
        match &p.outcome {
            Outcome::Unbounded { missing, .. } => missing.iter().map(String::as_str).collect(),
            o => panic!("{node}: {o:?}"),
        }
    }

    /// #0128: a stated best case and the response time bound how much a path
    /// and a chain vary. detect 6 to 11 ms varies by 5, past 4; brake 2 to 5
    /// varies by 3, within 3. The chain's best case is its hops' (the stimulus
    /// costs nothing): 6 + 2 = 8 against 18, so 10 within 12 and past 8.
    #[test]
    fn a_stated_best_case_bounds_the_jitter() {
        let with = |chain_jitter: &str| {
            CONTRACT
                .replace(
                    "output: [obstacles], max_latency: 12ms",
                    "output: [obstacles], max_latency: 12ms, min_latency: 6ms, max_jitter: 4ms",
                )
                .replace(
                    "output: [cmd], max_latency: 15ms",
                    "output: [cmd], max_latency: 15ms, min_latency: 2ms, max_jitter: 3ms",
                )
                .replace(
                    "max_latency: 60ms }",
                    &format!("max_latency: 60ms, max_jitter: {chain_jitter} }}"),
                )
        };
        let r = on_quiet(&with("12ms"), PLAN);
        let best = |node: &str| r.paths.iter().find(|p| p.node == node).unwrap().best;
        assert_eq!(
            (best("/detect"), best("/brake"), best("/lidar")),
            (6_000_000, 2_000_000, 0)
        );
        assert_eq!(r.chains[0].best_ms, Some(8.0));
        let rules = |r: &Responses| {
            r.diagnostics()
                .into_iter()
                .filter(|d| d.rule_id.contains("jitter"))
                .map(|d| (d.rule_id, d.path, d.message))
                .collect::<Vec<_>>()
        };
        let d = rules(&r);
        assert_eq!(d.len(), 1, "{d:?}");
        assert_eq!(d[0].0, "response-jitter");
        assert_eq!(d[0].1, "nodes./detect.paths.detect.max_jitter");
        assert!(
            d[0].2.contains(
                "vary by up to 5.00 ms (from 6.00 ms to 11.00 ms), past its max_jitter 4 ms"
            ),
            "{}",
            d[0].2
        );
        let r = on_quiet(&with("8ms"), PLAN);
        let d = rules(&r);
        assert!(
            d.iter().any(|(rule, _, m)| rule == "chain-response-jitter"
                && m.contains("vary by up to 10.00 ms")),
            "{d:?}"
        );
        assert!(
            r.render()
                .contains("varies by at most 3.00 ms, within max_jitter 3 ms")
        );
    }

    /// With no best case stated it is 0: the jitter bound is the response
    /// time itself, looser but still a bound, and the message says why.
    #[test]
    fn with_no_best_case_the_jitter_is_the_response_time() {
        let contract = CONTRACT.replace(
            "output: [cmd], max_latency: 15ms",
            "output: [cmd], max_latency: 15ms, max_jitter: 4ms",
        );
        let r = on_quiet(&contract, PLAN);
        let d: Vec<_> = r
            .diagnostics()
            .into_iter()
            .filter(|d| d.rule_id == "response-jitter")
            .collect();
        assert_eq!(d.len(), 1, "{d:?}");
        assert!(
            d[0].message.contains("from 0.00 ms to 5.00 ms")
                && d[0]
                    .message
                    .contains("with no min_latency its best case is taken as 0"),
            "{}",
            d[0].message
        );
    }

    /// #0129: reserved nodes, by earliest deadline in their partition. The
    /// densities are 2/5 + 8/12 + 3/15 = 1.27: on one CPU no bound, on two
    /// (below 2 - 0.67) each path ends within its reservation's deadline,
    /// which is its declared max_latency. A subscription's stream must be
    /// stated, since a reservation is analysed for what it is told. A message
    /// waits below every reservation first, for the thread that receives it
    /// is not reserved (#263).
    #[test]
    fn reserved_nodes_end_by_their_deadline_when_the_partition_serves_them() {
        const RESERVED: &str = "target: posix
priority_assignment: deadline_monotonic
reservations: required
resources: { rt_priority_band: { min: 10, max: 40 } }
overrides:
  lidar: { budget: 2ms }
  detect: { budget: 8ms }
  brake: { budget: 3ms }
";
        let stated = CONTRACT
            .replace(
                "sub: { scan: { link: local } }",
                "sub: { scan: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
            )
            .replace(
                "sub: { obstacles: { link: local } }",
                "sub: { obstacles: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
            );
        let on = |contract: &str, cpus: u32| {
            let partition =
                format!("{QUIET}  reservation_partition: {{ cpus: {cpus}, source: test }}\n");
            let host = [hosts::model("6.8.0-rt", true, -1), partition];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, contract, RESERVED, &host, false)
        };
        let with = |release: &str, preempt: bool, quiet: String, contract: &str| {
            let partition =
                format!("{quiet}  reservation_partition: {{ cpus: 2, source: test }}\n");
            let host = [hosts::model(release, preempt, -1), partition];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, contract, RESERVED, &host, false)
        };
        let r = on(&stated, 2);
        assert_eq!(ms(&r, "/lidar"), Some(5.0));
        // A message waits 16.75 ms at most: every reservation twice, 26 ms,
        // and the monitor three times, 7.5 ms, on two CPUs.
        assert_eq!(ms(&r, "/detect"), Some(16.75 + 12.0));
        assert_eq!(ms(&r, "/brake"), Some(16.75 + 15.0));
        // What the receiving threads take is part of the wait: 0.1 ms three times
        // in 17.35 ms, on each of the two CPUs.
        let r = with(
            "6.8.0-rt",
            true,
            QUIET.replace(
                "middleware_threads: { cost: 0us",
                "middleware_threads: { cost: 100us",
            ),
            &stated,
        );
        assert_eq!(ms(&r, "/brake"), Some(17.35 + 15.0));
        let threads = "  middleware_threads: { cost: 0us, period: 10ms, source: test }\n";
        assert!(QUIET.contains(threads));
        let r = with("6.8.0-rt", true, QUIET.replace(threads, ""), &stated);
        let m = missing(&r, "/brake");
        assert!(
            m.iter()
                .any(|m| m.contains("CPU time of the middleware's own threads")),
            "{m:?}"
        );
        assert!(r.premises.iter().any(|p| p.contains("earliest deadline")));
        assert!(
            r.render()
                .contains("the reservation partition has 2 CPU(s) (test)")
        );

        let r = on(&stated, 1);
        assert!(
            missing(&r, "/detect")
                .iter()
                .any(|m| m.contains("densities add up to 1.267 on 1 CPU(s)")),
            "{:?}",
            missing(&r, "/detect")
        );
        // #314: what the test does not count, or was not told, is named.
        let line = "  interrupts: { cost: 0us, period: 10ms, source: test }\n";
        let busy = "  interrupts: { cost: 9ms, period: 10ms, source: test }\n";
        let locks = "middleware_locks: { longest: 0us, source: test, protocol: ceiling }";
        assert!(QUIET.contains(&format!("  {locks}\n")));
        let light = "  interrupts: { cost: 20us, period: 10ms, source: test }\n";
        assert!(QUIET.contains(line));
        let r = with("6.8.0-rt", true, QUIET.replace(line, light), CONTRACT);
        assert_eq!(ms(&r, "/lidar"), Some(5.0));
        // #263: a wake-up up to 34 us late, and a budget up to 34 us late
        // for a run released less than a period after the one before.
        let wake = "kernel_blocking: { longest: 0us, source: test }";
        assert!(QUIET.contains(wake));
        let r = with(
            "6.8.0-rt",
            true,
            QUIET.replace(wake, &wake.replace("0us", "34us")),
            CONTRACT,
        );
        assert_eq!(ms(&r, "/lidar"), Some(5.068));
        // Stated in the platform file, the plan leaves room for both, and
        // the response time is the node's max_latency.
        let plan = format!(
            "{RESERVED}measured:\n  posix:\n    kernel_release_latency: {{ max: 34us, source: \
             measured, n: 1000, run: test }}\n"
        );
        let partition = format!(
            "{}  reservation_partition: {{ cpus: 2, source: test }}\n",
            QUIET.replace(wake, &wake.replace("0us", "34us"))
        );
        let host = [hosts::model("6.8.0-rt", true, -1), partition];
        let host: Vec<&str> = host.iter().map(String::as_str).collect();
        let r = run(LAUNCH, CONTRACT, &plan, &host, false);
        assert_eq!(ms(&r, "/lidar"), Some(5.0));
        for (release, preempt, quiet, what) in [
            (
                "6.8.0-rt",
                true,
                QUIET.replace(line, busy),
                "interrupts take up to",
            ),
            (
                "6.8.0-rt",
                true,
                QUIET.replace(line, ""),
                "interrupt time on the CPU",
            ),
            ("6.8.0", false, QUIET.to_string(), "is not PREEMPT_RT"),
            ("6.12.0-rt", true, QUIET.to_string(), FAIR_SERVER_NAME),
            (
                "6.8.0-rt",
                true,
                QUIET.replace(
                    locks,
                    "middleware_locks: { longest: 5us, source: test, protocol: ceiling }",
                ),
                "waits for a lock in the middleware",
            ),
            (
                "6.8.0-rt",
                true,
                QUIET.replace("protocol: ceiling", "protocol: none"),
                "no locking protocol",
            ),
            (
                "6.8.0-rt",
                true,
                QUIET.replace(&format!("  {locks}\n"), ""),
                "how long the middleware holds a lock",
            ),
        ] {
            let r = with(release, preempt, quiet, CONTRACT);
            assert_eq!(ms(&r, "/lidar"), None, "{what}");
            let m = missing(&r, "/lidar");
            assert!(m.iter().any(|m| m.contains(what)), "{what}: {m:?}");
        }
        // #336: the executor sets lidar's timer inside the reservation, up to
        // its period and deadline too late, whatever that takes.
        let sleeps = |setup: &str| {
            // The comment: no default for the nodes that state none.
            let plan =
                RESERVED.replace("lidar: { ", &format!("lidar: {{ {setup}")) + "  # sleep_setup\n";
            let partition =
                format!("{QUIET}  reservation_partition: {{ cpus: 2, source: test }}\n");
            let host = [hosts::model("6.8.0-rt", true, -1), partition];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, CONTRACT, &plan, &host, false)
        };
        for setup in ["sleep_setup: 20us, ", ""] {
            let r = sleeps(setup);
            assert_eq!(ms(&r, "/lidar"), Some(5.0 + 20.0 + 5.0));
            assert!(
                r.render()
                    .contains("a timer set late inside the reservation 25.00 ms")
            );
        }
        // Longer than the budget of 2 ms.
        let r = sleeps("sleep_setup: 3ms, ");
        let m = missing(&r, "/lidar");
        assert!(
            m.iter().any(|m| m.contains("at least its `sleep_setup`")),
            "{m:?}"
        );
        // Released by another node's message, with no stream stated.
        let r = on(CONTRACT, 2);
        assert_eq!(ms(&r, "/lidar"), Some(5.0));
        assert!(
            missing(&r, "/brake")
                .iter()
                .any(|m| m.contains("as an `arrival_curve` on the subscription")),
            "{:?}",
            missing(&r, "/brake")
        );
    }

    /// #336: `brake` and `steer` as measured in #294, where `steer` can run
    /// while `brake`'s executor sets its timer.
    #[test]
    fn a_timer_can_be_set_late() {
        let launch = r#"<launch>
  <node pkg="p" exec="steer" name="steer"/>
  <node pkg="p" exec="brake" name="brake"/>
</launch>"#;
        let contract = r#"
nodes:
  steer:
    pub: { steer: {} }
    paths: { work: { trigger: { timer: { rate: 90Hz } }, output: [steer], max_latency: 11ms } }
  brake:
    pub: { brake: {} }
    paths: { work: { trigger: { timer: { rate: 77Hz } }, output: [brake], max_latency: 12ms } }
topics:
  steer: { type: std_msgs/msg/Header, pub: [steer/steer] }
  brake: { type: std_msgs/msg/Header, pub: [brake/brake] }
"#;
        let plan = |sleep: &str, place: &str| {
            format!(
                "target: posix\npriority_assignment: manual\n\
                 resources: {{ rt_priority_band: {{ min: 10, max: 40 }} }}\noverrides:\n  \
                 steer: {{ sched_class: SCHED_FIFO, priority: 40, {place}, budget: 4.8ms{sleep} }}\n  \
                 brake: {{ sched_class: SCHED_FIFO, priority: 39, {place}, budget: 4.8ms{sleep} }}\n  \
                 # sleep_setup\n"
            )
        };
        let host = [hosts::model("6.8.0-rt", true, -1), QUIET.into()];
        let host: Vec<&str> = host.iter().map(String::as_str).collect();
        let with =
            |sleep: &str, place: &str| run(launch, contract, &plan(sleep, place), &host, false);
        let zero = ", sleep_setup: 0us";
        let stated = ", sleep_setup: 20us";
        let near = |r: &Responses, n: &str, want: f64| {
            let got = ms(r, n).unwrap();
            assert!((got - want).abs() < 1e-6, "{n}: {got}, not {want}");
        };

        // Until 2026-12-26: 9.6 ms, which 36 measured runs passed.
        let before = with(zero, "core: 2");
        near(&before, "/brake", 9.6);
        let late = |r: &Responses| {
            let mut d = r.diagnostics().into_iter();
            d.any(|d| d.rule_id == "response-time" && d.path.contains("brake"))
        };
        assert!(!late(&before));
        assert!(!before.cases.is_empty());

        let r = with(stated, "core: 2");
        near(&r, "/steer", 4.82);
        near(&r, "/brake", 14.42);
        let text = r.render();
        assert!(
            text.contains("a timer set late by more urgent work 4.82 ms"),
            "{text}"
        );
        assert!(
            text.contains("the timer of /brake/work can be set late"),
            "{text}"
        );
        assert!(r.cases.is_empty(), "no proof covers it yet");
        assert!(late(&r), "14.42 ms is past the limit of 12 ms");

        // Not stated: named, for the node below it too, and left out of what
        // is known.
        let r = with("", "core: 2");
        for n in ["/steer", "/brake"] {
            let m = missing(&r, n);
            assert!(
                m.iter()
                    .any(|m| m.contains("State `overrides./steer.sleep_setup`")),
                "{m:?}"
            );
        }

        // On a set of CPUs of their own: `steer` alone never fills both.
        near(&with(zero, "cpus: [1, 2]"), "/brake", 4.8);
        near(&with(stated, "cpus: [1, 2]"), "/brake", 4.82);
        let unstated = with("", "cpus: [1, 2]");
        let m = missing(&unstated, "/brake");
        assert!(m.iter().any(|m| m.contains("sleep_setup")), "{m:?}");
    }

    /// #291: a node's two callbacks, 2 ms and 8 ms, each wait for the other
    /// once. With one figure for the node, both have to be 8 ms.
    #[test]
    fn each_callback_has_the_cost_of_its_own_paths() {
        let launch = r#"<launch><node pkg="p" exec="n" name="n"/></launch>"#;
        let contract = r#"
nodes:
  n:
    pub: { x: {}, y: {} }
    paths:
      quick: { trigger: { timer: { rate: 20Hz } }, output: [x], max_latency: 20ms }
      slow: { trigger: { timer: { rate: 10Hz } }, output: [y], max_latency: 20ms }
topics:
  x: { type: std_msgs/msg/Header, pub: [n/x] }
  y: { type: std_msgs/msg/Header, pub: [n/y] }
"#;
        let with = |cost: &str| {
            let plan = format!(
                "target: posix\npriority_assignment: manual\n\
                 resources: {{ rt_priority_band: {{ min: 10, max: 40 }} }}\noverrides:\n  \
                 n: {{ sched_class: SCHED_FIFO, priority: 20, core: 2, {cost} }}\n"
            );
            let q = quiet();
            let q: Vec<&str> = q.iter().map(String::as_str).collect();
            let r = run(launch, contract, &plan, &q, false);
            let of = |path: &str| {
                let p = r.paths.iter().find(|p| p.path == path).unwrap();
                match &p.outcome {
                    Outcome::Bounded(x) => Ok(*x as f64 / MS),
                    o => Err(format!("{o:?}")),
                }
            };
            (of("quick"), of("slow"))
        };
        assert_eq!(with("budget: 8ms"), (Ok(16.0), Ok(16.0)));
        assert_eq!(
            with("budgets: { quick: 2ms, slow: 8ms }"),
            (Ok(10.0), Ok(10.0))
        );
        // A path without a figure of its own has the node's.
        assert_eq!(
            with("budget: 8ms, budgets: { quick: 2ms }"),
            (Ok(10.0), Ok(10.0))
        );
        let (quick, _) = with("budgets: { quick: 2ms }");
        assert!(quick.unwrap_err().contains("overrides./n.budget"));
    }

    /// A typing error in a path's name would leave its cost unused.
    #[test]
    #[should_panic(expected = "states `budgets.detct` for /detect")]
    fn a_cost_for_a_path_the_contract_has_not_is_refused() {
        on_quiet(
            CONTRACT,
            &PLAN.replace("budget: 8ms", "budgets: { detct: 8ms }"),
        );
    }

    /// #344: composables on one executor have one `sleep_setup`. One that states
    /// it states it for all, and two that differ are named.
    #[test]
    fn nodes_of_one_executor_have_one_sleep_setup() {
        let launch = r#"<launch>
  <node_container pkg="rclcpp_components" exec="component_container" name="box" namespace="/">
    <composable_node pkg="p" plugin="A" name="a"/>
    <composable_node pkg="p" plugin="B" name="b"/>
  </node_container>
</launch>"#;
        let contract = r#"
nodes:
  a:
    pub: { x: {} }
    paths: { tick: { trigger: { timer: { rate: 10Hz } }, output: [x], max_latency: 50ms } }
  b:
    pub: { y: {} }
    paths: { tick: { trigger: { timer: { rate: 20Hz } }, output: [y], max_latency: 50ms } }
topics:
  x: { type: std_msgs/msg/Header, pub: [a/x] }
  y: { type: std_msgs/msg/Header, pub: [b/y] }
"#;
        let with = |a: &str, b: &str| {
            let plan = format!(
                "target: posix\npriority_assignment: manual\n\
                 resources: {{ rt_priority_band: {{ min: 10, max: 40 }} }}\noverrides:\n  \
                 a: {{ sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 2ms{a} }}\n  \
                 b: {{ sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 3ms{b} }}\n  \
                 box: {{ sched_class: SCHED_FIFO, priority: 20, core: 2 }}\n  \
                 # sleep_setup\n"
            );
            let host = [hosts::model("6.8.0-rt", true, -1), QUIET.into()];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(launch, contract, &plan, &host, false)
        };
        let one = with(", sleep_setup: 40us", "");
        assert!(ms(&one, "/a").is_some(), "{:?}", missing(&one, "/a"));
        let same = with(", sleep_setup: 40us", ", sleep_setup: 40us");
        assert_eq!(ms(&one, "/a"), ms(&same, "/a"));
        let differ = with(", sleep_setup: 40us", ", sleep_setup: 50us");
        let m = missing(&differ, "/a");
        assert!(
            m.iter()
                .any(|m| m.contains("one `sleep_setup` for the executor of /box")),
            "{m:?}"
        );
    }

    /// #344: play_launch's executor sleeps until its next timer's time, so its
    /// timers are not set late. What wakes it costs CPU time for each release,
    /// at its priority: on one CPU, and as part of the run on several.
    #[test]
    fn an_alarm_is_added_to_the_timer_it_is_for() {
        let callback = |name: &str| Callback {
            name: name.into(),
            cost: Fact::Known(5),
            best: None,
            rank: 0,
            releases: vec![],
        };
        let mut of = [callback("sub"), callback("tick")];
        let work = Fact::Known((
            3,
            Arrival {
                period: 10,
                jitter: 0,
            },
        ));
        add_to(&mut of, "tick", &work);
        assert_eq!(
            [&of[0].cost, &of[1].cost],
            [&Fact::Known(5), &Fact::Known(8)]
        );
    }

    #[test]
    fn the_alarm_of_a_ranked_executor_is_charged_for_each_timer() {
        let launch = |b: &str| {
            format!(
                r#"<launch>
  <node pkg="p" exec="low" name="low"/>
  <node_container pkg="rclcpp_components" exec="component_container" name="box" namespace="/">
    <composable_node pkg="p" plugin="A" name="a"/>{b}
  </node_container>
</launch>"#
            )
        };
        let b = r#"<composable_node pkg="p" plugin="B" name="b"/>"#;
        let path = |n: &str, rate, max| {
            format!(
                "  {n}:\n    pub: {{ o: {{}} }}\n    paths: {{ tick: {{ trigger: {{ timer: \
                 {{ rate: {rate}Hz }} }}, output: [o], max_latency: {max}ms }} }}\n"
            )
        };
        let contract = |b: bool| {
            let b = |s: String| if b { s } else { String::new() };
            format!(
                "nodes:\n{}{}{}topics:\n  a: {{ type: std_msgs/msg/Header, pub: [a/o] }}\n{}  \
                 low: {{ type: std_msgs/msg/Header, pub: [low/o] }}\n",
                path("a", 50, 10),
                b(path("b", 10, 90)),
                path("low", 5, 190),
                b("  b: { type: std_msgs/msg/Header, pub: [b/o] }\n".into()),
            )
        };
        let plan = |place: &str, b: &str| {
            format!(
                "target: posix\npriority_assignment: manual\n\
                 resources: {{ rt_priority_band: {{ min: 10, max: 40 }} }}\noverrides:\n  \
                 a: {{ sched_class: SCHED_FIFO, priority: 20, {place}, budget: 2ms }}\n{b}  \
                 box: {{ sched_class: SCHED_FIFO, priority: 20, {place} }}\n  \
                 low: {{ sched_class: SCHED_FIFO, priority: 15, {place}, budget: 4ms, \
                 sleep_setup: 0us }}\n"
            )
        };
        let at = |launch: &str, contract: &str, plan: &str, alarm: &str| {
            let host = [
                hosts::model("6.8.0-rt", true, -1),
                QUIET.replace(
                    "release_overhead: { longest: 0us",
                    &format!("release_overhead: {alarm}"),
                ),
            ];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(launch, contract, plan, &host, false)
        };
        let two = plan(
            "core: 2",
            "  b: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 9ms }\n",
        );
        let on_one = |alarm: &str| at(&launch(b), &contract(true), &two, alarm);
        let r = on_one("{ longest: 0us");
        // a: itself 2 and a running b, 9. b: itself and a. low: all three.
        assert_eq!(
            [ms(&r, "/a"), ms(&r, "/b"), ms(&r, "/low")],
            [Some(11.0), Some(11.0), Some(15.0)]
        );
        // One release of each timer falls into each window.
        let r = on_one("{ longest: 500us");
        assert_eq!(
            [ms(&r, "/a"), ms(&r, "/b"), ms(&r, "/low")],
            [Some(12.0), Some(12.0), Some(16.0)]
        );
        assert!(
            r.render().contains("the timer's alarm (test)"),
            "{}",
            r.render()
        );

        // Free on two CPUs, each thread runs at once.
        let free = plan("cpus: [2, 3]", "");
        let on_two = |alarm: &str| at(&launch(""), &contract(false), &free, alarm);
        assert_eq!(ms(&on_two("{ longest: 0us"), "/a"), Some(2.0));
        let r = on_two("{ longest: 500us");
        // low waits while a and an alarm have both CPUs: 0.5 of its own.
        assert_eq!([ms(&r, "/a"), ms(&r, "/low")], [Some(2.5), Some(4.5)]);

        // A reserved node in a process of its own keeps the delay, and pays for its
        // alarm twice: a round in its reservation, a ring beside it.
        let reserved = |alarm: &str, setup: &str| {
            let plan = format!(
                "target: posix\npriority_assignment: deadline_monotonic\nreservations: required\n\
                 resources: {{ rt_priority_band: {{ min: 10, max: 40 }} }}\noverrides:\n  \
                 a: {{ budget: 2ms{setup} }}\n  low: {{ budget: 4ms }}\n"
            );
            let host = [
                hosts::model("6.8.0-rt", true, -1),
                QUIET.replace(
                    "release_overhead: { longest: 0us",
                    &format!("release_overhead: {alarm}"),
                ) + "  reservation_partition: { cpus: 2, source: test }\n",
            ];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(&launch(""), &contract(false), &plan, &host, true)
        };
        let r = reserved("{ longest: 0us", ", sleep_setup: 0us");
        assert_eq!(ms(&r, "/a"), Some(10.0));
        let r = reserved("{ longest: 0us", ", sleep_setup: 100us");
        assert_eq!(ms(&r, "/a"), Some(10.0 + 30.0), "its timer can be late");
        let m = reserved("{ longest: 500us", ", sleep_setup: 0us");
        let m = missing(&m, "/a");
        assert!(m[0].contains("at least one run's 2500000 ns"), "{m:?}");

        // rclcpp's executor sleeps for the time left: in a stock container, and in
        // one with several threads. Such a timer can be late, and has no alarm.
        let host = [hosts::model("6.8.0-rt", true, -1), QUIET.into()];
        let host: Vec<&str> = host.iter().map(String::as_str).collect();
        let several = launch(b).replace("component_container\"", "component_container_mt\"");
        for (launch, stock) in [(launch(b), true), (several, false)] {
            let r = run_in(&launch, &contract(true), &two, &host, false, stock);
            for node in ["/a", "/b", "/low"] {
                let m = missing(&r, node);
                let named = |what: &str| m.iter().any(|m| m.contains(what));
                assert!(named("sleep_setup"), "{node}, stock {stock}: {m:?}");
                assert!(!named("overheads.release"), "{node}, stock {stock}: {m:?}");
            }
        }

        // `component_container_isolated` gives each composable play_launch's
        // executor on a thread of its own, which is not analysed. Nothing about
        // its timers is missing.
        let with_alarm: Vec<String> = vec![
            hosts::model("6.8.0-rt", true, -1),
            QUIET.replace(
                "release_overhead: { longest: 0us",
                "release_overhead: { longest: 500us",
            ),
        ];
        let with_alarm: Vec<&str> = with_alarm.iter().map(String::as_str).collect();
        let apart = launch(b).replace("component_container\"", "component_container_isolated\"");
        let r = run_in(&apart, &contract(true), &two, &with_alarm, false, false);
        for node in ["/a", "/b"] {
            let m = missing(&r, node);
            assert!(
                m.iter().all(|m| m.contains("a single thread")),
                "{node}: {m:?}"
            );
        }
        for launch in [launch(b), apart] {
            let r = run_in(&launch, &contract(true), &two, &with_alarm, true, false);
            // Two threads at one priority: the same sum as on one.
            assert_eq!(
                [ms(&r, "/a"), ms(&r, "/b"), ms(&r, "/low")],
                [Some(12.0), Some(12.0), Some(16.0)]
            );
        }

        // #49: with b in a process of its own, the box forks, and its executor
        // does not run by rank: a's timer can be late, and b's cannot. b's
        // executor is another one, so what it states says nothing about a's.
        let b_node = b;
        let only_b = |a: &str, b: &str| {
            let stating = |plan: String, budget: &str, what: &str| {
                plan.replace(budget, &format!("{budget}{what}"))
            };
            let plan = stating(two.clone(), "budget: 2ms", a);
            let processes = crate::ros::composable_processes::ComposableProcesses::Only(
                std::sync::Arc::new(|n: &str| n == "/b"),
            );
            run_with(
                &launch(b_node),
                &contract(true),
                &stating(plan, "budget: 9ms", b),
                &host,
                processes,
                false,
            )
        };
        let r = only_b("", "");
        let m = missing(&r, "/a");
        assert!(
            m.iter().any(|m| m.contains("overrides./a.sleep_setup")),
            "{m:?}"
        );
        assert!(
            !m.iter().any(|m| m.contains("overrides./b.sleep_setup")),
            "{m:?}"
        );
        let r = only_b(", sleep_setup: 0us", ", sleep_setup: 100us");
        assert!(ms(&r, "/a").is_some(), "{:?}", missing(&r, "/a"));

        // Not stated, it is named, and nothing it delays has a bound.
        let host = [
            hosts::model("6.8.0-rt", true, -1),
            QUIET.replace("  release_overhead: { longest: 0us, source: test }\n", ""),
        ];
        let host: Vec<&str> = host.iter().map(String::as_str).collect();
        let r = run(&launch(b), &contract(true), &two, &host, false);
        for node in ["/a", "/b", "/low"] {
            let m = missing(&r, node);
            assert!(
                m.iter().any(|m| m.contains("`overheads.release`")),
                "{node}: {m:?}"
            );
        }
    }

    /// The kernel's release latency (timerlat) is release jitter, not blocking:
    /// each job waits for its own thread to be woken, and every thread above it
    /// may come that much closer together. Before, it was charged once as
    /// blocking, which missed the second part.
    #[test]
    fn the_kernel_release_latency_is_release_jitter() {
        let with = |name: &str, us: u32| {
            let terms = QUIET.replace(
                "kernel_blocking: { longest: 0us, source: test }",
                &format!("{name}: {{ longest: {us}us, source: test }}"),
            );
            let host = [hosts::model("6.8.0-rt", true, -1), terms];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, CONTRACT, PLAN, &host, false)
        };
        // lidar: 2 + its own wake-up 1. detect: 11 + 1, and its message may come 1
        // later. brake: 5 + 1, and its messages are up to 19 ms late, so two can
        // be 1 ms apart: the second waits for the first, 2 more.
        let r = with("kernel_release_latency", 1000);
        let got = ["/lidar", "/brake", "/detect"].map(|n| ms(&r, n));
        assert_eq!(got, [Some(3.0), Some(8.0), Some(13.0)]);
        assert!(
            r.render()
                .contains("waking the thread (the kernel) (test) 1.00 ms")
        );
        // Files written before say `kernel_blocking`, and recorded timerlat.
        let old = with("kernel_blocking", 1000);
        assert_eq!(["/lidar", "/brake", "/detect"].map(|n| ms(&old, n)), got);
        // Nothing stated on a PREEMPT_RT host: named, never 0.
        let terms = QUIET.replace("  kernel_blocking: { longest: 0us, source: test }\n", "");
        let host = [hosts::model("6.8.0-rt", true, -1), terms];
        let host: Vec<&str> = host.iter().map(String::as_str).collect();
        let r = run(LAUNCH, CONTRACT, PLAN, &host, false);
        assert!(
            missing(&r, "/lidar")
                .iter()
                .any(|m| m.contains("how late the kernel wakes a real-time thread")),
            "{:?}",
            missing(&r, "/lidar")
        );
    }

    /// #0130: a stated cost of the parameter services is one more callback on
    /// each node's thread. Its cost can fall at the end of one period and the
    /// start of the next, so lidar takes 2 + 2 x 1 = 4, and the note says it is
    /// counted.
    #[test]
    fn stated_parameter_services_are_counted_on_each_node() {
        let terms = format!(
            "{QUIET}  parameter_services: {{ cost: 1ms, period: 100ms, source: measured }}\n"
        );
        let host = [hosts::model("6.8.0-rt", true, -1), terms];
        let host: Vec<&str> = host.iter().map(String::as_str).collect();
        let r = run(LAUNCH, CONTRACT, PLAN, &host, false);
        assert_eq!(ms(&r, "/lidar"), Some(4.0));
        assert!(
            r.render()
                .contains("Counted: each node's parameter services (measured)")
        );
        assert!(
            on_quiet(CONTRACT, PLAN)
                .render()
                .contains("state `terms.parameter_services`")
        );
    }

    /// lidar: its own 2. detect: 8 + lidar 2, and 1 for its message on its way;
    /// brake runs only after it (#359). An obstacles message is up to
    /// 2 + 1 + 11 + 1 = 15 ms late, so two are at least 5 ms apart: brake takes
    /// 3 + lidar 2.
    #[test]
    fn a_chain_on_one_cpu() {
        let r = on_quiet(CONTRACT, PLAN);
        assert_eq!(ms(&r, "/lidar"), Some(2.0));
        assert_eq!(ms(&r, "/brake"), Some(5.0));
        assert_eq!(ms(&r, "/detect"), Some(11.0));
        let c = &r.chains[0];
        // The stimulus costs nothing: 1 + 11 + 1 + 5.
        assert_eq!((c.total_ms, c.missing.len()), (18.0, 0));
        let short = CONTRACT.replace("max_latency: 12ms", "max_latency: 10ms");
        let r = on_quiet(&short, PLAN);
        let d: Vec<Diagnostic> = r
            .diagnostics()
            .into_iter()
            .filter(|d| d.rule_id != "response-kind")
            .collect();
        assert_eq!(d.len(), 1, "{d:?}");
        assert!(d[0].message.starts_with("/detect/detect can take 11.00 ms"));
        assert!(matches!(d[0].severity, Severity::Warning));
        let t = r.render();
        assert!(
            t.contains("within 60 ms") && !t.contains("NOT BOUNDED"),
            "{t}"
        );
    }

    /// GitHub #35: brake calls lidar's `lookup` service. Its response
    /// callback runs on brake's thread, once for each run of lidar's server
    /// callback (at most every 100 ms), the client's link (1 ms) after it.
    #[test]
    fn a_clients_response_callback_is_released_by_its_server() {
        let with = |cli: &str, server: &str| {
            CONTRACT
                .replace(
                    "  lidar:\n    pub: { scan: {} }",
                    &format!(
                        "  lidar:\n    pub: {{ scan: {{}} }}\n    srv: {{ lookup: {server} }}"
                    ),
                )
                .replace(
                    "    sub: { obstacles: { link: local } }",
                    &format!(
                        "    sub: {{ obstacles: {{ link: local }} }}\n    cli: {{ lookup: {cli} }}"
                    ),
                )
                + "services:\n  /lookup: { type: std_srvs/srv/Trigger, server: [lidar/lookup], \
                   client: [brake/lookup] }\n"
        };
        let served = "{ arrival_curve: { min_interarrival: 100ms } }";
        let r = on_quiet(&with("{ link: local }", served), PLAN);
        // brake was 5 ms (an obstacles message, 3, and lidar's 2 ms sample). Its
        // thread now has two callbacks, so all in one window: a second obstacles
        // message, a response, 3 each, and lidar's 2 ms lookup above it: 13.
        assert_eq!(ms(&r, "/brake"), Some(13.0));
        let t = r.render();
        assert!(t.contains("responses meant for the others"), "{t}");
        assert!(
            t.contains("no callback waits for the answer of /brake/cli.lookup"),
            "{t}"
        );
        assert!(!t.contains("a client's callbacks are not analysed"), "{t}");

        // No link: the response leg is unstated.
        let r = on_quiet(&with("{}", served), PLAN);
        assert!(
            missing(&r, "/brake")
                .iter()
                .any(|m| m.contains("cli.lookup.link")),
            "{:?}",
            missing(&r, "/brake")
        );
        // A client with no server in the tree.
        let lone = CONTRACT.replace(
            "    sub: { obstacles: { link: local } }",
            "    sub: { obstacles: { link: local } }\n    cli: { lookup: { link: local } }",
        ) + "services:\n  /lookup: { type: std_srvs/srv/Trigger, client: [brake/lookup], \
             external: server }\n";
        let r = on_quiet(&lone, PLAN);
        assert!(
            missing(&r, "/brake")
                .iter()
                .any(|m| m.contains("no server of its service")),
            "{:?}",
            missing(&r, "/brake")
        );
    }

    /// #265: a callback that waits for a service holds its thread meanwhile, so
    /// neither its node, nor one its messages release, nor a less urgent one on
    /// the CPU has a bound. A more urgent one keeps its own, and so does every
    /// node where the call is `async` or not stated.
    #[test]
    fn a_blocking_call_leaves_its_node_and_those_below_without_a_bound() {
        let with = |call: &str| {
            CONTRACT.replace(
                "    sub: { scan: { link: local } }",
                &format!(
                    "    sub: {{ scan: {{ link: local }} }}\n    cli: {{ ask: {{ {call} link: local }} }}"
                ),
            ) + "services:\n  /ask: { type: std_srvs/srv/Trigger, server: [lidar/ask], \
                 client: [detect/ask] }\n"
        };
        let with = |call: &str| {
            with(call).replace(
                "  lidar:\n    pub: { scan: {} }",
                "  lidar:\n    pub: { scan: {} }\n    srv: { ask: { arrival_curve: { min_interarrival: 100ms } } }",
            )
        };
        let r = on_quiet(&with("call: blocking, timeout: 1ms,"), PLAN);
        assert!(ms(&r, "/lidar").is_some());
        for node in ["/detect", "/brake"] {
            assert!(
                missing(&r, node).iter().any(|m| m.contains("cli.ask")),
                "{node}: {:?}",
                r.paths
                    .iter()
                    .map(|p| (&p.node, &p.outcome))
                    .collect::<Vec<_>>()
            );
        }
        // /tick is only below detect: no message connects them.
        let tick = |call: &str| {
            let launch = LAUNCH.replace(
                "</launch>",
                r#"<node pkg="p" exec="tick" name="tick"/></launch>"#,
            );
            let contract = with(call).replace(
                "event_chains:",
                "  tick:\n    pub: { t: {} }\n    paths:\n      \
                 t: { trigger: { timer: { rate: 10Hz } }, output: [t] }\nevent_chains:",
            );
            let plan = format!(
                "{PLAN}  tick: {{ sched_class: SCHED_FIFO, priority: 15, core: 2, budget: 1ms }}\n"
            );
            let host = [hosts::model("6.8.0-rt", true, -1), QUIET.to_string()];
            let host: Vec<&str> = host.iter().map(String::as_str).collect();
            ms(&run(&launch, &contract, &plan, &host, false), "/tick")
        };
        assert_eq!(tick("call: blocking,"), None);
        // An unstated call is named on the bounds that rest on it, and only
        // there: not on lidar, above detect.
        let assumes = |call: &str| -> Vec<(String, Vec<String>)> {
            let r = on_quiet(&with(call), PLAN);
            let paths = r.paths.iter().map(|p| (p.node.clone(), p.assumes.clone()));
            let chains = r.chains.iter().map(|c| (c.name.clone(), c.assumes.clone()));
            paths.chain(chains).filter(|(_, a)| !a.is_empty()).collect()
        };
        let ask = || vec!["/detect/cli.ask".to_string()];
        assert_eq!(
            assumes(""),
            ["/brake", "/detect", "stop"].map(|n| (n.to_string(), ask()))
        );
        assert_eq!(assumes("call: async,"), []);
        assert_eq!(assumes("call: blocking,"), []);
        for call in ["call: async,", ""] {
            assert!(
                ms(&on_quiet(&with(call), PLAN), "/brake").is_some(),
                "{call}"
            );
            assert!(tick(call).is_some(), "{call}");
        }
    }

    /// #98: nodes whose plan gives several CPUs are a cluster, analysed by
    /// global fixed priority, with its premise printed; one that shares a CPU
    /// of the set with a pinned thread, or a non-preemptible section, is
    /// named and gets no bound.
    #[test]
    fn a_thread_free_on_several_cpus_is_bounded_by_global_fixed_priority() {
        let cluster = PLAN.replace("core: 2,", "cpus: [2, 3],");
        let r = on_quiet(CONTRACT, &cluster);
        // lidar's timer: 2 ms, alone at the top of two CPUs.
        assert_eq!(ms(&r, "/lidar"), Some(2.0), "{:?}", missing(&r, "/lidar"));
        assert_eq!(
            r.paths.iter().find(|p| p.node == "/lidar").unwrap().cpu,
            None
        );
        // Past its limit, with no list of what the time is made of: the global
        // analysis has none (#294).
        let tight = on_quiet(
            &CONTRACT.replacen("max_latency: 5ms", "max_latency: 1ms", 1),
            &cluster,
        );
        let late: Vec<String> = tight.diagnostics().into_iter().map(|d| d.message).collect();
        assert!(
            late.iter()
                .any(|m| m.contains("/lidar/") && m.ends_with("past its max_latency 1 ms")),
            "{late:?}"
        );
        // detect and brake run on a message: no period for global analysis.
        for node in ["/detect", "/brake"] {
            assert!(
                missing(&r, node).iter().any(|m| m.contains("a period for")),
                "{node}: {:?}",
                missing(&r, node)
            );
        }
        assert!(
            r.premises.contains(cluster::GLOBAL_FP_PREMISE),
            "{:?}",
            r.premises
        );
        assert!(r.render().contains("push and pull"), "{}", r.render());
        assert_eq!(row(&kind(&r, "/lidar")), "R7");

        // brake pinned to CPU 2, inside the others' set: no bound for them,
        // and none for brake, which they may preempt on its CPU.
        let mixed = cluster.replace("priority: 25, cpus: [2, 3],", "priority: 25, core: 2,");
        let r = on_quiet(CONTRACT, &mixed);
        assert!(
            missing(&r, "/lidar")
                .iter()
                .any(|m| m.contains("pinned to CPU 2"))
        );
        assert!(
            missing(&r, "/brake")
                .iter()
                .any(|m| m.contains("free on CPUs [2, 3]"))
        );

        // A lock the middleware holds: not analysed on a cluster.
        let q = [
            hosts::model("6.8.0-rt", true, -1),
            QUIET.replace(
                "middleware_locks: { longest: 0us",
                "middleware_locks: { longest: 50us",
            ),
        ];
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        let r = run(LAUNCH, CONTRACT, &cluster, &q, false);
        assert!(
            missing(&r, "/detect")
                .iter()
                .any(|m| m.contains("cannot be preempted"))
        );
    }

    fn kind(r: &Responses, node: &str) -> Kind {
        r.paths
            .iter()
            .find(|p| p.node == node)
            .unwrap()
            .kind
            .clone()
    }
    fn row(k: &Kind) -> &'static str {
        match k {
            Kind::Proved { row } | Kind::Bounded { row, .. } => row,
            Kind::NotBounded => "none",
        }
    }

    /// lidar alone on CPU 2, proved (R1); detect and brake on CPU 3.
    fn proved_plan() -> Responses {
        let apart = PLAN
            .replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
            )
            .replace(
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 3,",
            );
        on_quiet(CONTRACT, &apart)
    }

    /// A stand-in for `rta-check` that answers `answer` to every claim, so
    /// the mapping from answers to paths is tested where Lean is not built.
    fn fake_checker(dir: &Path, answer: &str) -> PathBuf {
        use std::os::unix::fs::PermissionsExt;
        let exe = dir.join(format!("rta-check-{answer}"));
        std::fs::write(
            &exe,
            format!(
                "#!/usr/bin/env python3\nimport json, sys\nfor line in sys.stdin:\n    c = \
                 json.loads(line)\n    for k in c['claims']:\n        \
                 print(json.dumps({{'id': c['id'], 'task': k['task'], 'answer': '{answer}'}}))\n"
            ),
        )
        .unwrap();
        std::fs::set_permissions(&exe, std::fs::Permissions::from_mode(0o755)).unwrap();
        exe
    }

    /// ros-contract's real checker, from `$RTA_CHECK` or `$RLM_PROOFS` (as `just
    /// test-lean-rta` finds it); `None` says why the test skips.
    fn real_checker(test: &str) -> Option<PathBuf> {
        match find_checker_in(
            std::env::var_os("RTA_CHECK").map(PathBuf::from),
            std::env::var_os("RLM_PROOFS").map(PathBuf::from),
            None,
        ) {
            Checker::Found(exe) => Some(exe),
            Checker::Absent(_) => {
                eprintln!(
                    "SKIP: lean-plan: {test}: neither $RTA_CHECK nor $RLM_PROOFS names a built \
                     rta-check"
                );
                None
            }
        }
    }

    /// The plan's bounded verdicts are its certificates, and no proved bound
    /// reads as accepted when no checker was found.
    #[test]
    fn with_no_checker_no_bound_is_reported_as_accepted() {
        let mut r = proved_plan();
        assert!(
            r.certificates().contains("\"format\":1"),
            "{}",
            r.certificates()
        );
        let absent = find_checker_in(None, Some("/nonexistent".into()), None);
        assert!(matches!(absent, Checker::Absent(_)), "{absent:?}");
        r.check_with_lean(&absent);
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        assert!(r.paths.iter().all(|p| !p.lean));
        let t = r.render();
        assert!(t.contains("were not checked"), "{t}");
        assert!(!t.contains("accepted its certificate"), "{t}");
        assert!(
            !r.diagnostics()
                .iter()
                .any(|d| d.severity == Severity::Error),
        );
        assert!(find_checker(Some(Path::new("/nonexistent/proofs"))).is_err());
    }

    /// Each answer reaches the path whose callback the claim is: `bounded`
    /// makes it accepted, anything else lowers it and is an error naming it.
    #[test]
    fn a_claims_answer_reaches_its_path() {
        let dir = tempfile::tempdir().unwrap();
        let mut r = proved_plan();
        r.check_with_lean(&Checker::Found(fake_checker(dir.path(), "bounded")));
        let lidar = r.paths.iter().find(|p| p.node == "/lidar").unwrap();
        assert!(lidar.lean, "{lidar:?}");
        assert!(r.render().contains("Lean checker accepted its certificate"));
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);

        let mut r = proved_plan();
        r.check_with_lean(&Checker::Found(fake_checker(dir.path(), "not_shown")));
        assert!(matches!(
            kind(&r, "/lidar"),
            Kind::Bounded { row: "R1", .. }
        ));
        let d = r.diagnostics();
        let e = d
            .iter()
            .find(|d| d.rule_id == "response-certificate-rejected" && d.message.contains("/lidar"))
            .expect("an error");
        assert_eq!(e.severity, Severity::Error);
        assert!(
            e.message.contains("/lidar") && e.message.contains("not_shown"),
            "{}",
            e.message
        );
    }

    /// ros-contract's Lean checker accepts the plan's own certificate.
    #[test]
    fn the_lean_checker_accepts_a_proved_plan() {
        let Some(exe) = real_checker("the_lean_checker_accepts_a_proved_plan") else {
            return;
        };
        let mut r = proved_plan();
        r.check_with_lean(&Checker::Found(exe));
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        assert!(r.paths.iter().find(|p| p.node == "/lidar").unwrap().lean);
        eprintln!("lean-plan: {}", r.lean.as_deref().unwrap_or_default());
    }

    /// Two timer composables in one container beside lidar.
    fn ranked_plan(plan: &str) -> Responses {
        ranked_plan_with(plan, Default::default())
    }

    fn ranked_plan_with(
        plan: &str,
        processes: crate::ros::composable_processes::ComposableProcesses,
    ) -> Responses {
        const TIMERS: &str = r#"
nodes:
  lidar:
    pub: { scan: {} }
    paths: { sample: { trigger: { timer: { rate: 50Hz } }, output: [scan], max_latency: 5ms } }
  detect:
    pub: { obstacles: {} }
    paths: { detect: { trigger: { timer: { rate: 10Hz } }, output: [obstacles], max_latency: 40ms } }
  brake:
    pub: { cmd: {} }
    paths: { brake: { trigger: { timer: { rate: 20Hz } }, output: [cmd], max_latency: 20ms } }
topics:
  /scan: { type: std_msgs/msg/Header, pub: [lidar/scan] }
  /obstacles: { type: std_msgs/msg/Header, pub: [detect/obstacles] }
  /cmd: { type: std_msgs/msg/Header, pub: [brake/cmd] }
"#;
        const BOX: &str = r#"<launch>
  <node pkg="p" exec="lidar" name="lidar"/>
  <node_container pkg="rclcpp_components" exec="component_container" name="box" namespace="/">
    <composable_node pkg="p" plugin="p::Detect" name="detect"/>
    <composable_node pkg="p" plugin="p::Brake" name="brake"/>
  </node_container>
</launch>"#;
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        run_with(BOX, TIMERS, plan, &q, processes, false)
    }

    /// Realization map R8: composables that play_launch's container runs by
    /// rank. brake comes first and waits for a detect that is running.
    #[test]
    fn composables_run_by_rank_are_proved() {
        let plan = PLAN.to_string()
            + "  box: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 8ms }\n";
        // #49: with brake in a process of its own, the box forks and runs
        // play_launch's isolated manager, whose executor does not run by
        // rank: detect, a thread there, is not proved by rank.
        let forked = ranked_plan_with(
            &plan,
            crate::ros::composable_processes::ComposableProcesses::Only(std::sync::Arc::new(
                |n: &str| n == "/brake",
            )),
        );
        assert_ne!(kind(&forked, "/detect"), Kind::Proved { row: "R8" });

        let mut r = ranked_plan(&plan);
        for node in ["/detect", "/brake"] {
            assert_eq!(kind(&r, node), Kind::Proved { row: "R8" }, "{node}");
        }
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        assert_eq!(ms(&r, "/brake"), Some(13.0), "itself 3, lidar 2, detect 8");
        let names = &r.cases[0].1;
        assert_eq!(names.len(), 3, "{names:?}");

        // At lidar's priority no rank relates the two threads.
        let tied = ranked_plan(&plan.replace(
            "box: { sched_class: SCHED_FIFO, priority: 20",
            "box: { sched_class: SCHED_FIFO, priority: 30",
        ));
        match kind(&tied, "/brake") {
            Kind::Bounded { row: "R8", why } => assert!(why.contains("no rank relates"), "{why}"),
            k => panic!("{k:?}"),
        }

        let Some(exe) = real_checker("composables_run_by_rank_are_proved") else {
            return;
        };
        r.check_with_lean(&Checker::Found(exe));
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        assert!(r.paths.iter().all(|p| p.lean));
        eprintln!(
            "lean-ranked-plan: {}",
            r.lean.as_deref().unwrap_or_default()
        );
    }

    /// #234: detect and brake are released by messages, on lidar's CPU. The
    /// certificate states all three, Lean judges its arithmetic, and no bound
    /// there reads as proved, lidar's included: the theorem takes the releases
    /// of every task as given.
    #[test]
    fn the_lean_checker_judges_a_cpu_with_messages() {
        let mut r = on_quiet(CONTRACT, PLAN);
        for node in ["/lidar", "/detect", "/brake"] {
            match kind(&r, node) {
                Kind::Bounded { row: "R1", why } => {
                    assert!(why.contains("is released by a message"), "{node}: {why}")
                }
                k => panic!("{node}: {k:?}"),
            }
        }
        assert_eq!(r.cases.len(), 1, "{}", r.certificates());
        assert_eq!(
            r.cases[0].1.len(),
            3,
            "the callbacks; the host's loads follow"
        );
        assert!(!r.render().contains("accepted the arithmetic"));
        let Some(exe) = real_checker("the_lean_checker_judges_a_cpu_with_messages") else {
            return;
        };
        r.check_with_lean(&Checker::Found(exe.clone()));
        assert!(r.lean_rejected.is_empty(), "{:?}", r.lean_rejected);
        assert!(r.paths.iter().any(|p| p.lean));
        for p in &r.paths {
            assert_eq!(p.lean, p.message == Some(Message::Claimed), "{p:?}");
            assert!(p.describe().starts_with("bounded, not proved"), "{p:?}");
        }
        assert!(r.render().contains("accepted the arithmetic"));
        eprintln!("lean-plan: {}", r.lean.as_deref().unwrap_or_default());

        // A claim too low is refused here too, and is an error.
        let mut r = on_quiet(CONTRACT, PLAN);
        for claim in &mut r.cases[0].0.claims {
            claim.r = 1;
        }
        r.check_with_lean(&Checker::Found(exe));
        assert!(!r.lean_rejected.is_empty());
        assert!(r.paths.iter().all(|p| !p.lean));
    }

    /// A certificate claiming less than the busy period is refused by ros-contract's
    /// Lean checker, and named.
    #[test]
    fn the_lean_checker_refuses_a_tampered_certificate() {
        let Some(exe) = real_checker("the_lean_checker_refuses_a_tampered_certificate") else {
            return;
        };
        let mut r = proved_plan();
        let mut tampered = 0;
        for (case, names) in &mut r.cases {
            for claim in &mut case.claims {
                if names[claim.task].starts_with("/lidar/") {
                    claim.r = 1;
                    tampered += 1;
                }
            }
        }
        assert!(tampered > 0);
        r.check_with_lean(&Checker::Found(exe));
        assert!(matches!(kind(&r, "/lidar"), Kind::Bounded { .. }));
        assert!(
            r.lean_rejected.iter().any(|(_, m)| m.contains("/lidar")),
            "{:?}",
            r.lean_rejected
        );
    }

    /// The realization map's rows (docs/design/linux-realization-map.md): a
    /// CPU is proved only where every thread on it runs one periodic callback
    /// under SCHED_FIFO with nothing the proof leaves out, and each reason it
    /// is not is named.
    #[test]
    fn each_bound_says_whether_it_is_proved_and_by_which_row() {
        // lidar alone on CPU 2, the two message-driven nodes on CPU 3.
        let apart = PLAN.replace(
            "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
            "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
        );
        let apart = apart.replace(
            "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
            "brake: { sched_class: SCHED_FIFO, priority: 25, core: 3,",
        );
        let r = on_quiet(CONTRACT, &apart);
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        match kind(&r, "/detect") {
            Kind::Bounded { row: "R1", why } => {
                assert!(why.contains("released by a message"), "{why}")
            }
            k => panic!("{k:?}"),
        }
        let t = r.render();
        assert!(
            t.contains("not yet proved (R1): proved, given that the stated costs include"),
            "{t}"
        );
        // Not checked here: nothing reads as accepted.
        assert!(!t.contains("accepted its certificate"), "{t}");

        // All three on CPU 2: detect's message keeps lidar from being proved.
        let r = on_quiet(CONTRACT, PLAN);
        assert_eq!(row(&kind(&r, "/lidar")), "R1");
        assert!(matches!(kind(&r, "/lidar"), Kind::Bounded { .. }));

        // A second timer at lidar's priority on its CPU: FIFO among equals.
        let timed = CONTRACT
            .replace(
                "detect: { trigger: { input: [scan] }, output: [obstacles], max_latency: 12ms }",
                "detect: { trigger: { timer: { rate: 20Hz } }, output: [obstacles], max_latency: \
                 30ms }",
            )
            .replace("  detect:\n    sub: { scan: { link: local } }\n", "  detect:\n")
            .replace(", sub: [detect/scan] }", " }")
            .replace("event_chains:\n  stop: { trigger: { input: [/scan] }, output: [/cmd], max_latency: 60ms }\n", "");
        let equal = apart.replace(
            "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
            "detect: { sched_class: SCHED_FIFO, priority: 30, core: 2,",
        );
        let r = on_quiet(&timed, &equal);
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R2" });
        assert_eq!(kind(&r, "/detect"), Kind::Proved { row: "R2" });
        // The same under SCHED_RR: a slice expiry breaks the proof.
        let rr = equal.replace(
            "lidar: { sched_class: SCHED_FIFO,",
            "lidar: { sched_class: SCHED_RR,",
        );
        let r = on_quiet(&timed, &rr);
        assert_eq!(row(&kind(&r, "/detect")), "R3");
        // A lone SCHED_RR thread has no equal to yield to.
        let lone = apart.replace(
            "lidar: { sched_class: SCHED_FIFO,",
            "lidar: { sched_class: SCHED_RR,",
        );
        assert_eq!(
            kind(&on_quiet(CONTRACT, &lone), "/lidar"),
            Kind::Proved { row: "R1" }
        );

        let on = |host: Vec<String>| {
            let h: Vec<&str> = host.iter().map(String::as_str).collect();
            run(LAUNCH, CONTRACT, &apart, &h, false)
        };
        // 6.12 and later: the fair server is a budget.
        let r = on(vec![hosts::model("6.12.0-rt", true, -1), QUIET.into()]);
        assert_eq!(row(&kind(&r, "/lidar")), "R5");
        assert!(matches!(kind(&r, "/lidar"), Kind::Bounded { .. }));
        // Throttling on, but lidar's 2 ms in 20 ms never reaches it.
        let r = on(vec![hosts::model("6.8.0-rt", true, 950_000), QUIET.into()]);
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        // ... and reaching it: 19 ms in 20 ms passes the 95% limit, which is
        // then charged: once, 50 ms, and lidar catches up by 1 ms a period.
        let busy = apart.replace("core: 2, budget: 2ms", "core: 2, budget: 19ms");
        let h = [hosts::model("6.8.0-rt", true, 950_000), QUIET.to_string()];
        let h: Vec<&str> = h.iter().map(String::as_str).collect();
        let r = run(LAUNCH, CONTRACT, &busy, &h, false);
        assert_eq!(ms(&r, "/lidar"), Some(69.0));
        assert_eq!(row(&kind(&r, "/lidar")), "R4");
        assert!(matches!(kind(&r, "/lidar"), Kind::Bounded { .. }));
        // A middleware lock charged as blocking.
        let r = on(vec![
            hosts::model("6.8.0-rt", true, -1),
            QUIET.replace(
                "middleware_locks: { longest: 0us",
                "middleware_locks: { longest: 20us",
            ),
        ]);
        assert_eq!(row(&kind(&r, "/lidar")), "R10");
        assert!(matches!(kind(&r, "/lidar"), Kind::Bounded { .. }));
    }

    /// #257 (P13): where real-time work can fill a CPU and the host's limit
    /// on it is off, best-effort threads there starve; with the limit on and
    /// reached, a real-time node is cut short; a 6.12 kernel's server keeps a
    /// share either way.
    #[test]
    fn best_effort_threads_starve_where_real_time_work_fills_a_cpu_with_no_limit() {
        // lidar alone on CPU 2.
        let apart = PLAN
            .replace(
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 2,",
                "detect: { sched_class: SCHED_FIFO, priority: 20, core: 3,",
            )
            .replace(
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 2,",
                "brake: { sched_class: SCHED_FIFO, priority: 25, core: 3,",
            );
        let share_rules = |r: &Responses| -> Vec<String> {
            r.diagnostics()
                .into_iter()
                .filter(|d| {
                    d.rule_id.starts_with("best-effort") || d.rule_id == "rt-throttle-engages"
                })
                .map(|d| format!("{}: {}", d.rule_id, d.message))
                .collect()
        };
        let with = |plan: &str, host: String| {
            let h = [host, QUIET.to_string()];
            let h: Vec<&str> = h.iter().map(String::as_str).collect();
            run(LAUNCH, CONTRACT, plan, &h, false)
        };
        // Negative control: 2 ms in 20 ms leaves the rest.
        assert!(share_rules(&on_quiet(CONTRACT, &apart)).is_empty());

        // 20 ms in 20 ms: the whole CPU.
        let full = apart.replace("core: 2, budget: 2ms", "core: 2, budget: 20ms");
        let found = share_rules(&with(&full, hosts::model("6.8.0-rt", true, -1)));
        assert_eq!(found.len(), 1, "{found:?}");
        assert!(
            found[0].starts_with("best-effort-starved: real-time work on CPU 2 can take"),
            "{found:?}"
        );
        // The same plan with the limit on: not starved, but cut short.
        let found = share_rules(&with(&full, hosts::model("6.8.0-rt", true, 950_000)));
        assert_eq!(found.len(), 1, "{found:?}");
        assert!(
            found[0].starts_with("rt-throttle-engages: real-time work on CPU 2"),
            "{found:?}"
        );
        // A 6.12 kernel's server keeps a share for best-effort work.
        assert!(share_rules(&with(&full, hosts::model("6.12.0-rt", true, -1))).is_empty());
        // The limit unread: nothing is claimed.
        let mut unread = hosts::model("6.8.0-rt", true, -1);
        unread = unread.replace("\"rt_runtime_us\":{\"value\":\"-1\"},", "");
        assert!(!unread.contains("rt_runtime_us"), "{unread}");
        let found = share_rules(&with(&full, unread));
        assert_eq!(found.len(), 1, "{found:?}");
        assert!(
            found[0].starts_with("best-effort-share-unread: "),
            "said, not claimed: {found:?}"
        );
    }

    /// Realization map 5.3: a run's premises back a proved bound for that
    /// run only, and any premise not shown held lowers it, as does a run that
    /// recorded none.
    #[test]
    fn a_run_whose_premises_are_not_all_held_lowers_a_proved_bound() {
        let apart = PLAN
            .replace("priority: 20, core: 2,", "priority: 20, core: 3,")
            .replace("priority: 25, core: 2,", "priority: 25, core: 3,");
        let proved = || {
            let r = on_quiet(CONTRACT, &apart);
            assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
            r
        };
        let run = tempfile::tempdir().unwrap();
        let write = |suspension: &str, last: &str| {
            std::fs::write(
                run.path().join("premises.json"),
                format!(
                    r#"{{"format":1,"run":{{"start_unix_ms":1798000000000,"end_unix_ms":1798000600000}},
                    "premises":[{{"premise":"priorities","status":"held","detail":"d"}},
                    {{"premise":"throttling","status":"held","detail":"d"}},
                    {{"premise":"suspension","status":"{suspension}","detail":"lidar timer blocked"}},
                    {{"premise":"{last}","status":"held","detail":"d"}}]}}"#
                ),
            )
            .unwrap();
        };

        // No premises.json: lowered.
        let mut r = proved();
        r.against_run(run.path());
        match kind(&r, "/lidar") {
            Kind::Bounded { row: "R1", why } => assert!(why.contains("were not read"), "{why}"),
            k => panic!("{k:?}"),
        }

        // Every premise held: proved, for that run's window.
        write("held", "single_publish");
        let mut r = proved();
        r.against_run(run.path());
        assert_eq!(kind(&r, "/lidar"), Kind::Proved { row: "R1" });
        let t = r.render();
        assert!(t.contains("backed for that run only"), "{t}");
        assert!(t.contains("2026-12-"), "{t}");

        // Failed, and unknown, each lower it, naming the premise.
        for status in ["failed", "unknown"] {
            write(status, "single_publish");
            let mut r = proved();
            r.against_run(run.path());
            match kind(&r, "/lidar") {
                Kind::Bounded { row: "R1", why } => {
                    assert!(why.contains(&format!("suspension {status}")), "{why}")
                }
                k => panic!("{status}: {k:?}"),
            }
            assert!(r.backed_by.is_none());
        }

        // A run recorded before a premise was read does not back the bound.
        write("held", "another");
        let mut r = proved();
        r.against_run(run.path());
        match kind(&r, "/lidar") {
            Kind::Bounded { why, .. } => {
                assert!(why.contains("single_publish not recorded"), "{why}")
            }
            k => panic!("{k:?}"),
        }
    }

    #[test]
    fn each_missing_fact_is_named_and_leaves_no_bound() {
        let has = |r: &Responses, node: &str, what: &str| {
            let m = missing(r, node);
            assert!(m.iter().any(|m| m.contains(what)), "{what}: {m:?}");
        };
        let r = on_quiet(CONTRACT, &PLAN.replace(", budget: 3ms", ""));
        has(&r, "/brake", "execution time of /brake");
        has(&r, "/detect", "execution time of /brake");
        assert_eq!(ms(&r, "/lidar"), Some(2.0), "above brake");
        assert!(!r.chains[0].missing.is_empty());

        let r = on_quiet(
            CONTRACT,
            &PLAN.replace("priority: 25, core: 2,", "priority: 25,"),
        );
        has(&r, "/brake", "one CPU for /brake");
        has(&r, "/detect", "one CPU for /brake");

        let r = on_quiet(&CONTRACT.replace("link: local", ""), PLAN);
        has(&r, "/detect", "how long /scan takes");

        let r = on_quiet(&CONTRACT.replace("pub: [lidar/scan], ", ""), PLAN);
        has(&r, "/detect", "how often /scan is published");
        let curve = CONTRACT.replace("pub: [lidar/scan], ", "").replace(
            "sub: { scan: { link: local } }",
            "sub: { scan: { link: local, arrival_curve: { rate: 50Hz, burst: 1 } } }",
        );
        assert!(ms(&on_quiet(&curve, PLAN), "/detect").is_some());

        let r = run(LAUNCH, CONTRACT, PLAN, &[], false);
        has(&r, "/lidar", "the target host");
        let old = hosts::model("5.15.0-176-generic", false, 950_000);
        let r = run(LAUNCH, CONTRACT, PLAN, &[&old, hosts::TERMS], false);
        has(&r, "/lidar", "not PREEMPT_RT");
        assert!(r.render().contains("NOT BOUNDED"));
    }

    /// A chain with two ends, /cmd through detect and brake, and /alarm on a
    /// CPU of its own over a link nobody states. As far as it is known the
    /// alarm comes first, so it is not the route, and the total is no bound.
    /// (Branches that join need no such look: the join's own response time
    /// already rests on how late each of its inputs is.)
    #[test]
    fn an_unstated_step_on_the_way_to_another_end_leaves_no_bound() {
        let launch = LAUNCH.replace(
            "</launch>",
            "  <node pkg=\"p\" exec=\"alarm\" name=\"alarm\"/>\n</launch>",
        );
        let plan = PLAN.to_string()
            + "  alarm: { sched_class: SCHED_FIFO, priority: 20, core: 1, budget: 1ms }\n";
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        let chain = |link: &str, route: &str| {
            let contract = CONTRACT
                .replace(
                    "event_chains:",
                    &format!(
                        "  alarm:\n    sub: {{ scan: {{ {link} }} }}\n    pub: {{ alarm: {{}} }}\n    \
                         paths:\n      raise: {{ trigger: {{ input: [scan] }}, output: [alarm], \
                         max_latency: 5ms }}\nevent_chains:"
                    ),
                )
                .replace("sub: [detect/scan]", "sub: [detect/scan, alarm/scan]")
                .replace("output: [/cmd]", "output: [/cmd, /alarm]")
                .replace("max_latency: 60ms", &format!("max_latency: 60ms{route}"))
                + "  /alarm: { type: std_msgs/msg/Header, pub: [alarm/alarm] }\n";
            let r = run(&launch, &contract, &plan, &q, false);
            let c = &r.chains[0];
            (c.route.clone(), c.total_ms, c.missing.clone())
        };
        let long: Vec<String> = ["/lidar", "/detect", "/brake"].map(String::from).into();
        assert_eq!(chain("link: local", ""), (long.clone(), 18.0, vec![]));
        let (route, _, missing) = chain("", "");
        assert_eq!(route, long);
        assert!(
            missing
                .iter()
                .any(|m| m.contains("/scan takes from /lidar to /alarm")),
            "{missing:?}"
        );
    }

    #[test]
    fn a_cycle_of_messages_ends_without_a_bound() {
        let cycle = CONTRACT
            .replace(
                "sub: { obstacles: { link: local } }",
                "sub: { obstacles: { link: local }, back: { link: local } }",
            )
            .replace("input: [obstacles] }", "input: [obstacles, back] }")
            .replace(
                "pub: [brake/cmd] }",
                "pub: [brake/cmd], sub: [brake/back] }",
            );
        assert_eq!(ms(&on_quiet(&cycle, PLAN), "/brake"), None);
    }

    #[test]
    fn the_host_is_charged() {
        let model = hosts::model("6.8.0-rt", true, 950_000);
        let r = run(LAUNCH, CONTRACT, PLAN, &[&model, hosts::TERMS], false);
        // 2 + kernel 0.1 + lock 0.02 + interrupts 0.05 + middleware 0.1, the
        // last two twice.
        assert_eq!(ms(&r, "/lidar"), Some(2.42));
        // 65% busy never reaches a limit of 95%; at 30% it does.
        let low = hosts::model("6.8.0-rt", true, 300_000);
        let r = run(LAUNCH, CONTRACT, PLAN, &[&low, hosts::TERMS], false);
        assert!(ms(&r, "/lidar").unwrap() > 700.0);
        let new = hosts::model("6.12.0-rt", true, 950_000);
        let r = run(LAUNCH, CONTRACT, PLAN, &[&new, hosts::TERMS], false);
        assert!(ms(&r, "/lidar").unwrap() > 52.0);
        // No CPU is left for play_launch's monitor.
        let one = hosts::model("6.8.0-rt", true, -1).replace("0-2,5", "2");
        let r = run(LAUNCH, CONTRACT, PLAN, &[&one, hosts::TERMS], false);
        assert_eq!(ms(&r, "/lidar"), Some(7.42), "2.5 ms, twice");
    }

    #[test]
    fn composables_of_a_container_share_its_thread() {
        let launch = |exec: &str| {
            format!(
                r#"<launch>
  <node pkg="p" exec="lidar" name="lidar"/>
  <node_container pkg="rclcpp_components" exec="{exec}" name="box" namespace="/">
    <composable_node pkg="p" plugin="p::Detect" name="detect"/>
    <composable_node pkg="p" plugin="p::Brake" name="brake"/>
  </node_container>
</launch>"#
            )
        };
        let plan = PLAN.to_string()
            + "  box: { sched_class: SCHED_FIFO, priority: 20, core: 2, budget: 8ms }\n";
        let q = quiet();
        let q: Vec<&str> = q.iter().map(String::as_str).collect();
        let of = |exec: &str, isolated, stock| {
            run_in(&launch(exec), CONTRACT, &plan, &q, isolated, stock)
        };
        let r = of("component_container", false, true);
        assert_eq!(ms(&r, "/detect"), ms(&r, "/brake"), "one thread");
        assert_eq!(ms(&r, "/brake"), Some(15.0));
        let r = of("component_container_mt", false, false);
        assert!(missing(&r, "/brake")[0].contains("a single thread"));
        let r = of("component_container_mt", true, false);
        assert_eq!(ms(&r, "/brake"), Some(5.0), "a process of its own");
        // #49: brake alone in a process of its own; detect stays on the
        // container's executor. With a multi-threaded container detect is
        // not bounded, and neither is brake, which shares CPU 2 with it.
        let only_brake = || {
            crate::ros::composable_processes::ComposableProcesses::Only(std::sync::Arc::new(
                |n: &str| n == "/brake",
            ))
        };
        let r = run_with(
            &launch("component_container_mt"),
            CONTRACT,
            &plan,
            &q,
            only_brake(),
            false,
        );
        assert!(missing(&r, "/detect")[0].contains("a single thread"));
        // With one thread, both are bounded, and no longer as one thread.
        let r = run_with(
            &launch("component_container"),
            CONTRACT,
            &plan,
            &q,
            only_brake(),
            true,
        );
        let (brake, detect) = (ms(&r, "/brake"), ms(&r, "/detect"));
        assert!(brake.is_some() && detect.is_some(), "{brake:?} {detect:?}");
        assert_ne!(brake, detect, "brake is not on detect's thread");
        // By rank, brake comes before detect: 3 twice, lidar 2, and detect's 8
        // when it is running.
        let r = of("component_container", false, false);
        assert_eq!(ms(&r, "/brake"), Some(16.0));
        assert_eq!(ms(&r, "/detect"), Some(15.0));

        // The container's schedule is theirs, with none of their own.
        let own = |node: &str, prio| {
            format!("{node}: {{ sched_class: SCHED_FIFO, priority: {prio}, core: 2, ")
        };
        let only_box = plan
            .replace(&own("detect", 20), "detect: { ")
            .replace(&own("brake", 25), "brake: { ");
        let r = run(
            &launch("component_container"),
            CONTRACT,
            &only_box,
            &q,
            false,
        );
        assert_eq!(ms(&r, "/brake"), Some(16.0));
    }
}
