//! Measured execution cost — the pure core (phase 58 W2).
//!
//! `budget_us` in a platform file is a `SCHED_DEADLINE` **runtime**: CPU time
//! per period. Until W2 there was no way to obtain one, so a contract's
//! `max_latency_ms` — a *budget*, not a cost — was passed in its place, and
//! the mapper derived reservations from a number that never described
//! execution at all.
//!
//! The interception layer already timestamps every `rcl_publish`/`rcl_take`.
//! W2 adds a second reading, `CLOCK_THREAD_CPUTIME_ID`, and this module turns
//! the pair into two quantities that must not be confused:
//!
//! - **cost** — the thread's CPU time over a path's whole callback, up to the
//!   executor's next wait (#280). This is what `budget_us` takes. In a
//!   recording without message callbacks it is the time from the path's input
//!   take to its output publish, which leaves out what comes after.
//! - **response** — wall-clock from the take to the publish. Carries preemption,
//!   blocking and DDS wakeup latency. Reported beside cost, never as it; the
//!   gap between the two *is* the preemption.
//!
//! Everything here is pure: events and path declarations in, statistics out.
//! Reading files and rendering YAML live in `commands/measure.rs`.

use serde::{Deserialize, Serialize};
use std::collections::HashMap;

// ---------------------------------------------------------------------------
// The on-disk record — `play_log/<ts>/interception/events.jsonl`
// ---------------------------------------------------------------------------

/// One line of `events.jsonl`.
///
/// Two record kinds share the file because topic names are learned lazily:
/// the `.so` ships a topic's name in chunks, which can arrive after messages
/// on that topic have already been recorded. Writing hashes as they happen and
/// names whenever they resolve keeps the writer streaming (no buffering a
/// whole run in memory) at the cost of one map-building pass in the reader.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "r")]
pub enum Record {
    /// A publish or take.
    #[serde(rename = "e")]
    Event(RunEvent),
    /// `topic_hash` → topic FQN, as resolved by the name catalog.
    #[serde(rename = "t")]
    TopicName { h: u64, n: String },
    /// play_launch #105, #280: one callback of a timer or a subscription.
    #[serde(rename = "j")]
    Job(JobRecord),
}

/// `jobs::Trigger::Timer` in a `JobEnd` event's `_pad[0]`.
pub const TIMER_TRIGGER: u8 = 2;
/// `jobs::Trigger::Message`.
pub const MESSAGE_TRIGGER: u8 = 1;

fn timer_trigger() -> u8 {
    TIMER_TRIGGER
}

fn is_timer(k: &u8) -> bool {
    *k == TIMER_TRIGGER
}

/// One callback, from the interceptor's `JobEnd` (play_launch #105): from its
/// `rcl_timer_call` or its take to the thread's next callback boundary, which
/// for a callback that no other follows at once is the executor's next wait.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JobRecord {
    /// Node that owns the ring, as [`RunEvent::n`].
    pub n: String,
    /// The rcl timer's or subscription's id: every callback of one carries the
    /// same.
    pub id: u64,
    /// What started it. A recording from before #280 has timers only.
    #[serde(default = "timer_trigger", skip_serializing_if = "is_timer")]
    pub k: u8,
    /// `CLOCK_MONOTONIC` nanoseconds at its end.
    pub t: u64,
    /// Elapsed nanoseconds.
    pub e: u64,
    /// The thread's CPU nanoseconds over it.
    pub c: u64,
    /// The thread it ran on.
    pub tid: u32,
    /// How long after its nominal instant it started, us, on the timer's own
    /// clock (play_launch #185). Absent when rcl did not say, and in a run
    /// recorded before it was asked.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub l: Option<u32>,
    /// The thread's CPU nanoseconds from the start of the executor's wait to
    /// this callback's start (#280). Absent in a run recorded before it was
    /// asked.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub w: Option<u32>,
}

/// Which side of the wire an event is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Dir {
    #[serde(rename = "pub")]
    Publish,
    #[serde(rename = "take")]
    Take,
}

/// A single publish or take, as recorded during a run.
///
/// Field names are one or two characters: this is per-message data, and a run
/// of any length writes a lot of lines.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RunEvent {
    /// Node that owns the ring this came from. For a container ring this is
    /// the container, not the composable node inside it.
    pub n: String,
    /// Publish or take.
    pub d: Dir,
    /// FNV-1a hash of the topic FQN; resolved via [`Record::TopicName`].
    pub h: u64,
    /// `header.stamp.sec`.
    pub s: i32,
    /// `header.stamp.nanosec`.
    pub ns: u32,
    /// `CLOCK_MONOTONIC` nanoseconds.
    pub t: u64,
    /// `CLOCK_THREAD_CPUTIME_ID` nanoseconds.
    pub c: u64,
    /// Producing thread id — `cpu_ns` is per-thread, so a delta across two
    /// different tids is meaningless.
    pub tid: u32,
}

impl RunEvent {
    /// The message identity shared by a publish and the takes that receive
    /// it. `None` when the message carried no `header.stamp` (stamp 0), which
    /// cannot be correlated with anything.
    pub fn stamp_key(&self) -> Option<u64> {
        ((self.s != 0) || (self.ns != 0)).then_some(((self.s as u32 as u64) << 32) | self.ns as u64)
    }
}

// ---------------------------------------------------------------------------
// What we are measuring against
// ---------------------------------------------------------------------------

/// One declared node path, with its endpoints already resolved to topic FQNs.
#[derive(Debug, Clone)]
pub struct PathSpec {
    /// `<node fqn>/<path name>`, the model's `contracts.node_paths` key.
    pub key: String,
    /// Owning node FQN.
    pub node: String,
    /// Human-readable path name (the part after the node FQN).
    pub name: String,
    /// Input topic FQNs. Empty means the path is not input-triggered.
    pub inputs: Vec<String>,
    /// Output topic FQNs.
    pub outputs: Vec<String>,
}

// ---------------------------------------------------------------------------
// Results
// ---------------------------------------------------------------------------

/// Percentiles over one measured quantity, in nanoseconds.
#[derive(Debug, Clone, PartialEq)]
pub struct Dist {
    /// The floor. For `response` this is the path's best-case latency —
    /// the `min_latency` a contract declares so that `max_jitter` can be
    /// falsified (`jitter-range`). A measured floor is the only honest one:
    /// nothing in a launch file or a contract knows it.
    pub min: u64,
    pub p50: u64,
    pub p99: u64,
    pub max: u64,
}

/// A path that produced usable measurements.
#[derive(Debug, Clone, PartialEq)]
pub struct PathStats {
    /// Number of samples of the cost.
    pub samples: usize,
    /// Number of samples of the response.
    pub responses: usize,
    /// Thread CPU time — the quantity `budget_us` wants.
    pub cost: Dist,
    /// Wall-clock from the take (a timer path: the callback's start) to the
    /// publish, over the pairs (the callbacks that published) — cost plus
    /// everything that happened to the thread in between (rlm K53).
    pub response: Dist,
    /// Pairs matched by stamp but rejected because the take and the publish
    /// ran on different threads, so their CPU counters are unrelated.
    pub cross_thread_rejected: usize,
    /// Pairs rejected because the CPU delta exceeded the wall-clock delta —
    /// impossible for one continuous stretch of one thread, whatever the
    /// thread ids said. Counted separately from `cross_thread_rejected`
    /// because it means something different: same thread, but the two
    /// readings did not bracket a single invocation.
    pub impossible_rejected: usize,
    /// A timer path (#105): of `samples`, its timer's callbacks, how many
    /// published one of its outputs: the response's samples. The rest ran
    /// too and are in the cost. `None` for an input path.
    pub timer_published: Option<usize>,
    /// The executor's CPU time before each callback, from the start of its wait
    /// (#280). `None` in a recording that does not have it.
    pub between: Option<Dist>,
    /// An input path whose callbacks were recorded (#280): the CPU time from the
    /// take to the publish alone, which `cost` was before. `None` for a timer
    /// path, and for an input path whose `cost` is still that.
    pub until_publish: Option<Dist>,
    /// The one callback the path runs in, when the run shows exactly one: its
    /// process, what starts it, and its timer or subscription. `None` when it
    /// shows several or none.
    pub callback: Option<Box<Callback>>,
}

pub type Callback = (String, u8, u64);

/// Why a declared path produced no number — each of these is reported rather
/// than omitted, because an omission reads as "costs nothing".
#[derive(Debug, Clone, PartialEq)]
pub enum NotMeasured {
    /// No input endpoints and no timer callbacks recorded: nothing to anchor
    /// the start of an invocation to. A run records timer callbacks when it
    /// records events from its start (play_launch #105); an older run, or
    /// one whose recording was switched on later, has none.
    NoInputTrigger,
    /// Timer callbacks were recorded in the path's process, but none
    /// published one of its outputs, so none can be told to be its timer.
    NoTimerPublished { jobs: usize },
    /// Messages were seen but carried no `header.stamp`, so a publish cannot
    /// be tied to the take that caused it.
    Unstamped { messages: usize },
    /// The path is declared but no matching traffic appeared in this run.
    NotObserved,
    /// Stamped traffic existed on both ends but no publish shared a stamp
    /// with a preceding take — the declared causal relationship did not
    /// happen the way the contract says it does.
    NoPairs { publishes: usize, takes: usize },
}

/// Per-path verdict.
#[derive(Debug, Clone, PartialEq)]
pub enum Outcome {
    Measured(PathStats),
    NotMeasured(NotMeasured),
}

/// One path's result.
#[derive(Debug, Clone)]
pub struct PathResult {
    pub key: String,
    pub node: String,
    pub name: String,
    pub outcome: Outcome,
}

// ---------------------------------------------------------------------------
// Parsing
// ---------------------------------------------------------------------------

/// Parsed contents of an `events.jsonl` file.
#[derive(Debug, Default, Clone)]
pub struct Run {
    pub events: Vec<RunEvent>,
    /// topic_hash → FQN. Incomplete for topics whose name chunks never
    /// arrived; such events simply never match a declared path.
    pub topics: HashMap<u64, String>,
    /// play_launch #105: the timer callbacks.
    pub jobs: Vec<JobRecord>,
    /// #280: the callbacks of subscriptions.
    pub message_jobs: Vec<JobRecord>,
    /// Lines that failed to parse. A truncated final line is normal — the
    /// file is written streaming and a killed run leaves one — so this is
    /// surfaced as a count, not an error.
    pub malformed_lines: usize,
}

/// Parse an `events.jsonl` body. Never fails: unreadable lines are counted.
pub fn parse_run(body: &str) -> Run {
    let mut run = Run::default();
    for line in body.lines() {
        if line.trim().is_empty() {
            continue;
        }
        match serde_json::from_str::<Record>(line) {
            Ok(Record::Event(e)) => run.events.push(e),
            Ok(Record::TopicName { h, n }) => {
                run.topics.insert(h, n);
            }
            Ok(Record::Job(j)) if is_timer(&j.k) => run.jobs.push(j),
            Ok(Record::Job(j)) if j.k == MESSAGE_TRIGGER => run.message_jobs.push(j),
            Ok(Record::Job(_)) => {}
            Err(_) => run.malformed_lines += 1,
        }
    }
    run
}

// ---------------------------------------------------------------------------
// Measurement
// ---------------------------------------------------------------------------

/// How far `cost` may exceed `response` before the pair is considered
/// impossible rather than merely imprecise.
///
/// The two clocks are read microseconds apart inside each hook, and thread CPU
/// accounting is not sampled at the same instant as `CLOCK_MONOTONIC`. For a
/// callback that is fully CPU-bound the two deltas are the *same interval*, so
/// the skew shows up as a cost a few hundred nanoseconds over the wall time.
/// Measured on rt_av_demo (43 such pairs on an 8 ms callback): 1 ns minimum,
/// 60 ns median, **621 ns maximum**.
///
/// Discarding those would be actively harmful: a CPU-bound invocation is
/// precisely the one whose cost is highest, so the rejected samples are the
/// tail that sets the budget. Within tolerance the two readings are taken as
/// equal; beyond it — orders of magnitude beyond, which is where genuinely
/// unrelated counters land — the pair is rejected.
const CLOCK_SKEW_TOLERANCE_NS: u64 = 10_000;

/// A publish paired with the take that caused it.
struct Pair {
    cost_ns: u64,
    response_ns: u64,
}

/// Measure every declared path against a run.
///
/// Results come back in `paths` order so the caller controls presentation.
pub fn measure(run: &Run, paths: &[PathSpec]) -> Vec<PathResult> {
    // Resolve topic FQN → hash once; the events carry hashes.
    let by_name: HashMap<&str, u64> = run.topics.iter().map(|(h, n)| (n.as_str(), *h)).collect();

    paths
        .iter()
        .map(|spec| PathResult {
            key: spec.key.clone(),
            node: spec.node.clone(),
            name: spec.name.clone(),
            outcome: measure_one(run, spec, &by_name),
        })
        .collect()
}

fn measure_one(run: &Run, spec: &PathSpec, by_name: &HashMap<&str, u64>) -> Outcome {
    if spec.inputs.is_empty() {
        return measure_timer(run, spec, by_name);
    }

    let hashes = |topics: &[String]| -> Vec<u64> {
        topics
            .iter()
            .filter_map(|t| by_name.get(t.as_str()).copied())
            .collect()
    };
    let in_hashes = hashes(&spec.inputs);
    let out_hashes = hashes(&spec.outputs);

    // The ring's owning node is how we tell one process's events from
    // another's. Composable nodes share their container's ring, so a name
    // mismatch is not proof of absence — fall back to matching on topics
    // alone, which is still correct as long as two processes don't both
    // publish the same topic (in which case the model is already ambiguous).
    let node_matches: bool = run.events.iter().any(|e| e.n == spec.node);

    let relevant = |e: &RunEvent| !node_matches || e.n == spec.node;

    let mut takes: Vec<&RunEvent> = Vec::new();
    let mut publishes: Vec<&RunEvent> = Vec::new();
    let mut unstamped = 0usize;
    for e in &run.events {
        if !relevant(e) {
            continue;
        }
        let is_in = e.d == Dir::Take && in_hashes.contains(&e.h);
        let is_out = e.d == Dir::Publish && out_hashes.contains(&e.h);
        if !is_in && !is_out {
            continue;
        }
        if e.stamp_key().is_none() {
            unstamped += 1;
            continue;
        }
        if is_in {
            takes.push(e);
        } else {
            publishes.push(e);
        }
    }

    if takes.is_empty() && publishes.is_empty() {
        return Outcome::NotMeasured(if unstamped > 0 {
            NotMeasured::Unstamped {
                messages: unstamped,
            }
        } else {
            NotMeasured::NotObserved
        });
    }

    // Index takes by stamp. A stamp can be taken more than once (several
    // subscriptions, or a re-take); the one that started the invocation that
    // produced a given publish is the LATEST take at or before it.
    let mut takes_by_stamp: HashMap<u64, Vec<&RunEvent>> = HashMap::new();
    for t in &takes {
        takes_by_stamp
            .entry(t.stamp_key().unwrap())
            .or_default()
            .push(t);
    }
    for v in takes_by_stamp.values_mut() {
        v.sort_by_key(|e| e.t);
    }

    let mut pairs: Vec<Pair> = Vec::new();
    let mut cross_thread = 0usize;
    let mut impossible = 0usize;
    for p in &publishes {
        let stamp = p.stamp_key().unwrap();
        let Some(candidates) = takes_by_stamp.get(&stamp) else {
            continue;
        };
        let Some(t) = candidates.iter().rev().find(|t| t.t <= p.t) else {
            continue;
        };
        if t.tid != p.tid || t.tid == 0 {
            // Different threads: the CPU counters are unrelated, so their
            // difference is not a cost. Counted and reported rather than
            // silently dropped — it means the path did not run the way it
            // was declared.
            cross_thread += 1;
            continue;
        }
        let response_ns = p.t.saturating_sub(t.t);
        if p.c < t.c {
            // CPU time going backwards is not skew; it is a different thread's
            // counter, or a reading from before this thread existed.
            impossible += 1;
            continue;
        }
        let raw_cost_ns = p.c - t.c;
        // A thread cannot consume more CPU than the wall time it spans. Past
        // the skew tolerance that means the readings are not one continuous
        // stretch of one thread's execution, whatever the tids say.
        let cost_ns = if raw_cost_ns > response_ns {
            if raw_cost_ns - response_ns > CLOCK_SKEW_TOLERANCE_NS {
                impossible += 1;
                continue;
            }
            response_ns
        } else {
            raw_cost_ns
        };
        pairs.push(Pair {
            cost_ns,
            response_ns,
        });
    }

    if pairs.is_empty() {
        return Outcome::NotMeasured(NotMeasured::NoPairs {
            publishes: publishes.len(),
            takes: takes.len(),
        });
    }

    let mut costs: Vec<u64> = pairs.iter().map(|p| p.cost_ns).collect();
    let mut resps: Vec<u64> = pairs.iter().map(|p| p.response_ns).collect();
    costs.sort_unstable();
    resps.sort_unstable();
    let until_publish = dist(&costs);
    let callbacks = message_callbacks(run, spec, &in_hashes);
    let between = between(callbacks.iter().copied());
    let callback = only_callback(callbacks.iter().copied());
    let mut whole: Vec<u64> = callbacks
        .into_iter()
        .filter(|j| j.c <= j.e + CLOCK_SKEW_TOLERANCE_NS)
        .map(|j| j.c.min(j.e))
        .collect();
    whole.sort_unstable();
    let recorded = !whole.is_empty();

    Outcome::Measured(PathStats {
        samples: if recorded { whole.len() } else { pairs.len() },
        responses: pairs.len(),
        cost: if recorded {
            dist(&whole)
        } else {
            until_publish.clone()
        },
        response: dist(&resps),
        cross_thread_rejected: cross_thread,
        impossible_rejected: impossible,
        timer_published: None,
        until_publish: recorded.then_some(until_publish),
        between,
        callback,
    })
}

fn only_callback<'a>(jobs: impl Iterator<Item = &'a JobRecord>) -> Option<Box<Callback>> {
    let all: std::collections::BTreeSet<_> = jobs.map(|j| (&j.n, j.k, j.id)).collect();
    match Vec::from_iter(all)[..] {
        [(n, k, id)] => Some(Box::new((n.clone(), k, id))),
        _ => None,
    }
}

fn between<'a>(jobs: impl Iterator<Item = &'a JobRecord>) -> Option<Dist> {
    let mut ns: Vec<u64> = jobs.filter_map(|j| j.w.map(u64::from)).collect();
    ns.sort_unstable();
    (!ns.is_empty()).then(|| dist(&ns))
}

/// The most CPU time that the executor of ring `node` took from the start of a
/// wait to the next callback, in ns. It holds reading the clock and going to
/// sleep, so it is no less than `sleep_setup` (#344). `None` where the run did
/// not record it.
pub fn longest_wait_work(run: &Run, node: &str) -> Option<u64> {
    let jobs = run.jobs.iter().chain(&run.message_jobs);
    jobs.filter(|j| j.n == node)
        .filter_map(|j| j.w.map(u64::from))
        .max()
}

/// How many callbacks the process of ring `node` ran, by what starts them.
pub fn callbacks_of(run: &Run, node: &str) -> usize {
    let jobs = run.jobs.iter().chain(&run.message_jobs);
    jobs.filter(|j| j.n == node)
        .map(|j| (j.k, j.id))
        .collect::<std::collections::HashSet<_>>()
        .len()
}

/// The callbacks of the subscriptions that take the path's inputs (#280), each
/// from its take to the thread's next callback boundary. A subscription is
/// one of them when a take of an input is inside a callback of it, on the
/// callback's thread. Every callback of those counts, the ones that published
/// nothing included, as for a timer.
fn message_callbacks<'a>(run: &'a Run, spec: &PathSpec, inputs: &[u64]) -> Vec<&'a JobRecord> {
    let node_matches = run.message_jobs.iter().any(|j| j.n == spec.node);
    let relevant = |n: &str| !node_matches || n == spec.node;
    let mut takes: HashMap<u32, Vec<u64>> = HashMap::new();
    for e in &run.events {
        if e.d == Dir::Take && e.tid != 0 && relevant(&e.n) && inputs.contains(&e.h) {
            takes.entry(e.tid).or_default().push(e.t);
        }
    }
    for v in takes.values_mut() {
        v.sort_unstable();
    }
    let jobs: Vec<&JobRecord> = run.message_jobs.iter().filter(|j| relevant(&j.n)).collect();
    let takes_input = |j: &JobRecord| {
        takes.get(&j.tid).is_some_and(|ts| {
            let first = ts.partition_point(|&t| t < j.t.saturating_sub(j.e));
            ts.get(first).is_some_and(|&t| t <= j.t)
        })
    };
    let subscriptions: std::collections::HashSet<(&str, u64)> = jobs
        .iter()
        .filter(|j| takes_input(j))
        .map(|j| (j.n.as_str(), j.id))
        .collect();
    jobs.into_iter()
        .filter(|j| subscriptions.contains(&(j.n.as_str(), j.id)))
        .collect()
}

/// The publishes of a timer path's outputs in one callback, on its thread:
/// the earliest and the latest, in ns after the callback's start.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Published {
    earliest: u64,
    latest: u64,
}

/// The callbacks of a timer path's timers, each with its publishes of the
/// path's outputs (`None`: it published none). Its timers are those with a
/// callback that did, on the callback's thread and inside it; every callback
/// of those timers is listed, the ones that published nothing included,
/// since the timer ran them too.
fn timer_callbacks<'a>(
    run: &'a Run,
    spec: &PathSpec,
    by_name: &HashMap<&str, u64>,
) -> Result<Vec<(&'a JobRecord, Option<Published>)>, NotMeasured> {
    let out: Vec<u64> = spec
        .outputs
        .iter()
        .filter_map(|t| by_name.get(t.as_str()).copied())
        .collect();
    // As for input paths: a composable's events are its container's.
    let node_matches = run.jobs.iter().any(|j| j.n == spec.node);
    let relevant = |n: &str| !node_matches || n == spec.node;
    let jobs: Vec<&JobRecord> = run.jobs.iter().filter(|j| relevant(&j.n)).collect();
    if jobs.is_empty() {
        return Err(NotMeasured::NoInputTrigger);
    }
    // Publishes on the outputs, by thread, in time order.
    let mut pubs: HashMap<u32, Vec<u64>> = HashMap::new();
    for e in &run.events {
        if e.d == Dir::Publish && relevant(&e.n) && out.contains(&e.h) && e.tid != 0 {
            pubs.entry(e.tid).or_default().push(e.t);
        }
    }
    for v in pubs.values_mut() {
        v.sort_unstable();
    }
    let published_in = |j: &JobRecord| {
        let start = j.t.saturating_sub(j.e);
        let ts = pubs.get(&j.tid)?;
        let inside = &ts[ts.partition_point(|&t| t < start)..ts.partition_point(|&t| t <= j.t)];
        Some(Published {
            earliest: inside.first()? - start,
            latest: inside.last()? - start,
        })
    };
    let timers: std::collections::HashSet<(&str, u64)> = jobs
        .iter()
        .filter(|j| published_in(j).is_some())
        .map(|j| (j.n.as_str(), j.id))
        .collect();
    if timers.is_empty() {
        return Err(NotMeasured::NoTimerPublished { jobs: jobs.len() });
    }
    Ok(jobs
        .iter()
        .filter(|j| timers.contains(&(j.n.as_str(), j.id)))
        .map(|&j| (j, published_in(j)))
        .collect())
}

/// How late a timer path's callbacks started after their nominal instants
/// t_0 + k * period (play_launch #185): its take jitter J is the largest.
/// The callback's own run time is no part of it.
#[derive(Debug, Clone, PartialEq)]
pub struct TakeJitter {
    pub max_us: u32,
    pub p99_us: u32,
    /// Callbacks whose lateness is known.
    pub n: usize,
    /// When the latest one started, seconds after the path's first callback.
    /// Near 0 it is start-up: a node still being built serves its first
    /// ticks late.
    pub at_s: f64,
}

/// `None` when no timer callback of the path was recorded with its lateness.
pub fn take_jitter(run: &Run, spec: &PathSpec) -> Option<TakeJitter> {
    let by_name: HashMap<&str, u64> = run.topics.iter().map(|(h, n)| (n.as_str(), *h)).collect();
    let callbacks = timer_callbacks(run, spec, &by_name).ok()?;
    let start = |j: &JobRecord| j.t.saturating_sub(j.e);
    let first = callbacks.iter().map(|(j, _)| start(j)).min()?;
    let mut late: Vec<(u32, u64)> = callbacks
        .iter()
        .filter_map(|(j, _)| Some((j.l?, start(j))))
        .collect();
    late.sort_unstable();
    let &(max_us, at) = late.last()?;
    let us: Vec<u64> = late.iter().map(|&(l, _)| l.into()).collect();
    Some(TakeJitter {
        max_us,
        p99_us: dist(&us).p99 as u32,
        n: us.len(),
        at_s: (at - first) as f64 / 1e9,
    })
}

/// Why an input's arrival jitter was not measured ([`arrival_jitter`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArrivalUnmeasured {
    /// Fewer than two takes.
    TooFewTakes,
    /// Two takes fell in one cycle of the grid, so the input does not
    /// arrive once per cycle and no tick can be named for each take.
    SeveralPerCycle,
}

/// How late an input that arrives once per cycle of a source timer was
/// taken after its nominal instant (play_launch #185): the same quantity as
/// a timer path's take jitter J, on the source timer's grid t_0 + k * period.
/// An rcl timer does not drift, so the grid is fixed by its period; t_0 is
/// the earliest the takes allow, so the least late take reads 0. Each take
/// is given the cycle nearest to its distance from the first take; a missed
/// cycle is skipped, and two takes in one cycle refuse the measurement.
/// Raw: the largest lateness seen, with no margin.
///
/// Two limits, stated rather than fixed. A take more than half a period
/// late is placed in the next cycle and reads as early, so the figure holds
/// only for lateness under half a period. And the figure is a spread from
/// the least late take, not a lateness from the tick itself: the grid's
/// origin is unknown, so a constant delay on every take reads 0.
pub fn arrival_jitter(takes: &[u64], period_ns: f64) -> Result<TakeJitter, ArrivalUnmeasured> {
    if takes.len() < 2 || period_ns <= 0.0 {
        return Err(ArrivalUnmeasured::TooFewTakes);
    }
    let mut takes = takes.to_vec();
    takes.sort_unstable();
    let first = takes[0];
    let mut cycles: Vec<(u64, f64)> = Vec::with_capacity(takes.len());
    for &t in &takes {
        let k = (((t - first) as f64) / period_ns).round();
        if cycles.last().is_some_and(|&(_, last)| last == k) {
            return Err(ArrivalUnmeasured::SeveralPerCycle);
        }
        cycles.push((t, k));
    }
    // Offset of each take from its cycle's start, relative to the first
    // take's grid; the grid's origin is the smallest of them.
    let offsets: Vec<(f64, u64)> = cycles
        .iter()
        .map(|&(t, k)| ((t - first) as f64 - k * period_ns, t))
        .collect();
    let origin = offsets
        .iter()
        .map(|&(o, _)| o)
        .fold(f64::INFINITY, f64::min);
    let mut late: Vec<(u64, u64)> = offsets
        .iter()
        .map(|&(o, t)| (((o - origin) / 1e3).round() as u64, t))
        .collect();
    late.sort_unstable();
    let &(max_us, at) = late.last().expect("two takes or more");
    let us: Vec<u64> = late.iter().map(|&(l, _)| l).collect();
    let clamp = |v: u64| u32::try_from(v).unwrap_or(u32::MAX);
    Ok(TakeJitter {
        max_us: clamp(max_us),
        p99_us: clamp(dist(&us).p99),
        n: us.len(),
        at_s: (at - first) as f64 / 1e9,
    })
}

/// play_launch #105: a path with no input is costed from its timer's
/// callbacks ([`timer_callbacks`]). Cost: each callback's CPU time, the ones
/// that published nothing included. Response (rlm register K53, play_launch
/// #202): from the callback's start to its publish, over the callbacks that
/// publish; with several outputs, the latest publish for every percentile
/// and `max`, the earliest for `min`. Never the callback's elapsed time: in a
/// multi-threaded executor that holds the thread's wait on the executor's
/// lock after the callback returned.
fn measure_timer(run: &Run, spec: &PathSpec, by_name: &HashMap<&str, u64>) -> Outcome {
    let callbacks = match timer_callbacks(run, spec, by_name) {
        Ok(c) => c,
        Err(why) => return Outcome::NotMeasured(why),
    };
    let mut impossible = 0usize;
    let mut published = 0usize;
    let mut costs = Vec::new();
    let mut resps = Vec::new();
    let mut earliest = u64::MAX;
    for (j, publishes) in &callbacks {
        if j.c > j.e && j.c - j.e > CLOCK_SKEW_TOLERANCE_NS {
            impossible += 1;
            continue;
        }
        costs.push(j.c.min(j.e));
        if let Some(p) = publishes {
            published += 1;
            resps.push(p.latest);
            earliest = earliest.min(p.earliest);
        }
    }
    if resps.is_empty() {
        return Outcome::NotMeasured(NotMeasured::NoTimerPublished {
            jobs: callbacks.len(),
        });
    }
    costs.sort_unstable();
    resps.sort_unstable();
    let mut response = dist(&resps);
    response.min = earliest;
    Outcome::Measured(PathStats {
        samples: costs.len(),
        responses: published,
        cost: dist(&costs),
        response,
        cross_thread_rejected: 0,
        impossible_rejected: impossible,
        timer_published: Some(published),
        until_publish: None,
        between: between(callbacks.iter().map(|(j, _)| *j)),
        callback: only_callback(callbacks.iter().map(|(j, _)| *j)),
    })
}

/// Percentiles over a sorted, non-empty slice.
///
/// Nearest-rank: the p-th percentile is the smallest observation at or above
/// p% of the sample. No interpolation — an interpolated value is a number that
/// was never observed, which is the wrong kind of number to hand someone as a
/// measurement.
fn dist(sorted: &[u64]) -> Dist {
    debug_assert!(!sorted.is_empty());
    let pick = |p: f64| -> u64 {
        let rank = (p * sorted.len() as f64).ceil() as usize;
        sorted[rank.saturating_sub(1).min(sorted.len() - 1)]
    };
    Dist {
        min: sorted[0],
        p50: pick(0.50),
        p99: pick(0.99),
        max: *sorted.last().unwrap(),
    }
}

/// The measured paths of a node, those that run in one callback together
/// (#291): `detect` and `declare_lost`, both released by `/scan`, are two
/// outcomes of one function. A path whose callback is not known stands alone.
pub fn by_callback<'a>(results: &[&'a PathResult]) -> Vec<Vec<(&'a PathResult, &'a PathStats)>> {
    let mut out: Vec<Vec<(&PathResult, &PathStats)>> = Vec::new();
    for r in results {
        let Outcome::Measured(s) = &r.outcome else {
            continue;
        };
        let same = |g: &&mut Vec<(&PathResult, &PathStats)>| {
            s.callback.is_some() && g[0].1.callback == s.callback
        };
        match out.iter_mut().find(same) {
            Some(g) => g.push((r, s)),
            None => out.push(vec![(r, s)]),
        }
    }
    out
}

/// One node's budget in microseconds: the longest of each callback with the
/// executor's work before it, summed over the node's callbacks. The two maxima
/// need not have come together; they could.
///
/// A reservation is for the node's thread, and whether two callbacks run within
/// one period is not knowable from a trace, so this sums them.
/// [`path_budgets_us`] has each one's own.
pub fn node_budget_us(results: &[&PathResult]) -> Option<u64> {
    let total: u64 = by_callback(results).iter().map(|g| callback_ns(g)).sum();
    (total > 0).then_some(total.div_ceil(1_000))
}

/// The longest of one callback with the executor's work before it.
fn callback_ns(paths: &[(&PathResult, &PathStats)]) -> u64 {
    let cost = |s: &PathStats| s.cost.max + s.between.as_ref().map_or(0, |b| b.max);
    paths.iter().map(|(_, s)| cost(s)).max().unwrap_or(0)
}

/// `(path, microseconds)` for each measured path of a node with several
/// callbacks: its own callback's, the same for all paths of one. Empty where
/// the node has one callback, which its `budget` states.
pub fn path_budgets_us<'a>(results: &[&'a PathResult]) -> Vec<(&'a str, u64)> {
    let callbacks = by_callback(results);
    if callbacks.len() < 2 {
        return Vec::new();
    }
    let each = callbacks.iter().flat_map(|g| {
        let us = callback_ns(g).div_ceil(1_000).max(1);
        g.iter().map(move |(r, _)| (r.name.as_str(), us))
    });
    each.collect()
}

// ---------------------------------------------------------------------------
// Phase 71 — observed fault detection and reaction
// ---------------------------------------------------------------------------

/// A hazard, as `measure` needs it: which topics going silent IS the fault,
/// which topics carry the reaction, and the declared numbers to compare
/// against. Built from the model's `contracts.hazards` by the command.
#[derive(Debug, Clone)]
pub struct HazardSpec {
    pub key: String,
    /// Guard topic FQNs (all groups flattened — any one going silent is
    /// observed on its own).
    pub guards: Vec<String>,
    /// Topics the reaction commands the safe state on.
    pub sinks: Vec<String>,
    pub ftti_ms: Option<f64>,
    /// `safe_state.settle` at the sink, from the model.
    pub settle_ms: Option<f64>,
    /// `(subscriber, within_ms)` for every `fault_reaction` on a guard that
    /// promised a per-hop bound.
    pub within: Vec<(String, f64)>,
    /// Any detector on the route reports through `/diagnostics`, so the
    /// first publish there after the fault is the observable detection mark.
    pub via_diagnostics: bool,
    /// rlm v0.3.18 (#6): the levels the hazard runs that state their own
    /// deadline, each judged on the first publish on its outputs.
    pub levels: Vec<crate::runtime_enforcement::view::LevelDeadline>,
}

/// One guard that went silent during the run, and what followed.
#[derive(Debug, Clone, PartialEq)]
pub struct HazardObservation {
    pub key: String,
    pub guard: String,
    /// `CLOCK_MONOTONIC` ns of the guard's last publish — the fault.
    pub fault_ns: u64,
    /// First `/diagnostics` publish after the fault, when `via_diagnostics`.
    pub detected_ns: Option<u64>,
    /// First publish on a sink after the fault -- or, for a sink no
    /// instrumented process publishes, its first host TAKE (phase 83 F2).
    pub reacted_ns: Option<u64>,
    /// The reaction was observed where a host process TOOK the sink, not
    /// where it was published: the publisher is off-host (a safety island
    /// on an MCU), so the number includes the link hop to the host.
    pub observed_at_take: bool,
    /// How long the guard had been publishing before it stopped — so a
    /// topic that never started is not reported as one that died.
    pub alive_ms: f64,
    /// rlm v0.3.18 (#6): per level of `HazardSpec::levels`, in order, the
    /// first publish on its outputs after the fault.
    pub levels_ns: Vec<Option<u64>>,
}

impl HazardObservation {
    /// Fault to reaction, ms — the observed FDTI + FRTI minus the plant's
    /// settle, which no message records.
    pub fn reaction_ms(&self) -> Option<f64> {
        self.reacted_ns
            .map(|r| r.saturating_sub(self.fault_ns) as f64 / 1e6)
    }
    pub fn detection_ms(&self) -> Option<f64> {
        self.detected_ns
            .map(|d| d.saturating_sub(self.fault_ns) as f64 / 1e6)
    }
}

/// Find, per hazard, a guard topic that stopped publishing before the run
/// ended, and the first reaction that followed.
///
/// "Stopped" is judged against the topic's own cadence: silent for longer
/// than ten of its median inter-publish gaps (and at least 50ms), with the
/// run continuing past that. A topic that was silent for the whole run is
/// not a fault, it is a topic that never came up; it is skipped.
///
/// "Reaction" is the first sink publish after the fault **that carries no
/// upstream provenance**. The nominal pipeline forwards the guard's
/// `header.stamp` hop by hop, so the sink's response to the guard's LAST
/// message arrives a few milliseconds after the fault wearing that message's
/// stamp — and it is not a reaction, it is the tail of normal operation. A
/// reaction originates its own stamp. Measured on `rt_av_demo`: the first
/// rule reported 11ms for a 100ms lease; this one reports the lease. Where a
/// sink is unstamped, the fallback is the first publish after one nominal
/// period has passed.
pub fn observe_hazards(run: &Run, hazards: &[HazardSpec]) -> Vec<HazardObservation> {
    let fqn_of = |h: u64| run.topics.get(&h).map(String::as_str);
    let run_end = run.events.iter().map(|e| e.t).max().unwrap_or(0);
    let publishes = |topic: &str| -> Vec<u64> {
        let mut v: Vec<u64> = run
            .events
            .iter()
            .filter(|e| e.d == Dir::Publish && fqn_of(e.h) == Some(topic))
            .map(|e| e.t)
            .collect();
        v.sort_unstable();
        v
    };
    let mut out = Vec::new();
    for spec in hazards {
        let diag = if spec.via_diagnostics {
            publishes("/diagnostics")
        } else {
            Vec::new()
        };
        // Phase 83 F2: a sink that no instrumented process ever publishes is
        // published off-host (the island commands the brakes from an MCU), so
        // the first place the host can see the reaction is where it TAKES the
        // sink. Counted there, and labelled, rather than never counted.
        let host_published: std::collections::HashSet<&str> = run
            .events
            .iter()
            .filter(|e| e.d == Dir::Publish)
            .filter_map(|e| fqn_of(e.h))
            .filter(|f| spec.sinks.iter().any(|s| s == f))
            .collect();
        let mut sink_events: Vec<&RunEvent> = run
            .events
            .iter()
            .filter(|e| {
                fqn_of(e.h).is_some_and(|f| {
                    spec.sinks.iter().any(|s| s == f)
                        && match e.d {
                            Dir::Publish => true,
                            Dir::Take => !host_published.contains(f),
                        }
                })
            })
            .collect();
        sink_events.sort_by_key(|e| e.t);
        for guard in &spec.guards {
            let guard_stamps: std::collections::HashSet<u64> = run
                .events
                .iter()
                .filter(|e| e.d == Dir::Publish && fqn_of(e.h) == Some(guard.as_str()))
                .filter_map(RunEvent::stamp_key)
                .collect();
            let pubs = publishes(guard);
            if pubs.len() < 2 {
                continue;
            }
            let mut gaps: Vec<u64> = pubs.windows(2).map(|w| w[1] - w[0]).collect();
            gaps.sort_unstable();
            let median_gap = gaps[gaps.len() / 2];
            let silence_threshold = (median_gap * 10).max(50_000_000);
            let last = *pubs.last().unwrap();
            if run_end.saturating_sub(last) < silence_threshold {
                continue; // still publishing when the run ended
            }
            let reaction =
                sink_events
                    .iter()
                    .filter(|e| e.t > last)
                    .find(|e| match e.stamp_key() {
                        // Stamped: a reaction carries no guard provenance.
                        Some(k) => !guard_stamps.contains(&k),
                        // Unstamped: past one nominal period, the tail is over.
                        None => e.t > last + median_gap,
                    });
            out.push(HazardObservation {
                key: spec.key.clone(),
                guard: guard.clone(),
                fault_ns: last,
                detected_ns: diag.iter().copied().find(|t| *t > last),
                reacted_ns: reaction.map(|e| e.t),
                observed_at_take: reaction.is_some_and(|e| e.d == Dir::Take),
                alive_ms: (last - pubs[0]) as f64 / 1e6,
                levels_ns: spec
                    .levels
                    .iter()
                    .map(|l| {
                        run.events
                            .iter()
                            .filter(|e| e.d == Dir::Publish && e.t > last)
                            .filter(|e| {
                                fqn_of(e.h).is_some_and(|f| l.outputs.iter().any(|o| o == f))
                            })
                            .filter(|e| match e.stamp_key() {
                                Some(k) => !guard_stamps.contains(&k),
                                None => e.t > last + median_gap,
                            })
                            .map(|e| e.t)
                            .min()
                    })
                    .collect(),
            });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ev(n: &str, d: Dir, h: u64, stamp: u32, t: u64, c: u64, tid: u32) -> RunEvent {
        RunEvent {
            n: n.to_string(),
            d,
            h,
            s: stamp as i32,
            ns: 0,
            t,
            c,
            tid,
        }
    }

    fn spec() -> PathSpec {
        PathSpec {
            key: "/detector/detect".into(),
            node: "/detector".into(),
            name: "detect".into(),
            inputs: vec!["/scan".into()],
            outputs: vec!["/obstacles".into()],
        }
    }

    fn run_with(events: Vec<RunEvent>) -> Run {
        let mut topics = HashMap::new();
        topics.insert(1, "/scan".to_string());
        topics.insert(2, "/obstacles".to_string());
        Run {
            message_jobs: Vec::new(),
            events,
            topics,
            jobs: Vec::new(),
            malformed_lines: 0,
        }
    }

    #[test]
    fn pairs_take_and_publish_by_stamp() {
        let run = run_with(vec![
            ev("/detector", Dir::Take, 1, 100, 1_000, 500, 7),
            ev("/detector", Dir::Publish, 2, 100, 9_000, 8_500, 7),
        ]);
        let r = measure(&run, &[spec()]);
        let Outcome::Measured(s) = &r[0].outcome else {
            panic!("expected a measurement, got {:?}", r[0].outcome);
        };
        assert_eq!(s.samples, 1);
        // cost is the CPU delta (8_000), response the wall delta (8_000 too
        // here, since the fixture spends all its wall time running).
        assert_eq!(s.cost.max, 8_000);
        assert_eq!(s.response.max, 8_000);
    }

    #[test]
    fn cost_excludes_preemption_that_response_includes() {
        // 8 µs of CPU spread over 30 µs of wall clock: 22 µs preempted.
        let run = run_with(vec![
            ev("/detector", Dir::Take, 1, 100, 1_000, 500, 7),
            ev("/detector", Dir::Publish, 2, 100, 31_000, 8_500, 7),
        ]);
        let r = measure(&run, &[spec()]);
        let Outcome::Measured(s) = &r[0].outcome else {
            panic!("expected a measurement");
        };
        assert_eq!(s.cost.max, 8_000);
        assert_eq!(s.response.max, 30_000);
    }

    #[test]
    fn unrelated_stamps_do_not_pair() {
        let run = run_with(vec![
            ev("/detector", Dir::Take, 1, 100, 1_000, 500, 7),
            ev("/detector", Dir::Publish, 2, 999, 9_000, 8_500, 7),
        ]);
        let r = measure(&run, &[spec()]);
        assert_eq!(
            r[0].outcome,
            Outcome::NotMeasured(NotMeasured::NoPairs {
                publishes: 1,
                takes: 1
            })
        );
    }

    #[test]
    fn cross_thread_pair_is_rejected_not_measured() {
        // Same stamp, different threads: the CPU counters are unrelated, so
        // subtracting them would invent a cost.
        let run = run_with(vec![
            ev("/detector", Dir::Take, 1, 100, 1_000, 500, 7),
            ev("/detector", Dir::Publish, 2, 100, 9_000, 4_000_000, 9),
        ]);
        let r = measure(&run, &[spec()]);
        assert_eq!(
            r[0].outcome,
            Outcome::NotMeasured(NotMeasured::NoPairs {
                publishes: 1,
                takes: 1
            })
        );
    }

    #[test]
    fn cpu_exceeding_wall_time_is_rejected() {
        // Same tid, but 1 ms of CPU across 8 µs of wall clock is impossible —
        // the readings cannot be one continuous stretch of this thread.
        let run = run_with(vec![
            ev("/detector", Dir::Take, 1, 100, 1_000, 500, 7),
            ev("/detector", Dir::Publish, 2, 100, 9_000, 1_000_500, 7),
        ]);
        let r = measure(&run, &[spec()]);
        assert!(matches!(
            r[0].outcome,
            Outcome::NotMeasured(NotMeasured::NoPairs { .. })
        ));
    }

    #[test]
    fn a_cpu_bound_invocation_survives_clock_read_skew() {
        // 8 ms of CPU over 8 ms of wall clock, with the CPU reading 600 ns
        // ahead — the real, measured shape of a fully CPU-bound callback.
        // Rejecting it would throw away the most expensive samples, which are
        // the ones the budget is taken from.
        let run = run_with(vec![
            ev("/detector", Dir::Take, 1, 100, 1_000_000, 1_000_000, 7),
            ev("/detector", Dir::Publish, 2, 100, 9_000_000, 9_000_600, 7),
        ]);
        let r = measure(&run, &[spec()]);
        let Outcome::Measured(s) = &r[0].outcome else {
            panic!("expected a measurement, got {:?}", r[0].outcome);
        };
        assert_eq!(s.samples, 1);
        assert_eq!(s.impossible_rejected, 0);
        // Clamped to the wall time rather than reported above it: cost can
        // equal response, never exceed it.
        assert_eq!(s.cost.max, 8_000_000);
    }

    fn job(n: &str, id: u64, end: u64, elapsed: u64, cpu: u64, tid: u32) -> JobRecord {
        JobRecord {
            k: TIMER_TRIGGER,
            n: n.to_string(),
            id,
            t: end,
            e: elapsed,
            c: cpu,
            tid,
            l: None,
            w: None,
        }
    }

    fn timer_spec() -> PathSpec {
        let mut s = spec();
        s.inputs.clear();
        s
    }

    /// play_launch #105: a timer path is costed from the callbacks of the
    /// timer that published its output, inside the callback on its thread.
    /// That timer's callbacks that published nothing count too; another
    /// timer's, and a publish on another thread, do not.
    #[test]
    fn a_timer_path_is_costed_from_its_timers_callbacks() {
        let mut run = run_with(vec![
            // Inside timer 9's first callback (10..20 us), thread 7.
            ev("/detector", Dir::Publish, 2, 100, 15_000, 0, 7),
            // On another thread, inside timer 5's callback: not its timer.
            ev("/detector", Dir::Publish, 2, 101, 45_000, 0, 8),
        ]);
        run.jobs = vec![
            job("/detector", 9, 20_000, 10_000, 6_000, 7),
            job("/detector", 9, 120_000, 10_000, 2_000, 7),
            job("/detector", 5, 50_000, 10_000, 9_000, 7),
        ];
        let r = measure(&run, &[timer_spec()]);
        let Outcome::Measured(s) = &r[0].outcome else {
            panic!("expected a measurement, got {:?}", r[0].outcome);
        };
        assert_eq!(s.samples, 2);
        assert_eq!(s.timer_published, Some(1));
        assert_eq!(s.cost.max, 6_000);
        assert_eq!(s.cost.min, 2_000);
        // From the publishing callback's start (10 us) to its publish.
        assert_eq!(s.response.max, 5_000);
    }

    /// play_launch #202: in a multi-threaded executor a thread whose timer
    /// callback returned waits on the executor's lock until its next
    /// `rcl_wait`, where the job closes. The response runs from the
    /// callback's start to its publish (rlm K53): the latest of its outputs'
    /// for `max`, the earliest for `min`; the cost stays the CPU time.
    #[test]
    fn a_timer_paths_response_ends_at_its_publish_not_the_callbacks_end() {
        let ms = 1_000_000;
        let mut s = timer_spec();
        s.outputs.push("/detector/debug".into());
        let mut run = run_with(vec![
            // Timer 9 on threads 7 and 8; each tick publishes 2-3 ms in and
            // its job ends 150 ms after it started.
            ev("/detector", Dir::Publish, 2, 100, 2 * ms, 0, 7),
            ev("/detector", Dir::Publish, 2, 101, 103 * ms, 0, 8),
        ]);
        run.topics.insert(3, "/detector/debug".into());
        run.events
            .push(ev("/detector", Dir::Publish, 3, 101, 3 * ms, 0, 7));
        run.jobs = vec![
            job("/detector", 9, 150 * ms, 150 * ms, ms, 7),
            job("/detector", 9, 250 * ms, 150 * ms, ms, 8),
        ];
        let r = measure(&run, &[s]);
        let Outcome::Measured(s) = &r[0].outcome else {
            panic!("expected a measurement, got {:?}", r[0].outcome);
        };
        assert_eq!(s.timer_published, Some(2));
        assert_eq!(s.response.max, 3 * ms, "not the 150 ms job");
        assert_eq!(s.response.min, 2 * ms);
        assert_eq!(s.cost.max, ms);
    }

    /// Timer callbacks were recorded, but none published the path's output.
    #[test]
    fn a_timer_path_whose_callbacks_never_publish_is_named() {
        let mut run = run_with(vec![ev("/detector", Dir::Publish, 2, 100, 90_000, 0, 7)]);
        run.jobs = vec![job("/detector", 9, 20_000, 10_000, 6_000, 7)];
        let r = measure(&run, &[timer_spec()]);
        assert_eq!(
            r[0].outcome,
            Outcome::NotMeasured(NotMeasured::NoTimerPublished { jobs: 1 })
        );
    }

    /// play_launch #185: a fast callback released 30 ms late reports 30 ms,
    /// whatever the callbacks' own run times; another timer's lateness and a
    /// callback with none known are left out.
    #[test]
    fn take_jitter_is_the_latest_start_and_not_the_work() {
        let ms = 1_000_000;
        let mut run = run_with(vec![ev("/detector", Dir::Publish, 2, 100, 150 * ms, 0, 7)]);
        let late = |id, start: u64, work: u64, l| JobRecord {
            k: TIMER_TRIGGER,
            l,
            ..job("/detector", id, start + work, work, 0, 7)
        };
        run.jobs = vec![
            late(9, 100 * ms, 60 * ms, Some(0)),
            late(9, 230 * ms, ms, Some(30_000)),
            late(9, 300 * ms, 20 * ms, Some(10)),
            late(9, 400 * ms, ms, None),
            late(5, 450 * ms, ms, Some(90_000)),
        ];
        assert_eq!(
            take_jitter(&run, &timer_spec()),
            Some(TakeJitter {
                max_us: 30_000,
                p99_us: 30_000,
                n: 3,
                at_s: 0.13,
            })
        );
        for j in &mut run.jobs {
            j.l = None;
        }
        assert_eq!(take_jitter(&run, &timer_spec()), None);
    }

    /// play_launch #185: an input that arrives once per cycle of a 100 ms
    /// timer, taken 30 ms late once, reports 30 ms; a missed cycle is
    /// skipped; two takes in one cycle are refused.
    #[test]
    fn arrival_jitter_is_the_latest_take_on_the_source_grid() {
        let ms = 1_000_000u64;
        let p = 100.0 * ms as f64;
        // On the grid 7 ms after each tick, one 30 ms later, cycle 4 missed.
        let takes = [7 * ms, 107 * ms, 237 * ms, 307 * ms, 507 * ms];
        assert_eq!(
            arrival_jitter(&takes, p),
            Ok(TakeJitter {
                max_us: 30_000,
                p99_us: 30_000,
                n: 5,
                at_s: 0.23,
            })
        );
        // The first take being the late one moves the origin, not the answer.
        let takes = [37 * ms, 107 * ms, 207 * ms];
        assert_eq!(arrival_jitter(&takes, p).map(|j| j.max_us), Ok(30_000));
        assert_eq!(
            arrival_jitter(&[7 * ms, 20 * ms, 107 * ms], p),
            Err(ArrivalUnmeasured::SeveralPerCycle)
        );
        assert_eq!(
            arrival_jitter(&[7 * ms], p),
            Err(ArrivalUnmeasured::TooFewTakes)
        );
    }

    /// An `events.jsonl` written before #185 still reads.
    #[test]
    fn a_job_record_without_a_lateness_reads() {
        let run = parse_run(r#"{"r":"j","n":"/n","id":3,"t":9,"e":4,"c":2,"tid":1}"#);
        assert_eq!((run.jobs.len(), run.jobs[0].l), (1, None));
    }

    /// A job record survives the file: written by the recorder, read by
    /// `parse_run`.
    #[test]
    fn a_job_record_round_trips() {
        let line = serde_json::to_string(&Record::Job(job("/n", 3, 9, 4, 2, 1))).unwrap();
        let run = parse_run(&line);
        assert_eq!(run.jobs.len(), 1, "{line}");
        assert_eq!((run.jobs[0].id, run.jobs[0].e), (3, 4));
    }

    #[test]
    fn timer_triggered_path_is_named_not_omitted() {
        let mut s = spec();
        s.inputs.clear();
        let run = run_with(vec![ev("/detector", Dir::Publish, 2, 100, 9_000, 8_500, 7)]);
        let r = measure(&run, &[s]);
        assert_eq!(
            r[0].outcome,
            Outcome::NotMeasured(NotMeasured::NoInputTrigger)
        );
    }

    #[test]
    fn unstamped_traffic_is_named_not_omitted() {
        let run = run_with(vec![
            ev("/detector", Dir::Take, 1, 0, 1_000, 500, 7),
            ev("/detector", Dir::Publish, 2, 0, 9_000, 8_500, 7),
        ]);
        let r = measure(&run, &[spec()]);
        assert_eq!(
            r[0].outcome,
            Outcome::NotMeasured(NotMeasured::Unstamped { messages: 2 })
        );
    }

    #[test]
    fn declared_but_unexercised_path_is_named_not_omitted() {
        let run = run_with(vec![]);
        let r = measure(&run, &[spec()]);
        assert_eq!(r[0].outcome, Outcome::NotMeasured(NotMeasured::NotObserved));
    }

    #[test]
    fn latest_take_before_the_publish_wins() {
        // Same stamp taken twice (two subscriptions); the invocation that
        // published started at the second one.
        let run = run_with(vec![
            ev("/detector", Dir::Take, 1, 100, 1_000, 1_000, 7),
            ev("/detector", Dir::Take, 1, 100, 5_000, 5_000, 7),
            ev("/detector", Dir::Publish, 2, 100, 9_000, 9_000, 7),
        ]);
        let r = measure(&run, &[spec()]);
        let Outcome::Measured(s) = &r[0].outcome else {
            panic!("expected a measurement");
        };
        assert_eq!(s.cost.max, 4_000);
    }

    #[test]
    fn percentiles_are_nearest_rank() {
        let v: Vec<u64> = (1..=100).collect();
        let d = dist(&v);
        assert_eq!(d.min, 1);
        assert_eq!(d.p50, 50);
        assert_eq!(d.p99, 99);
        assert_eq!(d.max, 100);
    }

    #[test]
    fn max_is_what_a_budget_takes() {
        // 99 cheap invocations and one expensive one: p99 would throttle the
        // slow invocation every time it recurs, so the budget takes the max.
        let mut events = Vec::new();
        for i in 0..100u64 {
            let cost = if i == 42 { 50_000 } else { 1_000 };
            let stamp = (i + 1) as u32;
            events.push(ev(
                "/detector",
                Dir::Take,
                1,
                stamp,
                i * 1_000_000,
                i * 100_000,
                7,
            ));
            events.push(ev(
                "/detector",
                Dir::Publish,
                2,
                stamp,
                i * 1_000_000 + cost,
                i * 100_000 + cost,
                7,
            ));
        }
        let run = run_with(events);
        let r = measure(&run, &[spec()]);
        let Outcome::Measured(s) = &r[0].outcome else {
            panic!("expected a measurement");
        };
        assert_eq!(s.samples, 100);
        assert_eq!(s.cost.max, 50_000);
        assert_eq!(s.cost.p50, 1_000);
    }

    #[test]
    fn multi_path_node_budget_sums_maxima() {
        let mk = |name: &str, max: u64| PathResult {
            key: format!("/n/{name}"),
            node: "/n".into(),
            name: name.into(),
            outcome: Outcome::Measured(PathStats {
                samples: 1,
                responses: 1,
                cost: Dist {
                    min: 0,
                    p50: max,
                    p99: max,
                    max,
                },
                response: Dist {
                    min: 0,
                    p50: max,
                    p99: max,
                    max,
                },
                cross_thread_rejected: 0,
                impossible_rejected: 0,
                timer_published: None,
                until_publish: None,
                between: None,
                callback: None,
            }),
        };
        let a = mk("a", 3_000_000);
        let b = mk("b", 4_500_000);
        assert_eq!(node_budget_us(&[&a, &b]), Some(7_500));
    }

    #[test]
    fn node_with_no_measured_path_has_no_budget() {
        let r = PathResult {
            key: "/n/a".into(),
            node: "/n".into(),
            name: "a".into(),
            outcome: Outcome::NotMeasured(NotMeasured::NotObserved),
        };
        assert_eq!(node_budget_us(&[&r]), None);
    }

    #[test]
    fn budget_rounds_up_so_it_never_under_declares() {
        let r = PathResult {
            key: "/n/a".into(),
            node: "/n".into(),
            name: "a".into(),
            outcome: Outcome::Measured(PathStats {
                samples: 1,
                responses: 1,
                cost: Dist {
                    min: 0,
                    p50: 1,
                    p99: 1,
                    max: 8_000_001,
                },
                response: Dist {
                    min: 0,
                    p50: 1,
                    p99: 1,
                    max: 8_000_001,
                },
                cross_thread_rejected: 0,
                impossible_rejected: 0,
                timer_published: None,
                until_publish: None,
                between: None,
                callback: None,
            }),
        };
        assert_eq!(node_budget_us(&[&r]), Some(8_001));
    }

    #[test]
    fn parse_run_reads_events_and_names_and_tolerates_a_truncated_tail() {
        let body = concat!(
            r#"{"r":"t","h":1,"n":"/scan"}"#,
            "\n",
            r#"{"r":"e","n":"/detector","d":"take","h":1,"s":5,"ns":0,"t":10,"c":3,"tid":7}"#,
            "\n",
            r#"{"r":"e","n":"/detec"#,
        );
        let run = parse_run(body);
        assert_eq!(run.events.len(), 1);
        assert_eq!(run.topics.get(&1).map(String::as_str), Some("/scan"));
        assert_eq!(run.malformed_lines, 1);
        assert_eq!(run.events[0].d, Dir::Take);
    }

    #[test]
    fn record_roundtrips_through_json() {
        let e = ev("/n", Dir::Publish, 9, 3, 4, 5, 6);
        let line = serde_json::to_string(&Record::Event(e)).unwrap();
        let run = parse_run(&line);
        assert_eq!(run.events.len(), 1);
        assert_eq!(run.events[0].d, Dir::Publish);
        assert_eq!(run.events[0].tid, 6);
    }

    /// Phase 71: a guard that stops publishing is a fault; the first sink
    /// publish after it is the reaction; a guard that never stops is not.
    #[test]
    fn a_silent_guard_is_a_fault_and_the_next_sink_publish_is_the_reaction() {
        let scan = 11u64;
        let brake = 22u64;
        let mut run = Run::default();
        run.topics.insert(scan, "/safety/scan".into());
        run.topics.insert(brake, "/safety/brake_cmd".into());
        let ev = |h: u64, t: u64, stamp: u32| RunEvent {
            n: "/n".into(),
            d: Dir::Publish,
            h,
            s: 1,
            ns: stamp,
            t,
            c: 0,
            tid: 1,
        };
        // scan at 20ms cadence for 1s, then silence. The brake forwards each
        // scan's stamp 7ms later (the nominal chain), including for the LAST
        // scan — which arrives after the fault and must not count. The
        // reaction, 130ms after the last scan, carries its own stamp.
        for i in 0..50u64 {
            let stamp = 1000 + i as u32;
            run.events
                .push(ev(scan, 1_000_000_000 + i * 20_000_000, stamp));
            run.events
                .push(ev(brake, 1_000_000_000 + i * 20_000_000 + 7_000_000, stamp));
        }
        let last_scan = 1_000_000_000 + 49 * 20_000_000;
        run.events.push(ev(brake, last_scan + 130_000_000, 999_999));
        run.events
            .push(ev(brake, last_scan + 3_000_000_000, 999_998)); // run continues
        let spec = HazardSpec {
            key: "drive_blind".into(),
            guards: vec!["/safety/scan".into()],
            sinks: vec!["/safety/brake_cmd".into()],
            ftti_ms: Some(500.0),
            settle_ms: Some(200.0),
            within: vec![],
            via_diagnostics: false,
            levels: Vec::new(),
        };
        let obs = observe_hazards(&run, std::slice::from_ref(&spec));
        assert_eq!(obs.len(), 1, "{obs:?}");
        assert_eq!(obs[0].fault_ns, last_scan);
        // 7ms after the last scan the brake answered THAT scan — provenance
        // says so — and that is not the reaction. 130ms is.
        assert_eq!(obs[0].reaction_ms(), Some(130.0));

        assert!(!obs[0].observed_at_take);

        // A guard still publishing at the end is not a fault.
        let mut alive = run.clone();
        alive.events.push(ev(scan, last_scan + 3_000_000_000, 7));
        assert!(observe_hazards(&alive, std::slice::from_ref(&spec)).is_empty());

        // rlm v0.3.18 (#6): a level with its own deadline is timed from the
        // fault to the first provenance-free publish on its output.
        let leveled = HazardSpec {
            levels: vec![crate::runtime_enforcement::view::LevelDeadline {
                level: "brake".into(),
                outputs: vec!["/safety/brake_cmd".into()],
                within_ms: 100.0,
                settle_ms: Some(20.0),
            }],
            ..spec
        };
        let obs = observe_hazards(&run, std::slice::from_ref(&leveled));
        assert_eq!(obs[0].levels_ns, vec![Some(last_scan + 130_000_000)]);
    }

    /// Phase 83 F2: a sink published OFF-HOST (the island's braking command,
    /// from an MCU) never shows a host publish. Its first host take after the
    /// fault is the reaction, labelled as observed at the take -- where it
    /// used to be "NOTHING reacted".
    #[test]
    fn an_off_host_sink_is_observed_at_its_first_host_take() {
        let avail = 11u64;
        let cmd = 22u64;
        let mut run = Run::default();
        run.topics
            .insert(avail, "/system/operation_mode/availability".into());
        run.topics
            .insert(cmd, "/system/emergency/control_cmd".into());
        let ev = |d: Dir, h: u64, t: u64, stamp: u32| RunEvent {
            n: "/n".into(),
            d,
            h,
            s: 1,
            ns: stamp,
            t,
            c: 0,
            tid: 1,
        };
        // Availability at 10 Hz from the host, then silence. The island's
        // command reaches the host only as vehicle_cmd_gate's take.
        for i in 0..20u64 {
            run.events.push(ev(
                Dir::Publish,
                avail,
                1_000_000_000 + i * 100_000_000,
                1000 + i as u32,
            ));
        }
        let last = 1_000_000_000 + 19 * 100_000_000;
        run.events.push(ev(Dir::Take, cmd, last + 589_000_000, 777));
        run.events
            .push(ev(Dir::Take, cmd, last + 5_000_000_000, 778));
        let spec = HazardSpec {
            key: "hpc_loss".into(),
            guards: vec!["/system/operation_mode/availability".into()],
            sinks: vec!["/system/emergency/control_cmd".into()],
            ftti_ms: Some(10_000.0),
            settle_ms: None,
            within: vec![],
            via_diagnostics: false,
            levels: Vec::new(),
        };
        let obs = observe_hazards(&run, std::slice::from_ref(&spec));
        assert_eq!(obs.len(), 1, "{obs:?}");
        assert_eq!(obs[0].reaction_ms(), Some(589.0));
        assert!(obs[0].observed_at_take);

        // A sink a host process DOES publish is never judged by its takes.
        let mut hosted = run.clone();
        hosted
            .events
            .push(ev(Dir::Publish, cmd, last + 900_000_000, 779));
        let obs = observe_hazards(&hosted, &[spec]);
        assert_eq!(obs[0].reaction_ms(), Some(900.0));
        assert!(!obs[0].observed_at_take);
    }

    /// #280: the callback works on after its publish, and the executor after
    /// the callback. Both are in the callback's record and in the budget. A
    /// callback of another subscription is not, one that published nothing is,
    /// and a recording without callbacks still gives the take-to-publish time.
    #[test]
    fn a_message_path_costs_its_whole_callback() {
        let lines = [
            r#"{"r":"t","h":1,"n":"/in"}"#,
            r#"{"r":"t","h":2,"n":"/out"}"#,
            r#"{"r":"e","n":"/n","d":"take","h":1,"s":5,"ns":0,"t":1000100,"c":100,"tid":7}"#,
            r#"{"r":"e","n":"/n","d":"pub","h":2,"s":5,"ns":0,"t":3000100,"c":2000100,"tid":7}"#,
        ];
        let jobs = [
            // The one above: 2 ms to its publish, 5 ms in all.
            r#"{"r":"j","n":"/n","id":3,"k":1,"t":6000000,"e":5000000,"c":5000000,"tid":7}"#,
            // Published nothing.
            r#"{"r":"j","n":"/n","id":3,"k":1,"t":16000000,"e":9000000,"c":6000000,"tid":7}"#,
            // Another subscription, and a timer.
            r#"{"r":"j","n":"/n","id":4,"k":1,"t":26000000,"e":9000000,"c":9000000,"tid":7}"#,
            r#"{"r":"j","n":"/n","id":5,"t":36000000,"e":9000000,"c":9000000,"tid":7}"#,
        ];
        let spec = PathSpec {
            key: "/n/p".into(),
            node: "/n".into(),
            name: "p".into(),
            inputs: vec!["/in".into()],
            outputs: vec!["/out".into()],
        };
        let stats = |body: String| match &measure(&parse_run(&body), std::slice::from_ref(&spec))[0]
            .outcome
        {
            Outcome::Measured(s) => s.clone(),
            o => panic!("{o:?}"),
        };
        let s = stats([&lines[..], &jobs[..]].concat().join("\n"));
        assert_eq!((s.cost.max, s.samples, s.responses), (6_000_000, 2, 1));
        assert_eq!(s.until_publish.unwrap().max, 2_000_000);
        assert_eq!(s.response.max, 2_000_000);
        let old = stats(lines.join("\n"));
        assert_eq!((old.cost.max, old.until_publish), (2_000_000, None));
        assert_eq!((s.between, old.between), (None, None));
    }

    /// #280: the executor's work before a callback is in the budget, and apart
    /// from the callback's own cost.
    #[test]
    fn a_budget_holds_the_executors_work_before_the_callback() {
        let run = parse_run(
            r#"{"r":"t","h":2,"n":"/out"}
{"r":"e","n":"/n","d":"pub","h":2,"s":5,"ns":0,"t":2000,"c":0,"tid":7}
{"r":"j","n":"/n","id":3,"t":3000,"e":2000000,"c":1000000,"tid":7,"w":60000}
{"r":"j","n":"/n","id":3,"t":9000000,"e":3000000,"c":2000000,"tid":7,"w":50000}
{"r":"j","n":"/n","id":4,"k":1,"t":19000000,"e":3000000,"c":2000000,"tid":7,"w":90000}"#,
        );
        let spec = PathSpec {
            key: "/n/p".into(),
            node: "/n".into(),
            name: "p".into(),
            inputs: vec![],
            outputs: vec!["/out".into()],
        };
        let r = &measure(&run, &[spec])[0];
        let Outcome::Measured(s) = &r.outcome else {
            panic!("{r:?}")
        };
        assert_eq!(
            (s.cost.max, s.between.as_ref().unwrap().max),
            (2_000_000, 60_000)
        );
        assert_eq!(node_budget_us(&[r]), Some(2_060));
        assert_eq!(callbacks_of(&run, "/n"), 2);
        // #344: of the whole executor, not of this path's callbacks alone.
        assert_eq!(longest_wait_work(&run, "/n"), Some(90_000));
        assert_eq!(longest_wait_work(&run, "/other"), None);
    }

    /// #291: two paths that one subscription releases run in one callback, and
    /// count once. With a callback each they are summed, and a run that does
    /// not show which callback a path runs in is summed too.
    #[test]
    fn paths_of_one_callback_count_once() {
        let spec = |name: &str, input: &str, output: &str| PathSpec {
            key: format!("/n/{name}"),
            node: "/n".into(),
            name: name.into(),
            inputs: vec![input.into()],
            outputs: vec![output.into()],
        };
        let hear = |h: u32, s: u32, t: u32, id: u32, out: u32| {
            format!(
                r#"{{"r":"e","n":"/n","d":"take","h":{h},"s":{s},"ns":0,"t":{t},"c":1000,"tid":7}}
{{"r":"e","n":"/n","d":"pub","h":{out},"s":{s},"ns":0,"t":{p},"c":2001000,"tid":7}}
{{"r":"j","n":"/n","id":{id},"k":1,"t":{e},"e":3000000,"c":2500000,"tid":7,"w":60000}}
"#,
                p = t + 2_000_000,
                e = t + 3_000_000
            )
        };
        let names = "{\"r\":\"t\",\"h\":1,\"n\":\"/a\"}\n{\"r\":\"t\",\"h\":2,\"n\":\"/b\"}\n\
                     {\"r\":\"t\",\"h\":3,\"n\":\"/out\"}\n";
        let budget = |text: &str, specs: &[PathSpec]| {
            let results = measure(&parse_run(text), specs);
            let all: Vec<&PathResult> = results.iter().collect();
            let each = path_budgets_us(&all)
                .into_iter()
                .map(|(_, us)| us)
                .collect();
            (by_callback(&all).len(), node_budget_us(&all), each)
        };
        let one = names.to_string() + &hear(1, 5, 1_000_000, 4, 3);
        let both = [spec("p", "/a", "/out"), spec("q", "/a", "/out")];
        assert_eq!(budget(&one, &both), (1, Some(2_560), vec![]));

        let two = one.clone() + &hear(2, 6, 9_000_000, 5, 3);
        let apart = [spec("p", "/a", "/out"), spec("q", "/b", "/out")];
        assert_eq!(budget(&two, &apart), (2, Some(5_120), vec![2_560, 2_560]));

        // Two subscriptions of one topic: which path is whose is not shown.
        let twice = one.clone() + &hear(1, 7, 9_000_000, 5, 3);
        assert_eq!(budget(&twice, &both), (2, Some(5_120), vec![2_560, 2_560]));

        let old: String = one
            .lines()
            .filter(|l| !l.contains(r#""r":"j""#))
            .map(|l| format!("{l}\n"))
            .collect();
        assert_eq!(budget(&old, &both), (2, Some(4_000), vec![2_000, 2_000]));
    }
}
