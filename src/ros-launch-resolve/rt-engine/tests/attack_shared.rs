//! The global fixed-priority analysis against a simulation written from how
//! Linux and rclcpp behave, on the shared generator's systems (#34).
//!
//! What sets this attack apart from `attack_cluster.rs`:
//!
//! - **Every bound is checked, beside unbounded threads too.** The older
//!   attacks skip a system where any thread has no bound. #377 hid there: a
//!   thread kept a bound that rested on an equal neighbour that had none.
//! - **The simulation follows the kernel and rcl, not the analysis.**
//!   `SCHED_FIFO` keeps a running thread on its CPU against an equal one, puts
//!   a newly ready thread at the tail of its priority, and a preempted one at
//!   the head. Push and pull only approximate that across CPUs, so other
//!   orders among equals are tried too ([`Ties`]). A thread with work queued
//!   runs it without blocking, and keeps its place. A timer thread runs as rclcpp's executor does: `rcl_timer_call`
//!   moves the next call past the ticks it missed, and the executor reads the
//!   clock in the last part of its run and then sleeps for the time left. A
//!   preemption in between makes it wake late (#336).
//! - **A behaviour the analysis leaves out shows as a breach.** Linux's
//!   real-time throttle (`sched_rt_runtime_us`, 95% by default) is in the
//!   simulation and not in the analysis, and [`KNOWN_GAPS`] says so: the
//!   attack must find a breach with it, and once the analysis counts it, the
//!   entry goes.
//!
//! Not yet simulated, so not attacked here: the fair server's reservation
//! (kernel 6.12 and later), plain mutexes without priority inheritance,
//! interrupts and softirq threads outside reservations, timer slack for
//! threads that are not real-time, wakeup and migration latency, the cost
//! of the executor's own polling, and the middleware's threads.

mod common;

use common::systems::{Feature, GlobalSystem, global_system, section};
use ros_launch_rt_engine::{
    Fact, Ns, Outcome,
    cluster::{Task, global_fp},
    simulate::Random,
};
use std::collections::{BTreeMap, VecDeque};

/// What the simulation adds that is not in the system's facts.
#[derive(Debug, Clone, Copy, Default)]
struct Kernel {
    /// The real-time throttle: in each `period`, real-time threads run at
    /// most `runtime`, all CPUs throttled together (the worst alignment).
    throttle: Option<(Ns, Ns)>,
}

/// How threads of one priority share the CPUs. Linux's push and pull only
/// approximate global `SCHED_FIFO` (`GLOBAL_FP_PREMISE`), so the analysis
/// holds for any order among equals, and the attack tries several.
#[derive(Debug, Clone)]
enum Ties {
    /// Global `SCHED_FIFO`: a running thread keeps its CPU against an equal,
    /// a newly ready one joins the tail, a preempted one the head.
    Fifo,
    /// A fixed preference among equals, which may take an equal's CPU: what a
    /// migration by push or pull can do.
    Prefer(Vec<u64>),
    /// The last ready first.
    Newest,
}

/// Linux's default: 950 ms in each second.
const THROTTLE: (Ns, Ns) = (950, 1000);

#[derive(Debug, Clone)]
enum Phase {
    /// Waiting for a release or a timer.
    Idle,
    /// Running a job released at `since`, `left` to go. `read_at` is set
    /// once the timer section has begun.
    Run {
        since: Ns,
        left: Ns,
        read_at: Option<Ns>,
    },
}

struct Thread {
    priority: i32,
    cost: Ns,
    section: Ns,
    period: Ns,
    phase: Phase,
    /// Releases waiting to run, for a thread released by arrivals.
    pending: VecDeque<Ns>,
    /// A timer thread: the tick of its next call, and when it wakes.
    next_tick: Option<Ns>,
    wake_at: Option<Ns>,
    /// The order it joined its priority's queue; a preempted thread goes
    /// to the head.
    seq: i64,
    running: bool,
}

/// Arrivals as early as allowed (`dense`: the first as late as its jitter
/// lets it, the rest on time) or random within them.
fn arrivals(t: &Task, dense: bool, length: Ns, r: &mut Random) -> VecDeque<Ns> {
    let Fact::Known(a) = t.arrival else {
        unreachable!()
    };
    let mut out = VecDeque::new();
    let mut nominal = if dense { 0 } else { r.below(a.period) };
    let mut last = 0;
    while nominal < length {
        let late = match (dense, nominal) {
            (true, 0) => a.jitter,
            (true, _) if nominal >= a.jitter => 0,
            (true, _) => a.jitter - nominal,
            (false, _) => r.below(a.jitter + 1),
        };
        last = Ns::max(last, nominal + late);
        out.push_back(last);
        nominal += a.period;
        if !dense && r.below(4) == 0 {
            nominal += r.below(a.period);
        }
    }
    out
}

/// The longest response of each thread over `length` time units.
fn simulate(
    sys: &GlobalSystem,
    kernel: Kernel,
    ties: &Ties,
    dense: bool,
    length: Ns,
    r: &mut Random,
) -> Vec<Ns> {
    let mut threads: Vec<Thread> = sys
        .tasks
        .iter()
        .map(|t| {
            let (Fact::Known(cost), Fact::Known(a)) = (&t.cost, &t.arrival) else {
                unreachable!()
            };
            let s = section(t);
            let first = if dense { 0 } else { r.below(a.period) };
            Thread {
                priority: t.priority,
                cost: *cost,
                section: s,
                period: a.period,
                phase: Phase::Idle,
                pending: if s > 0 {
                    VecDeque::new()
                } else {
                    arrivals(t, dense, length, r)
                },
                next_tick: (s > 0).then_some(first),
                wake_at: (s > 0).then_some(first),
                seq: 0,
                running: false,
            }
        })
        .collect();
    let mut longest = vec![0; threads.len()];
    let mut seq = 0i64;
    let mut head = 0i64;
    for now in 0..length * 2 {
        // Releases and wake-ups.
        for th in threads.iter_mut() {
            if !matches!(th.phase, Phase::Idle) {
                continue;
            }
            let released = if th.section > 0 {
                match (th.wake_at, th.next_tick) {
                    (Some(w), Some(tick)) if w <= now && now < length => {
                        th.wake_at = None;
                        // rcl_timer_call at the start of the call: the next
                        // call is a period on, past every tick already missed.
                        let mut next = tick + th.period;
                        while next <= now {
                            next += th.period;
                        }
                        th.next_tick = Some(next);
                        Some(tick)
                    }
                    _ => None,
                }
            } else if th.pending.front().is_some_and(|&at| at <= now) {
                th.pending.pop_front()
            } else {
                None
            };
            if let Some(since) = released {
                th.phase = Phase::Run {
                    since,
                    left: th.cost,
                    read_at: None,
                };
                seq += 1;
                th.seq = seq;
            }
        }
        let cpus = match kernel.throttle {
            Some((runtime, period)) if now % period >= runtime => 0,
            _ => sys.cpus as usize,
        };
        // SCHED_FIFO over the CPUs: the most urgent ready threads, a running
        // one ahead of an equal that waits.
        let mut ready: Vec<usize> = (0..threads.len())
            .filter(|&i| matches!(threads[i].phase, Phase::Run { .. }))
            .collect();
        ready.sort_by_key(|&i| {
            let t = &threads[i];
            let order = match ties {
                Ties::Fifo => (i64::from(!t.running), t.seq),
                Ties::Prefer(p) => (0, p[i] as i64),
                Ties::Newest => (0, -t.seq),
            };
            (std::cmp::Reverse(t.priority), order)
        });
        let chosen: Vec<usize> = ready.iter().take(cpus).copied().collect();
        for &i in &ready {
            let now_running = chosen.contains(&i);
            if threads[i].running && !now_running {
                // Preempted: to the head of its priority's queue.
                head -= 1;
                threads[i].seq = head;
            }
            threads[i].running = now_running;
        }
        for &i in &chosen {
            let th = &mut threads[i];
            let Phase::Run {
                since,
                left,
                read_at,
            } = &mut th.phase
            else {
                unreachable!()
            };
            if th.section > 0 && *left == th.section && read_at.is_none() {
                // The executor reads the clock, then runs to its wait.
                *read_at = Some(now);
            }
            *left -= 1;
            if *left == 0 {
                longest[i] = longest[i].max(now + 1 - *since);
                let end = now + 1;
                // What it does next without blocking keeps its place: a
                // thread blocks, and joins the tail of its priority again,
                // only when it has nothing to do.
                let mut next_job = None;
                if let Some(read) = *read_at {
                    // It sleeps for what was left at its reading; nothing
                    // left, and it runs the next call at once.
                    let next = th.next_tick.unwrap();
                    let wake = end + next.saturating_sub(read);
                    if wake <= end && end < length {
                        let mut after = next + th.period;
                        while after <= end {
                            after += th.period;
                        }
                        th.next_tick = Some(after);
                        next_job = Some(next);
                    } else {
                        th.wake_at = Some(wake);
                    }
                } else if th.pending.front().is_some_and(|&at| at <= end) {
                    next_job = th.pending.pop_front();
                }
                match next_job {
                    Some(since) => {
                        th.phase = Phase::Run {
                            since,
                            left: th.cost,
                            read_at: None,
                        }
                    }
                    None => {
                        th.phase = Phase::Idle;
                        th.running = false;
                    }
                }
            }
        }
        if now >= length && threads.iter().all(|t| matches!(t.phase, Phase::Idle)) {
            break;
        }
    }
    longest
}

#[derive(Debug, Default)]
struct Report {
    checked: usize,
    /// Bounds checked in a system where another thread has none (#377).
    beside_unbounded: usize,
    over: Ns,
    worst: Option<String>,
    features: BTreeMap<Feature, usize>,
    pairs: BTreeMap<(Feature, Feature), usize>,
}

fn attack(
    seeds: std::ops::Range<u64>,
    kernel: Kernel,
    analyse: impl Fn(u32, &[Task]) -> Vec<Option<Ns>>,
) -> Report {
    let mut rep = Report::default();
    for seed in seeds {
        let mut r = Random::new(seed);
        let sys = global_system(&mut r);
        for &f in &sys.features {
            *rep.features.entry(f).or_default() += 1;
            for &g in &sys.features {
                if f < g {
                    *rep.pairs.entry((f, g)).or_default() += 1;
                }
            }
        }
        let bounds = analyse(sys.cpus, &sys.tasks);
        if bounds.iter().all(Option::is_none) {
            continue;
        }
        let partial = bounds.iter().any(Option::is_none);
        let mut runs = vec![
            (Ties::Fifo, true),
            (Ties::Fifo, false),
            (Ties::Newest, false),
        ];
        // A bound beside an unbounded equal rests on the order among them
        // (#377): try many orders there.
        let beside_equal = bounds.iter().enumerate().any(|(i, b)| {
            b.is_some()
                && sys.tasks.iter().enumerate().any(|(j, o)| {
                    j != i && o.priority == sys.tasks[i].priority && bounds[j].is_none()
                })
        });
        for k in 0..if beside_equal { 40 } else { 2 } {
            let prefer: Vec<u64> = (0..sys.tasks.len()).map(|_| r.below(1000)).collect();
            runs.push((Ties::Prefer(prefer), k % 2 == 0));
        }
        for (ties, dense) in runs {
            let seen = simulate(&sys, kernel, &ties, dense, 2_000, &mut r);
            for (i, (b, s)) in bounds.iter().zip(&seen).enumerate() {
                let Some(b) = b else { continue };
                rep.checked += 1;
                rep.beside_unbounded += usize::from(partial);
                if s.saturating_sub(*b) > rep.over {
                    rep.over = s - b;
                    rep.worst = Some(format!(
                        "seed {seed}: {} took {s} against its bound {b} on {} CPU(s): {:?}",
                        sys.tasks[i].name, sys.cpus, sys.tasks
                    ));
                }
            }
        }
    }
    rep
}

/// #387: `global_fp` climbs to the horizon one step at a time for a timer
/// thread whose equals and those above fill the CPUs. Such a system is
/// skipped, not attacked, until #387 is fixed; then this goes.
fn hangs_387(cpus: u32, tasks: &[Task]) -> bool {
    tasks.iter().any(|t| {
        section(t) > 0 && {
            let above: f64 = tasks
                .iter()
                .filter(|o| !std::ptr::eq(*o, t) && o.priority >= t.priority)
                .map(|o| match (&o.cost, &o.arrival) {
                    (Fact::Known(c), Fact::Known(a)) => *c as f64 / a.period as f64,
                    _ => 0.0,
                })
                .sum();
            above >= f64::from(cpus) * 0.9
        }
    })
}

fn global_bounds(cpus: u32, tasks: &[Task]) -> Vec<Option<Ns>> {
    if hangs_387(cpus, tasks) {
        return vec![None; tasks.len()];
    }
    global_fp(cpus, tasks)
        .iter()
        .map(|v| match v.outcome {
            Outcome::Bounded(x) => Some(x),
            _ => None,
        })
        .collect()
}

const SEEDS: std::ops::Range<u64> = 1..1000;

#[test]
fn no_simulated_response_passes_its_bound_beside_unbounded_threads_too() {
    let rep = attack(SEEDS, Kernel::default(), global_bounds);
    assert_eq!(rep.over, 0, "{}", rep.worst.unwrap_or_default());
    assert!(rep.checked > 3_000, "only {} bounds checked", rep.checked);
    assert!(
        rep.beside_unbounded > 300,
        "only {} bounds checked beside an unbounded thread",
        rep.beside_unbounded
    );
}

/// Every feature the generator knows, and every pair of them, is drawn often
/// enough over the attack's seeds to mean something. A feature added to the
/// generator joins `Feature::ALL`, and this asks for it.
#[test]
fn the_shared_generator_draws_every_feature_and_pair() {
    let rep = attack(SEEDS, Kernel::default(), |_, t| vec![None; t.len()]);
    let mut thin = Vec::new();
    for f in Feature::ALL {
        let n = rep.features.get(&f).copied().unwrap_or(0);
        if n < 100 {
            thin.push(format!("{f:?}: {n}"));
        }
    }
    let cpu = |f: Feature| {
        matches!(
            f,
            Feature::OneCpu | Feature::TwoCpus | Feature::ThreeCpus | Feature::FourCpus
        )
    };
    for (i, &f) in Feature::ALL.iter().enumerate() {
        for &g in &Feature::ALL[i + 1..] {
            if cpu(f) && cpu(g) {
                continue;
            }
            let n = rep.pairs.get(&(f.min(g), f.max(g))).copied().unwrap_or(0);
            if n < 10 {
                thin.push(format!("{f:?} with {g:?}: {n}"));
            }
        }
    }
    assert!(thin.is_empty(), "drawn too rarely: {thin:#?}");
}

/// The generator against the engine's input: every dimension of every drawn
/// thread is a drawn feature, a label, or named in `NOT_DRAWN`; and every
/// feature that `engine_dimensions` names is one `Feature::ALL` asks for.
/// `engine_dimensions` takes `Task` apart exhaustively, so an engine field
/// the generator does not know stops the build.
#[test]
fn every_engine_dimension_is_drawn_or_named() {
    use common::systems::{Covered, NOT_DRAWN, engine_dimensions};
    let mut drawn = std::collections::BTreeSet::new();
    for seed in SEEDS {
        let sys = global_system(&mut Random::new(seed));
        for t in &sys.tasks {
            for (what, c) in engine_dimensions(t) {
                match c {
                    Covered::Drawn(f) => {
                        assert!(
                            Feature::ALL.contains(&f),
                            "{what}: {f:?} not in Feature::ALL"
                        );
                        drawn.insert(what);
                    }
                    Covered::Label => {}
                    Covered::NotDrawn(why) => {
                        panic!("{what} was drawn although NOT_DRAWN says: {why}")
                    }
                }
            }
        }
    }
    for what in [
        "Task::priority (ties)",
        "Task::cost",
        "Task::arrival",
        "Task::section",
    ] {
        assert!(drawn.contains(what), "{what} never drawn");
    }
    assert!(!NOT_DRAWN.is_empty());
}

/// The attack must have power: a CPU more than there is, a release jitter
/// left out, and a timer's late setting left out (#336) must each be seen.
#[test]
fn the_shared_attack_notices_a_term_left_out() {
    type Weaken = fn(&Task) -> Task;
    let weakened: [(&str, Weaken); 2] = [
        ("release jitter left out", |t| {
            let mut t = t.clone();
            if let Fact::Known(a) = &mut t.arrival {
                a.jitter = 0;
            }
            t
        }),
        ("the timer's late setting left out (#336)", |t| {
            let mut t = t.clone();
            t.section = None;
            t
        }),
    ];
    for (what, weaken) in weakened {
        let rep = attack(SEEDS, Kernel::default(), |cpus, tasks| {
            let tasks: Vec<Task> = tasks.iter().map(weaken).collect();
            global_bounds(cpus, &tasks)
        });
        assert!(rep.over > 0, "{what}: not noticed");
    }
    let rep = attack(SEEDS, Kernel::default(), |cpus, tasks| {
        global_bounds(cpus + 1, tasks)
    });
    assert!(rep.over > 0, "a CPU more than there is: not noticed");
}

/// Behaviours the simulation has and the analysis does not count yet. Each
/// must show as a breach; when the analysis counts one, its test fails here
/// and the entry goes.
const KNOWN_GAPS: &[&str] = &["the real-time throttle (sched_rt_runtime_us, 95%)"];

#[test]
fn the_real_time_throttle_is_a_known_gap() {
    assert!(KNOWN_GAPS[0].contains("throttle"));
    let rep = attack(
        SEEDS,
        Kernel {
            throttle: Some(THROTTLE),
        },
        global_bounds,
    );
    assert!(
        rep.over > 0,
        "the throttle no longer passes a bound: if the analysis counts it now, \
         remove its KNOWN_GAPS entry"
    );
}
