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
    cluster::{Task, global_fp_with_sections},
    simulate::Random,
};
use std::collections::{BTreeMap, VecDeque};

/// What the simulation adds that is not in the system's facts.
#[derive(Debug, Clone, Copy, Default)]
struct Kernel {
    /// The real-time throttle: in each `period`, real-time threads run at
    /// most `runtime`, all CPUs throttled together (the worst alignment).
    throttle: Option<(Ns, Ns)>,
    /// Sections only where a thread below this priority runs, and none
    /// from idle: the worst place for them, for the targeted shapes (#134).
    sections_below: Option<i32>,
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
    let mut held_until: Vec<Ns> = vec![0; sys.cpus as usize];
    let mut on_cpu: Vec<Option<usize>> = vec![None; sys.cpus as usize];
    // Often every CPU enters a section as soon as it can: the most blocking.
    let section_rate = [1, 1, 2, 5, 20][r.below(5) as usize];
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
        // A section is part of the run of the thread that entered it: it ends
        // when that run has no work left. One entered from idle stands.
        for c in 0..sys.cpus as usize {
            if held_until[c] > now && on_cpu[c].is_some_and(|i| !ready.contains(&i)) {
                held_until[c] = now;
            }
        }
        let held: Vec<usize> = (0..sys.cpus as usize)
            .filter(|&c| held_until[c] > now)
            .collect();
        // A held CPU's thread goes on if it has work; the rest of the most
        // urgent ready threads take the CPUs that are not held.
        let pinned: Vec<usize> = held
            .iter()
            .filter_map(|&c| on_cpu[c])
            .filter(|i| ready.contains(i))
            .collect();
        let free = cpus.saturating_sub(held.len());
        let chosen: Vec<usize> = if cpus == 0 {
            Vec::new()
        } else {
            pinned
                .iter()
                .copied()
                .chain(
                    ready
                        .iter()
                        .copied()
                        .filter(|i| !pinned.contains(i))
                        .take(free),
                )
                .collect()
        };
        let mut next_on: Vec<Option<usize>> = (0..sys.cpus as usize)
            .map(|c| {
                if held.contains(&c) {
                    on_cpu[c].filter(|i| chosen.contains(i))
                } else {
                    None
                }
            })
            .collect();
        for &i in &chosen {
            if next_on.contains(&Some(i)) {
                continue;
            }
            let keep = (0..next_on.len())
                .find(|&c| on_cpu[c] == Some(i) && next_on[c].is_none() && !held.contains(&c));
            let c = keep
                .or_else(|| {
                    (0..next_on.len()).find(|&c| next_on[c].is_none() && !held.contains(&c))
                })
                .expect("a free CPU for each chosen thread");
            next_on[c] = Some(i);
        }
        on_cpu = next_on;
        // Sections no thread preempts (#134): now and then a CPU enters one
        // for up to `sections`, from what it runs now, which keeps it; or from
        // idle. One starts only where the CPU runs what the scheduler chose,
        // so none starts while a more urgent thread waits for that CPU
        // (eager preemption; Thekkilakattil et al., Lemma 4.1).
        if sys.sections > 0 {
            for (c, until) in held_until.iter_mut().enumerate() {
                let here = match kernel.sections_below {
                    None => true,
                    Some(p) => on_cpu[c].is_some_and(|i| threads[i].priority < p),
                };
                if here && *until <= now && r.below(section_rate) == 0 {
                    *until = now
                        + if dense {
                            sys.sections
                        } else {
                            1 + r.below(sys.sections)
                        };
                }
            }
        }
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
    analyse: impl Fn(u32, &[Task], Ns) -> Vec<Option<Ns>>,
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
        let bounds = analyse(sys.cpus, &sys.tasks, sys.sections);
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
        // A thread preempted beside sections meets them again only where a
        // preemption lines up with sections on the other CPUs (#134): try
        // many runs there.
        if sys.features.contains(&Feature::PreemptedBesideSections) {
            for k in 0..16 {
                runs.push((Ties::Fifo, k % 2 == 0));
            }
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

fn global_bounds(cpus: u32, tasks: &[Task], sections: Ns) -> Vec<Option<Ns>> {
    global_fp_with_sections(cpus, tasks, sections)
        .iter()
        .map(|v| match v.outcome {
            Outcome::Bounded(x) => Some(x),
            _ => None,
        })
        .collect()
}

const SEEDS: std::ops::Range<u64> = 1..2000;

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
    let rep = attack(SEEDS, Kernel::default(), |_, t, _| vec![None; t.len()]);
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
            // Pairs that cannot meet, each with its reason.
            const APART: &[(Feature, Feature, &str)] = &[
                (
                    Feature::OneCpu,
                    Feature::PreemptedBesideSections,
                    "the shape needs other CPUs to hold in sections",
                ),
                (
                    Feature::TieStarved,
                    Feature::PreemptedBesideSections,
                    "both shapes are whole systems of their own",
                ),
            ];
            if APART
                .iter()
                .any(|(a, b, _)| (*a, *b) == (f.min(g), f.max(g)))
            {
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
        let rep = attack(SEEDS, Kernel::default(), |cpus, tasks, sections| {
            let tasks: Vec<Task> = tasks.iter().map(weaken).collect();
            global_bounds(cpus, &tasks, sections)
        });
        assert!(rep.over > 0, "{what}: not noticed");
    }
    let rep = attack(SEEDS, Kernel::default(), |cpus, tasks, sections| {
        global_bounds(cpus + 1, tasks, sections)
    });
    assert!(rep.over > 0, "a CPU more than there is: not noticed");
    let rep = attack(SEEDS, Kernel::default(), |cpus, tasks, _| {
        global_bounds(cpus, tasks, 0)
    });
    assert!(rep.over > 0, "the sections left out (#134): not noticed");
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
            ..Kernel::default()
        },
        global_bounds,
    );
    assert!(
        rep.over > 0,
        "the throttle no longer passes a bound: if the analysis counts it now, \
         remove its KNOWN_GAPS entry"
    );
}

/// #134, Lemma 4.3 of Thekkilakattil et al.: a thread preempted while the
/// other CPUs run lower work in sections waits for those sections again,
/// once per preemption. Two CPUs: `k` runs long, `hi` (2 every 5) preempts it,
/// and `lo` on the other CPU is in a section whenever it can be. Each time
/// `hi` comes, the section on `lo`'s CPU keeps `hi` off it, `hi` takes `k`'s,
/// and `k` waits for the section. Counted once only (`m * B`, no
/// per-preemption term), the bound is passed; counted per preemption, it is
/// not.
#[test]
fn a_preempted_thread_waits_for_the_sections_again() {
    let task = |name: &str, priority, cost, period| Task {
        name: name.into(),
        priority,
        cost: Fact::Known(cost),
        arrival: Fact::Known(ros_launch_rt_engine::Arrival { period, jitter: 0 }),
        section: None,
    };
    let tasks = vec![
        task("hi", 9, 2, 5),
        task("k", 5, 12, 60),
        task("lo", 1, 50, 60),
    ];
    let sys = GlobalSystem {
        cpus: 2,
        tasks: tasks.clone(),
        sections: 3,
        features: vec![],
    };
    let mut seen = 0;
    for s in 0..400 {
        let mut r = Random::new(s);
        let ties = Ties::Fifo;
        seen = seen.max(simulate(&sys, Kernel::default(), &ties, s % 2 == 0, 600, &mut r)[1]);
    }
    let bound = global_bounds(2, &tasks, 3)[1].expect("k has a bound");
    assert!(seen <= bound, "k took {seen} against its bound {bound}");
    // With the sections counted once, as `k` becomes ready and not again
    // after a preemption, `R = 12 + floor((2 * 3 + W_hi(R)) / 2)` settles at
    // 18 (`W_hi(18)` capped at `18 - 12 + 1 = 7`, but 4 jobs of 2 give 8: 7).
    // The simulation passes it, so the per-preemption term is needed.
    assert!(
        seen > 18,
        "k took {seen}, within 18: the case shows nothing"
    );
}

/// Each part of the sections' term is needed (#134, negative controls): with
/// it cut, a simulation passes the bound. The random attack, or one of two
/// targeted shapes, must notice each cut.
///
/// - 2 CPUs: `hi` (2 every 5), `k` (12 every 60), `lo` holding the other
///   CPU in sections of 3 (the test above).
/// - 3 CPUs: `hi` (2 every 6), `k` (100 every 500), and two `lo` threads in
///   sections of 3 whenever they run, which places them where they block
///   the most. `k` takes 146: the bound is 186, 137 with half the
///   preemptions, and 140 with `(m - 2) * B` a preemption.
#[test]
fn each_part_of_the_sections_term_is_needed() {
    use ros_launch_rt_engine::cluster::{Weaken, global_fp_weakened};
    let task = |name: &str, priority, cost, period| Task {
        name: name.into(),
        priority,
        cost: Fact::Known(cost),
        arrival: Fact::Known(ros_launch_rt_engine::Arrival { period, jitter: 0 }),
        section: None,
    };
    let shapes: [(u32, Vec<Task>, Kernel, Ns); 2] = [
        (
            2,
            vec![
                task("hi", 9, 2, 5),
                task("k", 5, 12, 60),
                task("lo", 1, 50, 60),
            ],
            Kernel::default(),
            600,
        ),
        (
            3,
            vec![
                task("hi", 9, 2, 6),
                task("k", 5, 100, 500),
                task("lo0", 1, 400, 1000),
                task("lo1", 1, 400, 1000),
            ],
            Kernel {
                sections_below: Some(5),
                ..Kernel::default()
            },
            2000,
        ),
    ];
    let seen: Vec<Ns> = shapes
        .iter()
        .map(|(cpus, tasks, kernel, length)| {
            let sys = GlobalSystem {
                cpus: *cpus,
                tasks: tasks.clone(),
                sections: 3,
                features: vec![],
            };
            (0..60)
                .map(|s| {
                    let mut r = Random::new(s);
                    simulate(&sys, *kernel, &Ties::Fifo, s % 2 == 0, *length, &mut r)[1]
                })
                .max()
                .unwrap()
        })
        .collect();
    let bound = |(cpus, tasks, _, _): &(u32, Vec<Task>, Kernel, Ns), w| match global_fp_weakened(
        *cpus, tasks, 3, w,
    )[1]
    .outcome
    {
        Outcome::Bounded(x) => x,
        ref o => panic!("k: {o:?}"),
    };
    for (shape, seen) in shapes.iter().zip(&seen) {
        let b = bound(shape, Weaken::Nothing);
        assert!(*seen <= b, "k took {seen} against its bound {b}");
    }
    for w in [
        Weaken::NoReadySections,
        Weaken::HalfPreemptions,
        Weaken::OneSectionFewerPerPreemption,
    ] {
        let targeted = shapes
            .iter()
            .zip(&seen)
            .any(|(shape, seen)| *seen > bound(shape, w));
        let random = targeted
            || attack(SEEDS, Kernel::default(), |cpus, tasks, sections| {
                global_fp_weakened(cpus, tasks, sections, w)
                    .iter()
                    .map(|v| match v.outcome {
                        Outcome::Bounded(x) => Some(x),
                        _ => None,
                    })
                    .collect()
            })
            .over
                > 0;
        assert!(random, "{w:?}: not noticed");
    }
}
