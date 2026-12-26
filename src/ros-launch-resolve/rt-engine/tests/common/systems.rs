//! The shared generator of random systems for the attacks (#34), and the
//! features each system has, so a test can show that every feature the
//! analysis admits is drawn, alone and beside the others.
//!
//! The attack files each had a generator of their own. Each drew what its
//! author thought of, and a shape none of them drew went unchecked: #377
//! (equal priorities on several CPUs, one of them without a bound) passed
//! every attack because no attack checked a bound beside an unbounded
//! neighbour. This generator draws every dimension of a global fixed-priority
//! system on purpose, and [`Features`] says which ones a system has.

use ros_launch_rt_engine::{
    Arrival, Fact, Load, Ns,
    cluster::{Reservation, Task},
    simulate::Random,
};

/// What the generator does with a dimension of the engine's input: draws it
/// as a [`Feature`], or leaves it out for a named reason.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Covered {
    Drawn(Feature),
    /// Not a dimension the analysis reads for a bound: a label.
    Label,
    /// Left out on purpose, the reason in [`NOT_DRAWN`].
    NotDrawn(&'static str),
}

/// The engine's input dimensions the generator does not draw, and why.
pub const NOT_DRAWN: &[&str] =
    &["a missing fact: the analysis gives no bound, so there is nothing to attack"];

/// Each dimension of one engine thread, and how the generator covers it.
/// `Task`, `Arrival` and `Fact` are taken apart with no `..` and no wildcard:
/// a field or variant added to the engine fails to compile here until the
/// generator draws it or names why not.
pub fn engine_dimensions(t: &Task) -> Vec<(&'static str, Covered)> {
    let Task {
        name: _,
        priority: _,
        cost,
        arrival,
        section,
    } = t;
    let mut out = vec![
        ("Task::name", Covered::Label),
        ("Task::priority (ties)", Covered::Drawn(Feature::Tie)),
    ];
    let fact = |f: &Fact<Ns>| match f {
        Fact::Known(_) => Covered::Drawn(Feature::Overload),
        Fact::Missing(_) => Covered::NotDrawn(NOT_DRAWN[0]),
    };
    out.push(("Task::cost", fact(cost)));
    out.push((
        "Task::arrival",
        match arrival {
            Fact::Known(Arrival { period: _, jitter }) => {
                if *jitter > 0 {
                    Covered::Drawn(Feature::Jitter)
                } else {
                    Covered::Drawn(Feature::Backlog)
                }
            }
            Fact::Missing(_) => Covered::NotDrawn(NOT_DRAWN[0]),
        },
    ));
    out.push((
        "Task::section",
        match section {
            None => Covered::Label,
            Some(Fact::Known(_)) => Covered::Drawn(Feature::TimerSection),
            Some(Fact::Missing(_)) => Covered::NotDrawn(NOT_DRAWN[0]),
        },
    ));
    out
}

/// One feature of a drawn system. The coverage test asks for every one of
/// them, and for every pair, over the seeds an attack runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Feature {
    OneCpu,
    TwoCpus,
    ThreeCpus,
    FourCpus,
    /// Two threads or more at one priority.
    Tie,
    /// A release jitter above 0.
    Jitter,
    /// A timer thread that reads the clock, runs a section and then sleeps
    /// for the time left (#336). The section is the end of the run.
    TimerSection,
    /// A rare run that outlasts the period of a thread below it, so that
    /// thread falls behind (#359's `chain_that_falls_behind`, as threads).
    Backlog,
    /// More work than the CPUs supply: some thread gets no bound.
    Overload,
    /// Equals of which one cannot keep up: its run takes its whole period.
    TieStarved,
    /// Sections no thread preempts (#134).
    NonPreemptible,
    /// A thread preempted often while lower threads hold the other CPUs in
    /// sections (#134, Lemma 4.3).
    PreemptedBesideSections,
}

impl Feature {
    pub const ALL: [Feature; 12] = [
        Feature::OneCpu,
        Feature::TwoCpus,
        Feature::ThreeCpus,
        Feature::FourCpus,
        Feature::Tie,
        Feature::Jitter,
        Feature::TimerSection,
        Feature::Backlog,
        Feature::Overload,
        Feature::TieStarved,
        Feature::NonPreemptible,
        Feature::PreemptedBesideSections,
    ];
}

/// A system of threads under global fixed priority on `cpus` CPUs.
#[derive(Debug, Clone)]
pub struct GlobalSystem {
    pub cpus: u32,
    pub tasks: Vec<Task>,
    /// The longest section the kernel keeps a CPU in, preempted by no thread
    /// (`global_fp_with_sections`, #134); 0 for none.
    pub sections: Ns,
    pub features: Vec<Feature>,
}

fn known(t: &Task) -> (Ns, Arrival) {
    match (&t.cost, &t.arrival) {
        (Fact::Known(c), Fact::Known(a)) => (*c, *a),
        _ => unreachable!("the generator states every fact"),
    }
}

/// The section a timer thread runs from its reading of the clock to its wait,
/// 0 where it has none.
pub fn section(t: &Task) -> Ns {
    match &t.section {
        Some(Fact::Known(s)) => *s,
        _ => 0,
    }
}

/// A random system. Each dimension is drawn on purpose rather than left to
/// chance: the CPUs evenly from 1 to 4, a heavy system in a quarter, a tie
/// in half of the systems, a backlog shape in a quarter, timers in half.
pub fn global_system(r: &mut Random) -> GlobalSystem {
    let cpus = 1 + r.below(4) as u32;
    // A heavy system in a quarter: more threads, longer runs, so that some
    // get no bound on any number of CPUs.
    let heavy = r.below(4) == 0;
    let n = 2 + r.below(5) as usize + if heavy { 2 * cpus as usize } else { 0 };
    // `n` is the drawn count; a shape below may replace the threads.
    let mut tasks: Vec<Task> = (0..n)
        .map(|i| {
            let period = 10 + r.below(90);
            let most = if heavy { period * 4 / 5 } else { period / 2 };
            Task {
                name: format!("t{i}"),
                priority: r.below(6) as i32,
                cost: Fact::Known(1 + r.below(most)),
                arrival: Fact::Known(Arrival {
                    period,
                    jitter: if r.below(2) == 0 {
                        0
                    } else {
                        r.below(period / 3)
                    },
                }),
                section: None,
            }
        })
        .collect();
    if r.below(2) == 0 {
        // A tie: a second thread at the priority of the first.
        let p = tasks[0].priority;
        let j = 1 + r.below(n as u64 - 1) as usize;
        tasks[j].priority = p;
    }
    if r.below(4) == 0 {
        // A tie at the bottom where the equals cannot keep up, below work
        // that takes all but about one CPU (#377): a light thread beside a
        // heavy one and one that needs a whole CPU.
        let mut shape: Vec<Task> = Vec::new();
        let task = |name: String, priority, cost, period| Task {
            name,
            priority,
            cost: Fact::Known(cost),
            arrival: Fact::Known(Arrival { period, jitter: 0 }),
            section: None,
        };
        for i in 0..cpus.saturating_sub(1) {
            let period = 15 + r.below(20);
            let cost = period / 2 + r.below(period / 4);
            let mut t = task(format!("t{i}"), 1, cost, period);
            if r.below(2) == 0 {
                t.arrival = Fact::Known(Arrival {
                    period,
                    jitter: r.below(period / 3),
                });
            }
            shape.push(t);
        }
        let base = shape.len();
        let p = 20 + r.below(10);
        shape.push(task(format!("t{base}"), 0, 1 + r.below(2), p));
        let p = 5 + r.below(5);
        shape.push(task(format!("t{}", base + 1), 0, p / 2 + r.below(p / 2), p));
        let p = 6 + r.below(5);
        shape.push(task(format!("t{}", base + 2), 0, p, p));
        tasks = shape;
    }
    if r.below(4) == 0 {
        // A rare long run above a frequent short one: it outlasts that
        // thread's period, which falls behind and catches up.
        let (top, below) = (0, 1);
        let short = 10 + r.below(20);
        tasks[below].arrival = Fact::Known(Arrival {
            period: short,
            jitter: 0,
        });
        tasks[below].cost = Fact::Known(1 + r.below(short / 3));
        tasks[top].arrival = Fact::Known(Arrival {
            period: 200 + r.below(300),
            jitter: 0,
        });
        tasks[top].cost = Fact::Known(short + 1 + r.below(short));
        tasks[top].priority = tasks[below].priority + 1;
    }
    if r.below(2) == 0 {
        // Timers: some threads read the clock, run a section and sleep for
        // the time left. A timer's release is its own tick, so no jitter.
        for t in tasks.iter_mut() {
            if r.below(2) == 0 {
                let (c, a) = known(t);
                t.section = Some(Fact::Known(1 + r.below(c.min(5))));
                t.arrival = Fact::Known(Arrival {
                    period: a.period,
                    jitter: 0,
                });
            }
        }
    }
    // Sections in half of the systems.
    let mut sections = if r.below(2) == 0 { 1 + r.below(4) } else { 0 };
    if r.below(5) == 0 {
        // Preempted beside sections (#134, Thekkilakattil et al., Lemma
        // 4.3): a long thread `k` that a short, frequent one preempts again
        // and again, while long threads below it hold the other CPUs in
        // sections as long as the short one runs. Each preemption costs `k`
        // the sections once more.
        let b = 2 + r.below(3);
        sections = b;
        let task = |name: String, priority, cost, period| Task {
            name,
            priority,
            cost: Fact::Known(cost),
            arrival: Fact::Known(Arrival { period, jitter: 0 }),
            section: None,
        };
        let mut shape = vec![
            task("t0".into(), 9, 1 + r.below(b), 4 + r.below(3)),
            task("t1".into(), 5, 8 + r.below(8), 50 + r.below(30)),
        ];
        for i in 0..cpus.saturating_sub(1) {
            shape.push(task(
                format!("t{}", i + 2),
                1,
                40 + r.below(20),
                80 + r.below(40),
            ));
        }
        tasks = shape;
    }
    let mut features = features_of(cpus, &tasks);
    if sections > 0 {
        features.push(Feature::NonPreemptible);
        // A thread preempted more often than once per run by one above it,
        // with a thread below it for each other CPU.
        let often = tasks.iter().any(|k| {
            let (ck, _) = known(k);
            let above = tasks.iter().any(|h| {
                h.priority > k.priority && known(h).1.period < ck && known(h).0 <= sections
            });
            let below = tasks.iter().filter(|l| l.priority < k.priority).count();
            above && below + 1 >= cpus as usize && cpus > 1
        });
        if often {
            features.push(Feature::PreemptedBesideSections);
        }
    }
    GlobalSystem {
        cpus,
        tasks,
        sections,
        features,
    }
}

/// What a system has, read from the system itself, not from how it was drawn.
pub fn features_of(cpus: u32, tasks: &[Task]) -> Vec<Feature> {
    let mut f = vec![match cpus {
        1 => Feature::OneCpu,
        2 => Feature::TwoCpus,
        3 => Feature::ThreeCpus,
        _ => Feature::FourCpus,
    }];
    let tie = tasks
        .iter()
        .enumerate()
        .any(|(i, a)| tasks[i + 1..].iter().any(|b| b.priority == a.priority));
    if tie {
        f.push(Feature::Tie);
    }
    if tasks.iter().any(|t| known(t).1.jitter > 0) {
        f.push(Feature::Jitter);
    }
    if tasks.iter().any(|t| section(t) > 0) {
        f.push(Feature::TimerSection);
    }
    let backlog = tasks.iter().any(|a| {
        let (ca, _) = known(a);
        tasks
            .iter()
            .any(|b| b.priority < a.priority && ca > known(b).1.period)
    });
    if backlog {
        f.push(Feature::Backlog);
    }
    let starved = tasks.iter().any(|a| {
        let (c, p) = (known(a).0, known(a).1.period);
        c + 1 >= p && tasks.iter().filter(|b| b.priority == a.priority).count() > 1
    });
    if starved {
        f.push(Feature::TieStarved);
    }
    let load: f64 = tasks
        .iter()
        .map(|t| {
            let (c, a) = known(t);
            // The section is part of a run's cost (`Task::section`).
            c as f64 / a.period as f64
        })
        .sum();
    if load > f64::from(cpus) {
        f.push(Feature::Overload);
    }
    f
}

// ---- Reservations (#34 PR 2) ---------------------------------------------

/// One feature of a drawn reservation partition.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ResFeature {
    OneCpu,
    SeveralCpus,
    /// Deadline shorter than the period (constrained).
    Constrained,
    /// A thread released later than its arrival (`release_delay`).
    ReleaseDelay,
    /// Arrivals with jitter.
    Jitter,
    /// Runs that come closer together than the reservation period could
    /// allow without the jitter.
    Bunched,
    /// Interrupts on every CPU (#314).
    Interrupts,
    /// An interrupt with a second, longer window (`Load::also`, #161).
    InterruptWindows,
    /// A reserved thread that takes a plain lock a thread outside the
    /// reservations also takes (#320).
    Lock,
    /// More density than the partition serves: no bound.
    Overloaded,
}

impl ResFeature {
    pub const ALL: [ResFeature; 10] = [
        ResFeature::OneCpu,
        ResFeature::SeveralCpus,
        ResFeature::Constrained,
        ResFeature::ReleaseDelay,
        ResFeature::Jitter,
        ResFeature::Bunched,
        ResFeature::Interrupts,
        ResFeature::InterruptWindows,
        ResFeature::Lock,
        ResFeature::Overloaded,
    ];
}

/// A plain lock: the reserved threads in `takers` take it at the start of
/// each run, and a thread outside the reservations (below them, on a CPU
/// none of them uses) holds it for `hold` of its own CPU time, once every
/// `every`.
#[derive(Debug, Clone)]
pub struct PlainLock {
    pub takers: Vec<usize>,
    pub hold: Ns,
    pub every: Ns,
}

#[derive(Debug, Clone)]
pub struct ReservedSystem {
    pub cpus: u32,
    pub reservations: Vec<Reservation>,
    pub interrupts: Vec<Load>,
    pub lock: Option<PlainLock>,
    pub features: Vec<ResFeature>,
}

/// A random reservation partition, each dimension drawn on purpose.
pub fn reserved_system(r: &mut Random) -> ReservedSystem {
    let cpus = 1 + r.below(4) as u32;
    // Tight in a third: runs use their whole budget and the servers fill
    // most of what the partition serves, so a term left out shows.
    // Heavy in a sixth: more density than it serves.
    let mode = r.below(6);
    let (tight, heavy) = (mode < 2, mode == 2);
    let n = 1 + r.below(2 * cpus as u64 + 1) as usize + if heavy { 2 * cpus as usize } else { 0 };
    let reservations: Vec<Reservation> = (0..n)
        .map(|i| {
            let period = 20 + r.below(80);
            let deadline = if r.below(2) == 0 {
                period
            } else {
                period / 2 + r.below(period / 2 + 1)
            };
            let runtime = if heavy {
                deadline / 2 + r.below(deadline / 2)
            } else if tight {
                1 + r.below(deadline * 2 / 3)
            } else {
                1 + r.below(deadline / 2)
            };
            let cost = if tight { runtime } else { 1 + r.below(runtime) };
            let jitter = if r.below(2) == 0 { 0 } else { r.below(period) };
            Reservation {
                name: format!("r{i}"),
                runtime,
                deadline,
                period,
                cost: Fact::Known(cost),
                arrival: Fact::Known(Arrival {
                    period: period + r.below(3) * r.below(period),
                    jitter,
                }),
                release_delay: if r.below(3) == 0 { r.below(10) } else { 0 },
            }
        })
        .collect();
    let interrupts: Vec<Load> = (0..if r.below(2) == 0 { 1 + r.below(2) } else { 0 })
        .map(|i| {
            let period = if tight {
                8 + r.below(20)
            } else {
                15 + r.below(60)
            };
            let cost = 1 + r.below(if tight { 5 } else { 3 });
            let a = Arrival {
                period,
                jitter: r.below(period / 2),
            };
            let also = if r.below(2) == 0 {
                let window = period * (2 + r.below(3));
                let most = a.eta(window).unwrap() * cost;
                vec![(
                    most,
                    Arrival {
                        period: window,
                        jitter: window.saturating_sub(most),
                    },
                )]
            } else {
                vec![]
            };
            Load {
                name: format!("irq{i}"),
                above: None,
                work: Fact::Known((cost, a)),
                also,
            }
        })
        .collect();
    let lock = (r.below(4) == 0).then(|| PlainLock {
        takers: vec![r.below(n as u64) as usize],
        hold: 1 + r.below(15),
        every: 30 + r.below(100),
    });
    let features = res_features_of(cpus, &reservations, &interrupts, lock.as_ref());
    ReservedSystem {
        cpus,
        reservations,
        interrupts,
        lock,
        features,
    }
}

pub fn res_features_of(
    cpus: u32,
    reservations: &[Reservation],
    interrupts: &[Load],
    lock: Option<&PlainLock>,
) -> Vec<ResFeature> {
    let mut f = vec![if cpus == 1 {
        ResFeature::OneCpu
    } else {
        ResFeature::SeveralCpus
    }];
    let arrival = |r: &Reservation| match r.arrival {
        Fact::Known(a) => a,
        Fact::Missing(_) => unreachable!(),
    };
    if reservations.iter().any(|r| r.deadline < r.period) {
        f.push(ResFeature::Constrained);
    }
    if reservations.iter().any(|r| r.release_delay > 0) {
        f.push(ResFeature::ReleaseDelay);
    }
    if reservations.iter().any(|r| arrival(r).jitter > 0) {
        f.push(ResFeature::Jitter);
    }
    if reservations
        .iter()
        .any(|r| arrival(r).jitter + r.release_delay > arrival(r).period - r.period)
    {
        f.push(ResFeature::Bunched);
    }
    if !interrupts.is_empty() {
        f.push(ResFeature::Interrupts);
    }
    if interrupts.iter().any(|l| !l.also.is_empty()) {
        f.push(ResFeature::InterruptWindows);
    }
    if lock.is_some() {
        f.push(ResFeature::Lock);
    }
    let m = f64::from(cpus);
    let density = |r: &Reservation| r.runtime as f64 / r.deadline.min(r.period) as f64;
    let total: f64 = reservations.iter().map(density).sum();
    let largest = reservations.iter().map(density).fold(0.0, f64::max);
    if total > m - (m - 1.0) * largest {
        f.push(ResFeature::Overloaded);
    }
    f
}

/// How the reservation generator covers a dimension of the engine's input.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResCovered {
    Drawn(ResFeature),
    Label,
    NotDrawn(&'static str),
}

/// Each dimension of one engine reservation and interrupt load, taken apart
/// with no `..` and no wildcard, as [`engine_dimensions`] does for `Task`.
pub fn reservation_dimensions(
    r: &Reservation,
    l: Option<&Load>,
) -> Vec<(&'static str, ResCovered)> {
    use ResCovered::{Drawn, Label, NotDrawn};
    let Reservation {
        name: _,
        runtime: _,
        deadline,
        period,
        cost,
        arrival,
        release_delay,
    } = r;
    let mut out = vec![
        ("Reservation::name", Label),
        (
            "Reservation::runtime and period (density)",
            Drawn(ResFeature::Overloaded),
        ),
        (
            "Reservation::deadline",
            if deadline < period {
                Drawn(ResFeature::Constrained)
            } else {
                Label
            },
        ),
        (
            "Reservation::cost",
            match cost {
                Fact::Known(_) => Label,
                Fact::Missing(_) => NotDrawn(NOT_DRAWN[0]),
            },
        ),
        (
            "Reservation::arrival",
            match arrival {
                Fact::Known(Arrival { period: _, jitter }) if *jitter > 0 => {
                    Drawn(ResFeature::Jitter)
                }
                Fact::Known(Arrival {
                    period: _,
                    jitter: _,
                }) => Label,
                Fact::Missing(_) => NotDrawn(NOT_DRAWN[0]),
            },
        ),
        (
            "Reservation::release_delay",
            if *release_delay > 0 {
                Drawn(ResFeature::ReleaseDelay)
            } else {
                Label
            },
        ),
    ];
    if let Some(Load {
        name: _,
        above,
        work,
        also,
    }) = l
    {
        out.push((
            "Load::above",
            match above {
                None => Label,
                Some(_) => NotDrawn("an interrupt runs above every reservation"),
            },
        ));
        out.push((
            "Load::work",
            match work {
                Fact::Known(_) => Drawn(ResFeature::Interrupts),
                Fact::Missing(_) => NotDrawn(NOT_DRAWN[0]),
            },
        ));
        out.push((
            "Load::also",
            if also.is_empty() {
                Label
            } else {
                Drawn(ResFeature::InterruptWindows)
            },
        ));
    }
    out
}
