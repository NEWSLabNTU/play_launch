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

use ros_launch_rt_engine::{Arrival, Fact, Ns, cluster::Task, simulate::Random};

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
}

impl Feature {
    pub const ALL: [Feature; 10] = [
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
    ];
}

/// A system of threads under global fixed priority on `cpus` CPUs.
#[derive(Debug, Clone)]
pub struct GlobalSystem {
    pub cpus: u32,
    pub tasks: Vec<Task>,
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
    let features = features_of(cpus, &tasks);
    GlobalSystem {
        cpus,
        tasks,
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
