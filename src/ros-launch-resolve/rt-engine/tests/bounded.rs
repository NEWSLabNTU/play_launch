//! Bounded checks of the arithmetic (#0127): its invariants on every system of
//! a small domain, rather than on a few chosen ones, and a second, independent
//! computation of the same window to compare with.
//!
//! - **More work never shortens a bound** (monotonicity): raising one cost, or
//!   one release jitter, never lowers a response time.
//! - **A weaker fact never gives a stronger verdict** (P18): a fact turned into
//!   a missing one never leaves a bound.
//! - **It ends, and does not overflow**: every system of the domain gets a
//!   verdict, and costs near the horizon give no bound rather than a wrong one.
//! - **Differential**: one callback per thread on one CPU is plain
//!   fixed-priority scheduling, whose level-i busy period is computed here
//!   from its textbook definition. The bound must be that length.

use ros_launch_rt_engine::{
    Arrival, Blocking, Callback, Core, Dispatch, Fact, HORIZON, Ns, Outcome, Release, Thread,
    analyse,
};

/// The domain counts in milliseconds, as a realizer does in nanoseconds.
const MS: Ns = 1_000_000;

fn thread(name: &str, priority: i32, cost: Ns, period: Ns, jitter: Ns) -> Thread {
    let (cost, period, jitter) = (cost * MS, period * MS, jitter * MS);
    Thread {
        name: name.into(),
        priority,
        dispatch: Dispatch::AnyOrder,
        callbacks: vec![Callback {
            name: format!("{name}/c"),
            cost: Fact::Known(cost),
            best: None,
            releases: vec![Release::Every(Fact::Known(Arrival { period, jitter }))],
            rank: 0,
        }],
        missing: vec![],
    }
}

/// Every system of two single-callback threads over a small domain, with or
/// without a blocking section, alone or with a third thread below (or beside)
/// them.
fn domain() -> Vec<Core> {
    let mut one = Vec::new();
    for cost in [1, 2, 3] {
        for period in [4, 6, 9] {
            for jitter in [0, 2] {
                one.push((cost, period, jitter));
            }
        }
    }
    let mut out = Vec::new();
    for &(c0, p0, j0) in &one {
        for &(c1, p1, j1) in &one {
            for section in [None, Some(1)] {
                for third in [None, Some((0, 1, 4)), Some((1, 2, 9))] {
                    let mut threads =
                        vec![thread("t0", 2, c0, p0, j0), thread("t1", 1, c1, p1, j1)];
                    if let Some((prio, c, p)) = third {
                        threads.push(thread("t2", prio, c, p, 0));
                    }
                    out.push(Core {
                        threads,
                        loads: vec![],
                        blocking: section
                            .map(|x| Blocking {
                                name: "section".into(),
                                longest: Fact::Known(x * MS),
                            })
                            .into_iter()
                            .collect(),
                    });
                }
            }
        }
    }
    out
}

fn bounds(core: &Core) -> Vec<Option<Ns>> {
    analyse(std::slice::from_ref(core)).verdicts[0]
        .iter()
        .map(|v| match v.outcome {
            Outcome::Bounded(x) => Some(x),
            _ => None,
        })
        .collect()
}

fn costs_mut(core: &mut Core) -> Vec<&mut Fact<Ns>> {
    core.threads
        .iter_mut()
        .flat_map(|t| &mut t.callbacks)
        .map(|c| &mut c.cost)
        .collect()
}

#[test]
fn the_domain_is_not_trivial() {
    let d = domain();
    assert!(d.len() > 1000, "{}", d.len());
    let bounded = d
        .iter()
        .filter(|c| bounds(c).iter().all(Option::is_some))
        .count();
    let unbounded = d.len() - bounded;
    assert!(bounded > 100 && unbounded > 100, "{bounded} / {unbounded}");
}

#[test]
fn more_work_never_shortens_a_bound() {
    for core in domain() {
        let before = bounds(&core);
        for i in 0..core.threads.len() {
            let mut more = core.clone();
            if let Fact::Known(c) = &mut more.threads[i].callbacks[0].cost {
                *c += MS;
            }
            let mut later = core.clone();
            for r in &mut later.threads[i].callbacks[0].releases {
                if let Release::Every(Fact::Known(a)) = r {
                    a.jitter += MS;
                }
            }
            for changed in [more, later] {
                for (b, a) in before.iter().zip(bounds(&changed)) {
                    if let (Some(b), Some(a)) = (b, a) {
                        assert!(a >= *b, "{a} < {b} after more work: {changed:?}");
                    }
                    // A system that had no bound does not get one by more work.
                    assert!(b.is_some() || a.is_none(), "{changed:?}");
                }
            }
        }
    }
}

#[test]
fn a_weaker_fact_never_gives_a_stronger_verdict() {
    for core in domain() {
        let n = costs_mut(&mut core.clone()).len();
        for i in 0..n {
            let mut weaker = core.clone();
            *costs_mut(&mut weaker)[i] = Fact::Missing("a cost".into());
            let v = &analyse(&[weaker]).verdicts[0];
            // The thread whose cost is gone, and every one it can delay.
            let lost = &core.threads[i];
            for (t, v) in core.threads.iter().zip(v) {
                if t.priority <= lost.priority {
                    assert!(
                        !matches!(v.outcome, Outcome::Bounded(_)),
                        "{} bounded without {}'s cost",
                        t.name,
                        lost.name
                    );
                }
            }
        }
        // A missing blocking section leaves nothing bounded.
        let mut weaker = core.clone();
        weaker.blocking.push(Blocking {
            name: "unknown".into(),
            longest: Fact::Missing("a section".into()),
        });
        assert!(
            analyse(&[weaker]).verdicts[0]
                .iter()
                .all(|v| !matches!(v.outcome, Outcome::Bounded(_)))
        );
    }
}

#[test]
fn costs_near_the_horizon_give_no_bound_and_no_overflow() {
    for cost in [HORIZON - 1, HORIZON, HORIZON + 1, Ns::MAX / 4, Ns::MAX] {
        let core = Core {
            threads: vec![
                Thread {
                    callbacks: vec![Callback {
                        cost: Fact::Known(cost),
                        ..thread("a", 2, 1, 1, 0).callbacks[0].clone()
                    }],
                    ..thread("a", 2, 1, 1, 0)
                },
                Thread {
                    callbacks: vec![Callback {
                        releases: vec![Release::Every(Fact::Known(Arrival {
                            period: Ns::MAX,
                            jitter: Ns::MAX,
                        }))],
                        ..thread("b", 1, 1, 1, 0).callbacks[0].clone()
                    }],
                    ..thread("b", 1, 1, 1, 0)
                },
            ],
            ..Default::default()
        };
        for v in &analyse(&[core]).verdicts[0] {
            assert!(
                !matches!(v.outcome, Outcome::Bounded(_)),
                "cost {cost}: {:?}",
                v.outcome
            );
        }
    }
}

/// The level-i busy period of fixed-priority scheduling, from its definition:
/// the least `w > 0` with `w = B + sum over j at or above i of ceil((w + J_j) / T_j) C_j`,
/// found by trying every length in turn rather than by iterating the
/// equation, so that it shares no code and no shortcut with the crate. Every
/// fact is a whole number of milliseconds, so the least such length is too.
fn busy_period(core: &Core, i: usize) -> Option<Ns> {
    let b: Ns = core
        .blocking
        .iter()
        .map(|s| match s.longest {
            Fact::Known(x) => x,
            Fact::Missing(_) => unreachable!(),
        })
        .sum();
    let level = core.threads[i].priority;
    let demand = |w: Ns| -> Ns {
        b + core
            .threads
            .iter()
            .filter(|t| t.priority >= level)
            .map(|t| {
                let c = &t.callbacks[0];
                let Fact::Known(cost) = c.cost else {
                    unreachable!()
                };
                let Release::Every(Fact::Known(a)) = c.releases[0] else {
                    unreachable!()
                };
                (w + a.jitter).div_ceil(a.period) * cost
            })
            .sum::<Ns>()
    };
    (1..=10_000).map(|k| k * MS).find(|&w| demand(w) <= w)
}

#[test]
fn one_callback_per_thread_is_the_textbook_busy_period() {
    let mut compared = 0;
    for core in domain() {
        let got = bounds(&core);
        for (i, g) in got.iter().enumerate() {
            let want = busy_period(&core, i);
            match (g, want) {
                (Some(g), Some(w)) => {
                    assert_eq!(*g, w, "thread {i} of {core:?}");
                    compared += 1;
                }
                (None, Some(w)) => panic!("no bound where the busy period is {w}: {core:?}"),
                // Utilisation 1 or more: no busy period ends.
                (_, None) => assert!(g.is_none(), "{core:?}"),
            }
        }
    }
    assert!(compared > 1000, "{compared}");
}

/// A CPU loaded exactly full, with one nanosecond more held once: the window
/// never closes, and the search must say so at once rather than step towards
/// the horizon a nanosecond at a time (60 billion steps).
#[test]
fn a_full_cpu_with_anything_more_ends_at_once_without_a_bound() {
    let core = Core {
        threads: vec![thread("a", 2, 500, 1_000, 0), thread("b", 1, 500, 1_000, 0)],
        loads: vec![],
        blocking: vec![Blocking {
            name: "one nanosecond".into(),
            longest: Fact::Known(1),
        }],
    };
    let started = std::time::Instant::now();
    let b = bounds(&core);
    assert_eq!(b[1], None);
    assert!(started.elapsed() < std::time::Duration::from_secs(5));
    // Exactly full and nothing more closes at the period.
    let exact = Core {
        blocking: vec![],
        ..core
    };
    assert_eq!(bounds(&exact)[1], Some(1_000 * MS));
}
