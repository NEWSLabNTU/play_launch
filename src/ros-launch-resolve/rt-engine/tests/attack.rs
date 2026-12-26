//! The analysis against the simulator: on random task sets, no simulated
//! response may exceed its bound, and some must reach it, or the attack is too
//! weak to mean anything.

use ros_launch_rt_engine::{
    Arrival, Blocking, Callback, Core, Dispatch, Fact, Load, Ns, Outcome, Release, Thread, analyse,
    simulate::{Picks, Random, longest_from_arrival, longest_responses},
};

fn random_core(r: &mut Random) -> Core {
    let arrival = |r: &mut Random| {
        let period = [20, 50, 70, 100, 130, 200][r.below(6) as usize] * 100;
        Arrival {
            period,
            jitter: if r.below(2) == 0 { 0 } else { r.below(period) },
        }
    };
    let mut threads: Vec<Thread> = (0..1 + r.below(4))
        .map(|t| Thread {
            name: format!("t{t}"),
            // Few levels, so that equal priorities are common.
            priority: 1 + r.below(3) as i32,
            dispatch: [Dispatch::AnyOrder, Dispatch::Ranked][r.below(2) as usize],
            callbacks: (0..1 + r.below(3))
                .map(|c| {
                    // A simulated run takes exactly its cost, so that is its
                    // best case too.
                    let cost = 1 + r.below(1500);
                    Callback {
                        name: format!("t{t}/c{c}"),
                        cost: Fact::Known(cost),
                        best: Some(cost),
                        rank: r.below(3) as i64,
                        releases: (0..1 + r.below(2))
                            .map(|_| Release::Every(Fact::Known(arrival(r))))
                            .collect(),
                    }
                })
                .collect(),
            missing: vec![],
        })
        .collect();
    // Some callbacks follow an earlier one instead.
    let mut before: Vec<String> = Vec::new();
    for c in threads.iter_mut().flat_map(|t| &mut t.callbacks) {
        if !before.is_empty() && r.below(2) == 0 {
            c.releases = vec![Release::After {
                callback: before[r.below(before.len() as u64) as usize].clone(),
                transit: Fact::Known(r.below(3) * r.below(1500)),
            }];
        }
        before.push(c.name.clone());
    }
    // Priorities along a chain in either direction.
    if r.below(2) == 0 {
        threads.reverse();
    }
    Core {
        threads,
        loads: (0..r.below(2))
            .map(|i| {
                let (cost, a) = (1 + r.below(400), arrival(r));
                // Sometimes a second window (#161), true of what the
                // simulator streams: the most `(cost, a)` releases in
                // `k` periods, charged as a host term is.
                let also = (0..r.below(2))
                    .map(|_| {
                        let window = a.period * (2 + r.below(3));
                        let most = a.eta(window).unwrap() * cost;
                        (
                            most,
                            Arrival {
                                period: window,
                                jitter: window.saturating_sub(most),
                            },
                        )
                    })
                    .collect();
                Load {
                    name: format!("load{i}"),
                    above: (r.below(2) == 0).then(|| 1 + r.below(3) as i32),
                    also,
                    work: Fact::Known((cost, a)),
                }
            })
            .collect(),
        blocking: (0..r.below(2))
            .map(|i| Blocking {
                name: format!("section{i}"),
                longest: Fact::Known(1 + r.below(800)),
            })
            .collect(),
    }
}

/// Every order an executor may pick in. Those that take one callback's runs or
/// messages out of order are held to the window alone.
const PICKS: [Picks; 5] = [
    Picks::Snapshot,
    Picks::AnyCallback,
    Picks::NewestCallback,
    Picks::Random,
    Picks::Newest,
];

/// How many bounds were checked, the largest overshoot seen (0 when sound),
/// how many responses came within 2% of their bound, and the most a response
/// fell short of its best case (0 when sound).
fn attack(
    seeds: std::ops::Range<u64>,
    weakened: bool,
    weaken: impl Fn(&Core) -> Core,
) -> (usize, Ns, usize, Ns) {
    let (mut checked, mut over, mut close, mut under) = (0, 0, 0, 0);
    for seed in seeds {
        let mut r = Random::new(seed);
        let core = random_core(&mut r);
        let analysis = analyse(&[weaken(&core)]);
        let bounds = &analysis.verdicts[0];
        if bounds
            .iter()
            .any(|v| !matches!(v.outcome, Outcome::Bounded(_)))
        {
            continue;
        }
        for picks in PICKS {
            for dense in [true, false] {
                let seen = longest_responses(&core, picks, dense, 150_000, &mut r);
                for window in [3_000, 20_000] {
                    let most = analysis.most_work(0, window).unwrap();
                    assert!(weakened || seen.most_work(window) <= most, "seed {seed}");
                }
                for ((v, seen), least) in bounds.iter().zip(seen.longest).zip(seen.shortest) {
                    let Outcome::Bounded(window) = v.outcome else {
                        unreachable!()
                    };
                    let run = analysis.shorter(v).filter(|_| picks.keeps_order());
                    let bound = run.map_or(window, |run| run.end);
                    checked += 1;
                    over = over.max(seen.saturating_sub(bound));
                    close += usize::from(seen * 100 >= bound * 98);
                    if least != Ns::MAX {
                        under = under.max(v.best.saturating_sub(least));
                    }
                }
            }
        }
    }
    (checked, over, close, under)
}

#[test]
fn no_simulated_response_exceeds_its_bound() {
    let (checked, over, close, under) = attack(1..500, false, Clone::clone);
    assert_eq!(over, 0, "a response exceeded its bound by {over} ns");
    assert_eq!(under, 0, "a response ended {under} ns before its best case");
    assert!(checked > 1_500, "only {checked} bounds were checked");
    assert!(
        close * 25 > checked,
        "only {close} of {checked} responses came near their bound"
    );
}

/// Each term, left out, must be noticed: otherwise the attack above would pass
/// without it. A message's time on the way, and the callback already running,
/// have scenarios of their own in the crate's tests: a random one hides them.
#[test]
fn the_attack_notices_every_term_left_out() {
    let without = |what: &str, weaken: &dyn Fn(&mut Core)| {
        let (_, over, _, _) = attack(1..150, true, |c| {
            let mut c = c.clone();
            weaken(&mut c);
            c
        });
        assert!(over > 0, "leaving out {what} went unnoticed");
    };
    without("blocking", &|c| c.blocking.clear());
    without("a load", &|c| c.loads.clear());
    // Each window of a load is read (#161): one stated at half what the
    // work releases in it lets a response past its bound, and that is
    // noticed only if the engine charges that window at all.
    without("a load's second window, understated", &|c| {
        for l in &mut c.loads {
            if let Fact::Known((cost, _)) = l.work {
                for (most, a) in &mut l.also {
                    *most /= 2;
                    a.jitter = a.period.saturating_sub(*most);
                }
                if l.also.is_empty() {
                    let a = Arrival {
                        period: 1_000_000,
                        jitter: 0,
                    };
                    l.also.push((cost / 2, a));
                }
            }
        }
    });
    without("release jitter", &|c| {
        for cb in c.threads.iter_mut().flat_map(|t| &mut t.callbacks) {
            for a in &mut cb.releases {
                if let Release::Every(Fact::Known(a)) = a {
                    a.jitter = 0;
                }
            }
        }
    });
    without("equal priorities", &|c| {
        for (i, t) in c.threads.iter_mut().enumerate() {
            t.priority = t.priority * 10 + i as i32;
        }
        for l in &mut c.loads {
            l.above = l.above.map(|p| p * 10 + 9);
        }
    });
    without("a thread's other callbacks", &|c| {
        for t in &mut c.threads {
            // Those that nothing follows.
            t.callbacks.retain(|c| c.name.ends_with("c0"));
        }
    });
}

/// #0128: a best case one nanosecond above what a run can take must be
/// noticed, or the check of the best case above would pass without power.
#[test]
fn the_attack_notices_a_best_case_too_high() {
    let (_, _, _, under) = attack(1..150, true, |c| {
        let mut c = c.clone();
        for cb in c.threads.iter_mut().flat_map(|t| &mut t.callbacks) {
            cb.best = cb.best.map(|b| b + 1);
        }
        c
    });
    assert!(under > 0, "a best case above every run went unnoticed");
}

/// Threads whose callbacks one timer each releases, or an earlier callback's
/// message, and what the middleware's receiving thread costs per message.
fn messages(r: &mut Random) -> (Core, Ns) {
    let dispatch = [Dispatch::AnyOrder, Dispatch::Ranked][r.below(2) as usize];
    let mut before: Vec<String> = Vec::new();
    let mut threads: Vec<Thread> = (0..2 + r.below(3))
        .map(|t| Thread {
            name: format!("t{t}"),
            priority: 1 + r.below(4) as i32,
            dispatch,
            callbacks: (0..1 + r.below(2))
                .map(|c| {
                    let name = format!("t{t}/c{c}");
                    let release = if before.is_empty() || r.below(3) == 0 {
                        let period = [50, 70, 100, 130, 200][r.below(5) as usize] * 100;
                        Release::Every(Fact::Known(Arrival {
                            period,
                            jitter: r.below(2) * r.below(period),
                        }))
                    } else {
                        Release::After {
                            callback: before[r.below(before.len() as u64) as usize].clone(),
                            transit: Fact::Known(r.below(3) * r.below(800)),
                        }
                    };
                    before.push(name.clone());
                    Callback {
                        name,
                        cost: Fact::Known(1 + r.below(1200)),
                        best: None,
                        rank: r.below(3) as i64,
                        releases: vec![release],
                    }
                })
                .collect(),
            missing: vec![],
        })
        .collect();
    if r.below(2) == 0 {
        threads.reverse();
    }
    let core = Core {
        threads,
        ..Default::default()
    };
    (core, 1 + r.below(400))
}

/// `core` with a receiving thread at its node's own priority before each
/// callback that a message releases, and the names of what they run.
fn with_receivers(core: &Core, cost: Ns) -> (Core, Vec<String>) {
    let mut out = core.clone();
    let mut receivers = Vec::new();
    for t in &core.threads {
        for (i, c) in t.callbacks.iter().enumerate() {
            let [Release::After { callback, transit }] = c.releases.as_slice() else {
                continue;
            };
            let name = format!("{}.receive", c.name);
            let node = out.threads.iter_mut().find(|o| o.name == t.name).unwrap();
            node.callbacks[i].releases = vec![Release::After {
                callback: name.clone(),
                transit: Fact::Known(0),
            }];
            out.threads.push(Thread {
                name: name.clone(),
                priority: t.priority,
                dispatch: Dispatch::AnyOrder,
                callbacks: vec![Callback {
                    name: name.clone(),
                    cost: Fact::Known(cost),
                    best: None,
                    rank: 0,
                    releases: vec![Release::After {
                        callback: callback.clone(),
                        transit: transit.clone(),
                    }],
                }],
                missing: vec![],
            });
            receivers.push(name);
        }
    }
    (out, receivers)
}

/// `core` with the receiving threads' work charged above every thread, as
/// `terms.middleware_threads` is, and the bounds that gives. Each message's
/// jitter rests on the bounds, so both are found together.
fn charged(core: &Core, cost: Ns) -> Option<Vec<Ns>> {
    let names: Vec<&Callback> = core.threads.iter().flat_map(|t| &t.callbacks).collect();
    let mut bounds = vec![0; names.len()];
    for _ in 0..60 {
        // A callback's stream: its timer's, later by each hop's response and
        // way.
        fn stream(names: &[&Callback], bounds: &[Ns], i: usize) -> Arrival {
            match &names[i].releases[0] {
                Release::Every(Fact::Known(a)) => *a,
                Release::After {
                    callback,
                    transit: Fact::Known(way),
                } => {
                    let p = names.iter().position(|c| &c.name == callback).unwrap();
                    let a = stream(names, bounds, p);
                    Arrival {
                        period: a.period,
                        jitter: a.jitter + bounds[p] + way,
                    }
                }
                _ => unreachable!(),
            }
        }
        let mut loaded = core.clone();
        loaded.loads = (0..names.len())
            .filter(|&i| cost > 0 && matches!(names[i].releases[0], Release::After { .. }))
            .map(|i| Load {
                name: format!("receive {}", names[i].name),
                above: None,
                work: Fact::Known((cost, stream(&names, &bounds, i))),
                also: vec![],
            })
            .collect();
        let analysis = analyse(&[loaded]);
        let next: Option<Vec<Ns>> = analysis.verdicts[0]
            .iter()
            .map(|v| match v.outcome {
                Outcome::Bounded(x) => Some(analysis.shorter(v).map_or(x, |run| run.end)),
                _ => None,
            })
            .collect();
        let next = next?;
        if next == bounds {
            return Some(bounds);
        }
        bounds = next;
    }
    None
}

/// #263: a receiving thread runs at its node's own priority, so more urgent
/// nodes hold it up before the callback can start. That wait is inside the
/// callback's bound, timed from when the message reaches the CPU, as long as
/// what the receiving threads cost is charged. `charge` is what is charged for
/// one costing `cost`.
fn attack_receivers(seeds: std::ops::Range<u64>, charge: impl Fn(Ns) -> Ns) -> (usize, Ns, usize) {
    let (mut checked, mut over, mut close) = (0, 0, 0);
    for seed in seeds {
        let mut r = Random::new(seed);
        let (core, cost) = messages(&mut r);
        let (real, receivers) = with_receivers(&core, cost);
        let Some(bounds) = charged(&core, charge(cost)).filter(|_| !receivers.is_empty()) else {
            continue;
        };
        for picks in PICKS {
            for dense in [true, false] {
                let seen = longest_from_arrival(&real, &receivers, picks, dense, 150_000, &mut r);
                for (seen, bound) in seen.longest.iter().zip(&bounds) {
                    checked += 1;
                    over = over.max(seen.saturating_sub(*bound));
                    close += usize::from(seen * 100 >= bound * 98);
                }
            }
        }
    }
    (checked, over, close)
}

#[test]
fn the_wait_of_a_receiving_thread_is_inside_the_bound() {
    let (checked, over, close) = attack_receivers(1..2_000, |cost| cost);
    eprintln!("receivers: {checked} checked, over by {over} ns, {close} close");
    assert_eq!(over, 0, "a response exceeded its bound by {over} ns");
    assert!(checked > 40_000 && close > 500, "{checked} {close}");
    let (_, over, _) = attack_receivers(1..300, |_| 0);
    assert!(
        over > 0,
        "receiving threads that are not charged went unnoticed"
    );
}

/// A chain of three below a rare run that outlasts its period, in any order of
/// priority: the first can fall behind, and its runs then follow each other
/// while what they send waits or runs in between (#359).
fn chain_that_falls_behind(r: &mut Random) -> Core {
    let period = 40 + r.below(60);
    let node = |name: &str, priority, cost, release| Thread {
        name: name.into(),
        priority,
        dispatch: Dispatch::AnyOrder,
        callbacks: vec![Callback {
            name: name.into(),
            cost: Fact::Known(cost),
            best: None,
            rank: 0,
            releases: vec![release],
        }],
        missing: vec![],
    };
    let every = |period, jitter| Release::Every(Fact::Known(Arrival { period, jitter }));
    let after = |callback: &str, r: &mut Random| Release::After {
        callback: callback.into(),
        transit: Fact::Known(r.below(3) * r.below(period / 2)),
    };
    let mut p = [1, 2, 3];
    for i in 0..3 {
        p.swap(i, r.below(3) as usize);
    }
    let jitter = r.below(2) * r.below(4 * period);
    let cost = |r: &mut Random| 1 + r.below(period / 3);
    let rare = (1 + r.below(3 * period), period * (12 + r.below(12)));
    let mut threads = vec![
        node("rare", 4, rare.0, every(rare.1, 0)),
        node("first", p[0], cost(r), every(period, jitter)),
        node("second", p[1], cost(r), after("first", r)),
    ];
    if r.below(2) == 0 {
        threads.push(node("third", p[2], cost(r), after("second", r)));
    }
    Core {
        threads,
        ..Default::default()
    }
}

#[test]
fn no_run_of_a_chain_that_falls_behind_ends_after_its_bound() {
    let (mut checked, mut near, mut tighter) = (0, 0, 0);
    for seed in 1..6_000 {
        let mut r = Random::new(seed);
        let core = chain_that_falls_behind(&mut r);
        let analysis = analyse(std::slice::from_ref(&core));
        for (picks, dense) in PICKS.into_iter().flat_map(|p| [(p, true), (p, false)]) {
            let seen = longest_responses(&core, picks, dense, 12_000, &mut r);
            for (v, seen) in analysis.verdicts[0].iter().zip(seen.longest) {
                let Outcome::Bounded(window) = v.outcome else {
                    continue;
                };
                let run = analysis.shorter(v).filter(|_| picks.keeps_order());
                let bound = run.map_or(window, |run| run.end);
                assert!(
                    seen <= bound,
                    "seed {seed}: {} took {seen}, past {bound}: {core:?}",
                    v.callback
                );
                checked += 1;
                near += usize::from(seen * 50 >= bound * 49 && v.callback != "rare");
                tighter += usize::from(bound < window);
            }
        }
    }
    eprintln!("{checked} checked, {near} within 2% of the bound, {tighter} below the window");
    assert!(checked > 20_000 && near > 2_000 && tighter > 5_000);
}

/// A callback whose messages release a more urgent one, below an urgent rare
/// one (the review of #359). Its runs are to start in the order they were
/// released: a later one that goes first takes what follows it along.
#[test]
fn counting_runs_one_by_one_needs_them_in_order() {
    let node = |name: &str, priority, cost, release| Thread {
        name: name.into(),
        priority,
        dispatch: Dispatch::AnyOrder,
        callbacks: vec![Callback {
            name: name.into(),
            cost: Fact::Known(cost),
            best: None,
            rank: 0,
            releases: vec![release],
        }],
        missing: vec![],
    };
    let every = |period, jitter| Release::Every(Fact::Known(Arrival { period, jitter }));
    let system = |r: &mut Random, given: bool| {
        let mut one = |least, below| least + r.below(below);
        let (x, e, way) = if given {
            ((2, 11, 6), (9, 47, 23), 10)
        } else {
            let (tx, te) = (one(8, 12), one(30, 40));
            (
                (one(1, 4), tx, one(0, tx)),
                (one(2, 12), te, one(0, te)),
                one(0, 12),
            )
        };
        Core {
            threads: vec![
                node("x", 1, x.0, every(x.1, x.2)),
                node("e", 2, e.0, every(e.1, e.2)),
                node(
                    "f",
                    3,
                    1,
                    Release::After {
                        callback: "x".into(),
                        transit: Fact::Known(way),
                    },
                ),
            ],
            ..Default::default()
        }
    };
    let (mut checked, mut past) = (0, 0);
    for seed in 0..3_000 {
        let mut r = Random::new(seed);
        let core = system(&mut r, seed < 200);
        let analysis = analyse(std::slice::from_ref(&core));
        let v = &analysis.verdicts[0][0];
        let Some(run) = analysis.shorter(v) else {
            continue;
        };
        if seed < 200 {
            assert_eq!((&v.outcome, run.end), (&Outcome::Bounded(20), 14));
        }
        for (picks, dense) in PICKS.into_iter().flat_map(|p| [(p, true), (p, false)]) {
            let seen = longest_responses(&core, picks, dense, 6_000, &mut r).longest[0];
            if picks.keeps_order() {
                assert!(
                    seen <= run.end,
                    "seed {seed}: {seen} past {}: {core:?}",
                    run.end
                );
                checked += 1;
            } else {
                past += usize::from(seen > run.end);
            }
        }
    }
    eprintln!("{checked} checked in order; {past} past the figure out of order");
    assert!(checked > 5_000);
    assert!(past > 20, "runs out of order went unnoticed: {past}");
}
