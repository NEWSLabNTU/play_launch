//! The analysis against the simulator: on random task sets, no simulated
//! response may exceed its bound, and some must reach it, or the attack is too
//! weak to mean anything.

use ros_launch_rt_engine::{
    Arrival, Blocking, Callback, Core, Dispatch, Fact, Load, Ns, Outcome, Release, Thread, analyse,
    simulate::{Picks, Random, longest_responses},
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
        for picks in [Picks::Snapshot, Picks::Random, Picks::Newest] {
            for dense in [true, false] {
                let seen = longest_responses(&core, picks, dense, 150_000, &mut r);
                for window in [3_000, 20_000] {
                    let most = analysis.most_work(0, window).unwrap();
                    assert!(weakened || seen.most_work(window) <= most, "seed {seed}");
                }
                for ((v, seen), least) in bounds.iter().zip(seen.longest).zip(seen.shortest) {
                    let Outcome::Bounded(bound) = v.outcome else {
                        unreachable!()
                    };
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
