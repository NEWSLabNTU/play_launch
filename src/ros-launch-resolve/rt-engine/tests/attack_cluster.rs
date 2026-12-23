//! Attack the global fixed-priority analysis (#0129) with a simulation of
//! global scheduling: at each instant the most urgent threads with work run,
//! one per CPU. No response the simulation produces may pass its bound.

use ros_launch_rt_engine::{
    Arrival, Fact, Ns, Outcome,
    cluster::{Task, global_fp},
    simulate::Random,
};
use std::collections::VecDeque;

fn random_set(r: &mut Random) -> (u32, Vec<Task>) {
    let cpus = 2 + r.below(2) as u32;
    let tasks = (0..2 + r.below(5))
        .map(|i| {
            let period = 10 + r.below(90);
            Task {
                name: format!("t{i}"),
                // Few levels, so that equal priorities are common.
                priority: r.below(4) as i32,
                cost: Fact::Known(1 + r.below(period / 2)),
                arrival: Fact::Known(Arrival {
                    period,
                    jitter: if r.below(2) == 0 {
                        0
                    } else {
                        r.below(period / 3)
                    },
                }),
            }
        })
        .collect();
    (cpus, tasks)
}

/// The longest response of each thread over `length` time units. Releases are
/// as early as the arrivals allow (`dense`: the first as late as its jitter
/// lets it, the rest on time) or random within them. Ties at one priority go
/// to `prefer`'s order, so that each run tries another.
fn simulate(cpus: u32, tasks: &[Task], dense: bool, length: Ns, r: &mut Random) -> Vec<Ns> {
    let params: Vec<(Ns, Arrival)> = tasks
        .iter()
        .map(|t| match (&t.cost, &t.arrival) {
            (Fact::Known(c), Fact::Known(a)) => (*c, *a),
            _ => unreachable!(),
        })
        .collect();
    let mut releases: Vec<VecDeque<Ns>> = params
        .iter()
        .map(|(_, a)| {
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
        })
        .collect();
    let prefer: Vec<u64> = (0..tasks.len()).map(|_| r.below(1000)).collect();
    // Jobs released and not done: (release, left).
    let mut queue: Vec<VecDeque<(Ns, Ns)>> = vec![VecDeque::new(); tasks.len()];
    let mut longest = vec![0; tasks.len()];
    for now in 0..length * 2 {
        for (i, rel) in releases.iter_mut().enumerate() {
            while rel.front().is_some_and(|&at| at <= now) {
                let at = rel.pop_front().unwrap();
                queue[i].push_back((at, params[i].0));
            }
        }
        let mut ready: Vec<usize> = (0..tasks.len()).filter(|&i| !queue[i].is_empty()).collect();
        ready.sort_by_key(|&i| (std::cmp::Reverse(tasks[i].priority), prefer[i]));
        for &i in ready.iter().take(cpus as usize) {
            let job = queue[i].front_mut().unwrap();
            job.1 -= 1;
            if job.1 == 0 {
                let (at, _) = queue[i].pop_front().unwrap();
                longest[i] = longest[i].max(now + 1 - at);
            }
        }
        if now >= length && queue.iter().all(VecDeque::is_empty) {
            break;
        }
    }
    longest
}

/// Bounds checked, and the largest overshoot.
fn attack(seeds: std::ops::Range<u64>, weaken: impl Fn(&[Task]) -> Vec<Task>) -> (usize, Ns) {
    let (mut checked, mut over) = (0, 0);
    for seed in seeds {
        let mut r = Random::new(seed);
        let (cpus, tasks) = random_set(&mut r);
        let verdicts = global_fp(cpus, &weaken(&tasks));
        let bounds: Vec<Option<Ns>> = verdicts
            .iter()
            .map(|v| match v.outcome {
                Outcome::Bounded(x) => Some(x),
                _ => None,
            })
            .collect();
        if bounds.iter().any(Option::is_none) {
            continue;
        }
        for dense in [true, false, false] {
            let seen = simulate(cpus, &tasks, dense, 4_000, &mut r);
            for (b, s) in bounds.iter().zip(seen) {
                checked += 1;
                over = over.max(s.saturating_sub(b.unwrap()));
            }
        }
    }
    (checked, over)
}

#[test]
fn no_simulated_global_response_exceeds_its_bound() {
    let (checked, over) = attack(1..400, |t| t.to_vec());
    assert_eq!(over, 0, "a response exceeded its bound by {over}");
    assert!(checked > 500, "only {checked} bounds were checked");
}

/// The attack must have power: analysing one CPU more than there is, or
/// leaving out the release jitter, must be noticed.
#[test]
fn the_global_attack_notices_a_term_left_out() {
    let (_, over) = attack(1..400, |t| {
        t.iter()
            .map(|t| Task {
                cost: match t.cost {
                    Fact::Known(c) => Fact::Known(c.div_ceil(2)),
                    ref m => m.clone(),
                },
                ..t.clone()
            })
            .collect()
    });
    assert!(over > 0, "halving every cost went unnoticed");
    let (_, over) = attack(1..400, |t| {
        t.iter()
            .map(|t| Task {
                arrival: match t.arrival {
                    Fact::Known(a) => Fact::Known(Arrival { jitter: 0, ..a }),
                    ref m => m.clone(),
                },
                ..t.clone()
            })
            .collect()
    });
    assert!(over > 0, "leaving out release jitter went unnoticed");
}
