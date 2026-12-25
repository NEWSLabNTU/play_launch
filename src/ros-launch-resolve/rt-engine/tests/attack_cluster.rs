//! Attack the global fixed-priority analysis (#0129) with a simulation of
//! global scheduling: at each instant the most urgent threads with work run,
//! one per CPU. No response the simulation produces may pass its bound. The
//! same for reservations by earliest deadline, with interrupts (#314).

use ros_launch_rt_engine::{
    Arrival, Fact, Load, Ns, Outcome,
    cluster::{Reservation, Task, global_edf, global_fp},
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

/// A partition of 1 to 3 CPUs, its reservations, each run taking the whole
/// runtime, and the interrupts of each CPU.
fn random_partition(r: &mut Random) -> (u32, Vec<Reservation>, Load) {
    let cpus = 1 + r.below(3) as u32;
    let set = (0..1 + r.below(5))
        .map(|i| {
            let period = 20 + r.below(60);
            let deadline = if r.below(2) == 0 {
                period
            } else {
                period / 2 + r.below(period / 2)
            };
            let runtime = 1 + r.below(deadline * 3 / 4);
            Reservation {
                name: format!("r{i}"),
                runtime,
                deadline,
                period,
                cost: Fact::Known(runtime),
                arrival: Fact::Known(Arrival { period, jitter: 0 }),
            }
        })
        .collect();
    let period = 15 + r.below(100);
    let cost = 1 + r.below(8);
    let interrupts = Load {
        name: "interrupts".into(),
        above: None,
        work: Fact::Known((
            cost,
            Arrival {
                period,
                jitter: if r.below(2) == 0 { 0 } else { period - cost },
            },
        )),
        also: vec![],
    };
    (cpus, set, interrupts)
}

/// The longest response of each reservation over `length`, by earliest
/// deadline on `cpus` CPUs, with interrupts above it on each. A run keeps its
/// CPU while it is among the chosen, so one that an interrupt stops waits
/// there though another CPU is idle; a run that starts takes an interrupted
/// CPU first. `dense`: everything first comes at once, the interrupts as late
/// as their jitter allows and the next ones on time.
fn simulate_reservations(
    cpus: u32,
    set: &[Reservation],
    interrupts: &Load,
    dense: bool,
    length: Ns,
    r: &mut Random,
) -> Vec<Ns> {
    let cpus = cpus as usize;
    let Fact::Known((cost, a)) = interrupts.work else {
        unreachable!()
    };
    let start = a.period;
    let mut comes: Vec<VecDeque<Ns>> = (0..cpus)
        .map(|_| {
            let mut nominal = if dense {
                start - a.jitter
            } else {
                r.below(a.period)
            };
            let mut out: Vec<Ns> = Vec::new();
            while nominal < length {
                let late = if dense {
                    (start).saturating_sub(nominal)
                } else {
                    r.below(a.jitter + 1)
                };
                out.push(nominal + late);
                nominal += a.period;
            }
            out.sort_unstable();
            out.into()
        })
        .collect();
    let mut next: Vec<Ns> = set
        .iter()
        .map(|s| if dense { start } else { r.below(s.period) })
        .collect();
    // Of each CPU: interrupt time left, and which run it holds.
    let mut busy = vec![0; cpus];
    let mut holds: Vec<Option<usize>> = vec![None; cpus];
    // (release, left) of each reservation's runs; one that is late queues.
    let mut jobs: Vec<VecDeque<(Ns, Ns)>> = vec![VecDeque::new(); set.len()];
    let mut longest = vec![0; set.len()];
    for now in 0..length {
        for (c, comes) in comes.iter_mut().enumerate() {
            while comes.front().is_some_and(|&at| at <= now) {
                comes.pop_front();
                busy[c] += cost;
            }
        }
        for (i, s) in set.iter().enumerate() {
            if next[i] <= now {
                jobs[i].push_back((now, s.runtime));
                next[i] = now + s.period;
                if !dense && r.below(3) == 0 {
                    next[i] += r.below(s.period);
                }
            }
        }
        let mut chosen: Vec<usize> = (0..set.len()).filter(|&i| !jobs[i].is_empty()).collect();
        chosen.sort_by_key(|&i| jobs[i][0].0 + set[i].deadline);
        chosen.truncate(cpus);
        for h in &mut holds {
            if h.is_some_and(|i| !chosen.contains(&i)) {
                *h = None;
            }
        }
        for i in chosen {
            if !holds.contains(&Some(i)) {
                let free = (0..cpus)
                    .filter(|&c| holds[c].is_none())
                    .max_by_key(|&c| busy[c])
                    .unwrap();
                holds[free] = Some(i);
            }
        }
        for c in 0..cpus {
            if busy[c] > 0 {
                busy[c] -= 1;
            } else if let Some(i) = holds[c] {
                let job = jobs[i].front_mut().unwrap();
                job.1 -= 1;
                if job.1 == 0 {
                    let (at, _) = jobs[i].pop_front().unwrap();
                    longest[i] = longest[i].max(now + 1 - at);
                    holds[c] = None;
                }
            }
        }
    }
    // One that never ended counts for as long as it has waited.
    for (i, j) in jobs.iter().enumerate() {
        if let Some((at, _)) = j.front() {
            longest[i] = longest[i].max(length - at);
        }
    }
    longest
}

/// Bounds checked for each number of CPUs, and the largest overshoot.
/// `charged` is what the analysis is told of the interrupts.
fn attack_reservations(
    seeds: std::ops::Range<u64>,
    charged: impl Fn(&Load) -> Vec<Load>,
) -> ([usize; 4], Ns) {
    let (mut checked, mut over) = ([0; 4], 0);
    for seed in seeds {
        let mut r = Random::new(seed);
        let (cpus, set, interrupts) = random_partition(&mut r);
        let verdicts = global_edf(cpus, &set, &charged(&interrupts));
        if !matches!(verdicts[0].outcome, Outcome::Bounded(_)) {
            continue;
        }
        for dense in [true, false, false] {
            let seen = simulate_reservations(cpus, &set, &interrupts, dense, 4_000, &mut r);
            for (v, s) in verdicts.iter().zip(seen) {
                let Outcome::Bounded(b) = v.outcome else {
                    panic!("{v:?}")
                };
                checked[cpus as usize] += 1;
                over = over.max(s.saturating_sub(b));
            }
        }
    }
    (checked, over)
}

/// #314: reservations with interrupts above them on every CPU.
#[test]
fn no_simulated_reservation_ends_after_its_bound_under_interrupts() {
    let (checked, over) = attack_reservations(1..6_000, |l| vec![l.clone()]);
    assert_eq!(over, 0, "a response exceeded its bound by {over}");
    assert!(
        checked[1..].iter().all(|&n| n > 300),
        "bounds checked on 1, 2 and 3 CPUs: {:?}",
        &checked[1..]
    );
}

/// The attack must have power: interrupts left out, as they were before #314,
/// or charged without their jitter, must be noticed.
#[test]
fn the_attack_on_reservations_notices_interrupts_left_out() {
    let (_, over) = attack_reservations(1..6_000, |_| vec![]);
    assert!(over > 0, "leaving out the interrupts went unnoticed");
    let (_, over) = attack_reservations(1..6_000, |l| {
        let mut l = l.clone();
        if let Fact::Known((_, a)) = &mut l.work {
            a.jitter = 0;
        }
        vec![l]
    });
    assert!(over > 0, "leaving out their jitter went unnoticed");
}
