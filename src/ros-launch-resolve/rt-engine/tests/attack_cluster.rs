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

/// A partition of 1 to 3 CPUs, its reservations, the interrupts of each CPU,
/// and how late the kernel can start a run or give a budget.
#[derive(Clone)]
struct Partition {
    cpus: u32,
    set: Vec<Reservation>,
    interrupts: Load,
    late: Ns,
}

fn random_partition(r: &mut Random) -> Partition {
    let cpus = 1 + r.below(3) as u32;
    let late = if r.below(2) == 0 { 0 } else { r.below(4) };
    let set = (0..1 + r.below(5))
        .map(|i| {
            let period = 20 + r.below(60);
            let deadline = if r.below(2) == 0 {
                period
            } else {
                period / 2 + r.below(period / 2)
            };
            let runtime = 1 + r.below(deadline * 3 / 4);
            // Half of them come exactly once a period, some use less than
            // their runtime, and some come early.
            let every = period + [0, 0, r.below(20)][r.below(3) as usize];
            Reservation {
                name: format!("r{i}"),
                runtime,
                deadline,
                period,
                cost: Fact::Known(if r.below(2) == 0 {
                    runtime
                } else {
                    1 + r.below(runtime)
                }),
                arrival: Fact::Known(Arrival {
                    period: every,
                    jitter: if r.below(2) == 0 {
                        0
                    } else {
                        r.below(every * 2)
                    },
                }),
                release_delay: late + [0, r.below(30)][r.below(2) as usize],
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
    Partition {
        cpus,
        set,
        interrupts,
        late,
    }
}

/// When things of this arrival come, from `start` on. `dense`: the first as
/// late as its jitter allows, so that the next ones bunch up behind it.
fn arrivals(a: Arrival, start: Ns, dense: bool, length: Ns, r: &mut Random) -> VecDeque<Ns> {
    let mut nominal = if dense {
        start
    } else {
        start + r.below(a.period)
    };
    let mut out: Vec<Ns> = Vec::new();
    while nominal < length {
        out.push(if dense {
            nominal.max(start + a.jitter)
        } else {
            nominal + r.below(a.jitter + 1)
        });
        nominal += a.period;
        if !dense && r.below(4) == 0 {
            nominal += r.below(a.period);
        }
    }
    out.sort_unstable();
    out.into()
}

/// A reservation as the kernel keeps it (`kernel/sched/deadline.c`).
#[derive(Clone, Default)]
struct Kernel {
    /// Budget left, its deadline, and the start of its period.
    left: Ns,
    deadline: Ns,
    start: Ns,
    /// Started once, so that the fields above mean something.
    used: bool,
    /// The thread is runnable, or waits for its next budget.
    awake: bool,
    /// When the next budget comes.
    refill: Option<Ns>,
}

/// The longest response of each reservation over `length`, timed from what
/// releases it, by earliest deadline on the partition's CPUs with interrupts
/// above it on each.
///
/// A run keeps its CPU while it is among the chosen, so one that an interrupt
/// stops waits there though another CPU is idle; a run that starts takes an
/// interrupted CPU first.
fn simulate_reservations(p: &Partition, dense: bool, length: Ns, r: &mut Random) -> Vec<Ns> {
    let (cpus, set) = (p.cpus as usize, &p.set);
    let known = |s: &Reservation| match (&s.cost, &s.arrival) {
        (Fact::Known(c), Fact::Known(a)) => (*c, *a),
        _ => unreachable!(),
    };
    let Fact::Known((cost, a)) = p.interrupts.work else {
        unreachable!()
    };
    let start = 200;
    let mut comes: Vec<VecDeque<Ns>> = (0..cpus)
        .map(|_| arrivals(a, start - a.jitter, dense, length, r))
        .collect();
    // (arrival, release) of each reservation's runs to come, in order.
    let mut runs: Vec<VecDeque<(Ns, Ns)>> = set
        .iter()
        .map(|s| {
            let (_, a) = known(s);
            let mut last = 0;
            arrivals(a, start - a.jitter, dense, length, r)
                .into_iter()
                .enumerate()
                .map(|(n, at)| {
                    let delay = match (dense, n) {
                        (true, 0) => s.release_delay,
                        (true, _) => 0,
                        _ => r.below(s.release_delay + 1),
                    };
                    last = Ns::max(last, at + delay);
                    (at, last)
                })
                .collect()
        })
        .collect();
    let mut kernel = vec![Kernel::default(); set.len()];
    let mut todo: Vec<Ns> = vec![0; set.len()];
    // Of each CPU: interrupt time left, and which run it holds.
    let mut busy = vec![0; cpus];
    let mut holds: Vec<Option<usize>> = vec![None; cpus];
    let mut longest = vec![0; set.len()];
    for now in 0..length {
        for (c, comes) in comes.iter_mut().enumerate() {
            while comes.front().is_some_and(|&at| at <= now) {
                comes.pop_front();
                busy[c] += cost;
            }
        }
        for (i, s) in set.iter().enumerate() {
            let k = &mut kernel[i];
            let refill_late = if dense { p.late } else { r.below(p.late + 1) };
            // The timer of a spent budget. A thread that sleeps gets its new
            // budget when it wakes.
            if k.refill.is_some_and(|at| at <= now) {
                k.refill = None;
                if k.awake {
                    k.start += s.period;
                    k.deadline += s.period;
                    k.left = s.runtime;
                    if k.deadline <= now {
                        k.start = now;
                        k.deadline = now + s.deadline;
                    }
                }
            }
            // The thread wakes for its next run.
            if !k.awake && runs[i].front().is_some_and(|&(_, at)| at <= now) {
                k.awake = true;
                todo[i] = match r.below(3) {
                    0 if !dense => 1 + r.below(known(s).0),
                    _ => known(s).0,
                };
                let next = k.start + s.period;
                if k.refill.is_some() {
                    // Still waiting for the budget.
                } else if !k.used || now >= next {
                    *k = Kernel {
                        left: s.runtime,
                        deadline: now + s.deadline,
                        start: now,
                        used: true,
                        awake: true,
                        refill: None,
                    };
                } else if now >= k.deadline {
                    // Past a deadline shorter than the period: wait for the
                    // period to end.
                    k.left = 0;
                } else if k.left * s.deadline > s.runtime * (k.deadline - now) {
                    // What is left is too dense for the time left.
                    if s.deadline == s.period {
                        k.left = s.runtime;
                        k.deadline = now + s.deadline;
                        k.start = now;
                    } else {
                        k.left = s.runtime * (k.deadline - now) / s.deadline;
                    }
                }
            }
            if k.awake && k.left == 0 && k.refill.is_none() {
                let next = k.start + s.period;
                k.refill = Some(next.max(now) + refill_late);
                if k.refill == Some(now) {
                    k.refill = None;
                    k.start += s.period;
                    k.deadline += s.period;
                    k.left = s.runtime;
                }
            }
        }
        let mut chosen: Vec<usize> = (0..set.len())
            .filter(|&i| kernel[i].awake && kernel[i].left > 0 && kernel[i].refill.is_none())
            .collect();
        chosen.sort_by_key(|&i| kernel[i].deadline);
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
                kernel[i].left -= 1;
                todo[i] -= 1;
                if todo[i] == 0 {
                    let (at, _) = runs[i].pop_front().unwrap();
                    longest[i] = longest[i].max(now + 1 - at);
                    // The next run may wait already: the thread goes on.
                    if runs[i].front().is_some_and(|&(_, at)| at <= now + 1) {
                        todo[i] = known(&set[i]).0;
                    } else {
                        kernel[i].awake = false;
                        holds[c] = None;
                    }
                }
            }
        }
    }
    // One that never ended counts for as long as it has waited.
    for (seen, runs) in longest.iter_mut().zip(&runs) {
        if let Some((at, _)) = runs.front() {
            *seen = (*seen).max(length.saturating_sub(*at));
        }
    }
    longest
}

/// Bounds checked for each number of CPUs, the largest overshoot, and how
/// many responses came within a tenth of their bound. `told` is what the
/// analysis is told of the partition.
fn attack_reservations(
    seeds: std::ops::Range<u64>,
    told: impl Fn(&Partition) -> Partition,
) -> ([usize; 4], Ns, usize) {
    let (mut checked, mut over, mut near) = ([0; 4], 0, 0);
    for seed in seeds {
        let mut r = Random::new(seed);
        let p = random_partition(&mut r);
        let t = told(&p);
        let verdicts = global_edf(t.cpus, &t.set, &[t.interrupts], t.late);
        if !matches!(verdicts[0].outcome, Outcome::Bounded(_)) {
            continue;
        }
        for dense in [true, false, false] {
            let seen = simulate_reservations(&p, dense, 4_000, &mut r);
            for (v, s) in verdicts.iter().zip(seen) {
                let Outcome::Bounded(b) = v.outcome else {
                    panic!("{v:?}")
                };
                checked[p.cpus as usize] += 1;
                over = over.max(s.saturating_sub(b));
                near += usize::from(s * 10 >= b * 9);
            }
        }
    }
    (checked, over, near)
}

/// Reservations with interrupts above them on every CPU (#314), whose runs
/// come early, late and closer together than the period (#263).
#[test]
fn no_simulated_reservation_ends_after_its_bound() {
    let (checked, over, near) = attack_reservations(1..8_000, Partition::clone);
    assert_eq!(over, 0, "a response exceeded its bound by {over}");
    assert!(
        checked[1..].iter().all(|&n| n > 300),
        "bounds checked on 1, 2 and 3 CPUs: {:?}",
        &checked[1..]
    );
    assert!(near > 20, "only {near} responses came near their bound");
}

/// The attack must have power: each fact, left out, must be noticed.
#[test]
fn the_attack_on_reservations_notices_every_term_left_out() {
    type Weaken = fn(&mut Partition);
    let weaken: [(&str, Weaken); 5] = [
        ("the interrupts", |p| {
            if let Fact::Known((c, _)) = &mut p.interrupts.work {
                *c = 0;
            }
        }),
        ("the interrupts' jitter", |p| {
            if let Fact::Known((_, a)) = &mut p.interrupts.work {
                a.jitter = 0;
            }
        }),
        ("the runs' jitter", |p| {
            for s in &mut p.set {
                if let Fact::Known(a) = &mut s.arrival {
                    a.jitter = 0;
                }
            }
        }),
        ("the delay of a release", |p| {
            for s in &mut p.set {
                s.release_delay = 0;
            }
        }),
        ("a late budget", |p| p.late = 0),
    ];
    for (what, f) in weaken {
        // Some take many systems to show: stop at the first that does.
        let noticed = (0..8_000).step_by(500).any(|from| {
            let (_, over, _) = attack_reservations(from + 1..from + 501, |p| {
                let mut p = p.clone();
                f(&mut p);
                p
            });
            over > 0
        });
        assert!(noticed, "leaving out {what} went unnoticed");
    }
}
