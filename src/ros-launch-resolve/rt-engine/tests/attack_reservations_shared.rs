//! `SCHED_DEADLINE` reservations under global EDF against a simulation
//! written from how Linux behaves, on the shared generator's partitions
//! (#34, PR 2 of the plan; PR 1 is `attack_shared.rs`).
//!
//! The simulation, step by step:
//!
//! - **Constant-bandwidth server.** A thread that wakes with work keeps its
//!   server's deadline and budget only if the budget left fits the bandwidth
//!   up to that deadline (`budget <= (deadline - now) * Q / P`); else it gets
//!   a deadline `D` away and a full budget `Q`, as `update_dl_entity` does.
//!   Out of budget with work left, it is throttled until the server's next
//!   period starts, and is then refilled with its deadline a period on
//!   (`replenish_dl_entity`).
//! - **Global EDF over the CPUs.** The servers with work, by absolute
//!   deadline, take the CPUs. A running thread is not moved while it keeps
//!   one; a new one takes a free CPU.
//! - **Interrupts** run above everything, on every CPU, each CPU with its
//!   own arrivals of each interrupt (#314). An interrupted thread stalls; it
//!   is not moved to a free CPU.
//! - **A plain lock** (#320): a thread outside the reservations takes it now
//!   and then, and runs only on a CPU no reservation and no interrupt is
//!   using. A reserved thread that takes the lock at the start of its run
//!   waits while it is held. A plain mutex gives no inheritance, so nothing
//!   hurries the holder.
//! - A thread with work queued runs it on without waking again; a response
//!   is timed from the arrival.
//!
//! Not yet simulated: `late` (how late the kernel starts a run or gives a
//! budget, a host term), the fair server, migration and wakeup latency.

mod common;

use common::systems::{
    PlainLock, ResCovered, ResFeature, ReservedSystem, reservation_dimensions, reserved_system,
};
use ros_launch_rt_engine::{
    Arrival, Fact, Load, Ns, Outcome,
    cluster::{Reservation, global_edf},
    simulate::Random,
};
use std::collections::{BTreeMap, VecDeque};

fn stream(a: Arrival, dense: bool, length: Ns, r: &mut Random) -> VecDeque<Ns> {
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

struct Server {
    q: Ns,
    d: Ns,
    p: Ns,
    cost: Ns,
    budget: Ns,
    deadline: Ns,
    /// Throttled until this time.
    throttled: Option<Ns>,
    /// (arrival, release) of the runs not begun.
    pending: VecDeque<(Ns, Ns)>,
    /// The run in progress: its arrival, CPU time left, and whether it holds
    /// or waits for the lock.
    run: Option<(Ns, Ns)>,
    takes_lock: bool,
    has_lock: bool,
    cpu: Option<usize>,
}

/// The longest response of each reservation's thread over `length`.
fn simulate(
    sys: &ReservedSystem,
    with_lock: bool,
    dense: bool,
    length: Ns,
    r: &mut Random,
) -> Vec<Ns> {
    let m = sys.cpus as usize;
    let mut servers: Vec<Server> = sys
        .reservations
        .iter()
        .enumerate()
        .map(|(i, res)| {
            let (Fact::Known(cost), Fact::Known(a)) = (&res.cost, &res.arrival) else {
                unreachable!()
            };
            let pending = stream(*a, dense, length, r)
                .into_iter()
                .map(|at| {
                    let delay = if dense {
                        res.release_delay
                    } else {
                        r.below(res.release_delay + 1)
                    };
                    (at, at + delay)
                })
                .collect();
            Server {
                q: res.runtime,
                d: res.deadline,
                p: res.period,
                cost: *cost,
                budget: 0,
                deadline: 0,
                throttled: None,
                pending,
                run: None,
                takes_lock: with_lock && sys.lock.as_ref().is_some_and(|l| l.takers.contains(&i)),
                has_lock: false,
                cpu: None,
            }
        })
        .collect();
    // Interrupt work pending on each CPU, and each CPU's arrivals.
    let mut irq_left = vec![0; m];
    let mut irq_arrivals: Vec<Vec<(Ns, VecDeque<Ns>)>> = (0..m)
        .map(|_| {
            sys.interrupts
                .iter()
                .map(|l| {
                    let Fact::Known((cost, a)) = l.work else {
                        unreachable!()
                    };
                    (cost, stream(a, dense, length, r))
                })
                .collect()
        })
        .collect();
    // The lock holder: when it next wants the lock, and what it has left.
    let lock: Option<&PlainLock> = if with_lock { sys.lock.as_ref() } else { None };
    let mut holder_wants = lock.map(|l| if dense { 0 } else { r.below(l.every) });
    let mut holder_left: Ns = 0;
    let mut longest = vec![0; servers.len()];
    for now in 0..length * 3 {
        for cpu in 0..m {
            for (cost, arr) in irq_arrivals[cpu].iter_mut() {
                while arr.front().is_some_and(|&at| at <= now) {
                    arr.pop_front();
                    irq_left[cpu] += *cost;
                }
            }
        }
        if let (Some(l), Some(w)) = (lock, holder_wants)
            && w <= now
            && holder_left == 0
            && !servers.iter().any(|s| s.has_lock)
        {
            holder_left = l.hold;
            holder_wants = Some(now + l.every);
        }
        // Wake-ups, refills and run starts.
        let mut lock_taken = servers.iter().any(|s| s.has_lock) || holder_left > 0;
        for s in servers.iter_mut() {
            if let Some(until) = s.throttled
                && now >= until
            {
                s.throttled = None;
                s.deadline += s.p;
                s.budget = s.q;
            }
            if s.run.is_none() && s.pending.front().is_some_and(|&(_, rel)| rel <= now) {
                let (at, _) = s.pending.pop_front().unwrap();
                s.run = Some((at, s.cost));
                // The CBS wake-up rule, for a server that was idle.
                if s.throttled.is_none()
                    && (now >= s.deadline
                        || (s.budget as u128) * (s.p as u128)
                            > ((s.deadline - now) as u128) * (s.q as u128))
                {
                    s.deadline = now + s.d;
                    s.budget = s.q;
                }
            }
            if s.run.is_some() && s.takes_lock && !s.has_lock && !lock_taken {
                s.has_lock = true;
                lock_taken = true;
            }
        }
        // Global EDF: servers ready to run (work, budget, not waiting for the
        // lock), by deadline.
        let mut ready: Vec<usize> = (0..servers.len())
            .filter(|&i| {
                let s = &servers[i];
                s.run.is_some() && s.throttled.is_none() && (!s.takes_lock || s.has_lock)
            })
            .collect();
        ready.sort_by_key(|&i| (servers[i].deadline, i));
        let chosen: Vec<usize> = ready.iter().take(m).copied().collect();
        let mut used = vec![false; m];
        for (i, s) in servers.iter_mut().enumerate() {
            if !chosen.contains(&i) {
                s.cpu = None;
            } else if let Some(c) = s.cpu {
                used[c] = true;
            }
        }
        for &i in &chosen {
            if servers[i].cpu.is_none() {
                let c = (0..m).find(|&c| !used[c]).unwrap();
                used[c] = true;
                servers[i].cpu = Some(c);
            }
        }
        let mut free_cpu = false;
        for (cpu, busy) in used.iter().enumerate() {
            if irq_left[cpu] > 0 {
                irq_left[cpu] -= 1;
                continue;
            }
            if !busy {
                free_cpu = true;
                continue;
            }
            let s = servers.iter_mut().find(|s| s.cpu == Some(cpu)).unwrap();
            let (at, left) = s.run.as_mut().unwrap();
            let _ = at;
            *left -= 1;
            s.budget = s.budget.saturating_sub(1);
        }
        // Finish runs, throttle empty servers (done apart to keep borrows simple).
        for (i, s) in servers.iter_mut().enumerate() {
            if let Some((at, 0)) = s.run {
                longest[i] = longest[i].max(now + 1 - at);
                s.run = None;
                s.has_lock = false;
                if s.pending.front().is_some_and(|&(_, rel)| rel <= now + 1) {
                    let (at, _) = s.pending.pop_front().unwrap();
                    s.run = Some((at, s.cost));
                }
            }
            if s.run.is_some() && s.budget == 0 && s.throttled.is_none() {
                s.throttled = Some(s.deadline - s.d + s.p);
                s.cpu = None;
            }
        }
        // The holder runs on a CPU nothing above it uses.
        if holder_left > 0 && free_cpu {
            holder_left -= 1;
        }
        if now >= length
            && servers
                .iter()
                .all(|s| s.run.is_none() && s.pending.is_empty())
        {
            break;
        }
    }
    longest
}

#[derive(Debug, Default)]
struct Report {
    checked: usize,
    over: Ns,
    worst: Option<String>,
    features: BTreeMap<ResFeature, usize>,
}

fn attack(
    seeds: std::ops::Range<u64>,
    with_lock: bool,
    analyse: impl Fn(&ReservedSystem) -> Vec<Option<Ns>>,
) -> Report {
    let mut rep = Report::default();
    for seed in seeds {
        let mut r = Random::new(seed);
        let sys = reserved_system(&mut r);
        for &f in &sys.features {
            *rep.features.entry(f).or_default() += 1;
        }
        let bounds = analyse(&sys);
        if bounds.iter().all(Option::is_none) {
            continue;
        }
        for dense in [true, false, false] {
            let seen = simulate(&sys, with_lock, dense, 2_000, &mut r);
            for (i, (b, s)) in bounds.iter().zip(&seen).enumerate() {
                let Some(b) = b else { continue };
                rep.checked += 1;
                if s.saturating_sub(*b) > rep.over {
                    rep.over = s - b;
                    rep.worst = Some(format!(
                        "seed {seed}: {} took {s} against its bound {b} on {} CPU(s): {:?} \
                         interrupts {:?} lock {:?}",
                        sys.reservations[i].name,
                        sys.cpus,
                        sys.reservations,
                        sys.interrupts,
                        sys.lock
                    ));
                }
            }
        }
    }
    rep
}

fn bounds(cpus: u32, reservations: &[Reservation], interrupts: &[Load]) -> Vec<Option<Ns>> {
    global_edf(cpus, reservations, interrupts, 0)
        .iter()
        .map(|v| match v.outcome {
            Outcome::Bounded(x) => Some(x),
            _ => None,
        })
        .collect()
}

const SEEDS: std::ops::Range<u64> = 1..1200;

#[test]
fn no_simulated_reserved_response_passes_its_bound() {
    let rep = attack(SEEDS, false, |s| {
        bounds(s.cpus, &s.reservations, &s.interrupts)
    });
    assert_eq!(rep.over, 0, "{}", rep.worst.unwrap_or_default());
    assert!(rep.checked > 2_000, "only {} bounds checked", rep.checked);
}

#[test]
fn the_reservation_generator_draws_every_feature() {
    let rep = attack(SEEDS, false, |s| vec![None; s.reservations.len()]);
    let thin: Vec<String> = ResFeature::ALL
        .iter()
        .filter_map(|f| {
            let n = rep.features.get(f).copied().unwrap_or(0);
            (n < 100).then(|| format!("{f:?}: {n}"))
        })
        .collect();
    assert!(thin.is_empty(), "drawn too rarely: {thin:#?}");
}

/// Every dimension of every drawn reservation and interrupt is a drawn
/// feature, a label, or a named reason; `reservation_dimensions` takes them
/// apart exhaustively, so a new engine field stops the build.
#[test]
fn every_reservation_dimension_is_drawn_or_named() {
    let mut drawn = std::collections::BTreeSet::new();
    for seed in SEEDS {
        let sys = reserved_system(&mut Random::new(seed));
        let loads: Vec<Option<&Load>> = if sys.interrupts.is_empty() {
            vec![None]
        } else {
            sys.interrupts.iter().map(Some).collect()
        };
        for res in &sys.reservations {
            for l in &loads {
                for (what, c) in reservation_dimensions(res, *l) {
                    match c {
                        ResCovered::Drawn(f) => {
                            assert!(ResFeature::ALL.contains(&f), "{what}: {f:?}");
                            drawn.insert(what);
                        }
                        ResCovered::Label => {}
                        ResCovered::NotDrawn(why) => panic!("{what} drawn although: {why}"),
                    }
                }
            }
        }
    }
    for what in [
        "Reservation::deadline",
        "Reservation::arrival",
        "Reservation::release_delay",
        "Load::work",
        "Load::also",
    ] {
        assert!(drawn.contains(what), "{what} never drawn");
    }
}

/// The attack must have power. Interrupts left out of the analysis is the
/// analysis before #314, and must be noticed; so must a CPU more than there
/// is, and the release delay left out.
#[test]
fn the_reservation_attack_notices_a_term_left_out() {
    let rep = attack(SEEDS, false, |s| bounds(s.cpus, &s.reservations, &[]));
    assert!(
        rep.over > 0,
        "interrupts left out (before #314): not noticed"
    );
    let rep = attack(SEEDS, false, |s| {
        let res: Vec<Reservation> = s
            .reservations
            .iter()
            .map(|r| Reservation {
                release_delay: 0,
                ..r.clone()
            })
            .collect();
        bounds(s.cpus, &res, &s.interrupts)
    });
    assert!(rep.over > 0, "the release delay left out: not noticed");
    let rep = attack(SEEDS, false, |s| {
        bounds(s.cpus + 1, &s.reservations, &s.interrupts)
    });
    assert!(rep.over > 0, "a CPU more than there is: not noticed");
}

/// #320: `global_edf` has no input for a lock, so a reserved thread that
/// waits for a plain lock held below it has no bound it can trust; play_launch
/// refuses such a plan in `sched_rta` (c8ad28a1), not in the engine. Here the
/// simulation must show why: with the lock, some bound is passed.
#[test]
fn a_plain_lock_passes_a_reservations_bound_which_is_why_the_plan_refuses_it() {
    let rep = attack(SEEDS, true, |s| {
        if s.lock.is_none() {
            vec![None; s.reservations.len()]
        } else {
            bounds(s.cpus, &s.reservations, &s.interrupts)
        }
    });
    assert!(
        rep.over > 0,
        "no lock wait passed a bound: the #320 refusal shows nothing"
    );
}
