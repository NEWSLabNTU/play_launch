//! Response times on a cluster of CPUs that one scheduler shares (#0129).
//!
//! The rest of the crate analyses one CPU. A thread free to run on several, or
//! a reservation in a partition of several, needs an analysis of its own. Two
//! are here, each for the case the shared timing note (rlm
//! `docs/design/shared-timing-analysis.md` section 11.2) admits; anything else
//! is left without a bound, by name.
//!
//! **Global fixed priority** ([`global_fp`]): Linux `SCHED_FIFO` threads whose
//! CPU set is the whole cluster. Bertogna and Cirinei's response-time analysis
//! (RTSS 2007): a thread `k` is delayed only while all `m` CPUs run more
//! urgent work, so
//!
//! ```text
//! R_k = C_k + floor( (1/m) * sum over more urgent i of min(W_i(R_k), R_k - C_k + 1) )
//! W_i(L) = N_i(L) * C_i + min(C_i, L + R_i + J_i - C_i - N_i(L) * T_i)
//! N_i(L) = floor((L + R_i + J_i - C_i) / T_i)
//! ```
//!
//! `W_i(L)` is the most work `i` can do in a window of length `L`: as many whole
//! jobs as fit, the first as late as its response time allows (and its release
//! jitter, which lets the next ones come sooner). It holds only while one job of
//! a thread ends before the next is released, so a thread with
//! `R + J > T` leaves the whole cluster without a bound. Threads of equal priority
//! each count the others, so they have a bound together or not at all. Linux balances
//! `SCHED_FIFO` threads across CPUs by pushing and pulling, which only
//! approximates global scheduling: every bound carries that premise
//! ([`GLOBAL_FP_PREMISE`]).
//!
//! **Sections that cannot be preempted** ([`global_fp_with_sections`], #134).
//! The kernel can keep a CPU for up to `B` in a section that no thread
//! preempts (interrupts off, kernel paths that do not preempt). Thekkilakattil,
//! Davis, Dobrin, Punnekkat and Bertogna ("Multiprocessor Fixed Priority
//! Scheduling with Limited Preemptions", RTNS 2015) bound such blocking under
//! eager preemption, which Linux's push approximates: a thread that becomes
//! ready waits, before every CPU runs more urgent work or it runs itself, at
//! most for the sections already under way, one on each CPU, since none can
//! start while a more urgent thread waits (their Lemma 4.1). Each time it is
//! preempted it can meet that again, with one CPU fewer, the one it was on
//! (Lemma 4.3). Their Theorem 4.1, with every lower section of length `B`:
//!
//! ```text
//! R_k = C_k + floor( (1/m) * ( m * B + p_k(R_k) * (m - 1) * B
//!                              + sum over more urgent i of min(W_i(R_k), R_k - C_k + 1) ) )
//! p_k(L) = sum over the other threads at or above k's priority of eta_i(L)
//! ```
//!
//! `m * B` is their `Delta^m_i` (eq. 6) and `(m - 1) * B` their
//! `Delta^(m-1)_i` (eq. 7): the sum of the `m` (and `m - 1`) longest sections
//! that can each hold a CPU. `p_k` bounds how often `k` is preempted (their
//! eq. 1 takes `ceil(t / T_j)`; here each release counts with its jitter, a
//! timer's late setting included, as `W_i` does, and threads of equal
//! priority count too, though they do not preempt). `B = 0` is the equation
//! above. A lock is not such a section: a thread can wait for one held on
//! another CPU, which this does not bound.
//!
//! A thread released by a timer can set it late (#336, the crate's
//! documentation). From the clock's reading to the wait it is one more run of
//! `s` CPU time, delayed as above:
//!
//! ```text
//! w = s + floor( (1/m) * sum over more urgent i of min(W_i(w), w - s + 1) )
//! ```
//!
//! `w` is added to the thread's release jitter, and to its response time, which
//! counts from the timer's own time.
//!
//! **Global EDF reservations** ([`global_edf`]): `SCHED_DEADLINE` threads in a
//! root-domain partition of `m` CPUs. Each reservation (runtime `Q`, deadline
//! `D`, period `P`) is a server that the kernel schedules by earliest deadline
//! across the partition. Goossens, Funk and Baruah's test, in its density form,
//! says every server meets its deadlines when
//!
//! ```text
//! sum of densities <= m - (m - 1) * the largest density      density = Q / min(D, P)
//! ```
//!
//! A server that meets its deadlines serves a thread whose run needs at most
//! `Q` and comes at most once every `P` within `D` of its release (the
//! constant-bandwidth server's isolation, Abeni and Buttazzo 1998): a fresh run
//! finds the server idle, since the last one's deadline has passed, and gets a
//! new deadline `D` away with a full budget. So the response time is `D`.
//!
//! Interrupts run above every reservation (#314). With `I(L)` the most
//! interrupt time in a window `L` on one CPU, some CPU is interrupted for at
//! most `m * I(L)` of it, and the test's argument holds in the rest, where the
//! partition serves with all `m` CPUs. An interrupted run is not moved to an
//! idle CPU, so nothing is claimed for the other CPUs meanwhile. The test is
//!
//! ```text
//! sum of densities <= m - (m - 1) * the largest density - m * m * I(L) / L
//! ```
//!
//! for every `L` from the shortest deadline on, since a run that misses has a
//! window at least its own deadline long. The argument in full is on
//! ros-contract #146.
//!
//! **Runs closer together than the period** (#263). Let a thread's runs arrive
//! at `a_n`, at most `ceil((L + J) / T)` in a window with `T >= P`, and be
//! released up to `w` later. Give run `n` the server period that starts at
//!
//! ```text
//! s_n = max(release_n, s_(n-1) + P)  <=  a_n + w + max(0, J - (T - P))
//! ```
//!
//! By induction the kernel's own period in which run `n` ends starts no later
//! than `s_n`: a run that finds budget left of an earlier period uses it, and
//! when that is spent the thread waits for the next period, which starts at
//! `s_n` at the latest and has budget for a whole run. So the run ends by
//! `s_n + D`. That wait exists only where two runs can be released less than
//! `P` apart, and the kernel can end it up to `late` after the period starts:
//!
//! ```text
//! R = D + w + max(0, J - (T - P))  [ + late, where J + w > T - P ]
//! ```
//!
//! A period whose budget comes `late` has less time for the same work. The
//! test pays for it with `n * largest density * late / L`: that much more work
//! can be left at the start of the window, for each of the `n` reservations.
//!
//! **A timer of a reserved thread** ([`Reservation::set_late`], #336). The time
//! from the clock's reading to the wait is part of a run, so it is spent in the
//! reservation. Where no two runs can be released less than `P` apart, each run
//! has a server period of its own and ends within `D` of its release, and so
//! does that section: the timer is at most `D` late. This holds with that
//! delay itself counted, by induction from the first run, where
//!
//! ```text
//! J + late + (D + late) <= T - P
//! ```
//!
//! Else the budget can run out inside the section. The clock was read in a
//! server period, the next one starts within `P + late` of it with budget for
//! what is left, and that ends by its deadline: at most `P + D + 2 * late`. One
//! more budget is enough where the section fits the runtime. It does as a part of
//! a run, whose cost has to, and [`Reservation::set_late`] refuses one stated
//! longer. Nothing else of the thread spends that budget: its next run waits for
//! the timer that is still being set.
//!
//! **A message for a reserved thread** ([`hand_over`], #263). Only a node's
//! first thread is reserved. The middleware's thread that receives its messages
//! has a fixed priority, below every reservation, so the message waits first.
//! While it waits, at each instant either
//!
//! - some CPU serves an interrupt: at most `m * I(L)` of a window `L`;
//! - or a middleware thread runs, this message's own handling included: at
//!   most `m * M(L)`, with `M(L)` what they take of one CPU;
//! - or all `m` CPUs run other work above the receiving thread, `S(L)` in all:
//!   at most `S(L) / m`.
//!
//! So the hand-over ends within the least `L` with
//!
//! ```text
//! L = late + m * I(L) + m * M(L) + S(L) / m
//! ```
//!
//! and is a release delay of the reservation, which adds its own wake-up.
//!
//! Missing is not zero here either: a fact left out gives
//! [`Outcome::Unbounded`] naming it.

use crate::{Arrival, Fact, HORIZON, Load, Ns, Outcome, STEPS, least_demand};
use serde::Serialize;

/// What every bound of [`global_fp`] rests on.
pub const GLOBAL_FP_PREMISE: &str = "Linux places SCHED_FIFO threads on the CPUs of their set as \
     global fixed-priority scheduling with eager preemption would, and no section the kernel \
     keeps a CPU in is longer than stated; its push and pull balancing only approximates that \
     (#407)";

/// What every bound of [`global_edf`] rests on.
pub const GLOBAL_EDF_PREMISE: &str = "the kernel schedules SCHED_DEADLINE threads of a root domain \
     by earliest deadline across its CPUs, each throttled to its runtime per period";

/// A thread scheduled by fixed priority on any CPU of the cluster.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Task {
    pub name: String,
    /// Larger is more urgent. Equal ones delay each other.
    pub priority: i32,
    /// The most CPU time one run takes.
    pub cost: Fact<Ns>,
    pub arrival: Fact<Arrival>,
    /// Where a timer releases it: the most CPU time from the executor's reading
    /// of the clock to its wait (#336), or 0 where it waits until a point in
    /// time.
    pub section: Option<Fact<Ns>>,
}

/// A `SCHED_DEADLINE` reservation and the thread it serves.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Reservation {
    pub name: String,
    pub runtime: Ns,
    pub deadline: Ns,
    pub period: Ns,
    /// The most CPU time one run of the thread takes.
    pub cost: Fact<Ns>,
    /// How often what releases the thread comes. A response is timed from it.
    pub arrival: Fact<Arrival>,
    /// How long after that the thread can be released at the latest.
    pub release_delay: Ns,
}

impl Reservation {
    /// How late the thread can set the timer that releases it, where the kernel
    /// starts a run or gives a budget up to `late` after its time (#336).
    /// `section` is the CPU time from reading the clock to the wait, where it is
    /// stated. `None` where that is longer than the runtime, which could take
    /// budgets without end, or where how often the thread runs is missing.
    pub fn set_late(&self, section: Option<Ns>, late: Ns) -> Option<Ns> {
        if section.is_some_and(|s| s > self.runtime) {
            return None;
        }
        let Fact::Known(a) = self.arrival else {
            return None;
        };
        let own = self.deadline.saturating_add(late);
        let apart = a.jitter.saturating_add(late).saturating_add(own)
            <= a.period.saturating_sub(self.period);
        Some(if apart {
            own
        } else {
            self.period.saturating_add(own).saturating_add(late)
        })
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Verdict {
    pub name: String,
    pub outcome: Outcome,
    /// What the bound rests on besides the facts given.
    pub premises: Vec<String>,
}

/// The facts of `task`, or what is missing.
fn facts(task: &Task) -> Result<(Ns, Arrival), Vec<String>> {
    let mut missing = Vec::new();
    let cost = match &task.cost {
        Fact::Known(c) => Some(*c),
        Fact::Missing(m) => {
            missing.push(m.clone());
            None
        }
    };
    let arrival = match &task.arrival {
        Fact::Known(a) if a.period > 0 => Some(*a),
        Fact::Known(_) => {
            missing.push(format!("a period for {}", task.name));
            None
        }
        Fact::Missing(m) => {
            missing.push(m.clone());
            None
        }
    };
    if let Some(Fact::Missing(m)) = &task.section {
        missing.push(m.clone());
    }
    match (cost, arrival) {
        (Some(c), Some(a)) if missing.is_empty() => Ok((c, a)),
        _ => Err(missing),
    }
}

/// The most work `(cost, arrival)` with response time `response` does in a
/// window of length `window`.
fn workload(cost: Ns, a: Arrival, response: Ns, window: Ns) -> Option<Ns> {
    let reach = window
        .checked_add(response)?
        .checked_add(a.jitter)?
        .saturating_sub(cost);
    let jobs = reach / a.period;
    let rest = reach - jobs * a.period;
    jobs.checked_mul(cost)?.checked_add(cost.min(rest))
}

/// Response times of threads scheduled by fixed priority on `cpus` CPUs.
pub fn global_fp(cpus: u32, tasks: &[Task]) -> Vec<Verdict> {
    global_fp_with_sections(cpus, tasks, 0)
}

/// [`global_fp`], where the kernel can hold each CPU for up to `sections` in
/// a section no thread preempts (#134; the module documentation).
pub fn global_fp_with_sections(cpus: u32, tasks: &[Task], sections: Ns) -> Vec<Verdict> {
    global_fp_weakened(cpus, tasks, sections, Weaken::Nothing)
}

/// A term of the sections' blocking left out or cut, for the tests that show
/// a simulation notices it (negative controls, #134). Not for analysis.
#[doc(hidden)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Weaken {
    /// The analysis as it is.
    Nothing,
    /// No `m * B` as the thread becomes ready.
    NoReadySections,
    /// Half the preemptions, rounded down.
    HalfPreemptions,
    /// `(m - 2) * B` a preemption instead of `(m - 1) * B`.
    OneSectionFewerPerPreemption,
}

/// [`global_fp_with_sections`] with a term weakened: negative controls only.
#[doc(hidden)]
pub fn global_fp_weakened(cpus: u32, tasks: &[Task], sections: Ns, weaken: Weaken) -> Vec<Verdict> {
    let verdict = |t: &Task, outcome| Verdict {
        name: t.name.clone(),
        outcome,
        premises: vec![GLOBAL_FP_PREMISE.into()],
    };
    if cpus == 0 {
        return tasks
            .iter()
            .map(|t| {
                verdict(
                    t,
                    Outcome::Unbounded {
                        missing: vec!["the CPUs of the cluster".into()],
                        known: None,
                    },
                )
            })
            .collect();
    }
    let m = u64::from(cpus);
    // Most urgent first: a thread's bound needs those of the threads above it.
    let mut order: Vec<usize> = (0..tasks.len()).collect();
    order.sort_by_key(|&i| std::cmp::Reverse(tasks[i].priority));
    let mut response: Vec<Option<Result<Ns, Outcome>>> = vec![None; tasks.len()];
    // How late each thread can set its timer.
    let mut set_late: Vec<Ns> = vec![0; tasks.len()];
    for &k in &order {
        let t = &tasks[k];
        let mut missing = Vec::new();
        let own = facts(t);
        if let Err(m) = &own {
            missing.extend(m.iter().cloned());
        }
        // Every other thread at this priority or above.
        let mut above: Vec<(Ns, Arrival, Ns)> = Vec::new();
        let mut unbounded_above = false;
        for (i, other) in tasks.iter().enumerate() {
            if i == k || other.priority < t.priority {
                continue;
            }
            match facts(other) {
                Err(m) => missing.extend(m),
                Ok((c, mut a)) => match &response[i] {
                    Some(Ok(r)) => {
                        a.jitter = a.jitter.saturating_add(set_late[i]);
                        above.push((c, a, *r));
                    }
                    // Equal priority: not yet analysed. Its run ends within
                    // its period less its jitter and how late it sets its
                    // timer, else nothing at this priority is bounded (the
                    // pass below). So it sets its timer at most
                    // `T - J - C` late (#336): that counts as jitter in its
                    // releases, which the sections' term counts (#134). Its
                    // work in a window, which reads `R + J`, is the same
                    // either way: `T`.
                    None => {
                        let late = match &other.section {
                            Some(Fact::Known(s)) if *s > 0 => {
                                a.period.saturating_sub(a.jitter).saturating_sub(c)
                            }
                            _ => 0,
                        };
                        a.jitter = a.jitter.saturating_add(late);
                        above.push((c, a, a.period.saturating_sub(a.jitter)))
                    }
                    Some(Err(_)) => unbounded_above = true,
                },
            }
        }
        let outcome = match own {
            _ if unbounded_above => Outcome::Unbounded {
                missing: vec![unbounded_at_or_above(&t.name)],
                known: None,
            },
            Err(_) => Outcome::Unbounded {
                missing: dedup(missing),
                known: None,
            },
            Ok(_) if !missing.is_empty() => Outcome::Unbounded {
                missing: dedup(missing),
                known: None,
            },
            Ok((c, mut a)) => {
                let late = match &t.section {
                    // `facts` named a missing one.
                    None | Some(Fact::Missing(_)) => Ok(0),
                    Some(Fact::Known(0)) => Ok(0),
                    Some(Fact::Known(s)) => {
                        // Later than its period less its jitter, the thread has
                        // no bound anyway.
                        match solve(m, *s, a, &above, sections, weaken) {
                            Outcome::Bounded(w) => Ok(w),
                            o => Err(o),
                        }
                    }
                };
                match late {
                    Ok(w) => {
                        set_late[k] = w;
                        a.jitter = a.jitter.saturating_add(w);
                        solve(m, c, a, &above, sections, weaken)
                    }
                    Err(o) => o,
                }
            }
        };
        response[k] = Some(match &outcome {
            Outcome::Bounded(r) => Ok(*r),
            o => Err(o.clone()),
        });
    }
    // An equal-priority thread not yet analysed was taken to end within its
    // period less its jitter. `solve` bounds none past that, so it holds where
    // every one of them got a bound. Where one did not, no bound that rests on it
    // stands. What is less urgent has none already.
    let failed: Vec<i32> = tasks
        .iter()
        .zip(&response)
        .filter(|(_, r)| matches!(r, Some(Err(_))))
        .map(|(t, _)| t.priority)
        .collect();
    for (t, r) in tasks.iter().zip(&mut response) {
        if let Some(Ok(known)) = r
            && failed.contains(&t.priority)
        {
            *r = Some(Err(Outcome::Unbounded {
                missing: vec![unbounded_at_or_above(&t.name)],
                known: Some(*known),
            }));
        }
    }
    tasks
        .iter()
        .zip(response)
        .zip(set_late)
        .map(|((t, r), late)| {
            verdict(
                t,
                match r {
                    Some(Ok(r)) => Outcome::Bounded(r.saturating_add(late)),
                    Some(Err(o)) => o,
                    None => unreachable!("every task is analysed"),
                },
            )
        })
        .collect()
}

fn unbounded_at_or_above(name: &str) -> String {
    format!("a response time for every thread at or above {name}'s priority")
}

/// The least fixed point for one thread, or none within its period.
fn solve(
    m: u64,
    cost: Ns,
    a: Arrival,
    above: &[(Ns, Arrival, Ns)],
    section: Ns,
    weaken: Weaken,
) -> Outcome {
    let limit = a.period.saturating_sub(a.jitter).min(HORIZON);
    // Work that takes every CPU leaves none for one more run. The comparison
    // errs towards no bound.
    let load: f64 = above
        .iter()
        .map(|(c, a, _)| *c as f64 / a.period as f64)
        .sum();
    if load >= m as f64 * (1.0 - 1e-12) {
        return Outcome::Overloaded;
    }
    let mut r = cost;
    let mut steps = 0u32;
    loop {
        // A backstop, and never a bound, as in the search for a window.
        steps += 1;
        if r > limit || steps > STEPS {
            return Outcome::Unbounded {
                missing: vec![
                    "a response time within the period less the jitter, which global analysis \
                     needs"
                        .into(),
                ],
                known: Some(r),
            };
        }
        // Sections no thread preempts (#134; Thekkilakattil et al., RTNS
        // 2015, Theorem 4.1): `m` of them as it becomes ready, `m - 1` each
        // time it is preempted, at most once per release above it.
        let preempted: Ns = above
            .iter()
            .map(|(_, ai, _)| ai.eta(r).unwrap_or(Ns::MAX))
            .fold(0, Ns::saturating_add);
        let (ready, preempted, per) = match weaken {
            Weaken::Nothing => (m, preempted, m - 1),
            Weaken::NoReadySections => (0, preempted, m - 1),
            Weaken::HalfPreemptions => (m, preempted / 2, m - 1),
            Weaken::OneSectionFewerPerPreemption => (m, preempted, m.saturating_sub(2)),
        };
        let mut sum: Ns = section
            .saturating_mul(ready)
            .saturating_add(preempted.saturating_mul(section.saturating_mul(per)));
        let mut work = Vec::with_capacity(above.len());
        for &(c, ai, ri) in above {
            let Some(w) = workload(c, ai, ri, r) else {
                return Outcome::Overloaded;
            };
            sum = sum.saturating_add(w.min(r - cost + 1));
            work.push(w);
        }
        let next = cost + sum / m;
        if next == r {
            return Outcome::Bounded(r);
        }
        // While `m` threads have more work than the cap, the sum passes any `r`,
        // by as little as one unit a round (#387). None of them has less in a
        // longer window, so the answer is past the least of the `m` largest.
        // The sections' term only adds to the sum, so that still holds.
        work.sort_unstable_by(|a, b| b.cmp(a));
        let past = work
            .get(m as usize - 1)
            .map_or(0, |w| cost.saturating_add(*w));
        r = next.max(past);
    }
}

fn dedup(mut v: Vec<String>) -> Vec<String> {
    v.sort();
    v.dedup();
    v
}

/// The longest from a message's arrival until a middleware thread has handed
/// it to its node's reserved thread, in a partition of `cpus` CPUs.
///
/// `interrupts` and `middleware` are what each CPU can spend on them, `above`
/// what the whole partition can on other work above the receiving thread,
/// `late` how long after the arrival the kernel can start that thread.
/// `Err`: what is missing.
pub fn hand_over(
    cpus: u32,
    interrupts: &[Load],
    middleware: &[Load],
    above: &[Load],
    late: Ns,
) -> Result<Ns, Vec<String>> {
    type Work = Vec<Vec<(Ns, Arrival)>>;
    let mut missing = Vec::new();
    let mut known = |loads: &[Load]| -> Work {
        loads
            .iter()
            .filter_map(|l| match &l.work {
                Fact::Known(w) => Some(std::iter::once(*w).chain(l.also.iter().copied()).collect()),
                Fact::Missing(what) => {
                    missing.push(what.clone());
                    None
                }
            })
            .collect()
    };
    let (interrupts, middleware, above) = (known(interrupts), known(middleware), known(above));
    if cpus == 0 {
        missing.push("the CPUs of the reservation partition".to_string());
    }
    if !missing.is_empty() {
        return Err(dedup(missing));
    }
    let too_much = || {
        vec![
            "room for the middleware's receiving threads below the reservations: the work above \
             them can fill the partition"
                .to_string(),
        ]
    };
    let work = |loads: &Work, window: Ns| -> Option<Ns> {
        loads
            .iter()
            .map(|pairs| least_demand(pairs, window))
            .try_fold(0, |sum: Ns, d| sum.checked_add(d?))
    };
    let m = Ns::from(cpus);
    let mut window = 1;
    loop {
        let next = (|| {
            let each = work(&interrupts, window)?.checked_add(work(&middleware, window)?)?;
            late.checked_add(m.checked_mul(each)?)?
                .checked_add(work(&above, window)?.div_ceil(m))
        })()
        .ok_or_else(too_much)?;
        if next <= window {
            return Ok(next);
        }
        if next > HORIZON {
            return Err(too_much());
        }
        window = next;
    }
}

/// The largest share of a window of at least `shortest` that work with these
/// pairs `(cost, arrival)` takes, each pair a bound on the same work.
/// `None` where one pair has no period.
///
/// `eta(L) * C / L` falls between two releases and jumps at each, and each
/// jump's peak is below the one before, so the first two candidates are the
/// largest: the shortest window, and the one just past the next release.
fn largest_share(pairs: &[(Ns, Arrival)], shortest: Ns) -> Option<f64> {
    let shortest = shortest.max(1);
    pairs
        .iter()
        .map(|(cost, a)| {
            let n = a.eta(shortest)?;
            let next = n.checked_mul(a.period)?.saturating_sub(a.jitter).max(1);
            let share = |n: u64, window: Ns| n as f64 * *cost as f64 / window as f64;
            Some(share(n, shortest).max(share(n + 1, next)))
        })
        .try_fold(f64::INFINITY, |least, s| Some(least.min(s?)))
}

/// Response times of `SCHED_DEADLINE` threads in a partition of `cpus` CPUs,
/// each of which `interrupts` delay as stated for one CPU. `late`: how long
/// after its time the kernel can start a run or give a reservation its budget.
pub fn global_edf(
    cpus: u32,
    reservations: &[Reservation],
    interrupts: &[Load],
    late: Ns,
) -> Vec<Verdict> {
    let m = cpus as f64;
    let density = |r: &Reservation| r.runtime as f64 / r.deadline.min(r.period).max(1) as f64;
    let total: f64 = reservations.iter().map(density).sum();
    let largest = reservations.iter().map(density).fold(0.0, f64::max);
    let shortest = reservations
        .iter()
        .map(|r| r.deadline.min(r.period))
        .min()
        .unwrap_or(0);
    let mut unknown = Vec::new();
    let mut interrupted = 0.0;
    for l in interrupts {
        match &l.work {
            Fact::Missing(what) => unknown.push(what.clone()),
            Fact::Known(w) => {
                let pairs: Vec<_> = std::iter::once(*w).chain(l.also.iter().copied()).collect();
                match largest_share(&pairs, shortest) {
                    Some(share) => interrupted += share,
                    None => unknown.push(format!("a period for {}", l.name)),
                }
            }
        }
    }
    let delayed = reservations.len() as f64 * largest * late as f64 / shortest.max(1) as f64;
    let served = m - (m - 1.0) * largest - m * m * interrupted - delayed;
    let schedulable = cpus > 0 && total <= served + 1e-12;
    reservations
        .iter()
        .map(|r| {
            let mut missing = unknown.clone();
            if cpus == 0 {
                missing.push("the CPUs of the reservation partition".to_string());
            } else if !schedulable {
                missing.push(format!(
                    "reservations the partition can serve: their densities add up to {total:.3} \
                     on {cpus} CPU(s), above {:.3}{}, so a server may miss its deadline",
                    served.max(0.0),
                    if interrupted > 0.0 {
                        format!(
                            " (interrupts take up to {:.1}% of a CPU in a window of the \
                             shortest deadline)",
                            interrupted * 100.0
                        )
                    } else {
                        String::new()
                    }
                ));
            }
            if r.deadline > r.period || r.runtime > r.deadline {
                missing.push(format!(
                    "a reservation for {} with runtime <= deadline <= period",
                    r.name
                ));
            }
            match &r.cost {
                Fact::Known(c) if *c > r.runtime => missing.push(format!(
                    "a runtime for {} of at least one run's {c} ns, else a run is throttled",
                    r.name
                )),
                Fact::Known(_) => {}
                Fact::Missing(m) => missing.push(m.clone()),
            }
            let mut response = r.deadline.saturating_add(r.release_delay);
            match &r.arrival {
                Fact::Known(a) if a.period < r.period => missing.push(format!(
                    "a reservation period for {} of at most {} ns, how often it runs: with {} ns \
                     its runs pile up",
                    r.name, a.period, r.period
                )),
                Fact::Known(a) => {
                    let spare = a.period - r.period;
                    response = response.saturating_add(a.jitter.saturating_sub(spare));
                    if a.jitter.saturating_add(r.release_delay) > spare {
                        response = response.saturating_add(late);
                    }
                }
                Fact::Missing(m) => missing.push(m.clone()),
            }
            Verdict {
                name: r.name.clone(),
                outcome: if missing.is_empty() {
                    Outcome::Bounded(response)
                } else {
                    Outcome::Unbounded {
                        missing,
                        known: None,
                    }
                },
                premises: vec![GLOBAL_EDF_PREMISE.into()],
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// #134: sections no thread preempts, on two CPUs, worked by hand. `hi`
    /// alone: `r = 2 + (2 * 1 + 0) / 2 = 3`. `k`: at `r = 3`, one release of
    /// `hi`, so the sections give `2 * 1 + 1 * 1 * 1 = 3` and `hi` its cap of 1:
    /// `r = 3 + 4 / 2 = 5`; at `r = 5`, again one release, `hi` does 2:
    /// `5 = 3 + (3 + 2) / 2`. Without them both are their cost alone.
    /// #134 review: an equal not yet analysed sets its timer up to
    /// `T - J - C` late, which counts in how often it preempts. 2 CPUs,
    /// sections of 2; `a` (5 every 10) is analysed before `b` (1 every 20).
    /// With `b`'s timer section `b` comes with jitter 19: at `r = 5`
    /// `p = ceil(24 / 20) = 2`, `r = 5 + (4 + 4 + 1) / 2 = 9`; at 9, `b`'s
    /// work is 2, so `r = 5 + (4 + 4 + 2) / 2 = 10`, and 10 settles. Without
    /// it, `p` stays 1 and `a` settles at 9.
    #[test]
    fn an_equal_not_yet_analysed_counts_its_late_timer_in_the_preemptions() {
        let task = |name: &str, cost, period, section| Task {
            name: name.into(),
            priority: 1,
            cost: Fact::Known(cost),
            arrival: Fact::Known(Arrival { period, jitter: 0 }),
            section,
        };
        let a = |b_section| match &global_fp_with_sections(
            2,
            &[task("a", 5, 10, None), task("b", 1, 20, b_section)],
            2,
        )[0]
        .outcome
        {
            Outcome::Bounded(r) => *r,
            o => panic!("{o:?}"),
        };
        assert_eq!(a(Some(Fact::Known(1))), 10);
        assert_eq!(a(None), 9);
    }

    #[test]
    fn sections_no_thread_preempts_count_m_as_it_waits_and_m_minus_1_per_preemption() {
        let task = |name: &str, priority, cost, period| Task {
            name: name.into(),
            priority,
            cost: Fact::Known(cost),
            arrival: Fact::Known(Arrival { period, jitter: 0 }),
            section: None,
        };
        let tasks = [task("hi", 1, 2, 10), task("k", 0, 3, 20)];
        let of = |v: &[Verdict]| -> Vec<Outcome> { v.iter().map(|v| v.outcome.clone()).collect() };
        assert_eq!(
            of(&global_fp_with_sections(2, &tasks, 1)),
            [Outcome::Bounded(3), Outcome::Bounded(5)]
        );
        assert_eq!(
            of(&global_fp(2, &tasks)),
            [Outcome::Bounded(2), Outcome::Bounded(3)]
        );
    }

    fn task(name: &str, priority: i32, cost: Ns, period: Ns) -> Task {
        Task {
            name: name.into(),
            priority,
            cost: Fact::Known(cost),
            arrival: Fact::Known(Arrival { period, jitter: 0 }),
            section: None,
        }
    }

    fn bounds(v: &[Verdict]) -> Vec<Option<Ns>> {
        v.iter()
            .map(|v| match v.outcome {
                Outcome::Bounded(r) => Some(r),
                _ => None,
            })
            .collect()
    }

    /// On one CPU the analysis is plain fixed priority, if pessimistic by one
    /// unit per interferer (`R - C + 1`): 1, then 2 + 1, then 3 + 1 + 2.
    #[test]
    fn one_cpu() {
        let v = global_fp(
            1,
            &[task("a", 3, 1, 4), task("b", 2, 2, 6), task("c", 1, 3, 12)],
        );
        assert_eq!(bounds(&v), [Some(1), Some(3), Some(10)]);
    }

    /// Two CPUs serve the two most urgent at once; the third waits only while
    /// both are busy. a, b: their own cost. c: 3 + floor((1 + 2) / 2) = 4,
    /// then 3 + floor((min(2,2) + min(4,2)) / 2) = 5, then 3 + floor((2+3)/2) = 5.
    #[test]
    fn two_cpus() {
        let v = global_fp(
            2,
            &[task("a", 3, 1, 4), task("b", 2, 2, 6), task("c", 1, 3, 12)],
        );
        assert_eq!(bounds(&v)[..2], [Some(1), Some(2)]);
        let c = bounds(&v)[2].unwrap();
        assert!((3..=6).contains(&c), "{c}");
        assert!(v.iter().all(|v| v.premises == [GLOBAL_FP_PREMISE]));
    }

    /// `c` was analysed as if `d` and `e`, of its priority, end within their
    /// periods. They do not: `c` got 24 and takes 115 in a simulation.
    #[test]
    fn a_thread_beside_an_equal_one_without_a_bound_has_none() {
        let v = global_fp(
            3,
            &[
                task("a", 1, 13, 24),
                task("b", 1, 17, 23),
                task("c", 0, 1, 25),
                task("d", 0, 4, 7),
                task("e", 0, 8, 8),
            ],
        );
        assert_eq!(bounds(&v), [Some(13), Some(17), None, None, None]);
        assert!(matches!(&v[2].outcome, Outcome::Unbounded { missing, .. }
            if missing[0].contains("at or above c's priority")));
    }

    /// #387: `b` fills the CPU, so nothing beside it has a bound. The search went
    /// up by one nanosecond a round, to a minute for a timer's section.
    #[test]
    fn a_cpu_that_an_equal_thread_fills_is_no_long_search() {
        const MS: Ns = 1_000_000;
        let timed = |name: &str, cost, period, section| Task {
            section: Some(Fact::Known(section)),
            ..task(name, 1, cost, period)
        };
        let began = std::time::Instant::now();
        let v = global_fp(
            1,
            &[
                timed("a", MS, 11 * MS, MS),
                timed("b", 20 * MS, 20 * MS, 2 * MS),
            ],
        );
        assert_eq!(bounds(&v), [None, None]);
        // And one that has a bound, beside one that takes nearly all.
        let v = global_fp(
            1,
            &[
                task("a", 2, 90 * MS, 100 * MS),
                task("b", 1, MS, 1_000 * MS),
            ],
        );
        assert_eq!(bounds(&v), [Some(90 * MS), Some(91 * MS)]);
        assert!(began.elapsed().as_secs() < 2, "{:?}", began.elapsed());
    }

    #[test]
    fn a_missing_fact_is_named_above_and_below() {
        let mut t = vec![task("a", 3, 1, 4), task("b", 1, 2, 6)];
        t[0].cost = Fact::Missing("a's cost".into());
        let v = global_fp(2, &t);
        for v in &v {
            let Outcome::Unbounded { missing, .. } = &v.outcome else {
                panic!("{v:?}")
            };
            assert!(missing.iter().any(|m| m == "a's cost"), "{missing:?}");
        }
    }

    /// More work than the cluster has: no bound for the least urgent.
    #[test]
    fn an_overloaded_cluster_leaves_no_bound() {
        let v = global_fp(
            2,
            &[
                task("a", 3, 9, 10),
                task("b", 2, 9, 10),
                task("c", 1, 5, 10),
            ],
        );
        assert_eq!(bounds(&v)[..2], [Some(9), Some(9)]);
        assert_eq!(bounds(&v)[2], None);
    }

    /// A response time exactly at the period still bounds: b is 2, then 3,
    /// then 4 = its period, where a's second run no longer fits.
    #[test]
    fn a_response_at_the_period_is_a_bound() {
        let v = global_fp(1, &[task("a", 2, 2, 4), task("b", 1, 2, 4)]);
        assert_eq!(bounds(&v), [Some(2), Some(4)]);
    }

    /// One step can carry the search past the period (b: 5, 7, then 11): no
    /// bound, though a later fixed point exists past it.
    #[test]
    fn a_search_that_passes_the_period_has_no_bound() {
        let v = global_fp(
            1,
            &[
                task("a1", 3, 4, 10),
                task("a2", 2, 4, 10),
                task("b", 1, 5, 10),
            ],
        );
        assert_eq!(bounds(&v), [Some(4), Some(8), None]);
    }

    /// A more urgent thread without a bound leaves none below it, and a
    /// period of 0 is named, not divided by.
    #[test]
    fn no_bound_above_is_no_bound_below() {
        let v = global_fp(
            1,
            &[
                task("a", 3, 9, 10),
                task("b", 2, 5, 10),
                task("c", 1, 1, 1_000),
            ],
        );
        assert_eq!(bounds(&v), [Some(9), None, None]);
        let Outcome::Unbounded { missing, .. } = &v[2].outcome else {
            panic!()
        };
        assert!(
            missing[0].contains("every thread at or above c's priority"),
            "{missing:?}"
        );
        let v = global_fp(1, &[task("z", 1, 1, 0)]);
        let Outcome::Unbounded { missing, .. } = &v[0].outcome else {
            panic!()
        };
        assert_eq!(missing, &["a period for z"]);
    }

    fn res(name: &str, runtime: Ns, deadline: Ns, period: Ns) -> Reservation {
        Reservation {
            name: name.into(),
            runtime,
            deadline,
            period,
            cost: Fact::Known(runtime),
            arrival: Fact::Known(Arrival { period, jitter: 0 }),
            release_delay: 0,
        }
    }

    /// GFB on two CPUs: densities 0.5 + 0.5 + 0.4 = 1.4 <= 2 - 0.5 = 1.5, so
    /// every run ends within its deadline. A fourth at 0.3 makes 1.7: no bound.
    #[test]
    fn reservations_that_fit_end_by_their_deadline() {
        let set = [res("a", 5, 10, 10), res("b", 4, 8, 20), res("c", 4, 10, 10)];
        assert_eq!(
            bounds(&global_edf(2, &set, &[], 0)),
            [Some(10), Some(8), Some(10)]
        );
        let mut more = set.to_vec();
        more.push(res("d", 3, 10, 10));
        assert!(
            bounds(&global_edf(2, &more, &[], 0))
                .iter()
                .all(Option::is_none)
        );
    }

    /// On three CPUs the test is 3 - 2 x the largest density: four servers at
    /// 0.45 add up to 1.8, below 2.1, so they fit.
    #[test]
    fn the_density_test_weighs_the_largest_by_the_cpus_less_one() {
        let set: Vec<Reservation> = (0..4).map(|i| res(&format!("r{i}"), 9, 20, 20)).collect();
        assert!(
            bounds(&global_edf(3, &set, &[], 0))
                .iter()
                .all(|b| *b == Some(20))
        );
        // A fifth makes 2.25: none.
        let mut more = set.clone();
        more.push(res("r4", 9, 20, 20));
        assert!(
            bounds(&global_edf(3, &more, &[], 0))
                .iter()
                .all(Option::is_none)
        );
    }

    /// A reservation must have runtime <= deadline <= period; equal is one.
    #[test]
    fn a_reservation_out_of_order_has_no_bound() {
        assert_eq!(
            bounds(&global_edf(1, &[res("a", 5, 5, 5)], &[], 0)),
            [Some(5)]
        );
        assert_eq!(
            bounds(&global_edf(4, &[res("a", 2, 11, 10)], &[], 0)),
            [None]
        );
        let mut r = res("a", 6, 5, 10);
        r.cost = Fact::Known(5);
        assert_eq!(bounds(&global_edf(4, &[r], &[], 0)), [None]);
    }

    #[test]
    fn a_run_longer_than_its_runtime_or_too_frequent_has_no_bound() {
        let mut r = res("a", 5, 10, 10);
        r.cost = Fact::Known(6);
        assert_eq!(bounds(&global_edf(1, &[r], &[], 0)), [None]);
        let mut r = res("a", 5, 10, 10);
        r.arrival = Fact::Known(Arrival {
            period: 9,
            jitter: 0,
        });
        assert_eq!(bounds(&global_edf(1, &[r], &[], 0)), [None]);
        assert_eq!(
            bounds(&global_edf(0, &[res("a", 1, 10, 10)], &[], 0)),
            [None]
        );
    }

    fn interrupts(pairs: &[(Ns, Ns, Ns)]) -> Load {
        let pair = |&(cost, period, jitter): &(Ns, Ns, Ns)| (cost, Arrival { period, jitter });
        Load {
            name: "interrupts".into(),
            above: None,
            work: Fact::Known(pair(&pairs[0])),
            also: pairs[1..].iter().map(pair).collect(),
        }
    }

    /// #314: one server of 5 in 10 leaves half of one CPU. An interrupt of 1
    /// every 10 with jitter 9 takes at most 3 in just over 11, and fits; one
    /// of 3 comes twice in 10, 0.6 of it, and does not. On two CPUs its time
    /// counts four times: 0.5 <= 2 - 0.5 - 4 x 0.2 holds, with 0.3 it does not.
    #[test]
    fn interrupts_take_from_what_the_partition_serves() {
        let set = [res("a", 5, 10, 10)];
        let on =
            |cpus, pairs: &[(Ns, Ns, Ns)]| bounds(&global_edf(cpus, &set, &[interrupts(pairs)], 0));
        assert_eq!(on(1, &[(1, 10, 9)]), [Some(10)]);
        assert_eq!(on(1, &[(3, 10, 9)]), [None]);
        assert_eq!(on(2, &[(2, 20, 0)]), [Some(10)]);
        assert_eq!(on(2, &[(3, 20, 0)]), [None]);
        // The least of two pairs that bound the same work.
        assert_eq!(on(1, &[(3, 10, 9), (1, 10, 9)]), [Some(10)]);
        // Two loads add up: 0.2 + 0.4 > 0.5.
        let two = [interrupts(&[(1, 10, 9)]), interrupts(&[(2, 10, 9)])];
        assert_eq!(bounds(&global_edf(1, &set, &two, 0)), [None]);
    }

    /// The largest share is not always in the shortest window: 10 holds one
    /// release of 4 every 11 with no jitter (0.4), a window just past 11 two
    /// (0.73).
    #[test]
    fn a_window_past_the_next_release_can_hold_the_larger_share() {
        let l = interrupts(&[(4, 11, 0)]);
        assert_eq!(
            bounds(&global_edf(
                1,
                &[res("a", 5, 10, 10)],
                std::slice::from_ref(&l),
                0
            )),
            [None]
        );
        assert_eq!(
            bounds(&global_edf(1, &[res("a", 2, 10, 10)], &[l], 0)),
            [Some(10)]
        );
    }

    #[test]
    fn interrupts_not_stated_leave_no_bound_and_are_named() {
        let mut l = interrupts(&[(1, 10, 0)]);
        l.work = Fact::Missing("interrupt time".into());
        let v = global_edf(2, &[res("a", 1, 10, 10)], &[l, interrupts(&[(1, 0, 0)])], 0);
        let Outcome::Unbounded { missing, .. } = &v[0].outcome else {
            panic!("{v:?}")
        };
        assert_eq!(missing, &["interrupt time", "a period for interrupts"]);
    }

    /// #263: runs that can come closer together than the period, or late.
    #[test]
    fn a_run_that_comes_early_or_late_ends_that_much_after_the_deadline() {
        let on = |period, jitter, release_delay, late| {
            let mut r = res("a", 5, 10, 20);
            r.arrival = Fact::Known(Arrival { period, jitter });
            r.release_delay = release_delay;
            bounds(&global_edf(1, &[r], &[], late))[0]
        };
        // On time, and room for some of the jitter: the period's 5 more.
        assert_eq!(on(20, 0, 0, 0), Some(10));
        assert_eq!(on(25, 5, 0, 1), Some(10));
        assert_eq!(on(25, 7, 0, 0), Some(12));
        assert_eq!(on(20, 3, 0, 0), Some(13));
        // A release 2 late: its own 2. The next can then come 2 early, and
        // wait for a budget that comes 1 late.
        assert_eq!(on(25, 0, 2, 1), Some(12));
        assert_eq!(on(20, 0, 2, 1), Some(13));
        assert_eq!(on(20, 3, 2, 1), Some(16));
        // Late by its whole deadline, one density of 0.5 more: 1.0 fits one
        // CPU, and more does not.
        assert_eq!(on(20, 0, 0, 10), Some(10));
        assert_eq!(on(20, 0, 0, 11), None);
    }

    /// #263: 2 of handling behind a reservation of 5 in 20 (jitter 15).
    #[test]
    fn a_message_is_handed_over_below_the_reservations() {
        let load = |cost, period, jitter| interrupts(&[(cost, period, jitter)]);
        let on = |cpus, irq: &[Load], above: &[Load], late| {
            hand_over(cpus, irq, &[load(2, 100, 0)], above, late)
        };
        assert_eq!(on(1, &[], &[], 0), Ok(2));
        // One budget and the next, back to back: 2 + 2 x 5.
        let res = [load(5, 20, 15)];
        assert_eq!(on(1, &[], &res, 0), Ok(12));
        assert_eq!(on(1, &[], &res, 1), Ok(13));
        assert_eq!(on(1, &[load(1, 50, 0)], &res, 0), Ok(13));
        // On two CPUs the reservations share out, and what each CPU spends
        // counts twice: 2 x 2 + 10 / 2, then 2 x (2 + 1) + 5.
        assert_eq!(on(2, &[], &res, 0), Ok(9));
        assert_eq!(on(2, &[load(1, 50, 0)], &res, 0), Ok(11));
        assert!(on(1, &[], &[load(20, 20, 0)], 0).is_err());
        let mut unknown = load(1, 10, 0);
        unknown.work = Fact::Missing("its cost".into());
        assert_eq!(on(1, &[], &[unknown], 0), Err(vec!["its cost".to_string()]));
    }
}
