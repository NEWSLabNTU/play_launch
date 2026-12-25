//! Each bounded verdict as a case rlm's Lean checker can test (#34).
//!
//! rlm proves, in `proofs/RlmProofs/Check/Response.lean`, that a
//! response-time claim passes `Check.answer` only if it holds
//! (`answer_sound`). The checker does not repeat the search: it is given the
//! busy period's length and each job's start and end, and tests the
//! inequalities once. This module writes, for one CPU, the case
//! `lake exe rta-check` reads: the format of record is rlm's
//! `proofs/docs/rta-check-format.md` (version 1).
//!
//! **What comes from the analysis.** The claim `R` and the busy period's
//! length are the verdict's own number: for a thread with one callback the
//! window [`crate::analyse`] found is its response bound. The jobs' starts
//! and ends are not something the analysis computes, since its bound is one
//! window for every job, so they are found here as the least points that meet
//! the checker's inequalities. A rejected case therefore means the window the
//! engine claimed is not one the proof backs, or a job of it ends later than
//! the claim allows.
//!
//! **What the checker's model can state.** Separate preemptive threads on one
//! CPU, each callback released periodically with jitter: a callback is a
//! task, its level its thread's place by priority (0 the most urgent), a
//! threshold of its own level, a slot of its own. A thread's callbacks take
//! ranks where play_launch's executor runs them ([`Dispatch::Ranked`]), 0 the
//! most urgent. That executor looks at everything ready before each callback,
//! so none waits one more pass (`waits`), and it takes one message at a time
//! (`bursts`). One callback of a lower rank may be running when another is
//! released, which is the claim's `blocking`. A load is a task too, just
//! above the threads it delays. Every premise the checker reads is stated
//! false, which is what such a core is; a core that does not fit is refused
//! with the reason ([`Unfit`]), never written with a guess.

use crate::{Arrival, Core, Dispatch, Fact, Ns, Outcome, Release, Verdict};
use serde::Serialize;

/// The case format this writes (`format` in rlm's document).
pub const FORMAT: u32 = 1;

/// One case: one core and the claims to check on it.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Case {
    pub format: u32,
    pub id: String,
    pub producer: Producer,
    pub facts: Facts,
    pub origin: &'static str,
    pub check: &'static str,
    pub claims: Vec<Claim>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Producer {
    pub name: String,
    pub version: String,
}

/// `CoreFacts`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Facts {
    pub tasks: Vec<Task>,
    pub locks: bool,
    pub tail: bool,
    pub slot: Vec<u32>,
}

/// `Rta.Task`, with the per-task premises of `CoreFacts`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Task {
    pub level: u32,
    pub rank: u32,
    pub threshold: u32,
    pub cost: Ns,
    pub period: Ns,
    pub jitter: Ns,
    pub budgeted: bool,
    pub suspends: bool,
    pub waits: bool,
    pub bursts: bool,
}

/// One claim: task `task` responds within `R` of its actual release.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Claim {
    pub task: usize,
    #[serde(rename = "R")]
    pub r: Ns,
    pub found: Found,
}

/// `Found`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Found {
    pub blocking: Ns,
    pub length: Ns,
    pub starts: Vec<Ns>,
    pub ends: Vec<Ns>,
}

/// Why a core cannot be stated in the checker's model.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Unfit {
    /// A thread runs several callbacks in an order nothing states: rclcpp's
    /// own executor.
    SeveralCallbacks(String),
    /// A thread that runs its callbacks by rank shares its priority with
    /// another. The model orders a whole level by rank, and no rank relates
    /// the callbacks of two threads.
    RanksInTie(String),
    /// Released by several streams, or by another callback's message that
    /// [`crate::Analysis::stated`] did not turn into a period and a jitter.
    NotPeriodic(String),
    /// A fact is missing, so there is nothing to claim.
    Missing(String),
    /// A load stated by several pairs (#161) whose verdicts no one pair
    /// gives: the checker's task is one pair.
    SeveralPairs(String),
}

/// What the realizer states of the core that the engine's model does not
/// carry: every task gets these premises.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Premises {
    /// A budget can hold a thread back during a busy period. On Linux that is
    /// real-time throttling (`sched_rt_runtime_us` below its period, 950 ms of
    /// 1 s by default) or a fair-server reservation; `false` only where it is
    /// off or shown not to engage. `true` makes every claim unanalysable.
    pub budgeted: bool,
    /// A job can wait mid-run (I/O, a lock, a sleep), not only for its next
    /// release. `true` makes every claim unanalysable.
    pub suspends: bool,
}

/// The case for one core and its verdicts (in [`crate::analyse`]'s order).
/// Only [`Outcome::Bounded`] verdicts become claims.
///
/// The tasks are the threads' callbacks, in the order given, then the loads.
///
/// Threads at one priority share a level, each with a slot of its own and
/// rank 0: `SCHED_FIFO` runs a started thread until it blocks and passes the
/// CPU among equals in FIFO order, and rlm's proof holds for any order among
/// tasks of equal rank (`ahead`, `Rta/Levels.lean`) with no preemption inside
/// a level.
pub fn case(
    core: &Core,
    verdicts: &[Verdict],
    id: &str,
    producer: Producer,
    premises: Premises,
) -> Result<Case, Unfit> {
    // A load with several pairs (#161) is charged the least of them, which
    // one task cannot state. Where one pair of each such load gives the same
    // bounded verdicts alone, that pair is the task, and the claims are
    // the same numbers; otherwise the core is refused.
    if core.loads.iter().any(|l| !l.also.is_empty()) {
        return single_pair(core, verdicts)
            .ok_or_else(|| {
                Unfit::SeveralPairs(
                    core.loads
                        .iter()
                        .find(|l| !l.also.is_empty())
                        .map_or_else(String::new, |l| l.name.clone()),
                )
            })
            .and_then(|single| case(&single, verdicts, id, producer, premises));
    }
    // (urgency, rank, cost, arrival, name): a thread's urgency is
    // 2 * priority, a load's just above the threads it delays.
    let mut work: Vec<(i64, u32, Ns, Arrival, Option<String>)> = Vec::new();
    for t in &core.threads {
        if let Some(m) = t.missing.first() {
            return Err(Unfit::Missing(m.clone()));
        }
        if t.dispatch != Dispatch::Ranked && t.callbacks.len() > 1 {
            return Err(Unfit::SeveralCallbacks(t.name.clone()));
        }
        let mut ranks: Vec<i64> = t.callbacks.iter().map(|c| c.rank).collect();
        ranks.sort_unstable_by(|a, b| b.cmp(a));
        ranks.dedup();
        let tied = |o: &crate::Thread| o.name != t.name && o.priority == t.priority;
        if ranks.len() > 1 && core.threads.iter().any(tied) {
            return Err(Unfit::RanksInTie(t.name.clone()));
        }
        for cb in &t.callbacks {
            let cost = match &cb.cost {
                Fact::Known(c) => *c,
                Fact::Missing(m) => return Err(Unfit::Missing(m.clone())),
            };
            let arrival = match cb.releases.as_slice() {
                [Release::Every(Fact::Known(a))] => *a,
                [Release::Every(Fact::Missing(m))] => return Err(Unfit::Missing(m.clone())),
                _ => return Err(Unfit::NotPeriodic(cb.name.clone())),
            };
            let rank = ranks.iter().position(|&r| r == cb.rank).unwrap() as u32;
            let urgency = 2 * t.priority as i64;
            work.push((urgency, rank, cost, arrival, Some(cb.name.clone())));
        }
    }
    for l in &core.loads {
        let (cost, arrival) = match &l.work {
            Fact::Known(w) => *w,
            Fact::Missing(m) => return Err(Unfit::Missing(m.clone())),
        };
        let urgency = l.above.map_or(i64::MAX, |p| 2 * p as i64 + 1);
        work.push((urgency, 0, cost, arrival, None));
    }
    let blocking = core
        .blocking
        .iter()
        .try_fold(0u64, |sum, b| match &b.longest {
            Fact::Known(n) => Ok(sum.saturating_add(*n)),
            Fact::Missing(m) => Err(Unfit::Missing(m.clone())),
        })?;
    // Level 0 is the most urgent; equal urgency is one level.
    let mut urgencies: Vec<i64> = work.iter().map(|w| w.0).collect();
    urgencies.sort_unstable_by(|a, b| b.cmp(a));
    urgencies.dedup();
    let level_of = |u: i64| urgencies.iter().position(|&x| x == u).unwrap() as u32;
    let tasks: Vec<Task> = work
        .iter()
        .map(|&(u, rank, cost, a, _)| Task {
            level: level_of(u),
            rank,
            threshold: level_of(u),
            cost,
            period: a.period,
            jitter: a.jitter,
            budgeted: premises.budgeted,
            suspends: premises.suspends,
            waits: false,
            bursts: false,
        })
        .collect();
    let mut claims = Vec::new();
    for (i, (.., name)) in work.iter().enumerate() {
        let Some(name) = name else { continue };
        let Some(v) = verdicts.iter().find(|v| &v.callback == name) else {
            continue;
        };
        let Outcome::Bounded(r) = v.outcome else {
            continue;
        };
        claims.push(Claim {
            task: i,
            r,
            found: found(&tasks, i, blocking, r),
        });
    }
    Ok(Case {
        format: FORMAT,
        id: id.to_string(),
        producer,
        facts: Facts {
            slot: (0..tasks.len() as u32).collect(),
            tasks,
            locks: false,
            tail: false,
        },
        origin: "actual",
        check: "answer",
        claims,
    })
}

impl Case {
    /// Drop each claim that the checker's inequalities do not give, and return
    /// the tasks of those dropped.
    ///
    /// For a core that [`crate::Analysis::stated`] changed. Where a callback
    /// and what sends its message run in one busy period, the analysis counts
    /// the message with its cause, and its window can be shorter than the one
    /// a period and a jitter give. The bound holds; the certificate cannot
    /// state why. On any other core a claim that fails is a defect of the
    /// engine and must reach the checker, so this is not called there.
    pub fn drop_unstated(&mut self) -> Vec<usize> {
        let tasks = &self.facts.tasks;
        let (kept, dropped) = std::mem::take(&mut self.claims)
            .into_iter()
            .partition::<Vec<_>, _>(|c| solves(tasks, c.task, &c.found, c.r));
        self.claims = kept;
        dropped.into_iter().map(|c| c.task).collect()
    }
}

/// The core with each load of several pairs reduced to one, chosen so that
/// its bounded verdicts are the given ones; `None` when no choice is.
fn single_pair(core: &Core, verdicts: &[Verdict]) -> Option<Core> {
    let bounded = |v: &[Verdict]| -> Vec<(String, Ns)> {
        v.iter()
            .filter_map(|v| match v.outcome {
                Outcome::Bounded(r) => Some((v.callback.clone(), r)),
                _ => None,
            })
            .collect()
    };
    let want = bounded(verdicts);
    // Every choice of one pair per load, the first that matches. The loads
    // of a host are few, and each has a few pairs.
    let choices: Vec<Vec<(Ns, Arrival)>> = core
        .loads
        .iter()
        .map(|l| match &l.work {
            Fact::Known(w) => std::iter::once(*w).chain(l.also.iter().copied()).collect(),
            Fact::Missing(_) => Vec::new(),
        })
        .collect();
    let total: usize = choices.iter().map(|c| c.len().max(1)).product();
    for mut n in 0..total.min(4096) {
        let mut single = core.clone();
        for (l, c) in single.loads.iter_mut().zip(&choices) {
            if !c.is_empty() {
                l.work = Fact::Known(c[n % c.len()]);
                n /= c.len();
            }
            l.also.clear();
        }
        let found = crate::analyse(std::slice::from_ref(&single));
        if bounded(&found.verdicts[0]) == want {
            return Some(single);
        }
    }
    None
}

/// `eta` of rlm's `Arrivals.lean`: `(Δ + J + (T - 1)) / T`.
fn eta(t: &Task, window: Ns) -> Ns {
    if t.period == 0 {
        return 0;
    }
    window.saturating_add(t.jitter).saturating_add(t.period - 1) / t.period
}

fn demand(t: &Task, window: Ns) -> Ns {
    eta(t, window).saturating_mul(t.cost)
}

/// The busy period of length `length` (the engine's window) and the least
/// start and end of each of its jobs that meet `Rta.Solves`. `section` is what
/// the core states as blocking.
fn found(tasks: &[Task], i: usize, section: Ns, length: Ns) -> Found {
    let me = &tasks[i];
    // A callback of this level and a lower rank that has started runs on.
    let running = tasks
        .iter()
        .filter(|t| t.level == me.level && t.rank > me.rank)
        .map(|t| t.cost)
        .max()
        .unwrap_or(0);
    let blocking = section.saturating_add(running);
    // `before`: a more urgent task, or one of this level and at least this
    // rank, runs ahead of a job that has not started. `preempts`: only a more urgent one
    // runs once it has (threshold = level).
    let before: Vec<&Task> = tasks
        .iter()
        .enumerate()
        .filter(|&(m, t)| {
            m != i && (t.level < me.level || (t.level == me.level && t.rank <= me.rank))
        })
        .map(|(_, t)| t)
        .collect();
    let preempts: Vec<&Task> = tasks
        .iter()
        .enumerate()
        .filter(|&(m, t)| m != i && t.level < me.level)
        .map(|(_, t)| t)
        .collect();
    let least = |from: Ns, f: &dyn Fn(Ns) -> Ns| -> Ns {
        let mut x = from;
        for _ in 0..1_000_000 {
            let next = f(x);
            if next <= x {
                return x;
            }
            x = next;
            if x > crate::HORIZON {
                break;
            }
        }
        // No point within the horizon: written as 0, which the checker
        // reads as a job that has not started, and refuses.
        0
    };
    let jobs = eta(me, length);
    let mut starts = Vec::new();
    let mut ends = Vec::new();
    for q in 0..jobs {
        let base = blocking.saturating_add(q.saturating_mul(me.cost));
        let s = least(base, &|s| {
            base.saturating_add(before.iter().map(|t| demand(t, s + 1)).sum::<Ns>())
        });
        let f = least(s.saturating_add(me.cost), &|f| {
            s.saturating_add(me.cost).saturating_add(
                preempts
                    .iter()
                    .map(|t| demand(t, f).saturating_sub(demand(t, s + 1)))
                    .sum::<Ns>(),
            )
        });
        starts.push(s);
        ends.push(f);
    }
    Found {
        blocking,
        length,
        starts,
        ends,
    }
}

/// The Lean `Solves` inequalities with `X = 0`, and `covers` for the
/// actual release, on separate threads: a mirror of
/// `Check.solves`. It is not the oracle; `lake exe rta-check` is, and
/// `tests/lean_certificates.rs` compares the two.
fn solves(tasks: &[Task], i: usize, w: &Found, r: Ns) -> bool {
    let me = &tasks[i];
    let ahead = |t: &Task| (t.level, t.rank) <= (me.level, me.rank);
    let before = |m: usize| m != i && ahead(&tasks[m]);
    // `Blocking`: every task that can hold this one's level once started.
    if tasks
        .iter()
        .any(|t| t.threshold <= me.level && !ahead(t) && t.cost > w.blocking)
    {
        return false;
    }
    let preempts = |m: usize| m != i && tasks[m].level < me.level;
    let competes = |m: usize| m == i || before(m);
    let sum = |k: &dyn Fn(usize) -> bool, g: &dyn Fn(&Task) -> Ns| -> Ns {
        (0..tasks.len())
            .filter(|&m| k(m))
            .map(|m| g(&tasks[m]))
            .sum()
    };
    if w.length == 0 || w.blocking + sum(&competes, &|t| demand(t, w.length)) > w.length {
        return false;
    }
    (0..eta(me, w.length) as usize).all(|q| {
        let s = w.starts.get(q).copied().unwrap_or(0);
        let f = w.ends.get(q).copied().unwrap_or(0);
        w.blocking + q as Ns * me.cost + sum(&before, &|t| demand(t, s + 1)) <= s
            && s + me.cost
                + sum(&preempts, &|t| {
                    demand(t, f).saturating_sub(demand(t, s + 1))
                })
                <= f
            && f <= r + (q as Ns * me.period).saturating_sub(me.jitter)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Blocking, Callback, Dispatch, Load, Thread, analyse};

    fn thread(name: &str, priority: i32, cost: Ns, period: Ns, jitter: Ns) -> Thread {
        Thread {
            name: name.into(),
            priority,
            dispatch: Dispatch::AnyOrder,
            callbacks: vec![Callback {
                name: format!("{name}.cb"),
                cost: Fact::Known(cost),
                best: None,
                releases: vec![Release::Every(Fact::Known(Arrival { period, jitter }))],
                rank: 0,
            }],
            missing: Vec::new(),
        }
    }

    /// The engine's own premises, for these synthetic cores.
    const NONE: Premises = Premises {
        budgeted: false,
        suspends: false,
    };

    fn producer() -> Producer {
        Producer {
            name: "ros-launch-rt-engine".into(),
            version: "test".into(),
        }
    }

    #[test]
    fn a_bounded_verdict_becomes_a_claim_the_inequalities_accept() {
        let core = Core {
            threads: vec![thread("hi", 20, 2, 10, 0), thread("lo", 10, 3, 20, 1)],
            loads: Vec::new(),
            blocking: vec![Blocking {
                name: "kernel".into(),
                longest: Fact::Known(1),
            }],
        };
        let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        let case = case(&core, &verdicts, "two", producer(), NONE).expect("fits");
        assert_eq!(case.claims.len(), 2);
        assert_eq!(case.facts.tasks[0].level, 0, "the more urgent thread");
        assert_eq!(case.facts.tasks[1].level, 1);
        for c in &case.claims {
            assert!(solves(&case.facts.tasks, c.task, &c.found, c.r), "{c:?}");
        }
        // The claim of the less urgent thread is the engine's window: its
        // own cost, the more urgent one's, and the blocking.
        let lo = case.claims.iter().find(|c| c.task == 1).unwrap();
        assert_eq!((lo.r, lo.found.length), (6, 6));
    }

    /// A claim smaller than the window does not pass the mirror: what is
    /// checked is the engine's number, not one this module makes up.
    #[test]
    fn a_claim_below_the_window_is_refused() {
        let core = Core {
            threads: vec![thread("hi", 20, 2, 10, 0), thread("lo", 10, 3, 20, 0)],
            ..Default::default()
        };
        let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        let case = case(&core, &verdicts, "two", producer(), NONE).unwrap();
        let lo = case.claims.iter().find(|c| c.task == 1).unwrap();
        assert!(solves(&case.facts.tasks, 1, &lo.found, lo.r));
        assert!(!solves(&case.facts.tasks, 1, &lo.found, lo.r - 1));
    }

    /// Over a small domain of three threads at three priorities, every claim
    /// written meets the inequalities: what `lake exe rta-check` will test.
    #[test]
    fn every_claim_on_a_small_domain_meets_the_inequalities() {
        let mut checked = 0;
        for (c0, p0) in [(1, 4), (2, 6), (3, 9)] {
            for (c1, p1, j1) in [(1, 6, 0), (2, 9, 2), (3, 12, 1)] {
                for (c2, p2) in [(1, 20), (4, 30)] {
                    let core = Core {
                        threads: vec![
                            thread("a", 3, c0, p0, 0),
                            thread("b", 2, c1, p1, j1),
                            thread("c", 1, c2, p2, 0),
                        ],
                        ..Default::default()
                    };
                    let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
                    let case = case(&core, &verdicts, "d", producer(), NONE).unwrap();
                    for c in &case.claims {
                        assert!(
                            solves(&case.facts.tasks, c.task, &c.found, c.r),
                            "{core:?}\n{c:?}"
                        );
                        checked += 1;
                    }
                }
            }
        }
        assert!(checked > 30, "{checked}");
    }

    #[test]
    fn the_case_has_the_format_of_record() {
        let core = Core {
            threads: vec![thread("only", 5, 1, 4, 0)],
            ..Default::default()
        };
        let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        let json =
            serde_json::to_value(case(&core, &verdicts, "one", producer(), NONE).unwrap()).unwrap();
        assert_eq!(json["format"], 1);
        assert_eq!(json["origin"], "actual");
        assert_eq!(json["check"], "answer");
        assert_eq!(json["facts"]["slot"], serde_json::json!([0]));
        assert_eq!(json["facts"]["locks"], false);
        let task = &json["facts"]["tasks"][0];
        for key in ["level", "rank", "threshold", "cost", "period", "jitter"] {
            assert!(task[key].is_u64(), "{key}: {task}");
        }
        for key in ["budgeted", "suspends", "waits", "bursts"] {
            assert_eq!(task[key], false, "{key}");
        }
        let claim = &json["claims"][0];
        assert!(claim["R"].is_u64(), "{claim}");
        for key in ["blocking", "length", "starts", "ends"] {
            assert!(!claim["found"][key].is_null(), "{key}: {claim}");
        }
    }

    #[test]
    fn a_core_the_model_cannot_state_is_refused_with_its_reason() {
        let mut two = thread("t", 5, 1, 4, 0);
        two.callbacks.push(two.callbacks[0].clone());
        let core = Core {
            threads: vec![two],
            ..Default::default()
        };
        assert!(matches!(
            case(&core, &[], "x", producer(), NONE),
            Err(Unfit::SeveralCallbacks(_))
        ));
    }

    fn ranked(name: &str, priority: i32, callbacks: &[(i64, Ns, Ns)]) -> Thread {
        let mut t = thread(name, priority, 1, 1, 0);
        t.dispatch = Dispatch::Ranked;
        let one = t.callbacks.remove(0);
        t.callbacks = callbacks
            .iter()
            .enumerate()
            .map(|(n, &(rank, cost, period))| Callback {
                name: format!("{name}.{n}"),
                cost: Fact::Known(cost),
                releases: vec![Release::Every(Fact::Known(Arrival { period, jitter: 0 }))],
                rank,
                ..one.clone()
            })
            .collect();
        t
    }

    /// play_launch's executor: one level, a rank and a slot per callback. The
    /// most urgent one waits for the longest less urgent one that is running.
    #[test]
    fn a_ranked_thread_is_one_level_with_ranks() {
        let core = Core {
            threads: vec![
                ranked("box", 5, &[(7, 2, 40), (3, 6, 60), (3, 4, 80), (-1, 5, 90)]),
                thread("above", 9, 1, 10, 0),
            ],
            blocking: vec![Blocking {
                name: "kernel".into(),
                longest: Fact::Known(1),
            }],
            ..Default::default()
        };
        let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        let case = case(&core, &verdicts, "ranked", producer(), NONE).unwrap();
        let place: Vec<(u32, u32)> = case.facts.tasks.iter().map(|t| (t.level, t.rank)).collect();
        assert_eq!(place, [(1, 0), (1, 1), (1, 1), (1, 2), (0, 0)]);
        assert_eq!(case.facts.slot, [0, 1, 2, 3, 4]);
        let blocking: Vec<Ns> = case.claims.iter().map(|c| c.found.blocking).collect();
        assert_eq!(blocking, [7, 6, 6, 1, 1]);
        for c in &case.claims {
            assert!(solves(&case.facts.tasks, c.task, &c.found, c.r), "{c:?}");
            assert!(!solves(
                &case.facts.tasks,
                c.task,
                &c.found,
                c.found.ends[0] - 1
            ));
        }
    }

    #[test]
    fn ranks_beside_a_tied_thread_are_refused() {
        let two = |ranks: [i64; 2]| Core {
            threads: vec![
                ranked("box", 5, &[(ranks[0], 2, 40), (ranks[1], 6, 60)]),
                thread("equal", 5, 1, 10, 0),
            ],
            ..Default::default()
        };
        assert!(matches!(
            case(&two([1, 0]), &[], "x", producer(), NONE),
            Err(Unfit::RanksInTie(n)) if n == "box"
        ));
        // With one rank there is no order to state.
        assert!(case(&two([1, 1]), &[], "x", producer(), NONE).is_ok());
    }

    /// Two threads at one priority are one level, each its own slot: the
    /// claims meet the inequalities, with the other thread counted ahead of a
    /// job that has not started and never preempting one that has.
    #[test]
    fn threads_at_one_priority_share_a_level() {
        let core = Core {
            threads: vec![
                thread("a", 5, 1, 4, 0),
                thread("b", 5, 2, 6, 1),
                thread("c", 9, 1, 10, 0),
            ],
            ..Default::default()
        };
        let verdicts = analyse(std::slice::from_ref(&core)).verdicts.remove(0);
        let case = case(&core, &verdicts, "tie", producer(), NONE).unwrap();
        let levels: Vec<u32> = case.facts.tasks.iter().map(|t| t.level).collect();
        assert_eq!(levels, [1, 1, 0]);
        assert_eq!(case.facts.slot, [0, 1, 2]);
        assert_eq!(case.claims.len(), 3);
        for c in &case.claims {
            assert!(solves(&case.facts.tasks, c.task, &c.found, c.r), "{c:?}");
        }
    }

    #[test]
    fn the_premises_are_stated_on_every_task() {
        let core = Core {
            threads: vec![thread("a", 5, 1, 4, 0), thread("b", 3, 1, 8, 0)],
            ..Default::default()
        };
        let p = Premises {
            budgeted: true,
            suspends: false,
        };
        let case = case(&core, &[], "p", producer(), p).unwrap();
        assert!(case.facts.tasks.iter().all(|t| t.budgeted && !t.suspends));
    }

    /// #161: a load of several windows. One thread's bound is always one
    /// window's own, so its case states that window and the checker's
    /// mirror accepts it; two threads whose bounds take different windows
    /// fit no one task, and the core is refused, never stated with a guess.
    #[test]
    fn a_load_of_several_windows_is_stated_by_one_where_one_gives_the_bounds() {
        let pair = |cost: Ns, period: Ns| {
            (
                cost,
                Arrival {
                    period,
                    jitter: period - cost,
                },
            )
        };
        let load = Load {
            name: "middleware".into(),
            above: None,
            work: Fact::Known(pair(1_666, 10_000)),
            also: vec![pair(3_882, 100_000)],
        };
        let one = Core {
            threads: vec![thread("long", 1, 30_000, 200_000, 0)],
            loads: vec![load.clone()],
            ..Default::default()
        };
        let verdicts = analyse(std::slice::from_ref(&one)).verdicts.remove(0);
        let c = case(&one, &verdicts, "one", producer(), NONE).expect("one window fits");
        let task = &c.facts.tasks[1];
        assert_eq!((task.cost, task.period), (3_882, 100_000));
        for claim in &c.claims {
            assert!(solves(&c.facts.tasks, claim.task, &claim.found, claim.r));
        }
        let two = Core {
            threads: vec![
                thread("short", 2, 1_000, 50_000, 0),
                thread("long", 1, 30_000, 200_000, 0),
            ],
            loads: vec![load],
            ..Default::default()
        };
        let verdicts = analyse(std::slice::from_ref(&two)).verdicts.remove(0);
        assert!(matches!(
            case(&two, &verdicts, "two", producer(), NONE),
            Err(Unfit::SeveralPairs(n)) if n == "middleware"
        ));
    }
}
