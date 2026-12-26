//! `priority_assignment: response_time`: `chain_aware`'s order, kept when the
//! response-time analysis meets every limit, and searched otherwise.
//! Design: `docs/design/linux-rt-mapper.md`.
//!
//! **The search needs no proof.** Whatever order it finds is analysed again as
//! a whole, and only that result counts. A mistake here costs a bound and does
//! not make a false one.
//!
//! **It never reads the running host, nor `--host`.** `launch` and `check`
//! must choose the same plan, and `launch` takes no `--host`. The host terms
//! it charges are the platform file's `measured.<target>`, which both read.
//! What that does not state is missing, so a response here can be the window
//! that the known facts give and not a bound. That is why the search leaves
//! the most room it can: a missing term comes on top.
//!
//! Units on one CPU are ordered; `sched_place` gives a unit its CPU. A unit is a thread
//! with a priority of its own. Units that the rule ties are separate where
//! their limit, cost or rate differs, and stay at one priority where all are
//! equal: no name decides who runs first (rlm design issue 53).

use super::{
    callback_ranks::CallbackRanks,
    host_terms::Host,
    manifest_graph::{GlobalDataflowGraph, build_global_graph},
    manifest_loader::ManifestIndex,
    sched_loader::{Containers, Costs},
    sched_rta::{self, Responses},
};
use ros_launch_manifest_sched::{PriorityBand, ResolvedTask, ResolvedTaskTable, posix::PosixSched};
use ros_launch_manifest_types::EffectiveTrigger;
use ros_launch_rt_engine::Outcome;
use std::collections::{BTreeMap, BTreeSet};

/// The name in a platform file.
pub const NAME: &str = "response_time";
/// The rule whose order it starts from.
pub const START: &str = "chain_aware";

/// How often a chain's limit is split again after it was missed.
const ROUNDS: usize = 5;
/// The most plans one search analyses. A CPU of n units takes n(n+1)/2 a
/// round.
const MOST_PLANS: usize = 2_000;
/// Every order of a CPU is tried where there are no more than this: six units,
/// or seven of which one is fixed.
const EVERY_ORDER: usize = 720;

/// How long one search may go on.
#[derive(Clone, Copy)]
pub(super) struct Effort {
    pub every_order: usize,
    pub most_plans: usize,
}

pub(super) const FULL: Effort = Effort {
    every_order: EVERY_ORDER,
    most_plans: MOST_PLANS,
};

/// What the search reads besides the plan.
pub struct Facts<'a> {
    pub index: &'a ManifestIndex,
    pub target: &'a str,
    pub costs: &'a Costs,
    pub containers: &'a Containers,
    pub ranks: &'a CallbackRanks,
    pub band: PriorityBand,
    /// Nodes whose policy or priority an override states.
    pub pinned: &'a BTreeSet<String>,
    /// The platform file's `measured.<target>`, and nothing of `--host`.
    pub host: &'a Host,
}

/// A limit the known facts already break.
#[derive(Debug, Clone, PartialEq)]
pub struct Miss {
    /// `/node/path` or `event chain <name>`.
    pub what: String,
    /// `None` when the CPU has no time left for it.
    pub window_ms: Option<f64>,
    pub limit_ms: f64,
    pub(super) nodes: Vec<String>,
}

impl std::fmt::Display for Miss {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self.window_ms {
            Some(w) => write!(f, "{} {w:.2} ms of {} ms", self.what, self.limit_ms),
            None => write!(f, "{} never ends, of {} ms", self.what, self.limit_ms),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Moved {
    pub node: String,
    pub from: i64,
    pub to: i64,
}

#[derive(Debug, Clone, Default)]
pub struct Found {
    /// The platform file states host terms, and the responses hold them.
    pub host_terms: bool,
    /// What `chain_aware`'s order misses. Empty: that order is the plan.
    pub before: Vec<Miss>,
    /// What the plan misses.
    pub after: Vec<Miss>,
    pub moved: Vec<Moved>,
    /// Units on a searched CPU that the search may not move, and why.
    pub fixed: Vec<(String, &'static str)>,
    /// CPUs with more units than the band has numbers for, and how many.
    pub crowded: Vec<(u32, usize)>,
    /// CPUs of which every order was tried.
    pub every: BTreeSet<u32>,
    /// CPUs with more than one unit.
    pub shared: usize,
    /// Plans analysed.
    pub tried: usize,
    /// Some CPUs were chosen too, and not every choice was tried.
    pub placed: bool,
}

/// Units of one CPU that share a priority, or one alone.
#[derive(Debug, Clone)]
struct Level {
    tasks: Vec<usize>,
    priority: i64,
    fixed: bool,
}

pub(super) type Hop = (String, String);

pub(super) struct Search<'a> {
    facts: &'a Facts<'a>,
    graph: GlobalDataflowGraph,
    pub(super) tried: usize,
    effort: Effort,
}

/// How bad a plan is: limits missed, then how far past them.
fn score(misses: &[Miss]) -> (usize, f64) {
    let over = misses
        .iter()
        .map(|m| m.window_ms.map_or(1e6, |w| w / m.limit_ms.max(1e-6)))
        .sum();
    (misses.len(), over)
}

pub(super) fn better(a: &[Miss], b: &[Miss]) -> bool {
    let ((n, x), (m, y)) = (score(a), score(b));
    n < m || (n == m && x < y - 1e-9)
}

fn window(outcome: &Outcome) -> Option<f64> {
    match outcome {
        Outcome::Bounded(x) => Some(*x as f64 / 1e6),
        Outcome::Unbounded { known, .. } => known.map(|x| x as f64 / 1e6),
        Outcome::Overloaded | Outcome::Unsettled => None,
    }
}

pub(super) fn set_priority(task: &mut ResolvedTask, to: i64) {
    task.priority = to.into();
    if let Some(PosixSched::Fifo { priority } | PosixSched::Rr { priority }) =
        task.posix.as_mut().map(|p| &mut p.sched)
    {
        *priority = to as i32;
    }
}

impl<'a> Search<'a> {
    pub(super) fn new(facts: &'a Facts<'a>, effort: Effort) -> Self {
        Search {
            facts,
            graph: build_global_graph(facts.index),
            tried: 0,
            effort,
        }
    }

    pub(super) fn analyse(&mut self, table: &ResolvedTaskTable) -> Responses {
        self.tried += 1;
        let f = self.facts;
        sched_rta::responses_of(
            f.index,
            &self.graph,
            table,
            f.target,
            f.costs,
            f.host,
            f.containers,
            f.ranks,
        )
    }

    /// Why the search may not move a task, if it may not.
    fn fixed(&self, task: &ResolvedTask) -> Option<&'static str> {
        let f = self.facts;
        let [node] = task.members.as_slice() else {
            return Some("its task holds several nodes");
        };
        let container = f.index.executor_of.values().any(|c| c == node);
        let shares = f.index.executor_of.contains_key(node)
            && !f.index.composable_processes.own_process(node);
        if f.pinned.contains(node) {
            Some("an override states its policy or priority")
        } else if task.sched_class.as_deref() != Some("SCHED_FIFO") {
            Some("it is not SCHED_FIFO")
        } else if container || shares {
            Some("its container's thread runs it")
        } else if f.costs.longest(node).is_none() {
            Some("its execution time is not stated (`budget`)")
        } else {
            None
        }
    }

    /// What tells a unit from another at its priority: its least limit, its
    /// costs and its timers' rates.
    fn facts_of(
        &self,
        task: &ResolvedTask,
        limits: &BTreeMap<Hop, f64>,
    ) -> (u64, Vec<u64>, Vec<u64>) {
        let us = |ms: f64| (ms.max(0.0) * 1e3).round() as u64;
        let mine = |n: &String| task.members.contains(n);
        let limit = limits
            .iter()
            .filter(|(hop, _)| mine(&hop.0))
            .map(|(_, ms)| us(*ms))
            .min()
            .unwrap_or(u64::MAX);
        let cost = task
            .members
            .iter()
            .flat_map(|n| self.facts.costs.all(n))
            .collect();
        let mut rates: Vec<u64> = task
            .members
            .iter()
            .filter_map(|n| self.graph.nodes.get(n))
            .flat_map(|n| n.paths.values())
            .filter_map(|p| match p.effective_trigger() {
                EffectiveTrigger::Timer { rate_hz } => Some((rate_hz * 1e3) as u64),
                _ => None,
            })
            .collect();
        rates.sort_unstable();
        (limit, cost, rates)
    }

    /// The levels of each CPU, from the lowest. Of units at one priority, the
    /// one with the longer limit comes first.
    fn levels(
        &self,
        table: &ResolvedTaskTable,
        limits: &BTreeMap<Hop, f64>,
    ) -> BTreeMap<u32, Vec<Level>> {
        type Key = (i64, bool, std::cmp::Reverse<(u64, Vec<u64>, Vec<u64>)>);
        let mut at: BTreeMap<u32, BTreeMap<Key, Level>> = BTreeMap::new();
        for (i, task) in table.tasks.iter().enumerate() {
            if !matches!(task.sched_class.as_deref(), Some("SCHED_FIFO" | "SCHED_RR")) {
                continue;
            }
            let (Some(cpu), Some(priority)) = (sched_rta::cpu_of(task), task.priority.level())
            else {
                continue;
            };
            let fixed = self.fixed(task).is_some();
            let facts = if fixed {
                Default::default()
            } else {
                self.facts_of(task, limits)
            };
            at.entry(cpu)
                .or_default()
                .entry((priority, fixed, std::cmp::Reverse(facts)))
                .or_insert(Level {
                    tasks: vec![],
                    priority,
                    fixed,
                })
                .tasks
                .push(i);
        }
        at.into_iter()
            .map(|(cpu, levels)| (cpu, levels.into_values().collect()))
            .collect()
    }

    /// The limit of each path: its own, and its share of each chain's.
    /// `tighter` scales a chain's shares down.
    pub(super) fn limits(
        &self,
        r: &Responses,
        tighter: &BTreeMap<String, f64>,
    ) -> BTreeMap<Hop, f64> {
        let mut out: BTreeMap<Hop, f64> = BTreeMap::new();
        let mut windows: BTreeMap<Hop, Option<f64>> = BTreeMap::new();
        for p in &r.paths {
            let hop = (p.node.clone(), p.path.clone());
            windows.insert(hop.clone(), window(&p.outcome));
            if let Some(limit) = p.max_latency_ms {
                out.insert(hop, limit);
            }
        }
        for c in &r.chains {
            let spent: Vec<Option<f64>> = c
                .hops
                .iter()
                .filter_map(|h| windows.get(h).copied())
                .collect();
            // Links, waits and hops that were not analysed.
            let rest = match spent.iter().copied().sum::<Option<f64>>() {
                Some(s) => (c.total_ms - s).max(0.0),
                None => 0.0,
            };
            let costs: Vec<(&Hop, f64)> = c
                .hops
                .iter()
                .filter(|h| windows.contains_key(*h))
                .map(|h| {
                    let us = self.facts.costs.path(&h.0, &h.1).unwrap_or(0);
                    (h, (us as f64).max(1.0))
                })
                .collect();
            let all: f64 = costs.iter().map(|(_, c)| c).sum();
            let free = (c.max_latency_ms - rest) * tighter.get(&key(c)).unwrap_or(&1.0);
            for (hop, cost) in costs {
                let share = free * cost / all;
                let limit = out.entry(hop.clone()).or_insert(share);
                *limit = limit.min(share);
            }
        }
        out
    }

    /// The least room of a level's paths, with every limit in `limits`.
    /// Infinite when it has none.
    fn room(
        &self,
        table: &ResolvedTaskTable,
        level: &Level,
        r: &Responses,
        limits: &BTreeMap<Hop, f64>,
    ) -> f64 {
        let nodes: BTreeSet<&String> = level
            .tasks
            .iter()
            .flat_map(|&t| &table.tasks[t].members)
            .collect();
        r.paths
            .iter()
            .filter(|p| nodes.contains(&p.node))
            .filter_map(|p| {
                let limit = limits.get(&(p.node.clone(), p.path.clone()))?;
                Some(window(&p.outcome).map_or(f64::NEG_INFINITY, |w| limit - w))
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// Fill one CPU's levels from the lowest (Audsley's method): each goes to
    /// the unit that has the most room there with all the others above it.
    /// A fixed level keeps its place, so units go below it only while the
    /// band has numbers there. Gives the new priority of each level, or
    /// `None` when the band has too few.
    fn arrange(
        &mut self,
        table: &ResolvedTaskTable,
        levels: &[Level],
        limits: &BTreeMap<Hop, f64>,
    ) -> Option<Vec<i64>> {
        let (fixed, gaps) = self.gaps(levels);
        let holds = |g: usize| (gaps[g].1 - gaps[g].0 + 1).max(0) as usize;
        let mut filled: Vec<Vec<usize>> = vec![vec![]; gaps.len()];
        let mut order: Vec<usize> = vec![];
        let mut rest: Vec<usize> = (0..levels.len()).collect();
        let mut gap = 0;
        while !rest.is_empty() {
            let movable: Vec<usize> = rest.iter().copied().filter(|&i| !levels[i].fixed).collect();
            let here = holds(gap) - filled[gap].len();
            let higher: usize = (gap + 1..gaps.len()).map(holds).sum();
            if movable.len() > here + higher {
                return None;
            }
            let next_fixed = fixed.get(gap).copied().filter(|_| movable.len() <= higher);
            let units = if here > 0 { movable } else { vec![] };
            let mut tried: Vec<(usize, f64)> = vec![];
            for stage in [units, next_fixed.into_iter().collect()] {
                for c in stage {
                    let mut trial = table.clone();
                    let above = rest.iter().filter(|&&i| i != c);
                    for (n, &i) in order.iter().chain([&c]).chain(above).enumerate() {
                        for &t in &levels[i].tasks {
                            set_priority(&mut trial.tasks[t], n as i64 + 1);
                        }
                    }
                    let r = self.analyse(&trial);
                    tried.push((c, self.room(&trial, &levels[c], &r, limits)));
                }
                // A unit that fits below a fixed level delays nobody there.
                if tried.iter().any(|(_, room)| *room >= 0.0) {
                    break;
                }
            }
            // The first of equals is the lowest in the starting order.
            let (mut best, mut most) = *tried.first()?;
            for &(c, room) in &tried[1..] {
                if room > most {
                    (best, most) = (c, room);
                }
            }
            order.push(best);
            rest.retain(|&i| i != best);
            if levels[best].fixed {
                gap += 1;
            } else {
                filled[gap].push(best);
            }
        }
        self.place(levels, &order)
    }

    /// Whether nothing more may be analysed.
    fn spent(&self) -> bool {
        self.tried >= self.effort.most_plans
    }

    /// `plan` with one CPU's levels in this order, from the lowest.
    fn ordered(
        &self,
        plan: &ResolvedTaskTable,
        levels: &[Level],
        order: &[usize],
    ) -> Option<ResolvedTaskTable> {
        let mut out = plan.clone();
        for (level, to) in levels.iter().zip(self.place(levels, order)?) {
            for &t in &level.tasks {
                set_priority(&mut out.tasks[t], to);
            }
        }
        Some(out)
    }

    /// The best of every order of one CPU: of those that meet every limit the
    /// one with the most room, else the least bad.
    fn every(&mut self, plan: &ResolvedTaskTable, levels: &[Level]) -> Option<ResolvedTaskTable> {
        let mut best: Option<(Vec<Miss>, f64, ResolvedTaskTable)> = None;
        let mut orders = vec![vec![]];
        for i in 0..levels.len() {
            orders = orders
                .iter()
                .flat_map(|o: &Vec<usize>| {
                    // Fixed levels stay in their own order.
                    let from = o
                        .iter()
                        .rposition(|&b| levels[b].fixed && levels[i].fixed)
                        .map_or(0, |b| b + 1);
                    (from..=o.len()).map(move |at| {
                        let mut o = o.clone();
                        o.insert(at, i);
                        o
                    })
                })
                .collect();
        }
        for o in orders {
            let Some(table) = self.ordered(plan, levels, &o) else {
                continue;
            };
            let r = self.analyse(&table);
            let (missed, room) = (misses(&r), least_room(&r));
            if best.as_ref().is_none_or(|(m, most, _)| {
                better(&missed, m) || (missed.is_empty() && m.is_empty() && room > *most)
            }) {
                best = Some((missed, room, table));
            }
        }
        best.map(|(_, _, t)| t)
    }

    /// Move one unit at a time to where it helps most, while it helps.
    fn climb(&mut self, plan: &ResolvedTaskTable, levels: &[Level]) -> ResolvedTaskTable {
        let mut best = plan.clone();
        let mut order: Vec<usize> = (0..levels.len()).collect();
        order.sort_by_key(|&i| best.tasks[levels[i].tasks[0]].priority.level());
        let mut missed = misses(&self.analyse(&best));
        while !missed.is_empty() {
            let mut step = None;
            for from in 0..order.len() {
                for to in 0..order.len() {
                    if from == to || levels[order[from]].fixed || self.spent() {
                        continue;
                    }
                    let mut o = order.clone();
                    let unit = o.remove(from);
                    o.insert(to, unit);
                    let Some(table) = self.ordered(plan, levels, &o) else {
                        continue;
                    };
                    let now = misses(&self.analyse(&table));
                    if better(&now, &missed) {
                        missed = now;
                        step = Some((o, table));
                    }
                }
            }
            let Some((o, table)) = step else {
                break;
            };
            (order, best) = (o, table);
        }
        best
    }

    /// The fixed levels, and the priorities free below, between and above
    /// them.
    fn gaps(&self, levels: &[Level]) -> (Vec<usize>, Vec<(i64, i64)>) {
        let fixed: Vec<usize> = (0..levels.len()).filter(|&i| levels[i].fixed).collect();
        let gaps: Vec<(i64, i64)> = (0..=fixed.len())
            .map(|g| {
                let above = g.checked_sub(1).map(|b| levels[fixed[b]].priority + 1);
                let below = fixed.get(g).map(|&f| levels[f].priority - 1);
                let (min, max) = (self.facts.band.min, self.facts.band.max);
                (
                    above.map_or(min, |a| a.max(min)),
                    below.map_or(max, |b| b.min(max)),
                )
            })
            .collect();
        (fixed, gaps)
    }

    /// The priority of each level in this order, from the lowest: as high as
    /// the band and the fixed level above allow. `None` when a gap between
    /// fixed levels has too few numbers.
    fn place(&self, levels: &[Level], order: &[usize]) -> Option<Vec<i64>> {
        let (_, gaps) = self.gaps(levels);
        let mut out: Vec<i64> = levels.iter().map(|l| l.priority).collect();
        let runs = order.split(|&i| levels[i].fixed);
        for (units, (min, max)) in runs.zip(gaps) {
            for (n, &i) in units.iter().rev().enumerate() {
                out[i] = max - n as i64;
                if out[i] < min {
                    return None;
                }
            }
        }
        Some(out)
    }
}

fn key(c: &sched_rta::ChainResponse) -> String {
    format!("{}/{}", c.scope_id, c.name)
}

pub(super) fn misses(r: &Responses) -> Vec<Miss> {
    let late = |w: Option<f64>, limit: f64| w.is_none_or(|w| w > limit + 1e-9);
    let paths = r.paths.iter().filter_map(|p| {
        let (w, limit) = (window(&p.outcome), p.max_latency_ms?);
        late(w, limit).then(|| Miss {
            what: format!("{}/{}", p.node, p.path),
            window_ms: w,
            limit_ms: limit,
            nodes: vec![p.node.clone()],
        })
    });
    let chains = r
        .chains
        .iter()
        .filter(|c| late(Some(c.total_ms), c.max_latency_ms))
        .map(|c| Miss {
            what: format!("event chain {}", c.name),
            window_ms: Some(c.total_ms),
            limit_ms: c.max_latency_ms,
            nodes: c.hops.iter().map(|h| h.0.clone()).collect(),
        });
    paths.chain(chains).collect()
}

/// The least share of a limit that is left over.
pub(super) fn least_room(r: &Responses) -> f64 {
    rooms(r).first().copied().unwrap_or(f64::INFINITY)
}

/// The share of each limit that is left over, the least first.
pub(super) fn rooms(r: &Responses) -> Vec<f64> {
    let left = |w: Option<f64>, limit: f64| w.map_or(f64::NEG_INFINITY, |w| 1.0 - w / limit);
    let paths = r
        .paths
        .iter()
        .filter_map(|p| Some(left(window(&p.outcome), p.max_latency_ms?)));
    let chains = r
        .chains
        .iter()
        .map(|c| left(Some(c.total_ms), c.max_latency_ms));
    let mut out: Vec<f64> = paths.chain(chains).collect();
    out.sort_by(f64::total_cmp);
    out
}

/// How many orders a CPU has.
fn orders(levels: &[Level]) -> usize {
    let fixed = levels.iter().filter(|l| l.fixed).count();
    (fixed + 1..=levels.len()).fold(1, |n: usize, i| n.saturating_mul(i))
}

/// Keep `table`'s order if it meets every limit, else change it to the best
/// one found.
pub fn search(table: &mut ResolvedTaskTable, facts: &Facts<'_>) -> Found {
    search_with(table, facts, FULL)
}

pub(super) fn search_with(
    table: &mut ResolvedTaskTable,
    facts: &Facts<'_>,
    effort: Effort,
) -> Found {
    let mut s = Search::new(facts, effort);
    let start = table.clone();
    let mut r = s.analyse(&start);
    let levels = s.levels(&start, &s.limits(&r, &BTreeMap::new()));
    let before = misses(&r);
    let mut found = Found {
        before: before.clone(),
        after: before,
        tried: 1,
        host_terms: facts.host.states_terms(),
        ..Default::default()
    };
    let mut plan = start.clone();
    let mut searched = BTreeSet::new();
    let mut tighter: BTreeMap<String, f64> = BTreeMap::new();
    for _ in 0..ROUNDS {
        let now = misses(&r);
        if now.is_empty() {
            break;
        }
        let late: BTreeSet<&String> = now.iter().flat_map(|m| &m.nodes).collect();
        let mut changed = false;
        for (&cpu, levels) in &levels {
            let n = levels.len();
            if n < 2
                || levels.iter().all(|l| l.fixed)
                || s.tried + n * (n + 1) / 2 > effort.most_plans
                || !levels
                    .iter()
                    .flat_map(|l| &l.tasks)
                    .flat_map(|&t| &plan.tasks[t].members)
                    .any(|m| late.contains(m))
            {
                continue;
            }
            searched.insert(cpu);
            let limits = s.limits(&r, &tighter);
            let Some(priorities) = s.arrange(&plan, levels, &limits) else {
                let units = levels.iter().filter(|l| !l.fixed).count();
                if !found.crowded.contains(&(cpu, units)) {
                    found.crowded.push((cpu, units));
                }
                continue;
            };
            for (level, to) in levels.iter().zip(priorities) {
                for &t in &level.tasks {
                    changed |= plan.tasks[t].priority.level() != Some(to);
                    set_priority(&mut plan.tasks[t], to);
                }
            }
            r = s.analyse(&plan);
        }
        let now = misses(&r);
        if better(&now, &found.after) {
            found.after = now;
            *table = plan.clone();
        }
        let mut tightened = false;
        for c in r.chains.iter().filter(|c| c.total_ms > c.max_latency_ms) {
            *tighter.entry(key(c)).or_insert(1.0) *= c.max_latency_ms / c.total_ms;
            tightened = true;
        }
        if !changed && !tightened {
            break;
        }
    }
    // What the above does not find: every order of a CPU where they are few,
    // else one unit at a time from the best plan. With several CPUs again,
    // since what one sends another changes with its order.
    for _ in 0..searched.len().min(2) {
        for cpu in &searched {
            if found.after.is_empty() || s.spent() {
                break;
            }
            let levels = &levels[cpu];
            let plan = if orders(levels) <= effort.every_order {
                found.every.insert(*cpu);
                s.every(table, levels)
            } else {
                Some(s.climb(table, levels))
            };
            if let Some(plan) = plan {
                let now = misses(&s.analyse(&plan));
                if better(&now, &found.after) {
                    found.after = now;
                    *table = plan;
                }
            }
        }
    }
    found.shared = levels.values().filter(|l| l.len() > 1).count();
    found.tried = s.tried;
    for (was, is) in start.tasks.iter().zip(&table.tasks) {
        if let (Some(from), Some(to)) = (was.priority.level(), is.priority.level())
            && from != to
        {
            found.moved.extend(was.members.iter().map(|m| Moved {
                node: m.clone(),
                from,
                to,
            }));
        }
    }
    for level in searched.iter().flat_map(|c| &levels[c]) {
        for &t in &level.tasks {
            if let Some(why) = s.fixed(&start.tasks[t]) {
                found
                    .fixed
                    .extend(start.tasks[t].members.iter().map(|m| (m.clone(), why)));
            }
        }
    }
    found
}

impl Found {
    fn held(&self) -> &'static str {
        if self.fixed.is_empty() {
            ""
        } else {
            ", with the units that may not be moved where they are"
        }
    }

    /// What the user is told: facts about the plan, and what is wrong with it.
    pub fn describe(&self) -> (Vec<String>, Vec<String>) {
        let list = |m: &[Miss]| m.iter().map(Miss::to_string).collect::<Vec<_>>().join("; ");
        let basis = if self.host_terms {
            "on the known facts, with the platform file's host terms"
        } else {
            "on the known facts, without the host's terms"
        };
        if self.before.is_empty() {
            let note = format!("{NAME}: {START}'s order meets every limit {basis}, and is kept");
            return (vec![note], vec![]);
        }
        let mut notes = vec![format!(
            "{NAME}: {START}'s order misses, {basis}: {}",
            list(&self.before)
        )];
        notes.extend(
            self.moved
                .iter()
                .map(|m| format!("{NAME}: {} moved from {} to {}", m.node, m.from, m.to)),
        );
        notes.extend(
            self.fixed
                .iter()
                .map(|(n, why)| format!("{NAME}: {n} was not moved: {why}")),
        );
        notes.extend(self.crowded.iter().map(|(cpu, n)| {
            format!(
                "{NAME}: CPU {cpu} was not searched: its {n} units need a priority each, and \
                 `rt_priority_band` has too few"
            )
        }));
        let mut warnings = vec![];
        if !self.after.is_empty() {
            // Every order of the one CPU whose order matters.
            let none = !self.placed
                && self.shared == 1
                && self.every.len() == 1
                && self.crowded.is_empty();
            let what = if none {
                format!("no order meets every limit; all were tried{}", self.held())
            } else {
                format!(
                    "no order was found that meets every limit, in {} plans analysed; that does \
                     not show there is none",
                    self.tried
                )
            };
            warnings.push(format!(
                "scheduling: {NAME}: {what}. Still missed, {basis}: {}",
                list(&self.after)
            ));
        }
        (notes, warnings)
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::{
        config::SchedApplyMode,
        ros::{
            launch_dump::LaunchDump,
            manifest_loader::{ContractSources, load_manifests},
            sched_loader::{DerivedSchedPlan, derive_sched_plan},
        },
    };

    const LAUNCH: &str = r#"<launch>
  <node pkg="p" exec="lidar" name="lidar" namespace="/p"/>
  <node pkg="p" exec="detect" name="detect" namespace="/p"/>
  <node pkg="p" exec="plan" name="plan" namespace="/p"/>
  <node pkg="p" exec="ctrl" name="ctrl" namespace="/c"/>
</launch>"#;

    /// lidar -> detect -> plan at 10 Hz, and ctrl beside it. In ms: ctrl's
    /// rate in Hz and limit, plan's limit, the chain's.
    fn contract(ctrl_hz: u32, ctrl: f64, plan: f64, chain: f64) -> String {
        format!(
            r#"
nodes:
  /p/lidar:
    pub: {{ scan: {{}} }}
    paths: {{ sample: {{ trigger: {{ timer: {{ rate: 10Hz }} }}, output: [scan], max_latency: 50ms }} }}
  /p/detect:
    sub: {{ scan: {{ link: local }} }}
    pub: {{ objects: {{}} }}
    paths: {{ detect: {{ trigger: {{ input: [scan] }}, output: [objects], max_latency: 100ms }} }}
  /p/plan:
    sub: {{ objects: {{ link: local }} }}
    pub: {{ path: {{}} }}
    paths: {{ plan: {{ trigger: {{ input: [objects] }}, output: [path], max_latency: {plan}ms }} }}
  /c/ctrl:
    pub: {{ cmd: {{}} }}
    paths: {{ tick: {{ trigger: {{ timer: {{ rate: {ctrl_hz}Hz }} }}, output: [cmd], max_latency: {ctrl}ms }} }}
links: {{ local: {{ max_transport: 500us }} }}
event_chains:
  see: {{ trigger: {{ input: [/p/scan] }}, output: [/p/path], max_latency: {chain}ms }}
topics:
  /p/scan: {{ type: std_msgs/msg/Header, pub: [/p/lidar/scan], sub: [/p/detect/scan] }}
  /p/objects: {{ type: std_msgs/msg/Header, pub: [/p/detect/objects], sub: [/p/plan/objects] }}
  /p/path: {{ type: std_msgs/msg/Header, pub: [/p/plan/path] }}
  /c/cmd: {{ type: std_msgs/msg/Header, pub: [/c/ctrl/cmd] }}
"#
        )
    }

    const NODES: [&str; 4] = ["/p/lidar", "/p/detect", "/p/plan", "/c/ctrl"];

    /// The work of each of [`NODES`] in ms, all on CPU 4.
    fn platform(rule: &str, work: [f64; 4]) -> String {
        let mut s = format!(
            "target: posix\npriority_assignment: {rule}\nresources: \
             {{ rt_priority_band: {{ min: 10, max: 40 }} }}\noverrides:\n"
        );
        for (n, w) in NODES.iter().zip(work) {
            s += &format!("  {n}: {{ core: 4, budget: {}us }}\n", (w * 1e3) as u64);
        }
        s
    }

    struct Checked {
        plan: DerivedSchedPlan,
        /// Limits missed on the known facts.
        missed: Vec<String>,
    }

    impl Checked {
        fn priority(&self, node: &str) -> i64 {
            let has = |t: &&ResolvedTask| t.members.iter().any(|m| m == node);
            let task = self.plan.plan.tasks.iter().find(has).unwrap();
            if let Some(PosixSched::Fifo { priority }) = task.posix.as_ref().map(|p| &p.sched) {
                assert_eq!(Some(i64::from(*priority)), task.priority.level(), "{node}");
            }
            task.priority.level().unwrap()
        }
        fn priorities(&self) -> [i64; 4] {
            NODES.map(|n| self.priority(n))
        }
    }

    /// A launch, its contract and its platform file, read once.
    pub(crate) struct Loaded {
        pub dir: tempfile::TempDir,
        pub dump: LaunchDump,
        pub index: ManifestIndex,
    }

    pub(crate) fn load(launch: &str, contract: &str) -> Loaded {
        load_in(launch, contract, Default::default())
    }

    fn load_in(
        launch: &str,
        contract: &str,
        composable_processes: crate::ros::composable_processes::ComposableProcesses,
    ) -> Loaded {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("t.launch.xml");
        std::fs::write(&path, launch).unwrap();
        std::fs::write(dir.path().join("t.contract.yaml"), contract).unwrap();
        let record = crate::verbs::parse_launch_file(&path, Default::default()).unwrap();
        let dump: LaunchDump =
            serde_json::from_str(&serde_json::to_string(&record).unwrap()).unwrap();
        let index = load_manifests(
            &dump,
            &ContractSources {
                target: Default::default(),
                overlays: Vec::new(),
                provider: true,
                lock: Default::default(),
                composable_processes,
                supervision: None,
                realization: None,
            },
        )
        .unwrap();
        assert!(
            index.load_diagnostics.is_empty(),
            "{:?}",
            index.load_diagnostics
        );
        Loaded { dir, dump, index }
    }

    impl Loaded {
        pub(crate) fn plan(&self, platform: &str) -> (DerivedSchedPlan, Costs) {
            let path = self.dir.path().join("p.yaml");
            std::fs::write(&path, platform).unwrap();
            let file = ros_launch_manifest_sched::parse_platform_file(&path).unwrap();
            let mode = SchedApplyMode::Warn;
            let plan = derive_sched_plan(&self.dump, Some(&self.index), &path, "posix", mode);
            (plan.unwrap(), Costs::of(&file))
        }

        /// The limits a table misses on the known facts.
        pub(crate) fn missed(
            &self,
            graph: &GlobalDataflowGraph,
            table: &ResolvedTaskTable,
            costs: &Costs,
        ) -> Vec<Miss> {
            self.missed_on(graph, table, costs, &Host::default())
        }

        /// The same with a host's terms.
        fn missed_on(
            &self,
            graph: &GlobalDataflowGraph,
            table: &ResolvedTaskTable,
            costs: &Costs,
            host: &Host,
        ) -> Vec<Miss> {
            misses(&sched_rta::responses_of(
                &self.index,
                graph,
                table,
                "posix",
                costs,
                host,
                &Containers::of(&self.dump, self.index.composable_processes.stock()),
                &CallbackRanks::default(),
            ))
        }
    }

    /// The search and the check judge the same executor and the same host terms:
    /// by rank `a` waits for one other callback, in a stock container for both,
    /// and where the platform file states what waking for a timer costs, for that.
    #[test]
    fn plans_are_compared_in_the_container_mode_and_with_the_release_overhead() {
        use crate::ros::composable_processes::ComposableProcesses;
        let launch = r#"<launch>
  <node_container pkg="rclcpp_components" exec="component_container" name="box" namespace="/">
    <composable_node pkg="p" plugin="A" name="a"/>
    <composable_node pkg="p" plugin="B" name="b"/>
    <composable_node pkg="p" plugin="C" name="c"/>
  </node_container>
</launch>"#;
        let mut contract = String::from("nodes:\n");
        for (n, rate, max) in [("a", 20, 6), ("b", 10, 90), ("c", 10, 90)] {
            contract += &format!(
                "  {n}:\n    pub: {{ o: {{}} }}\n    paths: {{ tick: {{ trigger: {{ timer: \
                 {{ rate: {rate}Hz }} }}, output: [o], max_latency: {max}ms }} }}\n"
            );
        }
        contract += "topics:\n";
        for n in ["a", "b", "c"] {
            contract += &format!("  {n}: {{ type: std_msgs/msg/Header, pub: [{n}/o] }}\n");
        }
        let start = |processes, measured: &str| {
            let plan = format!(
                "target: posix\npriority_assignment: {NAME}\nresources: {{ rt_priority_band: \
                 {{ min: 10, max: 40 }} }}\noverrides:\n  a: {{ core: 4, budget: 1ms }}\n  \
                 b: {{ core: 4, budget: 4ms }}\n  c: {{ core: 4, budget: 4ms }}\n  \
                 box: {{ core: 4 }}\n{measured}"
            );
            let (plan, _) = load_in(launch, &contract, processes).plan(&plan);
            plan.notes.join("\n")
        };
        let kept = format!("{START}'s order meets every limit");
        let notes = start(ComposableProcesses::None, "");
        assert!(notes.contains(&kept), "{notes}");
        let notes = start(ComposableProcesses::Stock, "");
        assert!(!notes.contains(&kept), "{notes}");
        let overhead = "measured:\n  posix:\n    overheads:\n      release: { max: 1ms, source: stated, run: r }\n";
        let notes = start(ComposableProcesses::None, overhead);
        assert!(!notes.contains(&kept), "{notes}");
    }

    fn check(contract: &str, platform: &str) -> Checked {
        let l = load(LAUNCH, contract);
        let (plan, budgets) = l.plan(platform);
        let missed = l.missed(&build_global_graph(&l.index), &plan.plan, &budgets);
        Checked {
            missed: missed.iter().map(|m| m.what.clone()).collect(),
            plan,
        }
    }

    const A: [f64; 4] = [2.0, 30.0, 5.0, 2.0];
    fn system_a() -> String {
        contract(100, 10.0, 60.0, 200.0)
    }
    const B: [f64; 4] = [2.0, 20.0, 5.0, 12.0];
    fn system_b() -> String {
        contract(10, 45.0, 100.0, 70.0)
    }

    /// Each rule breaks the system the other schedules; the search schedules
    /// both.
    #[test]
    fn it_schedules_what_each_rule_breaks() {
        let missed = |c: &str, rule: &str, w| check(c, &platform(rule, w)).missed;
        assert_eq!(missed(&system_a(), "chain_aware", A), ["/c/ctrl/tick"]);
        assert!(missed(&system_a(), "deadline_monotonic", A).is_empty());
        assert!(missed(&system_b(), "chain_aware", B).is_empty());
        assert_eq!(
            missed(&system_b(), "deadline_monotonic", B),
            ["event chain see"]
        );
        for (c, w) in [(system_a(), A), (system_b(), B)] {
            let found = check(&c, &platform(NAME, w));
            assert!(found.missed.is_empty(), "{:?}", found.missed);
            assert!(!found.plan.warnings.iter().any(|w| w.contains(NAME)));
        }
    }

    #[test]
    fn an_order_that_meets_every_limit_is_kept() {
        let rule = check(&system_b(), &platform("chain_aware", B));
        let kept = check(&system_b(), &platform(NAME, B));
        assert_eq!(rule.priorities(), kept.priorities());
        assert_eq!(rule.plan.provenance, kept.plan.provenance);
        assert!(kept.plan.notes.iter().any(|n| n.contains("and is kept")));
    }

    /// `chain_aware`'s order meets every limit of the callbacks alone, and
    /// misses one once the kernel's release latency is charged. A search that
    /// is not told the term keeps that order.
    #[test]
    fn a_host_term_of_the_platform_file_changes_the_order() {
        let l = load(LAUNCH, &contract(10, 40.0, 100.0, 100.0));
        let graph = build_global_graph(&l.index);
        let plain = platform(NAME, B);
        let stating = |target: &str| {
            format!(
                "{plain}measured:\n  {target}:\n    kernel_release_latency: \
                 {{ max: 3ms, source: stated, run: test }}\n"
            )
        };
        let read = |text: &str| {
            let path = l.dir.path().join("host.yaml");
            std::fs::write(&path, text).unwrap();
            let file = ros_launch_manifest_sched::parse_platform_file(&path).unwrap();
            Host::for_search("posix", &file.measured)
        };
        let host = read(&stating("posix"));
        let says = |p: &DerivedSchedPlan, t: &str| p.notes.iter().any(|n| n.contains(t));

        let (without, budgets) = l.plan(&plain);
        assert!(says(&without, "without the host's terms, and is kept"));
        let late = l.missed_on(&graph, &without.plan, &budgets, &host);
        assert_eq!(late[0].what, "/c/ctrl/tick", "{late:?}");

        let (with, _) = l.plan(&stating("posix"));
        assert!(says(
            &with,
            "order misses, on the known facts, with the platform file's host terms: /c/ctrl/tick"
        ));
        assert!(l.missed_on(&graph, &with.plan, &budgets, &host).is_empty());
        assert!(!with.warnings.iter().any(|w| w.contains(NAME)));

        // Another target's terms are not this one's.
        let other = stating("board");
        assert!(!read(&other).states_terms());
        assert_eq!(l.plan(&other).0.plan, without.plan);
    }

    /// #344: an executor that takes 0.1 ms to go to sleep lets a more urgent
    /// node make its timer late. The search counts that where it is stated, and
    /// finds an order that meets every limit with it.
    #[test]
    fn how_late_a_timer_can_be_set_changes_the_order() {
        let l = load(LAUNCH, &system_b());
        let graph = build_global_graph(&l.index);
        let plain = platform(NAME, B);
        let stating = plain.replace("us }", "us, sleep_setup: 100us }");
        let (without, _) = l.plan(&plain);
        let (with, costs) = l.plan(&stating);
        let late = l.missed(&graph, &without.plan, &costs);
        assert_eq!(late[0].what, "/c/ctrl/tick", "{late:?}");
        let still = l.missed(&graph, &with.plan, &costs);
        assert!(still.is_empty(), "{still:?}");
        let punctual = plain.replace("us }", "us, sleep_setup: 0us }");
        assert_eq!(l.plan(&punctual).0.plan, without.plan);
    }

    #[test]
    fn a_moved_unit_says_from_where_and_what_forced_it() {
        let found = check(&system_a(), &platform(NAME, A));
        assert_eq!(found.priority("/c/ctrl"), 40);
        let says = |t: &str| found.plan.notes.iter().any(|n| n.contains(t));
        assert!(says(
            "order misses, on the known facts, without the host's terms: /c/ctrl/tick"
        ));
        assert!(
            says("/c/ctrl moved from 37 to 40"),
            "{:?}",
            found.plan.notes
        );
        assert_eq!(
            found.plan.provenance["/c/ctrl"].to_string(),
            "derived(response_time: moved from 37 -> prio 40)"
        );
    }

    /// The order cannot be right with ctrl held at the bottom, and the
    /// override stays.
    #[test]
    fn an_override_is_never_changed() {
        let held = platform(NAME, A).replace(
            "/c/ctrl: { core: 4,",
            "/c/ctrl: { core: 4, sched_class: SCHED_FIFO, priority: 10,",
        );
        let found = check(&system_a(), &held);
        assert_eq!(found.priority("/c/ctrl"), 10);
        assert!(!found.missed.is_empty());
        let w = &found.plan.warnings;
        assert!(
            w.iter()
                .any(|w| w.contains("no order meets every limit") && w.contains("/c/ctrl/tick"))
        );
        // Held at 38, units fit below it, and the search puts them there.
        let found = check(&system_a(), &held.replace("priority: 10", "priority: 38"));
        assert_eq!(found.priority("/c/ctrl"), 38);
        assert!(
            found.missed.is_empty(),
            "{:?} {:?}",
            found.missed,
            found.priorities()
        );
        assert!(found.priority("/p/detect") < 38);
    }

    #[test]
    fn a_unit_without_a_cost_keeps_its_priority() {
        let p = platform(NAME, A).replace(", budget: 5000us", "");
        let rule = check(&system_a(), &p.replace(NAME, "chain_aware"));
        let found = check(&system_a(), &p);
        assert_eq!(found.priority("/p/plan"), rule.priority("/p/plan"));
        assert!(
            found
                .plan
                .notes
                .iter()
                .any(|n| n.contains("/p/plan was not moved"))
        );
    }

    /// lidar and ctrl, both at 10 Hz and outside any chain, share a priority
    /// under the rule. They part when their limits differ, and stay together
    /// when nothing tells them apart.
    #[test]
    fn a_tie_parts_only_where_the_facts_differ() {
        let c = |ctrl: f64| {
            contract(10, ctrl, 60.0, 200.0)
                .lines()
                .filter(|l| !l.contains("see:") && !l.starts_with("event_chains"))
                .collect::<Vec<_>>()
                .join("\n")
        };
        // Same limit, cost and rate: 50 ms, 12 ms, 10 Hz.
        let work = [12.0, 30.0, 25.0, 12.0];
        let tied = check(&c(50.0), &platform(NAME, work));
        assert_eq!(tied.priority("/p/lidar"), tied.priority("/c/ctrl"));
        let rule = check(&c(13.0), &platform("chain_aware", work));
        assert_eq!(rule.priority("/p/lidar"), rule.priority("/c/ctrl"));
        assert!(!rule.missed.is_empty());
        let parted = check(&c(13.0), &platform(NAME, work));
        assert!(parted.priority("/c/ctrl") > parted.priority("/p/lidar"));
        assert!(
            !parted.missed.contains(&"/c/ctrl/tick".to_string()),
            "{:?}",
            parted.missed
        );
    }

    #[test]
    fn a_band_too_small_is_named() {
        let p = platform(NAME, A).replace("max: 40", "max: 12");
        let found = check(&system_a(), &p);
        assert!(
            found
                .plan
                .notes
                .iter()
                .any(|n| n.contains("CPU 4 was not searched"))
        );
        assert!(
            found
                .plan
                .warnings
                .iter()
                .any(|w| w.contains("no order was found"))
        );
    }

    pub(crate) fn all_orders(n: usize) -> Vec<Vec<usize>> {
        if n == 0 {
            return vec![vec![]];
        }
        let mut out = vec![];
        for o in all_orders(n - 1) {
            for at in 0..n {
                let mut o = o.clone();
                o.insert(at, n - 1);
                out.push(o);
            }
        }
        out
    }

    /// xorshift, so that a system can be named by its number.
    struct Random(u64);

    impl Random {
        fn next(&mut self, from: f64, to: f64) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            from + (to - from) * ((self.0 >> 11) as f64 / (1u64 << 53) as f64)
        }
        fn pick<T: Copy>(&mut self, of: &[T]) -> T {
            of[self.next(0.0, of.len() as f64) as usize]
        }
    }

    pub(crate) struct System {
        pub launch: String,
        pub contract: String,
        pub nodes: Vec<(String, u64)>,
    }

    /// `n` nodes on one CPU: one chain or two, of a timer and what its
    /// messages release, and timers beside them.
    /// `cpus` times the load of one CPU.
    pub(crate) fn system_on(seed: u64, n: usize, cpus: f64) -> System {
        shaped(seed, n, cpus, false)
    }

    /// `fork`: the first chain has four nodes or more, and two branches from
    /// its first node to a join. The join runs for each message, or for each
    /// pair of them (`sync:`).
    fn shaped(seed: u64, n: usize, cpus: f64, fork: bool) -> System {
        let mut r = Random(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        for _ in 0..8 {
            r.next(0.0, 1.0);
        }
        let first = 2 + r.next(0.0, (n - 1) as f64) as usize;
        let (first, join, pairs) = if fork {
            let first = 4 + r.next(0.0, (n - 3) as f64) as usize;
            // One node on each branch, or two on the first.
            let join = 3 + usize::from(first > 4 && r.next(0.0, 1.0) < 0.5);
            (first, join, r.next(0.0, 1.0) < 0.5)
        } else {
            (first, usize::MAX, false)
        };
        // Whose messages release node `i` of the first chain.
        let from = |i: usize| match i {
            _ if join == usize::MAX || i > join => vec![i - 1],
            _ if i == join => vec![join - 2, join - 1],
            _ if i == join - 1 => vec![0],
            _ => vec![i - 1],
        };
        let second = if n - first >= 2 && r.next(0.0, 1.0) < 0.5 {
            n - first
        } else {
            0
        };
        let load = cpus * r.next(0.35, 0.9);
        let parts: Vec<f64> = (0..n).map(|_| r.next(0.1, 1.0)).collect();
        let whole: f64 = parts.iter().sum();
        let (mut nodes, mut chains, mut topics) = (String::new(), String::new(), String::new());
        let mut out = vec![];
        let mut period = 0.0;
        let mut spent = 0.0;
        for (i, part) in parts.iter().enumerate() {
            let starts = i == 0 || i >= first && (second == 0 || i == first);
            if starts {
                period = r.pick(&[10.0, 20.0, 40.0, 50.0, 100.0]);
                spent = 0.0;
            }
            let work = (load * part / whole).min(0.9) * period;
            let work = work.max(0.05);
            spent += work;
            // A limit from tight to a whole period.
            let limit = (work + (period - work) * r.next(0.05, 1.0)).max(work * 1.05);
            let inputs: Vec<String> = match i {
                _ if starts => vec![],
                _ if i < first => from(i).iter().map(|f| format!("i{f}")).collect(),
                _ => vec![format!("i{}", i - 1)],
            };
            let subs: Vec<String> = inputs
                .iter()
                .map(|i| format!("{i}: {{ link: local }}"))
                .collect();
            let input = format!("    sub: {{ {} }}\n", subs.join(", "));
            let trigger = if starts {
                format!("{{ timer: {{ rate: {}Hz }} }}", 1000.0 / period)
            } else {
                format!("{{ input: [{}] }}", inputs.join(", "))
            };
            let trigger = if i == join && pairs {
                format!("{trigger}, sync: {{ policy: exact, max_interval: 200ms }}")
            } else {
                trigger
            };
            nodes += &format!(
                "  /n{i}:\n{}    pub: {{ o: {{}} }}\n    paths: {{ p: {{ trigger: {trigger}, \
                 output: [o], max_latency: {limit:.3}ms }} }}\n",
                if starts { "" } else { &input }
            );
            let chain = i < first || second > 0;
            let last = i + 1 == first || i + 1 == n;
            let sub = if i < first && !last {
                let to: Vec<String> = (i + 1..first)
                    .filter(|&t| from(t).contains(&i))
                    .map(|t| format!("/n{t}/i{i}"))
                    .collect();
                format!(", sub: [{}]", to.join(", "))
            } else if chain && !last {
                format!(", sub: [/n{}/i{i}]", i + 1)
            } else {
                String::new()
            };
            topics += &format!("  /n{i}/o: {{ type: std_msgs/msg/Header, pub: [/n{i}/o]{sub} }}\n");
            if chain && last {
                let from = if i < first { 0 } else { first };
                let limit = spent * r.next(1.05, 3.0);
                chains += &format!(
                    "  c{from}: {{ trigger: {{ input: [/n{from}/o] }}, output: [/n{i}/o], \
                     max_latency: {limit:.3}ms }}\n"
                );
            }
            out.push((format!("/n{i}"), (work * 1e3) as u64));
        }
        let launch = (0..n)
            .map(|i| format!("  <node pkg=\"p\" exec=\"n{i}\" name=\"n{i}\"/>\n"))
            .collect::<String>();
        System {
            launch: format!("<launch>\n{launch}</launch>"),
            contract: format!(
                "nodes:\n{nodes}links: {{ local: {{ max_transport: 100us }} }}\n\
                 event_chains:\n{chains}topics:\n{topics}"
            ),
            nodes: out,
        }
    }

    #[derive(Default, Debug)]
    struct Tally {
        systems: usize,
        possible: usize,
        rule: usize,
        found: usize,
        /// By the search without its step that tries every order.
        alone: usize,
        /// Systems that the search without that step does not find.
        needed: Vec<u64>,
        missed: Vec<u64>,
    }

    /// Against every order: a plan the search calls right is right, and it
    /// never misses more than `chain_aware`. How often it finds an order
    /// where one exists is counted, not promised.
    fn compare(n: usize, seeds: std::ops::Range<u64>, fork: bool) -> Tally {
        let mut out = Tally::default();
        for seed in seeds {
            let s = shaped(seed, n, 1.0, fork);
            let l = load(&s.launch, &s.contract);
            let graph = build_global_graph(&l.index);
            let platform = |rule: &str| {
                let mut p = format!(
                    "target: posix\npriority_assignment: {rule}\nresources: \
                     {{ rt_priority_band: {{ min: 10, max: 40 }} }}\noverrides:\n"
                );
                for (node, us) in &s.nodes {
                    p += &format!("  {node}: {{ core: 4, budget: {us}us }}\n");
                }
                p
            };
            let (rule, budgets) = l.plan(&platform(START));
            let by_rule = l.missed(&graph, &rule.plan, &budgets);
            let (got, _) = l.plan(&platform(NAME));
            let after = l.missed(&graph, &got.plan, &budgets);
            let mut alone = rule.plan.clone();
            let facts = Facts {
                index: &l.index,
                target: "posix",
                costs: &budgets,
                containers: &Containers::of(&l.dump, l.index.composable_processes.stock()),
                ranks: &CallbackRanks::default(),
                band: PriorityBand { min: 10, max: 40 },
                pinned: &BTreeSet::new(),
                host: &Host::default(),
            };
            let none = Effort {
                every_order: 0,
                ..FULL
            };
            let without = search_with(&mut alone, &facts, none);
            out.alone += usize::from(without.after.is_empty());
            let claims = !got.warnings.iter().any(|w| w.contains("Still missed"));
            assert_eq!(claims, after.is_empty(), "system {seed} of {n}");
            assert!(
                !better(&by_rule, &after),
                "system {seed} of {n}: worse than the rule"
            );
            let possible = after.is_empty()
                || all_orders(n).iter().any(|o| {
                    let mut t = rule.plan.clone();
                    for task in t.tasks.iter_mut().filter(|t| t.members.len() == 1) {
                        let i = s.nodes.iter().position(|(n, _)| *n == task.members[0]);
                        set_priority(task, 10 + o[i.unwrap()] as i64);
                    }
                    l.missed(&graph, &t, &budgets).is_empty()
                });
            out.systems += 1;
            out.possible += usize::from(possible);
            out.rule += usize::from(by_rule.is_empty());
            out.found += usize::from(after.is_empty());
            if possible && !without.after.is_empty() {
                out.needed.push(seed);
            }
            if possible && !after.is_empty() {
                out.missed.push(seed);
            }
        }
        out
    }

    #[test]
    fn against_every_order() {
        let t = compare(4, 0..30, false);
        println!("{t:?}");
        assert!(t.found > t.rule, "no system tested the search");
        assert_eq!(t.found, t.possible, "every order of four is tried");
        // #46: and where a chain forks and joins, although a chain's limit is
        // shared out along its slowest branch alone.
        let t = compare(4, 0..60, true);
        println!("{t:?}");
        assert!(t.found > t.rule, "no forked system tested the search");
        assert_eq!((t.found, t.alone), (t.possible, t.possible));
    }

    /// #46: a fork counts its slowest branch and never their sum, and slowest
    /// is by response time: /quick states the shorter limit and runs last.
    #[test]
    fn a_fork_counts_the_branch_with_the_longest_response() {
        let node = |name: &str, sub: &str, trigger: &str, limit: u32| {
            format!(
                "  /{name}: {{ {sub}pub: {{ o: {{}} }}, paths: {{ p: {{ trigger: {trigger}, \
                 output: [o], max_latency: {limit}ms }} }} }}\n"
            )
        };
        let one = "sub: { i: { link: l } }, ";
        let two = "sub: { a: { link: l }, b: { link: l } }, ";
        let pair = "{ input: [a, b] }, sync: { policy: exact, max_interval: 90ms }";
        let topic = |name: &str, subs: &str| {
            format!("  /{name}/o: {{ type: std_msgs/msg/Header, pub: [/{name}/o]{subs} }}\n")
        };
        let nodes = ["src", "slow", "quick", "join"];
        let launch: String = nodes
            .iter()
            .map(|n| format!("<node pkg=\"p\" exec=\"{n}\" name=\"{n}\"/>"))
            .collect();
        let chain = |limit: f64| {
            let contract = String::from("nodes:\n")
                + &node("src", "", "{ timer: { rate: 10Hz } }", 90)
                + &node("slow", one, "{ input: [i] }", 30)
                + &node("quick", one, "{ input: [i] }", 25)
                + &node("join", two, pair, 60)
                + "links: { l: { max_transport: 100us } }\nevent_chains:\n"
                + &format!(
                    "  c: {{ trigger: {{ input: [/src/o] }}, output: [/join/o], \
                     max_latency: {limit}ms }}\ntopics:\n"
                )
                + &topic("src", ", sub: [/slow/i, /quick/i]")
                + &topic("slow", ", sub: [/join/a]")
                + &topic("quick", ", sub: [/join/b]")
                + &topic("join", "");
            let l = load(&format!("<launch>{launch}</launch>"), &contract);
            let (plan, budgets) = l.plan(
                "target: posix\npriority_assignment: manual\noverrides:\n  \
                 src: { sched_class: SCHED_FIFO, priority: 38, core: 4, budget: 1ms }\n  \
                 slow: { sched_class: SCHED_FIFO, priority: 39, core: 4, budget: 10ms }\n  \
                 quick: { sched_class: SCHED_FIFO, priority: 37, core: 4, budget: 8ms }\n  \
                 join: { sched_class: SCHED_FIFO, priority: 40, core: 4, budget: 2ms }\n",
            );
            l.missed(&build_global_graph(&l.index), &plan.plan, &budgets)
        };
        // /quick 21.3 ms (the source, both branches, one run of /join and what
        // three messages take) and /join 4 ms, and two links. The sum of both
        // branches is past 35.
        let late = chain(25.4);
        assert_eq!(late.len(), 1, "{late:?}");
        assert!((late[0].window_ms.unwrap() - 25.5).abs() < 1e-6, "{late:?}");
        assert_eq!(chain(25.6), []);
    }

    /// The figures in docs/design/linux-rt-mapper.md: `cargo test --release
    /// -p ros-launch-resolve every_order_at_length -- --ignored --nocapture`.
    #[test]
    #[ignore = "a minute or more"]
    fn against_every_order_at_length() {
        // In parts, so that the machine's CPUs share the work.
        const PARTS: u64 = 4;
        std::thread::scope(|s| {
            for (n, systems, fork) in [
                (3, 800, false),
                (4, 800, false),
                (5, 400, false),
                (6, 80, false),
                (4, 800, true),
                (5, 400, true),
                (6, 80, true),
            ] {
                s.spawn(move || {
                    let part = systems / PARTS;
                    let parts: Vec<Tally> = std::thread::scope(|s| {
                        (0..PARTS)
                            .map(|k| s.spawn(move || compare(n, k * part..(k + 1) * part, fork)))
                            .collect::<Vec<_>>()
                            .into_iter()
                            .map(|h| h.join().unwrap())
                            .collect()
                    });
                    let sum = |f: fn(&Tally) -> usize| parts.iter().map(f).sum::<usize>();
                    println!(
                        "{n} nodes{}: {} systems, an order exists for {}; {START} {}, the search \
                         {}, without trying every order {} (not {:?})",
                        if fork { ", forked" } else { "" },
                        sum(|t| t.systems),
                        sum(|t| t.possible),
                        sum(|t| t.rule),
                        sum(|t| t.found),
                        sum(|t| t.alone),
                        parts.iter().flat_map(|t| &t.needed).collect::<Vec<_>>(),
                    );
                });
            }
        });
    }
}
