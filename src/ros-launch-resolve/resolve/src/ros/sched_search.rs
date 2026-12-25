//! `priority_assignment: response_time`: `chain_aware`'s order, kept when the
//! response-time analysis meets every limit, and searched otherwise.
//! Design: `docs/design/linux-rt-mapper.md`.
//!
//! **The search needs no proof.** Whatever order it finds is analysed again as
//! a whole, and only that result counts. A mistake here costs a bound and does
//! not make a false one.
//!
//! **It reads no host.** `launch` and `check` must choose the same plan, and
//! `launch` takes no `--host`. So every response here is the window that the
//! known facts give, not a bound. That is why the search leaves the most room
//! it can: the host's terms come on top.
//!
//! Units on one CPU are ordered; no unit changes its CPU. A unit is a thread
//! with a priority of its own. Units that the rule ties are separate where
//! their limit, cost or rate differs, and stay at one priority where all are
//! equal: no name decides who runs first (rlm design issue 53).

use super::{
    callback_ranks::CallbackRanks,
    host_terms::Host,
    manifest_graph::{GlobalDataflowGraph, build_global_graph},
    manifest_loader::ManifestIndex,
    sched_loader::{Containers, budget_for},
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
const MOST_PLANS: usize = 5_000;

/// What the search reads besides the plan.
pub struct Facts<'a> {
    pub index: &'a ManifestIndex,
    pub target: &'a str,
    pub budgets: &'a BTreeMap<String, u64>,
    pub containers: &'a Containers,
    pub ranks: &'a CallbackRanks,
    pub band: PriorityBand,
    /// Nodes whose policy or priority an override states.
    pub pinned: &'a BTreeSet<String>,
}

/// A limit the known facts already break.
#[derive(Debug, Clone, PartialEq)]
pub struct Miss {
    /// `/node/path` or `event chain <name>`.
    pub what: String,
    /// `None` when the CPU has no time left for it.
    pub window_ms: Option<f64>,
    pub limit_ms: f64,
    nodes: Vec<String>,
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
    /// What `chain_aware`'s order misses. Empty: that order is the plan.
    pub before: Vec<Miss>,
    /// What the plan misses.
    pub after: Vec<Miss>,
    pub moved: Vec<Moved>,
    /// Units on a searched CPU that the search may not move, and why.
    pub fixed: Vec<(String, &'static str)>,
    /// CPUs with more units than the band has numbers for, and how many.
    pub crowded: Vec<(u32, usize)>,
    /// Plans analysed.
    pub tried: usize,
}

/// Units of one CPU that share a priority, or one alone.
#[derive(Debug, Clone)]
struct Level {
    tasks: Vec<usize>,
    priority: i64,
    fixed: bool,
}

type Hop = (String, String);

struct Search<'a> {
    facts: &'a Facts<'a>,
    graph: GlobalDataflowGraph,
    host: Host,
    tried: usize,
}

/// How bad a plan is: limits missed, then how far past them.
fn score(misses: &[Miss]) -> (usize, f64) {
    let over = misses
        .iter()
        .map(|m| m.window_ms.map_or(1e6, |w| w / m.limit_ms.max(1e-6)))
        .sum();
    (misses.len(), over)
}

fn better(a: &[Miss], b: &[Miss]) -> bool {
    let ((n, x), (m, y)) = (score(a), score(b));
    n < m || (n == m && x < y - 1e-9)
}

fn window(outcome: &Outcome) -> Option<f64> {
    match outcome {
        Outcome::Bounded(x) => Some(*x as f64 / 1e6),
        Outcome::Unbounded { known, .. } => known.map(|x| x as f64 / 1e6),
        Outcome::Overloaded => None,
    }
}

fn set_priority(task: &mut ResolvedTask, to: i64) {
    task.priority = to.into();
    if let Some(PosixSched::Fifo { priority } | PosixSched::Rr { priority }) =
        task.posix.as_mut().map(|p| &mut p.sched)
    {
        *priority = to as i32;
    }
}

impl Search<'_> {
    fn analyse(&mut self, table: &ResolvedTaskTable) -> Responses {
        self.tried += 1;
        let f = self.facts;
        sched_rta::responses_of(
            f.index,
            &self.graph,
            table,
            f.target,
            f.budgets,
            &self.host,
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
        let shares = f.index.executor_of.contains_key(node) && !f.index.process_per_composable;
        if f.pinned.contains(node) {
            Some("an override states its policy or priority")
        } else if task.sched_class.as_deref() != Some("SCHED_FIFO") {
            Some("it is not SCHED_FIFO")
        } else if container || shares {
            Some("its container's thread runs it")
        } else if budget_for(f.budgets, node).is_none() {
            Some("its execution time is not stated (`budget`)")
        } else {
            None
        }
    }

    /// What tells a unit from another at its priority: its least limit, its
    /// cost and its timers' rates.
    fn facts_of(&self, task: &ResolvedTask, limits: &BTreeMap<Hop, f64>) -> (u64, u64, Vec<u64>) {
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
            .filter_map(|n| budget_for(self.facts.budgets, n))
            .sum();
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
        type Key = (i64, bool, std::cmp::Reverse<(u64, u64, Vec<u64>)>);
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
    fn limits(&self, r: &Responses, tighter: &BTreeMap<String, f64>) -> BTreeMap<Hop, f64> {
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
                    let us = budget_for(self.facts.budgets, &h.0).unwrap_or(0);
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
        let mut out: Vec<i64> = levels.iter().map(|l| l.priority).collect();
        for (g, units) in filled.iter().enumerate() {
            for (n, &i) in units.iter().rev().enumerate() {
                out[i] = gaps[g].1 - n as i64;
            }
        }
        Some(out)
    }
}

fn key(c: &sched_rta::ChainResponse) -> String {
    format!("{}/{}", c.scope_id, c.name)
}

fn misses(r: &Responses) -> Vec<Miss> {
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

/// Keep `table`'s order if it meets every limit, else change it to the best
/// one found.
pub fn search(table: &mut ResolvedTaskTable, facts: &Facts<'_>) -> Found {
    let mut s = Search {
        facts,
        graph: build_global_graph(facts.index),
        host: Host::default(),
        tried: 0,
    };
    let start = table.clone();
    let mut r = s.analyse(&start);
    let levels = s.levels(&start, &s.limits(&r, &BTreeMap::new()));
    let before = misses(&r);
    let mut found = Found {
        before: before.clone(),
        after: before,
        tried: 1,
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
                || s.tried + n * (n + 1) / 2 > MOST_PLANS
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
    /// What the user is told: facts about the plan, and what is wrong with it.
    pub fn describe(&self) -> (Vec<String>, Vec<String>) {
        let list = |m: &[Miss]| m.iter().map(Miss::to_string).collect::<Vec<_>>().join("; ");
        let basis = "on the known facts, without the host's terms";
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
            warnings.push(format!(
                "scheduling: {NAME}: no order was found that meets every limit, in {} plans \
                 analysed; that does not show there is none. Still missed: {}",
                self.tried,
                list(&self.after)
            ));
        }
        (notes, warnings)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        config::SchedApplyMode,
        ros::{
            launch_dump::LaunchDump,
            manifest_loader::{ContractSources, load_manifests},
            sched_loader::{DerivedSchedPlan, derive_sched_plan, posix_budgets},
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

    fn check(contract: &str, platform: &str) -> Checked {
        let dir = tempfile::tempdir().unwrap();
        let at = |name: &str, text: &str| {
            let p = dir.path().join(name);
            std::fs::write(&p, text).unwrap();
            p
        };
        let launch = at("t.launch.xml", LAUNCH);
        at("t.contract.yaml", contract);
        let platform = at("t.system.posix.yaml", platform);
        let record = crate::verbs::parse_launch_file(&launch, Default::default()).unwrap();
        let dump: LaunchDump =
            serde_json::from_str(&serde_json::to_string(&record).unwrap()).unwrap();
        let index = load_manifests(
            &dump,
            &ContractSources {
                target: Default::default(),
                overlays: Vec::new(),
                provider: true,
                lock: Default::default(),
                process_per_composable: false,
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
        let plan = derive_sched_plan(
            &dump,
            Some(&index),
            &platform,
            "posix",
            SchedApplyMode::Warn,
        )
        .unwrap();
        let budgets =
            posix_budgets(&ros_launch_manifest_sched::parse_platform_file(&platform).unwrap());
        let r = sched_rta::responses(
            &index,
            &plan,
            &budgets,
            &Host::default(),
            &Containers::of(&dump, false),
            &CallbackRanks::default(),
        );
        Checked {
            missed: misses(&r).iter().map(|m| m.what.clone()).collect(),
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
                .any(|w| w.contains("no order was found") && w.contains("/c/ctrl/tick"))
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

    fn orders(n: usize) -> Vec<Vec<usize>> {
        if n == 0 {
            return vec![vec![]];
        }
        let mut out = vec![];
        for o in orders(n - 1) {
            for at in 0..n {
                let mut o = o.clone();
                o.insert(at, n - 1);
                out.push(o);
            }
        }
        out
    }

    /// Against every order: a plan the search calls right is right, and it
    /// never misses more than `chain_aware`. How often it finds an order
    /// where one exists is printed, not promised.
    #[test]
    fn against_every_order() {
        let (mut possible, mut found, mut repaired) = (0, 0, 0);
        let mut seed: u64 = 7;
        let mut next = |from: f64, to: f64| {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            from + (to - from) * ((seed >> 33) as f64 / (1u64 << 31) as f64)
        };
        for _ in 0..15 {
            let hz = [10, 20, 50, 100][next(0.0, 4.0) as usize];
            let period = 1000.0 / f64::from(hz);
            let work = [
                next(1.0, 5.0),
                next(5.0, 30.0),
                next(2.0, 10.0),
                next(0.05, 0.4) * period,
            ];
            let c = contract(
                hz,
                (period * next(0.4, 1.0)).round().max(1.0),
                next(20.0, 100.0).round(),
                next(40.0, 160.0).round(),
            );
            let exists = orders(4).iter().any(|o| {
                let mut p = platform("manual", work);
                for (n, at) in NODES.iter().zip(o) {
                    p = p.replace(
                        &format!("{n}: {{"),
                        &format!("{n}: {{ sched_class: SCHED_FIFO, priority: {},", 20 + at),
                    );
                }
                check(&c, &p).missed.is_empty()
            });
            let rule = check(&c, &platform("chain_aware", work));
            let got = check(&c, &platform(NAME, work));
            let claims = !got
                .plan
                .warnings
                .iter()
                .any(|w| w.contains("no order was found"));
            assert_eq!(claims, got.missed.is_empty(), "{c} {work:?}");
            assert!(got.missed.len() <= rule.missed.len(), "{c} {work:?}");
            assert!(exists || !got.missed.is_empty(), "{c} {work:?}");
            possible += usize::from(exists);
            found += usize::from(got.missed.is_empty());
            repaired += usize::from(got.missed.is_empty() && !rule.missed.is_empty());
        }
        println!(
            "an order exists: {possible}, found: {found}, where chain_aware failed: {repaired}"
        );
        assert!(repaired > 0, "no system tested the search");
    }
}
