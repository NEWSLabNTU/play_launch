//! A CPU for each real-time unit, for `priority_assignment: response_time`
//! (steps 2 and 6 of `docs/design/linux-rt-mapper.md`).
//!
//! A unit is a process, or a container with every composable in it. One whose
//! CPU an override states stays there. Every other gets one CPU of
//! `resources.isolated_cpus`, never several: the analysis and the argument
//! about private locks both rest on it.
//!
//! The response-time analysis decides. Units are placed one after another,
//! the one with the least slack first, each where the plan so far keeps the
//! most room. When the order search then misses a limit, a unit is moved, or
//! two are exchanged, while that helps. Whatever comes out is analysed again.
//!
//! Two units that may exchange messages over Fast DDS's shared memory are
//! never put on one CPU (`shm_inversion`, play_launch #245).

use super::{
    sched_loader::budget_for,
    sched_rta::cpu_of,
    sched_search::{
        Effort, FULL, Facts, Found, Miss, NAME, Search, better, misses, rooms, search_with,
    },
};
use ros_launch_manifest_sched::{ResolvedTaskTable, posix::PosixAffinity};
use std::collections::{BTreeMap, BTreeSet};

/// The search that judges one move: every order of four units, no more.
const QUICK: Effort = Effort {
    every_order: 24,
    most_plans: 150,
};
/// The most plans that moving units may cost in all.
const MOST_PLANS: usize = 4_000;

/// What placement reads besides the search's facts.
pub struct Cpus<'a> {
    /// `resources.isolated_cpus`.
    pub usable: &'a [u32],
    /// The processes that may use Fast DDS's shared memory, with their ROS
    /// domain. Two of one domain are never put on one CPU.
    pub sharing: &'a BTreeMap<String, String>,
}

#[derive(Debug, Clone, Default)]
pub struct Placement {
    /// Each unit that was given a CPU.
    pub placed: BTreeMap<String, u32>,
    /// Units that found no CPU free of one they share memory with.
    pub refused: Vec<String>,
    /// Units with no CPU where the platform file names none.
    pub anywhere: Vec<String>,
}

struct Unit {
    process: String,
    tasks: Vec<usize>,
}

fn set_cpu(table: &mut ResolvedTaskTable, unit: &Unit, cpu: u32) {
    for &t in &unit.tasks {
        table.tasks[t].core = Some(cpu);
        if let Some(p) = &mut table.tasks[t].posix {
            p.affinity = PosixAffinity::Cpus { cpus: vec![cpu] };
        }
    }
}

/// Whether `a` leaves more room than `b`, the least first.
fn more(a: &[f64], b: &[f64]) -> bool {
    let differ = a.iter().zip(b).find(|(x, y)| (**x - **y).abs() > 1e-9);
    differ.is_some_and(|(x, y)| x > y)
}

struct Place<'a> {
    cpus: &'a Cpus<'a>,
    facts: &'a Facts<'a>,
    /// The units to place, in the order they are.
    units: Vec<Unit>,
    /// Processes an override gave a CPU.
    held: Vec<(String, u32)>,
}

impl Place<'_> {
    /// Where each unit is, on `at`, and the held processes.
    fn may_join(&self, unit: usize, cpu: u32, at: &BTreeMap<usize, u32>) -> bool {
        let name = &self.units[unit].process;
        let Some(domain) = self.cpus.sharing.get(name) else {
            return true;
        };
        let there = at
            .iter()
            .filter(|(u, c)| **u != unit && **c == cpu)
            .map(|(u, _)| &self.units[*u].process);
        let held = self.held.iter().filter(|(_, c)| *c == cpu).map(|(n, _)| n);
        !there
            .chain(held)
            .any(|other| self.cpus.sharing.get(other) == Some(domain))
    }

    fn table(&self, start: &ResolvedTaskTable, at: &BTreeMap<usize, u32>) -> ResolvedTaskTable {
        let mut out = start.clone();
        for (&u, &cpu) in at {
            set_cpu(&mut out, &self.units[u], cpu);
        }
        out
    }

    /// Each unit where the plan so far keeps the most room: the most for the
    /// limit with the least, then for the next, and so on. By the least alone
    /// a unit that does not touch it could go anywhere, and went to a full
    /// CPU beside an empty one.
    fn first(&self, start: &ResolvedTaskTable) -> BTreeMap<usize, u32> {
        let mut s = Search::new(self.facts, FULL);
        let mut at: BTreeMap<usize, u32> = BTreeMap::new();
        for u in 0..self.units.len() {
            let mut best: Option<(Vec<Miss>, Vec<f64>, u32)> = None;
            for &cpu in self.cpus.usable {
                if !self.may_join(u, cpu, &at) {
                    continue;
                }
                let mut trial = at.clone();
                trial.insert(u, cpu);
                // The units still without a CPU are left out.
                let mut table = self.table(start, &trial);
                let later: BTreeSet<usize> = (u + 1..self.units.len())
                    .flat_map(|v| self.units[v].tasks.iter().copied())
                    .collect();
                let mut i = 0;
                table.tasks.retain(|_| {
                    i += 1;
                    !later.contains(&(i - 1))
                });
                let r = s.analyse(&table);
                let (missed, room) = (misses(&r), rooms(&r));
                // The first CPU of equals.
                if best.as_ref().is_none_or(|(m, most, _)| {
                    better(&missed, m) || (!better(m, &missed) && more(&room, most))
                }) {
                    best = Some((missed, room, cpu));
                }
            }
            if let Some((_, _, cpu)) = best {
                at.insert(u, cpu);
            }
        }
        at
    }

    /// Every placement one move or one exchange away that touches a CPU with
    /// a missed limit.
    fn near(&self, at: &BTreeMap<usize, u32>, late: &BTreeSet<u32>) -> Vec<BTreeMap<usize, u32>> {
        let mut out = vec![];
        for (&u, &from) in at {
            for &to in self.cpus.usable {
                if to != from && (late.contains(&from) || late.contains(&to)) {
                    let mut next = at.clone();
                    next.insert(u, to);
                    out.push(next);
                }
            }
            for (&v, &to) in at.range(u + 1..) {
                if to != from && (late.contains(&from) || late.contains(&to)) {
                    let mut next = at.clone();
                    next.insert(u, to);
                    next.insert(v, from);
                    out.push(next);
                }
            }
        }
        out.retain(|next| next.iter().all(|(&u, &c)| self.may_join(u, c, next)));
        out
    }
}

/// Give every unit without a CPU one, then search for an order.
pub fn search(
    table: &mut ResolvedTaskTable,
    facts: &Facts<'_>,
    cpus: &Cpus<'_>,
) -> (Found, Placement) {
    let mut out = Placement::default();
    let process = |node: &str| -> String {
        match facts.index.executor_of.get(node) {
            Some(c) if !facts.index.process_per_composable => c.clone(),
            _ => node.to_string(),
        }
    };
    let mut free: BTreeMap<String, Vec<usize>> = BTreeMap::new();
    let mut held: BTreeMap<String, u32> = BTreeMap::new();
    for (i, task) in table.tasks.iter().enumerate() {
        if !matches!(task.sched_class.as_deref(), Some("SCHED_FIFO" | "SCHED_RR")) {
            continue;
        }
        let [node] = task.members.as_slice() else {
            continue;
        };
        let stated = task.posix.as_ref().map(|p| &p.affinity);
        if let Some(cpu) = cpu_of(task) {
            held.insert(process(node), cpu);
        } else if matches!(stated, None | Some(PosixAffinity::Inherit)) {
            free.entry(process(node)).or_default().push(i);
        }
    }
    // A composable beside one whose CPU is stated runs where that one does.
    free.retain(|name, tasks| match held.get(name) {
        Some(&cpu) => {
            let unit = Unit {
                process: name.clone(),
                tasks: tasks.clone(),
            };
            set_cpu(table, &unit, cpu);
            false
        }
        None => true,
    });
    if free.is_empty() {
        return (search_with(table, facts, FULL), out);
    }
    if cpus.usable.is_empty() {
        out.anywhere = free.into_keys().collect();
        return (search_with(table, facts, FULL), out);
    }
    let start = table.clone();
    // The least slack first: the most of its limit spent on its own work.
    let limits = {
        let mut s = Search::new(facts, FULL);
        let r = s.analyse(&start);
        s.limits(&r, &BTreeMap::new())
    };
    let spent = |tasks: &[usize]| -> f64 {
        let nodes = tasks.iter().flat_map(|&t| &start.tasks[t].members);
        nodes
            .map(|n| {
                let cost = budget_for(facts.budgets, n).unwrap_or(0) as f64 / 1e3;
                let mine = limits.iter().filter(|(hop, _)| hop.0 == *n);
                mine.map(|(_, limit)| cost / limit.max(1e-6))
                    .fold(0.0, f64::max)
            })
            .sum()
    };
    let mut units: Vec<(f64, Unit)> = free
        .into_iter()
        .map(|(process, tasks)| (spent(&tasks), Unit { process, tasks }))
        .collect();
    units.sort_by(|a, b| b.0.total_cmp(&a.0));
    let p = Place {
        cpus,
        facts,
        units: units.into_iter().map(|(_, u)| u).collect(),
        held: held.into_iter().collect(),
    };
    let mut at = p.first(&start);
    out.refused = (0..p.units.len())
        .filter(|u| !at.contains_key(u))
        .map(|u| p.units[u].process.clone())
        .collect();
    let mut best = p.table(&start, &at);
    let mut found = search_with(&mut best, facts, FULL);
    let mut tried = found.tried;
    while !found.after.is_empty() && tried < MOST_PLANS {
        let late: BTreeSet<&String> = found.after.iter().flat_map(|m| &m.nodes).collect();
        let on: BTreeSet<u32> = best
            .tasks
            .iter()
            .filter(|t| t.members.iter().any(|m| late.contains(m)))
            .filter_map(cpu_of)
            .collect();
        let mut step: Option<(Vec<Miss>, BTreeMap<usize, u32>)> = None;
        for next in p.near(&at, &on) {
            if tried >= MOST_PLANS {
                break;
            }
            let mut trial = p.table(&start, &next);
            let f = search_with(&mut trial, facts, QUICK);
            tried += f.tried;
            if better(&f.after, step.as_ref().map_or(&found.after, |(m, _)| m)) {
                let done = f.after.is_empty();
                step = Some((f.after, next));
                if done {
                    break;
                }
            }
        }
        let Some((_, next)) = step else {
            break;
        };
        let mut table = p.table(&start, &next);
        let f = search_with(&mut table, facts, FULL);
        tried += f.tried;
        (at, best, found) = (next, table, f);
    }
    found.tried = tried;
    found.placed = true;
    out.placed = at
        .iter()
        .map(|(&u, &cpu)| (p.units[u].process.clone(), cpu))
        .collect();
    *table = best;
    (found, out)
}

impl Placement {
    /// Facts about the placement, and what is wrong with it.
    pub fn describe(&self) -> (Vec<String>, Vec<String>) {
        let notes = self
            .placed
            .iter()
            .map(|(unit, cpu)| format!("{NAME}: {unit} placed on CPU {cpu}"))
            .chain((!self.anywhere.is_empty()).then(|| {
                format!(
                    "{NAME}: no CPU was chosen for {}: `resources.isolated_cpus` names none",
                    self.anywhere.join(", ")
                )
            }))
            .collect();
        let wrong = (!self.refused.is_empty()).then(|| {
            format!(
                "scheduling: {NAME}: no CPU is left for {}: every CPU of `isolated_cpus` has a \
                 real-time node they may exchange messages with through Fast DDS's shared \
                 memory, whose locks would make the more urgent one wait. Set \
                 FASTDDS_BUILTIN_TRANSPORTS=UDPv4 for all nodes, use Cyclone DDS, or name more \
                 CPUs. They may run on any CPU",
                self.refused.join(", ")
            )
        });
        (notes, wrong.into_iter().collect())
    }
}

#[cfg(test)]
mod tests {
    use super::{
        super::{
            manifest_graph::build_global_graph,
            sched_search::tests::{Loaded, all_orders, load, system_on},
        },
        *,
    };
    use ros_launch_manifest_sched::ResolvedTask;

    const UDP: &str = "UDPv4";
    const SHARED: &str = "DEFAULT";

    /// Timers at 10 Hz, each with this work and limit in ms.
    fn timers(transports: &str, nodes: &[(f64, f64)]) -> Loaded {
        let (mut launch, mut contract) = (String::new(), String::from("nodes:\n"));
        for (i, (_, limit)) in nodes.iter().enumerate() {
            launch += &format!("<node pkg=\"p\" exec=\"n{i}\" name=\"n{i}\"/>\n");
            contract += &format!(
                "  /n{i}: {{ pub: {{ o: {{}} }}, paths: {{ p: {{ trigger: {{ timer: {{ rate: \
                 10Hz }} }}, output: [o], max_latency: {limit}ms }} }} }}\n"
            );
        }
        contract += "topics:\n";
        for i in 0..nodes.len() {
            contract += &format!("  /n{i}/o: {{ type: a/msg/B, pub: [/n{i}/o] }}\n");
        }
        load(&within(transports, &launch), &contract)
    }

    fn within(transports: &str, nodes: &str) -> String {
        format!(
            "<launch><set_env name=\"RMW_IMPLEMENTATION\" value=\"rmw_fastrtps_cpp\"/>\
             <set_env name=\"FASTDDS_BUILTIN_TRANSPORTS\" value=\"{transports}\"/>\n\
             {nodes}</launch>"
        )
    }

    fn platform(cpus: &str, overrides: &str) -> String {
        format!(
            "target: posix\npriority_assignment: response_time\nresources: {{ \
             rt_priority_band: {{ min: 10, max: 40 }}, isolated_cpus: {cpus} }}\n\
             overrides:\n{overrides}"
        )
    }

    fn budgets(nodes: &[(f64, f64)]) -> String {
        let one = |(i, (work, _)): (usize, &(f64, f64))| {
            format!("  /n{i}: {{ budget: {}us }}\n", work * 1e3)
        };
        nodes.iter().enumerate().map(one).collect()
    }

    fn cpu(table: &ResolvedTaskTable, node: &str) -> Option<u32> {
        let has = |t: &&ResolvedTask| t.members.iter().any(|m| m == node);
        let task = table.tasks.iter().find(has).unwrap();
        // Both forms say the same, since each is read somewhere.
        assert_eq!(task.core, cpu_of(task));
        cpu_of(task)
    }

    #[test]
    fn units_that_do_not_fit_one_cpu_are_placed_on_two() {
        // 60 ms of work each in 100 ms.
        let nodes = [(60.0, 90.0), (60.0, 90.0)];
        let l = timers(UDP, &nodes);
        let (plan, b) = l.plan(&platform("[4, 6]", &budgets(&nodes)));
        let on: BTreeSet<_> = ["/n0", "/n1"].map(|n| cpu(&plan.plan, n)).into();
        assert_eq!(on, [Some(4), Some(6)].into());
        let graph = build_global_graph(&l.index);
        assert!(l.missed(&graph, &plan.plan, &b).is_empty());
        assert!(plan.notes.iter().any(|n| n.contains("placed on CPU 6")));
    }

    /// #294: /n0 has the least room wherever the others go, so by the least
    /// room alone both went beside it or each other, and CPU 8 stayed empty.
    #[test]
    fn an_empty_cpu_is_used_before_a_shared_one() {
        let nodes = [(50.0, 60.0), (20.0, 90.0), (10.0, 90.0)];
        let l = timers(UDP, &nodes);
        let (plan, _) = l.plan(&platform("[4, 6, 8]", &budgets(&nodes)));
        let on: BTreeSet<_> = ["/n0", "/n1", "/n2"].map(|n| cpu(&plan.plan, n)).into();
        assert_eq!(on.len(), 3, "{on:?}");
    }

    #[test]
    fn an_overrides_cpu_stays_and_the_rest_go_around_it() {
        let nodes = [(60.0, 90.0), (60.0, 90.0)];
        let l = timers(UDP, &nodes);
        let p =
            platform("[4, 6]", &budgets(&nodes)).replace("/n1: { budget", "/n1: { core: 4, budget");
        let (plan, _) = l.plan(&p);
        assert_eq!(cpu(&plan.plan, "/n1"), Some(4));
        assert_eq!(cpu(&plan.plan, "/n0"), Some(6));
    }

    #[test]
    fn nodes_that_share_memory_never_share_a_cpu() {
        let nodes = [(5.0, 90.0), (5.0, 90.0), (5.0, 90.0)];
        let l = timers(SHARED, &nodes);
        let (plan, _) = l.plan(&platform("[4, 6, 8]", &budgets(&nodes)));
        let on: BTreeSet<_> = ["/n0", "/n1", "/n2"].map(|n| cpu(&plan.plan, n)).into();
        assert_eq!(on.len(), 3);
        // One CPU too few: one node is left out, and it is said why.
        let (plan, _) = l.plan(&platform("[4, 6]", &budgets(&nodes)));
        let on: Vec<_> = ["/n0", "/n1", "/n2"].map(|n| cpu(&plan.plan, n)).into();
        assert_eq!(on.iter().filter(|c| c.is_none()).count(), 1);
        let warned = |t: &str| plan.warnings.iter().any(|w| w.contains(t));
        assert!(warned("no CPU is left for") && warned("UDPv4"));
        // Without shared memory two CPUs are enough.
        let l = timers(UDP, &nodes);
        let (plan, _) = l.plan(&platform("[4, 6]", &budgets(&nodes)));
        assert!(
            ["/n0", "/n1", "/n2"]
                .iter()
                .all(|n| cpu(&plan.plan, n).is_some())
        );
    }

    #[test]
    fn with_no_cpu_named_none_is_chosen() {
        let nodes = [(5.0, 90.0)];
        let l = timers(UDP, &nodes);
        let (plan, _) = l.plan(&platform("[]", &budgets(&nodes)));
        assert_eq!(cpu(&plan.plan, "/n0"), None);
        assert!(plan.notes.iter().any(|n| n.contains("no CPU was chosen")));
    }

    #[derive(Default, Debug)]
    struct Tally {
        systems: usize,
        possible: usize,
        found: usize,
        missed: Vec<u64>,
    }

    /// Against every placement on two CPUs with every order.
    fn compare(n: usize, seeds: std::ops::Range<u64>) -> Tally {
        let mut out = Tally::default();
        for seed in seeds {
            let s = system_on(seed, n, 1.8);
            let nodes = s.launch.replace("<launch>", "").replace("</launch>", "");
            let l = load(&within(UDP, &nodes), &s.contract);
            let graph = build_global_graph(&l.index);
            let costs: String = s
                .nodes
                .iter()
                .map(|(node, us)| format!("  {node}: {{ budget: {us}us }}\n"))
                .collect();
            let (got, b) = l.plan(&platform("[4, 6]", &costs));
            let after = l.missed(&graph, &got.plan, &b);
            let claims = !got.warnings.iter().any(|w| w.contains("Still missed"));
            assert_eq!(claims, after.is_empty(), "system {seed} of {n}");
            let at = |node: &String| {
                let has = |t: &ResolvedTask| t.members == [node.clone()];
                got.plan.tasks.iter().position(has).unwrap()
            };
            let tasks: Vec<usize> = s.nodes.iter().map(|(node, _)| at(node)).collect();
            let possible = after.is_empty()
                || (0..1 << (n - 1)).any(|place: usize| {
                    all_orders(n).iter().any(|order| {
                        let mut t = got.plan.clone();
                        for (i, &task) in tasks.iter().enumerate() {
                            let unit = Unit {
                                process: String::new(),
                                tasks: vec![task],
                            };
                            set_cpu(&mut t, &unit, if place >> i & 1 == 1 { 6 } else { 4 });
                            super::super::sched_search::set_priority(
                                &mut t.tasks[task],
                                10 + order[i] as i64,
                            );
                        }
                        l.missed(&graph, &t, &b).is_empty()
                    })
                });
            out.systems += 1;
            out.possible += usize::from(possible);
            out.found += usize::from(after.is_empty());
            if possible && !after.is_empty() {
                out.missed.push(seed);
            }
        }
        out
    }

    #[test]
    fn against_every_placement() {
        let t = compare(4, 0..15);
        println!("{t:?}");
        assert!(t.found > 0);
    }

    /// The figures in docs/design/linux-rt-mapper.md: `cargo test --release
    /// -p ros-launch-resolve every_placement_at_length -- --ignored
    /// --nocapture`.
    #[test]
    #[ignore = "a minute or more"]
    fn against_every_placement_at_length() {
        const PARTS: u64 = 4;
        std::thread::scope(|s| {
            for (n, systems) in [(3, 400), (4, 400), (5, 80)] {
                for k in 0..PARTS {
                    let part = systems / PARTS;
                    s.spawn(move || {
                        println!("{n} nodes: {:?}", compare(n, k * part..(k + 1) * part));
                    });
                }
            }
        });
    }
}
