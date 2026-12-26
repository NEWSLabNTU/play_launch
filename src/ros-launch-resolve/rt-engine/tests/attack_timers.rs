//! Timers as an executor keeps them (#336), against the analysis: it reads the
//! clock, takes the time left until its next timer, and waits for that long.
//! What runs in between makes it wait past the timer's time. The simulation
//! here has such executors and nothing else that is late, and times each run
//! from its timer's own time.

use ros_launch_rt_engine::{
    Arrival, Callback, Core, Dispatch, Fact, Load, Ns, Outcome, Release, Thread, Verdict, analyse,
    analyse_timers,
    cluster::{Task, global_fp},
    simulate::Random,
};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// A thread: its priority and its timers, `(cost, period)`. A run's cost holds
/// the `section` that may follow it.
struct Node {
    priority: i32,
    timers: Vec<(Ns, Ns)>,
    /// Instead of timers: each run of that node's first callback releases this
    /// one's, `(node, time on the way, cost)`.
    after: Option<(usize, Ns, Ns)>,
}

struct System {
    cpus: usize,
    nodes: Vec<Node>,
    /// Work above the threads up to a priority: `(cost, period, priority)`.
    loads: Vec<(Ns, Ns, i32)>,
    section: Ns,
}

#[derive(Clone, Copy)]
enum Doing {
    Asleep {
        until: Ns,
    },
    /// Awake, about to look for a timer that is due.
    Looking,
    Callback {
        timer: usize,
        left: Ns,
    },
    /// From reading the clock, at `read`, to the wait.
    Section {
        read: Option<Ns>,
        left: Ns,
    },
}

/// The longest from each timer's time to the end of its run.
fn simulate(s: &System, length: Ns, r: &mut Random) -> Vec<Vec<Ns>> {
    let n = s.nodes.len();
    // The next time of each timer. Most start together or nearly so.
    let near = r.below(2) == 0;
    let mut first = |period: Ns| 1 + r.below(if near { 4 } else { period });
    let mut due: Vec<Vec<Ns>> = s
        .nodes
        .iter()
        .map(|t| match t.after {
            // When its next message comes.
            Some(_) => vec![Ns::MAX],
            None => t.timers.iter().map(|t| first(t.1)).collect(),
        })
        .collect();
    let mut messages: Vec<VecDeque<Ns>> = vec![VecDeque::new(); n];
    let mut comes: Vec<Ns> = s.loads.iter().map(|l| first(l.1)).collect();
    let mut loaded = vec![0; s.loads.len()];
    let mut doing: Vec<Doing> = due
        .iter()
        .map(|d| Doing::Asleep {
            until: *d.iter().min().unwrap(),
        })
        .collect();
    // The time of the run each thread is in.
    let mut of = vec![0; n];
    let mut longest: Vec<Vec<Ns>> = due.iter().map(|d| vec![0; d.len()]).collect();
    // When each thread became ready, and whether it had the CPU last.
    let mut since = vec![0; n];
    let mut had = vec![false; n];
    for now in 0..length {
        for (i, l) in s.loads.iter().enumerate() {
            if comes[i] <= now {
                loaded[i] += l.0;
                comes[i] += l.1;
            }
        }
        for i in 0..n {
            if s.nodes[i].after.is_some() {
                due[i][0] = messages[i].front().copied().unwrap_or(Ns::MAX);
                if let Doing::Asleep { until } = &mut doing[i] {
                    *until = due[i][0];
                }
            }
            if matches!(doing[i], Doing::Asleep { until } if until <= now) {
                doing[i] = Doing::Looking;
                since[i] = now;
            }
            if matches!(doing[i], Doing::Looking) {
                let ready: Vec<usize> = (0..due[i].len()).filter(|&t| due[i][t] <= now).collect();
                doing[i] = if ready.is_empty() && s.nodes[i].after.is_some() {
                    // A message wakes it, whatever it waits for.
                    Doing::Asleep { until: Ns::MAX }
                } else if ready.is_empty() {
                    Doing::Section {
                        read: None,
                        left: s.section,
                    }
                } else {
                    let timer = ready[r.below(ready.len() as u64) as usize];
                    of[i] = due[i][timer];
                    if s.nodes[i].after.is_none() {
                        // As rcl_timer_call: the next time after now, and what was
                        // missed meanwhile is skipped.
                        let period = s.nodes[i].timers[timer].1;
                        due[i][timer] += period * (1 + (now - of[i]) / period);
                    }
                    Doing::Callback {
                        timer,
                        left: match s.nodes[i].after {
                            Some((_, _, cost)) => cost,
                            None => s.nodes[i].timers[timer].0 - s.section,
                        },
                    }
                };
            }
        }
        // The most urgent, a load before a thread of its priority; of equal
        // threads the one that has the CPU, then the longest ready.
        let mut ready: Vec<(i32, bool, bool, std::cmp::Reverse<Ns>, usize)> = Vec::new();
        for (i, l) in s.loads.iter().enumerate() {
            if loaded[i] > 0 {
                ready.push((l.2, true, true, std::cmp::Reverse(0), n + i));
            }
        }
        for i in 0..n {
            if !matches!(doing[i], Doing::Asleep { .. }) {
                let at = std::cmp::Reverse(since[i]);
                ready.push((s.nodes[i].priority, false, had[i], at, i));
            }
        }
        ready.sort_unstable_by(|a, b| b.cmp(a));
        ready.truncate(s.cpus);
        had.fill(false);
        for (.., i) in ready {
            if i >= n {
                loaded[i - n] -= 1;
                continue;
            }
            had[i] = true;
            doing[i] = match doing[i] {
                Doing::Callback { timer, left: 1 } => {
                    let seen = &mut longest[i][timer];
                    *seen = (*seen).max(now + 1 - of[i]);
                    if s.nodes[i].after.is_some() {
                        messages[i].pop_front();
                        due[i][0] = messages[i].front().copied().unwrap_or(Ns::MAX);
                    }
                    for (to, node) in s.nodes.iter().enumerate() {
                        if let Some((from, way, _)) = node.after
                            && (from, timer) == (i, 0)
                        {
                            let way = if r.below(2) == 0 {
                                way
                            } else {
                                r.below(way + 1)
                            };
                            let at = messages[to].back().map_or(0, |&at| at);
                            messages[to].push_back(at.max(now + 1 + way));
                        }
                    }
                    Doing::Looking
                }
                Doing::Callback { timer, left } => Doing::Callback {
                    timer,
                    left: left - 1,
                },
                Doing::Section { read, left } => {
                    let read = read.unwrap_or(now);
                    if left > 1 {
                        Doing::Section {
                            read: Some(read),
                            left: left - 1,
                        }
                    } else {
                        let wait = due[i].iter().min().unwrap().saturating_sub(read);
                        Doing::Asleep {
                            until: now + 1 + wait,
                        }
                    }
                }
                Doing::Looking | Doing::Asleep { .. } => unreachable!(),
            };
        }
    }
    longest
}

fn random_system(r: &mut Random, cpus: usize) -> System {
    let section = 1 + r.below(3);
    let mut nodes: Vec<Node> = (0..2 + r.below(3) + cpus as u64 - 1)
        .map(|_| Node {
            after: None,
            priority: 1 + r.below(5) as i32,
            timers: (0..1 + if cpus == 1 { r.below(2) } else { 0 })
                .map(|_| {
                    let period = [40, 50, 70, 77, 90, 130][r.below(6) as usize];
                    (section + 1 + r.below(period * cpus as u64 / 4), period)
                })
                .map(|(cost, period)| (cost.min(period), period))
                .collect(),
        })
        .collect();
    // A rare run longer than the others' periods: a timer set that late misses
    // ticks.
    if cpus == 1 && r.below(3) == 0 {
        nodes.truncate(2);
        nodes.push(Node {
            after: None,
            priority: 3 + r.below(4) as i32,
            timers: vec![(section + 40 + r.below(90), 500 + r.below(400))],
        });
    }
    // Some nodes follow another's messages, a more urgent one's or a less.
    for _ in 0..if cpus == 1 { r.below(3) } else { 0 } {
        nodes.push(Node {
            priority: 1 + r.below(6) as i32,
            timers: vec![],
            after: Some((
                r.below(nodes.len() as u64) as usize,
                r.below(12),
                1 + r.below(15),
            )),
        });
    }
    System {
        cpus,
        nodes,
        loads: (0..if cpus == 1 { r.below(2) } else { 0 })
            .map(|_| (1 + r.below(4), 30 + r.below(60), 1 + r.below(6) as i32))
            .collect(),
        section,
    }
}

/// What the analysis is told about how timers are set.
#[derive(Clone, Copy, PartialEq)]
enum Told {
    All,
    /// That a timer is always set on time.
    Nothing,
    /// The section's own time, and nothing of what can run inside it.
    Alone,
}

/// Each of `timers` set by an executor with that section.
fn all(timers: &BTreeSet<String>, section: Fact<Ns>) -> BTreeMap<String, Fact<Ns>> {
    let timers = timers.iter().cloned();
    timers.map(|t| (t, section.clone())).collect()
}

/// The bound of each timer's callback from its own time.
fn bounds(s: &System, told: Told) -> Vec<Vec<Option<Ns>>> {
    let bounded = |o: &Outcome| match o {
        Outcome::Bounded(x) => Some(*x),
        _ => None,
    };
    let extra = if told == Told::Alone { s.section } else { 0 };
    let arrival = |period| Arrival {
        period,
        jitter: extra,
    };
    if s.cpus > 1 {
        let tasks: Vec<Task> = s
            .nodes
            .iter()
            .enumerate()
            .map(|(i, t)| Task {
                name: format!("t{i}"),
                priority: t.priority,
                cost: Fact::Known(t.timers[0].0),
                arrival: Fact::Known(arrival(t.timers[0].1)),
                section: (told == Told::All).then_some(Fact::Known(s.section)),
            })
            .collect();
        return global_fp(s.cpus as u32, &tasks)
            .iter()
            .map(|v| vec![bounded(&v.outcome).map(|x| x + extra)])
            .collect();
    }
    let callback = |name, cost, release| Callback {
        name,
        cost: Fact::Known(cost),
        best: None,
        rank: 0,
        releases: vec![release],
    };
    let core = Core {
        threads: s
            .nodes
            .iter()
            .enumerate()
            .map(|(i, t)| Thread {
                name: format!("t{i}"),
                priority: t.priority,
                dispatch: Dispatch::AnyOrder,
                callbacks: match t.after {
                    Some((from, way, cost)) => vec![callback(
                        format!("t{i}/0"),
                        cost,
                        Release::After {
                            callback: format!("t{from}/0"),
                            transit: Fact::Known(way),
                        },
                    )],
                    None => {
                        let timers = t.timers.iter().enumerate();
                        timers
                            .map(|(j, &(cost, period))| {
                                let every = Release::Every(Fact::Known(arrival(period)));
                                callback(format!("t{i}/{j}"), cost, every)
                            })
                            .collect()
                    }
                },
                missing: vec![],
            })
            .collect(),
        loads: s
            .loads
            .iter()
            .map(|&(cost, period, above)| Load {
                name: "load".into(),
                above: Some(above),
                work: Fact::Known((cost, Arrival { period, jitter: 0 })),
                also: vec![],
            })
            .collect(),
        blocking: vec![],
    };
    let names: BTreeSet<String> = core
        .threads
        .iter()
        .flat_map(|t| &t.callbacks)
        .filter(|c| matches!(c.releases[0], Release::Every(_)))
        .map(|c| c.name.clone())
        .collect();
    let timed = (told == Told::All).then(|| {
        analyse_timers(
            std::slice::from_ref(&core),
            &all(&names, Fact::Known(s.section)),
        )
    });
    let analysis = match &timed {
        Some(t) => t.analysis.clone(),
        None => analyse(&[core]),
    };
    let mut v = analysis.verdicts[0].iter();
    s.nodes
        .iter()
        .map(|t| {
            (0..t.timers.len().max(1))
                .map(|_| {
                    let v = v.next().unwrap();
                    bounded(&v.outcome).map(|x| match &timed {
                        Some(timed) if t.after.is_none() => timed.from_timer(v, x).end,
                        None if t.after.is_none() => x + extra,
                        _ => analysis.shorter(v).map_or(x, |run| run.end),
                    })
                })
                .collect()
        })
        .collect()
}

/// Bounds checked, the largest overshoot, and the responses within a tenth of
/// their bound.
fn attack(seeds: std::ops::Range<u64>, cpus: usize, told: Told) -> (usize, Ns, usize) {
    let (mut checked, mut over, mut near) = (0, 0, 0);
    for seed in seeds {
        let mut r = Random::new(seed);
        let s = random_system(&mut r, cpus);
        // Too much work whatever the timers do: nothing to check.
        let least = bounds(&s, Told::Nothing);
        if least.iter().flatten().any(Option::is_none) {
            continue;
        }
        let bounds = bounds(&s, told);
        if bounds.iter().flatten().any(Option::is_none) {
            continue;
        }
        for _ in 0..3 {
            let seen = simulate(&s, 6_000, &mut r);
            for (b, seen) in bounds.iter().flatten().zip(seen.iter().flatten()) {
                let b = b.unwrap();
                checked += 1;
                over = over.max(seen.saturating_sub(b));
                near += usize::from(seen * 10 >= b * 9);
            }
        }
    }
    (checked, over, near)
}

#[test]
fn no_timer_set_late_ends_after_its_bound() {
    for (cpus, seeds) in [(1, 1..3_000), (2, 1..1_000), (3, 1..1_000)] {
        let (checked, over, near) = attack(seeds, cpus, Told::All);
        eprintln!("{cpus} CPUs: {checked} checked, over by {over}, {near} near");
        assert_eq!(
            over, 0,
            "{cpus} CPUs: a response passed its bound by {over}"
        );
        assert!(checked > 1_000, "{cpus} CPUs: only {checked} checked");
        assert!(near > 20, "{cpus} CPUs: only {near} came near their bound");
    }
}

/// The analysis before #336, and one that counts only the section's own time.
#[test]
fn the_attack_notices_how_late_a_timer_is_set() {
    for cpus in [1, 2] {
        for told in [Told::Nothing, Told::Alone] {
            let (_, over, _) = attack(1..300, cpus, told);
            assert!(over > 0, "{cpus} CPUs: leaving it out went unnoticed");
        }
    }
}

/// The system measured in #294 (2026-12-26): 36 of 91,450 runs of `brake` took
/// up to 11.767 ms from their time, past the 10.92 ms calculated then. Without
/// the host's terms: 4.8 and 4.8, and one more run of `steer` while the timer
/// is set.
#[test]
fn brake_and_steer() {
    const US: Ns = 1_000;
    let node = |name: &str, priority, hz| Thread {
        name: name.into(),
        priority,
        dispatch: Dispatch::AnyOrder,
        callbacks: vec![Callback {
            name: name.into(),
            cost: Fact::Known(4_800 * US),
            best: None,
            rank: 0,
            releases: vec![Release::Every(Fact::Known(Arrival {
                period: 1_000_000 * US / hz,
                jitter: 0,
            }))],
        }],
        missing: vec![],
    };
    let core = Core {
        threads: vec![node("steer", 40, 90), node("brake", 39, 77)],
        ..Default::default()
    };
    let timers = ["steer", "brake"].map(String::from).into();
    let t = analyse_timers(
        std::slice::from_ref(&core),
        &all(&timers, Fact::Known(20 * US)),
    );
    assert_eq!(t.late["steer"], 20 * US);
    assert_eq!(t.late["brake"], 4_820 * US);
    // `brake`'s next run can start in the window of the last, so the window
    // holds two; run by run it is 9.6 ms and the 4.82.
    let Outcome::Bounded(window) = t.analysis.verdicts[0][1].outcome else {
        panic!()
    };
    assert_eq!(window, 19_200 * US);
    let end = t.from_timer(&t.analysis.verdicts[0][1], window);
    assert_eq!(end.end, 14_420 * US);
    assert!(!end.holds_late);
    let shares: Vec<_> = end
        .shares
        .iter()
        .map(|s| (&*s.name, s.times, s.total))
        .collect();
    assert_eq!(shares, [("brake", 1, 4_800 * US), ("steer", 1, 4_800 * US)]);

    // An executor that waits until a point in time.
    let t = analyse_timers(std::slice::from_ref(&core), &all(&timers, Fact::Known(0)));
    assert!(t.late.is_empty());
    assert_eq!(t.analysis, analyse(std::slice::from_ref(&core)));

    // Nothing stated: named for both, since `steer`'s lateness delays `brake`.
    let what = "the section".to_string();
    let t = analyse_timers(&[core], &all(&timers, Fact::Missing(what.clone())));
    for v in &t.analysis.verdicts[0] {
        let Outcome::Unbounded { missing, known } = &v.outcome else {
            panic!("{v:?}")
        };
        assert_eq!((missing, known.is_some()), (&vec![what.clone()], true));
    }
}

/// A timer's node below the one its message releases, as `chain_aware` orders a
/// chain: that one can run as the timer is set, once, however long it takes.
/// One that is late by periods has no bound and says so.
#[test]
fn a_node_below_what_its_message_releases() {
    let callback = |name: &str, cost, release| Callback {
        name: name.into(),
        cost: Fact::Known(cost),
        best: None,
        rank: 0,
        releases: vec![release],
    };
    let every = |period| Release::Every(Fact::Known(Arrival { period, jitter: 0 }));
    let thread = |priority, c: Callback| Thread {
        name: c.name.clone(),
        priority,
        dispatch: Dispatch::AnyOrder,
        callbacks: vec![c],
        missing: vec![],
    };
    let after = Release::After {
        callback: "lidar".into(),
        transit: Fact::Known(0),
    };
    let core = Core {
        threads: vec![
            thread(3, callback("detect", 30, after)),
            thread(2, callback("lidar", 2, every(100))),
            thread(1, callback("ctrl", 2, every(5))),
        ],
        ..Default::default()
    };
    let timers = ["lidar", "ctrl"].map(String::from).into();
    let t = analyse_timers(&[core], &all(&timers, Fact::Known(1)));
    // The section and one run of `detect`.
    assert_eq!(t.late["lidar"], 31);
    let [_, lidar, ctrl] = &t.analysis.verdicts[0][..] else {
        panic!()
    };
    assert!(matches!(lidar.outcome, Outcome::Bounded(_)), "{lidar:?}");
    let Outcome::Unbounded { missing, .. } = &ctrl.outcome else {
        panic!("{ctrl:?}")
    };
    assert!(missing[0].starts_with("how late ctrl's timer can be set"));
}

/// `just bound` in examples/rt_av_demo: a chain of three nodes below a rare
/// node that runs for longer than the chain's period. The timer of `sample`
/// can then be set later than a period, and still only one run of it comes too
/// soon. The CPU is 81% busy. At 90%, with the kernel's limit counted, `detect`
/// and `brake` raised each other without end until their runs were counted one
/// by one (#359).
#[test]
fn a_chain_below_a_rare_node_that_outlasts_its_period() {
    const US: Ns = 1_000;
    let node = |name: &str, priority, cost: Ns, release| Thread {
        name: name.into(),
        priority,
        dispatch: Dispatch::AnyOrder,
        callbacks: vec![Callback {
            name: name.into(),
            cost: Fact::Known(cost * US),
            best: None,
            rank: 0,
            releases: vec![release],
        }],
        missing: vec![],
    };
    let every = |period: Ns| {
        Release::Every(Fact::Known(Arrival {
            period: period * US,
            jitter: 0,
        }))
    };
    let after = |callback: &str| Release::After {
        callback: callback.into(),
        transit: Fact::Known(500 * US),
    };
    let system = |limit: bool, detect| Core {
        threads: vec![
            node("other", 35, 21_000, every(370_000)),
            node("sample", 30, 2_600, every(20_000)),
            node("brake", 25, 3_700, after("detect")),
            node("detect", 20, detect, after("sample")),
        ],
        loads: limit
            .then(|| Load {
                name: "the kernel's limit".into(),
                above: None,
                work: Fact::Known((
                    50_000 * US,
                    Arrival {
                        period: 1_000_000 * US,
                        jitter: 0,
                    },
                )),
                also: vec![],
            })
            .into_iter()
            .collect(),
        blocking: vec![],
    };
    let timers = BTreeSet::from(["other".to_string(), "sample".to_string()]);
    let of = |limit, detect| {
        let t = analyse_timers(
            &[system(limit, detect)],
            &all(&timers, Fact::Known(100 * US)),
        );
        (t.late["sample"] / US, t.analysis.verdicts[0].clone())
    };
    let bounded = |v: &Verdict| matches!(v.outcome, Outcome::Bounded(_));
    for limit in [false, true] {
        let (late, found) = of(limit, 8_800);
        assert!(
            late > 20_000 && found.iter().all(bounded),
            "{late} {found:?}"
        );
    }
    let cores = [system(true, 10_600)];
    let t = analyse_timers(&cores, &all(&timers, Fact::Known(100 * US)));
    let of = |i: usize| {
        let v = &t.analysis.verdicts[0][i];
        t.analysis.shorter(v).expect("below its window").end / US
    };
    assert_eq!((of(2), of(3)), (167_300, 267_700));
}
