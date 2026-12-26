//! Bounded exhaustive simulation, a second implementation (#34, PR 3 of the
//! plan).
//!
//! The random attacks sample runs; a shape that needs one particular order of
//! picks can stay unsampled for a long time (#395's run-by-run counts assumed
//! a callback's runs start in release order: 36 violations in 1,276 targeted
//! systems). Here every run of a tiny system is tried: every release phase,
//! every release late by nothing or by its whole jitter, every message on its
//! way for nothing or for its whole transit, and every choice the executor
//! can make, in two separate modes:
//!
//! - [`Picks::FifoPerCallback`]: any callback with work next, but each
//!   callback's own runs in release order (rclcpp's executor takes a
//!   subscription's oldest message first), and one sender's messages arriving
//!   in the order sent: the premise of the run-by-run counts (#395);
//! - [`Picks::AnyOrder`]: any ready run of any callback, and messages that
//!   overtake each other, which only the busy window is claimed for.
//!
//! The longest response seen is a true lower bound on the worst case, and no
//! bound may be below it. Between threads it is fixed-priority preemptive
//! scheduling on one CPU; inside a thread one run at a time, to its end.
//! Nothing here is shared with the crate except its input types.
//!
//! Not enumerated yet: blocking sections, threads of equal priority, loads
//! (a rare long thread stands for one), timers set late.

use ros_launch_rt_engine::{
    Arrival, Callback, Core, Dispatch, Fact, Ns, Outcome, Release, Thread, analyse,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Picks {
    FifoPerCallback,
    AnyOrder,
}

/// A callback, flattened: its thread, cost, and what releases it.
#[derive(Debug, Clone)]
struct Cb {
    thread: usize,
    cost: Ns,
    every: Option<Arrival>,
    /// (producer, transit)
    after: Option<(usize, Ns)>,
}

#[derive(Debug, Clone)]
struct Job {
    cb: usize,
    released: Ns,
    left: Ns,
    started: bool,
}

#[derive(Clone)]
struct State {
    /// The thread among equals to run next, when a branch chose one.
    prefer: Option<usize>,
    now: Ns,
    /// Releases to come: (time, callback).
    coming: Vec<(Ns, usize)>,
    ready: Vec<Job>,
}

struct Search<'a> {
    /// States already explored from: the same state has the same futures.
    seen: std::collections::HashSet<Vec<u64>>,
    cbs: &'a [Cb],
    priority: &'a [i32],
    picks: Picks,
    end: Ns,
    longest: Vec<Ns>,
    states: u64,
}

impl Search<'_> {
    /// Run from `s` to the end, trying every choice.
    fn run(&mut self, mut s: State) {
        loop {
            let mut key = vec![s.now, s.prefer.map_or(u64::MAX, |p| p as u64)];
            let mut coming = s.coming.clone();
            coming.sort_unstable();
            key.extend(coming.iter().flat_map(|&(t, c)| [t, c as u64]));
            key.push(u64::MAX);
            let mut ready: Vec<(usize, Ns, Ns, bool)> = s
                .ready
                .iter()
                .map(|j| (j.cb, j.released, j.left, j.started))
                .collect();
            ready.sort_unstable();
            key.extend(
                ready
                    .iter()
                    .flat_map(|&(c, r, l, st)| [c as u64, r, l, u64::from(st)]),
            );
            if !self.seen.insert(key) {
                return;
            }
            self.states += 1;
            assert!(
                self.states < 5_000_000,
                "the domain is too large to enumerate"
            );
            // Releases due.
            let (due, later): (Vec<_>, Vec<_>) = s.coming.iter().partition(|(t, _)| *t <= s.now);
            s.coming = later;
            for (t, cb) in due {
                s.ready.push(Job {
                    cb,
                    released: t,
                    left: self.cbs[cb].cost,
                    started: false,
                });
            }
            if s.ready.is_empty() {
                match s.coming.iter().map(|(t, _)| *t).min() {
                    Some(t) => {
                        s.now = t;
                        continue;
                    }
                    None => return,
                }
            }
            if s.now > self.end {
                // Past the horizon with work left: what it would still take
                // counts as at least its age, which never overstates.
                for j in &s.ready {
                    let l = &mut self.longest[j.cb];
                    *l = (*l).max(s.now - j.released);
                }
                return;
            }
            // The most urgent thread with work. Among equals the one running
            // goes on; else any of them, each tried.
            let top = s
                .ready
                .iter()
                .map(|j| self.priority[self.cbs[j.cb].thread])
                .max()
                .unwrap();
            let mut equals: Vec<usize> = s
                .ready
                .iter()
                .map(|j| self.cbs[j.cb].thread)
                .filter(|&t| self.priority[t] == top)
                .collect();
            equals.sort_unstable();
            equals.dedup();
            let running = s
                .ready
                .iter()
                .find(|j| j.started && equals.contains(&self.cbs[j.cb].thread))
                .map(|j| self.cbs[j.cb].thread);
            let thread = match running {
                Some(t) => t,
                None => {
                    for &other in &equals[1..] {
                        let mut t = s.clone();
                        t.prefer = Some(other);
                        self.run(t);
                    }
                    s.prefer
                        .take()
                        .filter(|p| equals.contains(p))
                        .unwrap_or(equals[0])
                }
            };
            let at = match s
                .ready
                .iter()
                .position(|j| j.started && self.cbs[j.cb].thread == thread)
            {
                Some(i) => i,
                None => {
                    let mine: Vec<usize> = (0..s.ready.len())
                        .filter(|&i| self.cbs[s.ready[i].cb].thread == thread)
                        .collect();
                    let options: Vec<usize> = match self.picks {
                        Picks::AnyOrder => mine,
                        Picks::FifoPerCallback => {
                            let mut first: Vec<usize> = Vec::new();
                            for &i in &mine {
                                let cb = s.ready[i].cb;
                                match first.iter().position(|&k| s.ready[k].cb == cb) {
                                    Some(p) if s.ready[i].released < s.ready[first[p]].released => {
                                        first[p] = i
                                    }
                                    Some(_) => {}
                                    None => first.push(i),
                                }
                            }
                            first
                        }
                    };
                    if options.len() > 1 {
                        for &i in &options[1..] {
                            let mut t = s.clone();
                            t.ready[i].started = true;
                            self.run(t);
                        }
                    }
                    options[0]
                }
            };
            s.ready[at].started = true;
            // Run one unit.
            s.ready[at].left -= 1;
            s.now += 1;
            if s.ready[at].left == 0 {
                let done = s.ready.swap_remove(at);
                let l = &mut self.longest[done.cb];
                *l = (*l).max(s.now - done.released);
                let followers: Vec<(usize, Ns)> = self
                    .cbs
                    .iter()
                    .enumerate()
                    .filter_map(|(k, c)| match c.after {
                        Some((p, t)) if p == done.cb => Some((k, t)),
                        _ => None,
                    })
                    .collect();
                if !followers.is_empty() {
                    // Every message on its way for nothing or its whole
                    // transit: branch on each. FIFO mode keeps one sender's
                    // messages in the order sent (DDS, per writer): none
                    // arrives before one sent ahead of it.
                    let n = followers.len();
                    for mask in (0..(1u32 << n)).rev() {
                        let mut t = s.clone();
                        for (b, &(k, transit)) in followers.iter().enumerate() {
                            let way = if mask & (1 << b) != 0 { transit } else { 0 };
                            let mut at = t.now + way;
                            if self.picks == Picks::FifoPerCallback {
                                let ahead = t.coming.iter().filter(|c| c.1 == k).map(|c| c.0).max();
                                at = at.max(ahead.unwrap_or(0));
                            }
                            t.coming.push((at, k));
                        }
                        if mask == 0 {
                            s = t;
                        } else {
                            self.run(t);
                        }
                    }
                }
            }
        }
    }
}

/// Every release pattern of the periodic callbacks up to `horizon`: each
/// phase in `[0, T)`, each of the first three releases late by 0 or by `J`
/// (never before the one ahead of it), the rest on time.
fn patterns(cbs: &[Cb], horizon: Ns) -> Vec<Vec<(Ns, usize)>> {
    let mut out = vec![Vec::new()];
    for (k, c) in cbs.iter().enumerate() {
        let Some(a) = c.every else { continue };
        let mut mine: Vec<Vec<(Ns, usize)>> = Vec::new();
        for phase in 0..a.period {
            let count = (horizon.saturating_sub(phase)).div_ceil(a.period).max(1);
            let choices = if a.jitter == 0 {
                1u32
            } else {
                1u32 << count.min(8)
            };
            for mask in 0..choices {
                let mut last = 0;
                let mut rel = Vec::new();
                for q in 0..count {
                    let late = if mask & (1 << q) != 0 { a.jitter } else { 0 };
                    last = Ns::max(last, phase + q * a.period + late);
                    rel.push((last, k));
                }
                mine.push(rel);
            }
        }
        out = out
            .iter()
            .flat_map(|base| {
                mine.iter().map(move |m| {
                    let mut v = base.clone();
                    v.extend(m.iter().copied());
                    v
                })
            })
            .collect();
    }
    out
}

/// The longest response of each callback over every run of `core`.
fn longest(core: &Core, picks: Picks, horizon: Ns) -> (Vec<Ns>, u64) {
    let names: Vec<&str> = core
        .threads
        .iter()
        .flat_map(|t| t.callbacks.iter().map(|c| c.name.as_str()))
        .collect();
    let mut cbs = Vec::new();
    let mut priority = Vec::new();
    for (ti, t) in core.threads.iter().enumerate() {
        priority.push(t.priority);
        for c in &t.callbacks {
            let Fact::Known(cost) = c.cost else {
                unreachable!()
            };
            let (mut every, mut after) = (None, None);
            for r in &c.releases {
                match r {
                    Release::Every(Fact::Known(a)) => every = Some(*a),
                    Release::After {
                        callback,
                        transit: Fact::Known(t),
                    } => after = Some((names.iter().position(|n| n == callback).unwrap(), *t)),
                    _ => unreachable!(),
                }
            }
            cbs.push(Cb {
                thread: ti,
                cost,
                every,
                after,
            });
        }
    }
    let mut search = Search {
        seen: Default::default(),
        cbs: &cbs,
        priority: &priority,
        picks,
        end: horizon * 3,
        longest: vec![0; cbs.len()],
        states: 0,
    };
    for coming in patterns(&cbs, horizon) {
        search.run(State {
            prefer: None,
            now: 0,
            coming,
            ready: Vec::new(),
        });
    }
    (search.longest, search.states)
}

fn cb(name: &str, cost: Ns, releases: Vec<Release>) -> Callback {
    Callback {
        name: name.into(),
        cost: Fact::Known(cost),
        best: None,
        releases,
        rank: 0,
    }
}

fn every(period: Ns, jitter: Ns) -> Release {
    Release::Every(Fact::Known(Arrival { period, jitter }))
}

fn after(callback: &str, transit: Ns) -> Release {
    Release::After {
        callback: callback.into(),
        transit: Fact::Known(transit),
    }
}

fn thread(name: &str, priority: i32, callbacks: Vec<Callback>) -> Thread {
    Thread {
        name: name.into(),
        priority,
        dispatch: Dispatch::AnyOrder,
        callbacks,
        missing: vec![],
    }
}

/// The tiny domain: single-callback threads with a follower (in another
/// thread above or below, or in the same thread), with and without a rare
/// long thread above that makes a backlog, and two periodic callbacks in
/// one thread.
fn domain() -> Vec<(String, Core)> {
    let mut out = Vec::new();
    for (c, t, j) in [(1, 4, 0), (2, 4, 1), (1, 5, 2), (2, 6, 0), (3, 7, 2)] {
        for (cf, way) in [(1, 0), (1, 2), (2, 1)] {
            for backlog in [false, true] {
                let top = backlog
                    .then(|| thread("x", 9, vec![cb("x/c", t + 1, vec![every(2 * t + 1, 0)])]));
                let shapes: Vec<(&str, Vec<Thread>)> = vec![
                    (
                        "follower below",
                        vec![
                            thread("a", 5, vec![cb("a/c", c, vec![every(t, j)])]),
                            thread("b", 3, vec![cb("b/c", cf, vec![after("a/c", way)])]),
                        ],
                    ),
                    (
                        "follower above",
                        vec![
                            thread("a", 3, vec![cb("a/c", c, vec![every(t, j)])]),
                            thread("b", 5, vec![cb("b/c", cf, vec![after("a/c", way)])]),
                        ],
                    ),
                    (
                        "follower in the thread",
                        vec![thread(
                            "a",
                            5,
                            vec![
                                cb("a/c", c, vec![every(t, j)]),
                                cb("a/f", cf, vec![after("a/c", way)]),
                            ],
                        )],
                    ),
                    (
                        "a peer of the same priority",
                        vec![
                            thread("a", 3, vec![cb("a/c", c, vec![every(t, j)])]),
                            thread("p", 3, vec![cb("p/c", cf, vec![every(t + 1, way)])]),
                            thread("b", 5, vec![cb("b/c", 1, vec![after("a/c", way)])]),
                        ],
                    ),
                    (
                        "two periodic in one thread",
                        vec![thread(
                            "a",
                            5,
                            vec![
                                cb("a/c", c, vec![every(t, j)]),
                                cb("a/d", cf, vec![every(t + 2, way)]),
                            ],
                        )],
                    ),
                ];
                for (shape, mut threads) in shapes {
                    if let Some(x) = &top {
                        threads.insert(0, x.clone());
                    }
                    out.push((
                        format!("{shape}, C={c} T={t} J={j}, follower C={cf} way={way}, backlog={backlog}"),
                        Core {
                            threads,
                            loads: vec![],
                            blocking: vec![],
                        },
                    ));
                }
            }
        }
    }
    out
}

/// The bound each run is held to. The run-by-run figure (`Analysis::shorter`,
/// #395) rests on a premise the caller vouches for: a callback's runs start
/// in release order, and one sender's messages arrive in the order sent. It
/// is held to only in the mode that keeps that premise; the other is held to
/// the busy window alone. `apply_shorter_everywhere` holds both modes to it.
fn bounds_with(core: &Core, picks: Picks, apply_shorter_everywhere: bool) -> Vec<Option<Ns>> {
    let a = analyse(std::slice::from_ref(core));
    let premise = picks == Picks::FifoPerCallback || apply_shorter_everywhere;
    a.verdicts[0]
        .iter()
        .map(|v| {
            let own = match v.outcome {
                Outcome::Bounded(b) => Some(b),
                _ => None,
            };
            match (premise, own, a.shorter(v)) {
                (true, Some(b), Some(e)) => Some(b.min(e.end)),
                (true, None, Some(e)) => Some(e.end),
                (_, b, _) => b,
            }
        })
        .collect()
}

fn bounds_of(core: &Core, picks: Picks) -> Vec<Option<Ns>> {
    bounds_with(core, picks, false)
}

/// For each mode: (bounds checked, bounds met exactly, worst overshoot).
fn check(
    analyse_with: impl Fn(&Core, Picks) -> Vec<Option<Ns>>,
) -> Vec<(Picks, usize, usize, Option<String>)> {
    let mut out = Vec::new();
    for picks in [Picks::FifoPerCallback, Picks::AnyOrder] {
        let (mut checked, mut tight, mut worst) = (0, 0, None::<(Ns, String)>);
        for (name, core) in domain() {
            let bounds = analyse_with(&core, picks);
            if bounds.iter().all(Option::is_none) {
                continue;
            }
            // Two periods of the system's own work; the rare thread above
            // (`x`) has every phase within it.
            let horizon = core
                .threads
                .iter()
                .filter(|t| t.name != "x")
                .flat_map(|t| &t.callbacks)
                .flat_map(|c| &c.releases)
                .filter_map(|r| match r {
                    Release::Every(Fact::Known(a)) => Some(a.period),
                    _ => None,
                })
                .max()
                .unwrap()
                * 2;
            let (seen, _) = longest(&core, picks, horizon);
            for (i, (b, s)) in bounds.iter().zip(&seen).enumerate() {
                let Some(b) = b else { continue };
                checked += 1;
                tight += usize::from(s == b);
                if s > b && worst.as_ref().is_none_or(|(o, _)| s - b > *o) {
                    worst = Some((s - b, format!("{name}: callback {i} took {s} against {b}")));
                }
            }
        }
        out.push((picks, checked, tight, worst.map(|w| w.1)));
    }
    out
}

#[test]
fn no_run_of_a_tiny_system_passes_its_bound_in_either_pick_mode() {
    for (picks, checked, tight, worst) in check(bounds_of) {
        assert!(worst.is_none(), "{picks:?}: {}", worst.unwrap());
        assert!(checked > 100, "{picks:?}: only {checked} bounds checked");
        assert!(
            tight > 10,
            "{picks:?}: only {tight} bounds met exactly, the search is too weak"
        );
    }
}

/// The enumeration has power: a bound one unit short, and costs one unit
/// short, are each passed.
#[test]
fn the_enumeration_notices_a_bound_too_low() {
    for (picks, _, _, worst) in check(|c, p| {
        bounds_of(c, p)
            .into_iter()
            .map(|b| b.map(|b| b.saturating_sub(1)))
            .collect()
    }) {
        assert!(worst.is_some(), "{picks:?}: a bound one short not noticed");
    }
    for (picks, _, _, worst) in check(|c, p| {
        let mut c = c.clone();
        for t in &mut c.threads {
            for cb in &mut t.callbacks {
                if let Fact::Known(x) = &mut cb.cost {
                    *x = x.saturating_sub(1).max(1);
                }
            }
        }
        bounds_of(&c, p)
    }) {
        assert!(worst.is_some(), "{picks:?}: costs one short not noticed");
    }
}

/// Any order reaches responses FIFO per callback does not, or the two modes
/// are one and the any-order premise is never exercised.
#[test]
fn any_order_picks_reach_what_fifo_per_callback_does_not() {
    let mut more = 0;
    for (_, core) in domain() {
        let (fifo, _) = longest(&core, Picks::FifoPerCallback, 14);
        let (any, _) = longest(&core, Picks::AnyOrder, 14);
        assert!(
            any.iter().zip(&fifo).all(|(a, f)| a >= f),
            "any order saw less than FIFO"
        );
        more += usize::from(any.iter().zip(&fifo).any(|(a, f)| a > f));
    }
    assert!(
        more > 0,
        "any order never reached more than FIFO per callback"
    );
}

/// The run-by-run figure's premise is needed: held to it in the mode that
/// breaks the premise (runs of a callback in any order, messages that
/// overtake), some run passes it. The engine cannot see the order in its
/// input and gives the figure either way; the caller vouches for the order
/// (`Dispatch::AnyOrder`'s docs, `check --explain`). Should the figure ever
/// hold without the premise, this fails and the premise can go.
#[test]
fn the_run_by_run_figure_needs_its_premise() {
    let results = check(|c, p| bounds_with(c, p, true));
    let fifo = results
        .iter()
        .find(|r| r.0 == Picks::FifoPerCallback)
        .unwrap();
    let any = results.iter().find(|r| r.0 == Picks::AnyOrder).unwrap();
    assert!(fifo.3.is_none(), "FIFO: {}", fifo.3.clone().unwrap());
    assert!(
        any.3.is_some(),
        "the run-by-run figure held under any order: its premise is not needed here"
    );
}
