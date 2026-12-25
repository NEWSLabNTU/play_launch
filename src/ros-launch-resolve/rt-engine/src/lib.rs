//! Response times on one CPU (issue #0124).
//!
//! Pure arithmetic: it knows threads, callbacks, loads and blocking, and
//! nothing about ROS, Linux or launch files. A realizer builds the [`Core`] and
//! states every fact in it, or says that it is missing. nano-ros's analysis
//! joins this crate later (nano-ros#7164); what is here is the part play_launch
//! needs and nano-ros has no counterpart for.
//!
//! **Model.** Threads are scheduled by fixed priority with preemption, on one
//! CPU. Inside a thread an executor runs callbacks to completion, one at a time.
//! How it picks the next one is an input ([`Dispatch`]), never assumed here.
//!
//! **The bound for [`Dispatch::AnyOrder`].** Take the CPU's busy window at the
//! priority of a thread: the longest time during which it, or a thread at the
//! same or a higher priority, always has released work left. Its length is at
//! most the least `L` with
//!
//! ```text
//! L = blocking + sum over callbacks and loads at this priority or above of eta(L) * C
//! eta(L) = ceil((L + J) / T)        the most releases in a half-open window of length L
//! ```
//!
//! A callback released inside the window has finished when it ends, whatever
//! order the executor picked, so its response time is at most `L`. The one thing
//! asked of the executor is that it never waits while a callback is ready. The
//! price is that all callbacks of a thread share one bound.
//!
//! **For [`Dispatch::Ranked`]** the executor runs the ready callback of the
//! highest rank and looks again after each one. The window is then that of a
//! callback's rank: it lasts while the CPU has work of a more urgent thread, or
//! of this one at this rank or above. Less urgent callbacks of the thread are not
//! in it, except the one that may already be running, which blocks once.
//!
//! **A callback released by another's message** ([`Release::After`]) is released
//! as often as that one, and later: by its response time and the message's
//! transit. Seen that way two callbacks that delay each other on one CPU raise
//! each other's response time without end. So where the producer is itself part
//! of the window (same CPU, same priority or above), the window is taken to go on
//! while such a message is on its way. Then nothing released before the window
//! can release anything in it, and the consumer is counted by what releases its
//! producer, with no lateness. The time on the way is charged as if the CPU were
//! busy, and one more round of blocking with it, since the CPU may go idle.
//! Both ways of counting are right, and each verdict takes the shorter window.
//!
//! **Missing is not zero.** A result that lacks a fact is [`Outcome::Unbounded`]
//! and names every one. The window that the known facts alone give is carried
//! beside it for a reader; it bounds nothing.
//!
//! **The best case** (#0128). No run ends sooner after its release than the
//! least time it takes when nothing delays it, which the realizer states
//! ([`Callback::best`]) or leaves out, and then it is 0. That is the best-case
//! response time [`Verdict::best`]. With a bounded worst case the two bound how
//! much the response time can vary; a best case left out makes that bound
//! looser and never wrong.
//!
//! **A window can be checked without repeating the search**: any `x` with
//! `f(x) <= x` is at least the least fixed point.

use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet, HashMap};

pub mod certificate;
pub mod cluster;
pub mod simulate;

/// Nanoseconds.
pub type Ns = u64;

/// A window longer than this counts as one that never closes.
pub const HORIZON: Ns = 60_000_000_000;

/// Streams that may release one callback.
pub const STREAMS: usize = 64;

/// Steps of one window search before it is taken as one that never closes.
const STEPS: u32 = 1_000_000;

/// Rounds in which response times may still raise each other.
const ROUNDS: usize = 200;

/// Releases at most `ceil((window + jitter) / period)` times in any window.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct Arrival {
    pub period: Ns,
    pub jitter: Ns,
}

impl Arrival {
    /// The most releases in a half-open window of this length. A period of 0
    /// has no such number.
    pub fn eta(&self, window: Ns) -> Option<u64> {
        (self.period > 0).then(|| window.saturating_add(self.jitter).div_ceil(self.period))
    }
}

/// A value, or what has to be stated to have one.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Fact<T> {
    Known(T),
    Missing(String),
}

/// How an executor picks among ready callbacks. nano-ros's rule (the most
/// urgent one, chosen again after each callback) will be another value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Dispatch {
    /// Any order, as long as it never waits while a callback is ready: rclcpp's
    /// single-threaded executor.
    AnyOrder,
    /// The ready callback of the highest rank, chosen again after each one:
    /// play_launch's own executor.
    Ranked,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Callback {
    pub name: String,
    /// The most CPU time one run takes.
    pub cost: Fact<Ns>,
    /// The least time one run takes from its release to its end (#0128).
    /// `None` when nothing states it: then the best case is 0, which is
    /// always a lower bound and only makes a jitter verdict weaker.
    pub best: Option<Ns>,
    /// Every one releases it.
    pub releases: Vec<Release>,
    /// Its place under [`Dispatch::Ranked`]; larger is more urgent, and equal
    /// ones delay each other.
    pub rank: i64,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Release {
    Every(Fact<Arrival>),
    /// Once for each run of the named callback, on any CPU, at most `transit`
    /// after it ends.
    After {
        callback: String,
        transit: Fact<Ns>,
    },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Thread {
    pub name: String,
    /// Larger is more urgent. Equal ones delay each other.
    pub priority: i32,
    pub dispatch: Dispatch,
    pub callbacks: Vec<Callback>,
    /// What keeps this thread's own load unknown, besides its callbacks' facts.
    pub missing: Vec<String>,
}

/// Work outside the threads above every thread up to `above`: an interrupt, a
/// server, a middleware thread.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Load {
    pub name: String,
    /// It delays threads of this priority and lower; `None`: every thread.
    pub above: Option<i32>,
    /// Cost and arrival.
    pub work: Fact<(Ns, Arrival)>,
    /// More pairs, each also a bound on the same work (#161): in a window,
    /// the least of what `work` and these give is charged. Each is safe alone,
    /// so their minimum is too; a short window's pair keeps a rare burst
    /// counted while a long window's keeps the long-term rate low.
    pub also: Vec<(Ns, Arrival)>,
}

/// Pairs `(cost, arrival)` that each bound the same work (#161).
type Pairs = Vec<(Ns, Arrival)>;

/// The most the pairs `(cost, arrival)` release in a window: the least of
/// what each gives, since each bounds the same work. `None` past `Ns`.
fn least_demand(pairs: &[(Ns, Arrival)], window: Ns) -> Option<Ns> {
    pairs
        .iter()
        .map(|(cost, a)| a.eta(window)?.checked_mul(*cost))
        .try_fold(None::<Ns>, |least, d| {
            let d = d?;
            Some(Some(least.map_or(d, |l| l.min(d))))
        })
        .map(|l| l.unwrap_or(0))
}

/// The longest one less urgent activity can keep the CPU: a section of the
/// kernel that cannot be preempted, a lock. Charged once, each.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Blocking {
    pub name: String,
    pub longest: Fact<Ns>,
}

/// One CPU.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize)]
pub struct Core {
    pub threads: Vec<Thread>,
    pub loads: Vec<Load>,
    pub blocking: Vec<Blocking>,
}

/// What one source contributes to a window.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Share {
    pub name: String,
    pub times: u64,
    pub total: Ns,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Outcome {
    /// The callback never takes longer than this from its release.
    Bounded(Ns),
    /// Facts are missing. `known` is the window without them: not a bound.
    Unbounded {
        missing: Vec<String>,
        known: Option<Ns>,
    },
    /// The known work alone never leaves the CPU free within [`HORIZON`].
    Overloaded,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Verdict {
    pub callback: String,
    pub outcome: Outcome,
    /// No run ends sooner than this after its release: the stated best case
    /// ([`Callback::best`]), else 0. With [`Outcome::Bounded`] the two bound
    /// how much the response time varies (`max_jitter`).
    pub best: Ns,
    /// What makes the window, largest first.
    pub shares: Vec<Share>,
}

/// One known source: `once`, or `cost` per release (or the least of that
/// and what each pair of `also` gives).
struct Source {
    name: String,
    once: Ns,
    cost: Ns,
    arrival: Option<Arrival>,
    also: Vec<(Ns, Arrival)>,
}

impl Source {
    /// What it releases in a window, and the releases counted.
    fn released(&self, window: Ns) -> Option<(Ns, u64)> {
        let Some(a) = self.arrival else {
            return Some((0, 0));
        };
        let n = a.eta(window)?;
        let mut best = (n.checked_mul(self.cost)?, n);
        for (cost, b) in &self.also {
            let m = b.eta(window)?;
            let d = m.checked_mul(*cost)?;
            if d < best.0 {
                best = (d, m);
            }
        }
        Some(best)
    }

    /// The share of the CPU it takes in the long run: the least rate.
    fn rate(&self) -> Option<f64> {
        let a = self.arrival?;
        let rate = |c: Ns, a: Arrival| c as f64 / a.period.max(1) as f64;
        Some(
            self.also
                .iter()
                .map(|(c, b)| rate(*c, *b))
                .fold(rate(self.cost, a), f64::min),
        )
    }
}

fn demand(sources: &[Source], window: Ns) -> Option<Ns> {
    sources.iter().try_fold(0u64, |sum, s| {
        sum.checked_add(s.once)?.checked_add(s.released(window)?.0)
    })
}

/// The least window its sources fit in, `None` past [`HORIZON`].
fn window(sources: &[Source]) -> Option<Ns> {
    // A load of the whole CPU or more never leaves it free once anything comes
    // early or holds it once: then the demand is always above the window. The
    // search would only find that out at the horizon, by steps as small as a
    // nanosecond (#0127). The comparison errs towards no bound.
    let load: f64 = sources.iter().filter_map(Source::rate).sum();
    let extra = sources
        .iter()
        .any(|s| s.once > 0 || s.arrival.is_some_and(|a| a.jitter > 0 && s.cost > 0));
    if load > 1.0 + 1e-12 || (extra && load >= 1.0 - 1e-12) {
        return None;
    }
    // One release of everything: below any window with work in it.
    let mut x = demand(sources, 1)?;
    let mut steps = 0u32;
    while x <= HORIZON {
        let next = demand(sources, x)?;
        if next <= x {
            return Some(x);
        }
        x = next;
        // A backstop, and never a bound: a window not found by then is taken
        // as one that does not close.
        steps += 1;
        if steps > STEPS {
            return None;
        }
    }
    None
}

/// Whose window it is: a callback of a ranked thread, or a whole thread.
#[derive(Clone, Copy)]
struct Level {
    core: usize,
    thread: usize,
    rank: Option<i64>,
}

impl Level {
    /// Whether the work of callback `at` is part of the window.
    fn holds(&self, cores: &[Core], at: (usize, usize, usize)) -> bool {
        let (core, thread, callback) = at;
        if core != self.core {
            return false;
        }
        let threads = &cores[core].threads;
        if thread == self.thread {
            return self
                .rank
                .is_none_or(|r| threads[thread].callbacks[callback].rank >= r);
        }
        threads[thread].priority >= threads[self.thread].priority
    }

    /// The less urgent callbacks of the same thread. One may be running.
    fn below<'a>(&self, cores: &'a [Core]) -> impl Iterator<Item = &'a Callback> {
        let rank = self.rank;
        let own = &cores[self.core].threads[self.thread].callbacks;
        own.iter().filter(move |c| rank.is_some_and(|r| c.rank < r))
    }

    /// What may hold the CPU once without being part of the window, as far as
    /// it is known.
    fn blocking(&self, cores: &[Core]) -> Ns {
        let below = self.below(cores).filter_map(|c| match c.cost {
            Fact::Known(x) => Some(x),
            Fact::Missing(_) => None,
        });
        known_blocking(&cores[self.core]) + below.max().unwrap_or(0)
    }
}

/// What one round found for a callback.
#[derive(Clone, PartialEq, Default)]
struct Known {
    window: Ns,
    missing: BTreeSet<String>,
    overloaded: bool,
}

/// How a callback's releases look from outside its CPU's busy window, and the
/// facts its producers lack.
#[derive(Clone, PartialEq, Default)]
struct Seen {
    arrivals: Vec<Fact<Arrival>>,
    missing: BTreeSet<String>,
}

struct System<'a> {
    cores: &'a [Core],
    /// Core, thread and callback of a name.
    at: HashMap<&'a str, (usize, usize, usize)>,
}

fn known_blocking(core: &Core) -> Ns {
    let known = core.blocking.iter().filter_map(|b| match b.longest {
        Fact::Known(x) => Some(x),
        Fact::Missing(_) => None,
    });
    known.sum()
}

/// A callback's releases as seen from outside, with nothing else to charge.
fn late(outside: &HashMap<&str, Seen>, name: &str) -> Inside {
    let seen = outside.get(name).cloned().unwrap_or_default();
    seen.arrivals.into_iter().map(|a| (a, 0)).collect()
}

/// Releases inside a window, each with the time its message is on the way.
type Inside = Vec<(Fact<Arrival>, Ns)>;

impl<'a> System<'a> {
    fn callback(&self, name: &str) -> Option<&'a Callback> {
        let &(c, t, i) = self.at.get(name)?;
        Some(&self.cores[c].threads[t].callbacks[i])
    }

    /// Every callback's releases, from the round before. `settled`: a callback
    /// that still has none is released only by a cycle of messages.
    fn outside(
        &self,
        before: &HashMap<&'a str, Seen>,
        known: &HashMap<&'a str, Known>,
        settled: bool,
    ) -> HashMap<&'a str, Seen> {
        let mut out = HashMap::new();
        for c in self
            .cores
            .iter()
            .flat_map(|c| &c.threads)
            .flat_map(|t| &t.callbacks)
        {
            let mut seen = Seen::default();
            for r in &c.releases {
                let (producer, transit) = match r {
                    Release::Every(a) => {
                        seen.arrivals.push(a.clone());
                        continue;
                    }
                    Release::After { callback, transit } => (callback, transit),
                };
                if !self.at.contains_key(producer.as_str()) {
                    seen.arrivals.push(Fact::Missing(format!(
                        "what {producer} is, which releases {}",
                        c.name
                    )));
                    continue;
                };
                let k = known.get(producer.as_str()).cloned().unwrap_or_default();
                if k.overloaded {
                    seen.arrivals.push(Fact::Missing(format!(
                        "when {producer} ends: its CPU is overloaded"
                    )));
                    continue;
                }
                seen.missing.extend(k.missing.iter().cloned());
                let transit = match transit {
                    Fact::Known(t) => *t,
                    Fact::Missing(what) => {
                        seen.missing.insert(what.clone());
                        0
                    }
                };
                let Some(p) = before.get(producer.as_str()) else {
                    continue;
                };
                seen.missing.extend(p.missing.iter().cloned());
                seen.arrivals.extend(p.arrivals.iter().map(|a| match a {
                    Fact::Known(a) => Fact::Known(Arrival {
                        period: a.period,
                        jitter: a.jitter.saturating_add(k.window).saturating_add(transit),
                    }),
                    m => m.clone(),
                }));
            }
            if seen.arrivals.len() > STREAMS || (settled && seen.arrivals.is_empty()) {
                seen.arrivals = vec![Fact::Missing(format!(
                    "how often {} is released: its messages come round a cycle, or by more than \
                     {STREAMS} ways",
                    c.name
                ))];
            }
            out.insert(c.name.as_str(), seen);
        }
        out
    }

    /// `callback`'s releases inside the busy window of `level`.
    fn inside(
        &self,
        callback: &'a Callback,
        level: Level,
        outside: &HashMap<&'a str, Seen>,
        done: &mut HashMap<&'a str, Option<Inside>>,
    ) -> Inside {
        match done.get(callback.name.as_str()) {
            Some(Some(found)) => return found.clone(),
            // A cycle of messages.
            Some(None) => return late(outside, &callback.name),
            None => {}
        }
        done.insert(&callback.name, None);
        let blocking = level.blocking(self.cores);
        let mut out = Inside::new();
        for r in &callback.releases {
            match r {
                Release::Every(a) => out.push((a.clone(), 0)),
                Release::After {
                    callback: p,
                    transit,
                } => {
                    let here = self
                        .at
                        .get(p.as_str())
                        .is_some_and(|&at| level.holds(self.cores, at));
                    let (Some(producer), true) = (self.callback(p), here) else {
                        // One producer outside the window: as seen from outside.
                        out = late(outside, &callback.name);
                        break;
                    };
                    let way = match transit {
                        Fact::Known(t) => t.saturating_add(blocking),
                        Fact::Missing(_) => blocking,
                    };
                    let before = self.inside(producer, level, outside, done);
                    out.extend(before.into_iter().map(|(a, _)| (a, way)));
                }
            }
        }
        if out.len() > STREAMS {
            out = late(outside, &callback.name);
        }
        done.insert(&callback.name, Some(out.clone()));
        out
    }

    /// Everything that can delay the work of `level`, and the facts it lacks.
    fn sources(
        &self,
        level: Level,
        outside: &HashMap<&'a str, Seen>,
        by_source: bool,
    ) -> (Vec<Source>, BTreeSet<String>) {
        let core = level.core;
        let here = &self.cores[core];
        let me = &here.threads[level.thread];
        let mut known = Vec::new();
        let mut missing = BTreeSet::new();
        for b in &here.blocking {
            match &b.longest {
                Fact::Known(once) => known.push(Source {
                    name: b.name.clone(),
                    once: *once,
                    cost: 0,
                    arrival: None,
                    also: Vec::new(),
                }),
                Fact::Missing(what) => {
                    missing.insert(what.clone());
                }
            }
        }
        let mut longest: Option<(&str, Ns)> = None;
        for c in level.below(self.cores) {
            match &c.cost {
                Fact::Known(x) if longest.is_none_or(|(_, l)| *x > l) => {
                    longest = Some((&c.name, *x));
                }
                Fact::Known(_) => {}
                Fact::Missing(what) => {
                    missing.insert(what.clone());
                }
            }
        }
        if let Some((name, once)) = longest {
            known.push(Source {
                name: format!("{name}, already running"),
                once,
                cost: 0,
                arrival: None,
                also: Vec::new(),
            });
        }
        let mut repeated = |name: String, cost, arrival: Arrival, also: Vec<(Ns, Arrival)>| {
            known.push(Source {
                name,
                once: 0,
                cost,
                arrival: Some(arrival),
                also,
            });
        };
        for l in &here.loads {
            if l.above.is_some_and(|p| p < me.priority) {
                continue;
            }
            match &l.work {
                Fact::Known((cost, arrival)) => {
                    repeated(l.name.clone(), *cost, *arrival, l.also.clone())
                }
                Fact::Missing(what) => {
                    missing.insert(what.clone());
                }
            }
        }
        let mut done = HashMap::new();
        for (ti, t) in here.threads.iter().enumerate() {
            if t.priority < me.priority {
                continue;
            }
            missing.extend(t.missing.iter().cloned());
            for (ci, c) in t.callbacks.iter().enumerate() {
                if !level.holds(self.cores, (core, ti, ci)) {
                    continue;
                }
                if let Some(seen) = outside.get(c.name.as_str()) {
                    missing.extend(seen.missing.iter().cloned());
                }
                let cost = match &c.cost {
                    Fact::Known(x) => Some(*x),
                    Fact::Missing(what) => {
                        missing.insert(what.clone());
                        None
                    }
                };
                let releases = if by_source {
                    self.inside(c, level, outside, &mut done)
                } else {
                    late(outside, &c.name)
                };
                for (a, way) in releases {
                    match a {
                        Fact::Known(a) => {
                            if let Some(cost) = cost {
                                repeated(c.name.clone(), cost, a, Vec::new());
                            }
                            if way > 0 {
                                repeated(
                                    format!("waiting for the message to {}", c.name),
                                    way,
                                    a,
                                    Vec::new(),
                                );
                            }
                        }
                        Fact::Missing(what) => {
                            missing.insert(what);
                        }
                    }
                }
            }
        }
        (known, missing)
    }

    fn verdict(&self, level: Level, outside: &HashMap<&'a str, Seen>) -> (Outcome, Vec<Share>) {
        let (found, (sources, missing)) = [true, false]
            .map(|by_source| self.sources(level, outside, by_source))
            .map(|s| (window(&s.0), s))
            .into_iter()
            .min_by_key(|(found, (_, missing))| (!missing.is_empty(), found.is_none(), *found))
            .expect("two");
        let mut shares: BTreeMap<String, Share> = BTreeMap::new();
        for s in sources {
            let (work, times) = match s.arrival {
                Some(_) => s.released(found.unwrap_or(1)).unwrap_or((s.cost, 1)),
                None => (0, 1),
            };
            let share = shares.entry(s.name.clone()).or_insert(Share {
                name: s.name,
                times: 0,
                total: 0,
            });
            share.times += times;
            share.total += s.once + work;
        }
        let mut shares: Vec<Share> = shares.into_values().filter(|s| s.total > 0).collect();
        shares.sort_by_key(|s| std::cmp::Reverse(s.total));
        (
            match (found, missing.is_empty()) {
                (None, _) => Outcome::Overloaded,
                (Some(x), true) => Outcome::Bounded(x),
                (known, false) => Outcome::Unbounded {
                    missing: missing.into_iter().collect(),
                    known,
                },
            },
            shares,
        )
    }
}

/// What [`analyse`] found.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Analysis {
    /// The verdict of every callback, by core, in the order given.
    pub verdicts: Vec<Vec<Verdict>>,
    /// Each core's known work, as [`Analysis::most_work`] counts it.
    work: Vec<(Vec<Pairs>, Ns)>,
    /// The period and jitter of each callback that one stream releases by a
    /// message, where nothing about it is missing.
    messages: HashMap<String, Arrival>,
}

impl Analysis {
    /// `core` with each callback that a message releases released by a
    /// period and a jitter instead, as [`certificate::case`] states it. The
    /// jitter holds how late what sends the message can end and how long the
    /// message is on its way. That a run keeps it is not proved. A callback
    /// released by several streams, or with a fact missing, stays as it is.
    pub fn stated(&self, core: &Core) -> Core {
        let mut core = core.clone();
        for c in core.threads.iter_mut().flat_map(|t| &mut t.callbacks) {
            if let ([Release::After { .. }], Some(a)) =
                (c.releases.as_slice(), self.messages.get(&c.name))
            {
                c.releases = vec![Release::Every(Fact::Known(*a))];
            }
        }
        core
    }

    /// The most CPU time the known work of `core` takes in any window of this
    /// length; `None` when it is overloaded.
    ///
    /// Let the CPU have been busy for `d` when the window starts, at most the
    /// longest response time. Work in the window was released since then, and
    /// `d` of it, less one round of blocking, is already done.
    pub fn most_work(&self, core: usize, window: Ns) -> Option<Ns> {
        let longest = self.verdicts[core]
            .iter()
            .map(|v| match &v.outcome {
                Outcome::Bounded(x) => Some(*x),
                Outcome::Unbounded { known, .. } => *known,
                Outcome::Overloaded => None,
            })
            .try_fold(0, |a, x| Some(a.max(x?)))?;
        let (work, blocking) = &self.work[core];
        let end = window.checked_add(longest)?;
        // The sum only grows where one more release fits in.
        let steps = work.iter().flatten().flat_map(|(_, a)| {
            let first = a.eta(window).unwrap_or(0);
            let last = a.eta(end).unwrap_or(0);
            (first..last).map(|n| (n * a.period).saturating_sub(a.jitter) + 1)
        });
        let mut most = 0;
        for x in std::iter::once(window).chain(steps) {
            let released = work
                .iter()
                .try_fold(0u64, |sum, pairs| sum.checked_add(least_demand(pairs, x)?))?;
            most = most.max(released.saturating_sub(x.saturating_sub(window)));
        }
        most.checked_add(*blocking)
    }
}

/// Analyse the CPUs of one system together, since a message released on one
/// can release a callback on another.
pub fn analyse(cores: &[Core]) -> Analysis {
    let mut at = HashMap::new();
    for (c, core) in cores.iter().enumerate() {
        for (t, thread) in core.threads.iter().enumerate() {
            for (i, cb) in thread.callbacks.iter().enumerate() {
                at.insert(cb.name.as_str(), (c, t, i));
            }
        }
    }
    let system = System { cores, at };
    let mut known: HashMap<&str, Known> = HashMap::new();
    let mut outside: HashMap<&str, Seen> = HashMap::new();
    let mut settled = false;
    let mut round = 0;
    let verdicts = loop {
        let next_outside = system.outside(&outside, &known, settled);
        let mut verdicts: Vec<Vec<Verdict>> = cores
            .iter()
            .enumerate()
            .map(|(core, c)| {
                let mut out = Vec::new();
                for (thread, t) in c.threads.iter().enumerate() {
                    // One window for each rank, or one for the thread.
                    let mut done: BTreeMap<Option<i64>, (Outcome, Vec<Share>)> = BTreeMap::new();
                    for cb in &t.callbacks {
                        let rank = match t.dispatch {
                            Dispatch::AnyOrder => None,
                            Dispatch::Ranked => Some(cb.rank),
                        };
                        let level = Level { core, thread, rank };
                        let (outcome, shares) = done
                            .entry(rank)
                            .or_insert_with(|| system.verdict(level, &next_outside));
                        out.push(Verdict {
                            callback: cb.name.clone(),
                            best: cb.best.unwrap_or(0),
                            outcome: outcome.clone(),
                            shares: shares.clone(),
                        });
                    }
                }
                out
            })
            .collect();
        let names = cores
            .iter()
            .map(|c| c.threads.iter().flat_map(|t| &t.callbacks));
        let next: HashMap<&str, Known> = names
            .flatten()
            .zip(verdicts.iter().flatten())
            .map(|(c, v)| (c.name.as_str(), Known::of(&v.outcome)))
            .collect();
        if next == known && next_outside == outside {
            if settled || outside.values().all(|s| !s.arrivals.is_empty()) {
                break verdicts;
            }
            settled = true;
            continue;
        }
        round += 1;
        if round > ROUNDS + at_most(cores) {
            // Response times that keep raising each other have no bound.
            for v in verdicts.iter_mut().flatten() {
                if next.get(v.callback.as_str()) != known.get(v.callback.as_str()) {
                    v.outcome = Outcome::Overloaded;
                }
            }
            // Nor has anything that a thread of the same system delays.
            if verdicts
                .iter()
                .flatten()
                .any(|v| v.outcome == Outcome::Overloaded)
            {
                for v in verdicts.iter_mut().flatten() {
                    if let Outcome::Bounded(x) = v.outcome {
                        v.outcome = Outcome::Unbounded {
                            missing: vec![
                                "response times that settle: some keep raising each \
                                           other"
                                    .into(),
                            ],
                            known: Some(x),
                        };
                    }
                }
            }
            break verdicts;
        }
        known = next;
        outside = next_outside;
    };
    let work = cores
        .iter()
        .map(|core| {
            let loads = core.loads.iter().filter_map(|l| match &l.work {
                Fact::Known(w) => Some(std::iter::once(*w).chain(l.also.iter().copied()).collect()),
                Fact::Missing(_) => None,
            });
            let callbacks = core
                .threads
                .iter()
                .flat_map(|t| &t.callbacks)
                .flat_map(|c| {
                    let seen = outside.get(c.name.as_str()).cloned().unwrap_or_default();
                    let Fact::Known(cost) = c.cost else {
                        return vec![];
                    };
                    let known = seen.arrivals.into_iter().filter_map(|a| match a {
                        Fact::Known(a) => Some(vec![(cost, a)]),
                        Fact::Missing(_) => None,
                    });
                    known.collect()
                });
            (loads.chain(callbacks).collect(), known_blocking(core))
        })
        .collect();
    let messages = outside
        .iter()
        .filter_map(|(name, seen)| match seen.arrivals.as_slice() {
            [Fact::Known(a)] if seen.missing.is_empty() => Some((name.to_string(), *a)),
            _ => None,
        })
        .collect();
    Analysis {
        verdicts,
        work,
        messages,
    }
}

/// Callbacks in all: a fact travels at most this many rounds.
fn at_most(cores: &[Core]) -> usize {
    let threads = cores.iter().flat_map(|c| &c.threads);
    threads.map(|t| t.callbacks.len()).sum()
}

impl Known {
    fn of(outcome: &Outcome) -> Self {
        match outcome {
            Outcome::Bounded(x) => Self {
                window: *x,
                ..Default::default()
            },
            Outcome::Unbounded { missing, known } => Self {
                window: known.unwrap_or(0),
                missing: missing.iter().cloned().collect(),
                overloaded: false,
            },
            Outcome::Overloaded => Self {
                overloaded: true,
                ..Default::default()
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: Ns = 1_000_000;

    fn cb(name: &str, cost: Ns, period: Ns, jitter: Ns) -> Callback {
        Callback {
            name: name.into(),
            cost: Fact::Known(cost * MS),
            best: None,
            rank: 0,
            releases: vec![Release::Every(Fact::Known(Arrival {
                period: period * MS,
                jitter: jitter * MS,
            }))],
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
    fn one(core: &Core) -> Vec<Verdict> {
        analyse(std::slice::from_ref(core)).verdicts.remove(0)
    }
    fn bounds(core: &Core) -> Vec<Option<u64>> {
        one(core)
            .iter()
            .map(|v| match v.outcome {
                Outcome::Bounded(x) => Some(x / MS),
                _ => None,
            })
            .collect()
    }

    /// Burns and Wellings, Real-Time Systems and Programming Languages, the
    /// fixed-priority example with C = 3, 3, 5 and T = 7, 12, 20: responses 3,
    /// 6 and 20. Where a thread's busy window holds one job of its own, the
    /// bound is the exact response time.
    #[test]
    fn a_textbook_task_set() {
        let core = Core {
            threads: vec![
                thread("a", 3, vec![cb("a", 3, 7, 0)]),
                thread("b", 2, vec![cb("b", 3, 12, 0)]),
                thread("c", 1, vec![cb("c", 5, 20, 0)]),
            ],
            ..Default::default()
        };
        assert_eq!(bounds(&core), [Some(3), Some(6), Some(20)]);
    }

    #[test]
    fn a_window_that_ends_at_a_release_does_not_count_it() {
        let a = Arrival {
            period: 10,
            jitter: 0,
        };
        assert_eq!(
            [1, 9, 10, 11, 20, 21].map(|w| a.eta(w).unwrap()),
            [1, 1, 1, 2, 2, 3]
        );
        let late = Arrival {
            period: 10,
            jitter: 1,
        };
        assert_eq!([9, 10].map(|w| late.eta(w).unwrap()), [1, 2]);
    }

    #[test]
    fn equal_priorities_blocking_and_jitter_all_delay() {
        let two = |jitter| Core {
            threads: vec![
                thread("a", 1, vec![cb("a", 3, 10, jitter)]),
                thread("b", 1, vec![cb("b", 4, 20, 0)]),
            ],
            blocking: vec![Blocking {
                name: "kernel".into(),
                longest: Fact::Known(2 * MS),
            }],
            ..Default::default()
        };
        assert_eq!(bounds(&two(0)), [Some(9), Some(9)]);
        assert_eq!(bounds(&two(2)), [Some(12), Some(12)], "a second release");
    }

    #[test]
    fn a_missing_fact_is_named_only_where_it_can_delay() {
        let mut low = thread("low", 1, vec![cb("low", 1, 10, 0)]);
        low.callbacks[0].cost = Fact::Missing("the cost of low".into());
        let core = Core {
            threads: vec![thread("high", 2, vec![cb("high", 1, 10, 0)]), low],
            ..Default::default()
        };
        let v = one(&core);
        assert_eq!(v[0].outcome, Outcome::Bounded(MS));
        assert_eq!(
            v[1].outcome,
            Outcome::Unbounded {
                missing: vec!["the cost of low".into()],
                known: Some(MS)
            }
        );
    }

    #[test]
    fn a_full_cpu_and_a_zero_period_are_no_bound() {
        let full = Core {
            threads: vec![thread("a", 1, vec![cb("a", 6, 10, 0), cb("b", 6, 10, 0)])],
            ..Default::default()
        };
        assert_eq!(one(&full)[0].outcome, Outcome::Overloaded);
        let zero = Core {
            threads: vec![thread("a", 1, vec![cb("a", 1, 0, 0)])],
            ..Default::default()
        };
        assert_eq!(one(&zero)[0].outcome, Outcome::Overloaded);
    }

    #[test]
    fn a_load_delays_only_the_threads_it_is_above() {
        let core = Core {
            threads: vec![
                thread("a", 5, vec![cb("a", 1, 10, 0)]),
                thread("b", 3, vec![cb("b", 1, 10, 0)]),
            ],
            loads: vec![Load {
                name: "server".into(),
                above: Some(4),
                also: Vec::new(),
                work: Fact::Known((
                    2 * MS,
                    Arrival {
                        period: 100 * MS,
                        jitter: 0,
                    },
                )),
            }],
            ..Default::default()
        };
        assert_eq!(bounds(&core), [Some(1), Some(4)]);
    }

    fn after(name: &str, cost: Ns, producer: &str, transit: Ns) -> Callback {
        Callback {
            name: name.into(),
            cost: Fact::Known(cost * MS),
            best: None,
            rank: 0,
            releases: vec![Release::After {
                callback: producer.into(),
                transit: Fact::Known(transit * MS),
            }],
        }
    }

    /// `last` follows `mid` and is more urgent, so each delays the other. By
    /// lateness alone the two would raise each other without end at this load.
    #[test]
    fn a_consumer_in_its_producers_window_is_counted_by_the_source() {
        let core = Core {
            threads: vec![
                thread("first", 3, vec![cb("first", 3, 20, 0)]),
                thread("mid", 1, vec![after("mid", 8, "first", 1)]),
                thread("last", 2, vec![after("last", 4, "mid", 1)]),
            ],
            ..Default::default()
        };
        // mid: 3 + 8 + 4, and 1 + 1 on the way. last: up to 22 late, so two of
        // it, and first.
        assert_eq!(bounds(&core), [Some(3), Some(17), Some(11)]);
    }

    /// The same with a kernel section of 1: charged once, and once more for
    /// each message on its way, since the CPU may go idle while it is (#0127,
    /// a mutant that dropped the second charge survived). mid: 17 + 1 + 2.
    #[test]
    fn blocking_is_charged_again_for_each_message_on_its_way() {
        let core = Core {
            threads: vec![
                thread("first", 3, vec![cb("first", 3, 20, 0)]),
                thread("mid", 1, vec![after("mid", 8, "first", 1)]),
                thread("last", 2, vec![after("last", 4, "mid", 1)]),
            ],
            blocking: vec![Blocking {
                name: "kernel".into(),
                longest: Fact::Known(MS),
            }],
            ..Default::default()
        };
        assert_eq!(bounds(&core)[1], Some(20));
    }

    /// Response times that keep raising each other through messages, across
    /// CPUs, never settle: the analysis stops after its round limit and gives
    /// no bound (#0127; no test reached that branch, and ten mutants survived
    /// in it). `x` on CPU 1 follows `l`, and `h` follows `x` above `l` on CPU 0.
    /// `h` is late by `x`'s response, and `x` by `l`'s, so each round `l`'s
    /// window lets in more of `h`, which makes `h` later still: at a cost of
    /// 4.5 ms in 10 ms the window grows by about one release of `h` a round,
    /// slowly enough that it is still far from the horizon at the limit.
    #[test]
    fn response_times_that_never_settle_give_no_bound() {
        let every = |period| Release::Every(Fact::Known(Arrival { period, jitter: 0 }));
        let follows = |producer: &str| Release::After {
            callback: producer.into(),
            transit: Fact::Known(0),
        };
        let callback = |name: &str, cost, release| Callback {
            name: name.into(),
            cost: Fact::Known(cost),
            best: None,
            rank: 0,
            releases: vec![release],
        };
        let cores = [
            Core {
                threads: vec![
                    thread("h", 2, vec![callback("h", 4_500_000, follows("x"))]),
                    thread("l", 1, vec![callback("l", MS, every(10 * MS))]),
                ],
                ..Default::default()
            },
            Core {
                threads: vec![thread("x", 1, vec![callback("x", 100_001, follows("l"))])],
                ..Default::default()
            },
        ];
        let verdicts = analyse(&cores).verdicts;
        let outcome = |c: usize, i: usize| verdicts[c][i].outcome.clone();
        // What still moved in the last round is overloaded ...
        assert_eq!(outcome(1, 0), Outcome::Overloaded);
        // ... and what it delays has no bound, naming why, with the window
        // the last round found (where the round limit is, exactly: one round
        // more or fewer moves it).
        let unsettled = |known: Ns| Outcome::Unbounded {
            missing: vec!["response times that settle: some keep raising each other".into()],
            known: Some(known),
        };
        assert_eq!(outcome(0, 0), unsettled(463_500_000));
        assert_eq!(outcome(0, 1), unsettled(570_000_000));
    }

    /// What makes a window, for a reader: the textbook set's lowest thread is
    /// a three times, b twice and itself once.
    #[test]
    fn a_window_names_what_makes_it() {
        let core = Core {
            threads: vec![
                thread("a", 3, vec![cb("a", 3, 7, 0)]),
                thread("b", 2, vec![cb("b", 3, 12, 0)]),
                thread("c", 1, vec![cb("c", 5, 20, 0)]),
            ],
            ..Default::default()
        };
        let shares: Vec<(String, u64, Ns)> = one(&core)[2]
            .shares
            .iter()
            .map(|s| (s.name.clone(), s.times, s.total / MS))
            .collect();
        assert_eq!(
            shares,
            [("a".into(), 3, 9), ("b".into(), 2, 6), ("c".into(), 1, 5)]
        );
    }

    /// The most work in a window: two 4 ms callbacks every 10 ms, the CPU busy
    /// for up to 8 ms before the window. A window of 10 ms that starts 1 ns
    /// after a release meets both runs of the next one: 16 ms, less the 1 ns
    /// already done.
    const US: Ns = 1_000;

    /// A host term as `ros_launch_resolve` builds it: each pair's cost may
    /// fall at the end of one period and the start of the next.
    fn windows(pairs: &[(Ns, Ns)]) -> Load {
        let pair = |&(cost, period): &(Ns, Ns)| {
            (
                cost,
                Arrival {
                    period,
                    jitter: period - cost,
                },
            )
        };
        Load {
            name: "middleware".into(),
            above: None,
            work: Fact::Known(pair(&pairs[0])),
            also: pairs[1..].iter().map(pair).collect(),
        }
    }

    fn bound_with(callback: Callback, load: Load) -> Ns {
        let core = Core {
            threads: vec![thread("t", 10, vec![callback])],
            loads: vec![load],
            ..Default::default()
        };
        match analyse(&[core]).verdicts[0][0].outcome {
            Outcome::Bounded(x) => x,
            ref o => panic!("{o:?}"),
        }
    }

    /// #161, with the rt_av_demo trace's rows: a short window charges the
    /// 10 ms row (twice, 3.33 ms) where the 100 ms row would charge 3.88 ms,
    /// and a long one keeps the 100 ms row's rate where the 10 ms row would
    /// charge five bursts. Either way the least, never above either alone.
    #[test]
    fn several_windows_charge_the_least() {
        let rows = [(1666 * US, 10 * MS), (3882 * US, 100 * MS)];
        for (cost, period, want) in [(5, 50, 8332 * US), (30, 200, 37764 * US)] {
            let both = bound_with(cb("t", cost, period, 0), windows(&rows));
            let short = bound_with(cb("t", cost, period, 0), windows(&rows[..1]));
            let long = bound_with(cb("t", cost, period, 0), windows(&rows[1..]));
            assert_eq!(both, want, "{cost} {period}: {short} {long}");
            assert!(both <= short && both <= long, "{both} {short} {long}");
            assert!(both < short.max(long));
        }
    }

    /// A burst is charged in full in a window shorter than the term's
    /// period, never a share of it (16.7% of 1 ms would be 0.17 ms): with a
    /// 1 ms callback the window holds two bursts of 1.666 ms, one at the end
    /// of a period and one at the start of the next, so 4.332 ms.
    #[test]
    fn a_burst_inside_a_short_window_is_charged_in_full() {
        let rows = [(1666 * US, 10 * MS), (3882 * US, 100 * MS)];
        assert_eq!(bound_with(cb("t", 1, 50, 0), windows(&rows)), 4332 * US);
    }

    /// More work in any one pair never shortens a bound.
    #[test]
    fn a_larger_window_cost_never_shortens_a_bound() {
        let mut last = [0; 2];
        for extra in (0..2000).step_by(100) {
            for (i, last) in last.iter_mut().enumerate() {
                let mut rows = [(1666 * US, 10 * MS), (3882 * US, 100 * MS)];
                rows[i].0 += extra * US;
                let b = bound_with(cb("t", 30, 200, 0), windows(&rows));
                assert!(b >= *last, "pair {i} +{extra} us: {b} < {last}");
                *last = b;
            }
        }
    }

    #[test]
    fn the_most_work_in_a_window() {
        let core = Core {
            threads: vec![
                thread("a", 2, vec![cb("a", 4, 10, 0)]),
                thread("b", 1, vec![cb("b", 4, 10, 0)]),
            ],
            ..Default::default()
        };
        let found = analyse(std::slice::from_ref(&core));
        assert_eq!(found.most_work(0, 10 * MS), Some(16 * MS - 1));
        assert_eq!(found.most_work(0, 12 * MS), Some(16 * MS));
    }

    /// A message almost a period on its way meets the next, prompt one.
    #[test]
    fn a_late_message_and_the_next_are_both_counted() {
        let core = |transit| Core {
            threads: vec![
                thread("p", 3, vec![cb("p", 10, 100, 0)]),
                thread("c", 2, vec![after("c", 10, "p", transit)]),
                thread("v", 1, vec![cb("v", 5, 97, 0)]),
            ],
            ..Default::default()
        };
        assert_eq!(bounds(&core(90))[2], Some(35));
        assert_eq!(bounds(&core(0))[2], Some(25));
        let mut r = simulate::Random::new(1);
        let picks = simulate::Picks::Snapshot;
        let seen =
            simulate::longest_responses(&core(90), picks, false, 400_000 * MS, &mut r).longest;
        assert!((26..=35).contains(&(seen[2] / MS)), "{seen:?}");
    }

    #[test]
    fn a_message_crosses_to_another_cpu() {
        let a = Core {
            threads: vec![thread("a", 1, vec![cb("a", 5, 20, 0)])],
            ..Default::default()
        };
        let b = Core {
            threads: vec![thread("b", 1, vec![after("b", 5, "a", 1)])],
            ..Default::default()
        };
        let found = analyse(&[a.clone(), b.clone()]);
        assert_eq!(found.verdicts[1][0].outcome, Outcome::Bounded(5 * MS));
        // Releases up to 6 late: two in 25 ms.
        assert_eq!(found.most_work(1, 25 * MS), Some(10 * MS));
        let mut lost = a;
        lost.threads[0].callbacks[0].cost = Fact::Missing("the cost of a".into());
        let v = &analyse(&[lost, b]).verdicts[1][0];
        assert!(matches!(&v.outcome, Outcome::Unbounded { missing, .. }
            if missing == &["the cost of a".to_string()]));
    }

    #[test]
    fn a_cycle_of_messages_has_no_bound() {
        let core = Core {
            threads: vec![
                thread("a", 1, vec![after("a", 1, "b", 0)]),
                thread("b", 2, vec![after("b", 1, "a", 0)]),
            ],
            ..Default::default()
        };
        for v in one(&core) {
            assert!(!matches!(v.outcome, Outcome::Bounded(_)), "{v:?}");
        }
        let mut fed = core;
        let every = cb("x", 1, 20, 0).releases;
        fed.threads[0].callbacks[0].releases.extend(every);
        for v in one(&fed) {
            assert!(!matches!(v.outcome, Outcome::Bounded(_)), "{v:?}");
        }
    }

    /// Three callbacks of one ranked thread under a more urgent one. The middle:
    /// itself, the urgent one, and whichever less urgent one is running.
    #[test]
    fn a_rank_waits_for_one_less_urgent_callback() {
        let ranked = |rank, c: Callback| Callback { rank, ..c };
        let mut core = Core {
            threads: vec![
                thread(
                    "t",
                    1,
                    vec![
                        ranked(3, cb("urgent", 1, 50, 0)),
                        ranked(2, cb("middle", 2, 50, 0)),
                        ranked(1, cb("slow", 9, 50, 0)),
                        ranked(1, cb("other", 4, 50, 0)),
                    ],
                ),
                thread("above", 2, vec![cb("above", 1, 20, 0)]),
            ],
            ..Default::default()
        };
        assert_eq!(bounds(&core)[0], Some(17), "any order: everything once");
        core.threads[0].dispatch = Dispatch::Ranked;
        assert_eq!(
            bounds(&core),
            [Some(11), Some(13), Some(17), Some(17), Some(1)]
        );
    }

    #[test]
    fn the_callback_already_running_is_met() {
        let core = Core {
            threads: vec![Thread {
                dispatch: Dispatch::Ranked,
                ..thread(
                    "t",
                    1,
                    vec![
                        Callback {
                            rank: 2,
                            ..cb("urgent", 1, 50, 0)
                        },
                        Callback {
                            rank: 1,
                            ..cb("slow", 9, 47, 0)
                        },
                        Callback {
                            rank: 1,
                            ..cb("other", 9, 53, 0)
                        },
                    ],
                )
            }],
            ..Default::default()
        };
        assert_eq!(bounds(&core)[0], Some(10));
        let mut r = simulate::Random::new(1);
        let picks = simulate::Picks::Snapshot;
        let seen = simulate::longest_responses(&core, picks, false, 400_000 * MS, &mut r);
        // One of the two, never both.
        assert!(
            (9..=10).contains(&(seen.longest[0] / MS)),
            "{:?}",
            seen.longest
        );
    }
}
