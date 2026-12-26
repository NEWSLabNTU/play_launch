//! A discrete-event simulation of the model in the crate documentation, to
//! attack the analysis with: no response it produces may be longer than the
//! bound.

use crate::{Core, Dispatch, Fact, Ns, Release};
use std::{cmp::Reverse, collections::BTreeMap};

/// Random numbers without a dependency (xorshift64*).
pub struct Random(u64);

impl Random {
    pub fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn below(&mut self, n: u64) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) % n.max(1)
    }
}

/// One piece of released work.
#[derive(Clone)]
struct Job {
    released: Ns,
    /// What its response is timed from.
    since: Ns,
    left: Ns,
    thread: usize,
    callback: usize,
    started: bool,
}

/// How the executor inside a thread picks, where [`Dispatch::AnyOrder`] leaves
/// it open.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Picks {
    /// The callbacks ready at a polling point, in registration order, one run
    /// of each, then the next polling point: rclcpp.
    Snapshot,
    /// Any callback, its oldest run.
    AnyCallback,
    /// The callback released last, its oldest run.
    NewestCallback,
    /// Any run, a later one of a callback before an earlier one too.
    Random,
    /// The run released last, the least fair order.
    Newest,
}

impl Picks {
    /// Whether the runs of a callback start in the order they were released, and
    /// messages of one sender arrive in the order they were sent: what
    /// [`crate::Analysis::shorter`] needs. The others are for the window alone.
    pub fn keeps_order(self) -> bool {
        !matches!(self, Picks::Random | Picks::Newest)
    }
}

/// What [`longest_responses`] saw, with the time each piece of work ran.
pub struct Seen {
    pub longest: Vec<Ns>,
    /// The shortest response of each callback, `Ns::MAX` where none ended.
    pub shortest: Vec<Ns>,
    /// Start and length, in order.
    pub ran: Vec<(Ns, Ns)>,
}

impl Seen {
    /// The most work in any window of this length.
    pub fn most_work(&self, window: Ns) -> Ns {
        let mut most = 0;
        for (i, &(from, _)) in self.ran.iter().enumerate() {
            let end = from + window;
            let inside = self.ran[i..].iter().take_while(|(at, _)| *at < end);
            most = most.max(inside.map(|(at, len)| (*len).min(end - at)).sum());
        }
        most
    }
}

/// The longest response of each callback, thread by thread, over `length`, every fact
/// of `core` being known. Releases are as early as the arrivals allow
/// (`dense`), or later by a random time; a message takes its longest time on the
/// way, or a random one. Each blocking section starts just
/// before a random release and cannot be preempted.
pub fn longest_responses(
    core: &Core,
    picks: Picks,
    dense: bool,
    length: Ns,
    random: &mut Random,
) -> Seen {
    longest_from_arrival(core, &[], picks, dense, length, random)
}

/// The same, where the callbacks named in `receivers` are the middleware's
/// receiving threads: what follows one is timed from when the message reached
/// that thread, not from when the thread handed it on (#263). Of equal
/// priority a receiver goes before a [`Dispatch::Ranked`] thread that has ended
/// a callback: play_launch's executor yields before it looks for the next.
pub fn longest_from_arrival(
    core: &Core,
    receivers: &[String],
    picks: Picks,
    dense: bool,
    length: Ns,
    random: &mut Random,
) -> Seen {
    let known = |f: &Fact<Ns>| match f {
        Fact::Known(v) => *v,
        Fact::Missing(what) => panic!("the simulator needs {what}"),
    };
    let n = core.threads.len();
    let receives: Vec<bool> = core
        .threads
        .iter()
        .map(|t| t.callbacks.iter().any(|c| receivers.contains(&c.name)))
        .collect();
    let yields = core.threads.iter().any(|t| t.dispatch == Dispatch::Ranked);
    let mut pending: BTreeMap<(Ns, usize), Job> = BTreeMap::new();
    let mut follows: Vec<(&str, usize, usize, Ns)> = Vec::new();
    let mut stream = |thread, callback, cost: Ns, a: &crate::Arrival, r: &mut Random| {
        let mut nominal = if dense { 0 } else { r.below(a.period) };
        let mut last = 0;
        while nominal < length {
            // The first as late as it may be, the rest on time: the burst that
            // release jitter allows.
            let late = match (dense, nominal) {
                (true, 0) => a.jitter,
                (true, _) if nominal >= a.jitter => 0,
                (true, _) => a.jitter - nominal,
                (false, _) => r.below(a.jitter + 1),
            };
            last = last.max(nominal + late);
            let job = Job {
                released: last,
                since: last,
                left: cost,
                thread,
                callback,
                started: false,
            };
            pending.insert((last, pending.len()), job);
            nominal += a.period;
            if !dense && r.below(4) == 0 {
                nominal += r.below(a.period);
            }
        }
    };
    let mut priorities: Vec<i32> = core.threads.iter().map(|t| t.priority).collect();
    for (i, t) in core.threads.iter().enumerate() {
        for (j, c) in t.callbacks.iter().enumerate() {
            for r in &c.releases {
                match r {
                    Release::Every(Fact::Known(a)) => stream(i, j, known(&c.cost), a, random),
                    Release::Every(Fact::Missing(what)) => panic!("the simulator needs {what}"),
                    Release::After { callback, transit } => {
                        follows.push((callback, i, j, known(transit)));
                    }
                }
            }
        }
    }
    for (i, l) in core.loads.iter().enumerate() {
        let Fact::Known((cost, a)) = &l.work else {
            panic!("the simulator needs every load")
        };
        stream(n + i, 0, *cost, a, random);
        priorities.push(l.above.unwrap_or(i32::MAX));
    }
    let section: Ns = core.blocking.iter().map(|b| known(&b.longest)).sum();
    // Blocking sections, each starting 1 ns before a release while no thread
    // has work: only then can a less urgent activity hold the CPU.
    let mut longest: Vec<Vec<Ns>> = core
        .threads
        .iter()
        .map(|t| vec![0; t.callbacks.len()])
        .collect();
    let mut shortest: Vec<Vec<Ns>> = core
        .threads
        .iter()
        .map(|t| vec![Ns::MAX; t.callbacks.len()])
        .collect();
    let mut ran = Vec::new();
    let mut ready: Vec<Job> = Vec::new();
    let mut batch: Vec<Vec<usize>> = vec![Vec::new(); priorities.len()];
    let mut count = pending.len();
    // When each message stream's last one arrived.
    let mut arrived = vec![0; follows.len()];
    let mut now: Ns = 0;
    let arrive = |pending: &mut BTreeMap<(Ns, usize), Job>, ready: &mut Vec<Job>, now: Ns| {
        while let Some(e) = pending.first_entry()
            && e.key().0 <= now
        {
            ready.push(e.remove());
        }
        pending.first_key_value().map(|(k, _)| k.0)
    };
    loop {
        let mut coming = arrive(&mut pending, &mut ready, now);
        if ready.is_empty() {
            let Some(at) = coming else {
                return Seen {
                    longest: longest.concat(),
                    shortest: shortest.concat(),
                    ran,
                };
            };
            now = now.max(at);
            if section > 0 && (dense || random.below(2) == 0) {
                now = now.max((at + section).saturating_sub(1));
            }
            coming = arrive(&mut pending, &mut ready, now);
        }
        // The most urgent thread with work. At equal priority the one that was
        // running goes on, else the longest waiting.
        let thread = ready
            .iter()
            .max_by_key(|j| {
                let first = yields && j.thread < n && receives[j.thread];
                (priorities[j.thread], j.started, first, Reverse(j.released))
            })
            .map(|j| j.thread)
            .expect("not empty");
        let running = ready.iter().position(|j| j.thread == thread && j.started);
        let at = running.unwrap_or_else(|| {
            let mine: Vec<usize> = (0..ready.len())
                .filter(|&i| ready[i].thread == thread)
                .collect();
            if core
                .threads
                .get(thread)
                .is_some_and(|t| t.dispatch == Dispatch::Ranked)
            {
                let ranks = |i: usize| core.threads[thread].callbacks[ready[i].callback].rank;
                let first = |&&i: &&usize| (ranks(i), Reverse(ready[i].released));
                return *mine.iter().max_by_key(first).unwrap();
            }
            let oldest = |c: usize| {
                let of_it = mine.iter().copied().filter(|&i| ready[i].callback == c);
                of_it.min_by_key(|&i| ready[i].released).unwrap()
            };
            match picks {
                Picks::AnyCallback => {
                    let any = mine[random.below(mine.len() as u64) as usize];
                    oldest(ready[any].callback)
                }
                Picks::NewestCallback => {
                    let last = *mine.iter().max_by_key(|&&i| ready[i].released).unwrap();
                    oldest(ready[last].callback)
                }
                Picks::Random => mine[random.below(mine.len() as u64) as usize],
                Picks::Newest => *mine.iter().max_by_key(|&&i| ready[i].released).unwrap(),
                Picks::Snapshot => {
                    if batch[thread].is_empty() {
                        let mut all: Vec<usize> = mine.iter().map(|&i| ready[i].callback).collect();
                        all.sort_unstable_by(|a, b| b.cmp(a));
                        all.dedup();
                        batch[thread] = all;
                    }
                    oldest(batch[thread].pop().unwrap())
                }
            }
        });
        ready[at].started = true;
        let until = coming.map_or(ready[at].left, |c| ready[at].left.min(c - now));
        ran.push((now, until));
        now += until;
        ready[at].left -= until;
        if ready[at].left == 0 {
            let done = ready.swap_remove(at);
            if done.thread >= n {
                continue;
            }
            let seen = &mut longest[done.thread][done.callback];
            *seen = (*seen).max(now - done.since);
            let least = &mut shortest[done.thread][done.callback];
            *least = (*least).min(now - done.since);
            let name = &core.threads[done.thread].callbacks[done.callback].name;
            for (f, &(_, thread, callback, transit)) in
                follows.iter().enumerate().filter(|(_, f)| f.0 == name)
            {
                // Mostly the extremes: one late and the next prompt is what
                // brings two together.
                let way = match random.below(4) {
                    0 => random.below(transit + 1),
                    1 if !dense => 0,
                    _ => transit,
                };
                let mut at = now + way;
                if picks.keeps_order() {
                    at = at.max(arrived[f]);
                    arrived[f] = at;
                }
                let job = Job {
                    released: at,
                    since: if receivers.contains(name) {
                        done.since
                    } else {
                        at
                    },
                    left: known(&core.threads[thread].callbacks[callback].cost),
                    thread,
                    callback,
                    started: false,
                };
                count += 1;
                pending.insert((job.released, count), job);
            }
        }
    }
}
