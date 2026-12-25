//! How long the middleware held its locks in the real-time processes
//! (play_launch #124, part (a)): `LockHolds` events into
//! `interception/locks.json`.
//!
//! The interceptor (`locks.c`) wraps the pthread mutex, read-write lock and
//! condition-wait calls of a process `interception.locks` names, attributes
//! each hold to the library that took the lock, and once a second sends one
//! event per lock held since. This totals them per process and lock.
//!
//! **The largest seen, never a bound.** A run's longest hold is evidence
//! for or against a stated critical-section length, not one: rlm #124's
//! section length is stated, and a run that exceeds it is a violation to
//! report. Nothing here is written into the facts the analysis reads.
//! Wall-time holds include any time the holder was preempted; with
//! `interception.locks: cpu` the holder's CPU time is kept too, and holds
//! that spent more than 20 us off the CPU are counted.
//!
//! **Per phase of the run** (#174, `run_phase`): an event's longest hold is
//! the longest that ended in its second, so each event is given to the phase
//! its second, and that hold, fell in, and the longest is kept per phase with
//! the call site that took the lock.

use super::{
    EventKind, InterceptionEvent, TopicNameAssembly, decode_topic_name_chunk,
    run_phase::{Phase, Phases, SETTLED_AFTER},
};
use serde::Serialize;
use std::{
    collections::{BTreeMap, HashMap, HashSet, VecDeque},
    path::Path,
    sync::Arc,
};

pub const ENV: &str = "PLAY_LAUNCH_INTERCEPTION_LOCKS";
const SO_ENV: &str = "PLAY_LAUNCH_LOCKS_SO";
const SO_NAME: &str = "libplay_launch_locks.so";

/// The preload library that measures, or why `interception.locks` is
/// refused: it is built for x86_64 and aarch64, the two architectures
/// play_launch ships, and a configured measurement is never dropped in
/// silence. It reads no pthread internals; what differs between the two is
/// the version of the condition-wait symbols it forwards to (`locks.c`,
/// `COND_VERSION`: GLIBC_2.3.2 on x86_64, GLIBC_2.17, the only one, on
/// aarch64, per glibc's abilists for 2.35 and 2.39).
pub fn preload_library() -> eyre::Result<std::path::PathBuf> {
    if !cfg!(any(target_arch = "x86_64", target_arch = "aarch64")) {
        eyre::bail!(
            "interception.locks is built for x86_64 and aarch64 only; not for {}",
            std::env::consts::ARCH
        );
    }
    crate::util::preload_library::find(SO_ENV, SO_NAME, "play_launch_locks").ok_or_else(|| {
        eyre::eyre!(
            "interception.locks: {SO_NAME} not found ({})",
            crate::util::preload_library::not_found(SO_ENV, "just build-locks")
        )
    })
}
pub const FILE_NAME: &str = "locks.json";

/// Locks listed per process, longest first; the rest are counted. The
/// longest of every phase are listed too: a startup's long holds would
/// otherwise crowd the steady state's out.
const LISTED: usize = 50;
const LISTED_PER_PHASE: usize = 20;

/// Cyclone DDS's own wrappers around pthread's calls. Every lock it takes is
/// taken from one of them, so its call sites are hidden.
const WRAPPERS: [&str; 3] = ["ddsrt_mutex_", "ddsrt_rwlock_", "ddsrt_cond_"];

/// The functions with which every DDS rmw records a node or an endpoint that
/// appeared or left. One in the steady state is a graph change that this
/// process saw later than play_launch did. The cache's `get_*` calls are not
/// here: a node that asks for the graph takes the same lock with no change.
const GRAPH_CACHE: &str = "rmw_dds_common::GraphCache::";
const GRAPH_CACHE_CHANGES: [&str; 5] = ["add_", "remove_", "update_", "associate_", "dissociate_"];

fn records_a_graph_change(site: &str) -> bool {
    site.split_once(GRAPH_CACHE)
        .is_some_and(|(_, f)| GRAPH_CACHE_CHANGES.iter().any(|c| f.starts_with(c)))
}

#[derive(Debug, Default, Clone)]
struct Totals {
    holds: u64,
    off_cpu: u64,
    max_wall: u64,
    max_cpu: u64,
    /// The call site of `max_wall`, 0 when unknown.
    site: u32,
}

impl Totals {
    fn add(&mut self, o: &Totals) {
        self.holds += o.holds;
        self.off_cpu += o.off_cpu;
        self.max_cpu = self.max_cpu.max(o.max_cpu);
        if o.max_wall > self.max_wall {
            self.max_wall = o.max_wall;
            self.site = o.site;
        }
    }
}

#[derive(Debug, Default, Clone)]
struct Lock {
    lib: u8,
    kind: u8,
    phases: BTreeMap<Phase, Totals>,
}

impl Lock {
    fn whole_run(&self) -> Totals {
        let mut all = Totals::default();
        self.phases.values().for_each(|t| all.add(t));
        all
    }
}

#[derive(Debug, Default)]
pub(super) struct LockBook {
    phases: Arc<Phases>,
    /// Events whose phase is not settled yet, with their ring.
    pending: VecDeque<(usize, InterceptionEvent)>,
    /// (ring, lock address)
    by_lock: HashMap<(usize, u64), Lock>,
    /// (ring, site number)
    sites: HashMap<(usize, u32), TopicNameAssembly>,
    /// Holds a process had no slot left for.
    lost: HashMap<usize, u64>,
}

fn library(lib: u8) -> &'static str {
    match lib {
        1 => "Fast DDS",
        2 => "Cyclone DDS",
        3 => "rmw",
        4 => "iceoryx",
        5 => "rcl",
        _ => "other",
    }
}

fn us(ns: u64) -> f64 {
    ns as f64 / 1e3
}

/// The longest hold of a lock or a library, over the run or in one phase.
#[derive(Debug, Serialize)]
struct Longest {
    holds: u64,
    largest_hold_us: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    largest_hold_cpu_us: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    holds_off_cpu: Option<u64>,
    /// Where the longest hold's lock was taken: "library+0xoffset symbol".
    #[serde(skip_serializing_if = "Option::is_none")]
    site: Option<String>,
    /// The library's own wrapper that hides the call site.
    #[serde(skip_serializing_if = "Option::is_none")]
    site_hidden_by: Option<String>,
}

#[derive(Debug, Serialize)]
struct LockRow {
    library: &'static str,
    kind: &'static str,
    lock: String,
    #[serde(flatten)]
    run: Longest,
    /// Its steady hold is a graph change's (`GRAPH_CACHE`).
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    suspect: bool,
    phases: BTreeMap<Phase, Longest>,
}

#[derive(Debug, Serialize)]
struct LibraryRow {
    library: &'static str,
    locks: usize,
    #[serde(flatten)]
    run: Longest,
    phases: BTreeMap<Phase, Longest>,
}

#[derive(Debug, Serialize)]
struct ProcessRow {
    member: String,
    by_library: Vec<LibraryRow>,
    /// The longest-held locks (`LISTED`, `LISTED_PER_PHASE`).
    locks: Vec<LockRow>,
    locks_not_listed: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    holds_not_counted: Option<u64>,
}

#[derive(Debug, Serialize)]
struct File {
    note: &'static str,
    cpu_time: bool,
    /// False: the run never completed startup, so nothing is steady.
    startup_completed: bool,
    /// Times nodes or endpoints appeared or left between startup and shutdown.
    graph_changes: usize,
    /// Locks with `suspect`: above 0, a graph change was counted as steady.
    steady_suspects: usize,
    processes: Vec<ProcessRow>,
}

impl LockBook {
    /// Give each hold the phase `phases` says it fell in.
    pub(super) fn watch(&mut self, phases: Option<Arc<Phases>>) {
        self.phases = phases.unwrap_or_default();
    }

    pub(super) fn observe(&mut self, ring: usize, e: &InterceptionEvent) {
        if e.kind == EventKind::LockSite {
            let (idx, total, n, buf) = decode_topic_name_chunk(e);
            self.sites
                .entry((ring, e.topic_hash as u32))
                .or_insert_with(|| TopicNameAssembly::new(total.max(1)))
                .add(idx, &buf[..n]);
            return;
        }
        debug_assert_eq!(e.kind, EventKind::LockHolds);
        if e._pad[2] == 1 {
            *self.lost.entry(ring).or_default() = e.topic_hash;
            return;
        }
        self.pending.push_back((ring, *e));
    }

    /// Count the events old enough that the run's phase around them is known.
    pub(super) fn settle(&mut self, now_ns: u64) {
        let before = now_ns.saturating_sub(SETTLED_AFTER.as_nanos() as u64);
        while let Some((ring, e)) = self.pending.pop_front_if(|(_, e)| e.monotonic_ns <= before) {
            self.count(ring, &e);
        }
    }

    /// Count what is left, at the end of the run.
    pub(super) fn settle_all(&mut self) {
        while let Some((ring, e)) = self.pending.pop_front() {
            self.count(ring, &e);
        }
    }

    fn count(&mut self, ring: usize, e: &InterceptionEvent) {
        // The holds ended since the last reading; the longest may have begun
        // before it.
        let span = u64::from(e.payload_bytes) * 1_000_000 + e.topic_hash;
        let phase = self
            .phases
            .of(e.monotonic_ns.saturating_sub(span), e.monotonic_ns);
        let lock = self.by_lock.entry((ring, e.handle)).or_default();
        lock.lib = e._pad[0];
        lock.kind = e._pad[1];
        lock.phases.entry(phase).or_default().add(&Totals {
            holds: e.stamp_sec.max(0) as u64,
            off_cpu: u64::from(e.stamp_nanosec),
            max_wall: e.topic_hash,
            max_cpu: e.cpu_ns,
            site: e.tid,
        });
    }

    fn suspect(&self, ring: usize, lock: &Lock) -> bool {
        lock.phases
            .get(&Phase::Steady)
            .and_then(|t| self.sites.get(&(ring, t.site))?.assembled())
            .is_some_and(|site| records_a_graph_change(&site))
    }

    /// Locks whose steady figure is a graph change's.
    pub(super) fn steady_suspects(&self) -> usize {
        self.by_lock
            .iter()
            .filter(|((ring, _), l)| self.suspect(*ring, l))
            .count()
    }

    fn longest(&self, ring: usize, t: &Totals, cpu_time: bool) -> Longest {
        let name = self
            .sites
            .get(&(ring, t.site))
            .and_then(TopicNameAssembly::assembled);
        let wrapper = name.as_deref().and_then(|n| {
            let symbol = n.split_once(' ')?.1;
            WRAPPERS
                .iter()
                .any(|w| symbol.starts_with(w))
                .then(|| symbol.to_string())
        });
        Longest {
            holds: t.holds,
            largest_hold_us: us(t.max_wall),
            largest_hold_cpu_us: cpu_time.then(|| us(t.max_cpu)),
            holds_off_cpu: cpu_time.then_some(t.off_cpu),
            site: name.filter(|_| wrapper.is_none()),
            site_hidden_by: wrapper,
        }
    }

    fn file(&self, member: &dyn Fn(usize) -> String) -> File {
        let cpu_time = self
            .by_lock
            .values()
            .any(|l| l.phases.values().any(|t| t.max_cpu > 0));
        let mut rings: Vec<usize> = self.by_lock.keys().map(|k| k.0).collect();
        rings.sort_unstable();
        rings.dedup();
        let processes = rings
            .into_iter()
            .map(|ring| self.process(ring, member(ring), cpu_time))
            .collect();
        File {
            note: "The largest hold seen in this run, per lock and phase of the run, never a \
                   bound: a stated critical-section length is judged against it. Wall-time \
                   holds include time the holder was preempted. A second that touches startup, \
                   a graph change or shutdown is counted there, not as steady. A blocking term \
                   taken from `steady` holds only while no node, endpoint or participant \
                   appears or leaves, play_launch's own service clients included; otherwise \
                   the term is max(steady, graph_change). With `steady_suspects` above 0, \
                   `steady` itself may include a graph change. A site's symbol is the nearest \
                   exported one.",
            cpu_time,
            startup_completed: self.phases.startup_is_done(),
            graph_changes: self.phases.graph_changes(),
            steady_suspects: self.steady_suspects(),
            processes,
        }
    }

    fn process(&self, ring: usize, member: String, cpu_time: bool) -> ProcessRow {
        let mut locks: Vec<(u64, &Lock, Totals)> = self
            .by_lock
            .iter()
            .filter(|((r, _), _)| *r == ring)
            .map(|((_, address), l)| (*address, l, l.whole_run()))
            .collect();
        locks.sort_by(|a, b| b.2.max_wall.cmp(&a.2.max_wall).then(a.0.cmp(&b.0)));

        let mut listed: HashSet<u64> = locks
            .iter()
            .enumerate()
            .filter(|(i, l)| *i < LISTED || self.suspect(ring, l.1))
            .map(|(_, l)| l.0)
            .collect();
        for phase in Phase::ALL {
            let mut held: Vec<(u64, u64)> = locks
                .iter()
                .filter_map(|(address, l, _)| Some((l.phases.get(&phase)?.max_wall, *address)))
                .collect();
            held.sort_unstable_by(|a, b| b.cmp(a));
            listed.extend(held.iter().take(LISTED_PER_PHASE).map(|h| h.1));
        }

        let mut libs: BTreeMap<&'static str, (usize, Lock)> = BTreeMap::new();
        for (_, l, _) in &locks {
            let (n, all) = libs.entry(library(l.lib)).or_default();
            *n += 1;
            for (phase, t) in &l.phases {
                all.phases.entry(*phase).or_default().add(t);
            }
        }
        let phases = |l: &Lock| {
            l.phases
                .iter()
                .map(|(p, t)| (*p, self.longest(ring, t, cpu_time)))
                .collect()
        };
        let mut by_library: Vec<LibraryRow> = libs
            .into_iter()
            .map(|(library, (locks, l))| LibraryRow {
                library,
                locks,
                run: self.longest(ring, &l.whole_run(), cpu_time),
                phases: phases(&l),
            })
            .collect();
        by_library.sort_by(|a, b| b.run.largest_hold_us.total_cmp(&a.run.largest_hold_us));
        ProcessRow {
            member,
            by_library,
            locks_not_listed: locks.len() - listed.len(),
            locks: locks
                .iter()
                .filter(|l| listed.contains(&l.0))
                .map(|(address, l, run)| LockRow {
                    library: library(l.lib),
                    kind: if l.kind == 2 { "rwlock" } else { "mutex" },
                    lock: format!("{address:#x}"),
                    run: self.longest(ring, run, cpu_time),
                    suspect: self.suspect(ring, l),
                    phases: phases(l),
                })
                .collect(),
            holds_not_counted: self.lost.get(&ring).copied(),
        }
    }

    /// The longest hold for the shutdown log, (us, library): in steady state,
    /// where the run had any, and in all.
    pub(super) fn largest(&self) -> Option<(Option<f64>, f64, &'static str)> {
        let steady = self
            .by_lock
            .values()
            .filter_map(|l| Some(l.phases.get(&Phase::Steady)?.max_wall))
            .max();
        self.by_lock
            .values()
            .map(|l| (l.whole_run().max_wall, l.lib))
            .max()
            .map(|(wall, lib)| (steady.map(us), us(wall), library(lib)))
    }

    pub(super) fn write(&self, dir: &Path, member: &dyn Fn(usize) -> String) -> eyre::Result<()> {
        if self.by_lock.is_empty() {
            return Ok(());
        }
        std::fs::create_dir_all(dir)?;
        std::fs::write(
            dir.join(FILE_NAME),
            serde_json::to_vec_pretty(&self.file(member))?,
        )?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn holds(lock: u64, lib: u8, n: i32, wall: u64, cpu: u64) -> InterceptionEvent {
        InterceptionEvent {
            kind: EventKind::LockHolds,
            _pad: [lib, 1, 0],
            topic_hash: wall,
            stamp_sec: n,
            stamp_nanosec: 0,
            handle: lock,
            monotonic_ns: 0,
            cpu_ns: cpu,
            tid: 0,
            payload_bytes: 0,
        }
    }

    /// Holds add up per lock, the longest is kept, and each process lists
    /// its locks longest first with a total per library.
    #[test]
    fn holds_are_totalled_per_process_and_library() {
        let mut b = LockBook::default();
        b.observe(0, &holds(0x10, 1, 5, 3_000, 2_000));
        b.observe(0, &holds(0x10, 1, 2, 1_000, 900));
        b.observe(0, &holds(0x20, 1, 1, 9_000, 8_000));
        b.observe(0, &holds(0x30, 3, 4, 500, 400));
        b.observe(1, &holds(0x10, 2, 1, 700, 0));
        b.settle_all();
        let f = b.file(&|r| format!("m{r}"));
        let p = &f.processes[0];
        assert_eq!(p.member, "m0");
        assert_eq!(p.locks[0].lock, "0x20");
        let l10 = p.locks.iter().find(|l| l.lock == "0x10").unwrap();
        assert_eq!((l10.run.holds, l10.run.largest_hold_us), (7, 3.0));
        assert_eq!(p.by_library[0].library, "Fast DDS");
        assert_eq!(p.by_library[0].run.holds, 8);
        assert_eq!(p.by_library[0].run.largest_hold_us, 9.0);
        assert_eq!(f.processes[1].by_library[0].library, "Cyclone DDS");
        assert!(f.cpu_time);
        assert_eq!(b.largest(), Some((None, 9.0, "Fast DDS")));
    }

    const S: u64 = 1_000_000_000;

    /// A one-second reading that ended at `at_ns`, its longest hold from `site`.
    fn second(lock: u64, wall: u64, site: u32, at_ns: u64) -> InterceptionEvent {
        InterceptionEvent {
            monotonic_ns: at_ns,
            tid: site,
            payload_bytes: 1000,
            ..holds(lock, 1, 1, wall, 0)
        }
    }

    fn named(site: u32, name: &str) -> InterceptionEvent {
        assert!(name.len() <= 24, "one chunk");
        let mut b = [0u8; 24];
        b[..name.len()].copy_from_slice(name.as_bytes());
        InterceptionEvent {
            kind: EventKind::LockSite,
            _pad: [0, 1, name.len() as u8],
            topic_hash: site.into(),
            stamp_sec: i32::from_ne_bytes(b[0..4].try_into().unwrap()),
            stamp_nanosec: u32::from_ne_bytes(b[4..8].try_into().unwrap()),
            handle: u64::from_ne_bytes(b[8..16].try_into().unwrap()),
            monotonic_ns: u64::from_ne_bytes(b[16..24].try_into().unwrap()),
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }

    /// #174: each phase keeps its own longest hold and that hold's site. The
    /// reading across the end of startup is startup's, and so is a hold that
    /// began in startup and ended two seconds after it.
    #[test]
    fn each_phase_keeps_its_own_longest_hold_and_site() {
        let phases = Phases::new();
        let mut b = LockBook::default();
        b.watch(Some(phases.clone()));
        b.observe(0, &named(1, "libdds.so+0x10 matched"));
        b.observe(0, &named(2, "libdds.so+0x20 send"));
        phases.startup_completed(10 * S);
        b.observe(0, &second(0x10, 300_000_000, 1, 10 * S + S / 2));
        b.observe(0, &second(0x10, 200_000, 2, 11 * S + S / 2));
        b.observe(0, &second(0x20, 2 * S, 1, 12 * S));
        b.observe(0, &second(0x10, 9_000_000, 1, 21 * S));
        phases.graph_changed(20 * S);
        b.observe(0, &second(0x10, 100_000, 1, 30 * S));
        b.settle(30 * S);
        assert_eq!(b.pending.len(), 1, "the last reading waits for its phase");
        b.observe(0, &second(0x10, 15_000_000, 1, 31 * S));
        phases.shutdown_began(30 * S + S / 2);
        b.settle_all();

        let f = b.file(&|_| "m".into());
        assert!(f.startup_completed);
        assert_eq!(f.graph_changes, 1);
        let p = &f.processes[0];
        let l = p.locks.iter().find(|l| l.lock == "0x10").unwrap();
        let of = |p: Phase| {
            let t = &l.phases[&p];
            (t.holds, t.largest_hold_us, t.site.as_deref().unwrap())
        };
        assert_eq!(of(Phase::Startup), (1, 300_000.0, "libdds.so+0x10 matched"));
        assert_eq!(of(Phase::Steady), (2, 200.0, "libdds.so+0x20 send"));
        assert_eq!(
            of(Phase::GraphChange),
            (1, 9_000.0, "libdds.so+0x10 matched")
        );
        assert_eq!(of(Phase::Shutdown).1, 15_000.0);
        assert_eq!((l.run.holds, l.run.largest_hold_us), (5, 300_000.0));
        let long = p.locks.iter().find(|l| l.lock == "0x20").unwrap();
        assert_eq!(
            long.phases.keys().collect::<Vec<_>>(),
            [&Phase::Startup],
            "a hold that began in startup is startup's"
        );
        assert_eq!(
            p.by_library[0].phases[&Phase::Steady].largest_hold_us,
            200.0
        );
        assert_eq!(b.largest(), Some((Some(200.0), 2e6, "Fast DDS")));
    }

    /// A graph change a process saw late is flagged where it was counted as
    /// steady, and only there; a node that reads the graph is no change.
    #[test]
    fn a_graph_change_counted_as_steady_is_flagged() {
        let phases = Phases::new();
        phases.startup_completed(10 * S);
        phases.graph_changed(30 * S);
        let mut b = LockBook::default();
        b.watch(Some(phases));
        let mut name = |site: u32, name: &str| {
            let parts: Vec<&[u8]> = name.as_bytes().chunks(24).collect();
            for (i, part) in parts.iter().enumerate() {
                let mut e = named(site, std::str::from_utf8(part).unwrap());
                e._pad[0] = i as u8;
                e._pad[1] = parts.len() as u8;
                b.observe(0, &e);
            }
        };
        name(1, "l.so+0x1 rmw_dds_common::GraphCache::add_writer(int)");
        name(
            2,
            "l.so+0x2 rmw_dds_common::GraphCache::get_writer_count(int)",
        );
        b.observe(0, &second(0x10, 900, 1, 30 * S));
        b.observe(0, &second(0x20, 800, 2, 20 * S));
        b.settle_all();
        assert_eq!(b.steady_suspects(), 0);
        b.observe(0, &second(0x30, 700, 1, 40 * S));
        b.settle_all();
        let f = b.file(&|_| "m".into());
        assert_eq!(f.steady_suspects, 1);
        let flagged: Vec<_> = f.processes[0].locks.iter().filter(|l| l.suspect).collect();
        assert_eq!(flagged.len(), 1);
        assert_eq!(flagged[0].lock, "0x30");
    }

    /// Cyclone's wrapper is named as what hides the site, never as the site.
    #[test]
    fn a_wrapper_is_not_a_call_site() {
        let mut b = LockBook::default();
        b.observe(0, &named(1, "l.so+0x1 ddsrt_mutex_lock"[..24].trim_end()));
        b.observe(0, &second(0x10, 5, 1, S));
        b.settle_all();
        let f = b.file(&|_| "m".into());
        let run = &f.processes[0].locks[0].run;
        assert_eq!(run.site, None);
        assert!(
            run.site_hidden_by
                .as_deref()
                .unwrap()
                .starts_with("ddsrt_mutex_")
        );
        assert!(!f.startup_completed);
    }

    /// The steady state's locks are listed though startup's are all longer.
    #[test]
    fn a_phases_longest_are_listed_beside_longer_startup_holds() {
        let phases = Phases::new();
        phases.startup_completed(10 * S);
        let mut b = LockBook::default();
        b.watch(Some(phases));
        for i in 0..100 {
            b.observe(0, &second(0x1000 + i, 1_000_000 + i, 0, 5 * S));
        }
        b.observe(0, &second(0x10, 200, 0, 20 * S));
        b.settle_all();
        let f = b.file(&|_| "m".into());
        let p = &f.processes[0];
        assert!(p.locks.iter().any(|l| l.lock == "0x10"));
        assert_eq!(p.locks.len() + p.locks_not_listed, 101);
    }
}
