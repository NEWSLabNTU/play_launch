//! What a Linux host adds to a response time (issue #0130,
//! `docs/design/linux-guarantee-chain.md` section 6).
//!
//! `check --host <file>` reads it, from `host_model.json` as play_launch writes
//! it in a run and from a file of measured terms, or both. The platform file's
//! `measured.<target>` (rlm host facts) states the same terms for the target
//! the plan is made for (#235); a term `--host` states wins, as `--sched` wins
//! over a discovered platform file, and where the two give different values
//! both are shown. What none states is named as missing; no kernel is
//! assumed.

use ros_launch_manifest_types::{
    duration::Duration,
    host_facts::{self as hf, HostTerms, Role},
};
use ros_launch_rt_engine::{Arrival, Blocking, Fact, Load, Ns};
use serde::Deserialize;
use std::{
    collections::{BTreeMap, BTreeSet},
    path::Path,
};

const MS: Ns = 1_000_000;
/// Linux 6.12 and later: a server above every fixed priority gives ordinary
/// work 50 ms of each second, unless root changed it.
const FAIR_SERVER: (Ns, Ns) = (50 * MS, 1_000 * MS);

/// The name of the fair server's load, which `sched_rta` looks for.
pub const FAIR_SERVER_NAME: &str = "the kernel's server for ordinary work";

#[derive(Debug, Clone, Default)]
pub struct Host {
    model: Option<Model>,
    terms: Terms,
    /// Blocking the platform file states that `--host`'s vocabulary has no
    /// key for: rlm's `kernel_blocking` and `interrupts_off_max`, once per
    /// job each. (`--host`'s `terms.kernel_blocking` is the old name of the
    /// release latency, a different quantity.)
    platform_blocking: Vec<Blocking>,
    /// The platform file's interrupt rows, each its own sporadic load. A
    /// `--host` `terms.interrupts` replaces them all.
    platform_interrupts: Vec<Load>,
    sources: Sources,
    /// The stated release latency holds although no run has shown the kernel
    /// to be PREEMPT_RT. Only for comparing plans ([`Host::for_search`]).
    taken_as_stated: bool,
}

/// Where each stated term was read, and what was not used.
#[derive(Debug, Clone, Default)]
struct Sources {
    /// Term key -> where its value was read.
    from: BTreeMap<&'static str, String>,
    /// Terms `--host` and the platform file both state with different values.
    differs: Vec<String>,
    /// What the platform file states that this analysis does not charge.
    unread: Vec<String>,
}

#[derive(Debug, Clone, Default, Deserialize)]
struct File {
    host: Option<Model>,
    terms: Option<Terms>,
}

/// The part of `host_model.json` the analysis reads.
#[derive(Debug, Clone, Default, Deserialize)]
struct Model {
    #[serde(default)]
    facts: BTreeMap<String, Reading>,
    /// The CPUs of each core type, where there is more than one.
    #[serde(default)]
    core_types: BTreeMap<String, Vec<u32>>,
    /// The online CPUs of each core that has several.
    #[serde(default)]
    core_siblings: Vec<Vec<u32>>,
    /// Each cpufreq governor, to the CPUs it runs.
    #[serde(default)]
    governor: BTreeMap<String, Vec<u32>>,
    /// Interrupts that fired since boot, and the CPUs each runs on.
    #[serde(default)]
    interrupts: Vec<Interrupt>,
}

/// An interrupt line of the host model.
#[derive(Debug, Clone, Default, Deserialize)]
pub struct Interrupt {
    pub irq: u32,
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub cpus: Vec<u32>,
}

#[derive(Debug, Clone, Default, Deserialize)]
struct Reading {
    value: Option<String>,
}

/// Measured on the target, or stated.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct Terms {
    /// How late the kernel can wake a real-time thread (`rtla timerlat`).
    kernel_release_latency: Option<Longest>,
    /// The same, under the name every file used before it was charged as
    /// release jitter: what those files recorded is timerlat's maximum.
    kernel_blocking: Option<Longest>,
    interrupts: Option<Work>,
    middleware_threads: Option<Work>,
    middleware_locks: Option<Lock>,
    /// The CPUs of the partition `SCHED_DEADLINE` threads run in, where the
    /// host model does not say (#0129).
    reservation_partition: Option<Partition>,
    /// What answering its parameter services costs each rclcpp node, on its
    /// own executor (#0130).
    parameter_services: Option<Work>,
    /// ros-contract's `overheads.release`: the CPU time one release takes beside
    /// its callback. Charged for the timers of play_launch's own executor: the
    /// thread that wakes it on time, and the round after it (#344). For every
    /// other callback the stated execution time holds the executor's work.
    release_overhead: Option<Longest>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Partition {
    cpus: u32,
    source: String,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Longest {
    longest: Duration,
    source: String,
}

/// How long a lock a real-time thread needs is held, and the protocol that
/// decides how often a thread can wait for it.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Lock {
    longest: Duration,
    source: String,
    protocol: Option<Protocol>,
}

/// A locking protocol. Only a ceiling or a stack resource policy bounds a
/// thread's blocking to one critical section per job; that is what charging
/// `longest` once means. Under priority inheritance a job can wait once per
/// lock and per lower-priority thread, and with no protocol a thread holding
/// the lock can be preempted by any medium-priority one, so the wait has no
/// bound at all (host-facts fix b).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
enum Protocol {
    Ceiling,
    Stack,
    Inherit,
    None,
}

/// At most `cost` of CPU time in any `period`, on each CPU; or, with
/// `windows:`, several such pairs measured on the same work (#161), each a
/// bound, of which the least is charged in each window.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Work {
    cost: Option<Duration>,
    period: Option<Duration>,
    windows: Option<Vec<Pair>>,
    source: String,
    /// A sporadic term's release jitter (from the platform file). Absent:
    /// the cost can fall at the end of one period and the start of the
    /// next, so the jitter is the period less the cost.
    #[serde(skip)]
    jitter: Option<Duration>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Pair {
    cost: Duration,
    period: Duration,
}

impl Work {
    /// Its pairs, `(cost, period)`, or why it states none it may.
    fn pairs(&self) -> Result<Vec<(Duration, Duration)>, &'static str> {
        match (&self.cost, &self.period, &self.windows) {
            (Some(c), Some(p), None) => Ok(vec![(*c, *p)]),
            (None, None, Some(w)) if !w.is_empty() => {
                Ok(w.iter().map(|p| (p.cost, p.period)).collect())
            }
            (None, None, Some(_)) => Err("`windows:` lists no pair"),
            (_, _, Some(_)) => Err("states both `cost`/`period` and `windows:`"),
            _ => Err("needs `cost` and `period`, or `windows:`"),
        }
    }
}

impl Host {
    /// Read every file; a later one replaces what an earlier one states.
    pub fn read<P: AsRef<Path>>(files: &[P]) -> eyre::Result<Self> {
        Self::read_with(files, None)
    }

    /// Read every `--host` file over the platform file's `measured.<target>`
    /// terms, `(target, terms)`: a term a file states wins, and one both
    /// state with different values is recorded with both.
    pub fn read_with<P: AsRef<Path>>(
        files: &[P],
        platform: Option<(&str, &HostTerms)>,
    ) -> eyre::Result<Self> {
        let mut out = Self::read_files(files)?;
        if let Some((target, terms)) = platform {
            out.fold_platform(target, terms);
        }
        Ok(out)
    }

    fn read_files<P: AsRef<Path>>(files: &[P]) -> eyre::Result<Self> {
        let mut out = Self::default();
        for path in files {
            let path = path.as_ref();
            let text = std::fs::read_to_string(path)
                .map_err(|e| eyre::eyre!("--host {}: {e}", path.display()))?;
            // JSON is YAML.
            let file: File = serde_yaml_ng::from_str(&text)
                .map_err(|e| eyre::eyre!("--host {}: {e}", path.display()))?;
            if file.host.is_none() && file.terms.is_none() {
                eyre::bail!(
                    "--host {}: it has neither `host:` (the host_model.json of a run) nor \
                     `terms:`",
                    path.display()
                );
            }
            if file.host.is_some() {
                out.model = file.host;
            }
            if let Some(t) = file.terms {
                for (key, d) in [
                    ("interrupts", &t.interrupts),
                    ("middleware_threads", &t.middleware_threads),
                    ("parameter_services", &t.parameter_services),
                ] {
                    let Some(w) = d else { continue };
                    let pairs = w.pairs().map_err(|why| {
                        eyre::eyre!("--host {}: terms.{key} {why}", path.display())
                    })?;
                    if pairs.iter().any(|(_, p)| p.as_nanos() <= 0) {
                        eyre::bail!(
                            "--host {}: terms.{key}.period is not positive",
                            path.display()
                        );
                    }
                    // One more callback on the node's own thread: one pair.
                    if key == "parameter_services" && pairs.len() > 1 {
                        eyre::bail!(
                            "--host {}: terms.parameter_services takes one `cost` and `period`, \
                             not `windows:`",
                            path.display()
                        );
                    }
                }
                let from = format!("--host {}", path.display());
                for (key, stated) in [
                    ("kernel_release_latency", t.kernel_release_latency.is_some()),
                    ("kernel_release_latency", t.kernel_blocking.is_some()),
                    ("interrupts", t.interrupts.is_some()),
                    ("middleware_threads", t.middleware_threads.is_some()),
                    ("middleware_locks", t.middleware_locks.is_some()),
                    ("reservation_partition", t.reservation_partition.is_some()),
                    ("parameter_services", t.parameter_services.is_some()),
                    ("release_overhead", t.release_overhead.is_some()),
                ] {
                    if stated {
                        out.sources.from.insert(key, from.clone());
                    }
                }
                let o = &mut out.terms;
                o.kernel_blocking = t.kernel_blocking.or(o.kernel_blocking.take());
                o.kernel_release_latency =
                    t.kernel_release_latency.or(o.kernel_release_latency.take());
                o.interrupts = t.interrupts.or(o.interrupts.take());
                o.middleware_threads = t.middleware_threads.or(o.middleware_threads.take());
                o.middleware_locks = t.middleware_locks.or(o.middleware_locks.take());
                o.reservation_partition =
                    t.reservation_partition.or(o.reservation_partition.take());
                o.parameter_services = t.parameter_services.or(o.parameter_services.take());
                o.release_overhead = t.release_overhead.or(o.release_overhead.take());
            }
        }
        Ok(out)
    }

    /// Take each term the platform file states that no `--host` file does.
    fn fold_platform(&mut self, target: &str, p: &HostTerms) {
        let here = |key: &str| {
            // What `--host` files call by another name.
            let key = match key {
                "release_overhead" => "overheads.release",
                same => same,
            };
            format!("measured.{target}.{key}")
        };
        let src = |key: &str, t: &hf::Term| {
            let how = match t.source {
                hf::Source::Measured => "measured",
                hf::Source::Stated => "stated",
            };
            match &t.run {
                Some(run) => format!("{}, {how}: {run}", here(key)),
                None => format!("{}, {how}", here(key)),
            }
        };
        let mut theirs = Terms::default();
        let mut notes = Vec::new();
        if let Some(t) = &p.kernel_release_latency {
            match t.bound(Role::Cost) {
                Some(longest) => {
                    theirs.kernel_release_latency = Some(Longest {
                        longest,
                        source: src("kernel_release_latency", t),
                    })
                }
                None => notes.push(format!(
                    "{} states no `max`",
                    here("kernel_release_latency")
                )),
            }
        }
        if let Some(t) = &p.middleware_locks {
            match t.bound(Role::Cost) {
                // rlm states no protocol, so the hold time bounds no wait
                // until `--host` names one (`lock_blocking`).
                Some(longest) => {
                    theirs.middleware_locks = Some(Lock {
                        longest,
                        source: src("middleware_locks", t),
                        protocol: None,
                    })
                }
                None => notes.push(format!("{} states no `max`", here("middleware_locks"))),
            }
        }
        for (key, work, slot) in [
            (
                "middleware_threads",
                &p.middleware_threads,
                &mut theirs.middleware_threads,
            ),
            (
                "parameter_services",
                &p.parameter_services,
                &mut theirs.parameter_services,
            ),
        ] {
            let Some(w) = work else { continue };
            match platform_work(w, |t| src(key, t)) {
                Ok(w) => *slot = Some(w),
                Err(why) => notes.push(format!("{} {why}", here(key))),
            }
        }
        if let Some(part) = &p.reservation_partition {
            theirs.reservation_partition = Some(Partition {
                cpus: part.cores,
                source: here("reservation_partition"),
            });
        }
        let mut interrupts = Vec::new();
        for row in &p.interrupts {
            let key = format!("interrupts.{}", row.name);
            let cost = row.handler.bound(Role::Cost);
            let gap = row.min_interarrival.bound(Role::Spacing);
            interrupts.push(Load {
                name: format!("interrupt {} ({})", row.name, src(&key, &row.handler)),
                above: None,
                also: Vec::new(),
                work: match (cost, gap) {
                    (Some(c), Some(g)) if g.as_nanos() > 0 => {
                        let (c, g) = (nanos(&c), nanos(&g));
                        Fact::Known((
                            c,
                            Arrival {
                                period: g,
                                jitter: 0,
                            },
                        ))
                    }
                    _ => Fact::Missing(format!(
                        "{}: a handler `max` and a positive `min_interarrival` `min`",
                        here(&key)
                    )),
                },
            });
        }
        let mut blocking = Vec::new();
        for (key, term, what) in [
            (
                "kernel_blocking",
                &p.kernel_blocking,
                "the kernel blocking a thread once",
            ),
            (
                "interrupts_off_max",
                &p.interrupts_off_max,
                "interrupts kept off",
            ),
        ] {
            let Some(t) = term else { continue };
            blocking.push(Blocking {
                name: format!("{what} ({})", src(key, t)),
                longest: match t.bound(Role::Cost) {
                    Some(d) => Fact::Known(nanos(&d)),
                    None => Fact::Missing(format!("{}: a `max`", here(key))),
                },
            });
            self.sources.from.insert(key_name(key), here(key));
        }
        self.platform_blocking = blocking;
        for (key, stated) in p.overheads.iter().flat_map(|o| o.entries()) {
            let key = format!("overheads.{key}");
            match stated {
                hf::Overhead::Included { included_in, run } if key == "overheads.release" => {
                    // Only where that term is charged as CPU time, above every
                    // thread, with the value it is said to be in.
                    let charged = match included_in.as_str() {
                        "middleware_threads" => {
                            theirs.middleware_threads.is_some()
                                && self.terms.middleware_threads.is_none()
                        }
                        "interrupts" => !interrupts.is_empty() && self.terms.interrupts.is_none(),
                        _ => false,
                    };
                    if charged {
                        theirs.release_overhead = Some(Longest {
                            longest: Duration::from_nanos(0),
                            source: format!("{}, in {included_in}: {run}", here(&key)),
                        })
                    } else {
                        notes.push(format!(
                            "{} is said to be in `{included_in}`, which this analysis does not \
                             charge as CPU time from the platform file (only \
                             `middleware_threads` and `interrupts`)",
                            here(&key)
                        ))
                    }
                }
                hf::Overhead::Term(t) if key == "overheads.release" => match t.bound(Role::Cost) {
                    Some(longest) => {
                        theirs.release_overhead = Some(Longest {
                            longest,
                            source: src(&key, t),
                        })
                    }
                    None => notes.push(format!("{} states no `max`", here(&key))),
                },
                _ => notes.push(format!("{} is not charged by this analysis", here(&key))),
            }
        }
        if !p.supply.is_empty() {
            notes.push(format!(
                "{} is not charged by this analysis",
                here("supply")
            ));
        }
        self.sources.unread = notes;

        // `--host` wins; a term both state with different values shows both.
        let mine = std::mem::take(&mut self.terms);
        let mine_latency = mine
            .kernel_release_latency
            .clone()
            .or(mine.kernel_blocking.clone());
        let mut fold = |key: &'static str, m: Option<String>, t: Option<String>| match (m, t) {
            (Some(m), Some(t)) if m != t => {
                let from = self.sources.from.get(key).cloned().unwrap_or_default();
                self.sources.differs.push(format!(
                    "`{key}`: {from} states {m}; {} states {t}. {from} is charged",
                    here(key)
                ));
            }
            (None, Some(_)) => {
                self.sources.from.insert(key, here(key));
            }
            _ => {}
        };
        fold(
            "kernel_release_latency",
            mine_latency.as_ref().map(show_longest),
            theirs.kernel_release_latency.as_ref().map(show_longest),
        );
        fold(
            "release_overhead",
            mine.release_overhead.as_ref().map(show_longest),
            theirs.release_overhead.as_ref().map(show_longest),
        );
        fold(
            "middleware_locks",
            mine.middleware_locks
                .as_ref()
                .map(|l| show_longest_of(&l.longest)),
            theirs
                .middleware_locks
                .as_ref()
                .map(|l| show_longest_of(&l.longest)),
        );
        fold(
            "middleware_threads",
            mine.middleware_threads.as_ref().map(show_work),
            theirs.middleware_threads.as_ref().map(show_work),
        );
        fold(
            "parameter_services",
            mine.parameter_services.as_ref().map(show_work),
            theirs.parameter_services.as_ref().map(show_work),
        );
        fold(
            "reservation_partition",
            mine.reservation_partition
                .as_ref()
                .map(|p| format!("{} CPUs", p.cpus)),
            theirs
                .reservation_partition
                .as_ref()
                .map(|p| format!("{} CPUs", p.cpus)),
        );
        let platform_interrupts = (!interrupts.is_empty()).then(|| {
            interrupts
                .iter()
                .map(|l| match &l.work {
                    Fact::Known((c, a)) => format!("{} ns every {} ns", c, a.period),
                    Fact::Missing(_) => "a row with a missing bound".into(),
                })
                .collect::<Vec<_>>()
                .join(" + ")
        });
        fold(
            "interrupts",
            mine.interrupts.as_ref().map(show_work),
            platform_interrupts,
        );
        if mine.interrupts.is_none() {
            self.platform_interrupts = interrupts;
        }
        self.terms = Terms {
            kernel_release_latency: mine.kernel_release_latency.or(
                if mine.kernel_blocking.is_some() {
                    None
                } else {
                    theirs.kernel_release_latency
                },
            ),
            kernel_blocking: mine.kernel_blocking,
            interrupts: mine.interrupts,
            middleware_threads: mine.middleware_threads.or(theirs.middleware_threads),
            middleware_locks: mine.middleware_locks.or(theirs.middleware_locks),
            reservation_partition: mine.reservation_partition.or(theirs.reservation_partition),
            parameter_services: mine.parameter_services.or(theirs.parameter_services),
            release_overhead: mine.release_overhead.or(theirs.release_overhead),
        };
    }

    /// Where each host term was read, terms `--host` and the platform file
    /// state differently, and what the platform file states that is not
    /// charged: for `check --explain`. Empty when no term is stated.
    pub fn render_sources(&self) -> String {
        let s = &self.sources;
        if s.from.is_empty() && s.unread.is_empty() {
            return String::new();
        }
        let mut out = String::from("Host terms, where each was read:\n");
        for (key, from) in &s.from {
            out.push_str(&format!("  {key:<24} {from}\n"));
        }
        for d in &s.differs {
            out.push_str(&format!("  differs: {d}\n"));
        }
        for u in &s.unread {
            out.push_str(&format!("  not used: {u}\n"));
        }
        out
    }

    /// Whether any term is stated, by `--host` or by the platform file.
    pub fn states_terms(&self) -> bool {
        !self.sources.from.is_empty()
    }

    /// The terms the platform file states for `target`, without any `--host`,
    /// to compare plans by. Not for a verdict: nothing here shows that the
    /// target's kernel is PREEMPT_RT, and the release latency is taken as
    /// stated all the same, since the plan is made for a target it holds on.
    pub fn for_search(
        target: &str,
        measured: &ros_launch_manifest_types::measured::Measured,
    ) -> Self {
        let mut out = Self {
            taken_as_stated: true,
            ..Self::default()
        };
        if let Some(terms) = measured.targets.get(target) {
            out.fold_platform(target, terms);
        }
        out
    }

    /// Terms `--host` and the platform file state with different values, one
    /// line each. Shown whether or not `--explain` is given, so a stale
    /// platform file is seen.
    pub fn differences(&self) -> &[String] {
        &self.sources.differs
    }

    fn value(&self, name: &str) -> Option<&str> {
        self.model.as_ref()?.facts.get(name)?.value.as_deref()
    }

    /// Whether a run's host model was given (`--host host_model.json`).
    pub fn has_model(&self) -> bool {
        self.model.is_some()
    }

    /// A fact of the host model, as read.
    pub fn fact(&self, name: &str) -> Option<&str> {
        self.value(name)
    }

    /// Each cpufreq governor, to the CPUs it runs.
    pub fn governors(&self) -> Option<&BTreeMap<String, Vec<u32>>> {
        self.model.as_ref().map(|m| &m.governor)
    }

    /// The interrupts the run saw fire, with their CPUs.
    pub fn interrupts(&self) -> &[Interrupt] {
        self.model.as_ref().map_or(&[], |m| &m.interrupts)
    }

    /// Whether the kernel is PREEMPT_RT.
    pub fn is_preempt_rt(&self) -> bool {
        self.preempt_rt()
    }

    /// Whether the kernel release is at least `major.minor`.
    pub fn release_at_least(&self, major: u32, minor: u32) -> bool {
        self.release().is_some_and(|r| r >= (major, minor))
    }

    /// `(major, minor)`.
    fn release(&self) -> Option<(u32, u32)> {
        let mut n = self
            .value("kernel_release")?
            .split(|c: char| !c.is_ascii_digit());
        Some((n.next()?.parse().ok()?, n.next()?.parse().ok()?))
    }

    fn preempt_rt(&self) -> bool {
        self.value("preempt_rt") == Some("1")
            || self
                .value("kernel_version")
                .is_some_and(|v| v.contains("PREEMPT_RT"))
    }

    /// The CPUs the host has online, `None` when nobody read them.
    pub fn cpus(&self) -> Option<Vec<u32>> {
        let mut out = Vec::new();
        for part in self.value("cpus_online")?.split(',') {
            let (a, b) = part.split_once('-').unwrap_or((part, part));
            out.extend(a.trim().parse::<u32>().ok()?..=b.trim().parse().ok()?);
        }
        Some(out)
    }

    /// The CPUs of each core type; empty where they are alike or unread.
    pub fn core_types(&self) -> &BTreeMap<String, Vec<u32>> {
        static NONE: BTreeMap<String, Vec<u32>> = BTreeMap::new();
        self.model.as_ref().map_or(&NONE, |m| &m.core_types)
    }

    /// The online CPUs of each core that has several.
    pub fn core_siblings(&self) -> &[Vec<u32>] {
        self.model.as_ref().map_or(&[], |m| &m.core_siblings)
    }

    /// The CPUs of the partition the run's `SCHED_DEADLINE` threads had.
    pub fn partition_cpus(&self) -> Option<BTreeSet<u32>> {
        self.value("reservation_partition_cpus")?
            .split(',')
            .map(|c| c.trim().parse().ok())
            .collect()
    }

    /// How many CPUs the partition of the `SCHED_DEADLINE` threads has, and
    /// where that was read: a stated term, else the run's probe, else what is
    /// missing.
    pub fn reservation_cpus(&self) -> Fact<(u32, String)> {
        if let Some(p) = &self.terms.reservation_partition {
            return Fact::Known((p.cpus, p.source.clone()));
        }
        match self.value("reservation_partition_cpus").and_then(|v| {
            v.split(',')
                .map(str::parse::<u32>)
                .collect::<Result<Vec<_>, _>>()
                .ok()
        }) {
            Some(cpus) if !cpus.is_empty() => {
                Fact::Known((cpus.len() as u32, "the run's host model".into()))
            }
            _ => Fact::Missing(
                "the CPUs of the partition SCHED_DEADLINE threads run in: the host_model.json \
                 of a run started inside one (`--host`), or `terms.reservation_partition`"
                    .into(),
            ),
        }
    }

    /// The parameter services of one node as one more callback on its
    /// thread, `(cost, arrival, source)`, where a term states them. The cost
    /// can fall at the end of one period and the start of the next.
    pub fn parameter_services(&self) -> Option<(Ns, Arrival, String)> {
        let t = self.terms.parameter_services.as_ref()?;
        let (cost, period) = *t.pairs().ok()?.first()?;
        let (cost, period) = (nanos(&cost), nanos(&period));
        Some((
            cost,
            Arrival {
                period,
                jitter: t.jitter.as_ref().map_or(period.saturating_sub(cost), nanos),
            },
            t.source.clone(),
        ))
    }

    /// What each release of a timer costs an executor that runs by rank, beside
    /// the callback (#344), and where that was stated.
    pub fn release_overhead(&self) -> (Fact<Ns>, String) {
        let t = &self.terms.release_overhead;
        let cost = longest(
            t,
            "what waking play_launch's executor for a timer costs: `overheads.release` under \
             the target's `measured:` in the platform file, or `terms.release_overhead` \
             (`--host`)",
        );
        (cost, name("the timer's alarm", t))
    }

    /// The share of time the kernel allows real-time work, `(runtime, period)`,
    /// where it stops them at that share: before 6.12.
    pub fn throttle(&self) -> Option<(Ns, Ns)> {
        if self.release()? >= (6, 12) {
            return None;
        }
        let us = |name| self.value(name)?.parse::<i64>().ok();
        let runtime = us("rt_runtime_us").filter(|&r| r >= 0)? as Ns;
        let period = us("rt_period_us").filter(|&p| p > 0)? as Ns;
        (runtime < period).then_some((runtime * 1_000, period * 1_000))
    }

    /// The kernel's release latency term: the new name, else the old one.
    fn latency_term(&self) -> &Option<Longest> {
        match &self.terms.kernel_release_latency {
            Some(_) => &self.terms.kernel_release_latency,
            None => &self.terms.kernel_blocking,
        }
    }

    /// How late the kernel can wake a released thread: what `rtla timerlat`
    /// measures. It is release jitter, not blocking (nros 241's review of the
    /// host-facts note): a job's release is late by up to this, which delays
    /// the job itself and lets every thread above it come that much closer
    /// together. Charged once per job as blocking it missed the second part,
    /// so a bound could be too low.
    pub fn release_latency(&self) -> Fact<Ns> {
        match (self.model.is_some(), self.preempt_rt()) {
            (false, _) if self.taken_as_stated && self.latency_term().is_some() => {
                longest(self.latency_term(), "")
            }
            (false, _) => Fact::Missing(
                "the target host: pass the host_model.json of a run there (`--host`)".into(),
            ),
            (true, false) => Fact::Missing(format!(
                "how late the kernel wakes a real-time thread: {} is not PREEMPT_RT, so \
                 nothing bounds it",
                self.value("kernel_release").unwrap_or("this kernel")
            )),
            (true, true) => longest(
                self.latency_term(),
                "how late the kernel wakes a real-time thread: measure it with `rtla timerlat` \
                 and state `terms.kernel_release_latency` (`--host`)",
            ),
        }
    }

    /// Where the release latency was stated, for the reader.
    pub fn release_latency_name(&self) -> String {
        name("waking the thread (the kernel)", self.latency_term())
    }

    /// What delays a thread once, each. A kernel without a known release
    /// latency is listed here, so that what is missing is named.
    pub fn blocking(&self) -> Vec<Blocking> {
        let mut out = Vec::new();
        if let Fact::Missing(m) = self.release_latency() {
            out.push(Blocking {
                name: self.release_latency_name(),
                longest: Fact::Missing(m),
            });
        }
        out.push(self.lock_blocking());
        out.extend(self.platform_blocking.iter().cloned());
        out
    }

    /// A middleware lock is charged once per job only under a protocol that
    /// bounds it so.
    fn lock_blocking(&self) -> Blocking {
        const WHAT: &str = "a lock in the middleware";
        let Some(lock) = &self.terms.middleware_locks else {
            return Blocking {
                name: WHAT.into(),
                longest: Fact::Missing(
                    "how long the middleware holds a lock a real-time thread needs, and under \
                     which protocol: `terms.middleware_locks`"
                        .into(),
                ),
            };
        };
        let name = format!("{WHAT} ({})", lock.source);
        let longest = match lock.protocol {
            Some(Protocol::Ceiling | Protocol::Stack) => Fact::Known(nanos(&lock.longest)),
            Option::None => Fact::Missing(
                "the protocol of the middleware's locks (`terms.middleware_locks.protocol`): \
                 its longest hold bounds a thread's wait only under a ceiling or stack protocol"
                    .into(),
            ),
            Some(Protocol::Inherit) => Fact::Missing(
                "a bound on waiting for the middleware's locks: under priority inheritance a \
                 job can wait once per lock and per lower-priority thread, which the terms do \
                 not count"
                    .into(),
            ),
            Some(Protocol::None) => Fact::Missing(
                "a bound on waiting for the middleware's locks: with no locking protocol a \
                 thread holding one can be preempted by any other, so the wait is unbounded"
                    .into(),
            ),
        };
        Blocking { name, longest }
    }

    /// The interrupts on one real-time CPU, above everything: the platform
    /// file's rows, each a load of its own, else the `--host` term.
    pub fn interrupt_loads(&self) -> Vec<Load> {
        if !self.platform_interrupts.is_empty() {
            return self.platform_interrupts.clone();
        }
        vec![load(
            "interrupts",
            &self.terms.interrupts,
            "interrupt time on the CPU: measure it with `rtla osnoise` and state \
             `terms.interrupts`",
        )]
    }

    /// The CPU time of the middleware's own threads on one real-time CPU.
    pub fn middleware_load(&self) -> Load {
        load(
            "the middleware's threads",
            &self.terms.middleware_threads,
            "CPU time of the middleware's own threads, which have their node's priority: \
             `terms.middleware_threads`",
        )
    }

    /// Whether the kernel has a deadline server for ordinary work on each CPU
    /// (6.12 and later).
    pub fn has_fair_server(&self) -> bool {
        self.release().is_some_and(|r| r >= (6, 12))
    }

    /// What delays every thread again and again, except the throttle.
    pub fn loads(&self) -> Vec<Load> {
        let mut out = self.interrupt_loads();
        out.push(self.middleware_load());
        if self.has_fair_server() {
            let (cost, period) = FAIR_SERVER;
            out.push(Load {
                name: FAIR_SERVER_NAME.into(),
                above: None,
                also: Vec::new(),
                // It can run at the end of one period and the start of the next.
                work: Fact::Known((
                    cost,
                    Arrival {
                        period,
                        jitter: period - cost,
                    },
                )),
            });
        }
        out
    }
}

fn nanos(d: &Duration) -> Ns {
    d.as_nanos().max(0) as Ns
}

/// The key a blocking term is listed under in [`Host::render_sources`].
fn key_name(key: &str) -> &'static str {
    match key {
        "kernel_blocking" => "kernel_blocking",
        _ => "interrupts_off_max",
    }
}

fn show_longest(l: &Longest) -> String {
    show_longest_of(&l.longest)
}

fn show_longest_of(d: &Duration) -> String {
    d.to_string()
}

fn show_work(w: &Work) -> String {
    match w.pairs() {
        Ok(p) => p
            .iter()
            .map(|(c, per)| format!("{c} in {per}"))
            .collect::<Vec<_>>()
            .join(", "),
        Err(why) => why.into(),
    }
}

/// rlm's interfering work as a `--host` term: a rate-limited term is a
/// `cost` in any `window`; a sporadic one a `cost` every
/// `min_interarrival` with its stated `jitter`, absent meaning missing.
fn platform_work(w: &hf::Work, src: impl Fn(&hf::Term) -> String) -> Result<Work, String> {
    match w {
        hf::Work::RateLimited { cost, window, .. } => Ok(Work {
            cost: Some(cost.bound(Role::Cost).ok_or("states no `cost.max`")?),
            period: Some(
                window
                    .bound(Role::Spacing)
                    .ok_or("states no `window.min`")?,
            ),
            windows: None,
            source: src(cost),
            jitter: None,
        }),
        hf::Work::Sporadic {
            cost,
            min_interarrival,
            jitter,
            ..
        } => Ok(Work {
            cost: Some(cost.bound(Role::Cost).ok_or("states no `cost.max`")?),
            period: Some(
                min_interarrival
                    .bound(Role::Spacing)
                    .ok_or("states no `min_interarrival.min`")?,
            ),
            windows: None,
            source: src(cost),
            jitter: Some(
                jitter
                    .as_ref()
                    .and_then(|j| j.bound(Role::Cost))
                    .ok_or("states no `jitter`, which is missing, not 0")?,
            ),
        }),
    }
}

fn name(what: &str, term: &Option<Longest>) -> String {
    match term {
        Some(t) => format!("{what} ({})", t.source),
        None => what.into(),
    }
}

fn longest(term: &Option<Longest>, missing: &str) -> Fact<Ns> {
    match term {
        Some(t) => Fact::Known(nanos(&t.longest)),
        None => Fact::Missing(missing.into()),
    }
}

fn load(what: &str, term: &Option<Work>, missing: &str) -> Load {
    // Each pair's cost can fall at the end of one period and the start of the
    // next. `read` refused a term with no pair.
    let pairs: Vec<(Ns, Arrival)> = term
        .iter()
        .flat_map(|t| {
            let jitter = t.jitter.as_ref().map(nanos);
            t.pairs()
                .unwrap_or_default()
                .into_iter()
                .map(move |p| (p, jitter))
        })
        .map(|((c, p), jitter)| {
            let (cost, period) = (nanos(&c), nanos(&p));
            (
                cost,
                Arrival {
                    period,
                    jitter: jitter.unwrap_or(period.saturating_sub(cost)),
                },
            )
        })
        .collect();
    Load {
        name: match term {
            Some(t) => format!("{what} ({})", t.source),
            None => what.into(),
        },
        above: None,
        also: pairs.iter().skip(1).copied().collect(),
        work: match pairs.first() {
            Some(w) => Fact::Known(*w),
            None => Fact::Missing(missing.into()),
        },
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub(crate) fn host(text: &[&str]) -> eyre::Result<Host> {
        let dir = tempfile::tempdir().unwrap();
        let files: Vec<_> = text
            .iter()
            .enumerate()
            .map(|(i, t)| {
                let p = dir.path().join(format!("{i}.yaml"));
                std::fs::write(&p, t).unwrap();
                p
            })
            .collect();
        Host::read(&files)
    }

    pub(crate) fn model(release: &str, rt: bool, runtime: i64) -> String {
        format!(
            "{{\"host\":{{\"facts\":{{\"kernel_release\":{{\"value\":\"{release}\",\"from\":\"x\"}},\
             \"kernel_version\":{{\"value\":\"#1 SMP {}\"}},\"rt_runtime_us\":{{\"value\":\"{runtime}\"}},\
             \"rt_period_us\":{{\"value\":\"1000000\"}},\"cpus_online\":{{\"value\":\"0-2,5\"}}}}}},\
             \"weaknesses\":[]}}",
            if rt { "PREEMPT_RT" } else { "PREEMPT_DYNAMIC" }
        )
    }

    pub(crate) const TERMS: &str = "terms:\n  \
         kernel_blocking: { longest: 100us, source: rtla timerlat }\n  \
         interrupts: { cost: 50us, period: 10ms, source: rtla osnoise }\n  \
         middleware_threads: { cost: 100us, period: 10ms, source: measured }\n  \
         middleware_locks: { longest: 20us, source: measured, protocol: ceiling }\n";

    fn missing(h: &Host) -> usize {
        let b = h.blocking();
        let l = h.loads();
        b.iter()
            .filter(|b| matches!(b.longest, Fact::Missing(_)))
            .count()
            + l.iter()
                .filter(|l| matches!(l.work, Fact::Missing(_)))
                .count()
    }

    #[test]
    fn a_kernel_without_preempt_rt_has_no_bound_whatever_was_measured() {
        let old = host(&[&model("5.15.0-176", false, 950_000), TERMS]).unwrap();
        assert_eq!(missing(&old), 1);
        let rt = host(&[&model("6.12.3-rt", true, 950_000), TERMS]).unwrap();
        assert_eq!(missing(&rt), 0);
        assert_eq!(missing(&Host::default()), 4);
    }

    #[test]
    fn the_kernel_release_decides_between_throttle_and_server() {
        let of = |r, runtime| host(&[&model(r, true, runtime)]).unwrap();
        let old = of("6.8.0-138-generic", 950_000);
        assert_eq!(old.throttle(), Some((950 * MS, 1_000 * MS)));
        assert_eq!(old.loads().len(), 2);
        let new = of("6.12.0", 950_000);
        assert_eq!((new.throttle(), new.loads().len()), (None, 3));
        assert_eq!(of("6.8.0", -1).throttle(), None, "switched off");
        assert_eq!(old.cpus(), Some(vec![0, 1, 2, 5]));
    }

    /// A lock's longest hold bounds the wait only under a ceiling or stack
    /// protocol; otherwise the wait is named as missing, never charged once.
    #[test]
    fn a_middleware_lock_is_charged_once_only_under_a_bounding_protocol() {
        let rt = model("6.12.3-rt", true, 950_000);
        let lock = |p: &str| {
            let terms = TERMS.replace(", protocol: ceiling", p);
            let h = host(&[&rt, &terms]).unwrap();
            h.lock_blocking().longest
        };
        assert!(matches!(lock(", protocol: ceiling"), Fact::Known(20_000)));
        assert!(matches!(lock(", protocol: stack"), Fact::Known(20_000)));
        for (p, why) in [
            ("", "the protocol of the middleware's locks"),
            (", protocol: inherit", "priority inheritance"),
            (", protocol: none", "unbounded"),
        ] {
            match lock(p) {
                Fact::Missing(m) => assert!(m.contains(why), "{p}: {m}"),
                Fact::Known(n) => panic!("{p}: charged {n} ns"),
            }
        }
        let bad = TERMS.replace("protocol: ceiling", "protocol: mutex");
        assert!(host(&[&rt, &bad]).is_err());
    }

    #[test]
    fn a_file_that_says_nothing_or_misspells_a_term_is_refused() {
        assert!(host(&["{}"]).unwrap_err().to_string().contains("neither"));
        assert!(host(&["terms: { kernel_blocking_us: 3 }"]).is_err());
        let zero = "terms: { interrupts: { cost: 1us, period: 0us, source: x } }";
        assert!(host(&[zero]).is_err());
    }

    /// #161: a term may list several windows; the first is the load's pair,
    /// the rest are charged beside it. A term stating both forms, or none,
    /// is refused, and so is a list for the parameter services, which are
    /// one more callback.
    #[test]
    fn a_host_term_may_state_several_windows() {
        let terms = "terms: { middleware_threads: { windows: [{ cost: 1666us, period: 10ms }, \
                     { cost: 3882us, period: 100ms }], source: trace } }";
        let h = host(&[terms]).unwrap();
        let mw = h
            .loads()
            .into_iter()
            .find(|l| l.name.starts_with("the middleware"))
            .unwrap();
        let pair = |cost: Ns, period: Ns| {
            (
                cost,
                Arrival {
                    period,
                    jitter: period - cost,
                },
            )
        };
        assert_eq!(mw.work, Fact::Known(pair(1_666_000, 10 * MS)));
        assert_eq!(mw.also, vec![pair(3_882_000, 100 * MS)]);
        for bad in [
            "terms: { interrupts: { cost: 1us, period: 1ms, windows: [], source: x } }",
            "terms: { interrupts: { windows: [], source: x } }",
            "terms: { interrupts: { source: x } }",
            "terms: { interrupts: { windows: [{ cost: 1us, period: 0us }], source: x } }",
            "terms: { parameter_services: { windows: [{ cost: 1us, period: 1ms }, \
             { cost: 2us, period: 3ms }], source: x } }",
        ] {
            assert!(host(&[bad]).is_err(), "{bad}");
        }
    }

    /// The platform file's `measured.posix` (#235), parsed as rlm parses it.
    fn platform(yaml: &str) -> HostTerms {
        serde_yaml_ng::from_str(yaml).expect("host terms")
    }

    fn with_platform(files: &[&str], yaml: &str) -> Host {
        let dir = tempfile::tempdir().unwrap();
        let paths: Vec<_> = files
            .iter()
            .enumerate()
            .map(|(i, t)| {
                let p = dir.path().join(format!("{i}.yaml"));
                std::fs::write(&p, t).unwrap();
                p
            })
            .collect();
        let terms = platform(yaml);
        Host::read_with(&paths, Some(("posix", &terms))).unwrap()
    }

    const PLATFORM: &str = "\
kernel_release_latency: { max: 80us, source: measured, n: 1000, run: timerlat 24h }
kernel_blocking: { max: 30us, source: stated, run: vendor }
interrupts:
  - name: nic
    handler: { max: 12us, source: measured, n: 100 }
    min_interarrival: { min: 1ms, source: measured, n: 100 }
middleware_threads:
  cost: { max: 2ms, source: measured, n: 10 }
  window: { min: 100ms, source: measured, n: 10 }
  above: all
overheads:
  release: { max: 46us, source: measured, run: play_launch measure }
  context_switch: { included_in: kernel_release_latency, run: in each sample }
";

    #[test]
    fn the_platform_files_terms_are_charged_when_no_host_file_states_them() {
        let h = with_platform(&[&model("6.12.1", true, -1)], PLATFORM);
        assert_eq!(h.release_latency(), Fact::Known(80_000));
        let loads = h.loads();
        let nic = loads
            .iter()
            .find(|l| l.name.starts_with("interrupt nic"))
            .unwrap();
        assert_eq!(
            nic.work,
            Fact::Known((
                12_000,
                Arrival {
                    period: 1_000_000,
                    jitter: 0
                }
            ))
        );
        assert!(
            !loads.iter().any(|l| l.name == "interrupts"),
            "the rows replace the missing interrupts term"
        );
        let threads = loads
            .iter()
            .find(|l| l.name.starts_with("the middleware's threads"))
            .unwrap();
        assert_eq!(
            threads.work,
            Fact::Known((
                2_000_000,
                Arrival {
                    period: 100_000_000,
                    jitter: 98_000_000
                }
            ))
        );
        let blocking = h.blocking();
        assert!(
            blocking
                .iter()
                .any(|b| b.name.contains("measured.posix.kernel_blocking")
                    && b.longest == Fact::Known(30_000))
        );
        let sources = h.render_sources();
        assert!(
            sources.contains("measured.posix.kernel_release_latency"),
            "{sources}"
        );
        let (cost, name) = h.release_overhead();
        assert_eq!(cost, Fact::Known(46_000));
        assert!(name.contains("measured.posix.overheads.release"), "{name}");
        assert!(!sources.contains("not used: measured.posix.overheads.release"));
        assert!(
            sources.contains("not used: measured.posix.overheads.context_switch"),
            "{sources}"
        );
        assert!(h.differences().is_empty());
    }

    /// #344: plans are compared with what the check will charge, and a missing
    /// fact is missing in both.
    #[test]
    fn plans_are_compared_with_the_release_overhead_the_platform_file_states() {
        let measured = |yaml: &str| {
            let mut m = ros_launch_manifest_types::measured::Measured::default();
            m.targets.insert("posix".into(), platform(yaml));
            Host::for_search("posix", &m).release_overhead().0
        };
        let stated = "overheads:\n  release: { max: 46us, source: stated, run: r }\n";
        assert_eq!(measured(stated), Fact::Known(46_000));
        assert!(matches!(measured("overheads: {}\n"), Fact::Missing(_)));
        // In another term only where that one is charged as CPU time.
        let inside =
            |term: &str| format!("overheads:\n  release: {{ included_in: {term}, run: r }}\n");
        let threads = "middleware_threads:\n  cost: { max: 2ms, source: stated }\n  \
                       window: { min: 100ms, source: stated }\n  above: all\n";
        let with = |term| measured(&format!("{threads}{}", inside(term)));
        assert_eq!(with("middleware_threads"), Fact::Known(0));
        assert!(matches!(
            measured(&inside("middleware_threads")),
            Fact::Missing(_)
        ));
        for term in ["interrupts", "kernel_release_latency", "parameter_services"] {
            assert!(matches!(with(term), Fact::Missing(_)), "{term}");
        }
        // `--host` replaces the term it was said to be in.
        let host = "terms:\n  middleware_threads: { cost: 1ms, period: 100ms, source: t }\n";
        let text = format!("{threads}{}", inside("middleware_threads"));
        let h = with_platform(&[&model("6.8.0-rt", true, -1), host], &text);
        assert!(matches!(h.release_overhead().0, Fact::Missing(_)));
        assert!(
            h.render_sources()
                .contains("said to be in `middleware_threads`")
        );
    }

    #[test]
    fn a_host_file_wins_and_a_different_value_is_shown_with_both() {
        let terms = "terms:\n  kernel_release_latency: { longest: 120us, source: timerlat }\n";
        let h = with_platform(&[&model("6.12.1", true, -1), terms], PLATFORM);
        assert_eq!(
            h.release_latency(),
            Fact::Known(120_000),
            "--host is charged"
        );
        let d = h.differences();
        assert_eq!(d.len(), 1, "{d:?}");
        assert!(d[0].contains("120us") && d[0].contains("80us"), "{d:?}");
        assert!(
            h.render_sources()
                .contains("kernel_release_latency   --host")
        );
        // Negative control: the same value is no difference.
        let same = "terms:\n  kernel_release_latency: { longest: 80us, source: timerlat }\n";
        let h = with_platform(&[&model("6.12.1", true, -1), same], PLATFORM);
        assert!(h.differences().is_empty(), "{:?}", h.differences());
    }

    #[test]
    fn a_sporadic_term_without_jitter_is_missing_not_zero() {
        let h = with_platform(
            &[&model("6.12.1", true, -1)],
            "middleware_threads:\n  cost: { max: 2ms, source: measured, n: 1 }\n  \
             min_interarrival: { min: 10ms, source: measured, n: 1 }\n  above: all\n",
        );
        let threads = h
            .loads()
            .into_iter()
            .find(|l| l.name.starts_with("the middleware's threads"))
            .unwrap();
        assert!(matches!(threads.work, Fact::Missing(_)));
        assert!(h.render_sources().contains("missing, not 0"));
        // With a jitter it is charged as stated.
        let h = with_platform(
            &[&model("6.12.1", true, -1)],
            "middleware_threads:\n  cost: { max: 2ms, source: measured, n: 1 }\n  \
             min_interarrival: { min: 10ms, source: measured, n: 1 }\n  \
             jitter: { max: 1ms, source: measured, n: 1 }\n  above: all\n",
        );
        let threads = h
            .loads()
            .into_iter()
            .find(|l| l.name.starts_with("the middleware's threads"))
            .unwrap();
        assert_eq!(
            threads.work,
            Fact::Known((
                2_000_000,
                Arrival {
                    period: 10_000_000,
                    jitter: 1_000_000
                }
            ))
        );
    }
}
