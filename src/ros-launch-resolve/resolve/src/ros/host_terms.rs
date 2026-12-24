//! What a Linux host adds to a response time (issue #0130,
//! `docs/design/linux-guarantee-chain.md` section 6).
//!
//! `check --host <file>` reads it, from `host_model.json` as play_launch writes
//! it in a run and from a file of measured terms, or both. What neither states
//! is named as missing; no kernel is assumed.

use ros_launch_manifest_types::duration::Duration;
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

/// At most `cost` of CPU time in any `period`, on each CPU.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Work {
    cost: Duration,
    period: Duration,
    source: String,
}

impl Host {
    /// Read every file; a later one replaces what an earlier one states.
    pub fn read<P: AsRef<Path>>(files: &[P]) -> eyre::Result<Self> {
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
                    if d.as_ref().is_some_and(|w| w.period.as_nanos() <= 0) {
                        eyre::bail!(
                            "--host {}: terms.{key}.period is not positive",
                            path.display()
                        );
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
            }
        }
        Ok(out)
    }

    fn value(&self, name: &str) -> Option<&str> {
        self.model.as_ref()?.facts.get(name)?.value.as_deref()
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
        let (cost, period) = (nanos(&t.cost), nanos(&t.period));
        Some((
            cost,
            Arrival {
                period,
                jitter: period.saturating_sub(cost),
            },
            t.source.clone(),
        ))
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

    /// What delays every thread again and again, except the throttle.
    pub fn loads(&self) -> Vec<Load> {
        let mut out = vec![
            load(
                "interrupts",
                &self.terms.interrupts,
                "interrupt time on the CPU: measure it with `rtla osnoise` and state \
                 `terms.interrupts`",
            ),
            load(
                "the middleware's threads",
                &self.terms.middleware_threads,
                "CPU time of the middleware's own threads, which have their node's priority: \
                 `terms.middleware_threads`",
            ),
        ];
        if self.release().is_some_and(|r| r >= (6, 12)) {
            let (cost, period) = FAIR_SERVER;
            out.push(Load {
                name: FAIR_SERVER_NAME.into(),
                above: None,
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
    Load {
        name: match term {
            Some(t) => format!("{what} ({})", t.source),
            None => what.into(),
        },
        above: None,
        work: match term {
            // The cost can fall at the end of one period and the start of the
            // next.
            Some(t) => Fact::Known((
                nanos(&t.cost),
                Arrival {
                    period: nanos(&t.period),
                    jitter: nanos(&t.period).saturating_sub(nanos(&t.cost)),
                },
            )),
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
}
