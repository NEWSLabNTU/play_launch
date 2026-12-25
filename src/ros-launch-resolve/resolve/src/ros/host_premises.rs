//! The platform file's `requires.<target>` against the host (#235, rlm host
//! facts section 2): each premise a timing result assumes is met, not met,
//! or not known from what the run's `host_model.json` recorded.
//!
//! A premise is checked and cited, never charged. One the host does not meet
//! makes every bound that rests on it unsound, so it is named
//! (`host-premise-unmet`); one nothing recorded is named too
//! (`host-premise-unchecked`), since unread is not met.

use super::host_terms::Host;
use ros_launch_manifest_check::{Diagnostic, Severity};
use ros_launch_manifest_types::host_facts::{
    Cores, Governor, Memlock, Requires, RtThrottle, Swap, Tick,
};
use std::collections::BTreeSet;

/// What the host says of one premise.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Verdict {
    Met(String),
    Unmet(String),
    Unknown(String),
}

/// One premise, judged.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Judged {
    /// rlm's id (`R.linux.rt_throttle`).
    pub id: &'static str,
    /// Where it is written (`requires.posix.linux.rt_throttle`).
    pub path: String,
    pub verdict: Verdict,
}

/// Judge every premise `requires.<target>` states, the real-time throttle
/// first: it failed on every rt-laptop run.
pub fn judge(target: &str, r: &Requires, host: &Host) -> Vec<Judged> {
    let mut out = Vec::new();
    let mut put = |id: &'static str, key: &str, verdict: Verdict| {
        out.push(Judged {
            id,
            path: format!("requires.{target}.{key}"),
            verdict,
        })
    };
    let no_model = || {
        Verdict::Unknown("no host model: pass the host_model.json of a run there (`--host`)".into())
    };
    let model = host.has_model();
    let linux = r.linux.as_ref();
    let rt_cores: Option<BTreeSet<u32>> = r.rt_cores.as_ref().map(|c| c.iter().copied().collect());

    if let Some(t) = linux.and_then(|l| l.rt_throttle.as_ref()) {
        put(
            "R.linux.rt_throttle",
            "linux.rt_throttle",
            if model { throttle(t, host) } else { no_model() },
        );
    }
    if let Some(want) = linux.and_then(|l| l.preempt_rt) {
        put(
            "R.linux.preempt_rt",
            "linux.preempt_rt",
            if !model {
                no_model()
            } else if !want || host.is_preempt_rt() {
                Verdict::Met(format!("PREEMPT_RT: {}", host.is_preempt_rt()))
            } else {
                Verdict::Unmet(format!(
                    "{} is not PREEMPT_RT (/sys/kernel/realtime)",
                    host.fact("kernel_release").unwrap_or("the kernel")
                ))
            },
        );
    }
    if let Some(range) = linux.and_then(|l| l.kernel.as_ref()) {
        put(
            "R.linux.kernel",
            "linux.kernel",
            match host.fact("kernel_release") {
                None if !model => no_model(),
                None => Verdict::Unknown("the kernel release was not read".into()),
                Some(rel) => match range.admits(rel) {
                    Some(true) => Verdict::Met(format!("kernel {rel}")),
                    Some(false) => Verdict::Unmet(format!("kernel {rel} is outside the range")),
                    None => Verdict::Unknown(format!("kernel release {rel} has no version")),
                },
            },
        );
    }
    if let Some(want) = linux.and_then(|l| l.interrupts_off_rt_cores)
        && want
    {
        put(
            "R.linux.interrupts_off_rt_cores",
            "linux.interrupts_off_rt_cores",
            match &rt_cores {
                _ if !model => no_model(),
                None => Verdict::Unknown(format!("requires.{target}.rt_cores is not stated")),
                Some(rt) => {
                    let on: Vec<String> = host
                        .interrupts()
                        .iter()
                        .filter(|i| i.cpus.iter().any(|c| rt.contains(c)))
                        .map(|i| format!("{} ({})", i.irq, i.name))
                        .collect();
                    if on.is_empty() {
                        Verdict::Met("no interrupt that fired may run on them".into())
                    } else {
                        Verdict::Unmet(format!(
                            "interrupts that fired may run on the real-time cores: {} \
                             (/proc/irq/*/effective_affinity_list)",
                            on.join(", ")
                        ))
                    }
                }
            },
        );
    }
    if let Some(g) = linux.and_then(|l| l.governor.as_ref()) {
        put(
            "R.linux.governor",
            "linux.governor",
            match host.governors() {
                None => no_model(),
                Some(map) if map.is_empty() => {
                    Verdict::Unknown("no cpufreq governor was read".into())
                }
                Some(map) => {
                    let want = governor(g);
                    let cores = rt_cores.clone();
                    let wrong: Vec<String> = map
                        .iter()
                        .filter(|(name, _)| name.as_str() != want)
                        .filter_map(|(name, cpus)| {
                            let cpus: Vec<u32> = cpus
                                .iter()
                                .copied()
                                .filter(|c| cores.as_ref().is_none_or(|rt| rt.contains(c)))
                                .collect();
                            (!cpus.is_empty()).then(|| format!("{name} on CPUs {cpus:?}"))
                        })
                        .collect();
                    if wrong.is_empty() {
                        Verdict::Met(want.to_string())
                    } else {
                        Verdict::Unmet(format!("{} where {want} is required", wrong.join(", ")))
                    }
                }
            },
        );
    }
    if let Some(m) = linux.and_then(|l| l.memlock.as_ref()) {
        put(
            "R.linux.memlock",
            "linux.memlock",
            match host.fact("locked_memory_limit") {
                None if !model => no_model(),
                None => Verdict::Unknown("the locked-memory limit was not read".into()),
                Some(have) => {
                    let have_bytes = have.parse::<u64>().ok();
                    let met = match (m, have) {
                        (_, "unlimited") => true,
                        (Memlock::Unlimited, _) => false,
                        (Memlock::Bytes(n), _) => have_bytes.is_some_and(|h| h >= *n),
                    };
                    if met {
                        Verdict::Met(format!("RLIMIT_MEMLOCK {have}"))
                    } else {
                        Verdict::Unmet(format!(
                            "RLIMIT_MEMLOCK is {have} (getrlimit, in the process that started \
                             the nodes)"
                        ))
                    }
                }
            },
        );
    }
    if let Some(Swap::Off) = linux.and_then(|l| l.swap.as_ref()) {
        put(
            "R.linux.swap",
            "linux.swap",
            match host.fact("swap") {
                None if !model => no_model(),
                None => Verdict::Unknown("/proc/swaps was not read".into()),
                Some(t) => {
                    let areas: Vec<&str> = t
                        .lines()
                        .skip(1)
                        .filter_map(|l| l.split_whitespace().next())
                        .collect();
                    if areas.is_empty() {
                        Verdict::Met("no swap area".into())
                    } else {
                        Verdict::Unmet(format!("swap is on: {} (/proc/swaps)", areas.join(", ")))
                    }
                }
            },
        );
    }
    if let Some(c) = &r.cores {
        put(
            "R.cores",
            "cores",
            match (c, host.cpus()) {
                (Cores::Host, _) => Verdict::Met("every core of the host".into()),
                (_, None) if !model => no_model(),
                (_, None) => Verdict::Unknown("the online CPUs were not read".into()),
                (Cores::Count(n), Some(cpus)) if cpus.len() as u32 >= *n => {
                    Verdict::Met(format!("{} CPUs online", cpus.len()))
                }
                (Cores::Count(n), Some(cpus)) => {
                    Verdict::Unmet(format!("{} CPUs online, {n} required", cpus.len()))
                }
            },
        );
    }
    if let Some(rt) = &rt_cores {
        put(
            "R.rt_cores",
            "rt_cores",
            match host.cpus() {
                None if !model => no_model(),
                None => Verdict::Unknown("the online CPUs were not read".into()),
                Some(cpus) => {
                    let missing: Vec<u32> =
                        rt.iter().copied().filter(|c| !cpus.contains(c)).collect();
                    if missing.is_empty() {
                        Verdict::Met(format!("CPUs {:?} online", rt.iter().collect::<Vec<_>>()))
                    } else {
                        Verdict::Unmet(format!("CPUs {missing:?} are not online"))
                    }
                }
            },
        );
    }
    if let Some(t) = &r.tick_us {
        put(
            "R.tick_us",
            "tick_us",
            match (t, &rt_cores) {
                _ if !model => no_model(),
                (Tick::Period(_), _) => {
                    Verdict::Unknown("the host model does not record the tick (CONFIG_HZ)".into())
                }
                (Tick::None, None) => {
                    Verdict::Unknown(format!("requires.{target}.rt_cores is not stated"))
                }
                (Tick::None, Some(rt)) => {
                    let nohz = host
                        .fact("cpus_nohz_full")
                        .map(cpu_list)
                        .unwrap_or_default();
                    let ticking: Vec<u32> =
                        rt.iter().copied().filter(|c| !nohz.contains(c)).collect();
                    if ticking.is_empty() {
                        Verdict::Met("the real-time cores are nohz_full".into())
                    } else {
                        Verdict::Unmet(format!(
                            "CPUs {ticking:?} keep the tick (not in \
                             /sys/devices/system/cpu/nohz_full)"
                        ))
                    }
                }
            },
        );
    }
    if let Some(true) = r.preemptive {
        put(
            "R.preemptive",
            "preemptive",
            if !model {
                no_model()
            } else if host.is_preempt_rt() {
                Verdict::Met("PREEMPT_RT".into())
            } else {
                Verdict::Unknown(
                    "the kernel is not PREEMPT_RT, and the host model does not record its \
                     preemption mode"
                        .into(),
                )
            },
        );
    }
    if let Some(n) = r.priority_levels {
        put(
            "R.priority_levels",
            "priority_levels",
            if n <= 99 {
                Verdict::Met("SCHED_FIFO has 99".into())
            } else {
                Verdict::Unmet(format!("SCHED_FIFO has 99 priorities, {n} required"))
            },
        );
    }
    if let Some(caps) = &r.capabilities {
        if caps.budgets == Some(true) {
            put(
                "R.cap.budgets",
                "capabilities.budgets",
                Verdict::Met("SCHED_DEADLINE".into()),
            );
        }
        if caps.sporadic_server == Some(true) {
            put(
                "R.cap.sporadic_server",
                "capabilities.sporadic_server",
                Verdict::Unmet(
                    "Linux replenishes a SCHED_DEADLINE budget as a constant bandwidth server, \
                     not a sporadic server"
                        .into(),
                ),
            );
        }
        if caps.arrival_waits_pass.is_some() {
            put(
                "R.cap.arrival_waits_pass",
                "capabilities.arrival_waits_pass",
                Verdict::Unknown("not judged on Linux".into()),
            );
        }
    }
    out
}

fn throttle(t: &RtThrottle, host: &Host) -> Verdict {
    let release = host.fact("kernel_release").unwrap_or("");
    let rt = |name| host.fact(name).and_then(|v| v.parse::<i64>().ok());
    let (runtime, period) = (rt("rt_runtime_us"), rt("rt_period_us"));
    if host.release_at_least(6, 12) {
        return Verdict::Unknown(format!(
            "kernel {release} gives ordinary work a server instead of a throttle; its runtime is \
             readable only as root (/sys/kernel/debug/sched/fair_server)"
        ));
    }
    let (Some(runtime), Some(period)) = (runtime, period) else {
        return Verdict::Unknown("sched_rt_runtime_us and sched_rt_period_us were not read".into());
    };
    let off = runtime < 0 || runtime >= period;
    match t {
        RtThrottle::Off if off => Verdict::Met("sched_rt_runtime_us is -1".into()),
        RtThrottle::Off => Verdict::Unmet(format!(
            "the host throttles real-time work to {runtime} us of each {period} us \
             (/proc/sys/kernel/sched_rt_runtime_us); `sysctl kernel.sched_rt_runtime_us=-1` \
             turns it off"
        )),
        RtThrottle::Limit {
            runtime: want_r,
            period: want_p,
        } => {
            let (want_r, want_p) = (want_r.as_nanos() / 1000, want_p.as_nanos() / 1000);
            // A host that gives real-time work at least the stated share, in
            // the same period, meets it.
            if off || (period as i128 == want_p as i128 && runtime as i128 >= want_r as i128) {
                Verdict::Met(format!("{runtime} us of each {period} us"))
            } else {
                Verdict::Unmet(format!(
                    "the host gives real-time work {runtime} us of each {period} us, \
                     {want_r} us of each {want_p} us is required"
                ))
            }
        }
    }
}

fn governor(g: &Governor) -> &'static str {
    match g {
        Governor::Performance => "performance",
        Governor::Powersave => "powersave",
        Governor::Schedutil => "schedutil",
        Governor::Ondemand => "ondemand",
        Governor::Conservative => "conservative",
        Governor::Userspace => "userspace",
    }
}

fn cpu_list(s: &str) -> BTreeSet<u32> {
    let mut out = BTreeSet::new();
    for part in s.trim().split(',').filter(|p| !p.is_empty()) {
        match part.split_once('-') {
            Some((a, b)) => {
                if let (Ok(a), Ok(b)) = (a.parse::<u32>(), b.parse::<u32>()) {
                    out.extend(a..=b);
                }
            }
            None => {
                if let Ok(c) = part.parse() {
                    out.insert(c);
                }
            }
        }
    }
    out
}

/// One warning per unmet premise, and one note for those not checked.
pub fn diagnostics(judged: &[Judged]) -> Vec<Diagnostic> {
    let mut out: Vec<Diagnostic> = judged
        .iter()
        .filter_map(|j| match &j.verdict {
            Verdict::Unmet(why) => Some(Diagnostic {
                rule_id: "host-premise-unmet".into(),
                severity: Severity::Warning,
                message: format!(
                    "{} ({}): the host does not meet it: {why}. A bound that rests on it does \
                     not hold on this host",
                    j.path, j.id
                ),
                path: j.path.clone(),
                span: None,
            }),
            _ => None,
        })
        .collect();
    let unknown: Vec<String> = judged
        .iter()
        .filter_map(|j| match &j.verdict {
            Verdict::Unknown(why) => Some(format!("{} ({why})", j.path)),
            _ => None,
        })
        .collect();
    if !unknown.is_empty() {
        out.push(Diagnostic {
            rule_id: "host-premise-unchecked".into(),
            severity: Severity::Info,
            message: format!(
                "premises not checked against the host: {}",
                unknown.join("; ")
            ),
            path: String::new(),
            span: None,
        });
    }
    out
}

/// The premises for `check --explain`, one line each.
pub fn render(target: &str, judged: &[Judged]) -> String {
    if judged.is_empty() {
        return String::new();
    }
    let mut out = format!("Host premises (requires.{target}):\n");
    for j in judged {
        let (word, why) = match &j.verdict {
            Verdict::Met(w) => ("met", w),
            Verdict::Unmet(w) => ("NOT MET", w),
            Verdict::Unknown(w) => ("unknown", w),
        };
        out.push_str(&format!("  {word:<8} {:<34} {why}\n", j.id));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ros::host_terms::tests::{host, model};

    fn requires(yaml: &str) -> Requires {
        serde_yaml_ng::from_str(yaml).expect("requires")
    }

    fn verdict(j: &[Judged], id: &str) -> Verdict {
        j.iter().find(|j| j.id == id).unwrap().verdict.clone()
    }

    #[test]
    fn a_throttle_the_host_keeps_is_named_first() {
        let r = requires("linux: { preempt_rt: true, rt_throttle: off }\n");
        // 5.15, PREEMPT_RT, runtime 950000 of 1000000: throttled.
        let h = host(&[&model("5.15.0", true, 950_000)]).unwrap();
        let j = judge("posix", &r, &h);
        assert_eq!(j[0].id, "R.linux.rt_throttle", "the throttle comes first");
        assert!(
            matches!(&j[0].verdict, Verdict::Unmet(w) if w.contains("950000 us of each 1000000 us")),
            "{j:?}"
        );
        assert!(matches!(verdict(&j, "R.linux.preempt_rt"), Verdict::Met(_)));
        let d = diagnostics(&j);
        assert_eq!(d.len(), 1, "{d:?}");
        assert_eq!(d[0].rule_id, "host-premise-unmet");
        assert_eq!(d[0].path, "requires.posix.linux.rt_throttle");
        // Negative control: the throttle off (-1) meets it.
        let h = host(&[&model("5.15.0", true, -1)]).unwrap();
        let j = judge("posix", &r, &h);
        assert!(matches!(j[0].verdict, Verdict::Met(_)), "{j:?}");
        assert!(diagnostics(&j).is_empty());
    }

    #[test]
    fn a_kernel_that_is_not_preempt_rt_or_out_of_range_is_named() {
        let r = requires("linux: { preempt_rt: true, kernel: \">= 6.12\" }\n");
        let h = host(&[&model("6.8.0", false, -1)]).unwrap();
        let j = judge("posix", &r, &h);
        assert!(
            matches!(verdict(&j, "R.linux.preempt_rt"), Verdict::Unmet(_)),
            "{j:?}"
        );
        assert!(
            matches!(verdict(&j, "R.linux.kernel"), Verdict::Unmet(_)),
            "{j:?}"
        );
        let h = host(&[&model("6.12.3", true, -1)]).unwrap();
        let j = judge("posix", &r, &h);
        assert!(diagnostics(&j).is_empty(), "{j:?}");
    }

    #[test]
    fn without_a_host_model_every_premise_is_unchecked_not_met() {
        let r = requires("linux: { rt_throttle: off, swap: off }\ncores: 2\n");
        let j = judge("posix", &r, &Host::default());
        assert!(
            j.iter().all(|j| matches!(j.verdict, Verdict::Unknown(_))),
            "{j:?}"
        );
        let d = diagnostics(&j);
        assert_eq!(d.len(), 1);
        assert_eq!(d[0].rule_id, "host-premise-unchecked");
        assert_eq!(d[0].severity, Severity::Info);
    }

    #[test]
    fn interrupts_governor_swap_memlock_and_cores_are_read_from_the_model() {
        let m = "{\"host\":{\"facts\":{\"kernel_release\":{\"value\":\"6.8.0\"},\
            \"cpus_online\":{\"value\":\"0-3\"},\"cpus_nohz_full\":{\"value\":\"3\"},\
            \"locked_memory_limit\":{\"value\":\"8388608\"},\
            \"swap\":{\"value\":\"Filename Type Size Used Priority\\n/swapfile file 1 0 -2\"}},\
            \"governor\":{\"powersave\":[2],\"performance\":[0,1,3]},\
            \"interrupts\":[{\"irq\":42,\"name\":\"nvme0q1\",\"cpus\":[2]},\
            {\"irq\":7,\"name\":\"eth0\",\"cpus\":[0]}]}}";
        let r = requires(
            "rt_cores: [2, 3]\ncores: 8\ntick_us: none\nlinux: { interrupts_off_rt_cores: true, \
             governor: performance, swap: off, memlock: unlimited }\n",
        );
        let h = host(&[m]).unwrap();
        let j = judge("posix", &r, &h);
        for (id, needle) in [
            ("R.linux.interrupts_off_rt_cores", "42 (nvme0q1)"),
            ("R.linux.governor", "powersave on CPUs [2]"),
            ("R.linux.swap", "/swapfile"),
            ("R.linux.memlock", "8388608"),
            ("R.cores", "4 CPUs online, 8 required"),
            ("R.tick_us", "CPUs [2] keep the tick"),
        ] {
            match verdict(&j, id) {
                Verdict::Unmet(w) => assert!(w.contains(needle), "{id}: {w}"),
                v => panic!("{id}: {v:?}"),
            }
        }
        assert!(matches!(verdict(&j, "R.rt_cores"), Verdict::Met(_)));
    }
}
