//! Real-time nodes that Fast DDS's shared memory lets a less urgent process
//! delay (play_launch #124, #245).
//!
//! Every process has a port in that transport: a queue with mutexes that are
//! shared between processes and have no priority inheritance. The process
//! takes them to read, and every process that sends to it takes them to
//! write. A process preempted while it holds one stops all the others, on
//! whatever CPU they run. Measured (`docs/research/linux-rt-study.md`,
//! section 6):
//!
//! - fixed-priority nodes of different priorities on one CPU: a more urgent
//!   receiver waits for a less urgent sender once per message;
//! - a best-effort node on a busy CPU: a real-time node that sends to the
//!   same receiver, alone on its own CPU, waited up to 27 ms.
//!
//! It reports; it never changes a transport.

use super::{dds_env, middleware_env::declared};
use ros_launch_manifest_check::{Diagnostic, Severity};
use ros_launch_manifest_model::SystemModel;
use ros_launch_manifest_sched::ResolvedTaskTable;
use std::collections::{BTreeMap, BTreeSet};

pub const RULE: &str = "shm-priority-inversion";

/// A real-time node.
pub struct Placed<'a> {
    pub node: &'a str,
    /// The one CPU a fixed-priority node is confined to, if it is.
    pub cpu: Option<u32>,
    /// `None` for a reservation.
    pub priority: Option<i64>,
}

fn placed(plan: &ResolvedTaskTable) -> impl Iterator<Item = Placed<'_>> {
    plan.tasks
        .iter()
        .filter_map(|t| match t.sched_class.as_deref()? {
            "SCHED_FIFO" | "SCHED_RR" => Some((t, t.priority.level())),
            "SCHED_DEADLINE" => Some((t, None)),
            _ => None,
        })
        .flat_map(|(t, priority)| {
            t.members.iter().map(move |node| Placed {
                node,
                cpu: super::sched_rta::cpu_of(t),
                priority,
            })
        })
}

/// `check`'s findings, against the environment `check` runs in.
pub fn check(
    model: &SystemModel,
    plan: &ResolvedTaskTable,
    processes: &crate::ros::composable_processes::ComposableProcesses,
) -> Vec<Diagnostic> {
    let found = find(model, placed(plan), processes, |k| std::env::var(k).ok());
    found
        .iter()
        .map(|i| Diagnostic {
            rule_id: RULE.into(),
            severity: Severity::Warning,
            message: i.message(),
            path: format!("nodes.{}", i.first()),
            span: None,
        })
        .collect()
}

/// What the rule finds.
#[derive(Debug, PartialEq, Eq)]
pub enum Inversion {
    /// Processes of different fixed priorities on one CPU, the most urgent
    /// first.
    SameCpu {
        cpu: u32,
        nodes: Vec<(String, i64)>,
        profile_file: bool,
    },
    /// Real-time processes and the best-effort ones that take the same locks.
    BestEffort {
        delayed: BTreeMap<String, BTreeSet<String>>,
        /// Processes for which the model has no topic, so that who they
        /// exchange messages with is not known. Named only where a real-time
        /// and a best-effort process are on one domain.
        unknown: BTreeSet<String>,
        profile_file: bool,
    },
}

/// A process that may use shared memory.
struct Process {
    domain: String,
    /// It names a Fast DDS profile file, which was not read.
    profile_file: bool,
}

/// Whether a process with this environment may use Fast DDS's shared memory.
/// An RMW that is not Fast DDS does not; nor does Fast DDS told to use only
/// network transports. A profile file can do that too, and is not read.
fn may_share_memory(env: &impl Fn(&str) -> Option<String>) -> bool {
    let set = |var| env(var).filter(|v| !v.is_empty());
    let rmw = set("RMW_IMPLEMENTATION");
    let rmw = rmw.as_deref().or(dds_env::default_of("RMW_IMPLEMENTATION"));
    if !rmw.is_some_and(|r| r.contains("fastrtps") || r.contains("fastdds")) {
        return false;
    }
    let transports = set("FASTDDS_BUILTIN_TRANSPORTS").unwrap_or_default();
    // `LARGE_DATA?max_msg_size=...` carries options.
    let transports = transports.split('?').next().unwrap_or_default();
    !matches!(transports, "UDPv4" | "UDPv6" | "NONE")
}

/// The process a node runs in, by the name of its container or its own.
pub(super) fn process_of<'m>(
    model: &'m SystemModel,
    node: &'m str,
    processes: &crate::ros::composable_processes::ComposableProcesses,
) -> &'m str {
    match model
        .structure
        .nodes
        .get(node)
        .and_then(|n| n.container.as_deref())
    {
        Some(c) if !processes.own_process(node) && model.structure.nodes.contains_key(c) => c,
        _ => node,
    }
}

/// The processes that may use shared memory.
fn sharing<'m>(
    model: &'m SystemModel,
    processes: &crate::ros::composable_processes::ComposableProcesses,
    inherited: impl Fn(&str) -> Option<String>,
) -> BTreeMap<&'m str, Process> {
    let nodes = &model.structure.nodes;
    let mut sharing: BTreeMap<&str, Process> = BTreeMap::new();
    for (name, node) in nodes {
        // A composable has its container's environment.
        let owner = node.container.as_deref().and_then(|c| nodes.get(c));
        let env = |var: &str| match declared(owner.unwrap_or(node), var) {
            Some(own) => own,
            None => inherited(var),
        };
        let set = |var: &str| env(var).filter(|v| !v.is_empty());
        if may_share_memory(&env) {
            sharing
                .entry(process_of(model, name, processes))
                .or_insert_with(|| Process {
                    domain: set("ROS_DOMAIN_ID").unwrap_or_else(|| "0".into()),
                    profile_file: PROFILE_FILES.iter().any(|v| set(v).is_some()),
                });
        }
    }
    sharing
}

/// Each process that may use shared memory and its ROS domain, for a
/// placement that keeps them apart.
pub fn domains(
    model: &SystemModel,
    processes: &crate::ros::composable_processes::ComposableProcesses,
    inherited: impl Fn(&str) -> Option<String>,
) -> BTreeMap<String, String> {
    sharing(model, processes, inherited)
        .into_iter()
        .map(|(name, p)| (name.to_string(), p.domain))
        .collect()
}

/// `inherited` reads the environment the launch starts from.
/// `processes`: each composable is a process of its own
/// (`--container-mode isolated`).
pub fn find<'a>(
    model: &'a SystemModel,
    placed: impl IntoIterator<Item = Placed<'a>>,
    processes: &crate::ros::composable_processes::ComposableProcesses,
    inherited: impl Fn(&str) -> Option<String>,
) -> Vec<Inversion> {
    let process = |node: &'a str| process_of(model, node, processes);
    let sharing = sharing(model, processes, inherited);
    let mut real_time: BTreeSet<&str> = BTreeSet::new();
    // Per CPU and domain, each process with its most urgent priority.
    let mut on_cpu: BTreeMap<(u32, &str), BTreeMap<&str, i64>> = BTreeMap::new();
    for p in placed {
        let name = process(p.node);
        let Some(of) = sharing.get(name) else {
            continue;
        };
        real_time.insert(name);
        if let (Some(cpu), Some(priority)) = (p.cpu, p.priority) {
            let most = on_cpu
                .entry((cpu, &of.domain))
                .or_default()
                .entry(name)
                .or_insert(priority);
            *most = priority.max(*most);
        }
    }
    let mut out: Vec<Inversion> = on_cpu
        .into_iter()
        .filter(|(_, g)| g.values().collect::<BTreeSet<_>>().len() > 1)
        .map(|((cpu, _), g)| {
            let profile_file = g.keys().any(|n| sharing[n].profile_file);
            let mut nodes: Vec<(String, i64)> =
                g.into_iter().map(|(n, p)| (n.to_string(), p)).collect();
            nodes.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
            Inversion::SameCpu {
                cpu,
                nodes,
                profile_file,
            }
        })
        .collect();
    out.extend(best_effort(model, &sharing, &real_time, &process));
    out
}

fn best_effort<'a>(
    model: &'a SystemModel,
    sharing: &BTreeMap<&'a str, Process>,
    real_time: &BTreeSet<&'a str>,
    process: &impl Fn(&'a str) -> &'a str,
) -> Option<Inversion> {
    // Who takes each process's port: itself, and all it exchanges messages
    // with. A subscriber sends acknowledgements to the publisher's.
    let mut takers: BTreeMap<&str, BTreeSet<&str>> = BTreeMap::new();
    for topic in model.structure.topics.values() {
        let of = |ends: &'a [String]| -> BTreeSet<&'a str> {
            ends.iter()
                .filter_map(|e| e.rsplit_once('/'))
                .map(|(node, _)| process(node))
                .filter(|p| sharing.contains_key(p))
                .collect()
        };
        let (from, to) = (of(&topic.publishers), of(&topic.subscribers));
        for p in from.iter().chain(&to) {
            takers.entry(p).or_default().insert(p);
        }
        for (a, b) in from.iter().flat_map(|a| to.iter().map(move |b| (*a, *b))) {
            if sharing[a].domain == sharing[b].domain {
                takers.entry(a).or_default().insert(b);
                takers.entry(b).or_default().insert(a);
            }
        }
    }
    let mut delayed: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for of_port in takers.values() {
        let (urgent, rest): (Vec<&str>, Vec<&str>) =
            of_port.iter().partition(|p| real_time.contains(*p));
        for u in urgent.iter().filter(|_| !rest.is_empty()) {
            let by = delayed.entry(u.to_string()).or_default();
            by.extend(rest.iter().map(|r| r.to_string()));
        }
    }
    let with = |real: bool, domain: &str| {
        let mut all = sharing.iter();
        all.any(|(n, p)| real_time.contains(n) == real && p.domain == domain)
    };
    let unknown: BTreeSet<String> = sharing
        .iter()
        .filter(|(n, _)| !takers.contains_key(*n))
        .filter(|(n, p)| with(!real_time.contains(*n), &p.domain))
        .map(|(n, _)| n.to_string())
        .collect();
    if delayed.is_empty() && unknown.is_empty() {
        return None;
    }
    let named = delayed
        .keys()
        .chain(delayed.values().flatten())
        .chain(&unknown);
    let profile_file = named.into_iter().any(|n| sharing[n.as_str()].profile_file);
    Some(Inversion::BestEffort {
        delayed,
        unknown,
        profile_file,
    })
}

const PROFILE_FILES: [&str; 2] = [
    "FASTRTPS_DEFAULT_PROFILES_FILE",
    "FASTDDS_DEFAULT_PROFILES_FILE",
];

/// The first few of `items`, and how many more.
fn few(items: impl IntoIterator<Item = String>, most: usize) -> String {
    let items: Vec<String> = items.into_iter().collect();
    let more = match items.len().saturating_sub(most) {
        0 => String::new(),
        n => format!(" and {n} more"),
    };
    format!("{}{more}", items[..items.len().min(most)].join(", "))
}

const WHERE: &str = "through the locks in Fast DDS's shared memory";

impl Inversion {
    /// The node a finding is filed under.
    fn first(&self) -> &str {
        match self {
            Self::SameCpu { nodes, .. } => &nodes[0].0,
            Self::BestEffort {
                delayed, unknown, ..
            } => delayed
                .keys()
                .chain(unknown)
                .next()
                .map_or("", String::as_str),
        }
    }

    pub fn message(&self) -> String {
        let (text, profile_file) = match self {
            Self::SameCpu {
                cpu,
                nodes,
                profile_file,
            } => (
                format!(
                    "real-time nodes of different priorities share CPU {cpu} and may exchange \
                     messages through Fast DDS's shared memory: {}. A more urgent receiver can \
                     then wait for a less urgent sender, for as long as any node between them \
                     runs. Set FASTDDS_BUILTIN_TRANSPORTS=UDPv4 for all of them, use Cyclone \
                     DDS, or give each priority its own CPU",
                    few(nodes.iter().map(|(n, p)| format!("{n} ({p})")), 6),
                ),
                *profile_file,
            ),
            Self::BestEffort {
                delayed,
                unknown,
                profile_file,
            } => {
                let who = few(
                    delayed
                        .iter()
                        .map(|(rt, by)| format!("{rt} (by {})", few(by.iter().cloned(), 3))),
                    4,
                );
                let not_known = format!(
                    "the contracts state no topic for {}, so whom they exchange messages with \
                     is not known",
                    few(unknown.iter().cloned(), 4)
                );
                let who = match (who.is_empty(), unknown.is_empty()) {
                    (false, true) => format!("can delay real-time ones {WHERE}: {who}"),
                    (false, false) => {
                        format!("can delay real-time ones {WHERE}: {who}; {not_known}")
                    }
                    (true, _) => format!("may delay real-time ones {WHERE}: {not_known}"),
                };
                (
                    format!(
                        "best-effort nodes {who}. A best-effort node preempted while it holds \
                         such a lock stops the real-time node, on whatever CPU that runs. Set \
                         FASTDDS_BUILTIN_TRANSPORTS=UDPv4 for all of them, or use Cyclone DDS; a \
                         CPU of its own does not help"
                    ),
                    *profile_file,
                )
            }
        };
        let file = if profile_file {
            ". A Fast DDS profile file is set and was not read; if it turns shared memory off, \
             this does not apply"
        } else {
            ""
        };
        text + file
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model(nodes: &str) -> SystemModel {
        let mut m = SystemModel::default();
        m.structure.nodes = serde_yaml_ng::from_str(nodes).unwrap();
        m
    }

    fn at(node: &str, cpu: u32, priority: i64) -> Placed<'_> {
        Placed {
            node,
            cpu: Some(cpu),
            priority: Some(priority),
        }
    }

    fn on_one_cpu(found: &Inversion) -> &[(String, i64)] {
        match found {
            Inversion::SameCpu { nodes, .. } => nodes,
            other => panic!("{other:?}"),
        }
    }

    const TWO: &str = "/a: { scope: s }\n/b: { scope: s }\n";

    #[test]
    fn two_priorities_on_one_cpu_are_named_the_most_urgent_first() {
        let m = model(TWO);
        let got = find(
            &m,
            [at("/a", 4, 20), at("/b", 4, 22)],
            &crate::ros::composable_processes::ComposableProcesses::None,
            |_| None,
        );
        assert_eq!(got.len(), 1);
        assert_eq!(on_one_cpu(&got[0]), [("/b".into(), 22), ("/a".into(), 20)]);
        let text = got[0].message();
        assert!(text.contains("CPU 4") && text.contains("UDPv4"), "{text}");
        // One priority, or a CPU each: nobody waits for a less urgent one.
        assert!(
            find(
                &m,
                [at("/a", 4, 20), at("/b", 4, 20)],
                &crate::ros::composable_processes::ComposableProcesses::None,
                |_| None
            )
            .is_empty()
        );
        assert!(
            find(
                &m,
                [at("/a", 4, 20), at("/b", 6, 22)],
                &crate::ros::composable_processes::ComposableProcesses::None,
                |_| None
            )
            .is_empty()
        );
    }

    #[test]
    fn only_fast_dds_with_shared_memory_counts() {
        let m = model(TWO);
        let with = |var: &'static str, value: &'static str| {
            let two = [at("/a", 4, 20), at("/b", 4, 22)];
            find(
                &m,
                two,
                &crate::ros::composable_processes::ComposableProcesses::None,
                |v| (v == var).then(|| value.into()),
            )
            .len()
        };
        assert_eq!(with("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"), 0);
        assert_eq!(with("RMW_IMPLEMENTATION", "rmw_zenoh_cpp"), 0);
        assert_eq!(with("RMW_IMPLEMENTATION", "rmw_fastrtps_dynamic_cpp"), 1);
        assert_eq!(with("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"), 0);
        assert_eq!(with("FASTDDS_BUILTIN_TRANSPORTS", "UDPv6"), 0);
        assert_eq!(with("FASTDDS_BUILTIN_TRANSPORTS", "SHM"), 1);
        assert_eq!(
            with("FASTDDS_BUILTIN_TRANSPORTS", "LARGE_DATA?sockets_size=1MB"),
            1
        );
    }

    #[test]
    fn a_nodes_own_environment_wins_over_the_inherited_one() {
        let m = model(
            "/a: { scope: s, env: [{ name: FASTDDS_BUILTIN_TRANSPORTS, value: UDPv4 }] }\n\
             /b: { scope: s }\n/c: { scope: s, env_unset: [RMW_IMPLEMENTATION] }\n",
        );
        let cyclone = |v: &str| (v == "RMW_IMPLEMENTATION").then(|| "rmw_cyclonedds_cpp".into());
        let all = || [at("/a", 4, 20), at("/b", 4, 21), at("/c", 4, 22)];
        // /a is off shared memory; /b and /c are left.
        let got = find(
            &m,
            all(),
            &crate::ros::composable_processes::ComposableProcesses::None,
            |_| None,
        );
        assert_eq!(on_one_cpu(&got[0]), [("/c".into(), 22), ("/b".into(), 21)]);
        // Under Cyclone only /c, which unsets it, runs Fast DDS.
        assert!(
            find(
                &m,
                all(),
                &crate::ros::composable_processes::ComposableProcesses::None,
                cyclone
            )
            .is_empty()
        );
    }

    #[test]
    fn composables_of_one_process_share_no_mutex_between_processes() {
        let m = model(
            "/box: { scope: s }\n/x: { scope: s, container: /box }\n\
             /y: { scope: s, container: /box }\n",
        );
        let two = || [at("/x", 4, 20), at("/y", 4, 22)];
        assert!(
            find(
                &m,
                two(),
                &crate::ros::composable_processes::ComposableProcesses::None,
                |_| None
            )
            .is_empty()
        );
        let apart = find(
            &m,
            two(),
            &crate::ros::composable_processes::ComposableProcesses::All,
            |_| None,
        );
        assert_eq!(on_one_cpu(&apart[0]).len(), 2);
        // #49: /y alone in a process of its own is apart from /x too.
        let only = find(
            &m,
            two(),
            &crate::ros::composable_processes::ComposableProcesses::Only(std::sync::Arc::new(
                |n: &str| n == "/y",
            )),
            |_| None,
        );
        assert_eq!(on_one_cpu(&only[0]).len(), 2);
        // A policy naming neither keeps them in the container's process.
        assert!(
            find(
                &m,
                two(),
                &crate::ros::composable_processes::ComposableProcesses::Only(std::sync::Arc::new(
                    |n: &str| n == "/z"
                )),
                |_| None
            )
            .is_empty()
        );
    }

    const FOUR: &str = "/send: { scope: s }\n/recv: { scope: s }\n/busy: { scope: s }\n\
                        /apart: { scope: s }\n";

    fn wired(nodes: &str, topics: &str) -> SystemModel {
        let mut m = model(nodes);
        m.structure.topics = serde_yaml_ng::from_str(topics).unwrap();
        m
    }

    fn delays(found: &[Inversion]) -> Vec<(String, Vec<String>)> {
        let [
            Inversion::BestEffort {
                delayed, unknown, ..
            },
        ] = found
        else {
            panic!("{found:?}");
        };
        assert!(
            !unknown.iter().any(|u| delayed.contains_key(u)),
            "{unknown:?}"
        );
        delayed
            .iter()
            .map(|(k, v)| (k.clone(), v.iter().cloned().collect()))
            .collect()
    }

    /// The measured case: `/send` and `/busy` both send to `/recv`.
    #[test]
    fn a_best_effort_sender_delays_the_receiver_and_its_other_senders() {
        let m = wired(
            FOUR,
            "/rt: { type: a/msg/B, pub: [/send/o], sub: [/recv/i] }\n\
             /be: { type: a/msg/B, pub: [/busy/o], sub: [/recv/j] }\n\
             /else: { type: a/msg/B, pub: [/apart/o], sub: [] }\n",
        );
        let real_time = || [at("/send", 4, 21), at("/recv", 8, 22)];
        let got = find(
            &m,
            real_time(),
            &crate::ros::composable_processes::ComposableProcesses::None,
            |_| None,
        );
        let by = vec!["/busy".to_string()];
        assert_eq!(
            delays(&got),
            [("/recv".into(), by.clone()), ("/send".into(), by)]
        );
        let text = got[0].message();
        assert!(
            text.contains("/send (by /busy)") && text.contains("does not help"),
            "{text}"
        );
        let udp = |v: &str| (v == "FASTDDS_BUILTIN_TRANSPORTS").then(|| "UDPv4".into());
        assert!(
            find(
                &m,
                real_time(),
                &crate::ros::composable_processes::ComposableProcesses::None,
                udp
            )
            .is_empty()
        );
    }

    #[test]
    fn a_best_effort_subscriber_delays_the_publisher_it_acknowledges() {
        let m = wired(
            FOUR,
            "/rt: { type: a/msg/B, pub: [/send/o], sub: [/busy/i] }\n",
        );
        let got = find(
            &m,
            [at("/send", 4, 21)],
            &crate::ros::composable_processes::ComposableProcesses::None,
            |_| None,
        );
        assert_eq!(delays(&got), [("/send".into(), vec!["/busy".to_string()])]);
    }

    #[test]
    fn real_time_nodes_apart_from_the_rest_are_not_named() {
        let m = wired(
            FOUR,
            "/rt: { type: a/msg/B, pub: [/send/o], sub: [/recv/i] }\n\
             /be: { type: a/msg/B, pub: [/busy/o], sub: [/apart/i] }\n",
        );
        let two = [at("/send", 4, 21), at("/recv", 8, 22)];
        assert!(
            find(
                &m,
                two,
                &crate::ros::composable_processes::ComposableProcesses::None,
                |_| None
            )
            .is_empty()
        );
    }

    #[test]
    fn nodes_with_no_stated_topic_are_said_to_be_unknown() {
        let m = model(TWO);
        let text = find(
            &m,
            [at("/a", 4, 20)],
            &crate::ros::composable_processes::ComposableProcesses::None,
            |_| None,
        )[0]
        .message();
        assert!(
            text.contains("may delay") && text.contains("no topic for /a, /b"),
            "{text}"
        );
        // A contract that covers the real-time nodes alone, as rt_av_demo's.
        let m = wired(
            FOUR,
            "/rt: { type: a/msg/B, pub: [/send/o], sub: [/recv/i] }\n",
        );
        let two = || [at("/send", 4, 21), at("/recv", 8, 22)];
        let text = find(
            &m,
            two(),
            &crate::ros::composable_processes::ComposableProcesses::None,
            |_| None,
        )[0]
        .message();
        assert!(text.contains("no topic for /apart, /busy,"), "{text}");
        // Nothing best effort beside them: nothing to say.
        let m = wired(
            "/send: { scope: s }\n/recv: { scope: s }\n",
            "/rt: { type: a/msg/B, pub: [/send/o], sub: [/recv/i] }\n",
        );
        assert!(
            find(
                &m,
                two(),
                &crate::ros::composable_processes::ComposableProcesses::None,
                |_| None
            )
            .is_empty()
        );
    }

    #[test]
    fn another_domain_shares_nothing_and_a_profile_file_is_named() {
        let m = model(
            "/a: { scope: s, env: [{ name: ROS_DOMAIN_ID, value: '7' }] }\n/b: { scope: s }\n",
        );
        let two = || [at("/a", 4, 20), at("/b", 4, 22)];
        assert!(
            find(
                &m,
                two(),
                &crate::ros::composable_processes::ComposableProcesses::None,
                |_| None
            )
            .is_empty()
        );
        let file = |v: &str| (v == "FASTRTPS_DEFAULT_PROFILES_FILE").then(|| "/p.xml".into());
        let plain = model(TWO);
        let got = find(
            &plain,
            two(),
            &crate::ros::composable_processes::ComposableProcesses::None,
            file,
        );
        assert!(got[0].message().contains("was not read"));
    }
}
