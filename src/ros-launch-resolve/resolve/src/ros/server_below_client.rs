//! A real-time node that waits for a service of a less urgent one (#265).
//!
//! The wait lasts until the server has answered, so everything that runs
//! before the server delays the client too, whatever the client's own priority
//! is. ros-contract states the fact, `call: blocking` on a client, and that
//! the server must then be more urgent (its `docs/scheduling.md`).
//!
//! It needs the contract's word for both ends. A client the contract does not
//! name is not found, and a server it does not name is reported as unknown.

use super::{sched_rta::cpu_of, shm_inversion::process_of};
use ros_launch_manifest_check::{Diagnostic, Severity};
use ros_launch_manifest_model::{CallMode, CliContract, SystemModel};
use ros_launch_manifest_sched::ResolvedTaskTable;
use std::collections::BTreeMap;

pub const RULE: &str = "server-below-client";

/// How a real-time process is scheduled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Level {
    /// `None` for a reservation, which is above every fixed priority.
    pub priority: Option<i64>,
    /// The one CPU it is confined to, if it is.
    pub cpu: Option<u32>,
}

impl Level {
    fn urgency(self) -> i64 {
        self.priority.unwrap_or(i64::MAX)
    }
    fn may_meet(self, other: Level) -> bool {
        match (self.cpu, other.cpu) {
            (Some(a), Some(b)) => a == b,
            _ => true,
        }
    }
    fn show(self) -> String {
        self.priority
            .map_or("a reservation".into(), |p| format!("priority {p}"))
    }
}

/// A call whose answer may be late, or is not known to be on time.
#[derive(Debug, PartialEq, Eq)]
pub struct Found {
    /// The client's node and endpoint.
    pub client: (String, String),
    client_level: Level,
    service: String,
    server: Server,
    /// False where the contract does not say how the client waits.
    pub blocking: bool,
    timeout: Option<String>,
}

#[derive(Debug, PartialEq, Eq)]
enum Server {
    /// A real-time one, and the planned nodes that can run before it though
    /// they are less urgent than the client.
    Below {
        node: String,
        level: Level,
        between: Vec<String>,
    },
    Ordinary(String),
    /// The contract names none.
    Unknown,
}

impl Found {
    pub fn message(&self) -> String {
        let (node, ep) = &self.client;
        let who = format!("{node} ({})", self.client_level.show());
        let service = &self.service;
        let limit = self.timeout.as_ref().map_or(String::new(), |t| {
            format!(" The client gives up after {t}.")
        });
        if !self.blocking {
            let server = match &self.server {
                Server::Below { node, level, .. } => format!("{node} ({})", level.show()),
                Server::Ordinary(node) => format!("{node}, which is not real-time"),
                Server::Unknown => "a server no contract names".into(),
            };
            return format!(
                "{who} calls {service} of {server}, and the contract does not say whether it \
                 waits for the answer: state `cli.{ep}.call`, `blocking` or `async`"
            );
        }
        let (why, fix) = match &self.server {
            Server::Below {
                node,
                level,
                between,
            } => (
                format!(
                    "{node}, which has only {}. {}",
                    level.show(),
                    if between.is_empty() {
                        "No planned node can run before the server today, but any later one \
                         between the two would delay both"
                            .to_string()
                    } else {
                        format!("Until it answers, {} can delay both", between.join(", "))
                    }
                ),
                format!(
                    "Give {node} a priority above the client's, or do not wait in the callback"
                ),
            ),
            Server::Ordinary(node) => (
                format!(
                    "{node}, which is not real-time. Every real-time thread and any ordinary \
                     process on its CPU can delay the answer"
                ),
                format!(
                    "Give {node} a real-time priority above the client's, or do not wait in the \
                     callback"
                ),
            ),
            Server::Unknown => (
                "a server no contract names, so how soon it answers is not known".into(),
                "State the server in its contract, or do not wait in the callback".into(),
            ),
        };
        format!("{who} waits for {service} of {why}.{limit} {fix}")
    }

    fn diagnostic(&self) -> Diagnostic {
        Diagnostic {
            rule_id: RULE.into(),
            severity: if self.blocking {
                Severity::Warning
            } else {
                Severity::Info
            },
            message: self.message(),
            path: format!("nodes.{}.cli.{}", self.client.0, self.client.1),
            span: None,
        }
    }
}

/// `check`'s findings.
pub fn check(
    model: &SystemModel,
    plan: &ResolvedTaskTable,
    processes: &crate::ros::composable_processes::ComposableProcesses,
) -> Vec<Diagnostic> {
    let levels = plan
        .tasks
        .iter()
        .filter_map(|t| {
            let priority = match t.sched_class.as_deref()? {
                "SCHED_FIFO" | "SCHED_RR" => t.priority.level(),
                "SCHED_DEADLINE" => None,
                _ => return None,
            };
            let cpu = cpu_of(t);
            Some(
                t.members
                    .iter()
                    .map(move |m| (m.as_str(), Level { priority, cpu })),
            )
        })
        .flatten()
        .collect();
    find(model, &levels, processes)
        .iter()
        .map(Found::diagnostic)
        .collect()
}

/// `levels`: every real-time node of the plan. A composable in a shared
/// process has its container's level, since it runs on the container's thread.
pub fn find(
    model: &SystemModel,
    levels: &BTreeMap<&str, Level>,
    processes: &crate::ros::composable_processes::ComposableProcesses,
) -> Vec<Found> {
    let level = |node: &str| levels.get(process_of(model, node, processes)).copied();
    let wiring = |services, contracts| (services, contracts);
    let mut out = Vec::new();
    for (services, contracts) in [
        wiring(&model.structure.services, &model.contracts.cli_endpoints),
        wiring(
            &model.structure.actions,
            &model.contracts.action_cli_endpoints,
        ),
    ] {
        for (service, w) in services {
            for client_ref in &w.client {
                let Some((client, ep)) = client_ref.rsplit_once('/') else {
                    continue;
                };
                let Some(client_level) = level(client) else {
                    continue;
                };
                let stated: Option<&CliContract> = contracts.get(client_ref);
                let call = stated.and_then(|c| c.call);
                if call == Some(CallMode::Async) {
                    continue;
                }
                let blocking = call == Some(CallMode::Blocking);
                let servers: Vec<Server> = w
                    .server
                    .iter()
                    .filter_map(|r| Some(r.rsplit_once('/')?.0))
                    .filter_map(|s| judge(model, levels, processes, client, client_level, s))
                    .chain(w.server.is_empty().then_some(Server::Unknown))
                    .collect();
                out.extend(servers.into_iter().map(|server| Found {
                    client: (client.to_string(), ep.to_string()),
                    client_level,
                    service: service.clone(),
                    server,
                    blocking,
                    timeout: stated.and_then(|c| c.timeout_ms).map(|t| format!("{t} ms")),
                }));
            }
        }
    }
    out
}

/// `None` where the server is as urgent as the client or in its process, whose
/// one thread is the business of `call-deadlock`.
fn judge(
    model: &SystemModel,
    levels: &BTreeMap<&str, Level>,
    processes: &crate::ros::composable_processes::ComposableProcesses,
    client: &str,
    client_level: Level,
    server: &str,
) -> Option<Server> {
    let process = |n| process_of(model, n, processes);
    if process(server) == process(client) {
        return None;
    }
    let Some(&level) = levels.get(process(server)) else {
        return Some(Server::Ordinary(server.to_string()));
    };
    if level.urgency() >= client_level.urgency() {
        return None;
    }
    let between = levels
        .iter()
        .filter(|(n, l)| {
            process(n) == **n
                && **n != process(server)
                && **n != process(client)
                && (level.urgency()..client_level.urgency()).contains(&l.urgency())
                && l.may_meet(level)
        })
        .map(|(n, _)| n.to_string())
        .collect();
    Some(Server::Below {
        node: server.to_string(),
        level,
        between,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const MODEL: &str = "
meta: { version: 1, generator: test }
structure:
  scopes: {}
  nodes:
    /ctrl: { scope: a, package: p, executable: e }
    /cam: { scope: a, package: p, executable: e }
    /map: { scope: a, package: p, executable: e }
    /log: { scope: a, package: p, executable: e }
    /box: { scope: a, package: p, executable: e }
    /in_box: { scope: a, package: p, executable: e, container: /box }
  services:
    /get: { type: s/srv/T, client: [/ctrl/get], server: [SERVER] }
contracts:
  cli_endpoints:
    /ctrl/get: CLI
";

    fn at(priority: i64, cpu: u32) -> Level {
        Level {
            priority: Some(priority),
            cpu: Some(cpu),
        }
    }

    fn found(server: &str, cli: &str, isolated: bool) -> Vec<Found> {
        found_with(
            server,
            cli,
            crate::ros::composable_processes::ComposableProcesses::from_mode(isolated),
        )
    }

    fn found_with(
        server: &str,
        cli: &str,
        processes: crate::ros::composable_processes::ComposableProcesses,
    ) -> Vec<Found> {
        let model =
            SystemModel::from_yaml_str(&MODEL.replace("SERVER", server).replace("CLI", cli))
                .unwrap();
        let levels = [
            ("/ctrl", at(40, 2)),
            ("/cam", at(30, 3)),
            ("/map", at(20, 3)),
            ("/box", at(50, 3)),
        ];
        find(&model, &levels.into(), &processes)
    }

    fn one(server: &str, cli: &str) -> String {
        let f = found(server, cli, false);
        assert_eq!(f.len(), 1, "{f:?}");
        f[0].message()
    }

    #[test]
    fn a_wait_for_a_less_urgent_server_names_who_can_delay_it() {
        let blocking = "{ call: blocking }";
        let m = one("/map/get", blocking);
        assert!(m.contains("/map, which has only priority 20"), "{m}");
        assert!(m.contains("/cam can delay both"), "{m}");
        // /map, less urgent, cannot run before /cam.
        let m = one("/cam/get", "{ call: blocking, timeout_ms: 50.0 }");
        assert!(m.contains("No planned node can run before"), "{m}");
        assert!(m.contains("gives up after 50 ms"), "{m}");
        assert!(one("/log/get", blocking).contains("/log, which is not real-time"));
        assert!(one("", blocking).contains("no contract names"));
    }

    #[test]
    fn an_unstated_call_is_asked_about_and_an_async_one_is_not() {
        let f = found("/map/get", "{}", false);
        assert_eq!(f[0].diagnostic().severity, Severity::Info);
        assert!(f[0].message().contains("state `cli.get.call`"));
        assert_eq!(found("/map/get", "{ call: async }", false), []);
    }

    /// A composable runs on its container's thread, so at its priority.
    #[test]
    fn a_composable_server_has_its_containers_level() {
        let blocking = "{ call: blocking }";
        assert_eq!(found("/in_box/get", blocking, false), []);
        assert_eq!(found("/box/get", blocking, false), []);
        let f = found("/in_box/get", blocking, true);
        assert!(f[0].message().contains("not real-time"), "{f:?}");
        // #49: /in_box alone in a process of its own is as under isolated;
        // a policy naming another composable leaves it on the box's thread.
        let only = |own: &'static str| {
            crate::ros::composable_processes::ComposableProcesses::Only(std::sync::Arc::new(
                move |n: &str| n == own,
            ))
        };
        let f = found_with("/in_box/get", blocking, only("/in_box"));
        assert!(f[0].message().contains("not real-time"), "{f:?}");
        assert_eq!(found_with("/in_box/get", blocking, only("/other")), []);
    }
}
