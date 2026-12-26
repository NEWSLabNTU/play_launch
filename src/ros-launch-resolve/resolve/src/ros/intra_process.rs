//! rclcpp's intra-process transport, which interception cannot see
//! (#95, #364).
//!
//! A composable loaded with `use_intra_process_comms` hands a message to a
//! subscriber in its own process through rclcpp's intra-process manager,
//! without `rcl_publish` or `rcl_take`, the calls interception hooks. A
//! delivery is intra-process only where both ends run with it AND share a
//! process: under `--container-mode isolated` each composable is a process
//! of its own and the transport finds no peer, so the message goes through
//! rcl. One definition, read by `check` here and by play_launch's run-time
//! monitor.

use ros_launch_manifest_check::{Diagnostic, Severity};
use ros_launch_manifest_model::SystemModel;
use std::collections::HashMap;

/// The composables that run with rclcpp's intra-process transport in a
/// process they share, as node FQN -> container: `use_intra_process_comms`
/// in the LoadNode request's extra arguments (#0022), as launch_ros reads
/// it. A composable in a process of its own (`isolated`, or named by
/// play_launch's `container.isolation`, #49) shares no process with a peer.
pub fn composables(
    model: &SystemModel,
    processes: &crate::ros::composable_processes::ComposableProcesses,
) -> HashMap<String, String> {
    if processes.all() {
        return HashMap::new();
    }
    model
        .structure
        .nodes
        .iter()
        .filter_map(|(fqn, node)| {
            let container = node.container.clone()?;
            if processes.own_process(fqn) {
                return None;
            }
            let on = node
                .extra_args
                .get("use_intra_process_comms")
                .is_some_and(|v| v.eq_ignore_ascii_case("true"));
            on.then(|| (fqn.clone(), container))
        })
        .collect()
}

/// The node of an endpoint reference `<node FQN>/<endpoint>`.
fn node_of(endpoint: &str) -> Option<&str> {
    endpoint.rsplit_once('/').map(|(n, _)| n)
}

/// The first of `inputs` delivered intra-process, with its container: a
/// publisher and a subscriber of it both in `intra`, in one container.
pub fn input_delivered_in_process(
    inputs: &[String],
    publishers_of: impl Fn(&str) -> Vec<String>,
    subscribers_of: impl Fn(&str) -> Vec<String>,
    intra: &HashMap<String, String>,
) -> Option<(String, String)> {
    inputs.iter().find_map(|t| {
        let subs = subscribers_of(t);
        publishers_of(t).iter().find_map(|p| {
            let c = intra.get(node_of(p)?)?;
            subs.iter()
                .any(|s| node_of(s).and_then(|n| intra.get(n)) == Some(c))
                .then(|| (t.clone(), c.clone()))
        })
    })
}

/// `chain-intra-process` (info): an event chain with a latency or jitter
/// bound whose input is delivered intra-process, so a run cannot see the
/// input and judges neither bound (play_launch reports it there as
/// `latency-unverified`). Statically the chain is checked as before; this
/// says only that no run on this container mode will confirm it.
pub fn check(
    index: &super::manifest_loader::ManifestIndex,
    model: &SystemModel,
    processes: &crate::ros::composable_processes::ComposableProcesses,
) -> Vec<Diagnostic> {
    let intra = composables(model, processes);
    if intra.is_empty() {
        return Vec::new();
    }
    let wiring = |t: &str| model.structure.topics.get(t);
    let mut out = Vec::new();
    for sp in &index.scope_paths {
        if sp.path.max_latency.is_none() && sp.path.max_jitter.is_none() {
            continue;
        }
        let Some((topic, container)) = input_delivered_in_process(
            &sp.input_topics,
            |t| wiring(t).map(|w| w.publishers.clone()).unwrap_or_default(),
            |t| wiring(t).map(|w| w.subscribers.clone()).unwrap_or_default(),
            &intra,
        ) else {
            continue;
        };
        out.push(Diagnostic {
            rule_id: "chain-intra-process".to_string(),
            severity: Severity::Info,
            message: format!(
                "event chain '{}': its input {topic} is delivered over rclcpp's intra-process \
                 transport in container '{container}' (both ends load with \
                 use_intra_process_comms), which bypasses rcl, so a run sees no stamp of it and \
                 judges neither max_latency nor max_jitter (latency-unverified there). Under \
                 `--container-mode isolated` each composable is its own process and the input \
                 goes through rcl",
                sp.path_name
            ),
            path: format!("event_chains.{}", sp.path_name),
            span: None,
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use ros_launch_manifest_model::{NodeInstance, TopicWiring};

    fn model(listener_intra: bool) -> SystemModel {
        let mut m = SystemModel::default();
        for (fqn, intra) in [("/ipc/talker", true), ("/ipc/listener", listener_intra)] {
            let mut n = NodeInstance {
                container: Some("/ipc/c".into()),
                ..Default::default()
            };
            if intra {
                n.extra_args
                    .insert("use_intra_process_comms".into(), "true".into());
            }
            m.structure.nodes.insert(fqn.into(), n);
        }
        m.structure.topics.insert(
            "/ipc/chatter".into(),
            TopicWiring {
                publishers: vec!["/ipc/talker/chatter".into()],
                subscribers: vec!["/ipc/listener/chatter".into()],
                ..Default::default()
            },
        );
        m
    }

    fn delivered(m: &SystemModel, isolated: bool) -> Option<(String, String)> {
        let w = |t: &str| m.structure.topics.get(t).cloned().unwrap_or_default();
        input_delivered_in_process(
            &["/ipc/chatter".to_string()],
            |t| w(t).publishers,
            |t| w(t).subscribers,
            &composables(
                m,
                &crate::ros::composable_processes::ComposableProcesses::from_mode(isolated),
            ),
        )
    }

    /// Both ends with `use_intra_process_comms` in one shared container:
    /// intra-process. Negative controls: the listener without it, and the
    /// same launch under `isolated`, both go through rcl.
    #[test]
    fn only_both_ends_with_it_in_a_shared_process_deliver_in_process() {
        assert_eq!(
            delivered(&model(true), false),
            Some(("/ipc/chatter".into(), "/ipc/c".into()))
        );
        assert_eq!(delivered(&model(false), false), None, "one end without it");
        assert_eq!(delivered(&model(true), true), None, "isolated");
        // #49: the listener alone in a process of its own goes through rcl;
        // a policy naming neither end keeps the delivery in process.
        let only = |own: &'static str| {
            let m = model(true);
            let w = |t: &str| m.structure.topics.get(t).cloned().unwrap_or_default();
            input_delivered_in_process(
                &["/ipc/chatter".to_string()],
                |t| w(t).publishers,
                |t| w(t).subscribers,
                &composables(
                    &m,
                    &crate::ros::composable_processes::ComposableProcesses::Only(
                        std::sync::Arc::new(move |n: &str| n == own),
                    ),
                ),
            )
        };
        assert_eq!(only("/ipc/listener"), None, "listener in its own process");
        assert!(only("/elsewhere").is_some(), "neither end named");
    }
}
