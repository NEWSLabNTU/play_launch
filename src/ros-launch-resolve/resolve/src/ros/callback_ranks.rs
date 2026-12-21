//! The order of a node's callbacks, for play_launch's own executor
//! (`src/play_launch_container/include/play_launch_container/ranked_executor.hpp`).
//!
//! rlm ranks paths; an executor runs callbacks. A callback takes the rank of
//! the most urgent path it runs. The input is the model alone, so a run and
//! `check` find the same order.

use ros_launch_manifest_model::SystemModel;
use ros_launch_manifest_sched::{EffectiveTrigger, chain_aware_rank};
use std::collections::BTreeMap;

/// A callback, by what identifies it in a running node.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub enum Callback {
    /// By topic.
    Subscription(String),
    /// By period, ns: an rclcpp timer has no name.
    Timer(u64),
}

/// The rank of what no path names. It comes after everything else.
pub const UNRANKED: i64 = -1;

/// By node, then callback. A larger rank is more urgent.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct CallbackRanks(pub BTreeMap<String, BTreeMap<Callback, i64>>);

/// Rounded down, since the analysis reads it too.
pub fn period_ns(rate_hz: f64) -> u64 {
    (1e9 / rate_hz) as u64
}

impl CallbackRanks {
    pub fn of_model(model: &SystemModel) -> Self {
        let facts = Default::default();
        let (input, _) = ros_launch_manifest_derive::mapper_input_from_model(model, &facts);
        let plan = chain_aware_rank(&input);
        let topic_of: BTreeMap<&str, &str> = model
            .structure
            .topics
            .iter()
            .flat_map(|(topic, t)| t.subscribers.iter().map(|s| (s.as_str(), topic.as_str())))
            .collect();
        let mut out = Self::default();
        let mut rank = plan.items.len() as i64;
        let mut tie = None;
        for item in &plan.items {
            // Paths with the same facts share a rank.
            if item.tie_group.is_none() || item.tie_group != tie {
                rank -= 1;
            }
            tie = item.tie_group;
            let key = format!("{}/{}", item.node, item.path);
            let Some(path) = model.contracts.node_paths.get(&key) else {
                continue;
            };
            let callbacks: Vec<Callback> = match &path.trigger {
                Some(EffectiveTrigger::Timer { rate_hz }) if *rate_hz > 0.0 => {
                    vec![Callback::Timer(period_ns(*rate_hz))]
                }
                Some(EffectiveTrigger::Input(endpoints)) => endpoints
                    .iter()
                    .filter_map(|e| topic_of.get(e.as_str()))
                    .map(|t| Callback::Subscription(t.to_string()))
                    .collect(),
                _ => vec![],
            };
            let node = out.0.entry(item.node.clone()).or_default();
            for c in callbacks {
                // The first is the most urgent.
                node.entry(c).or_insert(rank);
            }
        }
        out.0.retain(|_, callbacks| !callbacks.is_empty());
        out
    }

    pub fn get(&self, node: &str, callback: &Callback) -> i64 {
        self.0
            .get(node)
            .and_then(|n| n.get(callback))
            .copied()
            .unwrap_or(UNRANKED)
    }

    /// The file the executor reads, for these nodes.
    pub fn to_file(&self, nodes: impl Fn(&str) -> bool) -> String {
        let mut out = String::new();
        for (node, callbacks) in self.0.iter().filter(|(n, _)| nodes(n)) {
            for (callback, rank) in callbacks {
                let (kind, name) = match callback {
                    Callback::Subscription(topic) => ("topic", topic.clone()),
                    Callback::Timer(period) => ("timer", period.to_string()),
                };
                out.push_str(&format!("{node}\t{kind}\t{name}\t{rank}\n"));
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One node with a chain through it, and work outside any chain.
    #[test]
    fn a_callback_takes_the_rank_of_its_most_urgent_path() {
        let model = SystemModel::from_yaml_str(
            r#"
meta: { version: 6 }
structure:
  scopes: { root: {} }
  nodes:
    /src: { scope: root, pkg: p, exec: e, node_name: src }
    /n: { scope: root, pkg: p, exec: e, node_name: n }
  topics:
    /scan: { type: a/msg/B, pub: [/src/scan], sub: [/n/scan] }
    /cmd: { type: a/msg/B, pub: [/n/cmd] }
    /log: { type: a/msg/B, sub: [/n/log] }
contracts:
  node_paths:
    /src/tick: { output: [/src/scan], trigger: { kind: timer, value: { rate_hz: 30 } }, max_latency_ms: 5 }
    /n/act: { input: [/n/scan], output: [/n/cmd], trigger: { kind: input, value: [/n/scan] }, max_latency_ms: 20 }
    /n/also: { input: [/n/scan], output: [], trigger: { kind: input, value: [/n/scan] }, max_latency_ms: 900 }
    /n/write: { input: [/n/log], output: [], trigger: { kind: input, value: [/n/log] }, max_latency_ms: 500 }
  event_chains:
    stop: { input: [/scan], output: [/cmd], max_latency_ms: 100 }
"#,
        )
        .unwrap();
        let ranks = CallbackRanks::of_model(&model);
        let topic = |t: &str| ranks.get("/n", &Callback::Subscription(t.into()));
        assert!(topic("/scan") > topic("/log"), "{ranks:?}");
        assert!(topic("/log") > UNRANKED);
        assert_eq!(topic("/none"), UNRANKED);
        let file = ranks.to_file(|n| n == "/src");
        assert!(file.starts_with("/src\ttimer\t33333333\t"), "{file}");
        assert_eq!(file.lines().count(), 1);
    }
}
