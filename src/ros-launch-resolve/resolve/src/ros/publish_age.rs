//! A subscriber's publish age over the whole launch tree (rlm v0.3.55,
//! rlm #23, register K38).
//!
//! `sub.<e>.max_publish_age` names no source: the launch tree decides which
//! publisher a subscriber's topic is bound to, often in another contract. rlm's
//! per-manifest rules judge it only where the publisher is declared in the same
//! file; `ros_launch_manifest_derive::publish_ages` walks the resolved model,
//! the one walk rlm writes, and each subscriber it decides is reported here with
//! the rule id the finding names:
//!
//! - `publish-age-exceeds` (warning): the composed bound is past the requirement;
//! - `publish-age-unbounded` (warning): a fact the bound needs is not stated.
//!
//! Where the tree decides a subscriber (the walk's answer is not unknown), the
//! per-manifest finding for it is dropped, so one subscriber is reported once,
//! by the judgement that saw its publisher.

use std::collections::HashSet;

use ros_launch_manifest_check::{Diagnostic, Severity};
use ros_launch_manifest_model::SystemModel;
use ros_launch_manifest_types::publish_age::PublishAge;

use super::manifest_loader::{ManifestIndex, resolve_node_fqn};

const RULES: [&str; 2] = ["publish-age-exceeds", "publish-age-unbounded"];

/// Judge every `max_publish_age` of `model` and add the findings to
/// `index.merge_diagnostics`.
pub(crate) fn check_publish_ages(index: &mut ManifestIndex, model: &SystemModel) {
    let judged = ros_launch_manifest_derive::publish_ages(model);
    let decided: HashSet<&str> = judged
        .iter()
        .filter(|j| !matches!(j.age, PublishAge::Unknown))
        .map(|j| j.subscriber.as_str())
        .collect();
    drop_decided(index, &decided);
    for j in &judged {
        let Some((rule, message)) = j.finding() else {
            continue;
        };
        index.merge_diagnostics.push(Diagnostic {
            rule_id: rule.to_string(),
            severity: Severity::Warning,
            message,
            path: format!("sub_endpoints.{}.max_publish_age", j.subscriber),
            span: None,
        });
    }
}

/// Drop each per-manifest publish-age finding for a subscriber in `decided`,
/// and take it off the warning count. The finding's path names the node by
/// its contract key; the key is resolved to the node's FQN the way every
/// other consumer resolves it (`resolve_node_fqn`), not by joining it to the
/// scope's namespace: a node whose `namespace` or `push-ros-namespace` adds
/// to the scope's (a traffic light camera's `camera_namespace`) is not under
/// the scope's namespace, and was reported twice.
fn drop_decided(index: &mut ManifestIndex, decided: &HashSet<&str>) {
    let mut drops: Vec<(usize, usize)> = Vec::new();
    for (&key, m) in &index.manifests {
        for (i, d) in m.diagnostics.iter().enumerate() {
            if !RULES.contains(&d.rule_id.as_str()) {
                continue;
            }
            // `nodes.<n>.sub.<e>.max_publish_age`, the per-manifest rule's path.
            let Some((n, e)) = d
                .path
                .strip_prefix("nodes.")
                .and_then(|r| r.strip_suffix(".max_publish_age"))
                .and_then(|r| r.split_once(".sub."))
            else {
                continue;
            };
            let sub = format!("{}/{e}", resolve_node_fqn(index, m.scope_id, &m.ns, n));
            if decided.contains(sub.as_str()) {
                drops.push((key, i));
            }
        }
    }
    let dropped = drops.len();
    for (key, i) in drops.into_iter().rev() {
        if let Some(m) = index.manifests.get_mut(&key) {
            m.diagnostics.remove(i);
        }
    }
    index.total_warnings = index.total_warnings.saturating_sub(dropped);
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use ros_launch_manifest_types::Manifest;

    use super::*;
    use crate::ros::manifest_loader::{ContractChannel, ResolvedManifest};

    fn finding(rule: &str, path: &str) -> Diagnostic {
        Diagnostic {
            rule_id: rule.into(),
            severity: Severity::Warning,
            message: String::new(),
            path: path.into(),
            span: None,
        }
    }

    /// A decompressor whose `namespace` adds the camera's to the scope's
    /// (autoware-contract e2e_simulator, traffic_light_detector_rough): the
    /// per-manifest finding names it by key, the walk by FQN, and the two are
    /// one subscriber, reported once.
    #[test]
    fn a_node_outside_its_scope_namespace_is_reported_once() {
        let mut index = ManifestIndex::default();
        index.manifests.insert(
            7,
            ResolvedManifest {
                scope_id: 7,
                pkg: None,
                file: "rough.launch.xml".into(),
                ns: "/tl".into(),
                channel: ContractChannel::Overlay,
                contract_path: PathBuf::from("rough.contract.yaml"),
                manifest: Manifest::default(),
                source: String::new(),
                diagnostics: vec![
                    finding(
                        "publish-age-unbounded",
                        "nodes.decompressor.sub.compressed_image.max_publish_age",
                    ),
                    finding(
                        "publish-age-unbounded",
                        "nodes.other.sub.compressed_image.max_publish_age",
                    ),
                    finding("var-unset", "nodes.decompressor.sub.compressed_image"),
                ],
            },
        );
        index.node_identity.insert(
            (7, "decompressor".into()),
            "/tl/traffic_light/decompressor".into(),
        );
        index.total_warnings = 3;
        let decided = HashSet::from([
            "/tl/traffic_light/decompressor/compressed_image",
            "/tl/other/compressed_image",
        ]);
        drop_decided(&mut index, &decided);
        assert_eq!(
            index.manifests[&7]
                .diagnostics
                .iter()
                .map(|d| d.rule_id.as_str())
                .collect::<Vec<_>>(),
            ["var-unset"]
        );
        assert_eq!(index.total_warnings, 1);
    }

    /// A subscriber the walk does not decide keeps its per-manifest finding.
    #[test]
    fn an_undecided_subscriber_keeps_its_finding() {
        let mut index = ManifestIndex::default();
        index.manifests.insert(
            1,
            ResolvedManifest {
                scope_id: 1,
                pkg: None,
                file: "x.launch.xml".into(),
                ns: "/s".into(),
                channel: ContractChannel::Overlay,
                contract_path: PathBuf::from("x.contract.yaml"),
                manifest: Manifest::default(),
                source: String::new(),
                diagnostics: vec![finding(
                    "publish-age-exceeds",
                    "nodes.n.sub.in.max_publish_age",
                )],
            },
        );
        index.total_warnings = 1;
        drop_decided(&mut index, &HashSet::from(["/s/m/in"]));
        assert_eq!(index.manifests[&1].diagnostics.len(), 1);
        assert_eq!(index.total_warnings, 1);
    }
}
