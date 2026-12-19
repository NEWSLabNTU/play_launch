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

use super::manifest_loader::{ManifestIndex, qualify_name};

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
    let mut dropped = 0;
    for m in index.manifests.values_mut() {
        let ns = m.ns.clone();
        let before = m.diagnostics.len();
        m.diagnostics.retain(|d| {
            if !RULES.contains(&d.rule_id.as_str()) {
                return true;
            }
            // `nodes.<n>.sub.<e>.max_publish_age`, the per-manifest rule's path.
            let Some((n, e)) = d
                .path
                .strip_prefix("nodes.")
                .and_then(|r| r.strip_suffix(".max_publish_age"))
                .and_then(|r| r.split_once(".sub."))
            else {
                return true;
            };
            !decided.contains(format!("{}/{e}", qualify_name(&ns, n)).as_str())
        });
        dropped += before - m.diagnostics.len();
    }
    index.total_warnings = index.total_warnings.saturating_sub(dropped);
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
