//! The platform file's `discovery: { allowance }` against a recorded run
//! (#264, ledger row P12).
//!
//! play_launch writes `interception/discovery.json` at the end of a run: per
//! volatile subscription, an upper bound on how long discovery took (its
//! first sample's publish, or its first take less the observed publish
//! period, counted from when both ends existed). An allowance shorter than
//! the largest bound may not cover the first interval on this target. A
//! bound is an upper bound, never the discovery time, so the finding is a
//! warning.

use ros_launch_manifest_check::{Diagnostic, Severity};
use serde::Deserialize;
use std::path::{Path, PathBuf};

#[derive(Debug, Deserialize)]
struct File {
    format: u32,
    subscriptions: Vec<Row>,
}

#[derive(Debug, Deserialize)]
struct Row {
    member: String,
    node: Option<String>,
    topic: String,
    bound_ms: Option<f64>,
}

fn file_of(run: &Path) -> Option<PathBuf> {
    [
        run.to_path_buf(),
        run.join("discovery.json"),
        run.join("interception/discovery.json"),
    ]
    .into_iter()
    .find(|c| c.is_file() && c.extension().is_some_and(|e| e == "json"))
}

/// The diagnostics, and one summary line when the run recorded bounds.
pub fn check_against(allowance_ms: Option<f64>, run: &Path) -> (Vec<Diagnostic>, Option<String>) {
    let Some(path) = file_of(run) else {
        return (Vec::new(), None);
    };
    let Some(file) = std::fs::read_to_string(&path)
        .ok()
        .and_then(|t| serde_json::from_str::<File>(&t).ok())
        .filter(|f| f.format == 1)
    else {
        return (
            Vec::new(),
            Some(format!("{} could not be read", path.display())),
        );
    };
    let bounded: Vec<&Row> = file
        .subscriptions
        .iter()
        .filter(|r| r.bound_ms.is_some())
        .collect();
    let unverified = file.subscriptions.len() - bounded.len();
    let Some(worst) = bounded.iter().max_by(|a, b| {
        a.bound_ms
            .partial_cmp(&b.bound_ms)
            .unwrap_or(std::cmp::Ordering::Equal)
    }) else {
        return (
            Vec::new(),
            Some(format!(
                "no subscription's discovery could be bounded ({unverified} unverified)"
            )),
        );
    };
    let longest = worst.bound_ms.unwrap_or_default();
    let who = format!(
        "{} on {}",
        worst.node.as_deref().unwrap_or(&worst.member),
        worst.topic
    );
    let summary = format!(
        "discovery took at most {longest:.0} ms ({who}), over {} subscription(s), {unverified} \
         unverified",
        bounded.len()
    );
    let diags = match allowance_ms {
        Some(a) if longest > a => vec![Diagnostic {
            rule_id: "discovery-allowance-short".into(),
            severity: Severity::Warning,
            message: format!(
                "the platform file's discovery allowance is {a:.0} ms, and in {} a subscription \
                 was matched as late as {longest:.0} ms after both ends existed ({who}; an upper \
                 bound). A first interval that long is not covered: raise `discovery: {{ \
                 allowance }}` to at least {longest:.0} ms, or measure again",
                run.display()
            ),
            path: "discovery.allowance".into(),
            span: None,
        }],
        None => vec![Diagnostic {
            rule_id: "discovery-allowance-unstated".into(),
            severity: Severity::Info,
            message: format!(
                "the platform file states no discovery allowance, and in {} discovery took up \
                 to {longest:.0} ms ({who}; an upper bound): a first interval counts from the \
                 subscription's creation with nothing added",
                run.display()
            ),
            path: "discovery.allowance".into(),
            span: None,
        }],
        _ => Vec::new(),
    };
    (diags, Some(summary))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(rows: &str) -> tempfile::TempDir {
        let dir = tempfile::tempdir().unwrap();
        std::fs::create_dir_all(dir.path().join("interception")).unwrap();
        std::fs::write(
            dir.path().join("interception/discovery.json"),
            format!("{{\"format\":1,\"subscriptions\":[{rows}]}}"),
        )
        .unwrap();
        dir
    }

    const ROWS: &str = r#"{"member":"m","node":"/viewer","topic":"/t","bound_ms":180.0},
        {"member":"m","node":null,"topic":"/u","bound_ms":null,"unverified":"x"}"#;

    fn rules(d: &[Diagnostic]) -> Vec<&str> {
        d.iter().map(|d| d.rule_id.as_str()).collect()
    }

    #[test]
    fn an_allowance_shorter_than_the_run_took_is_named() {
        let dir = run(ROWS);
        let (d, summary) = check_against(Some(100.0), dir.path());
        assert_eq!(rules(&d), ["discovery-allowance-short"]);
        assert!(
            d[0].message.contains("as late as 180 ms"),
            "{}",
            d[0].message
        );
        assert!(summary.unwrap().contains("1 unverified"));
        // Negative control: an allowance that covers it.
        assert!(check_against(Some(200.0), dir.path()).0.is_empty());
        // None stated: said, as an info.
        assert_eq!(
            rules(&check_against(None, dir.path()).0),
            ["discovery-allowance-unstated"]
        );
        // A run that recorded no bounds says nothing.
        let empty = tempfile::tempdir().unwrap();
        let (d, summary) = check_against(Some(1.0), empty.path());
        assert!(d.is_empty() && summary.is_none());
    }
}
