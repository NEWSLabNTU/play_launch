//! The platform file's `discovery: { allowance }` against a recorded run
//! (#264, ledger row P12).
//!
//! play_launch writes `interception/discovery.json` at the end of a run: per
//! volatile subscription, an upper bound on how long discovery took (its
//! first sample's publish, or its first take less the observed publish
//! period, counted from when both ends existed). An allowance shorter than
//! An upper bound is loose wherever a publisher was slow to send, so it is
//! never evidence the allowance is short: only a lower bound is (a sample the
//! subscription missed, sent after both ends existed, before one it took),
//! as `discovery-allowance-short`. An upper bound past the allowance with no
//! such evidence is `discovery-allowance-unverified` (info).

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
    #[serde(default)]
    lower_ms: Option<f64>,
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
    let lowest_late = bounded
        .iter()
        .filter_map(|r| Some((r.lower_ms?, *r)))
        .max_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    let name = |r: &Row| format!("{} on {}", r.node.as_deref().unwrap_or(&r.member), r.topic);
    let diags = match allowance_ms {
        Some(a) => match lowest_late {
            Some((lower, r)) if lower > a => vec![Diagnostic {
                rule_id: "discovery-allowance-short".into(),
                severity: Severity::Warning,
                message: format!(
                    "the platform file's discovery allowance is {a:.0} ms, and in {} {} missed \
                     a sample sent {lower:.0} ms after both ends existed and took a later one: \
                     it matched at least that late, so its first interval is not covered. Raise \
                     `discovery: {{ allowance }}` to at least {lower:.0} ms",
                    run.display(),
                    name(r)
                ),
                path: "discovery.allowance".into(),
                span: None,
            }],
            _ if longest > a => vec![Diagnostic {
                rule_id: "discovery-allowance-unverified".into(),
                severity: Severity::Info,
                message: format!(
                    "the platform file's discovery allowance is {a:.0} ms, and in {} a \
                     subscription took its first sample up to {longest:.0} ms after both ends \
                     existed ({who}). That is an upper bound, which a publisher slow to send \
                     gives as well, and no missed sample shows the match was late: not evidence \
                     that the allowance is short",
                    run.display()
                ),
                path: "discovery.allowance".into(),
                span: None,
            }],
            _ => Vec::new(),
        },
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
    const LATE: &str =
        r#"{"member":"m","node":"/viewer","topic":"/t","bound_ms":700.0,"lower_ms":600.0}"#;

    fn rules(d: &[Diagnostic]) -> Vec<&str> {
        d.iter().map(|d| d.rule_id.as_str()).collect()
    }

    #[test]
    fn only_a_lower_bound_shows_an_allowance_is_short() {
        // An upper bound past the allowance: unverified, an info.
        let dir = run(ROWS);
        let (d, summary) = check_against(Some(100.0), dir.path());
        assert_eq!(rules(&d), ["discovery-allowance-unverified"]);
        assert!(summary.unwrap().contains("1 unverified"));
        // A lower bound past it: short.
        let late = run(LATE);
        let d = check_against(Some(500.0), late.path()).0;
        assert_eq!(rules(&d), ["discovery-allowance-short"]);
        assert!(
            d[0].message.contains("at least that late"),
            "{}",
            d[0].message
        );
        // Negative controls: an allowance past the lower bound is not short
        // (its upper bound is still unverified), and one past both is clean.
        assert_eq!(
            rules(&check_against(Some(650.0), late.path()).0),
            ["discovery-allowance-unverified"]
        );
        assert!(check_against(Some(800.0), late.path()).0.is_empty());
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
