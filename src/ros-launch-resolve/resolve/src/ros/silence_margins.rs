//! How close a recorded run came to each subscriber's silence bound
//! (issue #0097, GitHub #25).
//!
//! A subscriber that states a QoS `deadline`, a QoS `lease_duration` or a
//! `max_outage` (rlm v0.3.48, `max_age` before) trips when its input goes
//! quiet for longer. Before a detector is relied on, a run under load
//! should show it would not have tripped falsely, and by how much.
//! `interception/events.jsonl` holds every take with `CLOCK_MONOTONIC`, so
//! for each such subscriber this measures:
//!
//! - the gap between consecutive takes (what a `deadline` or a lease
//!   watches at the reader), its maximum and 99.9th percentile; and
//! - the longest outage (what `max_outage` bounds): the interval between
//!   consecutive ON-TIME takes, a take being on time when its publish to
//!   take is within the subscriber's `max_latency` (contract-semantics.md
//!   4.3). A take whose publish the run did not record, or of a subscriber
//!   with no `max_latency`, counts as on time, and the count of the first
//!   kind is reported, since the outage is then a lower bound.
//!
//! Three details keep the numbers honest. A take of a stamp the process
//! already took is the same message reaching a second subscription and is
//! not an arrival, or two subscriptions would halve every gap. Recording
//! switched off and on again appends to the same file and re-emits each
//! topic's name before its first message in the new segment, so a repeated
//! name restarts that topic's gaps rather than reading the pause as
//! silence. And a node is named by its process's ring, so a composable
//! node's takes are recorded under its container and do not match it.

use std::{
    collections::{BTreeMap, HashMap, HashSet},
    path::Path,
};

use ros_launch_manifest_check::{Diagnostic, Severity};
use ros_launch_manifest_types::OptBound;

/// The default `--silence-margin`: warn when less than this share of a
/// bound was left at the run's worst.
pub const DEFAULT_MARGIN_PCT: f64 = 20.0;

/// One subscriber with at least one silence bound.
#[derive(Debug, Clone, PartialEq)]
pub struct Watched {
    pub topic: String,
    /// The subscriber's node FQN, as the record names the taking process.
    pub node: String,
    /// The endpoint name in the contract (`sub.<ep>`).
    pub endpoint: String,
    pub deadline_ms: Option<f64>,
    pub lease_ms: Option<f64>,
    pub max_outage_ms: Option<f64>,
    /// Not a silence bound: what makes a take on time for `max_outage`.
    pub max_latency_ms: Option<f64>,
}

impl Watched {
    /// Each declared bound: (key, ms, judged on the outage rather than the
    /// gap).
    fn bounds(&self) -> Vec<(&'static str, f64, bool)> {
        [
            ("qos.deadline", self.deadline_ms, false),
            ("qos.lease_duration", self.lease_ms, false),
            ("max_outage", self.max_outage_ms, true),
        ]
        .into_iter()
        .filter_map(|(k, v, outage)| v.map(|v| (k, v, outage)))
        .collect()
    }
}

/// What a run showed for one subscriber.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Arrivals {
    /// Arrivals (distinct messages taken).
    pub takes: usize,
    /// Gaps between consecutive arrivals within a segment, ms.
    pub gaps_ms: Vec<f64>,
    /// When the largest gap ended, ms after the subscriber's first take.
    pub worst_gap_at_ms: Option<f64>,
    /// Intervals between consecutive on-time takes within a segment, ms.
    pub outages_ms: Vec<f64>,
    /// Takes later than the subscriber's `max_latency` (not on time).
    pub late_takes: usize,
    /// Takes whose publish the run did not record, read as on time.
    pub latency_unknown: usize,
}

impl Arrivals {
    pub fn max_gap(&self) -> Option<f64> {
        self.gaps_ms.iter().copied().reduce(f64::max)
    }
    pub fn max_outage(&self) -> Option<f64> {
        self.outages_ms.iter().copied().reduce(f64::max)
    }
    /// The nearest-rank 99.9th percentile gap.
    pub fn p999_gap(&self) -> Option<f64> {
        percentile(&self.gaps_ms, 99.9)
    }
}

fn percentile(v: &[f64], p: f64) -> Option<f64> {
    if v.is_empty() {
        return None;
    }
    let mut s = v.to_vec();
    s.sort_by(f64::total_cmp);
    // Less a hair: 0.999 x 2000 is 1998.0000000000002 in binary.
    let rank = ((p / 100.0) * s.len() as f64 - 1e-9).ceil() as usize;
    Some(s[rank.clamp(1, s.len()) - 1])
}

/// One take: topic hash, recording segment, take time (ns), stamp.
type Take = (u64, u32, u64, u64);
/// Each watched subscriber's arrivals in `events` (the `events.jsonl` text),
/// keyed by `(topic, node)`. A subscriber with no take is present and empty.
pub fn observe(events: &str, watched: &[Watched]) -> BTreeMap<(String, String), Arrivals> {
    let mut out: BTreeMap<(String, String), Arrivals> = watched
        .iter()
        .map(|w| ((w.topic.clone(), w.node.clone()), Arrivals::default()))
        .collect();
    let latency: HashMap<(String, String), f64> = watched
        .iter()
        .filter_map(|w| Some(((w.topic.clone(), w.node.clone()), w.max_latency_ms?)))
        .collect();
    let mut topics: HashMap<u64, String> = HashMap::new();
    // (topic hash, stamp) -> earliest publish, ns
    let mut published: HashMap<(u64, u64), u64> = HashMap::new();
    // (topic hash, node) -> stamps taken in this segment
    let mut taken: HashMap<(u64, String), HashSet<u64>> = HashMap::new();
    // topic hash -> recording segment, so a re-emitted name starts afresh
    let mut segment: HashMap<u64, u32> = HashMap::new();
    // Takes are judged once the whole file is read: rings drain in turn, so
    // a publish is often recorded after its take.
    // key -> (topic hash, segment, take ns, stamp), in file order
    let mut takes: BTreeMap<(String, String), Vec<Take>> = BTreeMap::new();
    for line in events.lines() {
        let Ok(v) = serde_json::from_str::<serde_json::Value>(line) else {
            continue;
        };
        // Tagged by `r` (play_launch's `interception::measure::Record`): an
        // event's own `t` is its time, so the tag decides what a line is.
        let e = match v["r"].as_str() {
            Some("t") => {
                if let (Some(h), Some(n)) = (v["h"].as_u64(), v["n"].as_str())
                    && topics.insert(h, n.to_string()).is_some()
                {
                    // A new recording segment: its gaps start afresh.
                    *segment.entry(h).or_default() += 1;
                    taken.retain(|(th, _), _| *th != h);
                }
                continue;
            }
            Some("e") => &v,
            _ => continue,
        };
        let (Some(h), Some(t), Some(d)) = (e["h"].as_u64(), e["t"].as_u64(), e["d"].as_str())
        else {
            continue;
        };
        let (s, ns) = (e["s"].as_i64().unwrap_or(0), e["ns"].as_u64().unwrap_or(0));
        let stamp = if s == 0 && ns == 0 {
            0
        } else {
            ((s as u32 as u64) << 32) | (ns & 0xffff_ffff)
        };
        match d {
            "pub" if stamp != 0 => {
                published
                    .entry((h, stamp))
                    .and_modify(|p| *p = (*p).min(t))
                    .or_insert(t);
            }
            "take" => {
                let Some(topic) = topics.get(&h) else {
                    continue;
                };
                let node = e["n"].as_str().unwrap_or("").to_string();
                let key = (topic.clone(), node.clone());
                if !out.contains_key(&key) {
                    continue;
                }
                if stamp != 0 && !taken.entry((h, node)).or_default().insert(stamp) {
                    continue; // a second subscription's take of one message
                }
                let seg = segment.get(&h).copied().unwrap_or(0);
                takes.entry(key).or_default().push((h, seg, t, stamp));
            }
            _ => {}
        }
    }
    for (key, list) in takes {
        let arr = out.get_mut(&key).expect("keyed above");
        let bound_ns = latency.get(&key).map(|ms| ms * 1e6);
        // (previous take ns, first take ns, last on-time take ns) per segment
        let mut prev: Option<(u32, u64, u64, Option<u64>)> = None;
        for (h, seg, t, stamp) in list {
            arr.takes += 1;
            let publish = (stamp != 0)
                .then(|| published.get(&(h, stamp)))
                .flatten()
                .filter(|p| **p <= t);
            let on_time = match (bound_ns, publish) {
                (None, _) => true,
                (Some(_), None) => {
                    arr.latency_unknown += 1;
                    true
                }
                (Some(b), Some(p)) => (t - p) as f64 <= b,
            };
            if !on_time {
                arr.late_takes += 1;
            }
            match prev {
                Some((pseg, prev_t, first, last_on)) if pseg == seg && t >= prev_t => {
                    let gap_ms = (t - prev_t) as f64 / 1e6;
                    if arr.max_gap().is_none_or(|m| gap_ms > m) {
                        arr.worst_gap_at_ms = Some((t - first) as f64 / 1e6);
                    }
                    arr.gaps_ms.push(gap_ms);
                    let last_on = match (on_time, last_on) {
                        (true, Some(l)) => {
                            arr.outages_ms.push((t - l) as f64 / 1e6);
                            Some(t)
                        }
                        (true, None) => Some(t),
                        (false, l) => l,
                    };
                    prev = Some((seg, t, first, last_on));
                }
                // Out of order within a ring: not an arrival gap.
                Some((pseg, ..)) if pseg == seg => {}
                _ => prev = Some((seg, t, t, on_time.then_some(t))),
            }
        }
    }
    out
}

/// Every contracted subscriber that states a silence bound, from the index.
pub fn watched(index: &super::manifest_loader::ManifestIndex) -> Vec<Watched> {
    use ros_launch_manifest_types::QosDecl;
    let ms = |d: Option<ros_launch_manifest_types::duration::Duration>| {
        d.map(|d| d.as_millis_f64()).filter(|v| *v > 0.0)
    };
    // (node FQN, endpoint) -> props
    let mut subs: HashMap<(String, String), &ros_launch_manifest_types::EndpointProps> =
        HashMap::new();
    for m in index.manifests.values() {
        for (node, decl) in &m.manifest.nodes {
            let fqn = super::manifest_loader::resolve_node_fqn(index, m.scope_id, &m.ns, node);
            for (ep, props) in &decl.subscribers {
                subs.insert((fqn.clone(), ep.clone()), props);
            }
        }
    }
    let mut out = Vec::new();
    for (topic, t) in &index.topics {
        for r in &t.subscribers {
            let Some((node, ep)) = r.rsplit_once('/') else {
                continue;
            };
            let Some(props) = subs.get(&(node.to_string(), ep.to_string())) else {
                continue;
            };
            let qos = QosDecl::effective(t.qos.as_ref(), props.qos.as_ref());
            let w = Watched {
                topic: topic.clone(),
                node: node.to_string(),
                endpoint: ep.to_string(),
                deadline_ms: ms(qos.deadline),
                lease_ms: ms(qos.lease_duration),
                max_outage_ms: ms(props.max_outage.duration()),
                max_latency_ms: ms(props.max_latency.duration()),
            };
            if !w.bounds().is_empty() && !out.contains(&w) {
                out.push(w);
            }
        }
    }
    out
}

/// The report lines and diagnostics for `watched` against `events`.
/// `margin_pct` is the share of a bound that must be left at the worst.
pub fn judge(
    events: &str,
    source: &Path,
    watched: &[Watched],
    margin_pct: f64,
) -> (Vec<Diagnostic>, Vec<String>) {
    let obs = observe(events, watched);
    let mut diags = Vec::new();
    let mut lines = Vec::new();
    for w in watched {
        let at = format!("nodes.{}.sub.{}", w.node, w.endpoint);
        let a = &obs[&(w.topic.clone(), w.node.clone())];
        let (Some(max_gap), Some(p999)) = (a.max_gap(), a.p999_gap()) else {
            lines.push(format!(
                "{} into {}: {} take(s), no gap measured",
                w.topic, w.node, a.takes
            ));
            diags.push(diag(
                "silence-unmeasured",
                Severity::Warning,
                at,
                format!(
                    "{} into {}: {} in {} -- a composable node's takes are recorded under \
                     its container, and a subscriber off this host takes nothing the record \
                     sees",
                    w.topic,
                    w.node,
                    if a.takes == 0 {
                        "no take".to_string()
                    } else {
                        "one take, so no gap".to_string()
                    },
                    source.display()
                ),
            ));
            continue;
        };
        let max_outage = a.max_outage().unwrap_or(max_gap);
        let mut line = format!(
            "{} into {}: {} take(s), max gap {max_gap:.2}ms ({:.2}s in), p99.9 gap {p999:.2}ms",
            w.topic,
            w.node,
            a.takes,
            a.worst_gap_at_ms.unwrap_or(0.0) / 1e3
        );
        for (key, bound, on_outage) in w.bounds() {
            let (worst, what) = if on_outage {
                let mut note = String::new();
                if a.late_takes > 0 {
                    note.push_str(&format!(
                        ", {} take(s) later than max_latency not counted as on time",
                        a.late_takes
                    ));
                }
                if a.latency_unknown > 0 {
                    note.push_str(
                        " (a lower bound: some publishes were not recorded, so their takes \
                         count as on time)",
                    );
                }
                (max_outage, format!("outage {max_outage:.2}ms{note}"))
            } else {
                (max_gap, format!("gap {max_gap:.2}ms"))
            };
            let margin = bound - worst;
            let pct = margin / bound * 100.0;
            line.push_str(&format!(
                "; {key} {bound:.2}ms, margin {margin:.2}ms ({pct:.0}%)"
            ));
            if worst > bound {
                diags.push(diag(
                    "silence-exceeded",
                    Severity::Warning,
                    format!("{at}.{key}"),
                    format!(
                        "{} into {}: the run's worst {what} is past its {key} {bound:.2}ms in \
                         {}, so the detector would have tripped; on a run with no fault \
                         injected that is a false trip",
                        w.topic,
                        w.node,
                        source.display()
                    ),
                ));
            } else if pct < margin_pct {
                diags.push(diag(
                    "silence-margin",
                    Severity::Warning,
                    format!("{at}.{key}"),
                    format!(
                        "{} into {}: the run's worst {what} leaves {margin:.2}ms ({pct:.0}%) \
                         of its {key} {bound:.2}ms, under the {margin_pct:.0}% asked for \
                         (`--silence-margin`)",
                        w.topic, w.node
                    ),
                ));
            }
        }
        lines.push(line);
    }
    (diags, lines)
}

fn diag(rule: &str, severity: Severity, path: String, message: String) -> Diagnostic {
    Diagnostic {
        rule_id: rule.to_string(),
        severity,
        message,
        path,
        span: None,
    }
}

/// `check --against <run>` for silence bounds. Returns the diagnostics and
/// the report lines (empty when no subscriber states a bound).
pub fn check_against(
    index: &super::manifest_loader::ManifestIndex,
    run: &Path,
    margin_pct: f64,
) -> (Vec<Diagnostic>, Vec<String>) {
    let watched = watched(index);
    if watched.is_empty() {
        return (Vec::new(), Vec::new());
    }
    let Some(path) = super::link_samples::events_path(run) else {
        return (
            vec![diag(
                "silence-unmeasured",
                Severity::Warning,
                String::new(),
                format!(
                    "{} subscriber(s) state a silence bound, and {} recorded no events.jsonl \
                     (record with `--record-events` and interception on)",
                    watched.len(),
                    run.display()
                ),
            )],
            vec![format!("no events.jsonl under {}", run.display())],
        );
    };
    let body = std::fs::read_to_string(&path).unwrap_or_default();
    judge(&body, &path, &watched, margin_pct)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn w(max_outage: Option<f64>) -> Watched {
        wl(max_outage, None)
    }

    fn wl(max_outage: Option<f64>, max_latency: Option<f64>) -> Watched {
        Watched {
            topic: "/hb".into(),
            node: "/island".into(),
            endpoint: "hb".into(),
            deadline_ms: Some(30.0),
            lease_ms: None,
            max_outage_ms: max_outage,
            max_latency_ms: max_latency,
        }
    }

    fn ev(n: &str, d: &str, s: i64, t_ms: f64) -> String {
        format!(
            "{{\"r\":\"e\",\"n\":\"{n}\",\"d\":\"{d}\",\"h\":7,\"s\":{s},\"ns\":0,\"t\":{},\"c\":0,\"tid\":1}}\n",
            (t_ms * 1e6) as u64
        )
    }

    const NAME: &str = "{\"r\":\"t\",\"h\":7,\"n\":\"/hb\"}\n";

    /// Gaps are between arrivals; a second subscription's take of a stamp
    /// already taken is not one. With no `max_latency` every take is on
    /// time, so the outages are the gaps.
    #[test]
    fn gaps_and_outages_from_the_takes() {
        let mut run = NAME.to_string();
        run += &ev("/island", "take", 1, 1002.0);
        run += &ev("/hpc", "pub", 1, 1000.0); // recorded after its take
        run += &ev("/island", "take", 1, 1003.0); // second subscription
        run += &ev("/hpc", "pub", 2, 1010.0);
        run += &ev("/island", "take", 2, 1012.0);
        run += &ev("/island", "take", 3, 1037.0); // publish not recorded
        let a = &observe(&run, &[w(Some(40.0))])[&("/hb".into(), "/island".into())];
        assert_eq!(a.takes, 3);
        assert_eq!(a.gaps_ms, vec![10.0, 25.0]);
        assert_eq!(a.outages_ms, vec![10.0, 25.0]);
        assert_eq!((a.late_takes, a.latency_unknown), (0, 0));
        assert_eq!(a.max_gap(), Some(25.0));
        assert_eq!(a.worst_gap_at_ms, Some(35.0));
    }

    /// A take later than `max_latency` is not on time, so the outage runs
    /// from the last on-time take across it (contract-semantics.md 4.3); a
    /// take whose publish was not recorded counts as on time and is noted.
    #[test]
    fn a_late_take_extends_the_outage() {
        let mut run = NAME.to_string();
        run += &ev("/hpc", "pub", 1, 1000.0);
        run += &ev("/island", "take", 1, 1002.0); // 2 ms: on time
        run += &ev("/hpc", "pub", 2, 1010.0);
        run += &ev("/island", "take", 2, 1020.0); // 10 ms: late
        run += &ev("/hpc", "pub", 3, 1028.0);
        run += &ev("/island", "take", 3, 1030.0); // 2 ms: on time
        run += &ev("/island", "take", 4, 1040.0); // publish not recorded
        let a = &observe(&run, &[wl(Some(40.0), Some(5.0))])[&("/hb".into(), "/island".into())];
        assert_eq!(a.gaps_ms, vec![18.0, 10.0, 10.0]);
        assert_eq!(a.outages_ms, vec![28.0, 10.0]);
        assert_eq!((a.late_takes, a.latency_unknown), (1, 1));
    }

    /// A repeated topic name opens a new recording segment, and the pause
    /// between segments is not a gap.
    #[test]
    fn a_new_segment_restarts_the_gaps() {
        let mut run = NAME.to_string();
        run += &ev("/island", "take", 1, 1000.0);
        run += &ev("/island", "take", 2, 1010.0);
        run += NAME;
        run += &ev("/island", "take", 3, 9000.0);
        run += &ev("/island", "take", 4, 9010.0);
        let a = &observe(&run, &[w(None)])[&("/hb".into(), "/island".into())];
        assert_eq!(a.gaps_ms, vec![10.0, 10.0]);
    }

    #[test]
    fn the_percentile_is_nearest_rank() {
        let v: Vec<f64> = (1..=2000).map(f64::from).collect();
        assert_eq!(percentile(&v, 99.9), Some(1998.0));
        assert_eq!(percentile(&[5.0], 99.9), Some(5.0));
    }

    /// Past the bound is `silence-exceeded`; inside it with less than the
    /// margin left is `silence-margin`; a comfortable margin is quiet.
    #[test]
    fn each_bound_is_judged_with_its_margin() {
        let mut run = NAME.to_string();
        for (i, t) in [0.0, 10.0, 36.0, 46.0].iter().enumerate() {
            run += &ev("/hpc", "pub", i as i64 + 1, 1000.0 + t);
            run += &ev("/island", "take", i as i64 + 1, 1001.0 + t);
        }
        // gap 26 vs deadline 30: 13% left, under 20%. Outage 26 vs 100: fine.
        let (d, lines) = judge(&run, Path::new("e"), &[w(Some(100.0))], 20.0);
        assert_eq!(d.len(), 1, "{d:?}");
        assert_eq!(d[0].rule_id, "silence-margin");
        assert_eq!(d[0].path, "nodes./island.sub.hb.qos.deadline");
        assert!(
            lines[0].contains("max gap 26.00ms")
                && lines[0].contains("qos.deadline 30.00ms, margin 4.00ms (13%)")
                && lines[0].contains("max_outage 100.00ms, margin 74.00ms (74%)"),
            "{lines:?}"
        );
        // Outage 26 past a 25 ms max_outage.
        let (d, _) = judge(&run, Path::new("e"), &[w(Some(25.0))], 10.0);
        let rules: Vec<_> = d.iter().map(|d| d.rule_id.as_str()).collect();
        assert_eq!(rules, vec!["silence-exceeded"], "{d:?}");
        assert!(d[0].message.contains("outage 26.00ms"), "{}", d[0].message);
    }

    #[test]
    fn a_subscriber_with_no_take_is_unmeasured() {
        let (d, _) = judge(NAME, Path::new("e"), &[w(None)], 20.0);
        assert_eq!(d.len(), 1);
        assert_eq!(d[0].rule_id, "silence-unmeasured");
    }
}
