//! How long discovery took on this run, as an upper bound per subscription
//! (#264, ledger row P12).
//!
//! The platform file's `discovery: { allowance }` widens a subscription's
//! first outage interval; this checks it against the run. Humble's rcl has no
//! matched event, and the interceptor sees rcl, not the middleware's
//! listener, so the match itself is never seen. What is seen bounds it from
//! above, counted from the moment both ends exist (the later of the
//! subscription's init and the first init of a publisher of its topic):
//!
//! - the publish of the earliest sample the subscription took, matched by
//!   stamp: on a volatile subscription that sample could be delivered only
//!   once the two were matched, so the match came before its publish;
//! - else the first take, less the topic's publish period as the run
//!   observed it (the wait for a publish), which still holds one transport;
//! - else nothing: unverified, never a constant.
//!
//! A `transient_local` subscription is left out: it is handed samples
//! published before it matched. None of these is the discovery time.

use super::endpoint_stats::{Direction, Endpoint, EndpointTracker};
use serde::Serialize;
use std::collections::HashMap;

/// How a bound was obtained.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum How {
    /// The publish of the earliest sample taken.
    FirstSamplePublish,
    /// The first take, less the observed publish period.
    FirstTakeLessPeriod,
}

/// One subscription's bound.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct DiscoveryBound {
    /// Model key of the process.
    pub member: String,
    pub node: Option<String>,
    pub topic: String,
    /// From the later init to the bounding event, ms; `None`: unverified.
    pub bound_ms: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub how: Option<How>,
    /// The observed publish period taken out, ms.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub period_ms: Option<f64>,
    /// Why there is no bound.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unverified: Option<&'static str>,
}

const MS: f64 = 1e6;

/// A bound for each volatile subscription that took a message from a topic
/// a publisher of this run was created for.
pub(crate) fn bounds(
    t: &EndpointTracker,
    topic_names: &HashMap<u64, String>,
) -> Vec<DiscoveryBound> {
    let all: Vec<&Endpoint> = t.live.values().chain(t.retired.iter()).collect();
    let mut first_pub: HashMap<u64, u64> = HashMap::new();
    let mut period: HashMap<u64, u64> = HashMap::new();
    for e in all.iter().filter(|e| e.direction == Direction::Pub) {
        if !e.seen_without_init {
            let at = first_pub.entry(e.topic_hash).or_insert(e.created_ns);
            *at = (*at).min(e.created_ns);
        }
        if e.messages >= 2 && e.last_message_ns > e.first_message_ns {
            let p = (e.last_message_ns - e.first_message_ns) / (e.messages - 1);
            let at = period.entry(e.topic_hash).or_insert(p);
            *at = (*at).min(p);
        }
    }
    let mut out = Vec::new();
    for s in all.iter().filter(|e| e.direction == Direction::Sub) {
        if s.seen_without_init
            || s.messages == 0
            || s.qos.as_ref().is_some_and(|q| q.transient_local())
        {
            continue;
        }
        let Some(&pub_init) = first_pub.get(&s.topic_hash) else {
            continue;
        };
        let since = s.created_ns.max(pub_init);
        let topic = topic_names
            .get(&s.topic_hash)
            .cloned()
            .unwrap_or_else(|| format!("{:016x}", s.topic_hash));
        let node = s.node_hash.and_then(|h| t.node_names.get(&h).cloned());
        let mut row = DiscoveryBound {
            member: s.member.clone(),
            node,
            topic,
            bound_ms: None,
            how: None,
            period_ms: None,
            unverified: None,
        };
        if let Some(p) = s.latency.as_ref().and_then(|l| l.earliest_publish_ns) {
            row.bound_ms = Some(p.saturating_sub(since) as f64 / MS);
            row.how = Some(How::FirstSamplePublish);
        } else if let Some(&p) = period.get(&s.topic_hash) {
            row.bound_ms =
                Some(s.first_message_ns.saturating_sub(since).saturating_sub(p) as f64 / MS);
            row.how = Some(How::FirstTakeLessPeriod);
            row.period_ms = Some(p as f64 / MS);
        } else {
            row.unverified = Some(
                "no sample it took was matched to its publish, and the topic's publish period \
                 was not observed",
            );
        }
        out.push(row);
    }
    out.sort_by(|a, b| {
        b.bound_ms
            .partial_cmp(&a.bound_ms)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    out
}

/// The file `check --against` reads.
pub const FILE_NAME: &str = "discovery.json";

#[derive(Debug, Serialize)]
struct File<'a> {
    format: u32,
    subscriptions: &'a [DiscoveryBound],
}

pub(crate) fn write(
    interception_dir: &std::path::Path,
    rows: &[DiscoveryBound],
) -> eyre::Result<()> {
    std::fs::write(
        interception_dir.join(FILE_NAME),
        serde_json::to_string_pretty(&File {
            format: 1,
            subscriptions: rows,
        })?,
    )?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::interception::{EventKind, InterceptionEvent};

    const TOPIC: u64 = 0x10;
    const MS_NS: u64 = 1_000_000;

    fn ev(kind: EventKind, handle: u64, t_ms: u64, stamp: u32) -> InterceptionEvent {
        InterceptionEvent {
            kind,
            _pad: [0; 3],
            topic_hash: TOPIC,
            stamp_sec: if stamp == 0 { 0 } else { 1 },
            stamp_nanosec: stamp,
            handle,
            monotonic_ns: t_ms * MS_NS,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }

    fn names() -> HashMap<u64, String> {
        HashMap::from([(TOPIC, "/t".to_string())])
    }

    /// A publisher from 0 ms, a subscription created at 100 ms.
    fn tracker(transient_local: bool) -> EndpointTracker {
        let mut t = EndpointTracker::default();
        t.observe(0, "pub", &ev(EventKind::PublisherInit, 0xA, 0, 0));
        if transient_local {
            let mut q = ev(EventKind::EndpointQos, 0xB, 100, 0);
            q._pad = [1, 1, 1];
            t.observe(1, "sub", &q);
        }
        t.observe(1, "sub", &ev(EventKind::SubscriptionInit, 0xB, 100, 0));
        t
    }

    #[test]
    fn a_volatile_subscription_is_bounded_by_its_first_sample_s_publish() {
        let mut t = tracker(false);
        t.observe(0, "pub", &ev(EventKind::Publish, 0xA, 50, 1));
        t.observe(0, "pub", &ev(EventKind::Publish, 0xA, 300, 2));
        t.observe(1, "sub", &ev(EventKind::Take, 0xB, 301, 2));
        let b = bounds(&t, &names());
        assert_eq!(b.len(), 1);
        assert_eq!(b[0].how, Some(How::FirstSamplePublish));
        assert_eq!(b[0].bound_ms, Some(200.0));

        let slow = crate::health::discovery::discovery_slow_conditions;
        assert_eq!(slow(&b, Some(150.0))[0].key, "discovery_slow");
        // Negative controls: an allowance that covers it, and none stated.
        assert!(slow(&b, Some(250.0)).is_empty());
        assert!(slow(&b, None).is_empty());
    }

    #[test]
    fn without_a_stamp_the_first_take_less_the_period_bounds_it_and_else_nothing_does() {
        let mut t = tracker(false);
        for at in [200, 300, 400] {
            t.observe(0, "pub", &ev(EventKind::Publish, 0xA, at, 0));
        }
        t.observe(1, "sub", &ev(EventKind::Take, 0xB, 350, 0));
        let b = bounds(&t, &names());
        assert_eq!(b[0].how, Some(How::FirstTakeLessPeriod));
        // 350 - 100 - 100.
        assert_eq!((b[0].bound_ms, b[0].period_ms), (Some(150.0), Some(100.0)));

        // One publish: no period, so unverified, never a constant.
        let mut t = tracker(false);
        t.observe(0, "pub", &ev(EventKind::Publish, 0xA, 200, 0));
        t.observe(1, "sub", &ev(EventKind::Take, 0xB, 210, 0));
        let b = bounds(&t, &names());
        assert_eq!(b[0].bound_ms, None);
        assert!(b[0].unverified.is_some());
    }

    #[test]
    fn a_transient_local_subscription_is_left_out() {
        let mut t = tracker(true);
        t.observe(0, "pub", &ev(EventKind::Publish, 0xA, 50, 1));
        t.observe(1, "sub", &ev(EventKind::Take, 0xB, 101, 1));
        assert!(bounds(&t, &names()).is_empty());
    }
}
