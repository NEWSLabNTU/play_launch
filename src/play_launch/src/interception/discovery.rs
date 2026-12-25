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
//! published before it matched. None of these is the discovery time, and an
//! upper bound is loose wherever the publisher was slow to send, so it is
//! never evidence that the allowance is short. That needs a lower bound: a
//! publish, by the publisher of the first sample taken and after both ends
//! existed, that a reliable subscription did not take though it took a later
//! one, while its history could hold every publish from that one through the
//! one it took (keep_all, or a keep_last depth above their number; a history
//! not known counts as holding none). Then the match came after that publish;
//! otherwise a late first spin may have found it overwritten.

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
    /// An upper bound, and a loose one where the publisher was slow to send
    /// (an event-driven topic): never evidence the allowance is short.
    pub bound_ms: Option<f64>,
    /// A lower bound, ms, where one is shown: the latest publish, by the
    /// publisher of the first sample taken, that this reliable subscription
    /// did not take although a later one it did. The match came after it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lower_ms: Option<f64>,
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
        let mut since = s.created_ns.max(pub_init);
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
            lower_ms: None,
            how: None,
            period_ms: None,
            unverified: None,
        };
        if let Some(p) = s.latency.as_ref().and_then(|l| l.earliest_publish_ns) {
            let early = t
                .early_publishes
                .get(&s.topic_hash)
                .map_or(&[][..], Vec::as_slice);
            // The publisher of the first sample taken: counted from its init.
            let first = early.iter().find(|e| e.ns == p);
            if let Some(f) = first {
                since = s.created_ns.max(f.publisher_created_ns);
            }
            row.bound_ms = Some(p.saturating_sub(since) as f64 / MS);
            row.how = Some(How::FirstSamplePublish);
            // A publish of that publisher, after both existed, that it did
            // not take: on a reliable subscription whose every take was
            // matched by stamp, only an unmatched pair explains it.
            let all_matched = s
                .latency
                .as_ref()
                .is_some_and(|l| l.matched == l.stamped_takes && l.stamped_takes == s.messages);
            if let Some(f) = first
                && all_matched
                && s.qos.as_ref().is_some_and(|q| q.reliable())
            {
                // A keep_last(N) history overwrites the oldest of more than N
                // samples before a late first spin takes any: that missed
                // publish says nothing of discovery. It counts only where
                // the history held every publish from it through the first
                // sample taken (keep_all, or a depth above their number).
                let holds = s.qos.as_ref().and_then(|q| q.history_holds());
                let fitted = |e: &super::endpoint_stats::EarlyPublish| {
                    holds.is_none_or(|depth| {
                        let since_then = early.iter().filter(|o| o.ns >= e.ns && o.ns <= p).count();
                        depth as usize > since_then
                    })
                };
                row.lower_ms = early
                    .iter()
                    .filter(|e| e.publisher == f.publisher && e.ns > since && e.ns < p)
                    .filter(|e| fitted(e))
                    .map(|e| (e.ns - since) as f64 / MS)
                    .fold(None, |m: Option<f64>, x| Some(m.map_or(x, |m| m.max(x))));
            }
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

    thread_local! {
        /// The keep_last depth `tracker_qos` sends (EndpointQos carries it in
        /// `stamp_sec`).
        static DEPTH: std::cell::Cell<i32> = const { std::cell::Cell::new(10) };
    }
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

    /// A publisher from 0 ms, a subscription created at 100 ms with QoS
    /// `[reliability, durability, history]` (1 reliable / transient_local,
    /// 2 best effort / volatile), or none sent.
    fn tracker_qos(qos: Option<[u8; 3]>) -> EndpointTracker {
        let mut t = EndpointTracker::default();
        t.observe(0, "pub", &ev(EventKind::PublisherInit, 0xA, 0, 0));
        if let Some(pad) = qos {
            let mut q = ev(EventKind::EndpointQos, 0xB, 100, 0);
            q._pad = pad;
            q.stamp_sec = DEPTH.with(|d| d.get());
            t.observe(1, "sub", &q);
        }
        t.observe(1, "sub", &ev(EventKind::SubscriptionInit, 0xB, 100, 0));
        t
    }

    fn tracker(transient_local: bool) -> EndpointTracker {
        tracker_qos(transient_local.then_some([1, 1, 1]))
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

        // An upper bound past the allowance is no evidence the allowance is
        // short: unverified, an info, never discovery_slow.
        let slow = crate::health::discovery::discovery_slow_conditions;
        let keys = |c: Vec<crate::health::Condition>| -> Vec<String> {
            c.into_iter().map(|c| c.key).collect()
        };
        assert_eq!(keys(slow(&b, Some(150.0))), ["discovery_unverified"]);
        assert!(slow(&b, Some(250.0)).is_empty());
        assert!(slow(&b, None).is_empty());
    }

    /// Review on #267: a publisher that first sends 2 s after both ends
    /// exist gives a 2 s upper bound and no warning at a 500 ms allowance.
    #[test]
    fn a_publisher_slow_to_send_is_no_evidence_of_slow_discovery() {
        let mut t = tracker_qos(Some([1, 2, 1]));
        t.observe(0, "pub", &ev(EventKind::Publish, 0xA, 2100, 1));
        t.observe(1, "sub", &ev(EventKind::Take, 0xB, 2101, 1));
        let b = bounds(&t, &names());
        assert_eq!((b[0].bound_ms, b[0].lower_ms), (Some(2000.0), None));
        let c = crate::health::discovery::discovery_slow_conditions(&b, Some(500.0));
        assert!(c.iter().all(|c| c.key != "discovery_slow"), "{c:?}");
        assert!(c.iter().any(|c| c.key == "discovery_unverified"));
    }

    /// A reliable subscription that missed a publish sent 600 ms after both
    /// ends existed, and took the next, matched at least 600 ms late.
    #[test]
    fn a_missed_publish_before_a_taken_one_is_a_lower_bound() {
        let run = |qos: [u8; 3]| {
            let mut t = tracker_qos(Some(qos));
            t.observe(0, "pub", &ev(EventKind::Publish, 0xA, 700, 1));
            t.observe(0, "pub", &ev(EventKind::Publish, 0xA, 800, 2));
            t.observe(1, "sub", &ev(EventKind::Take, 0xB, 801, 2));
            bounds(&t, &names())
        };
        let b = run([1, 2, 1]);
        assert_eq!((b[0].bound_ms, b[0].lower_ms), (Some(700.0), Some(600.0)));
        let c = crate::health::discovery::discovery_slow_conditions(&b, Some(500.0));
        assert_eq!(c[0].key, "discovery_slow");
        // Negative controls: an allowance past it, and best effort, where
        // the missed sample may simply have been lost.
        assert!(
            crate::health::discovery::discovery_slow_conditions(&b, Some(650.0))
                .iter()
                .all(|c| c.key != "discovery_slow")
        );
        assert_eq!(run([2, 2, 1])[0].lower_ms, None);
    }

    /// Review on #267: a reliable keep_last(1) subscription that first
    /// spins after two publishes found the first overwritten, not missed in
    /// discovery; keep_all, or a depth that held both, is a lower bound; a
    /// history not known is not.
    #[test]
    fn a_publish_its_history_could_not_hold_is_no_lower_bound() {
        let run = |history: u8, depth: i32| {
            DEPTH.with(|d| d.set(depth));
            let mut t = tracker_qos(Some([1, 2, history]));
            t.observe(0, "pub", &ev(EventKind::Publish, 0xA, 700, 1));
            t.observe(0, "pub", &ev(EventKind::Publish, 0xA, 800, 2));
            t.observe(1, "sub", &ev(EventKind::Take, 0xB, 801, 2));
            DEPTH.with(|d| d.set(10));
            bounds(&t, &names())[0].lower_ms
        };
        assert_eq!(run(1, 1), None, "depth 1: overwritten");
        assert_eq!(
            run(1, 2),
            None,
            "depth 2: not above the two publishes, as asked"
        );
        assert_eq!(run(1, 3), Some(600.0));
        assert_eq!(run(2, 0), Some(600.0), "keep_all");
        assert_eq!(run(0, 10), None, "history not known");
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
