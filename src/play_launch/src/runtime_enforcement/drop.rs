//! Loss at run time, settled per message (contract-semantics.md 4.3).
//!
//! Two users. An event chain's `miss { max, in, max_consecutive }` is a
//! weakly-hard window over its activations ([`DropBound`], [`LossWindow`],
//! fed by `timing::MissMonitor`). A `lossless` topic (rlm v0.3.48, register
//! K35) may lose no sample at all ([`LossMonitor`]). A sample published at
//! `tp` is settled at each subscription at `tp` + that subscription's own
//! `max_latency` (contract-semantics.md 4.3, as of rlm fd90ff0): taken by
//! then, it is delivered; a later take is late, and late counts as lost.
//! The decision waits at least [`SETTLE_NS`] after the publish, because
//! every process has its own ring and they drain in turn, so a take may be
//! read after its publish. A subscription with no `max_latency` is not
//! judged at all ([`LateBound`] absent; the caller says
//! `lossless-unverified`), never given a constant bound. A sample is
//! identified by its `header.stamp`; a topic whose messages carry none
//! cannot be monitored this way and says so once rather than reading as
//! loss-free.

use std::collections::{HashMap, VecDeque};

/// The least time a publish waits for its takes before it is settled: the
/// ring-drain allowance. It decides when a sample is judged, never whether
/// it was on time; that is the subscription's own `max_latency`.
pub const SETTLE_NS: u64 = 1_000_000_000;

/// Publishes waiting to settle, per topic; beyond this the oldest settle
/// early, which can only report a late take as lost, never hide a loss.
const MAX_PENDING: usize = 4096;

/// The declared bound.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DropBound {
    /// `drop.max` and `drop.in`: at most `max` lost in every `window`.
    pub window: Option<(u32, u32)>,
    /// `drop.max_consecutive`.
    pub max_consecutive: Option<u32>,
}

/// One violation of the bound, for one subscription.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DropViolation {
    Window { lost: u32, max: u32, window: u32 },
    Consecutive { run: u32, max: u32 },
}

/// The outcomes of the last `window` messages one subscription should
/// have received, and the current run of losses.
#[derive(Debug, Default)]
pub struct LossWindow {
    recent: VecDeque<bool>,
    lost_in_window: u32,
    run: u32,
}

impl LossWindow {
    pub fn record(&mut self, lost: bool, bound: &DropBound) -> Vec<DropViolation> {
        let mut out = Vec::new();
        if let Some((max, window)) = bound.window
            && window > 0
        {
            self.recent.push_back(lost);
            if lost {
                self.lost_in_window += 1;
            }
            while self.recent.len() > window as usize {
                if self.recent.pop_front() == Some(true) {
                    self.lost_in_window -= 1;
                }
            }
            if self.lost_in_window > max {
                out.push(DropViolation::Window {
                    lost: self.lost_in_window,
                    max,
                    window,
                });
            }
        }
        self.run = if lost { self.run + 1 } else { 0 };
        if let Some(max) = bound.max_consecutive
            && self.run > max
        {
            out.push(DropViolation::Consecutive { run: self.run, max });
        }
        out
    }
}

/// How one sample reached a subscription that should have taken it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Lost {
    /// Not taken by the time it was settled.
    Never,
    /// Taken this long after its publish, past the bound.
    Late { latency_ns: u64 },
}

/// What one subscription of a `lossless` topic is judged against.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LateBound {
    /// The subscription's own `max_latency`: a sample not taken within it
    /// of its publish is lost.
    pub max_latency_ns: u64,
    /// The link's clocks are synchronised. Where they are not, 4.3 counts
    /// every take as on time, so only a sample never taken by the settle
    /// is lost.
    pub timed: bool,
}

/// Per-topic state of a `lossless` topic.
#[derive(Debug, Default)]
pub struct LossMonitor {
    /// (stamp, publish time), oldest first.
    pending: VecDeque<(u64, u64)>,
    /// Subscription handle -> from when it is charged: its creation plus
    /// the target's discovery allowance, or its first take where its
    /// creation was not seen.
    subs: HashMap<u64, u64>,
    /// Subscription handle -> stamp -> take time, for stamps still pending.
    taken: HashMap<u64, HashMap<u64, u64>>,
    /// A publish without a stamp was seen.
    pub unstamped: bool,
}

impl LossMonitor {
    /// A subscription created at `from_ns` (allowance included).
    pub fn subscribe(&mut self, sub: u64, from_ns: u64) {
        self.subs.insert(sub, from_ns);
    }

    pub fn publish(&mut self, stamp: Option<u64>, now_ns: u64) {
        match stamp {
            Some(s) => self.pending.push_back((s, now_ns)),
            None => self.unstamped = true,
        }
    }

    pub fn take(&mut self, sub: u64, stamp: Option<u64>, now_ns: u64) {
        self.subs.entry(sub).or_insert(now_ns);
        if let Some(s) = stamp {
            self.taken
                .entry(sub)
                .or_default()
                .entry(s)
                .or_insert(now_ns);
        }
    }

    /// The subscriptions charged on this topic.
    pub fn subscriptions(&self) -> impl Iterator<Item = u64> + '_ {
        self.subs.keys().copied()
    }

    /// Settle every publish whose settle time has passed (or beyond the
    /// pending cap) and return each loss as (subscription, stamp, how).
    /// A subscription is judged against `bound_of(sub)`; one with no bound
    /// is not judged. A publish settles once every judged subscription's
    /// `max_latency`, and [`SETTLE_NS`], have passed since it, as
    /// (subscription, stamp, how, breach instant). With
    /// `all_read` (the run has ended and every ring is drained, #81) no take
    /// can still be on its way, so [`SETTLE_NS`] is not waited for: a
    /// publish settles once every judged `max_latency` has passed, and one
    /// whose bound has not passed by the end is left unjudged.
    pub fn settle(
        &mut self,
        now_ns: u64,
        all_read: bool,
        bound_of: impl Fn(u64) -> Option<LateBound>,
    ) -> Vec<(u64, u64, Lost, Option<u64>)> {
        let bounds: HashMap<u64, Option<LateBound>> =
            self.subs.keys().map(|&s| (s, bound_of(s))).collect();
        let wait = bounds
            .values()
            .flatten()
            .map(|b| b.max_latency_ns)
            .fold(if all_read { 0 } else { SETTLE_NS }, u64::max);
        let mut out = Vec::new();
        while let Some(&(stamp, pub_ns)) = self.pending.front() {
            let due = now_ns.saturating_sub(pub_ns) >= wait;
            if !due && (all_read || self.pending.len() <= MAX_PENDING) {
                break;
            }
            self.pending.pop_front();
            for (&sub, &from_ns) in &self.subs {
                let took = self.taken.get_mut(&sub).and_then(|t| t.remove(&stamp));
                // Published before the subscription was charged: not its.
                if pub_ns < from_ns {
                    continue;
                }
                let Some(bound) = bounds.get(&sub).copied().flatten() else {
                    continue;
                };
                let lost = match took {
                    None => Some(Lost::Never),
                    Some(at) if bound.timed && at.saturating_sub(pub_ns) > bound.max_latency_ns => {
                        Some(Lost::Late {
                            latency_ns: at.saturating_sub(pub_ns),
                        })
                    }
                    Some(_) => None,
                };
                if let Some(l) = lost {
                    // The breach instant (#84): the publish plus the bound,
                    // on the publisher's clock; across a link whose clocks
                    // are not synced it is not known on this one.
                    let breach = bound
                        .timed
                        .then(|| pub_ns.saturating_add(bound.max_latency_ns));
                    out.push((sub, stamp, l, breach));
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const W: DropBound = DropBound {
        window: Some((1, 4)),
        max_consecutive: Some(1),
    };

    fn run(pattern: &[bool]) -> Vec<DropViolation> {
        let mut w = LossWindow::default();
        pattern.iter().flat_map(|&l| w.record(l, &W)).collect()
    }

    #[test]
    fn one_in_four_is_within_the_bound() {
        assert!(run(&[false, true, false, false, false, true, false, false]).is_empty());
    }

    #[test]
    fn two_in_a_window_of_four_violates() {
        assert!(run(&[true, false, true]).contains(&DropViolation::Window {
            lost: 2,
            max: 1,
            window: 4
        }));
    }

    #[test]
    fn a_run_longer_than_max_consecutive_violates() {
        assert!(run(&[true, true]).contains(&DropViolation::Consecutive { run: 2, max: 1 }));
    }

    /// The long-run ratio (the old monitor) cannot see a burst: 2 lost in
    /// 100 is 2 %, but both in one window of 4 breaks `1 / 4`.
    #[test]
    fn a_burst_the_long_run_ratio_hides_is_caught() {
        let mut p = vec![false; 100];
        p[50] = true;
        p[51] = true;
        let v = run(&p);
        assert!(!v.is_empty());
    }

    #[test]
    fn a_lossless_topic_settles_never_and_late_takes_as_lost() {
        let mut m = LossMonitor::default();
        m.subscribe(7, 0);
        m.publish(Some(1), 10);
        m.take(7, Some(1), 20);
        m.publish(Some(2), 30); // never taken
        m.publish(Some(3), 40);
        m.take(7, Some(3), 40 + 50); // 50 ns late against a 30 ns bound
        let v = m.settle(40 + SETTLE_NS, false, |_| Some(bound(30)));
        assert_eq!(
            v,
            vec![
                (7, 2, Lost::Never, Some(60)),
                (7, 3, Lost::Late { latency_ns: 50 }, Some(70))
            ]
        );
    }

    fn bound(ns: u64) -> LateBound {
        LateBound {
            max_latency_ns: ns,
            timed: true,
        }
    }

    #[test]
    fn a_sample_published_before_the_subscription_is_charged_is_not_its() {
        let mut m = LossMonitor::default();
        m.publish(Some(1), 0);
        m.subscribe(9, 500);
        m.publish(Some(2), 400);
        assert!(
            m.settle(10 * SETTLE_NS, false, |_| Some(bound(30)))
                .is_empty()
        );
    }

    /// Each subscription is judged by its own `max_latency`: a take 50 ns
    /// after its publish is late for a 30 ns subscriber and on time for a
    /// 100 ns one. The old monitor judged both by the tightest.
    #[test]
    fn each_subscription_is_judged_by_its_own_max_latency() {
        let mut m = LossMonitor::default();
        m.subscribe(1, 0);
        m.subscribe(2, 0);
        m.publish(Some(5), 10);
        m.take(1, Some(5), 60);
        m.take(2, Some(5), 60);
        let v = m.settle(10 + SETTLE_NS, false, |s| {
            Some(bound(if s == 1 { 30 } else { 100 }))
        });
        assert_eq!(v, vec![(1, 5, Lost::Late { latency_ns: 50 }, Some(40))]);
    }

    /// A subscription with no `max_latency` is not judged: a sample it
    /// never took is no loss, rather than a loss against a constant.
    #[test]
    fn a_subscription_with_no_max_latency_is_not_judged() {
        let mut m = LossMonitor::default();
        m.subscribe(1, 0);
        m.publish(Some(5), 10);
        assert!(m.settle(10 * SETTLE_NS, false, |_| None).is_empty());
        assert!(m.pending.is_empty(), "the sample still settles");
    }

    /// A `max_latency` past the ring-drain allowance delays the settle: a
    /// take 1.5 s after its publish is on time against 2 s, where the old
    /// monitor had settled it as never taken at 1 s.
    #[test]
    fn a_max_latency_longer_than_the_drain_allowance_is_waited_for() {
        let mut m = LossMonitor::default();
        m.subscribe(1, 0);
        m.publish(Some(5), 0);
        let two_s = 2 * SETTLE_NS;
        assert!(
            m.settle(SETTLE_NS + 1, false, |_| Some(bound(two_s)))
                .is_empty()
        );
        assert_eq!(m.pending.len(), 1, "not settled before its max_latency");
        m.take(1, Some(5), SETTLE_NS + SETTLE_NS / 2);
        assert!(m.settle(two_s, false, |_| Some(bound(two_s))).is_empty());
        assert!(m.pending.is_empty());
    }

    /// Over a link whose clocks are not synchronised every take is on
    /// time (4.3); only a sample never taken by the settle is lost.
    #[test]
    fn an_untimed_link_counts_only_samples_never_taken() {
        let mut m = LossMonitor::default();
        m.subscribe(1, 0);
        m.publish(Some(5), 0);
        m.take(1, Some(5), 500);
        m.publish(Some(6), 10);
        let untimed = |_| {
            Some(LateBound {
                max_latency_ns: 30,
                timed: false,
            })
        };
        assert_eq!(
            m.settle(10 + SETTLE_NS, false, untimed),
            vec![(1, 6, Lost::Never, None)]
        );
    }
}
