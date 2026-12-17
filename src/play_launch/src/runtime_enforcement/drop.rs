//! Loss at run time, settled per message (contract-semantics.md 4.3).
//!
//! Two users. An event chain's `miss { max, in, max_consecutive }` is a
//! weakly-hard window over its activations ([`DropBound`], [`LossWindow`],
//! fed by `timing::MissMonitor`). A `lossless` topic (rlm v0.3.48, register
//! K35) may lose no sample at all ([`LossMonitor`]): every publish waits
//! [`SETTLE_NS`] for the takes that deliver it (every process has its own
//! ring and they drain in turn, so a take may be read after its publish),
//! then, for each subscription charged by then, it is settled as taken on
//! time, taken late (past the subscriber's `max_latency`, which counts as
//! lost) or never taken. A sample is identified by its `header.stamp`; a
//! topic whose messages carry none cannot be monitored this way and says so
//! once rather than reading as loss-free.

use std::collections::{HashMap, VecDeque};

/// How long a publish waits for its takes before it counts as lost.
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
    /// Never taken within [`SETTLE_NS`].
    Never,
    /// Taken this long after its publish, past the bound.
    Late { latency_ns: u64 },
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

    /// Settle every publish older than [`SETTLE_NS`] (or beyond the pending
    /// cap) and return each loss as (subscription, stamp, how), a take
    /// later than `late_ns` after its publish counting as lost.
    pub fn settle(&mut self, now_ns: u64, late_ns: Option<u64>) -> Vec<(u64, u64, Lost)> {
        let mut out = Vec::new();
        while let Some(&(stamp, pub_ns)) = self.pending.front() {
            let due = now_ns.saturating_sub(pub_ns) >= SETTLE_NS;
            if !due && self.pending.len() <= MAX_PENDING {
                break;
            }
            self.pending.pop_front();
            for (&sub, &from_ns) in &self.subs {
                // Published before the subscription was charged: not its.
                if pub_ns < from_ns {
                    continue;
                }
                let took = self.taken.get_mut(&sub).and_then(|t| t.remove(&stamp));
                let lost = match (took, late_ns) {
                    (None, _) => Some(Lost::Never),
                    (Some(at), Some(late)) if at.saturating_sub(pub_ns) > late => {
                        Some(Lost::Late {
                            latency_ns: at.saturating_sub(pub_ns),
                        })
                    }
                    (Some(_), _) => None,
                };
                if let Some(l) = lost {
                    out.push((sub, stamp, l));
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
        let v = m.settle(40 + SETTLE_NS, Some(30));
        assert_eq!(
            v,
            vec![(7, 2, Lost::Never), (7, 3, Lost::Late { latency_ns: 50 })]
        );
    }

    #[test]
    fn a_sample_published_before_the_subscription_is_charged_is_not_its() {
        let mut m = LossMonitor::default();
        m.publish(Some(1), 0);
        m.subscribe(9, 500);
        m.publish(Some(2), 400);
        assert!(m.settle(10 * SETTLE_NS, None).is_empty());
    }
}
