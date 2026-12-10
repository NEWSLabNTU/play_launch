//! `drop` at run time, as rlm defines it (contract-semantics.md 4.3,
//! register K1 and K2): in every window of W consecutive messages at most N
//! are lost, and no run of more than K consecutive messages is lost.
//!
//! A message is identified by its `header.stamp`. Each publish waits
//! [`SETTLE_NS`] for the takes that deliver it (every process has its own
//! ring and they drain in turn, so a take may be read after its publish);
//! then, for each subscription that existed when it was published, it is
//! settled as taken or lost and fed to that subscription's [`LossWindow`].
//! A topic whose messages carry no stamp cannot be monitored this way, and
//! says so once rather than reading as loss-free.

use std::collections::{HashMap, HashSet, VecDeque};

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

/// Per-topic state.
#[derive(Debug, Default)]
pub struct DropMonitor {
    /// (stamp, publish time), oldest first.
    pending: VecDeque<(u64, u64)>,
    /// Subscription handle -> when its first take was seen.
    subs: HashMap<u64, u64>,
    /// Subscription handle -> stamps it took that are still pending.
    taken: HashMap<u64, HashSet<u64>>,
    windows: HashMap<u64, LossWindow>,
    /// A publish without a stamp was seen.
    pub unstamped: bool,
}

impl DropMonitor {
    pub fn publish(&mut self, stamp: Option<u64>, now_ns: u64) {
        match stamp {
            Some(s) => self.pending.push_back((s, now_ns)),
            None => self.unstamped = true,
        }
    }

    pub fn take(&mut self, sub: u64, stamp: Option<u64>, now_ns: u64) {
        self.subs.entry(sub).or_insert(now_ns);
        if let Some(s) = stamp {
            self.taken.entry(sub).or_default().insert(s);
        }
    }

    /// Settle every publish older than [`SETTLE_NS`] (or beyond the pending
    /// cap) and return the violations, per subscription handle.
    pub fn settle(&mut self, now_ns: u64, bound: &DropBound) -> Vec<(u64, DropViolation)> {
        let mut out = Vec::new();
        while let Some(&(stamp, pub_ns)) = self.pending.front() {
            let due = now_ns.saturating_sub(pub_ns) >= SETTLE_NS;
            if !due && self.pending.len() <= MAX_PENDING {
                break;
            }
            self.pending.pop_front();
            for (&sub, &first_take_ns) in &self.subs {
                // A subscription that had taken nothing yet when this was
                // published may not have been matched: not a loss.
                if pub_ns < first_take_ns {
                    continue;
                }
                let lost = !self.taken.get_mut(&sub).is_some_and(|t| t.remove(&stamp));
                for v in self.windows.entry(sub).or_default().record(lost, bound) {
                    out.push((sub, v));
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
    fn monitor_settles_takes_and_losses() {
        let mut m = DropMonitor::default();
        let bound = DropBound {
            window: None,
            max_consecutive: Some(0),
        };
        m.take(7, None, 0); // subscription exists from t=0
        m.publish(Some(1), 10);
        m.take(7, Some(1), 20);
        m.publish(Some(2), 30); // never taken
        assert!(m.settle(30 + SETTLE_NS - 1, &bound).is_empty());
        let v = m.settle(30 + SETTLE_NS, &bound);
        assert_eq!(v, vec![(7, DropViolation::Consecutive { run: 1, max: 0 })]);
    }

    #[test]
    fn a_subscription_created_later_is_not_charged_for_earlier_messages() {
        let mut m = DropMonitor::default();
        let bound = DropBound {
            window: None,
            max_consecutive: Some(0),
        };
        m.publish(Some(1), 0);
        m.take(9, Some(2), 500);
        m.publish(Some(2), 400);
        assert!(m.settle(10 * SETTLE_NS, &bound).is_empty());
    }
}
