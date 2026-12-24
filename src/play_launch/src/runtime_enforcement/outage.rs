//! `max_outage` and `availability` at run time, as rlm defines them
//! (contract-semantics.md 4.3, register K35; rlm v0.3.48).
//!
//! A subscription's **outage** is the time, on the receiver's monotonic
//! clock, with no ON-TIME take: one taken within the subscriber's
//! `max_latency` of its publish (every take, when no `max_latency` is stated
//! or the link's ends share no clock). The clock starts when the
//! subscription is CREATED, not at its first take, so a sample that never
//! arrives counts; the target's discovery allowance is added to the first
//! interval only. Outage accrues only while the publisher is expected to
//! send ([`OutageMonitor::set_expected`]); a breach is reported once per
//! interval, the moment the accrued silence passes the bound.
//!
//! **Availability** `{ min, over }`: the down-time (the time each interval
//! spends past its `max_outage`) in every window of `over` from creation is
//! at most `(1 - min) * over`; a breach is reported as soon as a window's
//! budget is spent, and again only after the window has recovered.
//!
//! **Outages** `{ max, in }` (rlm v0.3.55, register K39): an outage
//! episode starts in a gap between on-time takes the instant its silence,
//! accrued as `max_outage`'s is, passes the topic's nominal gap (plus the
//! allowance, in the first gap); one start per gap at most. At most `max`
//! may start in any half-open window `[s, s + in)`. The reference is rlm's
//! `conformance::episode_starts`.
//!
//! The monitor is fed in time order. The engine holds a take whose on-time
//! verdict is not known yet (its publish not read, since every process
//! drains its own ring) and advances the monitor no further than it, so a
//! silence is never reported that a pending take ends.

use std::collections::VecDeque;

/// The declared bounds of one subscription, in nanoseconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OutageBound {
    /// `max_outage`; `None` when only `availability`'s window is wanted,
    /// which the parser refuses, so in practice always stated.
    pub max_outage_ns: Option<u64>,
    /// The target's `discovery.allowance`, added to the first interval.
    pub allowance_ns: u64,
    /// `availability`: (`min`, `over` in ns).
    pub availability: Option<(f64, u64)>,
    /// `outages`: (`max`, `in` in ns, the nominal gap in ns). Only where
    /// the nominal gap is known; the engine logs the rest as unverified.
    pub outages: Option<(u32, u64, u64)>,
}

/// One finding.
#[derive(Debug, Clone, PartialEq)]
pub enum OutageFinding {
    /// The current interval passed `max_outage` (plus the allowance in the
    /// first interval).
    Outage {
        bound_ns: u64,
        /// The first interval, from the subscription's creation.
        first: bool,
        /// When it passed.
        at_ns: u64,
    },
    /// More than `max` outage episodes started in a window of `in`.
    Outages {
        /// Episodes started in the window ending at `at_ns`.
        count: usize,
        max: u32,
        in_ns: u64,
        nominal_ns: u64,
        /// When the episode that broke the bound started.
        at_ns: u64,
    },
    /// A window of `over` holds more down-time than `(1 - min) * over`.
    Availability {
        down_ns: u64,
        budget_ns: u64,
        over_ns: u64,
        at_ns: u64,
    },
}

impl OutageFinding {
    /// The rule a finding is reported under.
    pub fn rule(&self) -> &'static str {
        match self {
            Self::Outage { .. } => "outage-runtime",
            Self::Outages { .. } => "outages-runtime",
            Self::Availability { .. } => "availability-runtime",
        }
    }
}

/// Per-subscription state.
#[derive(Debug, Clone)]
pub struct OutageMonitor {
    bound: OutageBound,
    created_ns: u64,
    /// Up to when the monitor has accounted.
    last_ns: u64,
    /// Expected-to-send time accrued since the last on-time take.
    accrued_ns: u64,
    /// Still in the interval from creation.
    first: bool,
    expected: bool,
    /// When the current interval went past its bound, if it has.
    down_open: Option<u64>,
    /// Closed down intervals, oldest first, pruned to the window.
    down: VecDeque<(u64, u64)>,
    outage_reported: bool,
    availability_reported: bool,
    /// The current gap has started an episode.
    episode_open: bool,
    /// Episode starts, oldest first, pruned to the window.
    episodes: VecDeque<u64>,
    outages_reported: bool,
    /// How long each reported outage lasted (expected time with no on-time
    /// take), once an on-time take has ended it; read by [`Self::take_closed`].
    closed: Vec<u64>,
}

impl OutageMonitor {
    pub fn new(bound: OutageBound, created_ns: u64) -> Self {
        Self {
            bound,
            created_ns,
            last_ns: created_ns,
            accrued_ns: 0,
            first: true,
            expected: true,
            down_open: None,
            down: VecDeque::new(),
            outage_reported: false,
            availability_reported: false,
            episode_open: false,
            episodes: VecDeque::new(),
            outages_reported: false,
            closed: Vec::new(),
        }
    }

    /// The bound of the current interval.
    fn threshold_ns(&self) -> Option<u64> {
        let max = self.bound.max_outage_ns?;
        Some(if self.first {
            max + self.bound.allowance_ns
        } else {
            max
        })
    }

    /// Account the time up to `now_ns` and report what it breached.
    pub fn advance(&mut self, now_ns: u64) -> Vec<OutageFinding> {
        let mut out = Vec::new();
        if now_ns > self.last_ns {
            let len = now_ns - self.last_ns;
            if self.expected {
                out.extend(self.check_episode(len));
            }
            if self.expected
                && let Some(threshold) = self.threshold_ns()
                && self.down_open.is_none()
                && self.accrued_ns + len > threshold
            {
                let start = self.last_ns + threshold.saturating_sub(self.accrued_ns);
                self.down_open = Some(start);
                if !self.outage_reported {
                    self.outage_reported = true;
                    out.push(OutageFinding::Outage {
                        bound_ns: threshold,
                        first: self.first,
                        at_ns: start,
                    });
                }
            }
            if self.expected {
                self.accrued_ns += len;
            }
            self.last_ns = now_ns;
        }
        out.extend(self.check_availability(now_ns));
        out
    }

    /// An on-time take at `at_ns` ends the current interval.
    pub fn on_time_take(&mut self, at_ns: u64) -> Vec<OutageFinding> {
        let out = self.advance(at_ns);
        if self.outage_reported {
            self.closed.push(self.accrued_ns);
        }
        self.close_down(at_ns.max(self.last_ns));
        self.accrued_ns = 0;
        self.first = false;
        self.outage_reported = false;
        self.episode_open = false;
        out
    }

    /// The lengths of the reported outages ended since the last call, in
    /// order (play_launch #119).
    pub fn take_closed(&mut self) -> Vec<u64> {
        std::mem::take(&mut self.closed)
    }

    /// The next `len` of expected time, from `last_ns`: does it start an
    /// episode, and does that episode break `outages`?
    fn check_episode(&mut self, len: u64) -> Vec<OutageFinding> {
        let Some((max, in_ns, nominal_ns)) = self.bound.outages else {
            return Vec::new();
        };
        let threshold = nominal_ns
            + if self.first {
                self.bound.allowance_ns
            } else {
                0
            };
        if self.episode_open || self.accrued_ns + len <= threshold {
            return Vec::new();
        }
        self.episode_open = true;
        let start = self.last_ns + threshold.saturating_sub(self.accrued_ns);
        // Half-open windows: an earlier start shares one with this one only
        // when it is less than `in` before it.
        while self
            .episodes
            .front()
            .is_some_and(|&e| start.saturating_sub(e) >= in_ns)
        {
            self.episodes.pop_front();
        }
        self.episodes.push_back(start);
        let count = self.episodes.len();
        if count > max as usize {
            if !self.outages_reported {
                self.outages_reported = true;
                return vec![OutageFinding::Outages {
                    count,
                    max,
                    in_ns,
                    nominal_ns,
                    at_ns: start,
                }];
            }
        } else {
            self.outages_reported = false;
        }
        Vec::new()
    }

    /// The publisher is (or is no longer) expected to send: outside such a
    /// time nothing accrues.
    pub fn set_expected(&mut self, expected: bool, at_ns: u64) -> Vec<OutageFinding> {
        let out = self.advance(at_ns);
        if !expected {
            self.close_down(at_ns.max(self.last_ns));
        }
        self.expected = expected;
        out
    }

    fn close_down(&mut self, at_ns: u64) {
        if let Some(start) = self.down_open.take()
            && at_ns > start
        {
            self.down.push_back((start, at_ns));
        }
    }

    /// The down-time in the window `[now - over, now]`, never before
    /// creation, the open interval counted to `now`.
    fn down_in_window(&self, now_ns: u64, over_ns: u64) -> u64 {
        let from = now_ns.saturating_sub(over_ns).max(self.created_ns);
        let open = self.down_open.map(|s| (s, now_ns));
        self.down
            .iter()
            .copied()
            .chain(open)
            .map(|(a, b)| b.min(now_ns).saturating_sub(a.max(from)))
            .sum()
    }

    fn check_availability(&mut self, now_ns: u64) -> Vec<OutageFinding> {
        let Some((min, over_ns)) = self.bound.availability else {
            return Vec::new();
        };
        let from = now_ns.saturating_sub(over_ns);
        while self.down.front().is_some_and(|&(_, end)| end <= from) {
            self.down.pop_front();
        }
        let budget_ns = ((1.0 - min) * over_ns as f64).round() as u64;
        let down_ns = self.down_in_window(now_ns, over_ns);
        if down_ns > budget_ns {
            if !self.availability_reported {
                self.availability_reported = true;
                // The breach instant (#84): the budget ran out
                // `down_ns - budget_ns` before the last down instant, which is
                // `now_ns` while an interval is open, else the end of the last.
                let last_down = match self.down_open {
                    Some(_) => now_ns,
                    None => self.down.back().map_or(now_ns, |&(_, b)| b.min(now_ns)),
                };
                return vec![OutageFinding::Availability {
                    down_ns,
                    budget_ns,
                    over_ns,
                    at_ns: last_down.saturating_sub(down_ns - budget_ns),
                }];
            }
        } else {
            self.availability_reported = false;
        }
        Vec::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u64 = 1_000_000;

    fn bound(outage_ms: u64) -> OutageBound {
        OutageBound {
            max_outage_ns: Some(outage_ms * MS),
            allowance_ns: 0,
            availability: None,
            outages: None,
        }
    }

    /// `outages: { max, in }` over a nominal gap of `nominal_ms`, no
    /// `max_outage`.
    fn episodes(max: u32, in_ms: u64, nominal_ms: u64) -> OutageMonitor {
        OutageMonitor::new(
            OutageBound {
                max_outage_ns: None,
                allowance_ns: 0,
                availability: None,
                outages: Some((max, in_ms * MS, nominal_ms * MS)),
            },
            0,
        )
    }

    fn outages(found: &[OutageFinding]) -> Vec<u64> {
        found
            .iter()
            .filter_map(|f| match f {
                OutageFinding::Outages { at_ns, .. } => Some(at_ns / MS),
                _ => None,
            })
            .collect()
    }

    #[test]
    fn an_episode_starts_when_a_gap_passes_the_nominal_gap() {
        // rlm's k39-outages-window-boundary: 10 Hz, 10ms max_latency, so a
        // nominal gap of 110ms. Takes at 101, 201, 301, then none until
        // 501: the gap from 301 passes 110ms at 411.
        let mut m = episodes(1, 1000, 110);
        let mut found = Vec::new();
        for at in [101, 201, 301, 501, 601] {
            found.extend(m.on_time_take(at * MS));
        }
        assert!(outages(&found).is_empty(), "one episode in 1s is allowed");
        assert_eq!(
            m.episodes.iter().map(|e| e / MS).collect::<Vec<_>>(),
            vec![411]
        );
    }

    #[test]
    fn more_episodes_than_max_in_a_window_is_reported_and_the_window_is_half_open() {
        // Episodes start at 311, 811 and 1311 (gaps from 201, 701, 1201).
        // 311 and 1311 are exactly 1s apart: no window [s, s + 1s) holds all
        // three, so two per second holds.
        let mut found = Vec::new();
        let mut m = episodes(2, 1000, 110);
        for at in [
            101, 201, 401, 501, 601, 701, 901, 1001, 1101, 1201, 1401, 1501, 1601,
        ] {
            found.extend(m.on_time_take(at * MS));
        }
        found.extend(m.advance(1651 * MS));
        assert!(outages(&found).is_empty(), "{found:?}");
        // One per second does not: 811 shares a window with 311.
        let mut found = Vec::new();
        let mut m = episodes(1, 1000, 110);
        for at in [101, 201, 401, 501, 601, 701, 901] {
            found.extend(m.on_time_take(at * MS));
        }
        assert_eq!(outages(&found), vec![811]);
    }

    #[test]
    fn one_gap_starts_one_episode_however_long() {
        let mut m = episodes(1, 10_000, 110);
        let found = m.advance(5_000 * MS);
        assert!(outages(&found).is_empty());
        assert_eq!(m.episodes.len(), 1);
    }

    #[test]
    fn takes_inside_the_bound_hold() {
        let mut m = OutageMonitor::new(bound(100), 0);
        for t in [50, 140, 230] {
            assert!(m.on_time_take(t * MS).is_empty());
        }
        assert!(m.advance(330 * MS).is_empty());
    }

    #[test]
    fn a_gap_past_the_bound_is_reported_once_when_it_passes() {
        let mut m = OutageMonitor::new(bound(100), 0);
        m.on_time_take(50 * MS);
        assert!(m.advance(150 * MS).is_empty(), "exactly the bound holds");
        let f = m.advance(200 * MS);
        assert_eq!(
            f,
            vec![OutageFinding::Outage {
                bound_ns: 100 * MS,
                first: false,
                at_ns: 150 * MS
            }]
        );
        assert!(m.advance(300 * MS).is_empty(), "once per interval");
    }

    /// The clock starts at creation: a first sample that never arrives is
    /// charged, and the allowance widens the first interval only.
    #[test]
    fn the_first_interval_runs_from_creation_with_the_allowance() {
        let mut b = bound(100);
        b.allowance_ns = 50 * MS;
        let mut m = OutageMonitor::new(b, 0);
        assert!(m.advance(150 * MS).is_empty());
        assert!(matches!(
            m.advance(151 * MS)[..],
            [OutageFinding::Outage { first: true, .. }]
        ));
        let mut m = OutageMonitor::new(b, 0);
        m.on_time_take(140 * MS);
        assert!(m.advance(240 * MS).is_empty());
        assert!(
            !m.advance(241 * MS).is_empty(),
            "no allowance after the first"
        );
    }

    #[test]
    fn nothing_accrues_while_not_expected() {
        let mut m = OutageMonitor::new(bound(100), 0);
        m.set_expected(false, 10 * MS);
        assert!(m.advance(500 * MS).is_empty());
        m.set_expected(true, 500 * MS);
        assert!(m.advance(590 * MS).is_empty(), "10 + 80 accrued");
        assert!(!m.advance(600 * MS).is_empty());
    }

    #[test]
    fn availability_counts_down_time_in_a_sliding_window() {
        let b = OutageBound {
            max_outage_ns: Some(100 * MS),
            allowance_ns: 0,
            // 90% of 1 s: 100 ms of down-time allowed per window.
            availability: Some((0.9, 1000 * MS)),
            outages: None,
        };
        let mut m = OutageMonitor::new(b, 0);
        m.on_time_take(0);
        // A 180 ms gap: down from 100 to 180, 80 ms.
        m.on_time_take(180 * MS);
        assert!(m.advance(250 * MS).is_empty());
        // Silent again from 180: down from 280, so at 330 the window holds
        // 80 + 50 = 130 ms, past its 100.
        let f = m.advance(330 * MS);
        assert!(
            f.iter()
                .any(|f| matches!(f, OutageFinding::Availability { .. })),
            "{f:?}"
        );
    }
}
