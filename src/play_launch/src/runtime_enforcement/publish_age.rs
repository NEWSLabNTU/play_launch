//! `publish-age-runtime` (rlm v0.3.55, register K38): for every sample a
//! subscriber takes, the time from the instant its data describes (where
//! its `header.stamp` starts) to its publication is at most the
//! subscriber's `max_publish_age`.
//!
//! The bound is the publish age, not the age at the take: with
//! `max_latency` (publish to take) and `max_outage` it splits the data age
//! at the take into three disjoint spans, and each has its own monitor. So
//! a take is judged by its PUBLISH instant, found by stamp, minus its
//! stamp. A take is often read before its publish (each process has its
//! own ring and they drain in turn); it is held here until the publish is
//! read, and reported unverified if it never is (an external producer, or
//! a publish before the run began).

use std::collections::{HashMap, VecDeque};

/// How long a take waits for its publish to be read before it is reported
/// unverified, the same expiry the other stamp matchers use.
pub const HOLD_NS: u64 = 1_000_000_000;

/// The first this many violations of a subscriber are written one by one;
/// the rest are counted in the run's total and summarised, as
/// `outage-runtime` does (play_launch #119), since a stale input violates
/// on every take.
pub const WRITTEN_PER_SUBSCRIBER: usize = 10;

/// How often a subscriber's held-back violations are summarised.
pub const SUMMARY_NS: u64 = 60_000_000_000;

/// One take waiting for its publish to be read.
#[derive(Debug, Clone)]
pub struct Held {
    pub topic_hash: u64,
    /// The packed stamp the publish is matched by.
    pub stamp_key: u64,
    /// The stamp as wall-clock nanoseconds.
    pub stamp_ns: i128,
    pub sub_ref: String,
    pub topic: String,
    pub bound_ms: f64,
    pub take_ns: u64,
}

/// One subscriber's violations past [`WRITTEN_PER_SUBSCRIBER`].
#[derive(Debug, Default)]
pub struct Cap {
    /// Violations reported.
    pub reported: usize,
    /// Violations held back since the last summary.
    pub held: usize,
    /// The oldest publish age among those, ms.
    pub held_worst_ms: f64,
    /// When the last summary was written.
    pub last_summary_ns: u64,
}

impl Cap {
    /// A violation happened: whether to write it one by one.
    pub fn report(&mut self, age_ms: f64) -> bool {
        self.reported += 1;
        if self.reported <= WRITTEN_PER_SUBSCRIBER {
            return true;
        }
        self.held += 1;
        self.held_worst_ms = self.held_worst_ms.max(age_ms);
        false
    }
}

/// What the engine keeps for this monitor.
#[derive(Debug, Default)]
pub struct PublishAgeBook {
    /// Takes whose publish is not read yet, oldest first.
    pub held: VecDeque<Held>,
    /// Subscriber ref -> its violation cap.
    pub caps: HashMap<String, Cap>,
}

impl PublishAgeBook {
    /// The held takes this publish settles: those of its topic and stamp.
    pub fn settle(&mut self, topic_hash: u64, stamp_key: u64) -> Vec<Held> {
        let (done, keep): (Vec<Held>, Vec<Held>) = self
            .held
            .drain(..)
            .partition(|h| h.topic_hash == topic_hash && h.stamp_key == stamp_key);
        self.held = keep.into();
        done
    }

    /// The held takes whose publish has not been read within
    /// [`HOLD_NS`], or all of them once every ring is read.
    pub fn expire(&mut self, now_ns: u64, all_read: bool) -> Vec<Held> {
        let mut out = Vec::new();
        while let Some(h) = self.held.front() {
            if !all_read && now_ns.saturating_sub(h.take_ns) < HOLD_NS {
                break;
            }
            out.extend(self.held.pop_front());
        }
        out
    }
}

/// The publish age, ms, of a sample stamped `stamp_ns` (wall clock) and
/// published at `pub_ns` (monotonic), on the engine's realtime offset.
/// `None` when the stamp is more than an hour from the wall clock: it is
/// not wall-clock time (a node on `use_sim_time`, a stamp counted from
/// boot), so its age is not observable.
pub fn age_ms(stamp_ns: i128, pub_ns: u64, realtime_offset_ns: i128) -> Option<f64> {
    const HOUR_NS: i128 = 3_600 * 1_000_000_000;
    let age_ns = pub_ns as i128 + realtime_offset_ns - stamp_ns;
    (age_ns.abs() <= HOUR_NS).then_some(age_ns as f64 / 1e6)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn held(topic_hash: u64, stamp_key: u64, take_ns: u64) -> Held {
        Held {
            topic_hash,
            stamp_key,
            stamp_ns: 0,
            sub_ref: "/s/in".into(),
            topic: "/t".into(),
            bound_ms: 1.0,
            take_ns,
        }
    }

    #[test]
    fn a_publish_settles_only_its_own_topic_and_stamp() {
        let mut b = PublishAgeBook::default();
        b.held.push_back(held(1, 7, 0));
        b.held.push_back(held(2, 7, 0));
        b.held.push_back(held(1, 8, 0));
        let done = b.settle(1, 7);
        assert_eq!(done.len(), 1);
        assert_eq!(b.held.len(), 2);
    }

    #[test]
    fn a_held_take_expires_after_the_hold_or_at_the_end() {
        let mut b = PublishAgeBook::default();
        b.held.push_back(held(1, 7, 0));
        b.held.push_back(held(1, 8, HOLD_NS));
        assert!(b.expire(HOLD_NS - 1, false).is_empty());
        assert_eq!(b.expire(HOLD_NS, false).len(), 1);
        assert_eq!(b.expire(HOLD_NS, true).len(), 1);
        assert!(b.held.is_empty());
    }

    #[test]
    fn past_the_first_ten_a_violation_is_held_for_the_summary() {
        let mut c = Cap::default();
        for _ in 0..WRITTEN_PER_SUBSCRIBER {
            assert!(c.report(5.0));
        }
        assert!(!c.report(9.0));
        assert!(!c.report(7.0));
        assert_eq!(c.held, 2);
        assert_eq!(c.held_worst_ms, 9.0);
    }

    #[test]
    fn a_stamp_far_from_the_wall_clock_has_no_age() {
        assert_eq!(age_ms(1_000_000_000, 5_000_000, 0), Some(-995.0));
        assert_eq!(age_ms(0, 3_000_000, 2_000_000), Some(5.0));
        assert_eq!(age_ms(0, 0, 3_601 * 1_000_000_000), None);
    }
}
