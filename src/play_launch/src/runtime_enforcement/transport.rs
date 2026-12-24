//! `transport-runtime` (play_launch #141): each take timed against its
//! subscriber's `max_transport`, the bound of the link its hop crosses.
//!
//! A message's transport is its take minus its publish, both on
//! `CLOCK_MONOTONIC`, matched by `header.stamp` on the topic (the same
//! pairing `check --against`'s `transport-exceeded` makes from a recorded
//! run). Across a link whose clocks are synchronised, or whose target
//! states ε, the clock offset (`LinkContract::clock_offset_ms`, rlm #108),
//! a take is over the bound past `max_transport + ε` and undecided within ε
//! of it, the reading 4.3 gives `max_latency`. Across a link with neither
//! fact only arrivals can be timed: the subscriber is not judged, which is
//! said once (`transport-unverified`), never a pass.

use std::collections::VecDeque;

use super::drop::SETTLE_NS;

/// What one subscription's takes are judged against.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TransportBound {
    /// The link's `max_transport`, ns.
    pub max_ns: u64,
    /// ε, ns: 0 on a synchronised link that states none.
    pub offset_ns: u64,
}

/// One take's verdict.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Timed {
    Within,
    /// Past `max_transport + ε`.
    Over(u64),
    /// Within ε of `max_transport`: within or over depending on how the
    /// clocks differ.
    Undecided(u64),
}

impl TransportBound {
    pub fn judge(&self, transport_ns: u64) -> Timed {
        if transport_ns > self.max_ns.saturating_add(self.offset_ns) {
            Timed::Over(transport_ns)
        } else if self.offset_ns > 0 && transport_ns > self.max_ns.saturating_sub(self.offset_ns) {
            Timed::Undecided(transport_ns)
        } else {
            Timed::Within
        }
    }
}

/// Takes waiting for their publish to be read are bounded per
/// subscription; past this the oldest is dropped unjudged.
const PENDING_MAX: usize = 4096;

/// One subscription's monitor.
#[derive(Debug, Clone)]
pub struct TransportSub {
    pub sub_ref: String,
    pub topic: String,
    pub link: Option<String>,
    pub bound: TransportBound,
    /// (stamp, take ns) of takes whose publish has not been read yet.
    pending: VecDeque<(u64, u64)>,
    /// Takes timed, and those over the bound, with the worst transport.
    pub timed: u64,
    pub over: u64,
    pub worst_ns: u64,
    pub undecided: u64,
    /// Takes whose publish was never read in the settle window.
    pub unpaired: u64,
    /// Takes dropped unjudged because [`PENDING_MAX`] were already waiting
    /// for their publish: counted apart, so a monitor that could not keep
    /// up is not read as one that saw nothing over the bound.
    pub dropped: u64,
}

impl TransportSub {
    pub fn new(
        sub_ref: String,
        topic: String,
        link: Option<String>,
        bound: TransportBound,
    ) -> Self {
        Self {
            sub_ref,
            topic,
            link,
            bound,
            pending: VecDeque::new(),
            timed: 0,
            over: 0,
            worst_ns: 0,
            undecided: 0,
            unpaired: 0,
            dropped: 0,
        }
    }

    /// A take of `stamp` at `take_ns`, its publish at `pub_ns` when read.
    /// Returns the verdict when it is known now.
    pub fn take(&mut self, stamp: u64, take_ns: u64, pub_ns: Option<u64>) -> Option<Timed> {
        match pub_ns {
            Some(p) => Some(self.count(take_ns.saturating_sub(p))),
            None => {
                if self.pending.len() >= PENDING_MAX {
                    self.pending.pop_front();
                    self.dropped += 1;
                }
                self.pending.push_back((stamp, take_ns));
                None
            }
        }
    }

    /// The publish of `stamp` at `pub_ns` was read: the takes waiting for
    /// it are judged, each with its take instant.
    pub fn publish(&mut self, stamp: u64, pub_ns: u64) -> Vec<(Timed, u64)> {
        let mut out = Vec::new();
        let mut k = 0;
        while k < self.pending.len() {
            let (s, take_ns) = self.pending[k];
            if s == stamp {
                self.pending.remove(k);
                out.push((self.count(take_ns.saturating_sub(pub_ns)), take_ns));
            } else {
                k += 1;
            }
        }
        out
    }

    /// Drop the takes whose publish was not read within the settle window
    /// (or at all, once the run has ended and every ring is drained): their
    /// transport is not known, so they are not judged.
    pub fn expire(&mut self, now_ns: u64, all_read: bool) {
        while let Some(&(_, at)) = self.pending.front() {
            if !all_read && now_ns.saturating_sub(at) < SETTLE_NS {
                break;
            }
            self.pending.pop_front();
            self.unpaired += 1;
        }
    }

    fn count(&mut self, transport_ns: u64) -> Timed {
        let t = self.bound.judge(transport_ns);
        self.timed += 1;
        match t {
            Timed::Over(ns) => {
                self.over += 1;
                self.worst_ns = self.worst_ns.max(ns);
            }
            Timed::Undecided(_) => self.undecided += 1,
            Timed::Within => {}
        }
        t
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u64 = 1_000_000;

    fn sub(max_ms: u64, eps_ms: u64) -> TransportSub {
        TransportSub::new(
            "/n/in".into(),
            "/t".into(),
            Some("l".into()),
            TransportBound {
                max_ns: max_ms * MS,
                offset_ns: eps_ms * MS,
            },
        )
    }

    #[test]
    fn a_take_past_max_transport_is_over_and_within_it_is_not() {
        let mut s = sub(5, 0);
        assert_eq!(s.take(1, 104 * MS, Some(100 * MS)), Some(Timed::Within));
        assert_eq!(
            s.take(2, 107 * MS, Some(100 * MS)),
            Some(Timed::Over(7 * MS))
        );
        assert_eq!(
            s.take(3, 109 * MS, Some(100 * MS)),
            Some(Timed::Over(9 * MS))
        );
        assert_eq!((s.timed, s.over, s.worst_ns), (3, 2, 9 * MS));
    }

    /// ε widens the bound both ways: past `max + ε` is over, within ε of
    /// `max` undecided (the 4.3 reading of `max_latency`, rlm #108).
    #[test]
    fn the_clock_offset_makes_a_band_undecided() {
        let mut s = sub(5, 2);
        assert_eq!(s.take(1, 102 * MS, Some(100 * MS)), Some(Timed::Within));
        assert_eq!(
            s.take(2, 106 * MS, Some(100 * MS)),
            Some(Timed::Undecided(6 * MS))
        );
        assert_eq!(
            s.take(3, 104 * MS, Some(100 * MS)),
            Some(Timed::Undecided(4 * MS))
        );
        assert_eq!(
            s.take(4, 107 * MS, Some(100 * MS)),
            Some(Timed::Undecided(7 * MS)),
            "max + ε itself is not past it"
        );
        assert_eq!(
            s.take(5, 108 * MS, Some(100 * MS)),
            Some(Timed::Over(8 * MS))
        );
        assert_eq!((s.over, s.undecided), (1, 3));
    }

    /// A take read before its publish waits for it, and one whose publish
    /// never comes is dropped unjudged at the settle.
    #[test]
    fn a_take_waits_for_its_publish_and_expires_unjudged() {
        let mut s = sub(5, 0);
        assert_eq!(s.take(1, 110 * MS, None), None);
        assert_eq!(s.take(2, 111 * MS, None), None);
        assert_eq!(
            s.publish(1, 100 * MS),
            vec![(Timed::Over(10 * MS), 110 * MS)]
        );
        s.expire(111 * MS + SETTLE_NS - 1, false);
        assert_eq!(s.unpaired, 0);
        s.expire(111 * MS + SETTLE_NS, false);
        assert_eq!((s.unpaired, s.timed), (1, 1));
        assert!(s.publish(2, 105 * MS).is_empty(), "expired takes are gone");
    }

    /// Past [`PENDING_MAX`] waiting takes the oldest is dropped, and
    /// counted as dropped, not as a take whose publish never came.
    #[test]
    fn a_take_dropped_past_the_pending_cap_is_counted() {
        let mut s = sub(5, 0);
        for k in 0..PENDING_MAX as u64 + 3 {
            s.take(k, 100 * MS + k, None);
        }
        assert_eq!((s.dropped, s.unpaired, s.timed), (3, 0, 0));
        assert!(s.publish(0, 100 * MS).is_empty(), "the oldest went");
        assert_eq!(s.publish(3, 100 * MS).len(), 1);
    }
}
