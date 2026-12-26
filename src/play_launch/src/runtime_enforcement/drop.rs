//! Loss at run time, settled per message (contract-semantics.md 4.3).
//!
//! Two users. An event chain's `miss { max, in, max_consecutive }` is a
//! weakly-hard window over its activations ([`DropBound`], [`LossWindow`],
//! fed by `timing::MissMonitor`). A `lossless` topic (rlm v0.3.48, register
//! K35) may lose no sample at all ([`LossMonitor`]). A sample published at
//! `tp` is settled at each subscription at `tp` + that subscription's own
//! `max_latency` (contract-semantics.md 4.3, as of rlm fd90ff0): taken by
//! then, it is delivered; a later take is late, and late counts as lost.
//! Every process has its own ring and they drain in turn, so a take may be
//! read after its publish. The decision waits until every ring has been read
//! past the publish plus that `max_latency` (`LossMonitor::settle`, #33);
//! over a link whose clocks are not synced, where only a sample never taken
//! is lost, it waits [`SETTLE_NS`]. A subscription with no `max_latency` is not
//! judged at all ([`LateBound`] absent; the caller says
//! `lossless-unverified`), never given a constant bound. A sample is
//! identified by its `header.stamp`. A type without one is identified by
//! its writer's GID and publication sequence number where the middleware
//! gives them (#329, `interception::sample`); there a sample counts for a
//! subscription only from the first one it took from that writer, and a
//! subscription whose takes carry no number (Cyclone DDS, a content filter)
//! is judged by nothing. A topic whose samples have neither cannot be
//! monitored this way and says so once rather than reading as loss-free.

use std::collections::{HashMap, VecDeque};

use crate::interception::sample::{SampleTag, Status};

/// How long a publish waits for its takes over a link whose clocks are not
/// synced, where no bound says when a take is too late: the ring-drain
/// allowance. It decides when a sample is judged, never whether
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
    /// Still not taken when the run ended and every ring was drained.
    Never,
    /// Not taken when it was settled, `waited_ns` after its publish (read
    /// up to, on a timed link; on the local clock, on an untimed one). A
    /// take may still follow, and would be late, so this says only what was
    /// seen, never that the sample was not delivered (#199). `timed` says
    /// whether the wait was the subscription's `max_latency` (synced clocks)
    /// or the settle window (an untimed link, where a late take is on time).
    NotTaken { waited_ns: u64, timed: bool },
    /// Taken this long after its publish, past the bound.
    Late { latency_ns: u64 },
    /// Taken this long after its publish, within the clocks' offset of the
    /// bound: on time or late depending on how the clocks differ, so the
    /// verdict is unverified, never a violation (rlm v0.3.66, #108).
    Undecided { latency_ns: u64 },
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
    /// ε, the bound on the offset between the two ends' clocks; 0 where
    /// they share one.
    pub offset_ns: u64,
}

impl LateBound {
    /// Whether a take `latency_ns` after its publish is on time (rlm
    /// `conformance::on_time`, #108): on time within `max_latency - ε`, late
    /// past `max_latency + ε`, `None` (undecided) between. Across a link whose
    /// clocks are neither synchronised nor bounded by an ε, every take is on
    /// time.
    pub fn on_time(&self, latency_ns: u64) -> Option<bool> {
        if !self.timed {
            return Some(true);
        }
        if latency_ns <= self.max_latency_ns.saturating_sub(self.offset_ns) {
            Some(true)
        } else if latency_ns > self.max_latency_ns.saturating_add(self.offset_ns) {
            Some(false)
        } else {
            None
        }
    }
}

/// Per-topic state of a `lossless` topic.
#[derive(Debug, Default)]
pub struct LossMonitor {
    /// (stamp or sample key, publish time, subscriptions already decided,
    /// identified by a sample id rather than a stamp), oldest first.
    pending: VecDeque<(u64, u64, Vec<u64>, bool)>,
    /// Subscription handle -> writer (`gid32`) -> the first sequence number
    /// it took from that writer (#329): a sample counts for it from there.
    first_seq: HashMap<u64, HashMap<u32, u32>>,
    /// Subscriptions whose takes carry no sample id, and why: judged by
    /// nothing (#329).
    blind: HashMap<u64, Status>,
    /// Writers whose ids stopped being the middleware's (a failed publish
    /// another had passed, #329): none of their samples is judged.
    unordered: std::collections::HashSet<u32>,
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
            Some(s) => self.pending.push_back((s, now_ns, Vec::new(), false)),
            None => self.unstamped = true,
        }
    }

    /// A publish of an unstamped type, named by its sample id (#329).
    pub fn publish_sample(&mut self, tag: SampleTag, now_ns: u64) {
        match tag.status {
            Status::Identified => self
                .pending
                .push_back((tag.key(), now_ns, Vec::new(), true)),
            // A failed publish another had passed: the middleware gave the
            // later write this number, so from it on the writer's ids may
            // name other writes. Judging them could report a loss that did
            // not happen; dropping them can only miss one.
            Status::Unordered => {
                self.pending.retain(|(k, _, _, by)| {
                    !(*by && (k >> 32) as u32 == tag.gid32 && *k as u32 >= tag.seq)
                });
                self.unordered.insert(tag.gid32);
                self.unstamped = true;
            }
            // Its call failed: nothing was written under this id.
            Status::Withdrawn => {
                if let Some(i) = self
                    .pending
                    .iter()
                    .rposition(|(k, _, _, by)| *by && *k == tag.key())
                {
                    self.pending.remove(i);
                }
            }
            _ => self.unstamped = true,
        }
    }

    /// A take of an unstamped type (#329). Returns why the subscription is
    /// now judged by nothing, the first time its take carries no id.
    pub fn take_sample(&mut self, sub: u64, tag: SampleTag, now_ns: u64) -> Option<Status> {
        if self.blind.contains_key(&sub) {
            return None;
        }
        if tag.status != Status::Identified {
            self.blind.insert(sub, tag.status);
            self.subs.remove(&sub);
            self.taken.remove(&sub);
            self.first_seq.remove(&sub);
            return Some(tag.status);
        }
        self.subs.entry(sub).or_insert(now_ns);
        if self.unordered.contains(&tag.gid32) {
            return None;
        }
        self.first_seq
            .entry(sub)
            .or_default()
            .entry(tag.gid32)
            .or_insert(tag.seq);
        self.taken
            .entry(sub)
            .or_default()
            .entry(tag.key())
            .or_insert(now_ns);
        None
    }

    pub fn take(&mut self, sub: u64, stamp: Option<u64>, now_ns: u64) {
        if self.blind.contains_key(&sub) {
            return;
        }
        self.subs.entry(sub).or_insert(now_ns);
        if let Some(s) = stamp {
            self.taken
                .entry(sub)
                .or_default()
                .entry(s)
                .or_insert(now_ns);
        }
    }

    /// Whether a writer's ids stopped being the middleware's (#329): its
    /// takes cannot be paired with their publishes.
    pub fn is_unordered(&self, gid32: u32) -> bool {
        self.unordered.contains(&gid32)
    }

    /// The subscriptions charged on this topic.
    pub fn subscriptions(&self) -> impl Iterator<Item = u64> + '_ {
        self.subs.keys().copied()
    }

    /// Settle what is decided and return each loss as (subscription,
    /// stamp, how, breach instant). A subscription is judged against
    /// `bound_of(sub)`; one with no bound is not judged.
    ///
    /// `read_to_ns` is the instant up to which every ring has been read: a
    /// take before it has been observed (`RuleEngine::tick` is called with
    /// the start of a complete sweep). So a publish is decided for a
    /// subscription whose clocks are synced once `read_to_ns` reaches the
    /// publish plus its `max_latency`: a take before then has been seen, and
    /// a later one is late, which counts as lost anyway. That reports a loss
    /// one sweep after its breach (#33). Over a link whose clocks are not
    /// synced every take is on time, so a sample is lost only if it is never
    /// taken, and that waits [`SETTLE_NS`] (the settle window is the
    /// detection delay there). With `all_read` (the run has ended and every
    /// ring is drained, #81) the window is not waited for either; a bound
    /// that has not passed by the end is left unjudged.
    pub fn settle(
        &mut self,
        now_ns: u64,
        read_to_ns: u64,
        all_read: bool,
        bound_of: impl Fn(u64) -> Option<LateBound>,
    ) -> Vec<(u64, u64, Lost, Option<u64>)> {
        let bounds: HashMap<u64, Option<LateBound>> =
            self.subs.keys().map(|&s| (s, bound_of(s))).collect();
        let due_for = |b: &LateBound, pub_ns: u64| {
            let by = pub_ns
                .saturating_add(b.max_latency_ns)
                .saturating_add(b.offset_ns);
            if b.timed || all_read {
                read_to_ns >= by
            } else {
                now_ns.saturating_sub(pub_ns) >= b.max_latency_ns.max(SETTLE_NS)
            }
        };
        let mut out = Vec::new();
        let mut k = 0;
        while k < self.pending.len() {
            let forced = self.pending.len() > MAX_PENDING && k == 0;
            let (stamp, pub_ns, ref mut done, by_sample) = self.pending[k];
            let mut open = 0;
            let mut any_due = false;
            for (&sub, &from_ns) in &self.subs {
                // Published before the subscription was charged: not its.
                if pub_ns < from_ns || done.contains(&sub) {
                    continue;
                }
                // By sample id, a writer's samples count for a subscription
                // from the first it took from that writer (#329): before
                // that, or from a writer it never took from, not its.
                if by_sample {
                    let (gid, seq) = ((stamp >> 32) as u32, stamp as u32);
                    let first = self.first_seq.get(&sub).and_then(|m| m.get(&gid));
                    if first.is_none_or(|&f| seq < f) {
                        if forced
                            || bounds
                                .get(&sub)
                                .copied()
                                .flatten()
                                .is_none_or(|b| due_for(&b, pub_ns))
                        {
                            done.push(sub);
                        } else {
                            open += 1;
                        }
                        continue;
                    }
                }
                let Some(bound) = bounds.get(&sub).copied().flatten() else {
                    continue;
                };
                if !forced && !due_for(&bound, pub_ns) {
                    open += 1;
                    continue;
                }
                any_due = true;
                done.push(sub);
                let took = self.taken.get_mut(&sub).and_then(|t| t.remove(&stamp));
                let lost = match took.map(|at| at.saturating_sub(pub_ns)) {
                    None if all_read => Some(Lost::Never),
                    None => {
                        let seen_to = if bound.timed { read_to_ns } else { now_ns };
                        Some(Lost::NotTaken {
                            waited_ns: seen_to.saturating_sub(pub_ns),
                            timed: bound.timed,
                        })
                    }
                    Some(_) if !bound.timed => None,
                    Some(latency_ns)
                        if latency_ns > bound.max_latency_ns.saturating_add(bound.offset_ns) =>
                    {
                        Some(Lost::Late { latency_ns })
                    }
                    Some(latency_ns)
                        if latency_ns > bound.max_latency_ns.saturating_sub(bound.offset_ns) =>
                    {
                        Some(Lost::Undecided { latency_ns })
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
            if open == 0 {
                for t in self.taken.values_mut() {
                    t.remove(&stamp);
                }
                self.pending.remove(k);
                continue;
            }
            // For each subscription the publish-plus-bound grows with the
            // publish, so where nothing was decided nothing later is.
            if !any_due {
                break;
            }
            k += 1;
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
        let v = m.settle(40 + SETTLE_NS, 40 + SETTLE_NS, false, |_| Some(bound(30)));
        assert_eq!(
            v,
            vec![
                (
                    7,
                    2,
                    Lost::NotTaken {
                        waited_ns: 40 + SETTLE_NS - 30,
                        timed: true
                    },
                    Some(60)
                ),
                (7, 3, Lost::Late { latency_ns: 50 }, Some(70))
            ]
        );
    }

    fn tag(gid32: u32, seq: u32) -> SampleTag {
        SampleTag {
            status: Status::Identified,
            gid32,
            seq,
        }
    }

    fn lost_seqs(v: &[(u64, u64, Lost, Option<u64>)]) -> Vec<(u64, u32)> {
        v.iter().map(|(s, k, _, _)| (*s, *k as u32)).collect()
    }

    /// #329: an unstamped type's samples are named by writer and number,
    /// and one the subscription never took is lost, as a stamped one is.
    #[test]
    fn a_sample_named_by_its_number_and_never_taken_is_lost() {
        let mut m = LossMonitor::default();
        m.subscribe(7, 0);
        for seq in 1..=5 {
            m.publish_sample(tag(0xA, seq), u64::from(seq) * 10);
        }
        for seq in [1, 2, 4, 5] {
            assert_eq!(
                m.take_sample(7, tag(0xA, seq), u64::from(seq) * 10 + 5),
                None
            );
        }
        let v = m.settle(10 * SETTLE_NS, 10 * SETTLE_NS, false, |_| Some(bound(30)));
        assert_eq!(lost_seqs(&v), vec![(7, 3)]);
        assert!(!m.unstamped);
    }

    /// #329: a writer's samples count for a subscription from the first it
    /// took from that writer; a writer that restarts has a new GID, so a new
    /// first, never a loss for the samples before it.
    #[test]
    fn a_writers_samples_count_from_the_first_taken_and_a_restart_starts_anew() {
        let mut m = LossMonitor::default();
        m.subscribe(7, 0);
        for seq in 1..=4 {
            m.publish_sample(tag(0xA, seq), u64::from(seq) * 10);
        }
        m.take_sample(7, tag(0xA, 3), 35);
        m.take_sample(7, tag(0xA, 4), 45);
        // The writer restarts: new GID, numbers from 1 again.
        for seq in 1..=3 {
            m.publish_sample(tag(0xB, seq), 100 + u64::from(seq) * 10);
        }
        m.take_sample(7, tag(0xB, 2), 125);
        m.take_sample(7, tag(0xB, 3), 135);
        let v = m.settle(10 * SETTLE_NS, 10 * SETTLE_NS, false, |_| Some(bound(30)));
        assert!(v.is_empty(), "{v:?}");
        // Negative control: the same with a gap after the first take.
        let mut m = LossMonitor::default();
        m.subscribe(7, 0);
        for seq in 1..=4 {
            m.publish_sample(tag(0xA, seq), u64::from(seq) * 10);
        }
        m.take_sample(7, tag(0xA, 1), 15);
        m.take_sample(7, tag(0xA, 4), 45);
        let v = m.settle(10 * SETTLE_NS, 10 * SETTLE_NS, false, |_| Some(bound(30)));
        assert_eq!(lost_seqs(&v), vec![(7, 2), (7, 3)]);
    }

    /// #329: a take without a number (Cyclone DDS, a content filter, no
    /// info) leaves its subscription judged by nothing, said once.
    #[test]
    fn a_subscription_whose_takes_carry_no_number_is_judged_by_nothing() {
        for why in [Status::NoSequence, Status::Filtered, Status::NoInfo] {
            let mut m = LossMonitor::default();
            m.subscribe(7, 0);
            m.publish_sample(tag(0xA, 1), 10);
            m.publish_sample(tag(0xA, 2), 20);
            assert_eq!(
                m.take_sample(
                    7,
                    SampleTag {
                        status: why,
                        gid32: 0,
                        seq: 0
                    },
                    15
                ),
                Some(why)
            );
            assert_eq!(
                m.take_sample(
                    7,
                    SampleTag {
                        status: why,
                        gid32: 0,
                        seq: 0
                    },
                    25
                ),
                None
            );
            m.take(7, None, 30);
            let v = m.settle(10 * SETTLE_NS, 10 * SETTLE_NS, true, |_| Some(bound(30)));
            assert!(v.is_empty(), "{why:?}: {v:?}");
        }
    }

    /// #329: a publish whose call failed is withdrawn, and a publisher
    /// whose middleware numbers nothing leaves the topic unidentified.
    #[test]
    fn a_withdrawn_publish_is_none_and_an_unnumbered_one_is_unidentified() {
        let mut m = LossMonitor::default();
        m.subscribe(7, 0);
        m.publish_sample(tag(0xA, 1), 10);
        m.publish_sample(
            SampleTag {
                status: Status::Withdrawn,
                ..tag(0xA, 1)
            },
            11,
        );
        m.take_sample(7, tag(0xA, 0), 5);
        assert!(
            m.settle(10 * SETTLE_NS, 10 * SETTLE_NS, true, |_| Some(bound(30)))
                .is_empty()
        );
        assert!(!m.unstamped);
        m.publish_sample(
            SampleTag {
                status: Status::NoSequence,
                gid32: 0,
                seq: 0,
            },
            20,
        );
        assert!(m.unstamped);
    }

    /// #329: a failed publish that another had passed makes the writer's
    /// later ids unreliable. The publish that took the failed number in
    /// the middleware (`B`, counted 6, written as 5) must not read as
    /// lost: from the failed number on, nothing of that writer is judged,
    /// so the race can only miss a loss.
    #[test]
    fn an_unordered_withdrawal_can_only_miss_a_loss() {
        let mut m = LossMonitor::default();
        m.subscribe(7, 0);
        for seq in 1..=6 {
            m.publish_sample(tag(0xA, seq), u64::from(seq) * 10);
        }
        m.publish_sample(
            SampleTag {
                status: Status::Unordered,
                ..tag(0xA, 5)
            },
            61,
        );
        // The middleware numbered B's write 5; 1..=4 were taken.
        for seq in 1..=5 {
            m.take_sample(7, tag(0xA, seq), u64::from(seq) * 10 + 5);
        }
        let v = m.settle(10 * SETTLE_NS, 10 * SETTLE_NS, true, |_| Some(bound(30)));
        assert!(v.is_empty(), "{v:?}");
        // Negative control: read as an ordinary withdrawal, id 6 (B) is
        // never taken and reads as lost: the false violation avoided.
        let mut m = LossMonitor::default();
        m.subscribe(7, 0);
        for seq in 1..=6 {
            m.publish_sample(tag(0xA, seq), u64::from(seq) * 10);
        }
        m.publish_sample(
            SampleTag {
                status: Status::Withdrawn,
                ..tag(0xA, 5)
            },
            61,
        );
        for seq in 1..=5 {
            m.take_sample(7, tag(0xA, seq), u64::from(seq) * 10 + 5);
        }
        let v = m.settle(10 * SETTLE_NS, 10 * SETTLE_NS, true, |_| Some(bound(30)));
        assert_eq!(lost_seqs(&v), vec![(7, 6)]);
    }

    fn bound(ns: u64) -> LateBound {
        LateBound {
            max_latency_ns: ns,
            timed: true,
            offset_ns: 0,
        }
    }

    #[test]
    fn a_sample_published_before_the_subscription_is_charged_is_not_its() {
        let mut m = LossMonitor::default();
        m.publish(Some(1), 0);
        m.subscribe(9, 500);
        m.publish(Some(2), 400);
        assert!(
            m.settle(10 * SETTLE_NS, 10 * SETTLE_NS, false, |_| Some(bound(30)))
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
        let v = m.settle(10 + SETTLE_NS, 10 + SETTLE_NS, false, |s| {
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
        assert!(
            m.settle(10 * SETTLE_NS, 10 * SETTLE_NS, false, |_| None)
                .is_empty()
        );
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
            m.settle(SETTLE_NS + 1, SETTLE_NS + 1, false, |_| Some(bound(two_s)))
                .is_empty()
        );
        assert_eq!(m.pending.len(), 1, "not settled before its max_latency");
        m.take(1, Some(5), SETTLE_NS + SETTLE_NS / 2);
        assert!(
            m.settle(two_s, two_s, false, |_| Some(bound(two_s)))
                .is_empty()
        );
        assert!(m.pending.is_empty());
    }

    /// Each subscription is decided at its own publish plus `max_latency`,
    /// read up to: the 10 ns subscriber's loss is out while the 1 s one is
    /// still open, and the publish stays until both are decided.
    #[test]
    fn each_subscription_is_decided_at_its_own_bound() {
        let mut m = LossMonitor::default();
        m.subscribe(1, 0);
        m.subscribe(2, 0);
        m.publish(Some(5), 0);
        let b = |s| Some(bound(if s == 1 { 10 } else { SETTLE_NS }));
        assert_eq!(
            m.settle(20, 20, false, b),
            vec![(
                1,
                5,
                Lost::NotTaken {
                    waited_ns: 20,
                    timed: true
                },
                Some(10)
            )]
        );
        assert_eq!(m.pending.len(), 1);
        m.take(2, Some(5), 30);
        assert!(m.settle(SETTLE_NS, SETTLE_NS, false, b).is_empty());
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
                offset_ns: 0,
            })
        };
        assert_eq!(
            m.settle(10 + SETTLE_NS, 10 + SETTLE_NS, false, untimed),
            vec![(
                1,
                6,
                Lost::NotTaken {
                    waited_ns: SETTLE_NS,
                    timed: false
                },
                None
            )]
        );
    }

    /// A sample settled while the run goes on is "not taken" for as long as
    /// was seen; only one still untaken once the run has ended and every
    /// ring is drained is "never" taken (#199).
    #[test]
    fn only_a_sample_untaken_at_the_end_is_never_taken() {
        let mut m = LossMonitor::default();
        m.subscribe(1, 0);
        m.publish(Some(5), 0);
        m.publish(Some(6), 100);
        assert_eq!(
            m.settle(50, 50, false, |_| Some(bound(10))),
            vec![(
                1,
                5,
                Lost::NotTaken {
                    waited_ns: 50,
                    timed: true
                },
                Some(10)
            )]
        );
        assert_eq!(
            m.settle(200, 200, true, |_| Some(bound(10))),
            vec![(1, 6, Lost::Never, Some(110))]
        );
    }
}
