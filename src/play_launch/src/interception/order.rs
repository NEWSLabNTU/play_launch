//! Whether a subscription takes one sender's messages in the order they were
//! sent. The response-time analysis counts the runs of a callback one by one
//! in that order (`ros-launch-rt-engine`, #359).
//!
//! A message without a `header.stamp` is named by its writer and its sequence
//! number (`sample.rs`), so its place is known from the take alone. A stamped
//! one is looked up by its stamp among the publishes of its topic, which gives
//! the publisher and the place among its publishes. A stamp that was published
//! twice names no single message and is not judged.
//!
//! The rings are read one after another, so a publish can be read after the take
//! of a message sent later. The interceptor reports a publish before it makes it.
//! So once every ring has been read by a sweep that began after a take, whatever
//! was published before that take is known, and only then is it judged. A stamp
//! published again later is another message, and from then on neither is judged.
//!
//! An event that was lost on the way could be such a publish. Each ring counts
//! what it lost, before the publish it is about, so a sweep knows it in time:
//! from then on no stamped take is judged. What was judged before stands.
//!
//! Not seen: a message whose publish play_launch did not see (another program's),
//! one of a middleware that gives no sequence number (Cyclone DDS) without a
//! stamp, and rclcpp's delivery inside one process, which is paired first in,
//! first out (`intra.rs`) and so takes the order as given.

use super::{
    EventKind, InterceptionEvent,
    latency::stamp_key,
    sample::{SampleTag, Status},
};
use std::collections::{HashMap, HashSet, VecDeque};

/// Stamps kept for each topic.
const STAMPS: usize = 2048;
/// Senders remembered. A writer that starts again is another one, so the half
/// that was quiet longest is forgotten here, with what it sent last. A sender
/// not known to such a subscription can be one of those, so its messages are not
/// judged from then on.
const SENDERS: usize = 8192;
/// Takes waiting to be judged.
const WAITING: usize = 16384;
/// An endpoint: its ring and its handle.
type Endpoint = (usize, u64);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum Sender {
    Publisher(Endpoint),
    Writer(u32),
}

#[derive(Debug, Default)]
struct Stamps {
    /// Each stamp's publisher and the place among its publishes; `None` for one
    /// published twice.
    by: HashMap<u64, Option<(Endpoint, u64)>>,
    kept: VecDeque<u64>,
}

#[derive(Debug)]
struct Waiting {
    sub: Endpoint,
    topic: u64,
    stamp: u64,
    at_ns: u64,
}

/// What was judged of one subscription.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(super) struct Order {
    pub judged: u64,
    /// Takes of a message sent before one that was taken earlier.
    pub out: u64,
    /// Takes of a stamped message whose place among those sent is not known.
    pub unjudged: u64,
    /// Of those, from a sender that may have been forgotten.
    pub forgotten: u64,
    /// Events of the run were lost, so there may be more of each.
    pub lost: bool,
}

#[derive(Debug, Default)]
pub(super) struct OrderBook {
    topics: HashMap<u64, Stamps>,
    /// Publishes read so far, of all publishers: one publisher's are read in
    /// order, so this places each among its own.
    published: u64,
    waiting: VecDeque<Waiting>,
    /// The latest place of each sender's messages that a subscription took, and
    /// when, counted in judged takes.
    latest: HashMap<(Endpoint, Sender), (u64, u64)>,
    /// The subscriptions a sender was forgotten of.
    forgot: HashSet<Endpoint>,
    judged: u64,
    of: HashMap<Endpoint, Order>,
    /// Events were lost, so a stamp's publishes may not all be known.
    lossy: bool,
}

impl OrderBook {
    pub(super) fn observe(&mut self, ring: usize, e: &InterceptionEvent, tag: Option<SampleTag>) {
        let end = (ring, e.handle);
        let stamp = stamp_key(e.stamp_sec, e.stamp_nanosec);
        match e.kind {
            // rcl hands an address out again.
            EventKind::SubscriptionInit => {
                self.latest.retain(|(sub, _), _| *sub != end);
                self.forgot.remove(&end);
            }
            EventKind::Publish => {
                self.published += 1;
                let n = self.published;
                let Some(stamp) = stamp else { return };
                let t = self.topics.entry(e.topic_hash).or_default();
                if let Some(seen) = t.by.get_mut(&stamp) {
                    *seen = None;
                    return;
                }
                if t.kept.len() == STAMPS
                    && let Some(old) = t.kept.pop_front()
                {
                    t.by.remove(&old);
                }
                t.by.insert(stamp, Some((end, n)));
                t.kept.push_back(stamp);
            }
            EventKind::Take => {
                if let Some(tag) = tag.filter(|t| t.status == Status::Identified) {
                    self.judge(end, Sender::Writer(tag.gid32), u64::from(tag.seq));
                } else if let Some(stamp) = stamp {
                    if self.waiting.len() == WAITING
                        && let Some(w) = self.waiting.pop_front()
                    {
                        self.of.entry(w.sub).or_default().unjudged += 1;
                    }
                    self.waiting.push_back(Waiting {
                        sub: end,
                        topic: e.topic_hash,
                        stamp,
                        at_ns: e.monotonic_ns,
                    });
                }
            }
            _ => {}
        }
    }

    /// Every ring was read by a sweep that began at `began_ns`, and `lost`
    /// events of the run did not get here: judge the takes from before it.
    pub(super) fn swept(&mut self, began_ns: u64, lost: u64) {
        self.lossy |= lost > 0;
        while self.waiting.front().is_some_and(|w| w.at_ns < began_ns)
            && let Some(w) = self.waiting.pop_front()
        {
            let sent = self.topics.get(&w.topic).and_then(|t| t.by.get(&w.stamp));
            match sent.copied().flatten().filter(|_| !self.lossy) {
                Some((publisher, n)) => self.judge(w.sub, Sender::Publisher(publisher), n),
                None => self.of.entry(w.sub).or_default().unjudged += 1,
            }
        }
    }

    /// A subscription's takes come here in the order it made them.
    fn judge(&mut self, sub: Endpoint, sender: Sender, sent: u64) {
        self.judged += 1;
        if self.latest.len() >= SENDERS {
            let mut at: Vec<u64> = self.latest.values().map(|(_, at)| *at).collect();
            let half = at.len() / 2;
            let (_, middle, _) = at.select_nth_unstable(half);
            let middle = *middle;
            let forgot = &mut self.forgot;
            self.latest.retain(|(sub, _), (_, at)| {
                let keep = *at >= middle;
                if !keep {
                    forgot.insert(*sub);
                }
                keep
            });
        }
        if self.forgot.contains(&sub) && !self.latest.contains_key(&(sub, sender)) {
            let of = self.of.entry(sub).or_default();
            of.unjudged += 1;
            of.forgotten += 1;
            return;
        }
        let latest = self.latest.entry((sub, sender)).or_default();
        let of = self.of.entry(sub).or_default();
        of.judged += 1;
        of.out += u64::from(sent < latest.0);
        *latest = (latest.0.max(sent), self.judged);
    }

    /// What is known of a subscription by now. A take still waiting is not
    /// judged.
    pub(super) fn of(&self, ring: usize, handle: u64) -> Order {
        let sub = (ring, handle);
        let of = self.of.get(&sub).copied().unwrap_or_default();
        let waiting = self.waiting.iter().filter(|w| w.sub == sub).count() as u64;
        Order {
            unjudged: of.unjudged + waiting,
            lost: self.lossy,
            ..of
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn event(kind: EventKind, handle: u64, stamp: u32, at: u64) -> InterceptionEvent {
        InterceptionEvent {
            kind,
            _pad: [0; 3],
            topic_hash: 7,
            stamp_sec: 0,
            stamp_nanosec: stamp,
            handle,
            monotonic_ns: at,
            cpu_ns: 0,
            tid: 1,
            payload_bytes: 0,
        }
    }

    fn known(judged: u64, out: u64, unjudged: u64) -> Order {
        Order {
            judged,
            out,
            unjudged,
            forgotten: 0,
            lost: false,
        }
    }

    #[test]
    fn a_stamped_message_taken_after_a_later_one_is_counted() {
        let mut b = OrderBook::default();
        let sends = |b: &mut OrderBook, publisher, stamp| {
            b.observe(0, &event(EventKind::Publish, publisher, stamp, 1), None)
        };
        let takes = |b: &mut OrderBook, stamp| {
            b.observe(1, &event(EventKind::Take, 9, stamp, 2), None);
            b.swept(3, 0);
        };
        // Stamps are names here, not times.
        for stamp in [50, 40, 60, 30] {
            sends(&mut b, 1, stamp);
        }
        takes(&mut b, 50);
        takes(&mut b, 40);
        // One lost in between is no wrong order.
        takes(&mut b, 30);
        assert_eq!(b.of(1, 9), known(3, 0, 0));
        takes(&mut b, 60);
        assert_eq!(b.of(1, 9), known(4, 1, 0));
        // Another sender's message has no order against these.
        sends(&mut b, 2, 70);
        sends(&mut b, 1, 80);
        takes(&mut b, 80);
        takes(&mut b, 70);
        assert_eq!(b.of(1, 9), known(6, 1, 0));
        // A stamp sent twice names no single message.
        sends(&mut b, 1, 90);
        sends(&mut b, 1, 90);
        takes(&mut b, 90);
        assert_eq!(b.of(1, 9), known(6, 1, 1));
    }

    /// The rings are read one after another, so a take can be read first.
    #[test]
    fn a_take_read_before_its_publish_waits_and_keeps_its_place() {
        let mut b = OrderBook::default();
        for stamp in [1, 2, 3] {
            b.observe(1, &event(EventKind::Take, 9, stamp, 10), None);
        }
        // This sweep began before they were taken.
        b.swept(10, 0);
        for stamp in [1, 2] {
            b.observe(0, &event(EventKind::Publish, 1, stamp, 5), None);
        }
        assert_eq!(b.of(1, 9), known(0, 0, 3), "none is judged yet");
        // The third was never published where play_launch sees it.
        b.swept(11, 0);
        assert_eq!(b.of(1, 9), known(2, 0, 1));
    }

    /// A state sent again with its old stamp. Its second publish can be read
    /// after the take of it, and the first must not stand in for it then.
    #[test]
    fn a_stamp_sent_again_is_never_a_wrong_order() {
        for late in [false, true] {
            let mut b = OrderBook::default();
            let publish = |b: &mut OrderBook, stamp, at| {
                b.observe(0, &event(EventKind::Publish, 1, stamp, at), None)
            };
            let take = |b: &mut OrderBook, stamp, at| {
                b.observe(1, &event(EventKind::Take, 9, stamp, at), None);
                // Reads what came before it, if it has been read at all.
                b.swept(at, 0);
            };
            publish(&mut b, 1, 10);
            publish(&mut b, 2, 20);
            take(&mut b, 1, 11);
            take(&mut b, 2, 21);
            if !late {
                publish(&mut b, 1, 30);
            }
            take(&mut b, 1, 31);
            if late {
                publish(&mut b, 1, 30);
            }
            b.swept(32, 0);
            // The first take of it was judged in the sweep before.
            assert_eq!(b.of(1, 9), known(2, 0, 1), "{late}");
        }
        // The first message is judged, then the stamp is sent again: what was
        // judged stands, and the second message is not.
        let mut b = OrderBook::default();
        for stamp in [1, 2] {
            b.observe(0, &event(EventKind::Publish, 1, stamp, 10), None);
            b.observe(1, &event(EventKind::Take, 9, stamp, 11), None);
        }
        b.swept(12, 0);
        assert_eq!(b.of(1, 9), known(2, 0, 0));
        b.observe(0, &event(EventKind::Publish, 1, 1, 13), None);
        b.observe(1, &event(EventKind::Take, 9, 1, 14), None);
        b.swept(15, 0);
        assert_eq!(b.of(1, 9), known(2, 0, 1));
    }

    #[test]
    fn a_message_is_late_however_many_were_taken_since() {
        let mut b = OrderBook::default();
        for stamp in 1..=101 {
            b.observe(0, &event(EventKind::Publish, 1, stamp, 5), None);
        }
        for stamp in (2..=101).chain([1]) {
            b.observe(1, &event(EventKind::Take, 9, stamp, 10), None);
        }
        b.swept(11, 0);
        assert_eq!(b.of(1, 9), known(101, 1, 0));
    }

    #[test]
    fn a_writer_that_starts_again_and_again_is_forgotten() {
        let mut b = OrderBook::default();
        let mut takes = |gid32, seq| {
            let tag = SampleTag {
                status: Status::Identified,
                gid32,
                seq,
            };
            b.observe(1, &event(EventKind::Take, 9, 0, 2), Some(tag));
            assert!(b.latest.len() <= SENDERS);
            b.of(1, 9)
        };
        for gid32 in 1..20_000 {
            takes(gid32, 5);
            // One that goes on is not.
            assert_eq!(takes(0, gid32).out, 0);
        }
        assert_eq!(takes(0, 1).out, 1);
        // The first writer comes back with an older message, and then a newer
        // one: neither can be judged.
        let before = takes(0, 20_000);
        assert!(before.forgotten > 0);
        for seq in [1, 9] {
            takes(1, seq);
        }
        let after = takes(0, 20_001);
        assert_eq!(after.forgotten, before.forgotten + 2);
        assert_eq!((after.judged, after.out), (before.judged + 1, 1));
    }

    /// A lost publish could be a second one of a stamp.
    #[test]
    fn nothing_stamped_is_judged_once_events_were_lost() {
        let mut b = OrderBook::default();
        for stamp in 1..=4 {
            b.observe(0, &event(EventKind::Publish, 1, stamp, 5), None);
        }
        for stamp in [3, 2] {
            b.observe(1, &event(EventKind::Take, 9, stamp, 10), None);
        }
        b.swept(11, 0);
        assert_eq!(b.of(1, 9), known(2, 1, 0));
        b.observe(1, &event(EventKind::Take, 9, 1, 20), None);
        b.swept(21, 1);
        // What was found before stands.
        let lost = |judged| Order {
            lost: true,
            ..known(judged, 1, 1)
        };
        assert_eq!(b.of(1, 9), lost(2));
        // A number still tells.
        let tag = SampleTag {
            status: Status::Identified,
            gid32: 5,
            seq: 1,
        };
        b.observe(1, &event(EventKind::Take, 9, 0, 22), Some(tag));
        assert_eq!(b.of(1, 9), lost(3));
    }

    #[test]
    fn an_unstamped_message_is_placed_by_its_writers_number() {
        let mut b = OrderBook::default();
        let mut takes = |status, gid32, seq| {
            let tag = SampleTag { status, gid32, seq };
            b.observe(1, &event(EventKind::Take, 9, 0, 2), Some(tag));
            b.of(1, 9)
        };
        takes(Status::Identified, 5, 1);
        takes(Status::Identified, 6, 9);
        assert_eq!(takes(Status::Identified, 5, 3), known(3, 0, 0));
        assert_eq!(takes(Status::Identified, 5, 2).out, 1);
        assert_eq!(takes(Status::NoSequence, 5, 1).judged, 4);
    }
}
