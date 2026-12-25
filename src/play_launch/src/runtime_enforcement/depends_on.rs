//! `topics.<a>.depends_on: <b>` at run time (rlm v0.3.48, #259, ledger row
//! P5d).
//!
//! A sample of `a` is usable only after the latest sample of `b`. Putting the
//! stream back together is the application's, and which `b` sample one `a`
//! sample needs is not in any event, so the one thing judged here is the
//! first: a node that takes a sample of `a` while it has taken no sample of
//! `b` at all has a sample it cannot use. That is a violation only once `b`
//! was available to that node: a sample of `b` was published after the
//! node's own subscription to `b` was created, plus the discovery allowance
//! (as `outage.rs` charges a subscription). Before that, a subscription not
//! yet created or matched explains the missing `b`, so the take is
//! unverified, logged once, never a violation.

use std::collections::{HashMap, HashSet};

/// What one take of a dependent topic shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// The node had taken a sample of `b` before.
    Usable,
    /// A sample of `b` was published after this node's subscription to it
    /// was matched, and the node had taken none of `b`.
    Unusable,
    /// No sample of `b` was published yet, or the take's node is unknown:
    /// nothing can be said.
    Unverified,
}

#[derive(Debug, Default)]
pub struct Watch {
    /// (node hash, topic hash) of every take by a known node.
    taken: HashSet<(u64, u64)>,
    /// (node hash, topic hash) -> when the node's subscription to the topic
    /// is matched at the latest: its creation plus the discovery allowance.
    ready: HashMap<(u64, u64), u64>,
    /// Topic hash -> its latest publish.
    published: HashMap<u64, u64>,
}

impl Watch {
    pub fn publish(&mut self, topic: u64, at: u64) {
        self.published.insert(topic, at);
    }

    /// `node` created a subscription to `topic` at `at`; it is matched by
    /// `at + allowance` at the latest. The first one counts.
    pub fn subscribe(&mut self, node: u64, topic: u64, at: u64, allowance: u64) {
        self.ready
            .entry((node, topic))
            .or_insert(at.saturating_add(allowance));
    }

    /// A take of `topic` by `node` (`None` when its owner is unknown).
    /// `needs` is the topic `topic` depends on, if it depends on one.
    pub fn take(&mut self, node: Option<u64>, topic: u64, needs: Option<u64>) -> Option<Verdict> {
        if let Some(n) = node {
            self.taken.insert((n, topic));
        }
        let needs = needs?;
        let Some(n) = node else {
            return Some(Verdict::Unverified);
        };
        if self.taken.contains(&(n, needs)) {
            return Some(Verdict::Usable);
        }
        let available = match (self.ready.get(&(n, needs)), self.published.get(&needs)) {
            (Some(ready), Some(sent)) => sent >= ready,
            _ => false,
        };
        Some(if available {
            Verdict::Unusable
        } else {
            Verdict::Unverified
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const KEY: u64 = 1;
    const DELTA: u64 = 2;
    const NODE: u64 = 7;

    #[test]
    fn a_dependent_sample_before_any_of_its_topic_is_unusable_once_that_topic_reached_it() {
        let mut w = Watch::default();
        // Key frames sent before the viewer's key subscription exists.
        w.publish(KEY, 5);
        w.subscribe(NODE, KEY, 10, 100);
        assert_eq!(
            w.take(Some(NODE), DELTA, Some(KEY)),
            Some(Verdict::Unverified),
            "the subscription was not there yet"
        );
        // A key frame inside the discovery allowance: still not a fact.
        w.publish(KEY, 50);
        assert_eq!(
            w.take(Some(NODE), DELTA, Some(KEY)),
            Some(Verdict::Unverified)
        );
        // Past it: the viewer should have one, and has none.
        w.publish(KEY, 120);
        assert_eq!(
            w.take(Some(NODE), DELTA, Some(KEY)),
            Some(Verdict::Unusable)
        );
        // Another node's key frame does not count for this one.
        assert_eq!(w.take(Some(99), KEY, None), None);
        assert_eq!(
            w.take(Some(NODE), DELTA, Some(KEY)),
            Some(Verdict::Unusable)
        );
        // Negative control: once it took one, its deltas are usable.
        assert_eq!(w.take(Some(NODE), KEY, None), None);
        assert_eq!(w.take(Some(NODE), DELTA, Some(KEY)), Some(Verdict::Usable));
        // A take whose node is unknown is never judged.
        assert_eq!(w.take(None, DELTA, Some(KEY)), Some(Verdict::Unverified));
        // A node with no subscription to the key topic is never judged here
        // (`check` names it, depends-on-unread).
        w.publish(KEY, 500);
        assert_eq!(w.take(Some(3), DELTA, Some(KEY)), Some(Verdict::Unverified));
    }
}
