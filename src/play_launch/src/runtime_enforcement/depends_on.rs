//! `topics.<a>.depends_on: <b>` at run time (rlm v0.3.48, #259, ledger row
//! P5d).
//!
//! A sample of `a` is usable only after the latest sample of `b`. Putting the
//! stream back together is the application's, and which `b` sample one `a`
//! sample needs is not in any event, so the one thing judged here is the
//! first: a node that takes a sample of `a` while it has taken no sample of
//! `b` at all has a sample it cannot use. That is a violation only once `b`
//! exists, i.e. some publisher has sent it in this run; before that the take
//! is unverified, logged once, never a violation.

use std::collections::HashSet;

/// What one take of a dependent topic shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    /// The node had taken a sample of `b` before.
    Usable,
    /// `b` had been published, and this node had taken none of it.
    Unusable,
    /// No sample of `b` was published yet, or the take's node is unknown:
    /// nothing can be said.
    Unverified,
}

#[derive(Debug, Default)]
pub struct Watch {
    /// (node hash, topic hash) of every take by a known node.
    taken: HashSet<(u64, u64)>,
    /// Topics some publisher sent in this run.
    published: HashSet<u64>,
}

impl Watch {
    pub fn publish(&mut self, topic: u64) {
        self.published.insert(topic);
    }

    /// A take of `topic` by `node` (`None` when its owner is unknown).
    /// `needs` is the topic `topic` depends on, if it depends on one.
    pub fn take(&mut self, node: Option<u64>, topic: u64, needs: Option<u64>) -> Option<Verdict> {
        if let Some(n) = node {
            self.taken.insert((n, topic));
        }
        let needs = needs?;
        Some(match node {
            Some(n) if self.taken.contains(&(n, needs)) => Verdict::Usable,
            Some(_) if self.published.contains(&needs) => Verdict::Unusable,
            _ => Verdict::Unverified,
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
    fn a_dependent_sample_before_any_of_its_topic_is_unusable_once_that_topic_exists() {
        let mut w = Watch::default();
        // No key frame published yet: unverified, not a violation.
        assert_eq!(
            w.take(Some(NODE), DELTA, Some(KEY)),
            Some(Verdict::Unverified)
        );
        w.publish(KEY);
        // Key frames exist and this node has none.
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
    }
}
