//! rclcpp's intra-process deliveries, paired from the interceptor's
//! tracepoint events (#364 W2; the `.so` side is
//! `play_launch_interception/src/intra.rs`).
//!
//! Per intra-process subscription, each message provided to its buffer is
//! an `IntraEnqueue` (its guard condition triggered) and each delivery an
//! `IntraTake` (its callback started on an intra-process message). The
//! buffer is first in, first out, so a take is paired with the oldest
//! enqueue still queued; the time between them is the delivery latency
//! (publish to the start of the callback). A keep-last buffer drops its
//! oldest message when full, so at each take the queue is cut to the
//! history depth, and what is cut was lost. `take_data`'s own re-trigger is withdrawn by its
//! time (`IntraWithdraw`). Only the guard condition created with the
//! subscription is mapped, so a trigger of any other counts for nothing.
//!
//! No stamp: Humble's tracepoints pass no message pointer.

use std::collections::{HashMap, VecDeque};

/// A queue cap for a history the run does not know (keep-all, or no QoS
/// seen): enough for any real buffer, and a bound on memory.
const UNKNOWN_DEPTH: usize = 4096;

#[derive(Debug, Default)]
struct Queue {
    pending: VecDeque<u64>,
    /// History depth, when known and keep-last.
    depth: Option<usize>,
    /// Messages cut from a full keep-last buffer.
    overwritten: u64,
    /// Takes with nothing queued: an enqueue lost to ring overflow, or one
    /// made before the subscription was bound.
    unpaired: u64,
}

/// Intra-process subscriptions of the run, keyed `(child, rcl handle)`.
#[derive(Debug, Default)]
pub(crate) struct IntraBook {
    queues: HashMap<(usize, u64), Queue>,
}

impl IntraBook {
    pub(crate) fn bind(&mut self, key: (usize, u64), depth: Option<usize>) {
        self.queues.entry(key).or_default().depth = depth;
    }

    pub(crate) fn enqueue(&mut self, key: (usize, u64), at_ns: u64) {
        let Some(q) = self.queues.get_mut(&key) else {
            return;
        };
        q.pending.push_back(at_ns);
        // A memory bound only: the buffer's own depth is applied at the
        // take, after any re-trigger among these was withdrawn.
        while q.pending.len() > UNKNOWN_DEPTH {
            q.pending.pop_front();
            q.overwritten += 1;
        }
    }

    pub(crate) fn withdraw(&mut self, key: (usize, u64), enqueued_ns: u64) {
        let Some(q) = self.queues.get_mut(&key) else {
            return;
        };
        if let Some(i) = q.pending.iter().rposition(|&t| t == enqueued_ns) {
            q.pending.remove(i);
        }
    }

    /// The delivery latency of a take, ns; `None` when nothing was queued.
    pub(crate) fn take(&mut self, key: (usize, u64), at_ns: u64) -> Option<u64> {
        let q = self.queues.get_mut(&key)?;
        // A keep-last buffer holds its depth: what was queued past it was
        // overwritten before this take.
        let cap = q.depth.unwrap_or(UNKNOWN_DEPTH).max(1);
        while q.pending.len() > cap {
            q.pending.pop_front();
            q.overwritten += 1;
        }
        match q.pending.pop_front() {
            Some(t) => Some(at_ns.saturating_sub(t)),
            None => {
                q.unpaired += 1;
                None
            }
        }
    }

    /// Messages a full keep-last buffer dropped, and takes left unpaired.
    pub(crate) fn counts(&self, key: (usize, u64)) -> Option<(u64, u64)> {
        self.queues.get(&key).map(|q| (q.overwritten, q.unpaired))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// First in, first out; a withdrawn re-trigger is not a message; a full
    /// keep-last buffer drops its oldest; an unbound key counts nothing.
    #[test]
    fn deliveries_pair_first_in_first_out() {
        let mut b = IntraBook::default();
        let k = (0, 7);
        b.enqueue(k, 1);
        assert_eq!(b.take(k, 2), None, "unbound: nothing");
        b.bind(k, Some(2));
        b.enqueue(k, 10);
        b.enqueue(k, 20);
        assert_eq!(b.take(k, 30), Some(20), "first in, first out");
        // A re-trigger among a full buffer's enqueues is withdrawn before
        // the depth is applied, so it overwrites nothing.
        b.enqueue(k, 40);
        b.enqueue(k, 45);
        b.withdraw(k, 45);
        assert_eq!(b.take(k, 50), Some(30));
        assert_eq!(b.take(k, 60), Some(20));
        assert_eq!(b.take(k, 70), None, "nothing queued");
        assert_eq!(b.counts(k), Some((0, 1)));
        b.enqueue(k, 80);
        b.enqueue(k, 90);
        b.enqueue(k, 100);
        assert_eq!(b.take(k, 110), Some(20), "the oldest kept is 90");
        assert_eq!(b.counts(k), Some((1, 1)), "the depth-2 buffer dropped 80");
    }
}
