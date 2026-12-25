//! An event chain's outage at its end, judged on fresh data (#269, ledger
//! row P5a).
//!
//! A chain's loss is the `max_outage` of its last subscribers (ros-contract
//! v0.3.48). `outage-runtime` judges each of them on its own takes, so it
//! does not see an end that keeps taking while the chain's input is silent:
//! a timer node republishing a cached input gives on-time takes of stale
//! data. Here a take at the end is FRESH when it carries a stamp its input
//! published after the input sample the previous fresh take carried, and the
//! chain's outage is the time between fresh takes.
//!
//! Only a chain that carries stamps can be judged: a subscription is judged
//! from its first fresh take on, which shows its outputs carry an input's
//! stamp. One that took [`super::STAMP_EVIDENCE_OUTPUTS`] samples and none
//! fresh is `chain-outage-unverified`, never a violation. A take whose input
//! publish is not read yet (another process's ring) waits for it, up to
//! 1 s, and the end is judged up to the oldest waiting take, never past it.

use std::collections::{HashMap, VecDeque};

/// How long a take may wait for its input publish to be read.
const WAIT_NS: u64 = 1_000_000_000;

#[derive(Debug, Default)]
struct End {
    bound_ns: u64,
    /// The last fresh take, and the input publish it carried.
    last_fresh_ns: Option<u64>,
    last_input_pub_ns: u64,
    /// Takes not yet resolved: (stamp, take time).
    pending: VecDeque<(u64, u64)>,
    takes: u32,
    in_episode: bool,
}

/// One outage episode at a chain's end.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Breach {
    pub chain: String,
    pub handle: u64,
    pub since_ns: u64,
    pub bound_ns: u64,
}

#[derive(Debug, Default)]
pub struct Book {
    /// (chain, end subscription handle) -> its state.
    ends: HashMap<(String, u64), End>,
}

impl Book {
    /// A stamped take at a chain's end subscription, whose `max_outage` is
    /// `bound_ns`.
    pub fn take(&mut self, chain: &str, handle: u64, bound_ns: u64, stamp: u64, at: u64) {
        let end = self.ends.entry((chain.to_string(), handle)).or_default();
        end.bound_ns = bound_ns;
        end.takes = end.takes.saturating_add(1);
        if end.pending.len() >= 1024 {
            end.pending.pop_front();
        }
        end.pending.push_back((stamp, at));
    }

    /// Resolve waiting takes: `input_pub(chain, stamp)` is when the chain's
    /// input published that stamp, if it was read. A take older than
    /// [`WAIT_NS`] at `now` with no input publish is dropped: it carried no
    /// input's stamp.
    pub fn resolve(&mut self, now: u64, input_pub: impl Fn(&str, u64) -> Option<u64>) {
        for ((chain, _), end) in self.ends.iter_mut() {
            while let Some(&(stamp, at)) = end.pending.front() {
                match input_pub(chain, stamp) {
                    Some(p) => {
                        end.pending.pop_front();
                        if end.last_fresh_ns.is_none() || p > end.last_input_pub_ns {
                            end.last_fresh_ns = Some(end.last_fresh_ns.map_or(at, |f| f.max(at)));
                            end.last_input_pub_ns = p;
                            end.in_episode = false;
                        }
                    }
                    None if now.saturating_sub(at) > WAIT_NS => {
                        end.pending.pop_front();
                    }
                    None => break,
                }
            }
        }
    }

    /// Episodes that began by `now`: an end judged (it had a fresh take)
    /// whose last fresh take is older than its bound. A take still waiting
    /// for its input publish may turn out fresh, but only at its own time,
    /// so the end is judged up to the oldest waiting take, never past it
    /// (as `outage.rs` advances no further than a held take). A steady
    /// stream of takes that never resolve therefore cannot hold the verdict
    /// off. Each episode once.
    pub fn judge(&mut self, now: u64) -> Vec<Breach> {
        let mut out = Vec::new();
        for ((chain, handle), end) in self.ends.iter_mut() {
            let Some(fresh) = end.last_fresh_ns else {
                continue;
            };
            if end.in_episode {
                continue;
            }
            let upto = end.pending.front().map_or(now, |&(_, at)| at.min(now));
            if upto.saturating_sub(fresh) > end.bound_ns {
                end.in_episode = true;
                out.push(Breach {
                    chain: chain.clone(),
                    handle: *handle,
                    since_ns: fresh,
                    bound_ns: end.bound_ns,
                });
            }
        }
        out
    }

    /// Chains with an end that took `evidence` samples and none fresh.
    pub fn unverified(&self, evidence: u32) -> Vec<String> {
        let mut out: Vec<String> = self
            .ends
            .iter()
            .filter(|(_, e)| {
                e.last_fresh_ns.is_none() && e.takes >= evidence && e.pending.is_empty()
            })
            .map(|((c, _), _)| c.clone())
            .collect();
        out.sort();
        out.dedup();
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u64 = 1_000_000;

    /// The input publishes stamp k at k * 10 ms.
    fn input(_: &str, stamp: u64) -> Option<u64> {
        (stamp < 1000).then_some(stamp * 10 * MS)
    }

    #[test]
    fn stale_takes_do_not_end_an_outage_and_fresh_ones_do() {
        let mut b = Book::default();
        // Fresh: stamps 1, 2 taken at 12, 22 ms.
        b.take("c", 7, 50 * MS, 1, 12 * MS);
        b.take("c", 7, 50 * MS, 2, 22 * MS);
        b.resolve(22 * MS, input);
        assert!(
            b.judge(60 * MS).is_empty(),
            "38 ms since the last fresh take"
        );
        // The end keeps taking stamp 2 (a republished cache): stale.
        for at in [40, 60, 80] {
            b.take("c", 7, 50 * MS, 2, at * MS);
        }
        b.resolve(80 * MS, input);
        let found = b.judge(80 * MS);
        assert_eq!(found.len(), 1);
        assert_eq!((found[0].since_ns, found[0].bound_ns), (22 * MS, 50 * MS));
        assert!(b.judge(90 * MS).is_empty(), "one episode, reported once");
        // A fresh take ends it; a new episode can start.
        b.take("c", 7, 50 * MS, 9, 95 * MS);
        b.resolve(95 * MS, input);
        assert!(b.judge(100 * MS).is_empty());
        assert_eq!(b.judge(150 * MS).len(), 1);
    }

    /// Review on #275: after the fresh takes stop, takes at 100 Hz whose
    /// stamps no input published (each waiting 1 s to expire) keep a take
    /// waiting at every instant. The end is judged up to the oldest one, so
    /// the outage is still reported.
    #[test]
    fn a_stream_of_takes_that_never_resolve_does_not_hide_an_outage() {
        let mut b = Book::default();
        b.take("c", 7, 50 * MS, 1, 12 * MS);
        b.resolve(12 * MS, input);
        let mut found = Vec::new();
        for k in 0..300u64 {
            let at = 20 * MS + k * 10 * MS;
            b.take("c", 7, 50 * MS, 5000 + k, at);
            b.resolve(at, input);
            found.extend(b.judge(at));
        }
        assert_eq!(found.len(), 1, "{found:?}");
        assert_eq!(found[0].since_ns, 12 * MS);
    }

    #[test]
    fn a_waiting_take_holds_the_judgement_and_no_stamp_is_unverified() {
        let mut b = Book::default();
        b.take("c", 7, 50 * MS, 1, 12 * MS);
        b.resolve(12 * MS, input);
        // Stamp 2000's input publish is not read yet: nothing is judged past
        // the take, which may still turn out fresh (its time, 40 ms after
        // the last fresh take, is within the bound).
        b.take("c", 7, 50 * MS, 2000, 52 * MS);
        b.resolve(52 * MS, input);
        assert!(b.judge(200 * MS).is_empty());
        // ...until it expires unread.
        b.resolve(52 * MS + WAIT_NS + 1, input);
        assert_eq!(b.judge(52 * MS + WAIT_NS + 1).len(), 1);

        // Outputs that never carry an input stamp: unverified, not judged.
        let mut b = Book::default();
        for i in 0..20 {
            b.take("d", 8, 50 * MS, 5000 + i, i * MS);
        }
        b.resolve(10 * WAIT_NS, input);
        assert!(b.judge(10 * WAIT_NS).is_empty());
        assert_eq!(b.unverified(20), ["d"]);
    }
}
