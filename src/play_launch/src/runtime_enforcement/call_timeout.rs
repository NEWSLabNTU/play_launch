//! `on-timeout-runtime` (rlm register K52, since v0.3.67; play_launch #139):
//! what a client does once its timeout passes, judged by rlm's one
//! definition, `ros_launch_manifest_check::conformance::call_timeout_verdict`.
//!
//! Attempt k's timeout is at `send_k + timeout` on the client's monotonic
//! clock (rlm 4.3), so it is computed here, never a separate event. A send
//! made after an attempt's timeout, while attempts remain, is that call's
//! next attempt; a send made before it is another call, since a request
//! carries no mark of being a retry. So a retry sent before its attempt
//! timed out is not seen as one, and one sent after the timeout but before
//! the backoff is a violation.
//!
//! A `{ reaction: <chain> }` is judged against R, the route the walk
//! charged it, which the model carries (`OnTimeoutContract::route_ms`, rlm
//! v0.3.68, #187): no publish on the chain's outputs within
//! `[T_last, T_last + R]` is a violation. One within it does not make the
//! reaction hold, since nothing links a client's give-up to a later
//! publish.
//!
//! What a run cannot show is left unverified, never passed: a late retry
//! without the client path's release jitter, a chain reaction with no R or
//! whose outputs did follow (no output can be linked back to the timeout),
//! and `{ enters: <mode> }` (no topic carries the mode).

use ros_launch_manifest_check::conformance::{CallReaction, Verdict, call_timeout_verdict};

/// One client's `timeout` and `on_timeout`.
#[derive(Debug, Clone, PartialEq)]
pub struct OnTimeoutWatch {
    pub timeout_ms: f64,
    /// The tries in all, the first included.
    pub attempts: u32,
    pub backoff_ms: f64,
    pub reaction: CallReaction,
    /// R, ms: the route the walk charged a chain reaction. `None`: unknown.
    pub route_ms: Option<f64>,
    /// The chain reaction's output topics, whose publishes are its outputs.
    pub outputs: Vec<String>,
    /// ε, ms: the client path's stated release jitter (contract-semantics
    /// K52): a retry is due within `[T_k + backoff, T_k + backoff + ε]`.
    /// `None` where it is not stated, and a late retry is then unverified.
    /// Resolved by [`client_release_jitter_ms`].
    pub epsilon_ms: Option<f64>,
}

/// The client path's stated release jitter (K52, #346): the paths that send
/// on the client are those whose `output` names it. Each must be a timer
/// path that states its jitter; the largest is ε, the reading under which
/// no retry is judged late that some sending path could have released on
/// time. Any sending path with no stated jitter (another trigger, or a
/// timer that states none) leaves ε unstated, and none at all does too.
pub fn client_release_jitter_ms(
    sending_paths: impl IntoIterator<Item = Option<f64>>,
) -> Option<f64> {
    let mut eps: Option<f64> = None;
    for j in sending_paths {
        let j = j?;
        eps = Some(eps.map_or(j, |e| e.max(j)));
    }
    eps
}

/// One call: its attempts' sends and the responses taken to them, as
/// `CLOCK_MONOTONIC` ns.
#[derive(Debug, Clone, Default)]
pub struct Track {
    pub sends: Vec<u64>,
    /// The sequence numbers of `sends`, to pair a response with its call.
    pub seqs: Vec<i64>,
    pub responses: Vec<u64>,
}

/// What the run around a call supplies beyond its sends and responses.
/// A real run supplies none of these; rlm's traces do.
#[derive(Debug, Clone, Default)]
pub struct Evidence {
    /// The reaction chain's outputs, and those linked back to the timeout.
    pub outputs: Vec<u64>,
    pub traced: Vec<u64>,
    /// The route the walk charged the reaction, ms.
    pub route_ms: Option<f64>,
    /// The client path's release jitter, ms.
    pub epsilon_ms: Option<f64>,
}

impl Track {
    /// Attempt k's timeout instant, ns.
    fn timeout_ns(&self, w: &OnTimeoutWatch, k: usize) -> u64 {
        self.sends[k] + (w.timeout_ms * 1e6) as u64
    }

    /// Whether a send at `at_ns` is this call's next attempt: attempts
    /// remain, and the last one timed out unanswered before it.
    pub fn takes_retry(&self, w: &OnTimeoutWatch, at_ns: u64) -> bool {
        let k = self.sends.len() - 1;
        self.sends.len() < w.attempts as usize
            && at_ns > self.timeout_ns(w, k)
            && !self.responses.iter().any(|&r| r > self.sends[k])
    }

    /// The latest instant after which nothing more can change the verdict:
    /// the last attempt's timeout, plus the backoff and jitter when attempts
    /// remain, plus the reaction's route.
    /// How long after the last attempt's timeout the first of `outputs`
    /// came, ms; `None` when none came after it. What a reader of an
    /// `on-timeout-runtime` needs to tell a reaction that came late from
    /// one whose outputs were never seen.
    pub fn next_output_after_timeout_ms(&self, w: &OnTimeoutWatch, outputs: &[u64]) -> Option<f64> {
        let t = self.timeout_ns(w, self.sends.len().checked_sub(1)?);
        outputs
            .iter()
            .filter(|&&o| o >= t)
            .min()
            .map(|&o| (o - t) as f64 / 1e6)
    }

    pub fn horizon_ns(&self, w: &OnTimeoutWatch, e: &Evidence) -> u64 {
        let k = self.sends.len() - 1;
        let mut ms = 0.0;
        if self.sends.len() < w.attempts as usize {
            ms += w.backoff_ms + e.epsilon_ms.unwrap_or(0.0);
        }
        ms += e.route_ms.unwrap_or(0.0);
        self.timeout_ns(w, k) + (ms * 1e6) as u64
    }

    /// rlm's verdict on the call as of `end_ns`, with the breach instant
    /// (ns) when violated. Instants are passed in ms from the first send.
    pub fn judge(&self, w: &OnTimeoutWatch, e: &Evidence, end_ns: u64) -> (Verdict, Option<u64>) {
        let first = self.sends[0];
        let ms = |ns: &u64| ns.saturating_sub(first) / 1_000_000;
        let rel = |v: &[u64]| v.iter().map(ms).collect::<Vec<_>>();
        let timeouts: Vec<u64> = (0..self.sends.len())
            .map(|k| ms(&self.timeout_ns(w, k)))
            .collect();
        let (verdict, breach_ms) = call_timeout_verdict(
            w.timeout_ms,
            w.attempts,
            w.backoff_ms,
            &w.reaction,
            &rel(&self.sends),
            &rel(&self.responses),
            &timeouts,
            &rel(&e.outputs),
            &rel(&e.traced),
            e.route_ms,
            e.epsilon_ms,
            ms(&end_ns),
        );
        (verdict, breach_ms.map(|b| first + (b * 1e6) as u64))
    }
}

/// Why a call ended unverified, for the note.
pub fn why_unverified(w: &OnTimeoutWatch, t: &Track) -> &'static str {
    let answered = !t.responses.is_empty();
    match (&w.reaction, answered) {
        (_, true) => "a late retry cannot be told without the client path's release jitter",
        (CallReaction::Mode(_), _) => "the mode it enters is carried by no topic",
        (CallReaction::Chain(_), _) if t.sends.len() >= w.attempts as usize => {
            if w.route_ms.is_none() || w.outputs.is_empty() {
                "its reaction's route, or the chain's outputs, are not in the model"
            } else {
                "its reaction chain published in time, but no output can be linked back to \
                 the timeout"
            }
        }
        _ => "a retry's timing cannot be told without the client path's release jitter",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_client_release_jitter_is_the_largest_stated_and_none_if_any_is_unstated() {
        assert_eq!(client_release_jitter_ms([]), None);
        assert_eq!(client_release_jitter_ms([Some(2.0), Some(3.0)]), Some(3.0));
        assert_eq!(client_release_jitter_ms([Some(2.0), None]), None);
    }

    const MS: u64 = 1_000_000;

    fn watch(attempts: u32, reaction: CallReaction) -> OnTimeoutWatch {
        OnTimeoutWatch {
            epsilon_ms: None,
            timeout_ms: 10.0,
            attempts,
            backoff_ms: 5.0,
            reaction,
            route_ms: None,
            outputs: Vec::new(),
        }
    }

    /// #368: the first output at or after the last attempt's timeout, ms
    /// after it; outputs before it don't count, and none after is `None`.
    #[test]
    fn the_next_output_is_timed_from_the_last_attempts_timeout() {
        let w = watch(1, CallReaction::None);
        let t = Track {
            sends: vec![100 * MS],
            seqs: vec![1],
            responses: Vec::new(),
        };
        // Timeout at 110 ms.
        assert_eq!(
            t.next_output_after_timeout_ms(&w, &[105 * MS, 133 * MS, 125 * MS]),
            Some(15.0)
        );
        assert_eq!(t.next_output_after_timeout_ms(&w, &[105 * MS]), None);
        assert_eq!(t.next_output_after_timeout_ms(&w, &[]), None);
    }

    #[test]
    fn a_retry_is_a_send_after_the_timeout_and_one_before_it_is_another_call() {
        let w = watch(2, CallReaction::None);
        let t = Track {
            sends: vec![100 * MS],
            seqs: vec![1],
            responses: vec![],
        };
        assert!(
            !t.takes_retry(&w, 105 * MS),
            "before the timeout: another call"
        );
        assert!(t.takes_retry(&w, 112 * MS));
        let answered = Track {
            responses: vec![104 * MS],
            ..t.clone()
        };
        assert!(
            !answered.takes_retry(&w, 112 * MS),
            "an answered call takes no retry"
        );
    }

    #[test]
    fn an_early_retry_is_violated_at_its_send() {
        let w = watch(2, CallReaction::None);
        let t = Track {
            sends: vec![100 * MS, 112 * MS],
            seqs: vec![1, 2],
            responses: vec![],
        };
        let (v, breach) = t.judge(&w, &Evidence::default(), 130 * MS);
        assert_eq!(v, Verdict::Violated);
        assert_eq!(breach, Some(112 * MS));
    }

    #[test]
    fn a_reaction_chain_on_a_real_run_is_unverified_never_passed() {
        let w = watch(1, CallReaction::Chain("stop".into()));
        let t = Track {
            sends: vec![100 * MS],
            seqs: vec![1],
            responses: vec![],
        };
        let (v, _) = t.judge(&w, &Evidence::default(), 500 * MS);
        assert_eq!(v, Verdict::Unverified);
        assert!(why_unverified(&w, &t).contains("route"));
        let answered = Track {
            responses: vec![105 * MS],
            ..t
        };
        assert_eq!(
            answered.judge(&w, &Evidence::default(), 500 * MS).0,
            Verdict::Holds
        );
    }
}
