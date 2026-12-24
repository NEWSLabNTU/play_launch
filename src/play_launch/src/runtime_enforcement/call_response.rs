//! Service calls at run time (play_launch #138, #139).
//!
//! - `max-response-runtime`: a server answers each request within its
//!   `srv.<e>.max_response`, from its take of the request to its own send of
//!   the response. Both happen in the server's process, so the pair is exact:
//!   the interceptor gives both the request's sequence number and its
//!   writer's GUID hash (`EventKind::ServiceRequestTaken`,
//!   `ServiceResponseSent`). A request still unanswered when the bound passes
//!   is a violation at that instant. A response whose take was not seen is
//!   unverified, never passed.
//! - `call-timeout`: a client's request with no response taken within the
//!   client's `cli.<e>.timeout`. The timeout is the degraded path the
//!   contract declares, and the static walk already charges it, so this is
//!   an observation written beside the violations, never counted and never
//!   failing a strict run. A response the client takes after its timeout
//!   is counted, not judged: rclcpp can take a response for a pruned or
//!   dropped future.

use std::collections::{BTreeMap, HashMap};

/// A request key at a server: (sequence number, writer GUID hash).
pub type ServerKey = (i64, u64);

/// What one server's requests came to, for the client-side observation.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Tally {
    pub on_time: u64,
    pub late: u64,
    pub unanswered: u64,
}

impl Tally {
    /// The server's verdict as the client's observation names it.
    pub fn describe(&self, bound_ms: Option<f64>) -> String {
        match bound_ms {
            None => "the server states no max_response".to_string(),
            Some(b) if self.late + self.unanswered == 0 => {
                format!(
                    "the server answered every request it took within its max_response of \
                     {b:.2} ms ({} so far)",
                    self.on_time
                )
            }
            Some(b) => format!(
                "the server missed its max_response of {b:.2} ms on {} request(s) ({} late, {} \
                 unanswered) and met it on {}",
                self.late + self.unanswered,
                self.late,
                self.unanswered,
                self.on_time
            ),
        }
    }
}

/// One request a server has taken and not answered.
#[derive(Debug, Clone)]
pub struct OpenTake {
    pub take_ns: u64,
    pub server_ref: String,
    pub service: String,
    pub bound_ms: f64,
    /// Its bound passed with no answer and was reported.
    pub reported: bool,
}

/// One request a client has sent and not had answered.
#[derive(Debug, Clone)]
pub struct OpenSend {
    pub send_ns: u64,
    pub client_ref: String,
    pub service: String,
    pub timeout_ms: f64,
    /// Its timeout passed and was observed.
    pub timed_out: bool,
}

#[derive(Debug, Default)]
pub struct CallResponseBook {
    /// (service hash, server id) -> its open requests.
    pub takes: HashMap<(u64, u64), BTreeMap<ServerKey, OpenTake>>,
    /// (service hash, client id) -> its open requests by sequence number.
    pub sends: HashMap<(u64, u64), BTreeMap<i64, OpenSend>>,
    /// Service FQN -> what its servers' requests came to.
    pub tally: HashMap<String, Tally>,
    /// Client ref -> responses it took after its timeout.
    pub late_takes: HashMap<String, u64>,
}

/// Open requests kept per server or client; older ones are dropped, never
/// judged (a client that numbers its requests from scratch, a lost record).
pub const OPEN_CAP: usize = 4096;

impl CallResponseBook {
    pub fn take(&mut self, server: (u64, u64), key: ServerKey, open: OpenTake) {
        let m = self.takes.entry(server).or_default();
        m.insert(key, open);
        while m.len() > OPEN_CAP {
            m.pop_first();
        }
    }

    /// The server answered: the request it took, if seen, and its response
    /// time. Falls back to the sequence number alone when the GUID differs.
    pub fn respond(&mut self, server: (u64, u64), key: ServerKey) -> Option<OpenTake> {
        let m = self.takes.get_mut(&server)?;
        if let Some(t) = m.remove(&key) {
            return Some(t);
        }
        let k = *m.keys().find(|(seq, _)| *seq == key.0)?;
        m.remove(&k)
    }

    /// Requests whose bound passed by `now_ns` and are not reported yet.
    pub fn overdue(&mut self, now_ns: u64) -> Vec<OpenTake> {
        let mut out = Vec::new();
        for m in self.takes.values_mut() {
            for t in m.values_mut() {
                if !t.reported && now_ns.saturating_sub(t.take_ns) as f64 > t.bound_ms * 1e6 {
                    t.reported = true;
                    out.push(t.clone());
                }
            }
        }
        out
    }

    pub fn send(&mut self, client: (u64, u64), seq: i64, open: OpenSend) {
        let m = self.sends.entry(client).or_default();
        m.insert(seq, open);
        while m.len() > OPEN_CAP {
            m.pop_first();
        }
    }

    /// The client took the response to `seq`: whether that came after its
    /// timeout (counted), or `None` when the send was not seen.
    pub fn answered(&mut self, client: (u64, u64), seq: i64, at_ns: u64) -> Option<bool> {
        let s = self.sends.get_mut(&client)?.remove(&seq)?;
        let late = at_ns.saturating_sub(s.send_ns) as f64 > s.timeout_ms * 1e6;
        if late {
            *self.late_takes.entry(s.client_ref).or_default() += 1;
        }
        Some(late)
    }

    /// Sends whose timeout passed by `now_ns`, not observed yet. They stay
    /// open, so a response taken later is counted as late.
    pub fn timed_out(&mut self, now_ns: u64) -> Vec<OpenSend> {
        let mut out = Vec::new();
        for m in self.sends.values_mut() {
            for s in m.values_mut() {
                if !s.timed_out && now_ns.saturating_sub(s.send_ns) as f64 > s.timeout_ms * 1e6 {
                    s.timed_out = true;
                    out.push(s.clone());
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn take(ns: u64) -> OpenTake {
        OpenTake {
            take_ns: ns,
            server_ref: "/s/srv".into(),
            service: "/x".into(),
            bound_ms: 5.0,
            reported: false,
        }
    }

    #[test]
    fn a_response_pairs_with_its_take_by_sequence_and_writer() {
        let mut b = CallResponseBook::default();
        b.take((1, 1), (7, 100), take(0));
        b.take((1, 1), (7, 200), take(1_000_000));
        assert_eq!(b.respond((1, 1), (7, 200)).unwrap().take_ns, 1_000_000);
        // A GUID that differs still finds the request by sequence number.
        assert_eq!(b.respond((1, 1), (7, 999)).unwrap().take_ns, 0);
        assert!(b.respond((1, 1), (7, 100)).is_none(), "answered once");
    }

    #[test]
    fn an_unanswered_request_is_overdue_once_its_bound_passes() {
        let mut b = CallResponseBook::default();
        b.take((1, 1), (7, 100), take(0));
        assert!(b.overdue(5_000_000).is_empty(), "at the bound, not past");
        assert_eq!(b.overdue(5_000_001).len(), 1);
        assert!(b.overdue(9_000_000).is_empty(), "reported once");
    }

    #[test]
    fn a_timeout_is_observed_once_and_a_later_answer_is_counted_late() {
        let mut b = CallResponseBook::default();
        let send = |ns| OpenSend {
            send_ns: ns,
            client_ref: "/c/cli".into(),
            service: "/x".into(),
            timeout_ms: 10.0,
            timed_out: false,
        };
        b.send((1, 2), 1, send(0));
        b.send((1, 2), 2, send(0));
        assert_eq!(b.answered((1, 2), 1, 9_000_000), Some(false));
        assert_eq!(b.timed_out(11_000_000).len(), 1);
        assert!(b.timed_out(20_000_000).is_empty());
        assert_eq!(b.answered((1, 2), 2, 30_000_000), Some(true));
        assert_eq!(b.late_takes["/c/cli"], 1);
        assert_eq!(b.answered((1, 2), 3, 0), None, "a send not seen");
    }

    #[test]
    fn the_servers_verdict_names_its_misses() {
        let t = Tally {
            on_time: 4,
            late: 1,
            unanswered: 2,
        };
        assert!(
            t.describe(Some(5.0))
                .contains("3 request(s) (1 late, 2 unanswered)")
        );
        assert!(Tally::default().describe(None).contains("no max_response"));
    }
}
