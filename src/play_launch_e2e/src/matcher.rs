//! One protected subscription's receiver state: the frames taken from its
//! companion, and the verdict each sample the node takes gets
//! (`docs/design/e2e-receiver.md`).
//!
//! Frames go through the [`Checker`] in arrival order. A valid frame waits
//! in `pending` for the sample whose CDR it carries; a refused one waits in
//! `refusals` for a sample no valid frame claims. A sample is matched to a
//! pending frame by its bytes, compared raw first and then NORMALIZED
//! ([`crate::cdr::normalize`]: every pad zero, no trailing bytes), so a
//! producer's padding (Fast DDS leaves it uninitialized, Cyclone on Jazzy
//! pads the payload to a multiple of 4, nano-ros writes zeros and no
//! trailing pad) cannot turn a valid frame into a miss.

use std::{
    collections::VecDeque,
    time::{Duration, Instant},
};

use crate::check::{Accepted, Checker, FrameFault, Gid, Judgement};

/// How long an unclaimed frame or refusal is kept.
pub const KEEP: Duration = Duration::from_secs(1);
/// At most this many of each are kept; the oldest goes first.
pub const MAX_KEPT: usize = 64;

pub const KIND_VALID: i32 = 1;
pub const KIND_REFUSED: i32 = 2;
pub const KIND_NO_FRAME: i32 = 3;

pub const FLAG_LATE: u8 = 1;
pub const FLAG_REPEATED: u8 = 2;
pub const FLAG_PUBLISHER_CHANGED: u8 = 4;
pub const FLAG_AGE_UNKNOWN: u8 = 8;

/// `play_launch_e2e_verdict` in `include/play_launch_e2e.h`; the layout is
/// part of the interface and grows only at the end.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Verdict {
    pub size: u32,
    pub kind: i32,
    pub fault: i32,
    pub data_id: u16,
    pub counter: u8,
    pub flags: u8,
    pub lost: u32,
    pub refused_so_far: u32,
    pub stamp_ns: u64,
    pub age_ns: i64,
    pub publisher_gid: [u8; 24],
    pub topic: *const std::ffi::c_char,
}
// SAFETY: `topic` points at an interned, never-freed string.
unsafe impl Send for Verdict {}

impl Verdict {
    pub fn empty(topic: *const std::ffi::c_char) -> Self {
        Verdict {
            size: std::mem::size_of::<Verdict>() as u32,
            kind: 0,
            fault: 0,
            data_id: 0,
            counter: 0,
            flags: 0,
            lost: 0,
            refused_so_far: 0,
            stamp_ns: 0,
            age_ns: 0,
            publisher_gid: [0; 24],
            topic,
        }
    }

    pub fn kind_name(&self) -> &'static str {
        match self.kind {
            KIND_VALID => "valid",
            KIND_REFUSED => "refused",
            KIND_NO_FRAME => "no_frame",
            _ => "none",
        }
    }

    pub fn fault_name(&self) -> Option<&'static str> {
        Some(match self.fault {
            1 => "short_header",
            2 => "length_mismatch",
            3 => "crc_mismatch",
            4 => "wrong_data_id",
            _ => return None,
        })
    }
}

struct Pending {
    accepted: Accepted,
    publisher: Option<Gid>,
    payload: Vec<u8>,
    /// The payload's normal forms, once asked for; empty when it does not
    /// parse as the subscription's type.
    canonical: Option<Vec<Vec<u8>>>,
    arrived: Instant,
}

/// What a subscription saw, for the report at its end.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Counts {
    pub samples: u64,
    pub valid: u64,
    pub refused: u64,
    pub no_frame: u64,
    pub late: u64,
    pub lost: u64,
    pub repeated: u64,
    /// Frames no sample claimed within [`KEEP`].
    pub unclaimed: u64,
    pub waits: u64,
}

pub struct Matcher {
    checker: Checker,
    pending: VecDeque<Pending>,
    refusals: VecDeque<(FrameFault, u32, Instant)>,
    /// False after a `NO_FRAME` until a frame arrives: a publisher that
    /// sends no frames costs one wait, not one per take.
    may_wait: bool,
    pub counts: Counts,
}

impl Matcher {
    pub fn new(checker: Checker) -> Self {
        Matcher {
            checker,
            pending: VecDeque::new(),
            refusals: VecDeque::new(),
            may_wait: true,
            counts: Counts::default(),
        }
    }

    /// Whether a take that found no frame should wait for one.
    pub fn may_wait(&self) -> bool {
        self.may_wait
    }

    /// One frame as taken from the companion.
    pub fn on_frame(&mut self, bytes: &[u8], publisher: Option<Gid>, now_ns: u64, now: Instant) {
        self.may_wait = true;
        match self.checker.judge(bytes, publisher, now_ns) {
            Judgement::Accepted(accepted, payload) => {
                if self.pending.len() == MAX_KEPT {
                    self.pending.pop_front();
                    self.counts.unclaimed += 1;
                }
                self.pending.push_back(Pending {
                    accepted,
                    publisher,
                    payload: payload.to_vec(),
                    canonical: None,
                    arrived: now,
                });
            }
            Judgement::Refused(fault) => {
                if self.refusals.len() == MAX_KEPT {
                    self.refusals.pop_front();
                }
                self.refusals
                    .push_back((fault, self.checker.refused_so_far(), now));
            }
        }
    }

    /// Drop what is older than [`KEEP`].
    pub fn expire(&mut self, now: Instant) {
        while self
            .pending
            .front()
            .is_some_and(|p| now.duration_since(p.arrived) > KEEP)
        {
            self.pending.pop_front();
            self.counts.unclaimed += 1;
        }
        while self
            .refusals
            .front()
            .is_some_and(|r| now.duration_since(r.2) > KEEP)
        {
            self.refusals.pop_front();
        }
    }

    /// The oldest pending frame carrying `sample`: raw bytes equal, else a
    /// normal form in common (`forms`, the sample's; `canon`, a payload's).
    fn take_match(
        &mut self,
        sample: &[u8],
        forms: &[Vec<u8>],
        canon: &mut dyn FnMut(&[u8]) -> Vec<Vec<u8>>,
    ) -> Option<Pending> {
        let i = self.position(sample, forms, canon)?;
        self.pending.remove(i)
    }

    fn position(
        &mut self,
        sample: &[u8],
        forms: &[Vec<u8>],
        canon: &mut dyn FnMut(&[u8]) -> Vec<Vec<u8>>,
    ) -> Option<usize> {
        if let Some(i) = self.pending.iter().position(|p| p.payload == sample) {
            return Some(i);
        }
        if forms.is_empty() {
            return None;
        }
        self.pending.iter_mut().position(|p| {
            p.canonical
                .get_or_insert_with(|| canon(&p.payload))
                .iter()
                .any(|f| forms.contains(f))
        })
    }

    /// Whether a frame for `sample` is pending, without claiming it.
    pub fn has_match(
        &mut self,
        sample: &[u8],
        forms: &[Vec<u8>],
        canon: &mut dyn FnMut(&[u8]) -> Vec<Vec<u8>>,
    ) -> bool {
        self.position(sample, forms, canon).is_some()
    }

    /// The verdict for one sample the node took. Call after the frames that
    /// arrived so far were given to [`Matcher::on_frame`].
    pub fn verdict(
        &mut self,
        sample: &[u8],
        forms: &[Vec<u8>],
        canon: &mut dyn FnMut(&[u8]) -> Vec<Vec<u8>>,
        topic: *const std::ffi::c_char,
    ) -> Verdict {
        self.counts.samples += 1;
        let mut v = Verdict::empty(topic);
        v.refused_so_far = self.checker.refused_so_far();
        if let Some(p) = self.take_match(sample, forms, canon) {
            let a = p.accepted;
            v.kind = KIND_VALID;
            v.data_id = a.data_id;
            v.counter = a.counter;
            v.lost = a.lost;
            v.stamp_ns = a.stamp_ns;
            v.age_ns = a.age_ns.unwrap_or(0);
            v.publisher_gid = p.publisher.unwrap_or([0; 24]);
            if a.late {
                v.flags |= FLAG_LATE;
                self.counts.late += 1;
            }
            if a.repeated {
                v.flags |= FLAG_REPEATED;
                self.counts.repeated += 1;
            }
            if a.publisher_changed {
                v.flags |= FLAG_PUBLISHER_CHANGED;
            }
            if a.age_ns.is_none() {
                v.flags |= FLAG_AGE_UNKNOWN;
            }
            self.counts.valid += 1;
            self.counts.lost += u64::from(a.lost);
        } else if let Some((fault, so_far, _)) = self.refusals.pop_front() {
            v.kind = KIND_REFUSED;
            v.fault = fault.code();
            v.refused_so_far = so_far;
            if let FrameFault::WrongDataId { carried, .. } = fault {
                v.data_id = carried;
            }
            self.counts.refused += 1;
        } else {
            v.kind = KIND_NO_FRAME;
            self.may_wait = false;
            self.counts.no_frame += 1;
        }
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::encode;

    fn m() -> Matcher {
        Matcher::new(Checker::new(9, Some(50_000_000)))
    }
    fn none(_: &[u8]) -> Vec<Vec<u8>> {
        Vec::new()
    }
    const T: *const std::ffi::c_char = std::ptr::null();

    #[test]
    fn a_sample_matches_its_own_frame_even_after_a_later_one() {
        let mut m = m();
        let now = Instant::now();
        m.on_frame(&encode(9, 0, 1_000, b"aa").unwrap(), None, 2_000, now);
        m.on_frame(&encode(9, 1, 1_000, b"bb").unwrap(), None, 2_000, now);
        let v = m.verdict(b"bb", &[], &mut none, T);
        assert_eq!((v.kind, v.counter), (KIND_VALID, 1));
        let v = m.verdict(b"aa", &[], &mut none, T);
        assert_eq!((v.kind, v.counter), (KIND_VALID, 0));
    }

    #[test]
    fn equal_messages_match_their_frames_in_order() {
        let mut m = m();
        let now = Instant::now();
        for n in 0..3 {
            m.on_frame(&encode(9, n, 1_000, b"same").unwrap(), None, 2_000, now);
        }
        for n in 0..3 {
            assert_eq!(m.verdict(b"same", &[], &mut none, T).counter, n);
        }
    }

    #[test]
    fn a_refusal_goes_to_a_sample_no_valid_frame_claims() {
        let mut m = m();
        let now = Instant::now();
        let mut bad = encode(9, 0, 1_000, b"aa").unwrap();
        bad[20] ^= 1;
        m.on_frame(&bad, None, 2_000, now);
        m.on_frame(&encode(9, 1, 1_000, b"bb").unwrap(), None, 2_000, now);
        let a = m.verdict(b"aa", &[], &mut none, T);
        assert_eq!((a.kind, a.fault, a.refused_so_far), (KIND_REFUSED, 3, 1));
        let b = m.verdict(b"bb", &[], &mut none, T);
        assert_eq!(b.kind, KIND_VALID);
    }

    #[test]
    fn no_frame_stops_the_waiting_until_a_frame_arrives() {
        let mut m = m();
        assert!(m.may_wait());
        assert_eq!(m.verdict(b"x", &[], &mut none, T).kind, KIND_NO_FRAME);
        assert!(!m.may_wait());
        m.on_frame(
            &encode(9, 0, 1_000, b"y").unwrap(),
            None,
            2_000,
            Instant::now(),
        );
        assert!(m.may_wait());
    }

    #[test]
    fn a_padded_producer_matches_through_the_canonical_form() {
        // Cyclone pads the payload to a multiple of 4; the receiving RMW's
        // canonical form drops it (here: trailing zeros trimmed to a stub).
        let mut m = m();
        m.on_frame(
            &encode(9, 0, 1_000, b"abc\0").unwrap(),
            None,
            2_000,
            Instant::now(),
        );
        let trim = |b: &[u8]| {
            let mut v = b.to_vec();
            while v.last() == Some(&0) {
                v.pop();
            }
            v
        };
        let mut canon = |b: &[u8]| vec![trim(b)];
        let v = m.verdict(b"abc", &[trim(b"abc")], &mut canon, T);
        assert_eq!(v.kind, KIND_VALID);
    }

    #[test]
    fn unclaimed_frames_expire() {
        let mut m = m();
        let t0 = Instant::now();
        m.on_frame(&encode(9, 0, 1_000, b"a").unwrap(), None, 2_000, t0);
        m.expire(t0 + KEEP + Duration::from_millis(1));
        assert_eq!(m.counts.unclaimed, 1);
        assert_eq!(m.verdict(b"a", &[], &mut none, T).kind, KIND_NO_FRAME);
    }

    #[test]
    fn the_verdict_layout_is_the_header_s() {
        assert_eq!(std::mem::size_of::<Verdict>(), 72);
        assert_eq!(std::mem::offset_of!(Verdict, stamp_ns), 24);
        assert_eq!(std::mem::offset_of!(Verdict, publisher_gid), 40);
        assert_eq!(std::mem::offset_of!(Verdict, topic), 64);
    }
}
