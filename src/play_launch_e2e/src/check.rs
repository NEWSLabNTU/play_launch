//! The receiver's check of one companion frame, and the sequence state it
//! keeps per subscription (`docs/design/e2e-receiver.md`).
//!
//! The rules are nano-ros's (`nros_rmw::companion`), so one contract means
//! the same on both runtimes, and the committed vectors
//! (`tests/vectors/e2e_companion.json`) are the oracle for both:
//!
//! - Refusals, first failure reported, in this order: short header,
//!   length mismatch, CRC mismatch, wrong Data ID (checked after the CRC). A
//!   refused frame does not move the counter.
//! - The first frame, or a frame from another publisher when both GIDs are
//!   known, is accepted with no gap and `publisher_changed`.
//! - `d = counter - expected (mod 256)`: 0 in order; 1..=127 is `lost = d`
//!   and expected becomes counter + 1; 128..=255 is `repeated` and expected
//!   is unchanged.
//! - Age is the receiver's `CLOCK_REALTIME` minus the frame's stamp; late
//!   when over `max_latency`, or when the receiver's clock is unknown (0).

use crate::frame::{self, FrameError};

/// Why a frame was refused. The variants and their order are nano-ros's
/// `FrameFault`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameFault {
    ShortHeader { received: usize },
    LengthMismatch { declared: u32, received: usize },
    CrcMismatch,
    WrongDataId { carried: u16, expected: u16 },
}

impl FrameFault {
    /// The code `play_launch_e2e.h` names it by.
    pub fn code(&self) -> i32 {
        match self {
            Self::ShortHeader { .. } => 1,
            Self::LengthMismatch { .. } => 2,
            Self::CrcMismatch => 3,
            Self::WrongDataId { .. } => 4,
        }
    }

    pub fn name(&self) -> &'static str {
        match self {
            Self::ShortHeader { .. } => "short_header",
            Self::LengthMismatch { .. } => "length_mismatch",
            Self::CrcMismatch => "crc_mismatch",
            Self::WrongDataId { .. } => "wrong_data_id",
        }
    }
}

/// What the sequence and the clock saw of an accepted frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Accepted {
    pub data_id: u16,
    pub counter: u8,
    pub stamp_ns: u64,
    /// Frames missing before this one.
    pub lost: u32,
    /// A counter from the past; expected was not moved.
    pub repeated: bool,
    pub publisher_changed: bool,
    /// Receive time minus stamp; `None` when the receiver's clock is unknown.
    pub age_ns: Option<i64>,
    pub late: bool,
}

impl Accepted {
    /// The vectors' spelling of the verdict.
    pub fn verdict(&self) -> String {
        if self.repeated {
            "repeated".into()
        } else if self.lost > 0 {
            format!("lost:{}", self.lost)
        } else if self.late {
            "late".into()
        } else {
            "valid".into()
        }
    }
}

#[derive(Debug, PartialEq, Eq)]
pub enum Judgement<'a> {
    /// The frame passed every check; the payload is the CDR it covers.
    Accepted(Accepted, &'a [u8]),
    Refused(FrameFault),
}

/// A publisher's GID, as `rmw_gid_t.data` (24 bytes on Humble).
pub type Gid = [u8; 24];

/// One subscription's sequence state.
#[derive(Debug, Clone)]
pub struct Checker {
    data_id: u16,
    max_latency_ns: Option<u64>,
    expected: Option<u8>,
    publisher: Option<Gid>,
    refused_so_far: u32,
}

impl Checker {
    pub fn new(data_id: u16, max_latency_ns: Option<u64>) -> Self {
        Checker {
            data_id,
            max_latency_ns,
            expected: None,
            publisher: None,
            refused_so_far: 0,
        }
    }

    pub fn data_id(&self) -> u16 {
        self.data_id
    }

    pub fn refused_so_far(&self) -> u32 {
        self.refused_so_far
    }

    /// Judge one frame as received, from `publisher` (when known), at the
    /// receiver's `now_ns` (`CLOCK_REALTIME`, 0 when unknown).
    pub fn judge<'a>(
        &mut self,
        bytes: &'a [u8],
        publisher: Option<Gid>,
        now_ns: u64,
    ) -> Judgement<'a> {
        let (header, payload) = match frame::decode(bytes) {
            Ok(ok) => ok,
            Err(e) => {
                self.refused_so_far = self.refused_so_far.saturating_add(1);
                return Judgement::Refused(match e {
                    FrameError::Truncated { len } => FrameFault::ShortHeader { received: len },
                    FrameError::LengthMismatch { declared, actual } => FrameFault::LengthMismatch {
                        declared,
                        received: actual,
                    },
                    FrameError::CrcMismatch { .. } => FrameFault::CrcMismatch,
                    // decode never returns it; a frame that long cannot arrive.
                    FrameError::TooLong { len } => FrameFault::ShortHeader { received: len },
                });
            }
        };
        if header.data_id != self.data_id {
            self.refused_so_far = self.refused_so_far.saturating_add(1);
            return Judgement::Refused(FrameFault::WrongDataId {
                carried: header.data_id,
                expected: self.data_id,
            });
        }

        let changed = matches!((self.publisher, publisher), (Some(a), Some(b)) if a != b);
        let (mut lost, mut repeated) = (0, false);
        match self.expected {
            Some(expected) if !changed => {
                let d = header.counter.wrapping_sub(expected);
                match d {
                    0 => self.expected = Some(header.counter.wrapping_add(1)),
                    1..=127 => {
                        lost = u32::from(d);
                        self.expected = Some(header.counter.wrapping_add(1));
                    }
                    _ => repeated = true,
                }
            }
            _ => self.expected = Some(header.counter.wrapping_add(1)),
        }
        if publisher.is_some() {
            self.publisher = publisher;
        }

        let age_ns = (now_ns != 0).then(|| now_ns as i128 - header.timestamp_ns as i128);
        let age_ns = age_ns.map(|a| a.clamp(i64::MIN as i128, i64::MAX as i128) as i64);
        let late = match (age_ns, self.max_latency_ns) {
            (None, _) => true,
            (Some(a), Some(max)) => a > max as i64,
            (Some(_), None) => false,
        };
        Judgement::Accepted(
            Accepted {
                data_id: header.data_id,
                counter: header.counter,
                stamp_ns: header.timestamp_ns,
                lost,
                repeated,
                publisher_changed: changed,
                age_ns,
                late,
            },
            payload,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gid(b: u8) -> Option<Gid> {
        Some([b; 24])
    }

    #[test]
    fn a_publisher_change_restarts_the_sequence_only_when_both_gids_are_known() {
        let mut c = Checker::new(7, None);
        let f = |n| frame::encode(7, n, 1, b"x").unwrap();
        let ok = |j: Judgement| match j {
            Judgement::Accepted(a, _) => a,
            r => panic!("{r:?}"),
        };
        assert_eq!(ok(c.judge(&f(10), gid(1), 2)).verdict(), "valid");
        let a = ok(c.judge(&f(0), gid(2), 2));
        assert!(a.publisher_changed && a.lost == 0 && !a.repeated);
        // An unknown GID is not a change: the sequence goes on.
        assert_eq!(ok(c.judge(&f(3), None, 2)).verdict(), "lost:2");
    }

    #[test]
    fn a_refusal_does_not_move_the_counter() {
        let mut c = Checker::new(7, None);
        let good = frame::encode(7, 0, 1, b"x").unwrap();
        assert!(matches!(c.judge(&good, None, 2), Judgement::Accepted(..)));
        let mut bad = frame::encode(7, 1, 1, b"x").unwrap();
        bad[19] ^= 1;
        assert_eq!(
            c.judge(&bad, None, 2),
            Judgement::Refused(FrameFault::CrcMismatch)
        );
        let next = frame::encode(7, 2, 1, b"x").unwrap();
        match c.judge(&next, None, 2) {
            Judgement::Accepted(a, _) => assert_eq!(a.lost, 1),
            r => panic!("{r:?}"),
        }
        assert_eq!(c.refused_so_far(), 1);
    }
}
