//! Test-only fault injection: corrupt chosen frames on purpose, so a
//! receiver's test can show it rejects exactly those.
//!
//! Compiled in only with the `fault-injection` feature. The shipped library
//! (`just build-e2e`, the wheel, the release payloads) is built without it,
//! and there `PLAY_LAUNCH_E2E_FAULT` is refused with a warning and does
//! nothing.
//!
//! `PLAY_LAUNCH_E2E_FAULT=<mode>` and `PLAY_LAUNCH_E2E_FAULT_EVERY=<n>`
//! (default 10): frame `k` of each companion (0-based, counted per companion
//! from its first frame) is faulted when `(k + 1) % n == 0`, so with the
//! default the 10th, 20th, ... frames. Modes:
//!
//! | mode       | the faulted frame                                         |
//! |------------|-----------------------------------------------------------|
//! | `crc`      | the CRC field's lowest bit flipped                        |
//! | `data_id`  | the Data ID inverted (`!id`), CRC recomputed (valid)      |
//! | `counter`  | the counter one ahead: a gap of one; later frames follow  |
//! | `truncate` | the last payload byte dropped (length no longer matches)  |
//! | `stale`    | the timestamp 10 s in the past, CRC recomputed (valid)    |

use crate::frame;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    Crc,
    DataId,
    Counter,
    Truncate,
    Stale,
}

/// How far back a `stale` frame's timestamp is set.
pub const STALE_NS: u64 = 10_000_000_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    pub fault: Fault,
    pub every: u64,
}

impl Plan {
    pub fn parse(mode: &str, every: Option<&str>) -> Result<Plan, String> {
        let fault = match mode.trim() {
            "crc" => Fault::Crc,
            "data_id" => Fault::DataId,
            "counter" => Fault::Counter,
            "truncate" => Fault::Truncate,
            "stale" => Fault::Stale,
            other => {
                return Err(format!(
                    "unknown fault '{other}' (crc, data_id, counter, truncate, stale)"
                ));
            }
        };
        let every = match every {
            None => 10,
            Some(s) => match s.trim().parse::<u64>() {
                Ok(n) if n > 0 => n,
                _ => {
                    return Err(format!(
                        "PLAY_LAUNCH_E2E_FAULT_EVERY '{s}' is not a positive integer"
                    ));
                }
            },
        };
        Ok(Plan { fault, every })
    }

    /// Whether frame `k` (0-based, per companion) is faulted.
    pub fn hits(&self, k: u64) -> bool {
        (k + 1).is_multiple_of(self.every)
    }
}

/// The fields a frame is built from, adjusted for a fault applied before
/// encoding.
pub fn before(fault: Fault, data_id: u16, counter: u8, timestamp_ns: u64) -> (u16, u8, u64) {
    match fault {
        Fault::DataId => (!data_id, counter, timestamp_ns),
        Fault::Counter => (data_id, counter.wrapping_add(1), timestamp_ns),
        Fault::Stale => (data_id, counter, timestamp_ns.saturating_sub(STALE_NS)),
        Fault::Crc | Fault::Truncate => (data_id, counter, timestamp_ns),
    }
}

/// A fault applied to the encoded frame.
pub fn after(fault: Fault, frame: &mut Vec<u8>) {
    match fault {
        Fault::Crc => frame[frame::CRC_OFFSET + 3] ^= 0x01,
        Fault::Truncate => {
            if frame.len() > frame::HEADER_LEN {
                frame.pop();
            }
        }
        Fault::DataId | Fault::Counter | Fault::Stale => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::{FrameError, decode, encode};

    fn faulted(f: Fault) -> Vec<u8> {
        let (id, c, ts) = before(f, 0x0101, 4, 20_000_000_000);
        let mut out = encode(id, c, ts, &[0, 1, 0, 0, 9, 9]).unwrap();
        after(f, &mut out);
        out
    }

    #[test]
    fn each_fault_breaks_what_it_names_and_nothing_else() {
        assert!(matches!(
            decode(&faulted(Fault::Crc)),
            Err(FrameError::CrcMismatch { .. })
        ));
        assert!(matches!(
            decode(&faulted(Fault::Truncate)),
            Err(FrameError::LengthMismatch { .. })
        ));
        let (h, _) = decode(&faulted(Fault::DataId)).unwrap();
        assert_eq!((h.data_id, h.counter), (!0x0101, 4));
        let (h, _) = decode(&faulted(Fault::Counter)).unwrap();
        assert_eq!((h.data_id, h.counter), (0x0101, 5));
        let (h, _) = decode(&faulted(Fault::Stale)).unwrap();
        assert_eq!(h.timestamp_ns, 10_000_000_000);
    }

    #[test]
    fn every_nth_frame_is_hit() {
        let p = Plan::parse("crc", Some("3")).unwrap();
        let hit: Vec<u64> = (0..9).filter(|k| p.hits(*k)).collect();
        assert_eq!(hit, vec![2, 5, 8]);
        assert_eq!(Plan::parse("stale", None).unwrap().every, 10);
        assert!(Plan::parse("bogus", None).is_err());
        assert!(Plan::parse("crc", Some("0")).is_err());
    }
}
