//! Sample identity for messages without a `header.stamp` (#329).
//!
//! The interceptor names each sample of an unstamped type by its writer's
//! GID and publication sequence number (`play_launch_interception`'s
//! `sample.rs`), carried in the stamp fields of the Publish or Take and
//! flagged in `_pad[0]`. [`split`] takes it out where the rings are read
//! (`monitor.rs`), before any other reader sees the event, so a sample id
//! is never read as a stamp.

use super::{EventKind, InterceptionEvent};

/// `_pad[0]` of a Publish or Take whose stamp fields carry a sample id.
const FLAG: u8 = 1;

/// Why a sample has, or has not, an identity (`_pad[1]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    /// `gid32` and `seq` name the sample.
    Identified,
    /// The middleware gives no publication sequence number (Cyclone DDS).
    NoSequence,
    /// The take was given no message info to read.
    NoInfo,
    /// A content-filtered subscription: what it does not take is filtered,
    /// not lost.
    Filtered,
    /// A publish whose call failed: no write took place.
    Withdrawn,
    /// As `Withdrawn`, but another publish had claimed a later number
    /// meanwhile: from this number on, the writer's ids may not be the
    /// middleware's, so none of them is judged.
    Unordered,
}

impl Status {
    /// A failed publish, which is no publish.
    pub fn withdrawn(self) -> bool {
        matches!(self, Status::Withdrawn | Status::Unordered)
    }
}

/// One sample's identity, or why it has none.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SampleTag {
    pub status: Status,
    pub gid32: u32,
    pub seq: u32,
}

impl SampleTag {
    /// The key a sample is matched by between its publish and its takes.
    pub fn key(&self) -> u64 {
        (u64::from(self.gid32) << 32) | u64::from(self.seq)
    }
}

/// Take a flagged sample id out of a Publish or Take, leaving the event as
/// it would be for an unstamped message: stamp fields and `_pad` zero.
pub fn split(event: &mut InterceptionEvent) -> Option<SampleTag> {
    if !matches!(event.kind, EventKind::Publish | EventKind::Take) || event._pad[0] != FLAG {
        return None;
    }
    let status = match event._pad[1] {
        1 => Status::Identified,
        2 => Status::NoSequence,
        3 => Status::NoInfo,
        4 => Status::Filtered,
        5 => Status::Withdrawn,
        6 => Status::Unordered,
        _ => Status::NoInfo,
    };
    let tag = SampleTag {
        status,
        gid32: event.stamp_sec as u32,
        seq: event.stamp_nanosec,
    };
    event._pad = [0; 3];
    event.stamp_sec = 0;
    event.stamp_nanosec = 0;
    Some(tag)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn event(kind: EventKind, pad: [u8; 3], sec: i32, nsec: u32) -> InterceptionEvent {
        InterceptionEvent {
            kind,
            _pad: pad,
            topic_hash: 1,
            stamp_sec: sec,
            stamp_nanosec: nsec,
            handle: 2,
            monotonic_ns: 3,
            cpu_ns: 0,
            tid: 0,
            payload_bytes: 0,
        }
    }

    #[test]
    fn a_flagged_take_gives_its_id_and_reads_as_unstamped_after() {
        let mut e = event(EventKind::Take, [1, 1, 0], -5, 9);
        let tag = split(&mut e).unwrap();
        assert_eq!(tag.status, Status::Identified);
        assert_eq!((tag.gid32, tag.seq), ((-5i32) as u32, 9));
        assert_eq!((e.stamp_sec, e.stamp_nanosec, e._pad), (0, 0, [0; 3]));
    }

    #[test]
    fn a_stamp_and_other_kinds_are_left_alone() {
        let mut stamped = event(EventKind::Publish, [0; 3], 10, 20);
        assert!(split(&mut stamped).is_none());
        assert_eq!((stamped.stamp_sec, stamped.stamp_nanosec), (10, 20));
        let mut other = event(EventKind::EndpointQos, [1, 1, 0], 4, 5);
        assert!(split(&mut other).is_none());
        assert_eq!(other._pad, [1, 1, 0]);
    }
}
