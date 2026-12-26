//! Sample identity for messages that carry no `header.stamp` (#329).
//!
//! A `lossless` topic is judged per sample, and a sample was identified by
//! its stamp, so a topic of an unstamped type could not be judged at all
//! (`lossless-unmonitored`). The middleware identifies each sample itself:
//! the writer's GID and its publication sequence number, which a take
//! reports in `rmw_message_info_t`. Measured on Fast DDS (Humble): the
//! number taken runs 1, 2, ... with no gap, equal to the publisher's count
//! of publishes, over the typed, loaned and serialized paths alike. So the
//! publish side counts its own publishes, and both sides name a sample
//! `(gid, seq)`.
//!
//! The event carries the identity in the stamp fields, which an unstamped
//! message leaves 0, flagged in `_pad[0]`: `stamp_sec` = the GID's 32-bit
//! hash, `stamp_nanosec` = the sequence number's low 32 bits, `_pad[1]` =
//! the [`Status`]. play_launch's monitor takes it out before anything else
//! reads the event (`interception::sample::split`), so no reader of a stamp
//! ever sees it.
//!
//! Which middleware fills the number (read in their sources, humble and
//! jazzy branches): Fast DDS (`SampleInfo::sample_identity`) and Zenoh
//! (the publisher's attachment, from 1) do; Cyclone DDS sets
//! `RMW_MESSAGE_INFO_SEQUENCE_NUMBER_UNSUPPORTED`. A take with no number is
//! reported as such and judged by nothing.

use rcl_interception_sys::opaque::rmw_message_info_t;
use std::ffi::{CStr, c_char};

/// `_pad[0]` of a Publish or Take whose stamp fields carry a sample id.
pub const FLAG: u8 = 1;

/// Why a sample has, or has not, an identity. `_pad[1]` of the event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Status {
    /// `gid32` and `seq` name the sample.
    Identified = 1,
    /// The middleware gives no publication sequence number.
    NoSequence = 2,
    /// The take was given no `rmw_message_info_t` to read.
    NoInfo = 3,
    /// A content-filtered subscription: the samples it does not take are
    /// filtered, not lost.
    Filtered = 4,
    /// A publish whose call failed after its id was sent: that id was
    /// never written.
    Withdrawn = 5,
    /// As `Withdrawn`, but another publish had claimed a later number
    /// meanwhile, so from this number on the publisher's ids may not be
    /// the middleware's: play_launch judges none of them from here.
    Unordered = 6,
}

/// One sample's identity, or why it has none.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SampleTag {
    pub status: Status,
    pub gid32: u32,
    pub seq: u32,
}

impl SampleTag {
    pub fn without(status: Status) -> Self {
        Self {
            status,
            gid32: 0,
            seq: 0,
        }
    }
}

/// `RMW_MESSAGE_INFO_SEQUENCE_NUMBER_UNSUPPORTED`.
const SEQUENCE_UNSUPPORTED: u64 = u64::MAX;

/// Offsets into `rmw_message_info_t`, the same on Humble and Jazzy:
/// `source_timestamp` (i64), `received_timestamp` (i64),
/// `publication_sequence_number` (u64), `reception_sequence_number` (u64),
/// then `publisher_gid` (`const char *implementation_identifier`, then
/// `uint8_t data[RMW_GID_STORAGE_SIZE]`, 24 bytes on Humble and 16 on
/// Jazzy).
const SEQ_OFFSET: usize = 16;
const GID_DATA_OFFSET: usize = 40;

/// Bytes of a GID that identify a writer: a DDS GUID is 16 bytes, and
/// Humble's 24-byte storage pads it with zeros.
pub const GID_BYTES: usize = 16;

/// The 32-bit hash both sides name a writer by.
pub fn gid32(gid: &[u8]) -> u32 {
    crate::registry::fnv1a(&gid[..GID_BYTES.min(gid.len())]) as u32
}

/// Identity of a sample just taken.
///
/// # Safety
///
/// `info` is null or the `rmw_message_info_t` a successful take filled.
pub unsafe fn of_take(info: *const rmw_message_info_t, filtered: bool) -> SampleTag {
    if filtered {
        return SampleTag::without(Status::Filtered);
    }
    if info.is_null() {
        return SampleTag::without(Status::NoInfo);
    }
    let base = info as *const u8;
    let seq = unsafe { std::ptr::read_unaligned(base.add(SEQ_OFFSET) as *const u64) };
    if seq == SEQUENCE_UNSUPPORTED {
        return SampleTag::without(Status::NoSequence);
    }
    let gid = unsafe { std::slice::from_raw_parts(base.add(GID_DATA_OFFSET), GID_BYTES) };
    SampleTag {
        status: Status::Identified,
        gid32: gid32(gid),
        seq: seq as u32,
    }
}

/// Whether the middleware named by `identifier` fills the publication
/// sequence number with its writer's own count of writes.
pub fn fills_sequence(identifier: &str) -> bool {
    matches!(
        identifier,
        "rmw_fastrtps_cpp" | "rmw_fastrtps_dynamic_cpp" | "rmw_zenoh_cpp"
    )
}

/// # Safety
///
/// `p` is null or a NUL-terminated string.
pub unsafe fn identifier(p: *const c_char) -> Option<String> {
    (!p.is_null()).then(|| unsafe { CStr::from_ptr(p) }.to_string_lossy().into_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The layout `of_take` reads, built by hand.
    #[repr(C)]
    struct Info {
        source: i64,
        received: i64,
        publication: u64,
        reception: u64,
        identifier: *const c_char,
        data: [u8; 24],
        from_intra_process: bool,
    }

    fn info(publication: u64) -> Info {
        let mut data = [0u8; 24];
        data[..16].copy_from_slice(&[7u8; 16]);
        Info {
            source: 1,
            received: 2,
            publication,
            reception: u64::MAX,
            identifier: std::ptr::null(),
            data,
            from_intra_process: false,
        }
    }

    #[test]
    fn a_take_is_named_by_its_writer_and_number() {
        let i = info(42);
        let tag = unsafe { of_take(&i as *const Info as *const rmw_message_info_t, false) };
        assert_eq!(tag.status, Status::Identified);
        assert_eq!(tag.seq, 42);
        assert_eq!(tag.gid32, gid32(&[7u8; 16]));
        // Humble's padding does not change the name.
        assert_eq!(gid32(&i.data), gid32(&[7u8; 16]));
    }

    #[test]
    fn a_take_without_a_number_or_info_or_through_a_filter_is_not_named() {
        let i = info(u64::MAX);
        let p = &i as *const Info as *const rmw_message_info_t;
        assert_eq!(unsafe { of_take(p, false) }.status, Status::NoSequence);
        assert_eq!(
            unsafe { of_take(std::ptr::null(), false) }.status,
            Status::NoInfo
        );
        let ok = info(3);
        let p = &ok as *const Info as *const rmw_message_info_t;
        assert_eq!(unsafe { of_take(p, true) }.status, Status::Filtered);
    }

    #[test]
    fn only_the_middlewares_that_fill_the_number_are_trusted() {
        assert!(fills_sequence("rmw_fastrtps_cpp"));
        assert!(fills_sequence("rmw_zenoh_cpp"));
        assert!(!fills_sequence("rmw_cyclonedds_cpp"));
        assert!(!fills_sequence("rmw_connextdds"));
    }
}
