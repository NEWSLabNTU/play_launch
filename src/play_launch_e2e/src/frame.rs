//! The companion frame: an E2E header followed by the message's CDR.
//!
//! Layout (L4 profile A as decided 2026-12-20; every header field
//! big-endian):
//!
//! | offset | field     | type | meaning                                      |
//! |--------|-----------|------|----------------------------------------------|
//! | 0      | data_id   | u16  | the topic's Data ID                          |
//! | 2      | counter   | u8   | per companion publisher, 0 first, wraps      |
//! | 3      | length    | u32  | byte count of the CDR payload that follows   |
//! | 7      | timestamp | u64  | CLOCK_REALTIME, ns since the Unix epoch       |
//! | 15     | crc       | u32  | over bytes 0..15, then the whole payload     |
//! | 19     | payload   |      | what `rmw_serialize` returns, encapsulation  |
//! |        |           |      | header included                              |
//!
//! The CRC is CRC-32/ISO-HDLC (poly 0x04C11DB7, reflected, init and xorout
//! 0xFFFFFFFF; check value 0xCBF43926), or CRC-32C with the `crc32c`
//! feature.

/// Header length in bytes.
pub const HEADER_LEN: usize = 19;
/// Offset of the CRC field; the CRC covers the bytes before it.
pub const CRC_OFFSET: usize = 15;

/// The fields a frame carries besides its payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    pub data_id: u16,
    pub counter: u8,
    pub length: u32,
    pub timestamp_ns: u64,
    pub crc: u32,
}

/// Why a frame was refused.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FrameError {
    /// Shorter than the header.
    Truncated { len: usize },
    /// The length field does not match the bytes after the header.
    LengthMismatch { declared: u32, actual: usize },
    /// The CRC field does not match the CRC of the frame.
    CrcMismatch { carried: u32, computed: u32 },
    /// The payload exceeds what a u32 length can state.
    TooLong { len: usize },
}

impl std::fmt::Display for FrameError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Truncated { len } => write!(f, "frame of {len} bytes is shorter than its header"),
            Self::LengthMismatch { declared, actual } => {
                write!(
                    f,
                    "length field says {declared} bytes, {actual} follow the header"
                )
            }
            Self::CrcMismatch { carried, computed } => {
                write!(f, "crc {carried:#010x} carried, {computed:#010x} computed")
            }
            Self::TooLong { len } => write!(f, "payload of {len} bytes exceeds a u32 length"),
        }
    }
}

/// The CRC this build uses, over `head` then `payload`.
pub fn crc(head: &[u8], payload: &[u8]) -> u32 {
    #[cfg(not(feature = "crc32c"))]
    {
        let mut h = crc32fast::Hasher::new();
        h.update(head);
        h.update(payload);
        h.finalize()
    }
    #[cfg(feature = "crc32c")]
    {
        crc32c::crc32c_append(crc32c::crc32c(head), payload)
    }
}

/// Write a frame for `payload` into `out` (cleared first), so a caller can
/// reuse one buffer per publisher.
pub fn encode_into(
    out: &mut Vec<u8>,
    data_id: u16,
    counter: u8,
    timestamp_ns: u64,
    payload: &[u8],
) -> Result<(), FrameError> {
    let length =
        u32::try_from(payload.len()).map_err(|_| FrameError::TooLong { len: payload.len() })?;
    out.clear();
    out.reserve(HEADER_LEN + payload.len());
    out.extend_from_slice(&data_id.to_be_bytes());
    out.push(counter);
    out.extend_from_slice(&length.to_be_bytes());
    out.extend_from_slice(&timestamp_ns.to_be_bytes());
    let crc = crc(&out[..CRC_OFFSET], payload);
    out.extend_from_slice(&crc.to_be_bytes());
    out.extend_from_slice(payload);
    Ok(())
}

/// A frame, as a new buffer.
pub fn encode(
    data_id: u16,
    counter: u8,
    timestamp_ns: u64,
    payload: &[u8],
) -> Result<Vec<u8>, FrameError> {
    let mut out = Vec::new();
    encode_into(&mut out, data_id, counter, timestamp_ns, payload)?;
    Ok(out)
}

/// Read and check a frame: its length and its CRC. The Data ID, counter and
/// timestamp are the receiver's to judge, so they are returned, not checked.
pub fn decode(frame: &[u8]) -> Result<(Header, &[u8]), FrameError> {
    if frame.len() < HEADER_LEN {
        return Err(FrameError::Truncated { len: frame.len() });
    }
    let be16 = |o: usize| u16::from_be_bytes([frame[o], frame[o + 1]]);
    let be32 = |o: usize| u32::from_be_bytes(frame[o..o + 4].try_into().unwrap());
    let be64 = |o: usize| u64::from_be_bytes(frame[o..o + 8].try_into().unwrap());
    let header = Header {
        data_id: be16(0),
        counter: frame[2],
        length: be32(3),
        timestamp_ns: be64(7),
        crc: be32(CRC_OFFSET),
    };
    let payload = &frame[HEADER_LEN..];
    if header.length as usize != payload.len() {
        return Err(FrameError::LengthMismatch {
            declared: header.length,
            actual: payload.len(),
        });
    }
    let computed = crc(&frame[..CRC_OFFSET], payload);
    if computed != header.crc {
        return Err(FrameError::CrcMismatch {
            carried: header.crc,
            computed,
        });
    }
    Ok((header, payload))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[cfg(not(feature = "crc32c"))]
    fn the_crc_is_iso_hdlc() {
        // The catalogue's check value: CRC of "123456789".
        assert_eq!(crc(b"1234", b"56789"), 0xCBF4_3926);
    }

    #[test]
    #[cfg(feature = "crc32c")]
    fn the_crc_is_castagnoli() {
        assert_eq!(crc(b"1234", b"56789"), 0xE306_9283);
    }

    #[test]
    fn a_frame_lays_out_its_header_big_endian() {
        let payload = [0x00, 0x01, 0x00, 0x00, 0xAA, 0xBB];
        let f = encode(0x0101, 0xFE, 0x0102_0304_0506_0708, &payload).unwrap();
        assert_eq!(f.len(), HEADER_LEN + payload.len());
        assert_eq!(&f[0..2], &[0x01, 0x01]);
        assert_eq!(f[2], 0xFE);
        assert_eq!(&f[3..7], &[0, 0, 0, 6]);
        assert_eq!(&f[7..15], &[1, 2, 3, 4, 5, 6, 7, 8]);
        assert_eq!(&f[19..], &payload);
        let want = crc(&f[..15], &payload);
        assert_eq!(&f[15..19], &want.to_be_bytes());
    }

    #[test]
    fn a_frame_decodes_to_what_was_encoded() {
        let f = encode(0x010A, 7, 42, b"cdr").unwrap();
        let (h, p) = decode(&f).unwrap();
        assert_eq!(
            (h.data_id, h.counter, h.length, h.timestamp_ns),
            (0x010A, 7, 3, 42)
        );
        assert_eq!(p, b"cdr");
    }

    #[test]
    fn every_corruption_is_refused() {
        let f = encode(0x0103, 1, 99, &[1, 2, 3, 4, 5]).unwrap();
        // A flip anywhere outside the CRC field changes the CRC.
        for i in (0..f.len()).filter(|i| !(CRC_OFFSET..HEADER_LEN).contains(i)) {
            let mut g = f.clone();
            g[i] ^= 0x01;
            assert!(decode(&g).is_err(), "flip at {i} accepted");
        }
        // A flip in the CRC field itself.
        let mut g = f.clone();
        g[CRC_OFFSET] ^= 0x80;
        assert!(matches!(decode(&g), Err(FrameError::CrcMismatch { .. })));
        // Truncation, inside the header and inside the payload.
        assert!(matches!(
            decode(&f[..10]),
            Err(FrameError::Truncated { .. })
        ));
        assert!(matches!(
            decode(&f[..f.len() - 1]),
            Err(FrameError::LengthMismatch { .. })
        ));
    }

    #[test]
    fn an_empty_payload_is_a_frame() {
        let f = encode(1, 0, 0, &[]).unwrap();
        assert_eq!(f.len(), HEADER_LEN);
        assert_eq!(decode(&f).unwrap().1, &[] as &[u8]);
    }
}
