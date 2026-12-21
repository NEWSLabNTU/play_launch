//! The library against L4's E2E companion vectors
//! (`tests/vectors/e2e_companion.json`, sha256
//! 583492b53567e0903f668363469934a3254c5d74d269c161e799831b02b9a5ce,
//! PROVISIONAL until the nano-ros transport check lands).
//!
//! Each frame of each case is checked two ways:
//! - built from its sender inputs, the frame equals `frame_hex` byte for
//!   byte (skipped for a frame whose sender declared a wrong `length`, which
//!   the library never does);
//! - the bytes received (`received_hex`, else `frame_hex`) decode as the
//!   verdict says. The library judges structure: `short_header`,
//!   `length_mismatch` and `crc_mismatch` are refusals. Every other verdict
//!   (`valid`, `wrong_data_id`, `repeated`, `lost:<n>`, `late`) is a
//!   receiver's judgement over state, so the frame must decode, carrying
//!   exactly the sender's Data ID, counter and timestamp that judgement
//!   reads.

use play_launch_e2e::frame::{FrameError, HEADER_LEN, decode, encode};
use serde_json::Value;

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

#[test]
#[cfg(not(feature = "crc32c"))]
fn every_vector_frame_is_built_and_judged_as_l4_specifies() {
    let text = include_str!("vectors/e2e_companion.json");
    let v: Value = serde_json::from_str(text).unwrap();
    assert_eq!(v["header_bytes"], HEADER_LEN);
    assert_eq!(v["crc"]["name"], "CRC-32/ISO-HDLC");
    let mut checked = 0;
    for case in v["cases"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let row_id = case["data_id"].as_u64().unwrap() as u16;
        for (i, f) in case["frames"].as_array().unwrap().iter().enumerate() {
            let at = format!("{name}[{i}]");
            let data_id = f["data_id"].as_u64().unwrap() as u16;
            let counter = f["counter"].as_u64().unwrap() as u8;
            let ts = f["timestamp_ns"].as_u64().unwrap();
            let payload = hex(f["payload_hex"].as_str().unwrap());
            let frame_hex = hex(f["frame_hex"].as_str().unwrap());
            if f.get("length").is_none() {
                assert_eq!(
                    encode(data_id, counter, ts, &payload).unwrap(),
                    frame_hex,
                    "{at}: the library builds another frame"
                );
            }
            let received = f
                .get("received_hex")
                .map(|h| hex(h.as_str().unwrap()))
                .unwrap_or(frame_hex);
            let verdict = f["verdict"].as_str().unwrap();
            let got = decode(&received);
            match verdict {
                "short_header" => assert!(
                    matches!(got, Err(FrameError::Truncated { .. })),
                    "{at}: {got:?}"
                ),
                "length_mismatch" => {
                    assert!(
                        matches!(got, Err(FrameError::LengthMismatch { .. })),
                        "{at}: {got:?}"
                    )
                }
                "crc_mismatch" => assert!(
                    matches!(got, Err(FrameError::CrcMismatch { .. })),
                    "{at}: {got:?}"
                ),
                _ => {
                    let (h, p) =
                        got.unwrap_or_else(|e| panic!("{at}: verdict {verdict}, refused: {e}"));
                    assert_eq!(
                        (h.data_id, h.counter, h.timestamp_ns),
                        (data_id, counter, ts),
                        "{at}"
                    );
                    assert_eq!(p, payload, "{at}: payload");
                    assert_eq!(
                        verdict == "wrong_data_id",
                        h.data_id != row_id,
                        "{at}: Data ID {:#x} on row {row_id:#x}",
                        h.data_id
                    );
                }
            }
            checked += 1;
        }
    }
    assert_eq!(
        checked, 69,
        "the vector file changed: update this test with its new sha256"
    );
}

/// The receiver's checker against every frame of every case, in order, as
/// one subscription sees them: the verdict it gives is the vector's.
#[test]
#[cfg(not(feature = "crc32c"))]
fn the_receiver_judges_every_vector_frame_as_l4_specifies() {
    use play_launch_e2e::check::{Checker, Judgement};
    let text = include_str!("vectors/e2e_companion.json");
    let v: Value = serde_json::from_str(text).unwrap();
    let mut checked = 0;
    for case in v["cases"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let row_id = case["data_id"].as_u64().unwrap() as u16;
        // null: no bound (v2).
        let max_ns = case["max_latency_ms"].as_u64().map(|ms| ms * 1_000_000);
        let mut checker = Checker::new(row_id, max_ns);
        for (i, f) in case["frames"].as_array().unwrap().iter().enumerate() {
            let at = format!("{name}[{i}]");
            let mut received = f
                .get("received_hex")
                .map(|h| hex(h.as_str().unwrap()))
                .unwrap_or_else(|| hex(f["frame_hex"].as_str().unwrap()));
            if let Some(len) = f.get("length") {
                // The sender declared a wrong length: the frame as sent.
                let len = len.as_u64().unwrap() as u32;
                received[3..7].copy_from_slice(&len.to_be_bytes());
            }
            let source = f["source"].as_str().unwrap().as_bytes()[0];
            let gid = Some([source; 24]);
            let now = f["received_ns"].as_u64().unwrap();
            let got = match checker.judge(&received, gid, now) {
                Judgement::Accepted(a, payload) => {
                    assert_eq!(payload, hex(f["payload_hex"].as_str().unwrap()), "{at}");
                    let unknown = f.get("age_unknown").and_then(Value::as_bool) == Some(true);
                    assert_eq!(a.age_ns.is_none(), unknown, "{at}: age_unknown");
                    a.verdict()
                }
                Judgement::Refused(fault) => fault.name().to_string(),
            };
            assert_eq!(got, f["verdict"].as_str().unwrap(), "{at}");
            checked += 1;
        }
    }
    assert_eq!(checked, 69);
}
