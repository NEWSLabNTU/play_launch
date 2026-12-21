//! CDR normalization: a message's XCDR1 bytes, rewritten with every
//! alignment pad as zeros and nothing after the last member.
//!
//! Needed because `rmw_serialize` under Fast DDS (and zenoh, which uses
//! Fast CDR) leaves alignment padding UNINITIALIZED: measured on Humble,
//! a `Float64MultiArray`'s four pad bytes read `ds_:` or `fast`, and a
//! trailing empty `float64[]` gets four bytes after the last member. Two
//! serializations of one message are then not equal, so neither a frame's
//! bytes nor a comparison of them is deterministic. Cyclone DDS and nano-ros
//! write zeros and no trailing pad; the normal form is theirs.
//!
//! The walk follows the type's introspection data, turned into a [`Type`]
//! once per topic. Alignment is measured from after the 4-byte
//! encapsulation header, as XCDR1 does. Only little- and big-endian plain
//! CDR (`00 00`/`00 01`) are understood; anything else, and the types whose
//! encoding differs between RMWs (`wchar`, `wstring`, `long double`), is
//! left alone: [`normalize`] returns `None` and the caller compares raw.

/// A primitive's size, which is also its alignment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Prim {
    One,
    Two,
    Four,
    Eight,
}

impl Prim {
    pub fn size(self) -> usize {
        match self {
            Prim::One => 1,
            Prim::Two => 2,
            Prim::Four => 4,
            Prim::Eight => 8,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Elem {
    Prim(Prim),
    String,
    Message(Vec<Field>),
    /// Encoded differently by different RMWs: no normal form.
    Unsupported,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Shape {
    Single,
    /// A fixed-size array: no length on the wire.
    Array(usize),
    /// A sequence, bounded or not: a `u32` count, then the elements.
    Sequence,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Field {
    pub elem: Elem,
    pub shape: Shape,
}

pub type Type = Vec<Field>;

/// Primitive type ids of `rosidl_typesupport_introspection_c` (the same
/// numbers in the C++ flavour).
pub fn elem_of_type_id(id: u8) -> Option<Elem> {
    Some(match id {
        1 => Elem::Prim(Prim::Four),                // float
        2 => Elem::Prim(Prim::Eight),               // double
        3 | 5 | 17 => Elem::Unsupported,            // long double, wchar, wstring
        4 | 6 | 7 | 8 | 9 => Elem::Prim(Prim::One), // char, bool, octet, uint8, int8
        10 | 11 => Elem::Prim(Prim::Two),           // uint16, int16
        12 | 13 => Elem::Prim(Prim::Four),          // uint32, int32
        14 | 15 => Elem::Prim(Prim::Eight),         // uint64, int64
        16 => Elem::String,
        _ => return None, // 18 (a nested message) is built by the caller
    })
}

struct Walk<'a> {
    src: &'a [u8],
    at: usize,
    out: Vec<u8>,
    little: bool,
}

const HEADER: usize = 4;

impl Walk<'_> {
    fn align_in(&mut self, n: usize) -> Option<()> {
        let rel = self.at - HEADER;
        let pad = (n - rel % n) % n;
        if self.at + pad > self.src.len() {
            return None;
        }
        self.at += pad;
        Some(())
    }

    fn align_out(&mut self, n: usize) {
        let rel = self.out.len() - HEADER;
        let pad = (n - rel % n) % n;
        self.out.resize(self.out.len() + pad, 0);
    }

    fn copy(&mut self, n: usize) -> Option<()> {
        let end = self.at.checked_add(n)?;
        let bytes = self.src.get(self.at..end)?;
        self.out.extend_from_slice(bytes);
        self.at = end;
        Some(())
    }

    fn u32(&mut self) -> Option<u32> {
        self.align_in(4)?;
        let b: [u8; 4] = self.src.get(self.at..self.at + 4)?.try_into().ok()?;
        self.align_out(4);
        self.out.extend_from_slice(&b);
        self.at += 4;
        Some(if self.little {
            u32::from_le_bytes(b)
        } else {
            u32::from_be_bytes(b)
        })
    }

    fn prims(&mut self, p: Prim, count: usize) -> Option<()> {
        // An empty sequence aligns nothing: no element follows its count
        // (every Humble RMW mid-message, and nano-ros; measured on
        // `test_msgs/UnboundedSequences`).
        if count == 0 {
            return Some(());
        }
        self.align_in(p.size())?;
        self.align_out(p.size());
        self.copy(p.size().checked_mul(count)?)
    }

    fn elems(&mut self, e: &Elem, count: usize) -> Option<()> {
        match e {
            Elem::Prim(p) => self.prims(*p, count),
            Elem::String => {
                for _ in 0..count {
                    let len = self.u32()? as usize;
                    self.copy(len)?;
                }
                Some(())
            }
            Elem::Message(fields) => {
                for _ in 0..count {
                    self.fields(fields)?;
                }
                Some(())
            }
            Elem::Unsupported => None,
        }
    }

    fn fields(&mut self, fields: &[Field]) -> Option<()> {
        for f in fields {
            match f.shape {
                Shape::Single => self.elems(&f.elem, 1)?,
                Shape::Array(n) => self.elems(&f.elem, n)?,
                Shape::Sequence => {
                    let n = self.u32()? as usize;
                    // A count past what is left cannot be real.
                    if n > self.src.len() {
                        return None;
                    }
                    self.elems(&f.elem, n)?;
                }
            }
        }
        Some(())
    }
}

fn walk(cdr: &[u8], ty: &Type) -> Option<Vec<u8>> {
    let little = match cdr.get(..2) {
        Some([0, 1]) => true,
        Some([0, 0]) => false,
        _ => return None,
    };
    if cdr.len() < HEADER {
        return None;
    }
    let mut w = Walk {
        src: cdr,
        at: HEADER,
        out: Vec::with_capacity(cdr.len()),
        little,
    };
    // The encapsulation kind, and zero options.
    w.out.extend_from_slice(&cdr[..2]);
    w.out.extend_from_slice(&[0, 0]);
    w.fields(ty)?;
    Some(w.out)
}

/// The forms `cdr` takes as a message of type `ty` once every pad is zero
/// and nothing follows the last member: two serializations of one message,
/// by any Humble RMW or by nano-ros, share it. Empty when the bytes do not
/// parse as `ty`, or use an encoding this module does not normalize. (A
/// list, so that a second reading can join it if one is ever needed.)
pub fn normalize(cdr: &[u8], ty: &Type) -> Vec<Vec<u8>> {
    walk(cdr, ty).into_iter().collect()
}

/// What a sender puts in its frame: the same normal form, so the frame is
/// deterministic and carries no uninitialized memory. `None` when the
/// bytes do not parse.
pub fn wire_form(cdr: &[u8], ty: &Type) -> Option<Vec<u8>> {
    walk(cdr, ty)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    fn f(elem: Elem, shape: Shape) -> Field {
        Field { elem, shape }
    }

    fn multi_array(elem: Prim) -> Type {
        let dim = vec![
            f(Elem::String, Shape::Single),
            f(Elem::Prim(Prim::Four), Shape::Single),
            f(Elem::Prim(Prim::Four), Shape::Single),
        ];
        let layout = vec![
            f(Elem::Message(dim), Shape::Sequence),
            f(Elem::Prim(Prim::Four), Shape::Single),
        ];
        vec![
            f(Elem::Message(layout), Shape::Single),
            f(Elem::Prim(elem), Shape::Sequence),
        ]
    }

    /// Humble's Fast DDS bytes (garbage in the padding) and nano-ros's,
    /// as nros 139 sent them (`tests/vectors/nano_ros_cdr.json`, 10-12).
    #[test]
    fn fast_dds_padding_normalizes_to_nano_ros_bytes() {
        let ty = multi_array(Prim::Eight);
        for (fast, nros) in [
            (
                "0001000000000000000000000200000064735f3a000000000000f83f00000000000000c0",
                "0001000000000000000000000200000000000000000000000000f83f00000000000000c0",
            ),
            (
                "000100000100000002000000780000000200000002000000000000000200000066617374000000000000f83f00000000000000c0",
                "000100000100000002000000780000000200000002000000000000000200000000000000000000000000f83f00000000000000c0",
            ),
            (
                "0001000000000000000000000000000079000000",
                "00010000000000000000000000000000",
            ),
        ] {
            let a = normalize(&hex(fast), &ty);
            let b = normalize(&hex(nros), &ty);
            assert_eq!(a, b, "{fast}");
            assert_eq!(wire_form(&hex(nros), &ty).unwrap(), hex(nros));
        }
    }

    #[test]
    fn strings_and_headers_keep_their_bytes() {
        let string = vec![f(Elem::String, Shape::Single)];
        for h in ["000100000100000000", "00010000050000006162636400"] {
            assert_eq!(wire_form(&hex(h), &string).unwrap(), hex(h));
        }
        // Cyclone on Jazzy pads a payload to a multiple of 4: dropped.
        assert_eq!(
            wire_form(&hex("0001000003000000616200"), &string).unwrap(),
            wire_form(&hex("000100000300000061620000"), &string).unwrap()
        );
        let header = vec![
            f(
                Elem::Message(vec![
                    f(Elem::Prim(Prim::Four), Shape::Single),
                    f(Elem::Prim(Prim::Four), Shape::Single),
                ]),
                Shape::Single,
            ),
            f(Elem::String, Shape::Single),
        ];
        let h = "00010000801a276b15cd5b070a000000626173655f6c696e6b00";
        assert_eq!(wire_form(&hex(h), &header).unwrap(), hex(h));
    }

    #[test]
    fn bytes_that_do_not_parse_have_no_wire_form() {
        let string = vec![f(Elem::String, Shape::Single)];
        assert!(normalize(&hex("00010000ff000000"), &string).is_empty());
        assert!(normalize(&hex("0009000000000000"), &string).is_empty());
        let wide = vec![f(Elem::Unsupported, Shape::Single)];
        assert!(normalize(&hex("0001000000000000"), &wide).is_empty());
    }

    fn seqs_of_primitives() -> Vec<Field> {
        use Prim::*;
        [
            One, One, One, Four, Eight, One, One, Two, Two, Four, Four, Eight, Eight,
        ]
        .into_iter()
        .map(|p| f(Elem::Prim(p), Shape::Sequence))
        .chain([f(Elem::String, Shape::Sequence)])
        .collect()
    }

    /// `test_msgs/msg/UnboundedSequences`.
    fn unbounded_sequences() -> Type {
        use Prim::*;
        let basic: Type = [
            One, One, One, Four, Eight, One, One, Two, Two, Four, Four, Eight, Eight,
        ]
        .into_iter()
        .map(|p| f(Elem::Prim(p), Shape::Single))
        .collect();
        // A message with no fields carries rosidl's one uint8 placeholder.
        let constants = vec![f(Elem::Prim(One), Shape::Single)];
        let mut ty = seqs_of_primitives();
        ty.push(f(Elem::Message(basic.clone()), Shape::Sequence));
        ty.push(f(Elem::Message(constants), Shape::Sequence));
        ty.push(f(Elem::Message(basic), Shape::Sequence));
        ty.extend(seqs_of_primitives());
        ty.push(f(Elem::Prim(Four), Shape::Single));
        ty
    }

    /// Humble, `serialize_message` of `UnboundedSequences` with only
    /// `int8_values = [0x7f]` set: the empty `float64_values` count ends at
    /// offset 20, and no RMW aligns it: the `int8_values` count follows at
    /// 20 (play_launch#28 said otherwise, from a miscount). Fast DDS and
    /// zenoh leave pads uninitialized and add bytes after the end.
    const UNBOUNDED: [(&str, &str); 3] = [
        (
            "fastrtps",
            "000100000000000000000000000000000000000000000000010000007f7d000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000300000000010000030000000001ff000300000000017f00030000000000903f00000000000090bf03000000000000006f1283c0ca21094000000000000000006f1283c0ca2109c003000000007f8000030000000001ff00030000000000ff7f008000000300000000000100ffff00000300000000000000ffffff7f00000080030000000000000001000000ffffffff03000000000000000000000000000000ffffffffffffff7f0000000000000080030000000000000000000000000000000100000000000000ffffffffffffffff0300000001000000000000000a0000006d61782076616c75650000000a0000006d696e2076616c756500ffff000000007c000000e0010000",
        ),
        (
            "cyclone",
            "000100000000000000000000000000000000000000000000010000007f00000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000300000000010000030000000001ff000300000000017f00030000000000903f00000000000090bf03000000000000006f1283c0ca21094000000000000000006f1283c0ca2109c003000000007f8000030000000001ff00030000000000ff7f008000000300000000000100ffff00000300000000000000ffffff7f00000080030000000000000001000000ffffffff03000000000000000000000000000000ffffffffffffff7f0000000000000080030000000000000000000000000000000100000000000000ffffffffffffffff0300000001000000000000000a0000006d61782076616c75650000000a0000006d696e2076616c756500000000000000",
        ),
        (
            "zenoh",
            "000100000000000000000000000000000000000000000000010000007f79000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000300000000010053030000000001ff500300000000017f53030000000000903f00000000000090bf0300000080bc97536f1283c0ca21094000000000000000006f1283c0ca2109c003000000007f8054030000000001ff50030000000000ff7f008000000300000000000100ffffbd530300000000000000ffffff7f00000080030000000000000001000000ffffffff0300000060e116500000000000000000ffffffffffffff7f00000000000000800300000090e1165000000000000000000100000000000000ffffffffffffffff0300000001000000007900000a0000006d61782076616c75650000000a0000006d696e2076616c756500000000000000e579000080040000",
        ),
    ];

    #[test]
    fn every_humble_rmw_s_mid_message_empty_sequence_reads_alike() {
        let ty = unbounded_sequences();
        let cyclone = wire_form(&hex(UNBOUNDED[1].1), &ty).unwrap();
        // Cyclone writes zero pads: its bytes are already the wire form,
        // less nothing it wrote after the last member.
        assert!(hex(UNBOUNDED[1].1).starts_with(&cyclone));
        // The int8 count sits at 20 (24 with the header).
        assert_eq!(&cyclone[24..29], &[1, 0, 0, 0, 0x7f]);
        for (rmw, bytes) in UNBOUNDED {
            assert_eq!(wire_form(&hex(bytes), &ty).unwrap(), cyclone, "{rmw}");
            let forms = normalize(&hex(bytes), &ty);
            assert!(
                normalize(&cyclone, &ty).iter().any(|c| forms.contains(c)),
                "{rmw}"
            );
        }
    }

    #[test]
    fn bytes_after_a_trailing_empty_sequence_are_dropped() {
        let ty = multi_array(Prim::Eight);
        // Cyclone (16 bytes), Fast DDS and zenoh (20, the last 4 garbage).
        let want = hex("00010000000000000000000000000000");
        for bytes in [
            "00010000000000000000000000000000",
            "000100000000000000000000000000007900ffff",
            "0001000000000000000000000000000079000000",
        ] {
            assert_eq!(wire_form(&hex(bytes), &ty).unwrap(), want, "{bytes}");
        }
    }

    /// An empty sequence of STRUCTS whose first member is 8-byte is not
    /// aligned, by any Humble RMW (`sensor_msgs/MultiDOFJointState`, its
    /// `transforms` empty and `twist` holding one: the next count follows
    /// at once).
    #[test]
    fn an_empty_sequence_of_structs_is_not_aligned() {
        let v3 = Elem::Message(vec![f(Elem::Prim(Prim::Eight), Shape::Array(3))]);
        let quat = Elem::Message(vec![f(Elem::Prim(Prim::Eight), Shape::Array(4))]);
        let transform = Elem::Message(vec![f(v3.clone(), Shape::Single), f(quat, Shape::Single)]);
        let twist = Elem::Message(vec![
            f(v3.clone(), Shape::Single),
            f(v3.clone(), Shape::Single),
        ]);
        let header = Elem::Message(vec![
            f(
                Elem::Message(vec![f(Elem::Prim(Prim::Four), Shape::Array(2))]),
                Shape::Single,
            ),
            f(Elem::String, Shape::Single),
        ]);
        let ty = vec![
            f(header, Shape::Single),
            f(Elem::String, Shape::Sequence),
            f(transform, Shape::Sequence),
            f(twist.clone(), Shape::Sequence),
            f(twist, Shape::Sequence),
        ];
        let fast = "00010000000000000000000001000000005f453f010000000600000078797a616200453f0000000001000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000";
        let cyclone = "0001000000000000000000000100000000000000010000000600000078797a61620000000000000001000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000";
        let w = wire_form(&hex(fast), &ty).unwrap();
        assert_eq!(w, wire_form(&hex(cyclone), &ty).unwrap());
        // transforms' count at 32, twist's at 36 (40, 44 with the header).
        assert_eq!(&w[36..48], &[0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0]);
    }

    /// AUO's S2, `sgss_msgs/msg/RadarDetectionList` with 7 detections
    /// (dumps from AUO 139, 2026-12-21): the same message from nano-ros and
    /// from Humble Fast DDS, 201 bytes each. Fast DDS's pads hold heap
    /// fragments ("cyc", " in", "by ", "ode"). The shape, from AUO's
    /// `sgss_msgs`: an `E2eHeader` (stamp `{ i32, u32 }`, data_id u32,
    /// counter u32, crc u32), sensor_id u8, status u16, frame u32, then
    /// `RadarDetection[<=128]` (five f32 and a u8 flags byte).
    #[test]
    fn auo_s2_from_fast_dds_and_nano_ros_share_a_normal_form() {
        use Prim::*;
        let p = |p| f(Elem::Prim(p), Shape::Single);
        let detection = Elem::Message(vec![p(Four), p(Four), p(Four), p(Four), p(Four), p(One)]);
        let ty = vec![
            f(Elem::Message(vec![p(Four), p(Four)]), Shape::Single),
            p(Four),
            p(Four),
            p(Four),
            p(One),
            p(Two),
            p(Four),
            f(detection, Shape::Sequence),
        ];
        let nano_ros = "0001000000000080ffc99a3b02000000feffffffefbeadde0100010004030201070000000000003f9a9999bf000000800000e8c000004040a500000052b85e3f022b97bf010000000000e4c000008040a600000052b89e3f6bbc94bf9976967e0000e0c00000a040a70000007b14ce3fd34d92bf000080800000dcc00000c040a8000000a470fd3f3cdf8fbf000000800000d8c00000e040a900000066661640a4708dbf010000000000d4c000000041aa0000007b142e400d028bbf9976967e0000d0c000001041ab";
        let fast_dds = "0001000000000080ffc99a3b02000000feffffffefbeadde0173010004030201070000000000003f9a9999bf000000800000e8c000004040a563796352b85e3f022b97bf010000000000e4c000008040a620696e52b89e3f6bbc94bf9976967e0000e0c00000a040a7650a0a7b14ce3fd34d92bf000080800000dcc00000c040a8627920a470fd3f3cdf8fbf000000800000d8c00000e040a96f646566661640a4708dbf010000000000d4c000000041aa00721a7b142e400d028bbf9976967e0000d0c000001041ab";
        assert_ne!(nano_ros, fast_dds);
        // nano-ros writes the normal form; Fast DDS's bytes reach it.
        assert_eq!(wire_form(&hex(nano_ros), &ty).unwrap(), hex(nano_ros));
        assert_eq!(wire_form(&hex(fast_dds), &ty).unwrap(), hex(nano_ros));
    }
}
