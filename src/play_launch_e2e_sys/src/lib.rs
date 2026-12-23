//! The E2E verdict for the sample a ROS 2 callback is handling, for Rust
//! nodes (rclrs) run under play_launch's E2E library
//! (`docs/design/e2e-receiver.md` in play_launch).
//!
//! rclrs takes a sample on its executor thread and runs the callback later,
//! after it may have taken others, so an rclrs node asks by the sample's
//! message info (a callback taking `MessageInfo`):
//!
//! ```ignore
//! node.create_subscription(topic, move |msg: Msg, info: rclrs::MessageInfo| {
//!     let stamp = info.source_timestamp.map(play_launch_e2e_sys::system_time_ns).unwrap_or(0);
//!     match play_launch_e2e_sys::verdict_of(
//!         &info.publisher_gid.data, stamp, info.publication_sequence_number) {
//!         Some(v) if v.is_valid() && !v.late() => { /* act on the sample */ }
//!         other => { /* unprotected, or no E2E library */ }
//!     }
//! })
//! ```
//!
//! A client library that runs the callback on the thread that took the
//! sample, right after (rclcpp, rclpy), can use [`last_verdict`]:
//!
//! ```no_run
//! // In a subscription callback:
//! match play_launch_e2e_sys::last_verdict() {
//!     Some(v) if v.is_valid() && !v.late() => { /* act on the sample */ }
//!     Some(v) => eprintln!("unprotected sample on {}: {:?}", v.topic(), v.kind()),
//!     None => { /* no E2E library loaded, or the topic is not protected */ }
//! }
//! ```
//!
//! The function lives in `libplay_launch_e2e.so`, which play_launch loads
//! into the node with `LD_PRELOAD`. Rust cannot declare a weak symbol on
//! stable, so it is looked up once with `dlsym(RTLD_DEFAULT, ...)`; without
//! the library, [`last_verdict`] returns `None` and the node runs as before.

use std::{
    ffi::{CStr, c_char, c_int},
    sync::OnceLock,
};

/// `play_launch_e2e_verdict` from `play_launch_e2e.h`. The layout is part
/// of the interface and only grows at the end.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct RawVerdict {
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
    pub topic: *const c_char,
}

/// Why a frame was refused, in nano-ros's order and names (`FrameFault`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameFault {
    ShortHeader,
    LengthMismatch,
    CrcMismatch,
    WrongDataId,
    Unknown(i32),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// A frame carrying exactly this sample's CDR passed every check.
    Valid,
    /// No valid frame matched, and a frame arriving since the last take was
    /// refused.
    Refused(FrameFault),
    /// No frame matched and none was refused.
    NoFrame,
    Unknown(i32),
}

pub const FLAG_LATE: u8 = 1;
pub const FLAG_REPEATED: u8 = 2;
pub const FLAG_PUBLISHER_CHANGED: u8 = 4;
pub const FLAG_AGE_UNKNOWN: u8 = 8;

#[derive(Debug, Clone, Copy)]
pub struct Verdict(pub RawVerdict);

impl Verdict {
    pub fn kind(&self) -> Kind {
        match self.0.kind {
            1 => Kind::Valid,
            2 => Kind::Refused(match self.0.fault {
                1 => FrameFault::ShortHeader,
                2 => FrameFault::LengthMismatch,
                3 => FrameFault::CrcMismatch,
                4 => FrameFault::WrongDataId,
                n => FrameFault::Unknown(n),
            }),
            3 => Kind::NoFrame,
            n => Kind::Unknown(n),
        }
    }
    pub fn is_valid(&self) -> bool {
        self.kind() == Kind::Valid
    }
    pub fn late(&self) -> bool {
        self.0.flags & FLAG_LATE != 0
    }
    pub fn repeated(&self) -> bool {
        self.0.flags & FLAG_REPEATED != 0
    }
    pub fn publisher_changed(&self) -> bool {
        self.0.flags & FLAG_PUBLISHER_CHANGED != 0
    }
    /// Frames missing before this one (the counter's gap).
    pub fn lost(&self) -> u32 {
        self.0.lost
    }
    pub fn counter(&self) -> u8 {
        self.0.counter
    }
    pub fn refused_so_far(&self) -> u32 {
        self.0.refused_so_far
    }
    /// Receive time minus the frame's stamp, in ns; `None` when unknown.
    pub fn age_ns(&self) -> Option<i64> {
        (self.0.flags & FLAG_AGE_UNKNOWN == 0 && self.is_valid()).then_some(self.0.age_ns)
    }
    pub fn topic(&self) -> &str {
        if self.0.topic.is_null() {
            return "";
        }
        // SAFETY: the library interns topic names and never frees them.
        unsafe { CStr::from_ptr(self.0.topic) }
            .to_str()
            .unwrap_or("")
    }
}

type LastVerdictFn = unsafe extern "C" fn(*mut RawVerdict) -> c_int;
type VerdictOfFn = unsafe extern "C" fn(*const u8, i64, u64, *mut RawVerdict) -> c_int;

fn find(name: &CStr) -> Option<*mut libc::c_void> {
    // SAFETY: dlsym with a NUL-terminated name.
    let p = unsafe { libc::dlsym(libc::RTLD_DEFAULT, name.as_ptr()) };
    (!p.is_null()).then_some(p)
}

fn lookup() -> Option<LastVerdictFn> {
    static F: OnceLock<Option<LastVerdictFn>> = OnceLock::new();
    // SAFETY: the symbol, when present, has this signature.
    *F.get_or_init(|| {
        find(c"play_launch_e2e_last_verdict")
            .map(|p| unsafe { std::mem::transmute::<*mut libc::c_void, LastVerdictFn>(p) })
    })
}

fn lookup_of() -> Option<VerdictOfFn> {
    static F: OnceLock<Option<VerdictOfFn>> = OnceLock::new();
    // SAFETY: the symbol, when present, has this signature.
    *F.get_or_init(|| {
        find(c"play_launch_e2e_verdict_of")
            .map(|p| unsafe { std::mem::transmute::<*mut libc::c_void, VerdictOfFn>(p) })
    })
}

fn blank() -> RawVerdict {
    RawVerdict {
        size: std::mem::size_of::<RawVerdict>() as u32,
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
        topic: std::ptr::null(),
    }
}

/// A `SystemTime` as ns since the Unix epoch, the form [`verdict_of`] takes
/// a source timestamp in.
pub fn system_time_ns(t: std::time::SystemTime) -> i64 {
    match t.duration_since(std::time::UNIX_EPOCH) {
        Ok(d) => d.as_nanos() as i64,
        Err(e) => -(e.duration().as_nanos() as i64),
    }
}

/// The verdict of the sample whose message info carried this publisher
/// GID, source timestamp (ns since the epoch; 0 when absent) and
/// publication sequence number. `None` without the E2E library, or when no
/// recent sample had that identity. `N` is the distribution's GID size: 24 on
/// Humble, 16 from Jazzy on.
pub fn verdict_of<const N: usize>(
    publisher_gid: &[u8; N],
    source_timestamp_ns: i64,
    publication_sequence_number: u64,
) -> Option<Verdict> {
    let f = lookup_of()?;
    let mut raw = blank();
    // The library reads as many bytes as its distribution's GID has, at most
    // 24, so it is always given 24.
    let mut gid = [0u8; 24];
    gid.get_mut(..N)?.copy_from_slice(publisher_gid);
    // SAFETY: the GID is 24 readable bytes; `raw` is writable and sized.
    (unsafe {
        f(
            gid.as_ptr(),
            source_timestamp_ns,
            publication_sequence_number,
            &mut raw,
        )
    } == 0)
        .then_some(Verdict(raw))
}

/// The verdict of the last protected sample taken on this thread: call it
/// in the subscription callback. `None` without the E2E library, or before
/// this thread took a protected sample.
pub fn last_verdict() -> Option<Verdict> {
    let f = lookup()?;
    let mut raw = blank();
    // SAFETY: `raw` is writable and its `size` says how large it is.
    (unsafe { f(&mut raw) } == 0).then_some(Verdict(raw))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_layout_is_the_header_s() {
        assert_eq!(std::mem::size_of::<RawVerdict>(), 72);
        assert_eq!(std::mem::offset_of!(RawVerdict, publisher_gid), 40);
    }

    #[test]
    fn without_the_library_there_is_no_verdict() {
        assert!(last_verdict().is_none());
        assert!(verdict_of(&[0; 24], 0, 0).is_none());
        assert!(verdict_of(&[0; 16], 0, 0).is_none());
    }
}
