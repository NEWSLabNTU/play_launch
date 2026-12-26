//! Host checks (`docs/design/big-system-observability.md` §L): the facts
//! about the machine and the middleware setup that decide whether a ROS
//! system can work at all, and that nobody looks at until it does not.
//!
//! - **Which RMW, and which DDS config file it reads.** `RMW_IMPLEMENTATION`
//!   unset means the distro default (Fast DDS on Humble and Jazzy), and a
//!   `CYCLONEDDS_URI` beside it is read by nothing. Found on this repo's own
//!   Autoware fixture, which sets a `cyclonedds.xml` and ran Fast DDS.
//! - **Cyclone's socket buffer against the kernel's.** A Cyclone config with
//!   `SocketReceiveBufferSize min=` above `net.core.rmem_max` makes every
//!   participant fail to start.
//! - **`/dev/shm`**: how full, and Fast DDS ports and segments whose owner is
//!   gone. Fast DDS holds a `flock` on each one's `_el`/`_sl` file while it is
//!   open; `fastdds shm clean` takes that lock to test it. Taking it here,
//!   while nodes start, could race their own locking, so this reads
//!   `/proc/locks` and matches inodes instead: the same answer, read-only.
//!   Nothing is deleted.
//! - **Disk under the log directory**, and **swapping** (pages in and out
//!   since the last check), which turns every latency on the host into noise.
//! - **Pressure** (`/proc/pressure/{cpu,memory,io}`, PSI): the share of time
//!   tasks stalled waiting for a CPU, for memory reclaim, or for the disk,
//!   since the last read. Swapping is one cause of a memory stall; reclaim of
//!   the page cache and `memory.high` throttling are others that no counter
//!   above sees. A kernel without PSI (`5.15.148-tegra` builds it out, and
//!   `psi=0` turns it off) reports `pressure: None` and raises nothing: there
//!   is no substitute reading, and an absent one is not zero.
//!
//! Read every [`HOST_PERIOD`] on a blocking thread; a few thousand `stat`s
//! on a busy `/dev/shm`, milliseconds.

use std::{
    collections::HashSet,
    os::unix::fs::MetadataExt,
    path::{Path, PathBuf},
    time::Duration,
};

use serde::Serialize;

use super::{Condition, Link, Severity, Subject};

pub const HOST_PERIOD: Duration = Duration::from_secs(60);
/// Free space under the log directory below this is a warning…
const DISK_WARN_BYTES: u64 = 2 << 30;
/// …and below this an error: logs stop, and with them most of this page.
const DISK_ERROR_BYTES: u64 = 256 << 20;
/// `/dev/shm` fuller than this is a warning: Fast DDS's next segment fails.
const SHM_WARN_PERCENT: f64 = 80.0;
/// Pages swapped in or out per second, averaged over the period.
const SWAP_WARN_PAGES_PER_S: f64 = 100.0;
/// Percent of the period in which some task waited for memory…
const MEMORY_SOME_WARN_PERCENT: f64 = 10.0;
/// …or in which every runnable task did: a warning, and an error past ten
/// times that.
const MEMORY_FULL_WARN_PERCENT: f64 = 2.0;
/// Percent of the period in which every runnable task waited for the disk.
const IO_FULL_WARN_PERCENT: f64 = 10.0;
/// Percent of the period in which some runnable task waited for a CPU. Common
/// on a busy desktop, so information only.
const CPU_SOME_INFO_PERCENT: f64 = 80.0;

#[derive(Debug, Clone, Default, Serialize, PartialEq)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct HostFacts {
    /// `RMW_IMPLEMENTATION` as set, or `None`.
    pub rmw_env: Option<String>,
    /// The RMW in effect: the variable, else the distro's default.
    pub rmw: String,
    pub rmw_is_default: bool,
    pub ros_distro: Option<String>,
    /// DDS configuration variables set, `NAME=value`.
    pub dds_config: Vec<String>,
    /// Cyclone's `SocketReceiveBufferSize min`, bytes, when its config says.
    pub cyclone_rcvbuf_min: Option<u64>,
    pub rmem_max: Option<u64>,
    pub wmem_max: Option<u64>,
    pub shm_total: Option<u64>,
    pub shm_used: Option<u64>,
    /// Fast DDS ports and segments in `/dev/shm`, by whether a process
    /// still holds them.
    pub fastdds_live: usize,
    pub fastdds_zombie: usize,
    /// Bytes the zombies hold.
    pub fastdds_zombie_bytes: u64,
    pub log_dir: PathBuf,
    pub disk_free: Option<u64>,
    pub disk_total: Option<u64>,
    pub swap_total: Option<u64>,
    pub swap_used: Option<u64>,
    /// Pages swapped in plus out per second since the previous read.
    pub swap_pages_per_s: Option<f64>,
    /// `ROS_DOMAIN_ID`, 0 when unset.
    pub domain_id: u32,
    /// UDP datagrams the kernel dropped for a full receive buffer, host-wide
    /// (`/proc/net/snmp` `RcvbufErrors`), per minute since the last read.
    pub udp_rcvbuf_errors_per_min: Option<f64>,
    /// Drops on sockets bound to this domain's DDS ports (`/proc/net/udp`,
    /// `udp6`), per minute since the last read, and how many such sockets.
    pub domain_udp_drops_per_min: Option<f64>,
    pub domain_udp_sockets: usize,
    /// Cyclone's `ParticipantIndex` and `MaxAutoParticipantIndex`, when its
    /// config sets them.
    pub cyclone_participant_index: Option<String>,
    pub cyclone_max_auto_index: Option<u32>,
    /// `net.ipv4.ipfrag_time` (s) and `ipfrag_high_thresh` (bytes): how long
    /// the kernel keeps the fragments of an incomplete datagram, and how
    /// much it keeps before dropping every new one.
    pub ipfrag_time_s: Option<u64>,
    pub ipfrag_high_thresh: Option<u64>,
    /// Pressure stall information, `None` where the kernel has none.
    pub pressure: Option<Pressure>,
}

/// The share of time tasks stalled, per resource, in percent of the period
/// since the previous read (the kernel's 60 s average on the first read).
#[derive(Debug, Clone, Default, Serialize, PartialEq)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct Pressure {
    pub cpu: Option<Stall>,
    pub memory: Option<Stall>,
    pub io: Option<Stall>,
}

#[derive(Debug, Clone, Copy, Default, Serialize, PartialEq)]
#[cfg_attr(test, derive(ts_rs::TS))]
#[cfg_attr(all(test, feature = "bindings"), ts(export))]
pub struct Stall {
    /// At least one task was waiting.
    pub some: f64,
    /// Every non-idle task was waiting at once. The kernel reports `full`
    /// for the CPU too, and host-wide it is always 0.
    pub full: f64,
}

/// One `/proc/pressure/*` file: `(avg60, total µs)` for `some` and `full`.
/// A file with no `full` line (the CPU's before 5.13) reads `full` as 0.
fn parse_psi(text: &str) -> Option<[(f64, u64); 2]> {
    let mut out = [None, Some((0.0, 0))];
    for line in text.lines() {
        let mut f = line.split_whitespace();
        let slot = match f.next()? {
            "some" => 0,
            "full" => 1,
            _ => continue,
        };
        let (mut avg60, mut total) = (None, None);
        for kv in f {
            match kv.split_once('=') {
                Some(("avg60", v)) => avg60 = v.parse::<f64>().ok(),
                Some(("total", v)) => total = v.parse::<u64>().ok(),
                _ => {}
            }
        }
        out[slot] = Some((avg60?, total?));
    }
    Some([out[0]?, out[1]?])
}

/// The stall of one resource since `prev` (`total` µs of some and full at an
/// instant), else the kernel's own 60 s average.
fn stall(
    read: [(f64, u64); 2],
    prev: Option<(std::time::Instant, [u64; 2])>,
    now: std::time::Instant,
) -> Stall {
    let pct = |i: usize| match prev {
        Some((t, p)) => {
            let us = now.duration_since(t).as_micros().max(1) as f64;
            (read[i].1.saturating_sub(p[i]) as f64 * 100.0 / us).min(100.0)
        }
        None => read[i].0,
    };
    Stall {
        some: pct(0),
        full: pct(1),
    }
}

/// `/proc/pressure`, `None` when the kernel has no PSI: the directory is
/// absent, or its files fail to read (`psi=0` answers `EOPNOTSUPP`).
fn read_pressure(dir: &Path, state: &mut HostState, now: std::time::Instant) -> Option<Pressure> {
    let mut any = false;
    let mut one = |name: &str, slot: usize| {
        let read = parse_psi(&std::fs::read_to_string(dir.join(name)).ok()?)?;
        any = true;
        let s = stall(read, state.last_psi[slot], now);
        state.last_psi[slot] = Some((now, [read[0].1, read[1].1]));
        Some(s)
    };
    let p = Pressure {
        cpu: one("cpu", 0),
        memory: one("memory", 1),
        io: one("io", 2),
    };
    any.then_some(p)
}

/// The UDP port range of a DDS domain under the RTPS default mapping:
/// `7400 + 250 * domain`, 250 ports wide.
pub fn domain_ports(domain: u32) -> std::ops::Range<u32> {
    let base = 7400 + 250 * domain;
    base..base + 250
}

/// (sockets, total drops) on local ports in `ports`, from `/proc/net/udp`
/// and `udp6`: the port is the hex after the colon of `local_address`, the
/// drop count the last column.
pub(crate) fn udp_drops(ports: &std::ops::Range<u32>) -> (usize, u64) {
    let mut sockets = 0;
    let mut drops = 0u64;
    for file in ["/proc/net/udp", "/proc/net/udp6"] {
        let Ok(text) = std::fs::read_to_string(file) else {
            continue;
        };
        for line in text.lines().skip(1) {
            let mut f = line.split_whitespace();
            let Some(local) = f.nth(1) else { continue };
            let Some(port) = local
                .rsplit(':')
                .next()
                .and_then(|p| u32::from_str_radix(p, 16).ok())
            else {
                continue;
            };
            if ports.contains(&port) {
                sockets += 1;
                drops += line
                    .split_whitespace()
                    .last()
                    .and_then(|d| d.parse::<u64>().ok())
                    .unwrap_or(0);
            }
        }
    }
    (sockets, drops)
}

fn udp_rcvbuf_errors() -> Option<u64> {
    let text = std::fs::read_to_string("/proc/net/snmp").ok()?;
    let mut lines = text.lines().filter(|l| l.starts_with("Udp:"));
    let names: Vec<&str> = lines.next()?.split_whitespace().collect();
    let values: Vec<&str> = lines.next()?.split_whitespace().collect();
    let i = names.iter().position(|n| *n == "RcvbufErrors")?;
    values.get(i)?.parse().ok()
}

/// An element's text in Cyclone XML: `<Name>value</Name>`.
fn xml_text(text: &str, name: &str) -> Option<String> {
    let open = format!("<{name}>");
    let start = text.find(&open)? + open.len();
    let end = text[start..].find('<')? + start;
    Some(text[start..end].trim().to_string())
}

fn cyclone_texts(uri: &str) -> Vec<String> {
    uri.split(',')
        .filter_map(|part| {
            let part = part.trim();
            if part.starts_with('<') {
                Some(part.to_string())
            } else {
                std::fs::read_to_string(part.strip_prefix("file://").unwrap_or(part)).ok()
            }
        })
        .collect()
}

/// What `read` needs to carry from one call to the next.
#[derive(Debug, Default)]
pub struct HostState {
    last_swap: Option<(std::time::Instant, u64)>,
    last_domain_drops: Option<(std::time::Instant, u64)>,
    last_rcvbuf: Option<(std::time::Instant, u64)>,
    /// `total` µs of some and full stall, for cpu, memory and io.
    last_psi: [Option<(std::time::Instant, [u64; 2])>; 3],
}

fn read_u64(path: &str) -> Option<u64> {
    std::fs::read_to_string(path).ok()?.trim().parse().ok()
}

fn statvfs(path: &Path) -> Option<(u64, u64)> {
    use std::os::unix::ffi::OsStrExt;
    let c = std::ffi::CString::new(path.as_os_str().as_bytes()).ok()?;
    let mut s: libc::statvfs = unsafe { std::mem::zeroed() };
    // SAFETY: a valid C string and an out-pointer to a zeroed struct.
    if unsafe { libc::statvfs(c.as_ptr(), &mut s) } != 0 {
        return None;
    }
    let frag = s.f_frsize as u64;
    Some((s.f_blocks as u64 * frag, s.f_bavail as u64 * frag))
}

/// Cyclone's size syntax: a number and an optional unit, `kB`/`KiB` and so on
/// all 1024-based, as Cyclone reads them.
fn parse_cyclone_size(s: &str) -> Option<u64> {
    let s = s.trim();
    let split = s
        .find(|c: char| !c.is_ascii_digit() && c != '.')
        .unwrap_or(s.len());
    let (num, unit) = s.split_at(split);
    let n: f64 = num.parse().ok()?;
    let mult = match unit.trim().to_ascii_lowercase().as_str() {
        "" | "b" => 1u64,
        "kb" | "kib" => 1 << 10,
        "mb" | "mib" => 1 << 20,
        "gb" | "gib" => 1 << 30,
        _ => return None,
    };
    Some((n * mult as f64) as u64)
}

/// `SocketReceiveBufferSize min="…"` from a `CYCLONEDDS_URI`: a `file://`
/// path, a bare path, or inline XML; several comma-separated are allowed.
fn cyclone_rcvbuf_min(uri: &str) -> Option<u64> {
    let mut texts = Vec::new();
    for part in uri.split(',') {
        let part = part.trim();
        if part.starts_with('<') {
            texts.push(part.to_string());
        } else if let Ok(t) = std::fs::read_to_string(part.strip_prefix("file://").unwrap_or(part))
        {
            texts.push(t);
        }
    }
    texts.iter().find_map(|t| {
        let i = t.find("SocketReceiveBufferSize")?;
        let rest = &t[i..t[i..].find('>').map_or(t.len(), |e| i + e)];
        let m = rest.find("min=")? + 4;
        let q = rest[m..].chars().next()?;
        let body = &rest[m + 1..];
        parse_cyclone_size(&body[..body.find(q)?])
    })
}

/// Inodes (device major, minor, inode) holding a lock, from `/proc/locks`.
fn locked_inodes() -> HashSet<(u32, u32, u64)> {
    let Ok(text) = std::fs::read_to_string("/proc/locks") else {
        return HashSet::new();
    };
    text.lines()
        .filter_map(|l| {
            // `1: FLOCK  ADVISORY  WRITE 1234 00:1a:5678 0 EOF`; a blocked
            // waiter's line has a `->` before the type.
            let f: Vec<&str> = l.split_whitespace().filter(|w| *w != "->").collect();
            let mut id = f.get(5)?.split(':');
            let maj = u32::from_str_radix(id.next()?, 16).ok()?;
            let min = u32::from_str_radix(id.next()?, 16).ok()?;
            let ino = id.next()?.parse().ok()?;
            Some((maj, min, ino))
        })
        .collect()
}

/// Fast DDS ports and segments in `dir`: (live, zombie, zombie bytes).
fn fastdds_shm(dir: &Path) -> (usize, usize, u64) {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return (0, 0, 0);
    };
    let locked = locked_inodes();
    let (mut live, mut zombie, mut bytes) = (0, 0, 0u64);
    for e in entries.flatten() {
        let name = e.file_name();
        let Some(name) = name.to_str() else { continue };
        if !name.starts_with("fastrtps_") {
            continue;
        }
        let Some(base) = name
            .strip_suffix("_el")
            .or_else(|| name.strip_suffix("_sl"))
        else {
            continue;
        };
        let Ok(meta) = e.metadata() else { continue };
        let dev = meta.dev();
        let key = (libc::major(dev), libc::minor(dev), meta.ino());
        if locked.contains(&key) {
            live += 1;
        } else {
            zombie += 1;
            bytes += std::fs::metadata(dir.join(base)).map_or(0, |m| m.len());
        }
    }
    (live, zombie, bytes)
}

/// Read the host. Blocking.
pub fn read(log_dir: &Path, state: &mut HostState) -> HostFacts {
    let env = |k: &str| std::env::var(k).ok().filter(|v| !v.is_empty());
    let rmw_env = env("RMW_IMPLEMENTATION");
    let rmw = rmw_env
        .clone()
        .unwrap_or_else(|| "rmw_fastrtps_cpp".to_string());
    let dds_config: Vec<String> = [
        "CYCLONEDDS_URI",
        "FASTRTPS_DEFAULT_PROFILES_FILE",
        "FASTDDS_DEFAULT_PROFILES_FILE",
        "RMW_FASTRTPS_USE_QOS_FROM_XML",
        "ROS_LOCALHOST_ONLY",
        "ROS_AUTOMATIC_DISCOVERY_RANGE",
    ]
    .iter()
    .filter_map(|k| env(k).map(|v| format!("{k}={v}")))
    .collect();
    let (shm_total, shm_free) = statvfs(Path::new("/dev/shm")).unzip();
    let (fastdds_live, fastdds_zombie, fastdds_zombie_bytes) = fastdds_shm(Path::new("/dev/shm"));
    let (disk_total, disk_free) = statvfs(log_dir).unzip();

    let meminfo = std::fs::read_to_string("/proc/meminfo").unwrap_or_default();
    let kb = |key: &str| {
        meminfo
            .lines()
            .find(|l| l.starts_with(key))
            .and_then(|l| l.split_whitespace().nth(1)?.parse::<u64>().ok())
            .map(|k| k * 1024)
    };
    let swap_total = kb("SwapTotal:");
    let swap_used = swap_total
        .zip(kb("SwapFree:"))
        .map(|(t, f)| t.saturating_sub(f));
    let vmstat = std::fs::read_to_string("/proc/vmstat").unwrap_or_default();
    let pages = vmstat
        .lines()
        .filter(|l| l.starts_with("pswpin ") || l.starts_with("pswpout "))
        .filter_map(|l| l.split_whitespace().nth(1)?.parse::<u64>().ok())
        .sum::<u64>();
    let now = std::time::Instant::now();
    let swap_pages_per_s = state.last_swap.map(|(t, p)| {
        pages.saturating_sub(p) as f64 / now.duration_since(t).as_secs_f64().max(1.0)
    });
    state.last_swap = Some((now, pages));

    let domain_id = env("ROS_DOMAIN_ID")
        .and_then(|v| v.parse().ok())
        .unwrap_or(0);
    let (domain_udp_sockets, drops) = udp_drops(&domain_ports(domain_id));
    let rcvbuf = udp_rcvbuf_errors();
    let per_min = |prev: Option<(std::time::Instant, u64)>, cur: u64| {
        prev.map(|(t, p)| {
            cur.saturating_sub(p) as f64 * 60.0 / now.duration_since(t).as_secs_f64().max(1.0)
        })
    };
    let domain_udp_drops_per_min = per_min(state.last_domain_drops, drops);
    state.last_domain_drops = Some((now, drops));
    let udp_rcvbuf_errors_per_min = rcvbuf.and_then(|r| per_min(state.last_rcvbuf, r));
    state.last_rcvbuf = rcvbuf.map(|r| (now, r));
    let cyclone = env("CYCLONEDDS_URI")
        .map(|u| cyclone_texts(&u))
        .unwrap_or_default();
    let cyclone_participant_index = cyclone.iter().find_map(|t| xml_text(t, "ParticipantIndex"));
    let cyclone_max_auto_index = cyclone
        .iter()
        .find_map(|t| xml_text(t, "MaxAutoParticipantIndex"))
        .and_then(|v| v.parse().ok());
    let pressure = read_pressure(Path::new("/proc/pressure"), state, now);

    HostFacts {
        rmw_is_default: rmw_env.is_none(),
        rmw_env,
        rmw,
        ros_distro: env("ROS_DISTRO"),
        cyclone_rcvbuf_min: env("CYCLONEDDS_URI").and_then(|u| cyclone_rcvbuf_min(&u)),
        dds_config,
        rmem_max: read_u64("/proc/sys/net/core/rmem_max"),
        wmem_max: read_u64("/proc/sys/net/core/wmem_max"),
        shm_used: shm_total.zip(shm_free).map(|(t, f)| t.saturating_sub(f)),
        shm_total,
        fastdds_live,
        fastdds_zombie,
        fastdds_zombie_bytes,
        log_dir: std::fs::canonicalize(log_dir).unwrap_or_else(|_| log_dir.to_path_buf()),
        disk_free,
        disk_total,
        swap_total,
        swap_used,
        swap_pages_per_s,
        domain_id,
        udp_rcvbuf_errors_per_min,
        domain_udp_drops_per_min,
        domain_udp_sockets,
        cyclone_participant_index,
        cyclone_max_auto_index,
        ipfrag_time_s: read_u64("/proc/sys/net/ipv4/ipfrag_time"),
        ipfrag_high_thresh: read_u64("/proc/sys/net/ipv4/ipfrag_high_thresh"),
        pressure,
    }
}

/// A message larger than this is IP-fragmented wherever it travels over UDP
/// on a path with a smaller MTU: one UDP datagram holds at most 64 KiB.
pub const FRAGMENTED_BYTES: f64 = 65_536.0;
/// What Autoware's DDS guide sets, for comparison in the report.
const GUIDE_IPFRAG_TIME_S: u64 = 3;
const GUIDE_IPFRAG_HIGH_THRESH: u64 = 128 << 20;

/// `large_udp_message` (phase 89 D2): a topic whose messages are larger than
/// a UDP datagram, taken in another process, with the kernel's reassembly
/// settings beside it. A warning only where the transport is UDP for certain
/// (Cyclone DDS, whose shared memory is off unless configured) and the
/// settings are below the guide's; Fast DDS carries same-host traffic over
/// shared memory by default, so there it is information for the multi-host
/// case.
pub(crate) fn large_message_conditions(
    rows: &[crate::interception::live::LiveRow],
    h: Option<&HostFacts>,
) -> Vec<Condition> {
    use crate::interception::endpoint_stats::Direction;
    use std::collections::{BTreeMap, BTreeSet};
    // topic -> (largest mean publish size, its publish rate, publishing
    // members, subscribing members).
    #[derive(Default)]
    struct T<'a> {
        bytes: f64,
        rate: f64,
        pubs: BTreeSet<&'a str>,
        subs: BTreeSet<&'a str>,
    }
    let mut topics: BTreeMap<&str, T> = BTreeMap::new();
    for r in rows {
        let Some(topic) = r.topic.as_deref() else {
            continue;
        };
        let t = topics.entry(topic).or_default();
        match r.direction {
            Direction::Pub => {
                if let Some(b) = r.mean_message_bytes
                    && b > t.bytes
                {
                    t.bytes = b;
                    t.rate = r.rate_10s;
                }
                t.pubs.insert(r.member.as_str());
            }
            Direction::Sub => {
                t.subs.insert(r.member.as_str());
            }
        }
    }
    let cyclone = h.is_some_and(|h| h.rmw.contains("cyclonedds"));
    let below_guide = h.is_some_and(|h| {
        h.ipfrag_time_s.is_some_and(|t| t > GUIDE_IPFRAG_TIME_S)
            || h.ipfrag_high_thresh
                .is_some_and(|b| b < GUIDE_IPFRAG_HIGH_THRESH)
    });
    let fmt_opt = |v: Option<u64>, f: &dyn Fn(u64) -> String| v.map_or("unknown".to_string(), f);
    let mut out = Vec::new();
    for (topic, t) in topics {
        if t.bytes <= FRAGMENTED_BYTES || t.rate <= 0.0 {
            continue;
        }
        let others = t.subs.iter().filter(|m| !t.pubs.contains(*m)).count();
        if others == 0 {
            continue;
        }
        let size = if t.bytes >= (1 << 20) as f64 {
            format!("{:.1} MiB", t.bytes / (1 << 20) as f64)
        } else {
            format!("{:.0} KiB", t.bytes / 1024.0)
        };
        let ipfrag_time = fmt_opt(h.and_then(|h| h.ipfrag_time_s), &|t| format!("{t} s"));
        let ipfrag_high = fmt_opt(h.and_then(|h| h.ipfrag_high_thresh), &|b| mib(b));
        out.push(Condition {
            key: format!("large_udp_message:{topic}"),
            kind: "large_udp_message",
            severity: if cyclone && below_guide {
                Severity::Warning
            } else {
                Severity::Info
            },
            subject: Subject {
                kind: "topic",
                name: topic.to_string(),
            },
            title: format!(
                "{size} messages at {:.1} Hz to {others} other process{}",
                t.rate,
                if others == 1 { "" } else { "es" }
            ),
            detail: format!(
                "Over UDP a message this size is split into IP fragments wherever the \
                 path's MTU is smaller than the datagram (between hosts always). One lost \
                 fragment keeps the rest of its message in the kernel's reassembly buffer \
                 for net.ipv4.ipfrag_time ({ipfrag_time} here), and once \
                 net.ipv4.ipfrag_high_thresh ({ipfrag_high} here) is full every new \
                 fragment is dropped, so whole messages vanish. Autoware's DDS guide sets \
                 ipfrag_time={GUIDE_IPFRAG_TIME_S} and ipfrag_high_thresh={GUIDE_IPFRAG_HIGH_THRESH}. {}",
                if cyclone {
                    "Cyclone DDS sends it over UDP unless its shared memory is configured"
                } else {
                    "Fast DDS's shared-memory transport (on by default) carries it within \
                     one host; this matters when it crosses hosts or that transport is off"
                }
            ),
            link: Some(Link {
                view: "entities",
                target: Some(topic.to_string()),
            }),
        });
    }
    out
}

fn mib(b: u64) -> String {
    if b >= 1 << 30 {
        format!("{:.1} GiB", b as f64 / (1u64 << 30) as f64)
    } else {
        format!("{:.0} MiB", b as f64 / (1u64 << 20) as f64)
    }
}

fn host_condition(
    key: &str,
    kind: &'static str,
    severity: Severity,
    title: String,
    detail: String,
) -> Condition {
    Condition {
        key: key.to_string(),
        kind,
        severity,
        subject: Subject {
            kind: "host",
            name: "host".to_string(),
        },
        title,
        detail,
        link: Some(Link {
            view: "health",
            target: Some("host".to_string()),
        }),
    }
}

pub fn host_conditions(h: &HostFacts) -> Vec<Condition> {
    let mut out = Vec::new();
    let cyclone = h.rmw.contains("cyclonedds");
    let fastdds = h.rmw.contains("fastrtps") || h.rmw.contains("fastdds");
    let has = |k: &str| h.dds_config.iter().any(|c| c.starts_with(&format!("{k}=")));
    let default_note = if h.rmw_is_default {
        " (RMW_IMPLEMENTATION is unset, so the distro default)"
    } else {
        ""
    };
    if has("CYCLONEDDS_URI") && !cyclone {
        out.push(host_condition(
            "rmw_config_ignored:CYCLONEDDS_URI",
            "rmw_config_ignored",
            Severity::Warning,
            "CYCLONEDDS_URI is set, but the RMW is not Cyclone DDS".to_string(),
            format!(
                "the middleware is {}{default_note}; it never reads that file. Set \
                 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp to use it, or unset it",
                h.rmw
            ),
        ));
    }
    for k in [
        "FASTRTPS_DEFAULT_PROFILES_FILE",
        "FASTDDS_DEFAULT_PROFILES_FILE",
    ] {
        if has(k) && !fastdds {
            out.push(host_condition(
                &format!("rmw_config_ignored:{k}"),
                "rmw_config_ignored",
                Severity::Warning,
                format!("{k} is set, but the RMW is not Fast DDS"),
                format!("the middleware is {}; it never reads that file", h.rmw),
            ));
        }
    }
    if cyclone
        && let (Some(min), Some(rmem)) = (h.cyclone_rcvbuf_min, h.rmem_max)
        && min > rmem
    {
        out.push(host_condition(
            "socket_buffer",
            "socket_buffer",
            Severity::Error,
            "Cyclone DDS asks for a larger receive buffer than the kernel allows".to_string(),
            format!(
                "SocketReceiveBufferSize min is {} but net.core.rmem_max is {}: every \
                 participant fails to start. sudo sysctl -w net.core.rmem_max={min}",
                mib(min),
                mib(rmem)
            ),
        ));
    }
    if let (Some(t), Some(u)) = (h.shm_total, h.shm_used)
        && t > 0
        && u as f64 * 100.0 / t as f64 > SHM_WARN_PERCENT
    {
        out.push(host_condition(
            "shm_full",
            "shm_full",
            Severity::Warning,
            format!("/dev/shm is {:.0}% full", u as f64 * 100.0 / t as f64),
            format!(
                "{} of {}; shared-memory transports fail to create segments when it fills",
                mib(u),
                mib(t)
            ),
        ));
    }
    if h.fastdds_zombie > 0 {
        out.push(host_condition(
            "shm_zombies",
            "shm_zombies",
            Severity::Info,
            format!(
                "{} Fast DDS shared-memory files in /dev/shm belong to no process",
                h.fastdds_zombie
            ),
            format!(
                "left by processes that died without cleaning up, {} in all ({} still in \
                 use). `fastdds shm clean` removes them; play_launch deletes nothing",
                mib(h.fastdds_zombie_bytes),
                h.fastdds_live
            ),
        ));
    }
    if let Some(free) = h.disk_free
        && free < DISK_WARN_BYTES
    {
        out.push(host_condition(
            "disk_low",
            "disk_low",
            if free < DISK_ERROR_BYTES {
                Severity::Error
            } else {
                Severity::Warning
            },
            format!("{} free under the log directory", mib(free)),
            format!(
                "{} holds every node's output; when the disk fills, logs stop",
                h.log_dir.display()
            ),
        ));
    }
    if let Some(rate) = h.swap_pages_per_s
        && rate > SWAP_WARN_PAGES_PER_S
    {
        out.push(host_condition(
            "swapping",
            "swapping",
            Severity::Warning,
            format!("the host is swapping, {rate:.0} pages/s"),
            format!(
                "{} of swap in use; a node whose pages are swapped out stalls for \
                 milliseconds per fault, which reads as latency everywhere",
                h.swap_used.map_or("?".to_string(), mib)
            ),
        ));
    }
    out.extend(pressure_conditions(h.pressure.as_ref()));
    out
}

/// `memory_pressure`, `io_pressure`, `cpu_pressure`. Nothing where the kernel
/// reports no pressure: absent is not calm.
fn pressure_conditions(p: Option<&Pressure>) -> Vec<Condition> {
    let mut out = Vec::new();
    let Some(p) = p else { return out };
    if let Some(m) = p.memory
        && (m.some >= MEMORY_SOME_WARN_PERCENT || m.full >= MEMORY_FULL_WARN_PERCENT)
    {
        out.push(host_condition(
            "memory_pressure",
            "memory_pressure",
            if m.full >= 10.0 * MEMORY_FULL_WARN_PERCENT {
                Severity::Error
            } else {
                Severity::Warning
            },
            format!(
                "tasks waited for memory {:.0}% of the time, all of them at once {:.0}%",
                m.some, m.full
            ),
            "a task that waits for reclaim (page cache, swap, a cgroup's memory.high) \
             stalls wherever it allocates or touches a page, so latency rises everywhere \
             while the memory figures may still look fine (/proc/pressure/memory)"
                .to_string(),
        ));
    }
    if let Some(io) = p.io
        && io.full >= IO_FULL_WARN_PERCENT
    {
        out.push(host_condition(
            "io_pressure",
            "io_pressure",
            Severity::Warning,
            format!(
                "every runnable task waited for the disk {:.0}% of the time",
                io.full
            ),
            format!(
                "some task waited {:.0}% of the time. A node that writes its log or a \
                 file synchronously blocks for as long as the disk takes; a real-time \
                 callback doing so is reported as rt_callback_blocked (/proc/pressure/io)",
                io.some
            ),
        ));
    }
    if let Some(cpu) = p.cpu
        && cpu.some >= CPU_SOME_INFO_PERCENT
    {
        out.push(host_condition(
            "cpu_pressure",
            "cpu_pressure",
            Severity::Info,
            format!(
                "runnable tasks waited for a CPU {:.0}% of the time",
                cpu.some
            ),
            "more work is ready than the CPUs run; ordinary nodes fall behind first \
             (/proc/pressure/cpu)"
                .to_string(),
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn facts() -> HostFacts {
        HostFacts {
            rmw: "rmw_fastrtps_cpp".into(),
            rmw_is_default: true,
            rmem_max: Some(212_992),
            shm_total: Some(1 << 30),
            shm_used: Some(1 << 20),
            disk_free: Some(100 << 30),
            ..Default::default()
        }
    }

    fn kinds(h: &HostFacts) -> Vec<&'static str> {
        host_conditions(h).iter().map(|c| c.kind).collect()
    }

    #[test]
    fn a_healthy_host_reports_nothing() {
        assert!(kinds(&facts()).is_empty());
    }

    #[test]
    fn a_cyclone_config_under_fast_dds_is_ignored_and_said_so() {
        let mut h = facts();
        h.dds_config = vec!["CYCLONEDDS_URI=file:///x/cyclonedds.xml".into()];
        let c = host_conditions(&h);
        assert_eq!(c.len(), 1);
        assert_eq!(c[0].kind, "rmw_config_ignored");
        assert!(c[0].detail.contains("unset"), "{}", c[0].detail);
        h.rmw = "rmw_cyclonedds_cpp".into();
        assert!(kinds(&h).is_empty(), "Cyclone reads it");
    }

    #[test]
    fn a_receive_buffer_above_rmem_max_is_an_error_under_cyclone_only() {
        let mut h = facts();
        h.cyclone_rcvbuf_min = Some(10 << 20);
        assert!(kinds(&h).is_empty(), "Fast DDS does not read it");
        h.rmw = "rmw_cyclonedds_cpp".into();
        assert_eq!(kinds(&h), ["socket_buffer"]);
        h.rmem_max = Some(2_147_483_647);
        assert!(kinds(&h).is_empty());
    }

    #[test]
    fn disk_shm_zombies_and_swapping() {
        let mut h = facts();
        h.disk_free = Some(100 << 20);
        h.shm_used = Some(900 << 20);
        h.fastdds_zombie = 3;
        h.swap_pages_per_s = Some(500.0);
        let c = host_conditions(&h);
        let k: Vec<_> = c.iter().map(|c| (c.kind, c.severity)).collect();
        assert!(k.contains(&("disk_low", Severity::Error)), "{k:?}");
        assert!(k.contains(&("shm_full", Severity::Warning)), "{k:?}");
        assert!(k.contains(&("shm_zombies", Severity::Info)), "{k:?}");
        assert!(k.contains(&("swapping", Severity::Warning)), "{k:?}");
    }

    #[test]
    fn pressure_parses_and_is_judged_only_where_the_kernel_reports_it() {
        let mem = "some avg10=1.00 avg60=12.50 avg300=3.00 total=1000\n\
                   full avg10=0.00 avg60=0.50 avg300=0.10 total=400\n";
        assert_eq!(parse_psi(mem), Some([(12.5, 1000), (0.5, 400)]));
        // The CPU's file before 5.13 has no `full` line.
        let cpu = "some avg10=0.00 avg60=90.00 avg300=0.00 total=7\n";
        assert_eq!(parse_psi(cpu), Some([(90.0, 7), (0.0, 0)]));
        assert_eq!(parse_psi("some avg10=x\n"), None);
        assert_eq!(parse_psi(""), None);

        let t0 = std::time::Instant::now();
        let t1 = t0 + Duration::from_secs(10);
        // 2 s of some and 0.5 s of full stall in 10 s.
        let s = stall(
            [(0.0, 3_000_000), (0.0, 600_000)],
            Some((t0, [1_000_000, 100_000])),
            t1,
        );
        assert!(
            (s.some - 20.0).abs() < 1e-9 && (s.full - 5.0).abs() < 1e-9,
            "{s:?}"
        );
        // First read: the kernel's 60 s average.
        assert_eq!(
            stall([(7.0, 1), (1.0, 1)], None, t1),
            Stall {
                some: 7.0,
                full: 1.0
            }
        );

        let mut h = facts();
        assert!(kinds(&h).is_empty(), "no PSI raises nothing");
        h.pressure = Some(Pressure::default());
        assert!(kinds(&h).is_empty(), "a resource not read raises nothing");
        h.pressure = Some(Pressure {
            cpu: Some(Stall {
                some: 95.0,
                full: 0.0,
            }),
            memory: Some(Stall {
                some: 30.0,
                full: 25.0,
            }),
            io: Some(Stall {
                some: 40.0,
                full: 12.0,
            }),
        });
        let c = host_conditions(&h);
        let k: Vec<_> = c.iter().map(|c| (c.kind, c.severity)).collect();
        assert!(k.contains(&("memory_pressure", Severity::Error)), "{k:?}");
        assert!(k.contains(&("io_pressure", Severity::Warning)), "{k:?}");
        assert!(k.contains(&("cpu_pressure", Severity::Info)), "{k:?}");
        h.pressure = Some(Pressure {
            cpu: Some(Stall {
                some: 10.0,
                full: 0.0,
            }),
            memory: Some(Stall {
                some: 1.0,
                full: 2.0,
            }),
            io: Some(Stall {
                some: 50.0,
                full: 1.0,
            }),
        });
        let k: Vec<_> = host_conditions(&h)
            .iter()
            .map(|c| (c.kind, c.severity))
            .collect();
        assert_eq!(k, [("memory_pressure", Severity::Warning)]);
    }

    #[test]
    fn a_kernel_without_psi_reads_as_none() {
        let dir = tempfile::tempdir().unwrap();
        let mut state = HostState::default();
        let now = std::time::Instant::now();
        assert_eq!(
            read_pressure(&dir.path().join("absent"), &mut state, now),
            None
        );
        // `psi=0`: the files exist and fail to read; here, empty ones.
        for f in ["cpu", "memory", "io"] {
            std::fs::write(dir.path().join(f), "").unwrap();
        }
        assert_eq!(read_pressure(dir.path(), &mut state, now), None);
        std::fs::write(
            dir.path().join("io"),
            "some avg10=0 avg60=4.00 avg300=0 total=10\nfull avg10=0 avg60=1.00 avg300=0 total=5\n",
        )
        .unwrap();
        let p = read_pressure(dir.path(), &mut state, now).unwrap();
        assert_eq!((p.cpu, p.memory), (None, None));
        assert_eq!(
            p.io,
            Some(Stall {
                some: 4.0,
                full: 1.0
            })
        );
    }

    #[test]
    fn cyclone_sizes_and_configs_parse() {
        assert_eq!(parse_cyclone_size("10MB"), Some(10 << 20));
        assert_eq!(parse_cyclone_size("64 KiB"), Some(64 << 10));
        assert_eq!(parse_cyclone_size("1000"), Some(1000));
        assert_eq!(parse_cyclone_size("ten"), None);
        let inline = r#"<CycloneDDS><Domain><Internal><SocketReceiveBufferSize min="10MB"/></Internal></Domain></CycloneDDS>"#;
        assert_eq!(cyclone_rcvbuf_min(inline), Some(10 << 20));
        assert_eq!(cyclone_rcvbuf_min("<CycloneDDS/>"), None);
    }

    #[test]
    fn a_held_lock_is_live_and_a_released_one_a_zombie() {
        let dir = tempfile::tempdir().unwrap();
        let held = dir.path().join("fastrtps_aaaaaaaaaaaaaaaa_el");
        let dead = dir.path().join("fastrtps_bbbbbbbbbbbbbbbb_el");
        std::fs::write(
            dir.path().join("fastrtps_bbbbbbbbbbbbbbbb"),
            vec![0u8; 4096],
        )
        .unwrap();
        let f = std::fs::File::create(&held).unwrap();
        std::fs::File::create(&dead).unwrap();
        use std::os::fd::AsRawFd;
        // SAFETY: flock on a descriptor this test owns.
        assert_eq!(unsafe { libc::flock(f.as_raw_fd(), libc::LOCK_SH) }, 0);
        assert_eq!(fastdds_shm(dir.path()), (1, 1, 4096));
        // Unlock, not just close: a child another test is forking holds a copy
        // of the descriptor, and so the lock, until it execs.
        // SAFETY: as above.
        assert_eq!(unsafe { libc::flock(f.as_raw_fd(), libc::LOCK_UN) }, 0);
        assert_eq!(fastdds_shm(dir.path()).0, 0, "released: no longer live");
    }
}
