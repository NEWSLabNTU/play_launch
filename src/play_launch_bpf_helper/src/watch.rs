//! Loads `watch.bpf.c`, gives up the capabilities, and reads the totals.

use crate::protocol::{CpuUsage, ThreadUsage};
use aya::{Btf, Ebpf, include_bytes_aligned, maps::Map, programs::BtfTracePoint};
use std::{
    collections::BTreeSet,
    mem::size_of,
    os::fd::{AsFd, AsRawFd},
    sync::atomic::{AtomicU64, Ordering::Relaxed},
};

const SLOTS: usize = 64;
/// `max_entries` of the two maps.
const CPUS: usize = 1024;
const PLANNED_WORDS: usize = 1 << 16;
/// A real-time priority is below this inside the kernel.
const FIRST_ORDINARY_PRIO: i32 = 100;
/// The inode of the first pid namespace (`PROC_PID_INIT_INO`).
const INIT_PID_NS: &str = "pid:[4026531836]";

/// `struct slot` in watch.bpf.c.
#[repr(C)]
#[derive(Clone, Copy)]
struct Slot {
    tid: u32,
    tgid: u32,
    prio: i32,
    runs: u32,
    ns: u64,
    max_ns: u64,
    last: u64,
}

/// `struct cpu` in watch.bpf.c.
#[repr(C)]
#[derive(Clone, Copy)]
struct Cpu {
    watched: u32,
    tid: u32,
    tgid: u32,
    prio: i32,
    since: u64,
    ordinary_ns: u64,
    lost_ns: u64,
    lost_max_ns: u64,
    displaced_since: u64,
    displaced_ns: u64,
    displaced: u64,
    slots: [Slot; SLOTS],
}

// watch.bpf.c asserts the same numbers.
const _: () = assert!(size_of::<Slot>() == 40 && size_of::<Cpu>() == 72 + 40 * SLOTS);

pub struct Watch {
    cpus: Vec<u32>,
    table: *const Cpu,
    planned: &'static [AtomicU64],
    now_planned: BTreeSet<u32>,
    /// Holds the program attached.
    _bpf: Ebpf,
}

impl Watch {
    pub fn start(cpus: &[u32]) -> Result<Self, String> {
        if let Some(cpu) = cpus.iter().find(|&&c| c as usize >= CPUS) {
            return Err(format!("CPU {cpu} is out of range"));
        }
        // The program sees the ids of the first namespace; in another one the
        // caller's ids name other processes.
        match std::fs::read_link("/proc/self/ns/pid") {
            Ok(ns) if ns.as_os_str() == INIT_PID_NS => {}
            _ => return Err("it runs in a container with its own process ids".into()),
        }
        let text = |what: &str, e: &dyn std::fmt::Display| format!("{what}: {e}");
        let btf = Btf::from_sys_fs().map_err(|e| {
            text(
                "this kernel has no type information (/sys/kernel/btf/vmlinux)",
                &e,
            )
        })?;
        let mut bpf = Ebpf::load(include_bytes_aligned!(concat!(
            env!("OUT_DIR"),
            "/watch.bpf.o"
        )))
        .map_err(|e| {
            text(
                "cannot load (are cap_bpf and cap_perfmon set?)",
                &with_causes(&e),
            )
        })?;
        let table = map(&mut bpf, "cpus", CPUS * size_of::<Cpu>())? as *mut Cpu;
        let planned = map(&mut bpf, "planned", PLANNED_WORDS * 8)? as *const AtomicU64;
        for &cpu in cpus {
            // SAFETY: `cpu` is within the map, and nothing is attached yet.
            unsafe { (&raw mut (*table.add(cpu as usize)).watched).write_volatile(1) };
        }
        let program: &mut BtfTracePoint = bpf
            .program_mut("watch")
            .ok_or("the program is missing from this build")?
            .try_into()
            .map_err(|e| text("wrong program type", &e))?;
        program
            .load("sched_switch", &btf)
            .map_err(|e| text("the kernel refused the program", &with_causes(&e)))?;
        program
            .attach()
            .map_err(|e| text("cannot attach", &with_causes(&e)))?;
        drop_capabilities()?;
        Ok(Self {
            cpus: cpus.to_vec(),
            table,
            // SAFETY: the mapping lives until the process ends.
            planned: unsafe { std::slice::from_raw_parts(planned, PLANNED_WORDS) },
            now_planned: BTreeSet::new(),
            _bpf: bpf,
        })
    }

    pub fn set_planned(&mut self, processes: &[u32]) {
        let next: BTreeSet<u32> = processes
            .iter()
            .copied()
            .filter(|&p| (p as usize) < PLANNED_WORDS * 64)
            .collect();
        for &p in next.difference(&self.now_planned) {
            self.planned[p as usize / 64].fetch_or(1 << (p % 64), Relaxed);
        }
        for &p in self.now_planned.difference(&next) {
            self.planned[p as usize / 64].fetch_and(!(1 << (p % 64)), Relaxed);
        }
        self.now_planned = next;
    }

    pub fn read(&self) -> Vec<CpuUsage> {
        self.cpus
            .iter()
            .map(|&c| usage(c, &self.stable(c), now()))
            .collect()
    }

    /// A copy no switch fell into, so a run is not counted both as ended and
    /// as going on. After a few tries the copy is taken as it is: the next
    /// reading corrects it.
    fn stable(&self, cpu: u32) -> Cpu {
        // SAFETY: `cpu` was checked in `start`; the program writes plain
        // integers, so any copy is a valid value.
        unsafe {
            let at = self.table.add(cpu as usize);
            for _ in 0..16 {
                let copy = at.read_volatile();
                if (&raw const (*at).since).read_volatile() == copy.since {
                    return copy;
                }
            }
            at.read_volatile()
        }
    }
}

/// `c` with the run that is still going on added: a thread that never leaves
/// the CPU makes no switch to be counted at.
fn usage(cpu: u32, c: &Cpu, now: u64) -> CpuUsage {
    let mut out = CpuUsage {
        cpu,
        ordinary_ns: c.ordinary_ns,
        displaced: c.displaced,
        displaced_ns: c.displaced_ns,
        unnamed_ns: c.lost_ns,
        unnamed_longest_ns: c.lost_max_ns,
        real_time: c
            .slots
            .iter()
            .filter(|s| s.tid != 0)
            .map(|s| ThreadUsage {
                tid: s.tid,
                process: s.tgid,
                kernel_priority: s.prio,
                runs: s.runs,
                ns: s.ns,
                longest_ns: s.max_ns,
            })
            .collect(),
    };
    if c.displaced_since != 0 {
        out.displaced_ns += now.saturating_sub(c.displaced_since);
    }
    if c.tid == 0 || c.since == 0 {
        return out;
    }
    let run = now.saturating_sub(c.since);
    if c.prio >= FIRST_ORDINARY_PRIO {
        out.ordinary_ns += run;
        return out;
    }
    let at = out
        .real_time
        .iter()
        .position(|t| t.tid == c.tid && t.process == c.tgid)
        .unwrap_or_else(|| {
            out.real_time.push(ThreadUsage {
                tid: c.tid,
                process: c.tgid,
                kernel_priority: c.prio,
                ..Default::default()
            });
            out.real_time.len() - 1
        });
    let t = &mut out.real_time[at];
    t.runs += 1;
    t.ns += run;
    t.longest_ns = t.longest_ns.max(run);
    out
}

/// Map the whole of an array map. Reading a mapping needs no capability, while
/// before Linux 6.4 every `bpf(2)` call does on a host that disables
/// unprivileged BPF.
fn map(bpf: &mut Ebpf, name: &str, bytes: usize) -> Result<*mut libc::c_void, String> {
    let Some(Map::Array(data)) = bpf.map_mut(name) else {
        return Err(format!("map `{name}` is missing from this build"));
    };
    // SAFETY: a new shared mapping of a map this process owns; the kernel
    // checks the length against the map.
    let at = unsafe {
        libc::mmap(
            std::ptr::null_mut(),
            bytes,
            libc::PROT_READ | libc::PROT_WRITE,
            libc::MAP_SHARED,
            data.fd().as_fd().as_raw_fd(),
            0,
        )
    };
    if at == libc::MAP_FAILED {
        return Err(format!(
            "cannot share map `{name}`: {}",
            std::io::Error::last_os_error()
        ));
    }
    Ok(at)
}

/// Give up every capability for good, and check that they are gone.
fn drop_capabilities() -> Result<(), String> {
    /// `_LINUX_CAPABILITY_VERSION_3`.
    #[repr(C)]
    struct Header {
        version: u32,
        pid: i32,
    }
    let mut header = Header {
        version: 0x2008_0522,
        pid: 0,
    };
    // Two of (effective, permitted, inheritable).
    let mut sets = [0u32; 6];
    // SAFETY: both structs have the layout capset(2) and capget(2) document.
    let ok = unsafe {
        libc::prctl(libc::PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) == 0
            && libc::syscall(libc::SYS_capset, &mut header, sets.as_ptr()) == 0
            && libc::syscall(libc::SYS_capget, &mut header, sets.as_mut_ptr()) == 0
    };
    if ok && sets == [0; 6] {
        Ok(())
    } else {
        Err("could not give up its capabilities".into())
    }
}

/// `CLOCK_MONOTONIC`, which is what `bpf_ktime_get_ns` reads.
fn now() -> u64 {
    let mut t = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: fills the struct it is given.
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut t) };
    t.tv_sec as u64 * 1_000_000_000 + t.tv_nsec as u64
}

/// The error and what caused it, on one line and without a verifier log.
fn with_causes(e: &dyn std::error::Error) -> String {
    let mut text = String::new();
    let mut at = Some(e);
    while let Some(e) = at {
        let line = e.to_string();
        if !text.is_empty() {
            text.push_str(": ");
        }
        text.push_str(line.lines().next().unwrap_or(""));
        at = e.source();
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cpu() -> Cpu {
        // SAFETY: all fields are integers.
        unsafe { std::mem::zeroed() }
    }

    #[test]
    fn a_thread_that_never_leaves_the_cpu_is_counted() {
        let mut c = cpu();
        (c.tid, c.tgid, c.prio, c.since) = (7, 7, 0, 1_000);
        let u = usage(3, &c, 5_000);
        assert_eq!(u.real_time.len(), 1);
        assert_eq!(
            (u.real_time[0].ns, u.real_time[0].longest_ns),
            (4_000, 4_000)
        );

        c.slots[7] = Slot {
            tid: 7,
            tgid: 7,
            prio: 0,
            runs: 2,
            ns: 100,
            max_ns: 90,
            last: 900,
        };
        let u = usage(3, &c, 5_000);
        assert_eq!((u.real_time.len(), u.real_time[0].ns), (1, 4_100));
        assert_eq!(u.real_time[0].runs, 3);

        c.prio = 120;
        let u = usage(3, &c, 5_000);
        assert_eq!((u.ordinary_ns, u.real_time[0].ns), (4_000, 100));
    }
}
