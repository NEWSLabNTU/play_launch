//! One CPU partition: a top-level cgroup that owns its CPUs.
//!
//! Every file is opened beneath one directory, by a name this file spells.
//!
//! The kernel gives a new group and its files to the user who made it, and the
//! file that kills everything in a group is one of them. So nothing but the
//! user's own processes may ever get in: a process moves only ITSELF
//! ([`join`]), and no request names another one. Between a check of a process
//! id and its use the id can pass to someone else's process, and the user can
//! stop this program there for as long as that takes (#165).

use crate::{
    capability,
    request::{PER_USER, kernel_list, list},
};
use std::{
    collections::BTreeSet,
    ffi::{CStr, CString},
    fs::File,
    io,
    os::{
        fd::{AsRawFd, FromRawFd},
        unix::fs::{FileExt, MetadataExt},
    },
    time::Duration,
};

const CGROUP2_SUPER_MAGIC: i64 = 0x6367_7270;
/// How long the nodes get to end after play_launch has.
const EMPTY_WAIT: Duration = Duration::from_secs(10);
const EMPTY_POLL: Duration = Duration::from_millis(50);

/// `openat2(2)`, refusing symlinks, `..` above `dir`, and other mounts.
fn open_beneath(dir: &File, name: &CStr, flags: i32) -> io::Result<File> {
    #[repr(C)]
    struct How {
        flags: u64,
        mode: u64,
        resolve: u64,
    }
    const NO_XDEV: u64 = 0x01;
    const NO_MAGICLINKS: u64 = 0x02;
    const NO_SYMLINKS: u64 = 0x04;
    const BENEATH: u64 = 0x08;
    let how = How {
        flags: (flags | libc::O_CLOEXEC) as u64,
        mode: 0,
        resolve: NO_XDEV | NO_MAGICLINKS | NO_SYMLINKS | BENEATH,
    };
    // SAFETY: a valid descriptor, a C string, and a `struct open_how` with
    // its size.
    let fd = unsafe {
        libc::syscall(
            libc::SYS_openat2,
            dir.as_raw_fd(),
            name.as_ptr(),
            &how,
            size_of::<How>(),
        )
    };
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }
    // SAFETY: the kernel just returned it to us.
    Ok(unsafe { File::from_raw_fd(fd as i32) })
}

/// Kernel files are read and written whole, from the start.
fn read(file: &File) -> io::Result<String> {
    let mut buf = vec![0; 64 * 1024];
    let n = file.read_at(&mut buf, 0)?;
    buf.truncate(n);
    String::from_utf8(buf).map_err(io::Error::other)
}

fn write(file: &File, text: &str) -> io::Result<()> {
    file.write_at(text.as_bytes(), 0).map(|_| ())
}

fn cgroup_root() -> Result<File, String> {
    // SAFETY: a constant C string.
    let fd = unsafe {
        libc::open(
            c"/sys/fs/cgroup".as_ptr(),
            libc::O_RDONLY | libc::O_DIRECTORY | libc::O_NOFOLLOW | libc::O_CLOEXEC,
        )
    };
    if fd < 0 {
        return Err(format!("/sys/fs/cgroup: {}", io::Error::last_os_error()));
    }
    // SAFETY: the kernel just returned it to us.
    let root = unsafe { File::from_raw_fd(fd) };
    // SAFETY: `statfs` is plain data the kernel fills.
    let mut fs: libc::statfs = unsafe { std::mem::zeroed() };
    // SAFETY: a valid descriptor and a buffer of the right type.
    if unsafe { libc::fstatfs(root.as_raw_fd(), &mut fs) } != 0
        || fs.f_type as i64 != CGROUP2_SUPER_MAGIC
    {
        return Err("/sys/fs/cgroup is not cgroup v2".into());
    }
    // Every cgroup has this file but the real root. A container sees a part
    // of the tree here, where a partition would not hold.
    match open_beneath(&root, c"cgroup.type", libc::O_RDONLY) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(root),
        _ => Err("this is a container, which cannot own CPUs".into()),
    }
}

/// Why `cpus` cannot be taken from a machine whose other programs can use
/// `free`.
fn refusal(
    cpus: &BTreeSet<u32>,
    free: &BTreeSet<u32>,
    boot_isolated: &BTreeSet<u32>,
) -> Option<String> {
    if !boot_isolated.is_empty() {
        // Turning the cpuset controller on lets every program onto them, until
        // a reboot; and the kernel does not let a partition have them.
        return Some(format!(
            "CPUs {} are isolated at boot (`isolcpus`), which does not go together with a \
             partition",
            list(boot_isolated)
        ));
    }
    if cpus.is_empty() {
        return Some("no CPU was asked for".into());
    }
    let taken: BTreeSet<u32> = cpus.difference(free).copied().collect();
    if !taken.is_empty() {
        return Some(format!("CPUs {} are offline or taken", list(&taken)));
    }
    if free.is_subset(cpus) {
        return Some("no CPU would be left for other programs".into());
    }
    None
}

pub struct Partition {
    root: File,
    name: CString,
    state: File,
    events: File,
    /// Holds the lock that says the partition is in use.
    _dir: File,
}

impl Partition {
    pub fn create(uid: u32, cpus: &BTreeSet<u32>) -> Result<Self, String> {
        let root = cgroup_root()?;
        sweep(&root, uid);
        let what = |name: &'static str| move |e: io::Error| format!("{name}: {e}");
        let isolated = std::fs::read_to_string("/sys/devices/system/cpu/isolated")
            .map_err(what("the CPUs isolated at boot"))?;
        let free = open_beneath(&root, c"cpuset.cpus.effective", libc::O_RDONLY)
            .and_then(|f| read(&f))
            .map_err(what("cpuset.cpus.effective"))?;
        let unreadable = || "the kernel's CPU list is not readable".to_string();
        if let Some(why) = refusal(
            cpus,
            &kernel_list(&free).ok_or_else(unreadable)?,
            &kernel_list(&isolated).ok_or_else(unreadable)?,
        ) {
            return Err(match leftovers(&root, uid) {
                names if names.is_empty() => why,
                names => format!(
                    "{why}. Processes of an earlier launch still run in {}",
                    names.join(", ")
                ),
            });
        }

        let controllers = c"cgroup.subtree_control";
        let on = open_beneath(&root, controllers, libc::O_RDONLY)
            .and_then(|f| read(&f))
            .map_err(what("cgroup.subtree_control"))?;
        if !on.split_whitespace().any(|c| c == "cpuset") {
            // Left on: something else may use it by the time we end.
            capability::with(|| open_beneath(&root, controllers, libc::O_WRONLY))
                .and_then(|f| write(&f, "+cpuset"))
                .map_err(what("cgroup.subtree_control"))?;
        }

        let (name, dir) = (0..PER_USER)
            .find_map(|n| {
                let name = name_of(uid, n);
                make(&root, &name, uid).map(|dir| (name, dir))
            })
            .ok_or("no free partition name")?;
        let open = |file: &CStr, flags| {
            capability::with(|| open_beneath(&dir, file, flags))
                .map_err(|e| format!("{}: {e}", file.to_string_lossy()))
        };
        let opened = (|| {
            Ok::<_, String>((
                open(c"cpuset.cpus.partition", libc::O_RDWR)?,
                open(c"cgroup.events", libc::O_RDONLY)?,
                open(c"cpuset.cpus", libc::O_WRONLY)?,
                open(c"cpuset.cpus.effective", libc::O_RDONLY)?,
            ))
        })();
        let (state, events, wanted, effective) = match opened {
            Ok(files) => files,
            Err(e) => {
                let _ = remove_dir(&root, &name);
                return Err(e);
            }
        };
        let partition = Self {
            root,
            name,
            state,
            events,
            _dir: dir,
        };
        let made = write(&wanted, &list(cpus))
            .map_err(what("cpuset.cpus"))
            .and_then(|()| write(&partition.state, "root").map_err(what("cpuset.cpus.partition")))
            // The write succeeds even when the kernel does not accept the
            // partition. Only reading it back shows that.
            .and_then(|()| read(&partition.state).map_err(what("cpuset.cpus.partition")))
            .and_then(|state| match state.trim() {
                "root" => read(&effective).map_err(what("cpuset.cpus.effective")),
                other => Err(format!("the kernel refused the partition: {other}")),
            })
            .and_then(|got| match kernel_list(&got) {
                Some(got) if got == *cpus => Ok(()),
                _ => Err(format!("the partition got CPUs {}", got.trim())),
            });
        match made {
            Ok(()) => Ok(partition),
            Err(e) => {
                partition.end(Duration::ZERO);
                Err(e)
            }
        }
    }

    pub fn name(&self) -> &str {
        self.name.to_str().expect("built from ASCII")
    }

    pub fn remove(self) {
        self.end(EMPTY_WAIT);
    }

    fn end(self, wait: Duration) {
        let until = std::time::Instant::now() + wait;
        while !is_empty(&self.events) && std::time::Instant::now() < until {
            std::thread::sleep(EMPTY_POLL);
        }
        // Whatever still runs there, the CPUs go back to everyone.
        let _ = write(&self.state, "member");
        if let Err(e) = remove_dir(&self.root, &self.name) {
            eprintln!(
                "play_launch_partition_helper: {} stays, as an ordinary group: {e}",
                self.name()
            );
        }
    }
}

/// Move the calling process into the user's partition `n`.
pub fn join(uid: u32, n: u32) -> Result<(), String> {
    let root = cgroup_root()?;
    let name = name_of(uid, n);
    let what = |e: io::Error| format!("{}: {e}", name.to_string_lossy());
    let dir = open_beneath(&root, &name, libc::O_RDONLY | libc::O_DIRECTORY).map_err(what)?;
    if dir.metadata().map_err(what)?.uid() != uid {
        return Err(format!("{} is another user's", name.to_string_lossy()));
    }
    let state = open_beneath(&dir, c"cpuset.cpus.partition", libc::O_RDONLY)
        .and_then(|f| read(&f))
        .map_err(what)?;
    if state.trim() != "root" {
        return Err(format!(
            "{} does not hold: {}",
            name.to_string_lossy(),
            state.trim()
        ));
    }
    capability::with(|| open_beneath(&dir, c"cgroup.procs", libc::O_WRONLY))
        // `0` is the process that writes it.
        .and_then(|procs| write(&procs, "0"))
        .map_err(what)
}

fn is_empty(events: &File) -> bool {
    read(events).is_ok_and(|t| t.lines().any(|l| l == "populated 0"))
}

/// Groups of this user's that no helper holds and that still have processes.
fn leftovers(root: &File, uid: u32) -> Vec<String> {
    (0..PER_USER)
        .map(|n| name_of(uid, n))
        .filter(|name| {
            locked(root, name, uid)
                .and_then(|dir| open_beneath(&dir, c"cgroup.events", libc::O_RDONLY).ok())
                .is_some_and(|events| !is_empty(&events))
        })
        .map(|name| name.to_string_lossy().into_owned())
        .collect()
}

/// Remove what a killed helper left of this user's: its CPUs would count as
/// taken.
fn sweep(root: &File, uid: u32) {
    for n in 0..PER_USER {
        let name = name_of(uid, n);
        if hold(root, &name, uid).is_some() {
            let _ = remove_dir(root, &name);
        }
    }
}

fn name_of(uid: u32, n: u32) -> CString {
    CString::new(format!("play_launch-{uid}-{n}")).expect("no NUL")
}

/// Make the group. `None`: the name is in use.
fn make(root: &File, name: &CStr, uid: u32) -> Option<File> {
    capability::with(|| {
        // SAFETY: a valid descriptor and a C string.
        match unsafe { libc::mkdirat(root.as_raw_fd(), name.as_ptr(), 0o755) } {
            0 => Ok(()),
            _ => Err(io::Error::last_os_error()),
        }
    })
    .ok()?;
    hold(root, name, uid)
}

/// The group's directory, when it is this user's and no other helper holds it.
fn locked(root: &File, name: &CStr, uid: u32) -> Option<File> {
    let dir = open_beneath(root, name, libc::O_RDONLY | libc::O_DIRECTORY).ok()?;
    if dir.metadata().ok()?.uid() != uid {
        return None;
    }
    // SAFETY: a valid descriptor.
    let free = unsafe { libc::flock(dir.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) } == 0;
    free.then_some(dir)
}

/// As [`locked`], with no process in it.
fn hold(root: &File, name: &CStr, uid: u32) -> Option<File> {
    let dir = locked(root, name, uid)?;
    let events = open_beneath(&dir, c"cgroup.events", libc::O_RDONLY).ok()?;
    is_empty(&events).then_some(dir)
}

fn remove_dir(root: &File, name: &CStr) -> io::Result<()> {
    capability::with(|| {
        // SAFETY: a valid descriptor and a C string.
        match unsafe { libc::unlinkat(root.as_raw_fd(), name.as_ptr(), libc::AT_REMOVEDIR) } {
            0 => Ok(()),
            _ => Err(io::Error::last_os_error()),
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn set(cpus: &[u32]) -> BTreeSet<u32> {
        cpus.iter().copied().collect()
    }

    #[test]
    fn other_programs_keep_a_cpu_and_boot_isolation_is_left_alone() {
        let free = set(&[0, 1, 2, 3]);
        assert_eq!(refusal(&set(&[2, 3]), &free, &set(&[])), None);
        for (cpus, isolated, why) in [
            (set(&[0, 1, 2, 3]), set(&[]), "no CPU would be left"),
            (set(&[3, 4]), set(&[]), "CPUs 4 are offline or taken"),
            (set(&[]), set(&[]), "no CPU was asked for"),
            (set(&[2]), set(&[3]), "isolated at boot"),
        ] {
            let got = refusal(&cpus, &free, &isolated).unwrap();
            assert!(got.contains(why), "{got}");
        }
    }

    #[test]
    fn nothing_is_opened_outside_the_directory() {
        let base = std::env::temp_dir().join(format!("partition-helper-{}", std::process::id()));
        let inside = base.join("inside");
        std::fs::create_dir_all(&inside).unwrap();
        std::fs::write(base.join("secret"), "x").unwrap();
        std::fs::write(inside.join("plain"), "x").unwrap();
        for (target, link) in [
            ("../secret", "up"),
            ("/etc/passwd", "absolute"),
            ("plain", "sideways"),
            ("/proc/self/fd/0", "magic"),
            ("..", "dir"),
        ] {
            std::os::unix::fs::symlink(target, inside.join(link)).unwrap();
        }
        let dir = File::open(&inside).unwrap();
        let open = |name: &CStr| open_beneath(&dir, name, libc::O_RDONLY);
        assert!(open(c"plain").is_ok());
        for bad in [
            c"up",
            c"absolute",
            c"sideways",
            c"magic",
            c"dir/secret",
            c"../secret",
            c"/etc/passwd",
        ] {
            assert!(open(bad).is_err(), "opened {bad:?}");
        }
        std::fs::remove_dir_all(&base).unwrap();
    }
}
