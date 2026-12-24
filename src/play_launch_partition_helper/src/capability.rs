//! `CAP_DAC_OVERRIDE`, held but off except inside [`with`].

use std::io;

const DAC_OVERRIDE: u32 = 1;
const VERSION_3: u32 = 0x2008_0522;

#[repr(C)]
struct Header {
    version: u32,
    pid: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Data {
    effective: u32,
    permitted: u32,
    inheritable: u32,
}

fn get() -> io::Result<[Data; 2]> {
    let mut header = Header {
        version: VERSION_3,
        pid: 0,
    };
    let mut data = [Data::default(); 2];
    // SAFETY: both point to structures of the layout version 3 defines.
    match unsafe { libc::syscall(libc::SYS_capget, &mut header, data.as_mut_ptr()) } {
        0 => Ok(data),
        _ => Err(io::Error::last_os_error()),
    }
}

fn set(on: bool) -> io::Result<()> {
    hold(1 << DAC_OVERRIDE, on)
}

/// Give up every capability for good, before running another program.
pub fn drop_all() -> io::Result<()> {
    // Ambient ones would survive the `execve`. Integer arguments only.
    // SAFETY: prctl changes this process and touches no memory.
    let cleared = unsafe {
        libc::prctl(
            libc::PR_CAP_AMBIENT,
            libc::PR_CAP_AMBIENT_CLEAR_ALL as libc::c_ulong,
            0,
            0,
            0,
        )
    };
    if cleared != 0 {
        return Err(io::Error::last_os_error());
    }
    hold(0, false)?;
    let left = get()?;
    match left
        .iter()
        .all(|d| d.effective | d.permitted | d.inheritable == 0)
    {
        true => Ok(()),
        false => Err(io::Error::other("some are left")),
    }
}

fn hold(bit: u32, on: bool) -> io::Result<()> {
    let mut header = Header {
        version: VERSION_3,
        pid: 0,
    };
    let data = [
        Data {
            effective: if on { bit } else { 0 },
            permitted: bit,
            inheritable: 0,
        },
        Data::default(),
    ];
    // SAFETY: as in `get`; the kernel only reads `data`.
    match unsafe { libc::syscall(libc::SYS_capset, &mut header, data.as_ptr()) } {
        0 => Ok(()),
        _ => Err(io::Error::last_os_error()),
    }
}

/// Give up every other capability and turn this one off. `Ok(false)`: the
/// program does not have it.
pub fn keep_only_ours() -> io::Result<bool> {
    if get()?[0].permitted & (1 << DAC_OVERRIDE) == 0 {
        return Ok(false);
    }
    set(false)?;
    Ok(true)
}

/// Run `f` with the capability on.
pub fn with<T>(f: impl FnOnce() -> io::Result<T>) -> io::Result<T> {
    set(true)?;
    let result = f();
    // Going on with it still on is worse than ending here.
    if set(false).is_err() {
        std::process::abort();
    }
    result
}
