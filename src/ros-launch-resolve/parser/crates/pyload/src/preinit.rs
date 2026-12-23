//! Pre-initialize an embedded interpreter the way the `python3` executable
//! is, before anything initializes it (issue #71).
//!
//! pyo3's `auto-initialize` calls `Py_InitializeEx`, which takes the
//! *compat* preconfig: no UTF-8 mode, ever. The `python3` executable takes
//! the *Python* preconfig, whose UTF-8 mode (PEP 540) turns on by itself
//! under a C or POSIX locale. `launch.frontend.parser` opens a launch file
//! with `open(file, 'r')`, so under `LANG` unset stock `ros2 launch` reads it
//! as UTF-8 and an embedded interpreter as ASCII, and the first non-ASCII
//! byte (a `→` in a comment) fails the whole parse. Pre-initializing with the
//! Python preconfig makes the encoding the one `ros2 launch` would use.
//!
//! One difference from the executable is kept on purpose: `coerce_c_locale`
//! is 0. Coercion `setenv`s `LC_CTYPE=C.UTF-8`, and every process play_launch
//! spawned after that would inherit it, depending only on whether a Python
//! path happened to run.
//!
//! The functions are looked up, not linked: `pyload` links no `libpython`.
//! `PyPreConfig` is all `int`s on Linux, and its layout has not changed since
//! 3.8; it is read back after `PyPreConfig_InitPythonConfig` and nothing is
//! called if it does not look as expected, which leaves the interpreter as it
//! was before this module existed.

use std::ffi::{c_char, c_int};

/// `PyPreConfig` on Linux (`MS_WINDOWS` adds a field), with room to spare.
const FIELDS: usize = 32;
const CONFIG_INIT: usize = 0;
const COERCE_C_LOCALE: usize = 5;
const UTF8_MODE: usize = 7;
/// `_PyConfig_INIT_PYTHON`.
const INIT_PYTHON: c_int = 2;

#[repr(C)]
struct PyStatus {
    kind: c_int,
    func: *const c_char,
    err_msg: *const c_char,
    exitcode: c_int,
}

type IsInitialized = unsafe extern "C" fn() -> c_int;
type InitPythonConfig = unsafe extern "C" fn(*mut c_int);
type PreInitialize = unsafe extern "C" fn(*const c_int) -> PyStatus;

/// What [`preinitialize`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Preinit {
    /// Pre-initialized with the executable's preconfig.
    Done,
    /// The interpreter was already initialized; nothing to do.
    AlreadyInitialized,
    /// A symbol was missing, the layout did not match, or the call failed:
    /// left as it was.
    Skipped(&'static str),
}

/// Pre-initialize the interpreter whose symbols `lib` resolves, unless it is
/// initialized already.
///
/// # Safety
///
/// `lib` must resolve the symbols of a CPython 3.8 or later, and no other
/// thread may be initializing that interpreter at the same time.
pub unsafe fn preinitialize(lib: &libloading::Library) -> Preinit {
    unsafe {
        let (Ok(is_init), Ok(init_config), Ok(pre_init)) = (
            lib.get::<IsInitialized>(b"Py_IsInitialized\0"),
            lib.get::<InitPythonConfig>(b"PyPreConfig_InitPythonConfig\0"),
            lib.get::<PreInitialize>(b"Py_PreInitialize\0"),
        ) else {
            return Preinit::Skipped("no pre-initialization API in this libpython");
        };
        if is_init() != 0 {
            return Preinit::AlreadyInitialized;
        }
        let mut config = [i32::MIN as c_int; FIELDS];
        init_config(config.as_mut_ptr());
        if config[CONFIG_INIT] != INIT_PYTHON
            || config[UTF8_MODE] != -1
            || config[COERCE_C_LOCALE] != -1
        {
            return Preinit::Skipped("PyPreConfig has an unexpected layout");
        }
        config[COERCE_C_LOCALE] = 0;
        let status = pre_init(config.as_ptr());
        if status.kind != 0 {
            return Preinit::Skipped("Py_PreInitialize failed");
        }
        Preinit::Done
    }
}

/// [`preinitialize`] for an interpreter linked into this process (pyo3's
/// `auto-initialize`), before its first `Python::attach`.
///
/// # Safety
///
/// As [`preinitialize`]: the process must link a CPython 3.8 or later.
pub unsafe fn preinitialize_this_process() -> Preinit {
    let this: libloading::Library = libloading::os::unix::Library::this().into();
    let out = unsafe { preinitialize(&this) };
    // Dropping a handle to the main program closes nothing.
    drop(this);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// This test binary links no CPython, so the API is not there and
    /// nothing is called: the interpreter is left as it was.
    #[test]
    fn without_a_libpython_nothing_is_called() {
        // SAFETY: the lookups fail before anything is called.
        let out = unsafe { preinitialize_this_process() };
        assert_eq!(
            out,
            Preinit::Skipped("no pre-initialization API in this libpython")
        );
    }
}
