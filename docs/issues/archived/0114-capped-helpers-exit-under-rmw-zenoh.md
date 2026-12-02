---
id: 114
title: "The capped helpers exit at load under `RMW_IMPLEMENTATION=rmw_zenoh_cpp`, so `--sched` applies nothing"
status: resolved
type: defect
severity: high
---

# 0114 - The capped helpers exit at load under rmw_zenoh

**Repo:** `play_launch` up to 0.42.0
**Reported:** RTSS demo on an AGX Orin (Ubuntu 22.04, Humble, rmw_zenoh_cpp
0.1.11), play_launch started from a systemd user unit, 2026-12-03
**Affects:** `execution/rt_helper_client.rs` and
`monitoring/io_helper_client.rs` (the helper spawns)

## Symptom

After `play_launch setcap` (`cap_sys_nice=ep` on `play_launch_rt_helper`,
`cap_sys_ptrace=ep` on `play_launch_io_helper`), a run with
`RMW_IMPLEMENTATION=rmw_zenoh_cpp` and `--sched` applies nothing:

```console
[ERROR] [rcl]: Error getting RMW implementation identifier / RMW implementation not installed (expected identifier of 'rmw_zenoh_cpp'), with error message 'failed to load shared library 'librmw_zenoh_cpp.so' due to dlopen error: libzenohc.so: cannot open shared object file: No such file or directory ...', exiting with 1.
WARN scheduling: RT helper failed to start (Failed to flush request: Broken pipe (os error 32)); cannot apply without root; scheduling will not be applied
WARN I/O helper unavailable: Failed to flush request. Privileged processes will have zero I/O stats.
```

## Cause

A binary with a file capability runs in secure-execution mode (`AT_SECURE`):
the loader ignores `LD_LIBRARY_PATH`. The helpers link `librcl` (they are built
from the play_launch crate), and `librcl` runs a load-time check that loads the
RMW named by `RMW_IMPLEMENTATION` and calls `exit(1)` when it cannot.
`librmw_zenoh_cpp.so` needs `libzenohc.so`, which only `LD_LIBRARY_PATH` finds
(`zenoh_cpp_vendor`), so a capped helper dies before it reads a request. The
same helper uncapped, or under an RMW its RUNPATH reaches, starts fine; the
default Fast DDS case never showed it. This is the trap the main binary is
kept uncapped for (`setcap`'s note), reached through the helpers.

## Fix

Both helper spawns remove `RMW_IMPLEMENTATION` and `RCL_ASSERT_RMW_ID_MATCHES`
from the helper's environment. The helpers never talk ROS; with neither
variable set, rcl's check loads nothing.

Verified on the Orin: the capped `play_launch_rt_helper` under
`RMW_IMPLEMENTATION=rmw_zenoh_cpp` exits with the rcl error; with the variable
removed it starts and reads its arguments.

## Not done

The helpers still link the whole crate, librcl included. A helper built
without ROS dependencies would remove the class of fault, not this instance.
