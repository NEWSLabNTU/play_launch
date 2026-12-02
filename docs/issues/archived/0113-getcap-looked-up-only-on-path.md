---
id: 113
title: "`getcap` was looked up only on `PATH`, so a clean environment never applied `--sched` and said `libcap2-bin` was missing"
status: resolved
type: defect
severity: high
---

# 0113 - `getcap` was looked up only on `PATH`

**Repo:** `play_launch` up to 0.42.0
**Reported:** RTSS demo on an AGX Orin (Ubuntu 22.04, Humble), play_launch
started from systemd user units, 2026-12-03
**Affects:** `commands/capabilities.rs` (`rt_helper_has_cap_sys_nice`,
`setcap`'s verify step, `verify`) and `commands/cap_status.rs::diagnose`

## Symptom

```console
$ env -i PATH=/usr/bin:/bin HOME=$HOME play_launch verify
WARN Cannot tell whether …/play_launch_io_helper carries cap_sys_ptrace: `getcap` is not available (install the `libcap2-bin` package).
✗ Failed to run getcap on …/play_launch_rt_helper
```

`libcap2-bin` is installed. Under a systemd user unit the same lookup made
`rt_helper_has_cap_sys_nice()` answer `false` for a helper that
`play_launch setcap` had given `cap_sys_nice`, so a run with `--sched`
applied no RT scheduling at all.

## Cause

Every call site ran `Command::new("getcap")`. Ubuntu installs `getcap` in
`/usr/sbin`, which a clean environment (`env -i`, systemd user units, cron)
does not put on `PATH`; a failed spawn was read as "not installed" (or, in
the preflight, as "not privileged").

## Resolution (2026-12-03)

`cap_status::getcap_path()` resolves it once for every call site: `PATH`
first, else `/usr/sbin/getcap`, else `/sbin/getcap`, else the bare name (so
a host without it reports as before). `setcap` is unchanged: it runs under
`sudo`, whose `secure_path` has the sbin directories. Unit test:
`cap_status::tests::getcap_is_found_off_path`.
