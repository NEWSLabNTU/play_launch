---
id: 135
title: "The RT helper applies scheduling to any process, for any local user"
status: open
type: bug
severity: high
---

# 0135 - The RT helper trusts any caller and any pid

**Repo:** `play_launch` (`src/play_launch/src/bin/play_launch_rt_helper/main.rs`).
**Found:** 2026-12-21, reading the helper for
`docs/design/linux-guarantee-chain.md`. By reading, not by an exploit.

`play_launch_rt_helper` holds `cap_sys_nice+ep` as a file capability and is
installed mode 0755. It takes its request and response descriptors from the
command line and runs `apply_task(pid, &task)` on whatever arrives. It checks
neither who started it nor whose process `pid` is.

So any local user who can reach the binary can start it, and set any
policy, priority or CPU mask on any process: put a busy loop at
`SCHED_FIFO` 99, or demote another user's real-time nodes. On a machine
where a schedule is a safety argument, that argument has no owner.

`play_launch_io_helper` (`cap_sys_ptrace+ep`) has the same shape and should
be read for the same question.

## Expected

- Act only on a process whose real uid is the caller's, and preferably only on
  a descendant of the process that started the helper. Check it through a
  pidfd or the start time, so a recycled pid is not accepted.
- Refuse a priority above the platform file's band, or a fixed ceiling when
  none is stated.
- Document installing the helper executable by one group only.
- A test that a pid owned by another user is refused.

This blocks adding a helper with BPF capabilities.
