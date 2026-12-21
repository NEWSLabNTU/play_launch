---
id: 135
title: "The RT helper applies scheduling to any process, for any local user"
status: resolved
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

## Resolution (2026-12-21)

`ipc::caller::Caller` decides, in both helpers. The RT helper acts only on a
process whose real, effective, saved and filesystem uids are all its
caller's, and that descends from the process that started the helper. The I/O
helper checks the uids. Root may act on any user's process, as it could
without a helper. A refusal is `SchedApplyError::Refused`, so `--sched-apply
strict` fails the member.

Checked with the capability granted: the caller's child became `SCHED_FIFO`,
pid 1 was refused, and so was a process of the same user started elsewhere.

Not changed, and why:

- **No priority ceiling.** The caller supplies the platform file, so its band
  proves nothing to the helper, and `SCHED_FIFO` 1 starves ordinary work as
  well as 99 does. Who may execute the helper is the control; the RT guide says
  how to limit it to a group.
- **The check and the syscalls are not atomic.** Scheduling is set by thread
  id and Linux has no pidfd form. The helper compares the process's start time
  afterwards and reports a reused pid, but cannot undo it.
