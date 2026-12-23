---
id: 138
title: "Threads a reserved node starts later run as ordinary threads"
status: resolved
type: bug
severity: medium
---

# 0138 - A reserved node's later threads are not `SCHED_FIFO`

**Repo:** `play_launch` (`src/play_launch/src/sched.rs`, `apply_reservation`).
**Found:** 2026-12-21, by reading, while writing the scheduling audit. Not
reproduced: it needs a cpuset partition.

Under `reservations: required` the plan is: the main thread gets
`SCHED_DEADLINE`, every other thread `SCHED_FIFO`. A plain node is scheduled
about 1 ms after it starts, when it has one thread. `SCHED_DEADLINE` must carry
`SCHED_FLAG_RESET_ON_FORK`, and the kernel resets a new THREAD of such a thread
to `SCHED_OTHER` too. So the middleware threads the node starts afterwards are
ordinary threads, below everything real-time, and nothing sweeps them again.
Composables are scheduled after loading, when their threads exist, and are not
affected.

This may be part of why reservations lost to `SCHED_FIFO` in phase 60 W8; that
has not been checked.

The audit (`execution::sched_audit`) now reports such a node as
`sched_changed` or `sched_not_applied`. The fix is to apply the siblings' policy
again once the node's threads exist, then repeat W8.

## Resolution (2026-12-23)

`apply_sched` starts `settle_reservation` after a reservation is applied: at
0.25, 0.5, 1, 2, 4, 8 and 15 s it looks for threads other than the leader
that do not hold the siblings' `SCHED_FIFO` and applies the plan again,
through the helper when there is one. A thread started after the last look,
or changed by someone, is the audit's to report (`sched_changed`), as before.

Tested: which threads the pass re-applies, on the test process's own
threads (unit test). Not tested on a kernel: a reservation needs a cpuset
partition and root, which this machine's test run has not. W8 (phase 60)
has not been repeated, so whether this changes its result is open.
