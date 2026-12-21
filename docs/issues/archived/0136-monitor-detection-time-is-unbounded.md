---
id: 136
title: "The run-time monitors have no bounded detection time under load"
status: resolved
type: bug
severity: medium
---

# 0136 - The run-time monitors have no bounded detection time

**Repo:** `play_launch` (`src/play_launch/src/interception/mod.rs`,
`src/play_launch/src/runtime_enforcement/`).
**Found:** 2026-12-21, for `docs/design/linux-guarantee-chain.md` (N6).

The consumer that feeds every monitor polls its rings each 10 ms in the
`play_launch` process, which runs as an ordinary `SCHED_OTHER` process. Nothing
in the tree gives it a priority or a CPU. While real-time nodes hold the CPUs
it is given none, so a monitor reports late exactly when the system is
overloaded, which is when it matters.

Nodes react through their own watchdogs, so this does not delay a reaction
the node carries out. It does mean play_launch cannot state how long after a
violation it reports one, and rlm's P9 (a monitor reports within its
detection time) cannot be claimed.

## Expected

- The consumer and the monitors run on a dedicated thread with a stated
  priority, or on CPUs no real-time node uses, and their cost is a term of
  the analysis.
- The delay between an event's time and its judgement is recorded, with its
  maximum in the run bundle.
- A run in which that delay passed a stated bound says so.

## Resolution (2026-12-21)

The rings are read, and the rules judged, by a thread that does nothing else
(`interception/monitor.rs`). With a real-time plan it runs above every
real-time node, off their CPUs where they leave one, for at most 2 ms of CPU
time in each 10 ms. Counting, files and log lines stay on the ordinary task.

Priority alone would not have been enough: the rule engine wrote its verdicts
to the terminal and to disk itself, so it would have waited for whatever
ordinary thread held the log. It now hands them over.

Each sweep records the longest time an event or a silence can have waited.
`interception/monitor.json` has the maximum, and Health reports `monitor_late`
over `realtime.monitor_delay_ms` (50 ms).

Measured 2026-12-21 on a Neoverse-N1 at 5.15, not PREEMPT_RT, 26 s a run, with
play_launch confined to the two CPUs that two real-time nodes keep busy:

| The nodes hold both CPUs | Monitor above them, longest wait | Monitor as an ordinary thread |
|---|---|---|
| 80 ms of each 100 ms | 12 ms | 178 ms |
| all the time | 60 ms | 960 ms |
| all the time, one more CPU for play_launch | 30 ms (99th percentile 12.5 ms) | not run |

The 60 ms is the kernel's own limit on real-time work
(`kernel.sched_rt_runtime_us`): it stops the monitor together with the nodes,
50 ms in each second. The run reports it.

With nodes publishing as fast as they can (75,000 events a second), the monitor
used 4% of a CPU and at most 2.02 ms in one period; its longest wait was 32 ms
on the nodes' CPUs, against 397 ms as an ordinary thread. The topics had no
contract, so a judged one costs more.

Not covered:

- These are measurements. A bound needs the response-time analysis (W5), with
  this thread as one of its tasks.
- The callback and CPU counters, the Health page and the end of a `strict` run
  are at ordinary priority.
- The reaction belongs to the nodes. `check --explain` names those on a
  reaction route that have no real-time priority.
