---
id: 136
title: "The run-time monitors have no bounded detection time under load"
status: open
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
