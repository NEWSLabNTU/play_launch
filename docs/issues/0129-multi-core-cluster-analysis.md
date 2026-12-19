---
id: 129
title: "A sound analysis for multi-core clusters"
status: open
type: enhancement
severity: medium
---

# 0129 - A sound analysis for multi-core clusters

**Repo:** `play_launch` (`src/ros-launch-resolve/`, layer 2) unless named.
**From:** the timing analysis moving to play_launch (rlm PR #21, shared
timing note section 12, signed off for play_launch 2026-12-19); nano-ros
tracking issue NEWSLabNTU/nano-ros#7166.

A task set spread over a cluster of cores (global or clustered
scheduling, `SCHED_DEADLINE` partitions, a multi-threaded executor) is
`Unanalysable` today (note §11). This issue adds a sound analysis for the
cases the note admits (`GlobalEdf` for `SCHED_DEADLINE` partitions,
`SCHED_FIFO` cpusets under its caveat), in the library of #0124, with the
premises it rests on as `Term`s. Arbitrary affinity stays `Unanalysable`.
