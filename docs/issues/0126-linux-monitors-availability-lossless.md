---
id: 126
title: "Linux monitors in the container, including availability and lossless"
status: open
type: enhancement
severity: medium
---

# 0126 - Linux monitors in the container, including availability and lossless

**Repo:** `play_launch` (`src/ros-launch-resolve/`, layer 2) unless named.
**From:** the timing analysis moving to play_launch (rlm PR #21, shared
timing note section 12, signed off for play_launch 2026-12-19); nano-ros
tracking issue NEWSLabNTU/nano-ros#7166.

The Linux monitors move to the definitions of #0125 and run where the
data is: in the container process as well as in play_launch's consumer.
Two keys need monitors that match the shared definition: `availability`
(`{ min, over }`, a fraction of on-time takes over a window) and
`topics.<t>.lossless` (every publish taken, per subscription).
`availability-runtime` and `lossless-runtime` exist in
`runtime_enforcement/outage.rs` and `drop.rs`; this issue checks them
against the shared table and closes the gaps it finds, and moves into the
container what has to observe a composable from inside its process.
