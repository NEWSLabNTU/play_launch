---
id: 128
title: "Best-case response times, so max_jitter is judged"
status: open
type: enhancement
severity: medium
---

# 0128 - Best-case response times, so max_jitter is judged

**Repo:** `play_launch` (`src/ros-launch-resolve/`, layer 2) unless named.
**From:** the timing analysis moving to play_launch (rlm PR #21, shared
timing note section 12, signed off for play_launch 2026-12-19); nano-ros
tracking issue NEWSLabNTU/nano-ros#7166.

`max_jitter` bounds how much a path's or a chain's latency varies. Judging
it needs a lower bound as well as an upper one; today the upper bound is
analysed and the lower one is only what a contract writes (`min_latency`,
deprecated) or what a run measured. The library of #0124 computes best-case
response times (and best-case chain latencies) beside the worst case, so
`max_jitter` gets a verdict with a guarantee class instead of
"unverifiable".
