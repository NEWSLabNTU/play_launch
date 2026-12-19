---
id: 134
title: "An unknown read wait at an input-triggered reader is charged 0 ms on the route"
status: open
type: bug
severity: medium
---

# 0134 - An unknown read wait is charged 0 ms on the route

**Repo:** `play_launch` (`src/ros-launch-resolve/resolve/src/ros/manifest_graph.rs`,
`build_path_graph_with`).
**From:** the L4 project (via nano-ros 241's manager, 2026-12-19): the
`hpc_loss` route on L4 I1 charges `gate/select`'s read (`reads:`) as 0 ms.

A sampled hop into an input-triggered reader costs the reader's trigger gap
(`read_wait_ms`). When that is unknown (`Some(None)`), the edge's weight is
`transport + wait.flatten().unwrap_or(0.0)`: the unknown is carried
alongside and reported as `read-wait-unknown` (info), but the route total
and so the verdict use 0. A chain can then read as fitting its
`max_latency` on a number that is a lower bound, against the rule that a
missing fact is never filled with a constant (rlm register K12;
CLAUDE.md, rlm v0.3.50 entry: "unknown is `read-wait-unknown` (info),
never zero").

Expected: a route with an unknown read wait is not judged as fitting.
Either the verdict is "unverified" with the gap named (as
`feasible ON INCOMPLETE EVIDENCE` does for cost), or the finding is a
warning that says the total is a lower bound. Check rlm's `derive`, which
computes the same route, for the same default.
