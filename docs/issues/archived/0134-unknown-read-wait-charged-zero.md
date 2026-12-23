---
id: 134
title: "An unknown read wait at an input-triggered reader is charged 0 ms on the route"
status: resolved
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

## Resolution (2026-12-23)

`read-wait-unknown` now lists the unknown waits on every branch the total
was decided over (`CriticalPath::decided`, #0139), not on the winning route
alone. Where the total fits `max_latency` it is a **warning** saying the
total is a lower bound and the chain is not shown to hold; where the total
is already over, `chain-latency` reports it and this stays an info. The
fixture `contract_chain_reads` (`s.blind`) checks the warning in the
resolver's unit test and in `manifest_check.rs`.

rlm's `derive` does not compute read waits at all (no `read_wait` in
`derive/src` at v0.3.64), so it has no such default to fix.
