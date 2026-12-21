---
id: 139
title: "A chain's response time is called a bound although a branch that lost has an unstated step"
status: resolved
type: bug
severity: high
---

# 0139 - An unstated step on a losing branch is not reported

**Repo:** `play_launch` (`src/ros-launch-resolve/resolve/src/ros/sched_rta.rs`,
`chains`; `manifest_graph.rs`, `critical_path_with`, `loop_route`).
**Found by:** another session, reading the code (2026-12-21).

The route search reads an unstated `max_transport` or `max_latency` as 0, so
a branch with an unstated step can lose to a stated one and still be the
longer. `chains` collected missing facts from the winning route only, and
printed the total as a bound.

**Where it shows.** On a chain with two ends (two output topics, or two
publishers of one). Branches that join on a real-time node were already
reported: the join's own response time rests on how late each of its inputs
is, so it is not bounded either.

**Fix.** `CriticalPath::decided` holds every point and hop the total was
decided over: all incoming branches where the slowest counts, the chosen one
where the first does. `chains` takes its missing facts from there. Test:
`an_unstated_step_on_the_way_to_another_end_leaves_no_bound`, which fails when
only the route is read.

The search still computes with 0 for a missing fact. `chain-latency`, which
judges declared numbers, does not use `decided`: see #0134.
