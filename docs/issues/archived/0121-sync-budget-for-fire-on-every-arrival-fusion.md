---
id: 121
title: "`sync-budget` charges the whole `sync.max_interval` to a fusion that fires on every arrival"
status: wontfix
type: question
severity: low
---

# 0121 - `sync-budget` and a fire-on-every-arrival fusion

**Repo:** `play_launch` 0.44.0 (`ros-launch-resolve`), ros-launch-manifest v0.3.43
**Reported:** authoring the Autoware 2.1.0 contracts (gyro_odometer), 2026-12-16
**Affects:** `check_sync_window_budget` (`sync-budget`)

## Question

`gyro_odometer`'s `fuse` path was written `sync: { policy: approximate,
max_interval: 200ms }` with `max_latency: 2ms`, and `sync-budget` reports
the window wider than the budget. The node waits for no window: each
arrival runs the callback, which fuses when both queues hold data and
rejects data older than 0.2 s.

## Answer: intended for what the contract says; the contract should say something else

`sync:` states a message_filters synchroniser (`exact`, `approximate`,
`timeout_any` in rlm's `SyncPolicy`). ApproximateTime holds the first
message of a set until a partner arrives, up to the spread it accepts, so a
window wider than the path's budget cannot be met: the rule is right for the
policy written. contract-theory.md treats the other shape separately
("Without `sync:` ... the output stamp is the triggering input's stamp ...
the unsynchronised form is how most Autoware fusion nodes work").

For gyro_odometer write no `sync:`: `trigger: { input: [twist, imu] }` (the
callback runs on each arrival; the derived load is the sum of the input
rates, which is what the callbacks cost), and the 0.2 s acceptance window as
`max_age: 200ms` on each subscriber (`source: requirement`, with a
`fault_reaction` where the node acts on it). The wait for the other input
is then not a property of this path: it is that input's period, which the
chain analysis already charges where the input is produced. A policy for
"fire on every arrival, pair with the latest" would be an rlm grammar
addition, not needed for this node.
