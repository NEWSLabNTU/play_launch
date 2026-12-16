---
id: 116
title: "An event chain's critical path could start and end at paths that neither read its input nor publish its output"
status: resolved
type: defect
severity: medium
---

# 0116 - A chain's ends were nodes, so an unrelated timer was charged

**Repo:** `play_launch` up to 0.44.0 (`ros-launch-resolve`)
**Reported:** authoring the Autoware 2.1.0 contracts, 2026-12-16
**Affects:** `manifest_graph.rs` `subgraph_for_scope_path` / `critical_path`:
`chain-latency`, `chain-sampling-feasibility`, `jitter-feasibility`,
`path-exclusion`

## Symptom

```console
chain-latency: event chain 'odometry_to_command' (scope 327) max_latency_ms (40) is less than
critical path: /control/vehicle_cmd_gate = 200.00ms (100.00ms event-segment + 100.00ms sampling_cost)
```

`vehicle_cmd_gate` caches the odometry (a sampled input) and publishes the
command from its input-triggered `forward_*` paths. Its 10 Hz `status`
timer publishes neither the command nor anything leading to it, yet the
"route" was that timer alone: one period plus its 100 ms budget.

## Cause

The DP runs over paths (phase 35), but its sources and sinks were still
NODES: any path of a node that subscribes to an input topic could start the
route, and any path of a node that publishes an output topic could end it.
A node that is both (the gate) contributed its most expensive path as a
one-vertex route.

## Resolution (2026-12-16)

The ends are paths. A route starts at a path that publishes an input topic,
one the input triggers, or, for an input the node samples, one of its timer
paths (rlm's `sampled`: "the node caches the message and a timer path reads
it"); it ends at a path that publishes an output topic. A node whose hop no
declared path accounts for keeps its fallback vertex, as before. The
odometry-to-command shape now charges controller (33.33 + 5) + gate (2) =
40.33 ms. Unit test:
`manifest_loader::tests::a_chain_starts_at_a_path_that_reads_its_input_and_ends_at_one_that_publishes_its_output`.

**Not changed (theory):** a sampled input read by an EVENT-triggered path
(the gate reads its cached odometry in `forward_*`) is not expressible: rlm
defines a sampled input as read by a timer path, and a contract cannot say
which paths read it. Charging such a read "until the next trigger" needs an
rlm grammar change (a path-level `reads:`). **rlm:** `derive/src/graph.rs`
(`subgraph_for_scope_path`, `critical_path`) has the same node-level ends
and should take this change. Done in ros-launch-manifest v0.3.45, with one
refinement both copies now share: the node's fallback vertex is an end too,
and where no declared path accounts for an end every path of the node may
be it. The `reads:` key is rlm design issue 65.
