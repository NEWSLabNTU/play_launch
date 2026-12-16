---
id: 115
title: "The reaction walk left a safe-state path through its status outputs and charged the longest route"
status: resolved
type: defect
severity: high
---

# 0115 - The reaction walk took the longest route, not the reaction

**Repo:** `play_launch` up to 0.44.0 (`ros-launch-resolve`)
**Reported:** authoring the Autoware 2.1.0 contracts (autoware-contract,
branch `autoware-2.1.0`), 2026-12-16
**Affects:** `manifest_loader.rs` `walk_reaction_at` (`from_topic`,
`advance`): `fault-reaction-time`, `degradation-level-time`, the
`chain-latency` fallback for chains the nominal graph cannot walk, and the
`reacts` role of the criticality derivation

## Symptom

```console
error[fault-reaction-time]: system.contract.yaml:102: hazard 'fault_diagnosed': ... reaction route
/system/mrm_handler/call_mrm -> /system/mrm_emergency_stop_operator/on_timer (+33.33ms sampling)
-> /system/mrm_handler/publish (+100.00ms sampling) -> /control/vehicle_cmd_gate/status (+100.00ms sampling)
-> /control/autoware_operation_mode_transition_manager/update (+100.00ms sampling)
-> /control/trajectory_follower/controller_node_exe/control (+30.00ms sampling)
-> /control/vehicle_cmd_gate/cmd_watchdog_stop = 727.33ms + settle ...
```

The emergency-stop operator commands the stop on `/system/emergency/control_cmd`
and the gate forwards it. The route charged instead left the operator by its
`status` topic, went round the system's status topics, and ended in the
gate's command watchdog, a reaction that runs when commands STOP arriving,
reached by a command arriving. Minimal fixture (three nodes): 10749 ms
charged, 2550 ms real.

## Cause

Every output of a reacting path was followed, and fork-join kept the
longest branch. A path that declares `safe_state: { emits }` commands the
safe state on `emits`; its other outputs (status, heartbeat, diagnostics)
are not the reaction, but any subscriber that caches them (a sampled input)
made a sampling hop into every timer path of its node, and so on round the
system's status topics. safety-functions.md already states the intent: "The
walk checks that the route continues from `emits` to the commanded topic."

## Resolution (2026-12-16)

A path with a `safe_state` passes the reaction on through `emits` only
(every output when `emits` names none of them). The fixture now charges
`handler/react -> operator/on_timer (+33.33ms sampling) -> gate/forward =
50.33ms + settle 2000ms`; Autoware's emergency stop is
`mrm_handler/call_mrm -> mrm_emergency_stop_operator/on_timer (+33.33ms
sampling) -> vehicle_cmd_gate/forward_emergency = 180.33ms` with the
operator's settle. Unit test:
`manifest_loader::tests::the_reaction_walk_takes_the_reaction_route_not_the_longest`.

## Not changed: a fault reaction entered past the guard

The report's second half, that the walk enters a downstream subscriber's
omission watchdog although messages keep arriving there, is the documented
rule: contract-theory.md "FRTI — reaction", "from the first reaction onward
it follows `fault_reaction` where one is declared", and the reference
fixture `contract_fault` (`declare_lost` -> the brake's `emergency_stop`
on `[late, omission]`) and 13 integration tests are built on it: a chain
of watchdogs, each reacting to the one upstream. Restricting it to
`reported` broke all of them, so it is an rlm decision (charge the
downstream watchdog's own detection, or require `reported` on such a
hop), not a play_launch fix. With the `emits` rule the Autoware route no
longer reaches the gate's command watchdog at all.
