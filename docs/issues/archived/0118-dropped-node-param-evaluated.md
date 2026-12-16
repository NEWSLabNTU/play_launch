---
id: 118
title: "A `$(param)` of a node the contract's own `if:`/`unless:` drops was evaluated and refused"
status: resolved
type: defect
severity: medium
---

# 0118 - A dropped node's values were read

**Repo:** `play_launch` up to 0.44.0 (`ros-launch-resolve`)
**Reported:** authoring the Autoware 2.1.0 contracts (planning_simulator
starts no topic monitors), 2026-12-16
**Affects:** `contract_values.rs` `parse_scope_instance`

## Symptom

```console
error[param-node-unknown]: bringup.contract.yaml:11: `$(param timeout) s`: the launch tree starts no node /s/mon
```

for a contract whose node `mon` carries `if: $(var use_mon)`, checked with
`use_mon:=false`.

## Cause

Phase 94 evaluates a contract's values for each scope instance BEFORE the
contract's args are substituted and its conditions applied, so the reads of
an entity the conditions then drop were evaluated against a launch tree that
(correctly) does not start it.

## Resolution (2026-12-16)

`parse_scope_instance` works out which `nodes`/`topics`/`services`/`actions`
this instance's conditions drop (args resolved, substituted and filtered as
`load_manifests` does) and reports no value error under them. A kept node
absent from the launch tree is still `param-node-unknown`. Unit test:
`manifest_loader::tests::a_node_its_condition_drops_reads_no_parameter`.
