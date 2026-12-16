---
id: 117
title: "A client's `on_timeout: { enters }` could not name a mode declared in an enclosing scope"
status: resolved
type: defect
severity: medium
---

# 0117 - `enters:` saw only the client's own scope

**Repo:** `play_launch` up to 0.44.0 (`ros-launch-resolve`)
**Reported:** authoring the Autoware 2.1.0 contracts, 2026-12-16
**Affects:** `value_rules.rs` `call_spellings`
(`call-enters-unknown-mode`, `reaction-names-mode`)

## Symptom

```console
error[call-enters-unknown-mode]: child.contract.yaml:6: client 'handler.cli.operate':
`on_timeout` enters 'stopped', which is not a mode in its scope.
```

`stopped` is a mode of the parent scope, where the hazard and its modes are
declared. In the same run the failure branch WAS walked to it
("17.00 ms stopped route"): `fallback_route` resolves the target in the
hazard's scope.

## Cause

The spelling check looked the name up in the client's scope only. Modes and
the hazards that leave them are declared where the system is composed,
above the subsystem whose client falls to one, so a subsystem client could
name no mode at all.

## Resolution (2026-12-16)

A client's mode is looked up in its scope and every enclosing scope
(`ancestor_chain`); `reaction-names-mode` uses the same visibility.
Fixture: `repro/p5_mode_scope` (parent declares the modes, child the
client). Unit test:
`manifest_loader::tests::a_client_enters_a_mode_its_parent_scope_declares`.
