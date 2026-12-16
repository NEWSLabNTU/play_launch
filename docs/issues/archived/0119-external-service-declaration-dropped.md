---
id: 119
title: "`services.<s>: { type, external: server }` was dropped before it was read, so its clients were `dangling-entity`"
status: resolved
type: defect
severity: high
---

# 0119 - An external-only service declaration was discarded

**Repo:** `play_launch` up to 0.44.0 (`ros-launch-resolve`); the drop
itself is in ros-launch-manifest v0.3.43 `types/src/cond.rs`
**Reported:** authoring the Autoware 2.1.0 contracts, 2026-12-16
**Affects:** `manifest_loader.rs` `load_manifests` / `collect_externals`

## Symptom

```console
error[dangling-entity]: service '/control/control_mode_request' has 0 servers across the manifest tree (declared in 1 scope(s))
```

although `sample_vehicle_launch/launch/vehicle_interface.contract.yaml`
declares `/control/control_mode_request: { type: ..., external: server }`
and is loaded.

## Cause

`collect_externals` was right, but never saw the entry: rlm's
`filter_manifest` ends with `cleanup_dangling_refs`, which removes every
service and action with neither a `client` nor a `server`. Its topic
retain keeps an entry that marks an `external` side (phase 90 G3); the
service and action retains do not, so the one way a contract says "the
server lives outside the launch tree" was deleted with the empty ones.

## Resolution (2026-12-16)

`load_manifests` filters through `filter_manifest_keeping_externals`, which
puts back a service or action that marks an external side, names no
endpoint and survives its own `if:`/`unless:`. Unit test:
`manifest_loader::tests::a_server_declared_external_in_another_scope_is_not_dangling`.

**rlm:** `cleanup_dangling_refs` should keep `external`-marked services
and actions as it keeps topics; the play_launch wrapper is then a no-op.
Done in ros-launch-manifest v0.3.45; play_launch's wrapper was removed at
that bump, and the unit test above still holds.
