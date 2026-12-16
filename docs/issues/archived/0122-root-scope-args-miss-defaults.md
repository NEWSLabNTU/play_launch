---
id: 122
title: "A contract beside the root launch file could not read an arg the root file declares with a default"
status: resolved
type: defect
severity: medium
---

# 0122 - The root scope's args were the command line only

**Repo:** `play_launch` up to 0.44.0 (`play_launch_parser`)
**Reported:** authoring the Autoware 2.1.0 contracts, 2026-12-16
**Affects:** `LaunchTraverser::traverse_file` (the root scope entry);
`manifest_loader.rs` `load_manifests` reads it through `resolve_args`

## Symptom

```console
error[manifest-args]: could not resolve the args of contract .../bringup.contract.yaml for
scope 0 (?/bringup.launch.xml): required arg 'use_mon' has no default and was not provided.
Every contract in this file is now UNCHECKED -- the file is dropped, not partially read
```

for a root `bringup.launch.xml` with `<arg name="use_mon" default="false"/>` and
a contract beside it declaring `args: { use_mon: { type: bool } }`. With the
file dropped, its `if: $(var use_mon)` never ran either, so a `$(param)`
under the node it would have dropped was also reported (`param-node-unknown`).

## Cause

An included file's scope takes the configurations its run left
(`include.rs`, `update_args` after the traversal), so its declared defaults
are there. The root scope was pushed with `self.context.configurations()`
BEFORE its file ran, which is the command-line arguments alone, and never
updated. rlm's `resolve_args` treats every declared contract arg as
required from the scope, so a defaulted root arg looked missing.

## Resolution (2026-12-16)

`traverse_file` updates the root scope's args with the configurations after
the run, as an include does, on every frontend (XML, YAML, Python). A
command-line value still wins, since it is what the configuration holds.
Test: `scope_tests::test_root_scope_args_include_defaults`.

**rlm:** `args.<name>.default` is not a key (format-reference.md lists
`type` and `choices`), yet `parse_arg_decl` accepted `default: false`
silently; the contract's value was never read. It should be refused as an
unknown key, like any other context.
