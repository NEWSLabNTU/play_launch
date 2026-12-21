---
id: 137
title: "`nice`, a multi-CPU `cpus` and `uclamp_*` overrides never reach a launch"
status: open
type: bug
severity: high
---

# 0137 - Overrides the platform file accepts are dropped before the launch

**Repo:** `ros-launch-manifest` (`sched/src/types.rs`, `TaskPlatformSpec`), and
`play_launch` (`model_builder::synthesize_tasks`, `SchedPlan::from_model`).
**Found:** 2026-12-21, by the first run of the scheduling read-back.

A platform file may say, since phase 60:

```yaml
overrides:
  logger:   { sched_class: SCHED_BATCH, nice: 5 }
  detector: { priority: 20, sched_class: SCHED_FIFO, cpus: [2, 3], uclamp_max: 512 }
```

They are parsed, validated and lowered into `ResolvedTask.posix`. A run, though,
is built from the model alone (phase 47), and the model's `TaskPlatformSpec`
has `priority`, `core` and `sched_class` and no field for the rest. So `nice`
became 0, the clamp was absent, and **a node confined to two CPUs ran on all of
them**, with no warning. A one-CPU `cpus: [2]` was dropped the same way.

## Done

- An override of a node the mapper left in the default task (every override
  under `priority_assignment: manual`) built no typed placement at all; it
  does now.
- `cpus:` with one CPU goes into `core`, which the model has.
- The others are a scheduling warning naming the node and the value
  (`sched:not-carried`), and an error under `--sched-apply strict`.

## Open

`TaskPlatformSpec` needs optional `nice`, `cpus` and `uclamp` (additive), then
`synthesize_tasks` writes them, `from_model` reads them, and the warning goes.
Test it through a launch and the kernel, not through `ResolvedTask`: the unit
tests that covered these overrides stopped at the type that is dropped.
