---
id: 112
title: "A process's output reached only its log files, where `ros2 launch` prints what its `output` routes to the screen"
status: resolved
type: defect
severity: medium
---

# 0112 - A process's output reached only its log files

**Repo:** `play_launch` up to 0.42.0, and `ros-launch-manifest` up to
v0.3.29 (the model had no field for it)
**Reported:** RTSS demo on an AGX Orin (Humble), 2026-12-03, run from
systemd user units whose journal showed nothing a node printed
**Affects:** every process play_launch starts (`launch`, `run`, `up`)

## Symptom

```xml
<launch>
  <node pkg="takeover_demo" exec="takeover_hmi" output="screen"/>
</launch>
```

```console
$ ros2 launch demo.launch.xml
[INFO] [takeover_hmi-3]: process started with pid [4242]
[takeover_hmi-3] [INFO] [1796235344.22] [takeover_hmi]: ...
$ play_launch launch demo.launch.xml
INFO Spawning 1 nodes ...
```

play_launch printed none of it, whatever `output` said. Everything went to
`play_log/<ts>/node/<name>/out` and `err` only.

## Stock behaviour (Humble, verified against the installed `launch`)

`ExecuteLocal` routes a process's streams by its `output`
(`launch/logging/__init__.py`, `_normalize_output_configuration` and
`get_output_loggers`), and `OVERRIDE_LAUNCH_PROCESS_OUTPUT`, when set,
replaces every action's `output` (`execute_local.py`, `__init__`):

| `output`                 | stdout on screen | stderr on screen |
|--------------------------|------------------|------------------|
| `log` (the default)      | no               | yes              |
| `screen`, `both`, `full` | yes              | yes              |
| `own_log`                | no               | no               |

Each line is printed as `[<name>-<N>] <line>` on launch's stdout:
`<name>` is the `ExecuteProcess` name if one was given (`<executable
name=>`), else the basename of the command's first word, which is the
prefix's under a `launch-prefix`; `<N>` is a per-launch process counter
(`Executable.prepare`). A respawn keeps the name. A partial last line is
printed when the process ends. A composable node has no process: its
output is its container's.

## Cause

`NodeContext::to_exec_context` handed the child the two files and nothing
else, and `output` existed only on the parsers' XML actions: neither the
records, nor the SystemModel (`NodeInstance`), nor the Python dumper
carried it.

## Resolution (2026-12-03)

- **Model.** `NodeInstance::output` (ros-launch-manifest v0.3.30): the
  action's `output` after substitution, on nodes, containers and raw
  executables; `None` is launch's `log`, and an explicit `log` is recorded
  as `None` too (the Python dumper sees only `ExecuteLocal`'s value).
- **Both parsers** fill it: XML, YAML and Python (pyexec C ABI 17) through
  `actions/process.rs::resolve_output`, and the Python dumper (dump format
  5) through `launch_dump.process_output`. The dict form
  (`output={'stdout': 'screen', ...}`) is not carried and reads as `log`.
  `OVERRIDE_LAUNCH_PROCESS_OUTPUT` is NOT applied at resolve time (the
  dumper hides it from `ExecuteLocal` during the walk), so a model means
  the same in any shell; the runner applies it. `compare_models.py`
  compares `output` exactly.
- **Runtime** (`execution/screen.rs`). The per-node `out`/`err` files are
  unchanged. A stream the table routes to the screen goes through a pipe
  drained by a thread that writes every byte to the file first, then hands
  each complete line, prefixed, to one console writer on play_launch's
  stdout, so lines of two processes never interleave mid-line. The
  console queue is bounded and a full queue drops the console copy (and
  says how many lines, in-line) rather than stalling the drain: a console
  nobody reads never blocks a process or its log file. A stream not routed
  to the screen is given the file itself, as before. The process name is
  fixed per member, so a respawn keeps it; `rotate_previous_incarnation` is
  untouched, and the old drain keeps writing to the renamed `out.N`. A
  failed spawn waits for its drain before `spawn_failure_detail` reads the
  `err` file. A container is named after the executable the launch file
  gave (`component_container_mt-12`), not play_launch's replacement.

Verified on Humble, ROS_DOMAIN_ID 77: the same launch file (executables and
nodes with no `output`, `log`, `screen`, `both`, `own_log`, an unnamed
executable, a `launch-prefix`, and two containers with composables) under
`ros2 launch`, `play_launch launch` with each parser, and `play_launch up`
on the resolved model prints the same set of lines once numbers,
timestamps and pids are normalised, with `OVERRIDE_LAUNCH_PROCESS_OUTPUT`
unset, `own_log` and `screen`. Unit tests:
`execution::screen::tests`, the parser's `tests/output_tests.rs`,
`model_builder::tests::processes_carry_output`.

## Not done

- The process counter `<N>` counts in play_launch's order (the model's,
  nodes then containers), not launch's execution order, so the numbers
  differ from `ros2 launch`'s; the names do not.
- `<node exec_name=…>` (the process label) is still dropped with a warning,
  so such a node is labelled by its executable.
- Under `--container-mode isolated` each composable runs in its own process
  writing its own `out`/`err`; those are not copied to the screen.
- `emulate_tty` is not honoured: output is a pipe or a file, never a tty.
