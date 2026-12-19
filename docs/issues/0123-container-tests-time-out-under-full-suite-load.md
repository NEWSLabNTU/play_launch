---
id: 123
title: "Two container-loading tests time out under the full suite's load"
status: open
type: test
severity: low
---

# 0123 - Two container-loading tests time out under the full suite's load

**Repo:** `play_launch` (`tests/`)
**Affects:** `container_executors::observable_keeps_component_container_isolateds_thread_per_component`,
`launch_export::command_form_loads_one_composable_into_its_container`
**Found:** 2026-12-18 and 2026-12-19, in `just test-all` runs for the rlm v0.3.51 and v0.3.52 bumps

Each test failed once in a full `just test-all` run and passed when run
alone. In three runs on 2026-12-19, each of the first two had a different one
of the two red, and the third passed in full (load average 13 at the start of
the series, 5.5 at the third):

| Test | Under the suite | Alone |
| --- | --- | --- |
| `observable_keeps_component_container_isolateds_thread_per_component` | `TIMEOUT [60.003s]` (2026-12-18 and 2026-12-19) | `PASS [17.1s]` |
| `command_form_loads_one_composable_into_its_container` | `FAIL [33.3s]`, `talker_a never loaded` | `PASS [5.3s]` |

Both wait for a composable to load, and both deadlines are shorter than a
loaded host needs:

- `container_executors` waits up to 60 s for `Startup complete` in its own
  loop (`container_threads`), but `tests/.config/nextest.toml` gives the
  binary the default `slow-timeout` (30 s, terminate after 2), so nextest
  kills it at 60 s before its own assertion can say what was missing. The
  loop's deadline is never the one that fires.
- `launch_export` polls `ros2 node list` for 30 s (`launch_export.rs:289`)
  for `/sel/talker_a`, a composable loaded into a container.

Neither failure touches what the change under test changed, and neither
reproduces alone, so they read as noise in a gate, and a gate that is red for
noise teaches its readers to rerun rather than read. Two ways out:

1. Give both binaries the 60 s `slow-timeout` period the other loading
   suites have (`sequential_loading`, `parallel_loading`, ...), and raise
   `launch_export`'s poll to 60 s, so the test's own assertion fires first
   and names what did not load.
2. Find what the suite runs beside them that starves a container's start
   (the Autoware binaries are the obvious candidate) and keep them apart.

(1) is cheap and makes a real failure readable; (2) is the cause.

**For the fix** (asked by nano-ros's nros 142, 2026-12-19): raising the
timeouts does not close this issue; the cause stays open. And the longer wait
prints how long the container took to start, in a pass as well as a failure,
so a start that slowly gets worse is visible before it reaches the new limit.

**Way (1) applied, 2026-12-19.** `container_executors` now has a 60 s
deadline per launch (`STARTUP_DEADLINE`) and a nextest bound of 5 x 60 s,
above its four launches; `launch_export`'s poll is 60 s under a 2 x 60 s
bound. Each prints its start time on a pass as well as a failure
(`success-output = "final"` for these two), e.g. `stock/component_container:
container started in 1.0s` and `talker_a loaded in its container after
2.2s` on an idle host. The issue stays open for way (2), the cause.
