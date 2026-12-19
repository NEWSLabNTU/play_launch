---
id: 132
title: "launch_selection's exclude test hangs past 60 s under the full suite"
status: open
type: bug
severity: low
---

# 0132 - `launch_selection`'s exclude test hangs past 60 s under the full suite

**Repo:** `play_launch` (`tests/tests/launch_selection.rs`).

`exclude_removes_a_part_and_start_none_starts_nothing` timed out at 60 s in
2 of 4 `just test-all` runs on 2026-12-19 (host 118, with an Autoware
planning simulation running beside the suite). Alone it passed 8 of 8, each
in 5.55 s. A run that takes 5.5 s does not become 60 s from load alone, so
something waits: either the first launch (`--exclude
pure_nodes.launch.xml`) never prints `Startup complete`, or the second
(`--start none`) does not.

The temporary directory is gone when the test times out, so the run's
`play_launch.log` that would say which was lost. Next step: keep the work
directory on failure (or print the stdout file's tail in `wait_for`'s
panic), then reproduce under `just test-all`.
