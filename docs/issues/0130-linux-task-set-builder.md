---
id: 130
title: "The Linux task-set builder and its terms"
status: open
type: enhancement
severity: medium
---

# 0130 - The Linux task-set builder and its terms

**Repo:** `play_launch` (`src/ros-launch-resolve/`, layer 2) unless named.
**From:** the timing analysis moving to play_launch (rlm PR #21, shared
timing note section 12, signed off for play_launch 2026-12-19); nano-ros
tracking issue NEWSLabNTU/nano-ros#7166.

The Linux side of #0124's interface: build the task set from the model,
the plan and the platform file, and add the Linux terms from the host model
(kernel deadline server or RT throttling, non-preemptible sections,
`SCHED_FIFO` within a level, the fair server, the lock-to-protocol table of
note §11). Designed in `docs/design/host-model-and-rta.md` (D1, D2; design
only); this issue tracks building it, as `ros_launch_resolve::ros::sched_rta`
calling the library rather than an rlm module.
