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

**2026-12-21.** Built: `ros/sched_rta.rs` and `ros/host_terms.rs`, shown by
`check --explain --host <file>`, with the rules `response-time` and
`chain-response-time`. Results are in `docs/design/linux-guarantee-chain.md`
section 11.

Open: several-threaded executors, `SCHED_DEADLINE`, nodes free to use several
CPUs and client callbacks have no bound and say so; the parameter services every
rclcpp node has are not counted; the lock table of note §11 is one stated term;
the host terms are a file given to `check`, since rlm's platform file has no
place for them; and nothing was measured on a PREEMPT_RT kernel.

**2026-12-23.** `SCHED_DEADLINE` nodes are analysed in their partition by
earliest deadline (#0129), and each reservation is charged to the
fixed-priority threads. The parameter services are counted where
`terms.parameter_services` states their cost, as one more callback on each
node's thread; without it they stay a named assumption. Still open:
several-threaded executors, nodes free to use several CPUs (waits for
#0137, the library's `cluster::global_fp` is ready), client callbacks, the
lock table as one term, host terms in rlm's platform file, and a PREEMPT_RT
measurement.
