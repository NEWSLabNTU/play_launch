---
id: 124
title: "One timing analysis library both realizers call"
status: open
type: enhancement
severity: medium
---

# 0124 - One timing analysis library both realizers call

**Repo:** `play_launch` (`src/ros-launch-resolve/`, layer 2) unless named.
**From:** the timing analysis moving to play_launch (rlm PR #21, shared
timing note section 12, signed off for play_launch 2026-12-19); nano-ros
tracking issue NEWSLabNTU/nano-ros#7166.

The analysis engine moves out of nano-ros into play_launch, as one library
crate that play_launch's Linux driver and nano-ros's RTOS driver both call
(note §12.1, §12.2; nano-ros side NEWSLabNTU/nano-ros#7164). It holds the
response-time arithmetic with the interface of note §3, arrival propagation
and its fixed point with the response times, merges, chain composition,
queue backlog, weakly-hard misses, the platform-independent part of the
realized FTTI, and the view formats and writers.

Where it lives: in the ROS-free layer-2 workspace (`src/ros-launch-resolve/`),
not the `play_launch` crate. nano-ros builds layer 2 without ROS
(`just check-layer2-isolation`), and pins this repository already, so the
library reaches it through that pin. A crate under the ROS workspace would
pull ROS into nano-ros's build. This was the condition of the sign-off.

It depends on rlm's types (L1 `SystemModel`, L2 Timing IR, `Term`,
`Premise`, `Diagnostic`) and on nothing in either realizer. rlm does not
get a `sched::rta` module (note §12.3 Q11); `docs/design/host-model-and-rta.md`
§5.7, which put the arithmetic in rlm, is superseded on that point.

Order (note §12.3 Q13): nano-ros splits `nros-orchestration-ir`; the engine
moves here with its tests and the textbook task sets under a path override;
both realizers switch on one tag; then the view formats (`nros-rt-views`)
move. The two copies never both live (note §8).

**Certificates (rlm proof plan, `docs/design/proof-plan.md`, approved
2026-12-19; umbrella rlm#22).** The library is UNTRUSTED. For each build it
emits a certificate holding the values it found: response times, busy
windows, request counts and chain terms. A Lean-proved checker in rlm
verifies it with inequality checks after the fixed point (for each
fixed point x, f(x) <= x, so the least fixed point is at most x). It never
reruns the analysis. A report names one of three verdict levels:
Certified (the checker accepted the certificate; only this level may be
called guaranteed), Analysed (the library's bound, unchecked; the
development default) and Unbounded (each missing fact named). The
certificate format is defined in milestone M3, rlm#30. The library's
output is shaped to that format, and the format is not fixed here first.

**Dispatch is a per-realizer input (rlm proof plan section 7, rlm PR
#39).** The plan's dispatch rule is nano-ros's executor: re-pick the most
urgent queued job after each callback, with one extra pass in four named
cases. play_launch realizes on stock rclcpp, whose executors take a
snapshot of ready handles at each polling point and work through it by
handle type and registration order (Casini et al. 2019), with no re-pick.
The library therefore takes the dispatch model as an input from the
realizer and must not hard-code nano-ros's. The two counting windows of
the same section apply to both: half-open η(Δ) = ⌈(Δ + J)/T⌉ for
interference and busy periods; the closed ⌊(t + J)/T⌋ + 1 for start times
and occupancy; η for occupancy only where the item leaves first (C ≥ 1).

**2026-12-21.** The crate exists: `src/ros-launch-resolve/rt-engine`
(`ros-launch-rt-engine`). It holds what nano-ros has no counterpart for: a
bound for an executor that may pick ready callbacks in any order
(`Dispatch::AnyOrder`, stock rclcpp), release streams that follow a message
from callback to callback and CPU to CPU, and a simulator that attacks both.
Nothing was copied from nano-ros; its engine and its dispatch rule still move
here as NEWSLabNTU/nano-ros#7164 says, with its tests for windows of exactly
k·T (nano-ros#7192) and its refusal of a handoff credit without a stated core
count (nano-ros#6820).

Open besides that: rclcpp takes the messages of one subscription in order, which
the bound does not use; and the certificate, whose format rlm#30 fixes.

**2026-12-21, later.** The crate also bounds an executor that runs its most
urgent ready callback and looks again after each one (`Dispatch::Ranked`),
which play_launch's container now has. Verdicts are per callback, since such an
executor gives each its own. nano-ros's rule differs by the four cases in which
it runs a less urgent callback first (nano-ros#7191); it joins as a third
dispatch model.
