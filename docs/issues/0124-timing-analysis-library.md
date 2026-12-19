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
