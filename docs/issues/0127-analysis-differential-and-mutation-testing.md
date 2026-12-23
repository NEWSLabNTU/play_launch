---
id: 127
title: "Differential, mutation and bounded testing of the analysis arithmetic"
status: open
type: enhancement
severity: medium
---

# 0127 - Differential, mutation and bounded testing of the analysis arithmetic

**Repo:** `play_launch` (`src/ros-launch-resolve/`, layer 2) unless named.
**From:** the timing analysis moving to play_launch (rlm PR #21, shared
timing note section 12, signed off for play_launch 2026-12-19); nano-ros
tracking issue NEWSLabNTU/nano-ros#7166.

The library of #0124 is checked three ways (RFC-0154 D8, L-a and L-b):

- **Differential:** against the executable Lean model (rlm#22) and against
  an independent analyser such as MAST, on the textbook task sets and on
  generated ones. A disagreement is a defect in one of them until shown
  otherwise.
- **Mutation:** a mutation score for the arithmetic, so a test suite that
  passes a wrong fixed point is visible.
- **Bounded checks:** bounded model checking (or property tests with
  exhaustive small domains) of the arithmetic's invariants: monotonicity of
  the fixed point, termination, no overflow at the stated bounds.

**Proof plan (rlm `docs/design/proof-plan.md`, approved 2026-12-19).**
This issue is the plan's "link 1": the executable Lean model and the Rust
library agree on generated contracts. That finds bugs and proves nothing
about any one build. Per-build soundness is "link 2", the certificate the
library emits (#0124, format in rlm#30), so this suite need not aim at
proof. POET joins MAST as an untrusted cross-check: the plan runs it on
the same plans as the Lean RTA port (milestone M4, rlm#31). A disagreement
with either is still a defect in one of them until shown otherwise.

## Progress (2026-12-23)

- **Bounded checks**, `rt-engine/tests/bounded.rs`, on every system of a
  small domain (1944 systems of two or three single-callback threads, with
  and without blocking): more work (a cost, a jitter) never shortens a bound;
  a fact made missing never leaves a bound (P18); costs near the horizon give
  no bound and no overflow.
- **Differential**, same file: one callback per thread is plain fixed
  priority, and the bound equals the level-i busy period computed from its
  definition by trying every length, sharing no code with the crate.
- Found by them: a CPU loaded exactly full plus anything held once made the
  window search step towards the horizon a nanosecond at a time (60 billion
  steps). `window` now refuses such a load at once, and gives up after a
  million steps as a backstop, both as "no bound".
- **Global analysis** (#0129) has its own attack by simulation.

- **Mutation score**, `just mutants-engine` (cargo-mutants 27.1 over
  `rt-engine/src/lib.rs` and `cluster.rs`): first valid run 140 caught, 60
  missed, 4 timeouts. The survivors that could hide a wrong bound got tests:
  the second blocking charge for a message on its way (no test met it), the
  window's shares, `most_work`'s step points, a response exactly at the
  period and a search that passes it in `global_fp`, no bound above leaving
  none below, the density test on three CPUs (two CPUs made `m - 1` equal 1,
  hiding a `*` turned `+`), and reservations out of order. A block of
  `global_fp` that re-checked what `solve` already guarantees was dead and
  is gone. Now: 162 caught, 34 missed, 4 timeouts, 14 unviable.
  Of the 34: 14 are in `window`'s early refusal and step backstop, where a
  mutant only makes the same "no bound" slower; 9 move a boundary that
  cannot change a verdict (64 streams, a tie, a zero-cost source, a
  zero-total share, the density tolerance); 1 makes the window prefer the
  more conservative of its two countings; 10 are in the round limit for
  response times that keep raising each other, which no test reaches: that
  path is open.
  (An earlier run reported 53 missed and was wrong: its copies under `tmp/`
  shared colcon's target directory, so jobs ran each other's binaries.)

Open: the differential against the executable Lean model (rlm#22) and
against MAST or POET, none of which is available here; a system that
reaches the round limit.
