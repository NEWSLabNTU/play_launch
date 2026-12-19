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
