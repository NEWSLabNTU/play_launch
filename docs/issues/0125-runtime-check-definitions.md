---
id: 125
title: "Each run-time check defined once, with its detection time and a shared test table"
status: open
type: enhancement
severity: medium
---

# 0125 - Each run-time check defined once, with its detection time and a shared test table

**Repo:** `play_launch` (`src/ros-launch-resolve/`, layer 2) unless named.
**From:** the timing analysis moving to play_launch (rlm PR #21, shared
timing note section 12, signed off for play_launch 2026-12-19); nano-ros
tracking issue NEWSLabNTU/nano-ros#7166.

play_launch defines what each run-time check means and the detection time
it implies (note §12.3 Q12): silence (`max_outage`), a late take
(`max_latency`), rate, route deadline, and the others the contract states.
nano-ros's on-target monitors implement these definitions; play_launch's
Linux monitors do too.

Deliverable: the definitions in the library of #0124, each with its
detection-time formula, and one test table (trace in, verdict and detection
time out) that both realizers run, so a monitor that disagrees with the
definition fails in either repository. rlm's conformance traces
(`runtime_enforcement::tests::rlm_trace_conformance`) are the starting
point; the detection time is the part they do not pin today.

**Outage frequency (`sub.outages { max, in }`, rlm#38, merged in rlm PR #40
for v0.3.55; definition in rlm `docs/design/dynamic.md`, register K39).**
Silence and availability along a chain do not compose from per-hop
`max_outage` alone, since the hops can take turns being silent. `outages`
bounds how many episodes start in any half-open window `[s, s + in)`. An
episode starts when the silence accrued since the last on-time take passes
the topic's nominal gap: `min over producing timers of (T + J)` plus the
subscriber's `max_latency` (rlm `types::consequence::outage_nominal_gap_ms`;
use it, do not recompute). The discovery allowance applies to the first gap
only, and silence accrues only while the mode has a path publishing the
topic, as for `max_outage`. An unstated timer jitter or no `max_latency`
makes the check `outages-unverified`: logged once, never a violation (K12).
The monitor is reportable at the `max + 1`-th start in a window. play_launch
implements it when it bumps to v0.3.55, where rlm's `k39-*` traces reach
`rlm_trace_conformance`. **Done** (2026-12-19): `outage.rs`
`OutageMonitor::check_episode` implements it, and the `k39-*` traces run in
`rlm_trace_conformance` (a closed window fails
`k39-outages-window-boundary`, checked as a negative control). The rest of
this issue (the shared definitions and detection times) stays open.
