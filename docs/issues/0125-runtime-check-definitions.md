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

**Outage frequency (rlm#38, proof plan decision 2).** Silence and
availability along a chain do not compose from per-hop `max_outage` alone,
because the hops can take turns being silent. rlm plans a fact bounding how
often outages occur: per hop, at most n outage episodes start in any
window W. The proposed episode is a gap between on-time takes longer than
the topic's nominal gap (derived period plus jitter). The key's name and
its exact definition of an episode belong to rlm#38. Once the key exists,
its run-time monitor definition, with its detection time, belongs here, in
the same test table as the other checks. Its composition proof is
milestone M9 (rlm#36).
