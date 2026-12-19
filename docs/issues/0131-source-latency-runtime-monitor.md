---
id: 131
title: "Monitor source_latency at an origin"
status: open
type: enhancement
severity: medium
---

# 0131 - Monitor `source_latency` at an origin

**Repo:** `play_launch` (`src/play_launch/src/runtime_enforcement/`).
**From:** ros-launch-manifest v0.3.55 (rlm #23, register K38), whose
changelog asks each realizer at its bump to "monitor `source_latency` at an
origin".

`pub.<e>.source_latency` (and `topics.<t>.external.source_latency`) states
the most time from the instant a sample describes (its header stamp) to its
publication. play_launch v0.3.55 carries it in the model
(`PubContract::source_latency_ms`, `TopicContract::source_latency_ms`) and
judges `max_publish_age` statically on the resolved tree
(`derive::publish_ages`, `publish-age-exceeds` / `publish-age-unbounded`),
but no run-time monitor reads it: a driver whose stamps lag its publishes
more than it states goes unnoticed in `launch --enforce-rules`.

## Acceptance

- The enforcement view carries `source_latency_ms` for each origin
  publisher (and an external topic's, judged at its first in-tree take).
- On each publish at an origin, `publish time - header stamp` past the
  bound is a `source-latency-runtime` violation, on the origin's own clock;
  a message with no header stamp is `source-latency-unverified`, logged
  once, never a violation (K12).
- rlm's run-time conformance cases for K38, when rlm ships them, pass in
  `runtime_enforcement::tests::rlm_trace_conformance`.

## Status (2026-12-19)

At an origin, done: `ContractView::pub_source_latency_ms` and
`RuleEngine::check_source_latency` (`source-latency-runtime`;
`source-latency-unverified` for a message with no stamp, and for stamps
more than an hour from the wall clock, which are not wall-clock time).
The publish is timed on `CLOCK_MONOTONIC` and turned into wall-clock time
by the offset the engine reads at start. Open: an external topic's
`source_latency`, which has no in-tree publish to time; what a first
in-tree take is charged (the transport on top of the source latency) needs
a definition from rlm first. rlm ships no K38 run-time trace yet.

Outage frequency (`sub.outages`, K39), the other run-time check of
v0.3.55, is #0125's; its traces are skipped in `rlm_trace_conformance`
until that monitor lands.
