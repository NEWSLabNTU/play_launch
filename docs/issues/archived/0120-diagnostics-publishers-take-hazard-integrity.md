---
id: 120
title: "Every `/diagnostics` publisher upstream of a guard takes the hazard's integrity"
status: wontfix
type: question
severity: low
---

# 0120 - `/diagnostics` publishers derive ASIL criticality

**Repo:** `play_launch` 0.44.0 (`ros-launch-resolve`), ros-launch-manifest v0.3.43
**Reported:** authoring the Autoware 2.1.0 contracts, 2026-12-16
**Affects:** `derive_criticality_from_hazards` (the `feeds` role)

## Question

A hazard on `/system/operation_mode/availability` gives every node that
publishes `/diagnostics` its integrity, including publishers whose status
the diagnostic graph never reads. Is `/diagnostics` data flow here, and can
a contract say it is not?

## Answer: intended

contract-theory.md "Criticality": a node **feeds** a hazard when it
"publishes a guard topic, or lies in the upstream causal closure of one.
State edges are included". `/diagnostics` -> aggregator -> converter ->
availability is such a closure, and the aggregator does read the topic, so
the derivation is the ISO 26262 allocation: an element whose failure (a
false OK, a flood) could defeat the safety mechanism inherits its
integrity. Nothing in the grammar marks a subscription as "not data flow",
and `sampled: true` would not help (state edges count).

What a contract can do today: nothing that removes the edge, by design.
Express the narrower dependency by splitting topics where the code does
(a hazard on the specific status the graph evaluates), or accept the
derived criticality and argue freedom from interference for the publishers
the graph ignores. Excluding a publisher per subscriber (the graph reads
only some hardware ids) would need an rlm grammar change, a design-issue in
ros-launch-manifest, not a play_launch fix.
