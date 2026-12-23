---
id: 128
title: "Best-case response times, so max_jitter is judged"
status: resolved
type: enhancement
severity: medium
---

# 0128 - Best-case response times, so max_jitter is judged

**Repo:** `play_launch` (`src/ros-launch-resolve/`, layer 2) unless named.
**From:** the timing analysis moving to play_launch (rlm PR #21, shared
timing note section 12, signed off for play_launch 2026-12-19); nano-ros
tracking issue NEWSLabNTU/nano-ros#7166.

`max_jitter` bounds how much a path's or a chain's latency varies. Judging
it needs a lower bound as well as an upper one; today the upper bound is
analysed and the lower one is only what a contract writes (`min_latency`,
deprecated) or what a run measured. The library of #0124 computes best-case
response times (and best-case chain latencies) beside the worst case, so
`max_jitter` gets a verdict with a guarantee class instead of
"unverifiable".

## Resolution (2026-12-23)

`ros-launch-rt-engine`: `Callback::best` is the least time a run takes from
its release, stated by the realizer or `None` (then 0, always a lower bound),
and `Verdict::best` is the best-case response time beside the worst. The
attack simulation checks that no simulated run ends sooner than its best
case, and that a best case 1 ns too high is noticed
(`the_attack_notices_a_best_case_too_high`).

`sched_rta`: a callback's best case is the least `min_latency` of the paths it
runs (written, or measured and folded in from the target's platform file);
a chain's is the sum of its hops' on a latest route, 0 on an earliest one.
`response-jitter` and `chain-response-jitter` (warnings) report a bounded
response time whose spread over the best case passes `max_jitter`, and
`check --explain` prints the spread beside each verdict.

Not done: a best case derived from the model rather than stated. The only
sound one without a statement is 0, which is what is used.
