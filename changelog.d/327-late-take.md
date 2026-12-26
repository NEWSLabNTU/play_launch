- **Added:** `late-take` (#327): a take later than its subscriber's
  `max_latency` (past `max_latency + ε` across a link whose target states
  ε) is logged as information, the first one per subscription with its
  latency and a count with the worst at the end of the run. As
  ros-contract defines, it is not a violation by itself (it counts as not
  on time for `max_outage` and as lost on a `lossless` topic), and
  `--enforce-rules strict` never fails on it.
