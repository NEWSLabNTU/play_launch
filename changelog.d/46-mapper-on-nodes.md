- **Added:** `just mapper` in `examples/rt_av_demo` runs two systems of real nodes with
  different `priority_assignment` rules and counts the limits each misses (#46). In 20
  minutes a run on a laptop, `chain_aware` missed 47,540 in the first and
  `deadline_monotonic` 4,753 in the second. `response_time` missed none in either.
