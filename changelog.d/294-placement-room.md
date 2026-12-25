- **Fixed:** `priority_assignment: response_time` no longer leaves a CPU of `isolated_cpus`
  empty while nodes share another with little time to spare (#294). It chose a CPU by the
  tightest limit of the whole plan and took the first where that made no difference. It
  now compares the other limits too, so a plan can place nodes on other CPUs than before.
