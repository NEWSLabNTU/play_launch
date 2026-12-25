- **Added:** `priority_assignment: response_time` chooses a CPU from
  `resources.isolated_cpus` for each real-time node or container without one
  (#46, #245). The response-time analysis decides, and units are moved while a
  limit is missed. Nodes that may exchange messages through Fast DDS's shared
  memory never share a CPU; with too few CPUs the rest get none, with a
  warning, and `--sched-apply strict` refuses. The other rules choose no CPU,
  as before.
- **Fixed:** `launch --sched-apply strict` now refuses a plan that could not be made
  as asked, such as one whose `rt_priority_band` is too small for its nodes. **A launch
  that `strict` let through before can be refused now**: `launch` always built its plan
  in warning mode, so it only warned. Use `--sched-apply warn` to start such a plan
  anyway.
