- **Changed:** `priority_assignment: response_time` counts the host terms that the
  platform file states under `measured.<target>`, such as the kernel's release
  latency, when it looks for an order and a CPU (#46). It compared plans without them
  before, and could keep an order that misses a limit once they are added. `--host`
  still only judges the plan, so `check` and `launch` choose the same one.
