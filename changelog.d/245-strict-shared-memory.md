- **Changed:** `launch` and `up` with `--sched-apply strict` refuse to start when
  real-time nodes of different priorities share a CPU and may use Fast DDS's shared
  memory (`shm-priority-inversion`, #245). They only warned before, `up` also for a
  model whose CPUs were chosen under other DDS settings. **A start that `strict` let
  through before can be refused now**; set `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`, use
  Cyclone DDS, or start with `--sched-apply warn`.
