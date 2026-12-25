- **Added:** `play_log/<run>/threads.json`: the threads of every process with a planned
  schedule, the middleware's included, with the policy, priority and CPUs the kernel
  gives each one (#263).
- **Changed:** when a middleware thread (Fast DDS, Cyclone DDS) no longer runs as
  planned, the Health page says what that means and names the real-time nodes it can
  now delay (#263).
- **Fixed:** the scheduling guide said `nice`, several `cpus` and `uclamp_*` were not
  applied. They are.
