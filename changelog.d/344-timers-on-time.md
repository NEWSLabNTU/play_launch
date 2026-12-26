- **Fixed:** play_launch's own executor, which runs real-time composables, no longer starts a
  timer late when a more urgent node runs just before it goes to sleep (#344). It was late by as
  long as that node ran. A thread in the container, `timer_alarm`, now wakes it at the timer's
  time, at the container's priority and on its CPUs.
- **Changed:** `check --explain` no longer asks for `sleep_setup` for such composables. It asks
  for the platform file's `overheads.release` instead (`terms.release_overhead` with `--host`),
  the CPU time that waking them takes, and charges it for every timer. `play_launch measure`
  prints the value.
