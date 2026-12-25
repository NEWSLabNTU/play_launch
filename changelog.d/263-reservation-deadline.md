- **Changed:** a reservation derived from a node's `max_latency` ends earlier by
  twice the kernel's release latency, where the platform file states it
  (`measured.posix.kernel_release_latency`), so that the response time stays
  within the limit (#263).
- **Fixed:** a reservation's period is no longer rounded up to the next
  microsecond (#263). A 60 Hz node got 16667 us, longer than its timer's period, so
  its budgets came more slowly than its runs.
