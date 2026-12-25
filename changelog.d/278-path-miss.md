- **Added:** a node path's `miss: { max, in, max_consecutive }` is judged
  at run time on its jobs (#278): more than `max` late jobs in its last
  `in`, or a run longer than `max_consecutive`, is
  `path-miss-window-runtime` / `path-miss-consecutive-runtime`. Jobs are
  the ones `path-latency-runtime` identifies, so the window is a lower
  bound on misses (`path-miss-partial`, a log line).
- **Changed:** where `miss` is stated on a path or event chain, its
  `max_latency` is a weakly-hard deadline (ros-contract 4.3): a single late
  job or output is a counted miss logged at info, no longer a
  `path-latency-runtime` / `max-latency-runtime` error. Without `miss`,
  every late job is still an error.
