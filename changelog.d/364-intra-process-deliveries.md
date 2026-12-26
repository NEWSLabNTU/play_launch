- **Added:** rclcpp's intra-process deliveries are seen (#364). The
  interception library overrides rclcpp's tracetools functions and the
  guard-condition calls, binds each intra-process subscription by the
  tracepoints its constructor reports, and pairs each message handed to its
  buffer with the delivery that takes it. Such a subscription's outage,
  availability, rate and arrival bounds are judged on its deliveries, and
  `endpoint_stats.json` gives its messages and hand-over-to-callback latency
  (`intra_process: true`). It carries no stamp on Humble, so latency bounds
  over it stay unverified, and so does `lossless`. Where rclcpp reports no
  such subscription (tracetools built disabled), it is
  `intra-process-unverified` as before. A callback that is not
  intra-process costs one thread-local read (0.6 ns measured).
