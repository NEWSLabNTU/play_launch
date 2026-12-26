- **Fixed:** an event chain whose input is delivered over rclcpp's
  intra-process transport (a publisher and a subscriber of it in one
  container, both with `use_intra_process_comms`) is reported once at the
  start of the run as `latency-unverified`, naming the input and the
  container (#364). Interception sees neither publish nor take of such an
  input, so the chain used to be silently absent from the run's verdicts.
