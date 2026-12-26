- **Fixed:** an event chain whose input is delivered over rclcpp's
  intra-process transport (a publisher and a subscriber of it in one
  container, both loaded with `use_intra_process_comms`, under a container
  mode that shares a process) is reported once at the start of the run as
  `latency-unverified`, naming the input and the container, and `check`
  reports it before a run as `chain-intra-process` (info) (#364).
  Interception sees neither publish nor take of such an input, so the chain
  used to be silently absent from the run's verdicts. Under
  `--container-mode isolated` the input goes through rcl and neither is
  said.
