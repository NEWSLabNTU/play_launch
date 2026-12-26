- **Added:** each run-time rule's detection delay is stated once, in
  `runtime_enforcement/detection.rs`: its trigger class, its code terms (the
  monitor's 10 ms sweep period and 2 ms sweep budget) and its host-term ids.
  A test fails on a rule the engine emits that has no row. ros-contract's
  conformance cases that state a breach instant are now replayed at the
  monitor's own sweep cadence and must be detected within that delay
  (Part of #32).
