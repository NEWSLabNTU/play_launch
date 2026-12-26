- **Changed:** ros-contract is pinned at v0.3.70. A path triggered by E2E
  verdicts is aperiodic in the causal-graph export and passes its trigger to
  the scheduler as stated. The model records no source origins or middleware
  environment yet. The FDTI's `loss` class reads `max_outage` through
  ros-contract's own gate, which now counts it only where the node evaluates
  it, so the resolver's copy of that gate is gone.
