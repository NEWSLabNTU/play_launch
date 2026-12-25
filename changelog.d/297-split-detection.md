- **Changed:** a hazard's detection reads ros-contract's one detection
  table. The static fault detection time and the run-time observer's silence
  threshold both call ros-contract v0.3.69's `consequence::detection_ms`, the
  same function the reaction hop's wait reads. The observer no longer counts
  a subscriber's `max_outage` as a silence detector under the `qos`
  mechanism, where nothing in the node evaluates it: such a guard is judged
  at its QoS deadline or lease, and with neither it is
  `detection-unverified`. The static side keeps counting `max_outage` for
  `loss` only where the node evaluates it.
