- **Changed:** ros-contract v0.3.69 (#285). An event-triggered reaction
  hop (`deadline_missed`, `liveliness_lost`) is charged its `max_latency`
  plus only the part of the event's detection time after the subscriber's
  fastest detector, not the whole deadline again (ros-contract #135), so
  hops and FTTI totals through such paths shrink. A QoS deadline counts as
  an omission detector. The per-task tail proofs of ros-contract #129 are
  listed in the guarantees page. `reaction_facts` fills the new
  `omission_detection_ms` and `late_detection_ms` from the subscriber's
  stated detectors; an unstated bound stays missing, never 0 ms.
