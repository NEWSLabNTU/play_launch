- **Changed:** the Health snapshot says how the graph comparison is going
  (#198): reads completed and failed, the last read's node count and time,
  how long the read in progress has run, and ticks with no ROS node yet
  (`/api/health/issues` field `graph`). The graph test waits on completed
  reads rather than a fixed 90 s, and on failure prints them, so a run whose
  reads stop is told from one whose reads found nothing.
