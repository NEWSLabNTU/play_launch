- **Fixed:** `play_launch measure` counts paths that run in one callback once in a node's
  `budget`, not once for each path (#291). In `examples/rt_av_demo` the detector's budget
  goes from 16.4 ms to 8.2 ms. Measure again to get the shorter bounds.
