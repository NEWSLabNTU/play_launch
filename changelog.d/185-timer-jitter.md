- **Changed:** `play_launch measure` writes a timer path's `jitter` as its
  take jitter alone, how late its callbacks started (#185). It wrote the
  larger of that and the path's publish gap, which also holds the spread of
  the callback's work; since rlm v0.3.68 a `min_rate` bound adds that spread
  itself, from `measured.paths`. Measure again a target whose platform file
  holds an older `jitter`, and copy its `paths:` too.
