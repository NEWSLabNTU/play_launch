- **Added:** `play_launch measure` reports the arrival jitter of a path
  released by an input that arrives once per cycle of a source timer (#185):
  how late each take came after its tick's nominal instant on that timer's
  grid, raw, the same measure as a timer path's `jitter`. It is printed as an
  `arrivals:` comment and never written as a key: it is the source timer's
  `jitter` plus the route's response spread, which `measured:` already
  states.
  An input taken twice in one cycle is reported as not arriving once per
  cycle.
