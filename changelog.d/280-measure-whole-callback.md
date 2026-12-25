- **Fixed:** `play_launch measure` gives a path that a message triggers the CPU time of its
  whole callback, up to the executor's next wait (#280). It ended at the publish before,
  so what the callback did after it was in no budget, and the budget was too low. The old
  figure is still printed as a comment. A run recorded with an earlier version gives the
  old figure, and says so: record a new one. `events.jsonl` has one more line for each
  such callback.
