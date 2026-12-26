- **Added:** `overrides.<node>.budgets: { <path>: 8ms }` in the platform file states the
  execution time of each callback (#291). The response-time analysis,
  `priority_assignment: response_time`, the certificates and the ranking of chains count each
  callback with its own time; a path without one has the node's `budget`. A path that the
  contract does not have is refused. `play_launch measure` prints both for a node with several
  callbacks.
