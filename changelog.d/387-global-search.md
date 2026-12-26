- **Fixed:** `check --explain` could run for minutes or longer for nodes that share several CPUs
  where nodes of equal priority leave one of them no time (#387). The search went up by one
  nanosecond a round. It now ends at once, with no bound.
