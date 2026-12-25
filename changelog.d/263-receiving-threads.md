- **Fixed:** a node under `SCHED_DEADLINE` whose callback a message releases no longer
  has a response-time bound (#263). The middleware thread that receives the message is
  not reserved, and its wait below the reservations was counted nowhere. `check` now
  says NOT BOUNDED and names it. Nodes with a fixed priority were right: that wait is
  inside their bound, which a simulation with real receiving threads confirms.
- **Added:** `check --explain` lists among its assumptions that the middleware's
  threads take no more CPU time than `terms.middleware_threads` states, and at which
  priority they run.
