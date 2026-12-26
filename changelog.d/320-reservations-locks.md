- **Fixed:** `check --explain` gives a node under `reservations: required` no
  response time where a lock in the middleware can make it wait, or where
  `terms.middleware_locks` is not stated (#320). The wait was left out, so the
  number could be too low. Fixed-priority nodes already followed this rule for
  locks without a bounding protocol.
