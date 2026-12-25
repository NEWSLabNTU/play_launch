- **Added:** `priority_assignment: response_time` in a platform file (#46). play_launch
  keeps `chain_aware`'s order if the response-time analysis meets every limit with it, and
  otherwise searches for an order that does. `check` prints which nodes moved, and warns
  with the limits still missed when no order was found. It moves nodes that have a `budget`
  and one CPU, and never changes an override. The other rules are unchanged.
