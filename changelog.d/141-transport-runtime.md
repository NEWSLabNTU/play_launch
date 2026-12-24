- **Added:** `transport-runtime` judges a subscriber's link bound while the
  run goes (#141). Each take is matched to its publish by `header.stamp`
  and timed against the `max_transport` of the link the subscriber names,
  widened by the target's clock offset for that link (rlm v0.3.67). Within
  the offset of the bound a take is undecided; across a link whose clocks
  are neither synchronised nor bounded by an offset, or on an unstamped
  topic, the bound is `transport-unverified` (log only), never passed. The
  first take over the bound is the violation, and a subscriber with more is
  summarised with the count and the worst at the end of the run.
