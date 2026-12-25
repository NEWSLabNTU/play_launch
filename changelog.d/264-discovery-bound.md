- **Added:** the discovery allowance is checked against a run (#264, part
  1). Each run with interception and `stats` on writes
  `interception/discovery.json`: per volatile subscription, an upper bound
  on how long it took to match its publisher (to its first sample's publish,
  or its first take less the observed publish period), and, for a reliable
  subscription that missed a sample sent after both ends existed before one
  it took, a lower bound (only where its history could hold every sample
  from that one through the one it took, so a late first spin finding it
  overwritten does not count). Only a lower bound past the platform file's
  `discovery: { allowance }` is reported as late: `discovery_slow` on the
  Health page and `discovery-allowance-short` from `check --against <run>`.
  An upper bound past it is `discovery_unverified` /
  `discovery-allowance-unverified` (info), since a publisher slow to send
  gives the same bound.
