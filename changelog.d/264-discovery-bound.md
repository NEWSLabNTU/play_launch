- **Added:** the discovery allowance is checked against a run (#264, part
  1). Each run with interception and `stats` on writes
  `interception/discovery.json`: per volatile subscription, an upper bound
  on how long it took to match, from when both ends existed to its first
  sample's publish (or its first take less the observed publish period). The
  Health page reports `discovery_slow` past the platform file's
  `discovery: { allowance }`, and `check --against <run>` reports
  `discovery-allowance-short` (or `discovery-allowance-unstated`).
