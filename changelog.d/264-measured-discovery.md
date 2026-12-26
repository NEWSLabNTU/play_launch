- **Added:** `play_launch measure` writes each subscriber's time to match
  its publishers as the platform file's `measured.discovery` (ros-contract
  v0.3.70, #264): the largest upper bound the run's `discovery.json`
  recorded, raw, with no margin. `check` reports a measurement over the
  target's `discovery.allowance` as `discovery-measured-exceeds` (warning).
