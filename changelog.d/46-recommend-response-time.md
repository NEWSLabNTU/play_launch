- **Changed:** the real-time guide recommends `priority_assignment: response_time` where
  every real-time node has a `budget`, and `chain_aware` where budgets are missing (#46).
  `response_time` keeps `chain_aware`'s plan whenever that meets the limits. The guide
  says what was tested and what was not. No default changes.
