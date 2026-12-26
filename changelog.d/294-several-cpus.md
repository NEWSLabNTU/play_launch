- **Added:** `priority_assignment: response_time` compared with real nodes on two and three
  CPUs (#294). With CPUs of its own choice it missed no limit in 20 minutes a system;
  `chain_aware` with one set of CPUs or with CPUs chosen by hand missed 29,727 and 3,564.
- **Fixed:** the `response-time` warning for a node on a set of CPUs ended in a colon and
  an empty list. It has no list there now (#294).
