- **Added:** an event chain's outage is judged at its end on fresh data
  (#269). With interception on, an end subscription (a subscriber of a
  chain output that states `max_outage`) that takes no sample carrying a
  stamp the chain's input published after the last such sample, for longer
  than its `max_outage`, is `chain-outage-runtime`: a node that republishes
  a cached input while its input is silent no longer hides the outage. A
  chain whose outputs carry no input stamp is `chain-outage-unverified`, a
  log line.
