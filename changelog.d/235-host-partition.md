- **Added:** `check` names a CPU partition the run would refuse (#235, part
  4): real-time nodes with no CPU list (`partition-unplaced`, info), a node
  planned on real-time CPUs and others too (`partition-straddles`, the same
  rule `launch` and `up` apply), and, with `--host host_model.json`,
  real-time CPUs that are not online (`partition-cpu-offline`) or that are
  every online CPU (`partition-no-room`).
