- **Added:** topic visibility on the merged launch tree (rlm K55, #190).
  `check` and the model builder build rlm's `MergedView` of the merged
  launch tree (rlm #133) and take its answers: the findings of rlm's
  `findings_merged` (`export-violated`, `external-not-exported`,
  `closure-unknown`, `export-unused`; `visibility-and-exports` stays with
  the per-file rules) and, from `wiring_facts`, the model's `visibility`
  (the bounding launch file's scope key) and `closed` (`true`, `false` or
  `{ unknown_endpoints }`) on `TopicWiring` and `ServiceWiring`. A
  contract's root `exports:` closes its launch file; a launch node no
  contract fully states (none, no endpoint stated, or remapped to a name
  its contract never wires) makes the closure of the names around it
  unknown. Unknown closure is never closed, for any consumer.
  `ros::visibility::linux_localities` classes every name through rlm's
  `model::locality`, with nodes grouped by their container.
