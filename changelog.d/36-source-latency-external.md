- **Added:** an external producer's `source_latency` is judged at each
  in-tree take (#36), as ros-contract v0.3.66 defines it
  (`source-latency-external`): `take - header.stamp` past
  `source_latency + max_latency + ε`, ε the target's
  `measured.<target>.clock_offset.<link>` for the link the subscriber names,
  is `source-latency-external-runtime`. The message names the three terms,
  since which side was late cannot be told apart. Without a `max_latency`, a
  stated ε or a wall-clock stamp the take is `source-latency-unverified`
  (log only, once per subscription). ros-contract's K38
  `source-latency-external` conformance cases now run.
