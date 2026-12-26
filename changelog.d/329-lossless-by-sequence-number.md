- **Runtime:** a `lossless` topic of a type without a `header.stamp` is
  now judged (#329). The interceptor names each sample by its writer's
  GID and publication sequence number, which the middleware gives a take,
  and counts each publisher's publishes to name what it wrote; a sample a
  subscriber never took, or took past its `max_latency`, is lost, counted
  from the first sample it took from that writer. Measured on Fast DDS:
  the number a take reports equals the publisher's count over the typed,
  loaned and serialized paths. Zenoh gives the number too. Cyclone DDS
  does not, and a content-filtered subscription may skip samples by
  design: there the topic is `lossless-unverified` or
  `lossless-unmonitored`, never judged.
