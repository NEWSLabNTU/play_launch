- **Added:** a take of a type without a `header.stamp` is now timed
  against its publish by the middleware's sample number (#349), the same
  identity `lossless-runtime` uses since #329. The on-time test of
  `outage-runtime`, `transport-runtime` and `late-take` judge such takes
  on Fast DDS and Zenoh, where they used to count every one as on time.
  On Cyclone DDS, which gives a take no number, they stay
  `max-latency-unverified` and `transport-unverified`.
