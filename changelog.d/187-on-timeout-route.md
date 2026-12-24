- **Added:** `on-timeout-runtime` reports a client's timeout reaction chain
  violated on a real run (#187). The model carries R, the route the static
  walk charged the reaction (`OnTimeoutContract::route_ms`, rlm v0.3.68),
  and no publish on the chain's outputs within R of the last attempt's
  timeout is a violation. A publish within it stays unverified, since
  nothing links a client's give-up to a later publish.
