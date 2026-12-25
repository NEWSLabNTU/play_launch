- **Changed:** the web UI's Health stream sends only what changed (#272).
  `/api/health/issues/stream` sends the whole snapshot when a page connects,
  then a `patch` event per update holding the values that changed, which the
  page applies to the snapshot it has. With 60 nodes the stream fell from
  about 16.8 kB/s to about 1.5 kB/s, measured as wire bytes in a headless
  Chrome. Every new connection, including an automatic reconnect after a
  dropped link, starts again from the full snapshot. The page shows the same.
