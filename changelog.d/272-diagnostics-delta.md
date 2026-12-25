- **Changed:** the web UI's Diagnostics stream sends only what changed
  (#272). `/api/diagnostics/stream` sends the whole table when the page
  connects, then a `patch` event per change holding the values that changed,
  as the Health stream does. With 60 statuses that change every second
  (`diagnostic_updater`'s example nodes) the stream fell from about
  18.8 kB/s to about 7.6 kB/s. Rows come in key order. The page shows the
  same.
