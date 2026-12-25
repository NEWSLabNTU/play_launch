- **Changed:** the web UI's Entities stream sends only what changed (#272).
  `/api/entities/stream` sends the snapshot when the page connects, then a
  `patch` event each second holding the values that changed, as the Health
  and Diagnostics streams do; rows come in `id` order, and the page sorts
  and groups them as before. With 60 nodes and interception on (200 rows)
  the stream fell from about 100 kB/s to about 21.5 kB/s.
