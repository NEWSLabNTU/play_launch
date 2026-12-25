- **Changed:** the web UI's live streams are gzipped (#272). The SSE
  endpoints (`/api/state/updates`, `/api/health/issues/stream`, the
  diagnostics, entities and log streams) now honour `Accept-Encoding: gzip`,
  flushing after every event so each one is decodable the moment it arrives.
  Static files were already compressed. With 60 nodes, a page left open on
  Health fell from about 46 kB/s to about 1.7 kB/s on the wire, before the
  streams send only what changed.
