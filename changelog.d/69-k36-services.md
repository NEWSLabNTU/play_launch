- **Added:** a service server's and client's `count` and `created` are
  judged at run time (#69, rlm K36), as publishers' and subscriptions'
  already were: each `ServiceServerInit` / `ServiceClientInit` is counted
  against its node's declaration, keyed by the service, with the same
  over-count, init under-count and created-after-first-spin rules.
