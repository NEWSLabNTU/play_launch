- **Changed:** an `on-timeout-runtime` for a chain reaction says when the
  chain's next output came after the timeout, or that none came (#368).
  That tells a reaction that came late from outputs that were never seen.
