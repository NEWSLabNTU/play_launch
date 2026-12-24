- **Changed:** `transport-runtime`'s end-of-run summary names the takes it
  did not judge (#208): those dropped while too many waited for their
  publish, and those whose publish was never read. A subscriber with any is
  summarised even with no take over the bound, so silence is not read as
  coverage.
