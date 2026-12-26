- **Added:** a run counts how often a real-time node's executor woke up and waited again with
  no callback to run, and the most CPU time that took (#280). `callbacks.json` has a row for
  it in each process, and `play_launch measure` prints it. No budget holds that time.
- **Changed:** `check --explain` lists as an assumption that an executor wakes up only for a
  callback (#280). The response times rest on it and did not say so.
