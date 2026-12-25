- **Added:** `check --explain` says when it did not judge what real-time
  work leaves for best-effort threads because the host's limit on
  real-time work (`sched_rt_runtime_us`) was not read:
  `best-effort-share-unread` (info), naming `--host`. It used to say
  nothing, which read as a pass (#257).
