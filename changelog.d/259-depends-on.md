- **Added:** `depends_on` at run time and across contracts (#259). With
  interception on, a subscriber that takes a sample before its node has
  taken any of the topic it depends on, once a sample of that topic was
  published after its own subscription to it was created and matched (the
  discovery allowance), is `depends-on-runtime` (warning); before that the
  take is `depends-on-unverified`, a log line. `check` reports a node that
  subscribes a topic but not the one it depends on (`depends-on-unread`).
