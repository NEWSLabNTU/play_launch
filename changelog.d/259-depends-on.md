- **Added:** `depends_on` at run time and across contracts (#259). With
  interception on, a subscriber that takes a sample before its node has
  taken any of the topic it depends on, once that topic has been published,
  is `depends-on-runtime` (warning); before it was published the take is
  `depends-on-unverified`, a log line. `check` reports a node that
  subscribes a topic but not the one it depends on (`depends-on-unread`).
