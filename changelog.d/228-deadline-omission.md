- **Changed:** a subscriber's QoS deadline detects an omission (#228, rlm
  1d27bf4, to be released in v0.3.69). A deadline bounds the gap between two
  samples, so `deadline_missed` fires when a topic goes silent. A hazard
  `on: omission` whose reacting subscribers state only a deadline was
  refused as `hazard-unguarded`. It is now guarded, with the deadline as its
  detection time. Omission's interval is the shortest of the effective lease,
  the effective deadline and an evaluated `max_outage`. The run-time
  observer judges a guard's silence against the deadline too.
