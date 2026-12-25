# Real-time work on a laptop: the raw output

The text of this report is now part of the study that holds every real-time
measurement: [docs/research/linux-rt-study.md](../../research/linux-rt-study.md).

- [`data/`](data/): what the tools printed, one file per measurement. The study links
  each from the section that uses it.
- [`middleware_cost.py`](middleware_cost.py): the CPU time of the middleware's threads
  from a `sched_switch` trace (guide, section 2.10).
