- **Fixed:** the real-time CPU watch reports what it cannot name, and gives
  its places back (#217). Its table of unplanned real-time threads held 32
  per CPU and never freed one, so threads that had ended, or whose process
  had joined the plan, kept their places, and a new thread that found none
  was counted only in `rt_cpus.json`, where nothing judged it. It now holds
  64 per CPU and gives a place to another thread once its process is planned
  or its thread has not run for 10 s. `rt_cpus.json` keeps what a reused
  place counted. Time that still finds no place is the Health issue
  `rt_foreign_unnamed`, at the limits `rt_foreign_thread` uses for a named
  thread.
