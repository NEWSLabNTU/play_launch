- **Added:** `check` reads the host terms a response time charges from the
  platform file's `measured.posix` section (rlm host facts), so a plan and the
  host it was measured on travel together (#235, part 1). A term given with
  `--host` still wins, term by term; one the two state with different values
  is printed with both (`warning[host-term-differs]`). `check --explain` lists
  where each term was read and what the platform file states that is not
  charged yet. Interrupt rows are charged one load each, and the platform
  file's `kernel_blocking` and `interrupts_off_max` once per job.
