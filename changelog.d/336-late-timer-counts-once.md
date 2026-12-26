- **Fixed:** `check --explain` counts a timer that is set late for more than its period as one
  run that comes too soon, not as several (#336). An executor skips the ticks it missed. The
  response times below such a timer get shorter.
- **Fixed:** `check --explain` says `OVERLOADED: the CPU is full` only where the work alone fills
  the CPU. A calculation that does not settle for another reason was called the same; it now
  says so and names the callbacks (#336).
