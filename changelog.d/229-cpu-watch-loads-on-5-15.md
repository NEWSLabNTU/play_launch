- **Fixed:** the real-time CPU watch loads on Linux 5.15 again (#229). #219's
  64-slot scan reached the kernel as a loop, which 5.15 refused ("back-edge
  from insn 38 to 39"), so the watch was off on aarch64 and on the Orin. The
  scan still tries all 64 slots, now unrolled by the compiler with index flags
  and no early exit: 3062 instruction slots with no loop, loaded on 5.15 aarch64. `just check` refuses
  a loop in the program on any kernel, and CI loads it. A watch that was
  granted (`--watch-cpus`) and does not run is now a warning and the Health
  issue `rt_cpus_not_watched`, where it used to be one info line in a run
  that looked watched.
