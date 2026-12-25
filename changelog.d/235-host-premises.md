- **Added:** `check` compares the premises in the platform file's
  `requires.posix` with the host a run recorded (`--host host_model.json`)
  (#235, part 2). The premises are the real-time throttle (listed first),
  PREEMPT_RT, the kernel range, interrupts on the real-time cores, the CPU
  governor, locked memory, swap, cores and the tick. A premise the host does
  not meet is `warning[host-premise-unmet]`, naming the fact and where it was
  read. One the host model cannot answer is reported unchecked, never met.
  `check --explain` lists each premise with its verdict.
