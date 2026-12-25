- **Added:** the host is read again every minute while a real-time run goes
  (#235, part 3). A premise weaker than at launch (a real-time CPU's
  governor, real-time throttling, interrupts on the real-time CPUs, idle
  states, swap under unlocked memory, huge pages) is a `rt_host_changed`
  warning on the Health page while the change lasts, and a throttle that
  engaged at any read fails the `throttling` premise in `premises.json` for
  the whole run.
