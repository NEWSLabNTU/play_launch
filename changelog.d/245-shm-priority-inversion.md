- **Added:** `check` and `launch` warn (`shm-priority-inversion`) when
  real-time nodes of different priorities are confined to one CPU and may use
  Fast DDS's shared memory (#245, #124). Its locks have no priority
  inheritance, so a more urgent receiver can wait for a less urgent sender.
  The warning names the nodes and three ways out.
