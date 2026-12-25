- **Added:** `check` and `launch` warn (`shm-priority-inversion`) when Fast
  DDS's shared memory can make a real-time node wait for a less urgent one
  (#245, #124): a best-effort node it exchanges messages with, directly or
  through a common peer, or a less urgent real-time node on the same CPU. Its
  locks have no priority inheritance. On a test machine a real-time node
  alone on its CPU was stopped for up to 27 ms. The warning names the nodes
  and the ways out.
