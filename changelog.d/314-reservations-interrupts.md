- **Fixed:** the response time `check --explain` gives a node under
  `reservations: required` counts the interrupts stated for its CPUs (#314).
  They were left out, so the number could be too low: with interrupts taking
  9 of every 10 ms, a node was still said to end within 5 ms. Such a node is
  now also NOT BOUNDED, naming the reason, where the interrupts or the kernel's
  release latency are not stated, on a kernel without PREEMPT_RT, and on 6.12
  and later, whose own server for ordinary work is not counted yet.
