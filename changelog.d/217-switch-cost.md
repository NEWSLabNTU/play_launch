- **Changed:** the real-time guide gives the cost of the CPU watch as
  measured on PREEMPT_RT, its worst case included: 20 to 170 ns a context
  switch, and about 320 ns on a watched CPU with more than 64 unplanned
  real-time threads (#217).
