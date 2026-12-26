- **Fixed:** the response time of a callback that a timer releases counts how late the
  timer can be set (#336). An executor works out how long to sleep and then sleeps for that
  long; a more urgent node that runs in between makes the timer fire late. That was left
  out, so a bound could be too low: on a real host 36 of 91,450 runs took up to 11.77 ms
  where 10.92 ms was calculated. The less urgent nodes on the CPU count it as well. Under
  `SCHED_DEADLINE` such a callback's response time now holds it too, and is past the
  node's `max_latency` in nearly every plan.
- **Added:** `overrides.<node>.sleep_setup` in a platform file: the most CPU time the node's
  executor needs from reading the clock to the start of its sleep (#336, #344). Without it,
  a timer's callback with a fixed priority and every callback below it are NOT BOUNDED.
  `0us` is an executor that sleeps until a point in time. `priority_assignment:
  response_time` counts it when it chooses a plan, and `play_launch measure` prints it.
