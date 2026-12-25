- **Fixed:** a budget from `play_launch measure` includes the executor's work between two
  callbacks: waiting and picking the next one (#280). On a laptop that was up to 0.07 ms
  for each callback with one node in the container and 0.15 ms with ten, and no budget
  held it. The comment names the container and what it held; measure again when that
  changes. `rt_budget_exceeded` compares the same sum, so a budget without that work can
  be reported now. `callbacks.json` has it as `cost_max_us`.
