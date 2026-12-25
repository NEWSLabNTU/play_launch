- **Fixed:** `check`'s chain lines name every step a route charges (#224).
  `chain-latency`, `chain-latest-route`, `chain-sampling-feasibility` and
  `jitter-feasibility` printed a route as its node names, which hid the
  path and where the sampling term was charged: Autoware's
  `system.emergency_stop` read `/system/mrm_handler -> /control/vehicle_cmd_gate
  = 165.33ms (… 133.33ms sampling_cost)`. The route now lists each
  `node/path` in order with the sampling it charged, e.g.
  `/system/mrm_handler/publish (+100.00ms sampling) ->
  /control/vehicle_cmd_gate/forward_emergency (+33.33ms sampling)`.
  Display only: no route or total changes.
