- **Fixed:** `--parser python` records a composable's global parameters
  (`global_param_names`) as the Rust parser does, so `check` gives the same
  verdict on an undeclared global under either parser (#381). The parity gate
  now compares each node's global parameters, composables included, on a new
  `global_params` fixture.
