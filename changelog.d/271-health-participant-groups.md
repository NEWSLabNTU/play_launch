- **Added:** the Health page groups graph nodes by DDS participant: on Fast
  DDS and Cyclone DDS a node in the same process as one of the run's, such
  as a controller ros2_control spawns or a composable loaded from outside
  the launch, is no longer a `foreign_node` without `--interception on`. A
  node in another process still is (#271).
