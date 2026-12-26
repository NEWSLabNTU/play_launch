- **Added:** the model records `RMW_IMPLEMENTATION` and `FASTDDS_BUILTIN_TRANSPORTS` as they
  were when it was made, and whether the shell or the launch file set them
  (`meta.middleware_env`, #249). `priority_assignment: response_time` chooses CPUs by them, so
  `play_launch up` warns (`middleware-env-differs`) when it runs a real-time plan where one
  means something else.
