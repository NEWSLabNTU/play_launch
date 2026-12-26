- **Added:** an integration test shows the liveness wait for our
  container's LoadNode service (#310) on a real `observable` launch
  (#341). `play_launch_container` gains a TEST-ONLY
  `PLAY_LAUNCH_DELAY_LOAD_SERVICE_MS`, which holds back its component
  manager, and with it the LoadNode service, after the control channel's
  hello; nothing in a normal run sets it.
  `tests/tests/load_service_delay.rs` checks that a late service still
  loads, that a container stopped while a load waits fails it at once as
  `container-gone`, and, with `control_socket: false`, that the same late
  service fails as `service-not-ready`.
