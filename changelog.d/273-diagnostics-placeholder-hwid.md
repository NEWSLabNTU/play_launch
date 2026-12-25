- **Fixed:** a diagnostics status first published with an empty
  `hardware_id` no longer stays on the Diagnostics tab as STALE once its node
  publishes it under a real one (#273). `diagnostic_updater` publishes with
  `""` until `setHardwareID` (ros2_control's controller_manager, Nav2's
  lifecycle managers do this); the registry the web UI's table and badges
  read now retires the empty-id entry of the same name, and ignores a
  placeholder publish after that. `diagnostics.csv` still records every
  status as published.
