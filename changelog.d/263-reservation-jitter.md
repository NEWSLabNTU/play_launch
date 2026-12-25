- **Changed:** a node under `reservations: required` has a response time where
  its runs can come late or closer together than its reservation's period
  (#263): the reservation's deadline, and what the release can vary by. Such a
  node was NOT BOUNDED before, which on a measured host was every one whose
  reservation period equals its timer's. Its response time can now be reported
  as past its `max_latency`, by about the kernel's release latency.
- **Fixed:** the time a reservation takes from fixed-priority threads counts a
  budget that the kernel gives late (#263).
