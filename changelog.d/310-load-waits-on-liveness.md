- **Fixed:** a composable in our own `observable` container no longer
  fails as `service-not-ready` when its container's LoadNode service is
  slow to be discovered under load (#310). While the container's control
  channel is up the load keeps waiting, logging `LoadNode service not
  discovered after Ns; container alive (control channel up)` every 30 s,
  and gives up at the load's total budget (600 s by default) as
  `service-not-discovered`; a container that exits meanwhile fails the
  load at once as `container-gone`. Stock containers, and ours without a
  negotiated channel, keep the 30 s bound.
