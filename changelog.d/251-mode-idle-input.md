- **Fixed:** an event chain judged in a mode (`in_mode`) no longer routes through a node's
  node-level vertex when the chain's mode removes every path that takes one of the node's
  inputs. Such a route was charged the node's slowest path; on Autoware it gave
  `odometry_to_command` a 100 ms critical path at the vehicle command gate (#251). An input
  that no path running in those modes takes now makes no hop and starts no route. A chain
  left with no route is reported `chain-unrouted`, naming the mode and the input.
