- **Changed:** an `endpoint-count-runtime` refusal on an rclpy node says
  that if the node creates a `TransformListener(spin_thread=True)`, that
  spins it, so endpoints created after the listener come after the node's
  first spin.
