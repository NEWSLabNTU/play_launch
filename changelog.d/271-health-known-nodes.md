- **Added:** `health.known_nodes` in `--config`, glob patterns over node FQNs
  that excuse the Health page's `foreign_node` for nodes a launched process
  creates itself, such as Nav2's costmaps or ros2_control's controllers,
  when the run cannot otherwise attribute them without `--interception on`
  (#271). `duplicate_node` and `missing_node` are unchanged, and a
  `foreign_node` that still fires names what the globs excused in its
  namespace.
- **Changed:** a top-level `--config` key that is no setting is named in a
  warning at load instead of being ignored silently (#271).
