- **Added:** the SystemModel records where each element was written
  (#220): every node, container and composable carries `origin`, and each
  include scope its `origin` and `arg_origins`, as ros-contract's
  `SourceOrigin` (v0.3.70). The file is the canonical path relative to the
  bringup root; the line is the element's, from the XML frontend only, and
  absent for YAML, a `.launch.py` and `--parser python`.
