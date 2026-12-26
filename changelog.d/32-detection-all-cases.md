- **Added:** the detection-delay replay now covers every ros-contract case
  with a stated breach, the K36 creation counts and the K52 call timeouts
  included (26 cases). The K36 cases are also checked for their verdict and
  breach, and `endpoint-count-runtime` now carries its breach instant. One
  case the engine still judges differently, a late retry (#346), is listed
  and must keep failing until fixed (#32).
