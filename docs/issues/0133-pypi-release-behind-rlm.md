---
id: 133
title: "The newest PyPI release reads rlm v0.3.36, so a contract using max_outage fails to parse"
status: open
type: enhancement
severity: medium
---

# 0133 - The newest PyPI release reads rlm v0.3.36

**Repo:** `play_launch` (release).
**From:** the L4 project (via nano-ros 241's manager, 2026-12-19).

PyPI's newest `play_launch` is 0.44.0 (checked 2026-12-19), which pins
ros-launch-manifest v0.3.36. L4's contract-check CI installs play_launch
from PyPI, so its contracts that use `max_outage` (rlm v0.3.48) fail to
parse there. It needs a release carrying rlm v0.3.51 or later (play_launch
954192be or later); `main` pins v0.3.55.

A PyPI release needs the user's approval; this issue records the request,
not a decision.
