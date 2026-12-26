- **Added:** `health.ignore` in `--config`, a list of
  `{kind, subject}` rules that keep the Health page from reporting a
  condition the deployment has judged and accepts. `subject` is an optional
  glob. An unknown kind is refused at load, and each hidden condition is
  logged once (#271).
