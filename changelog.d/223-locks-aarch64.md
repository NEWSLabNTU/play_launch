- **Changed:** `interception.locks` is enabled on aarch64 (#223). It was
  refused everywhere but x86_64, although the library already forwards the
  condition-wait calls at aarch64's one symbol version (GLIBC_2.17, checked
  against glibc 2.35's and 2.39's aarch64 abilists) and reads no pthread
  internals. On another architecture the library no longer builds, instead of
  building with no version to ask for. A run that sets `interception.locks`
  with no real-time process to measure (no plan, `--sched-apply off`, or
  interception off) now warns which, where `locks.json` was simply not
  written. The graph page test skips when no browser it finds starts
  headless on a temporary profile, such as snap Chromium.
