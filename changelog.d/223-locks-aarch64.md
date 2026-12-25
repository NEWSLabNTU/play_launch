- **Changed:** `interception.locks` is enabled on aarch64 (#223). It was
  refused everywhere but x86_64, although the library already forwards the
  condition-wait calls at aarch64's one symbol version (GLIBC_2.17, checked
  against glibc 2.35's and 2.39's aarch64 abilists) and reads no pthread
  internals. On another architecture the library no longer builds, instead of
  building with no version to ask for. The graph page test skips when the
  browser it finds does not run, such as Ubuntu's `chromium-browser` stub.
