- **Changed:** changelog entries are written as fragments in
  `changelog.d/` and folded into this file by `just changelog` when a
  release is cut, so open pull requests no longer conflict on the
  Unreleased section; `just check` fails a branch that writes there.
