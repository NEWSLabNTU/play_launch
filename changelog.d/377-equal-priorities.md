- **Fixed:** nodes of equal priority on one set of several CPUs have a response time together or
  not at all (#377). Where one of them could not keep up, `check --explain` still gave a time
  for the others, and a run could take longer than that.
