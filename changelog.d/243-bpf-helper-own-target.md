- **Fixed:** `just build-bpf-helper` could install a CPU-watch helper that
  embedded another checkout's BPF program (#243). A worktree under the
  repository shares the colcon target directory, and cargo judged this
  checkout's `watch.bpf.c` by its age against a build script the worktree
  had run. On host 118 that left a refused program that looked like a
  kernel or capability failure (#235). The helper now builds in its own
  `src/play_launch_bpf_helper/target`. It carries its source's hash
  (`play_launch_bpf_helper --source-hash`), and the recipe, CI and a unit
  test refuse a helper whose hash differs from the checkout's
  `watch.bpf.c`.
