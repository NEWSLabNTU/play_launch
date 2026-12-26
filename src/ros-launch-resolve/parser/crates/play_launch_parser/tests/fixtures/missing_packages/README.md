# missing_packages

`--missing-packages collect` (play_launch #386). `prefix/` is an ament prefix
that registers one package, `mp_present`; every `mp_missing_*` package is
not installed. The tests point `AMENT_PREFIX_PATH` at `prefix/`.

- `parent.launch.xml`: an include of a missing package's launch file (with an
  argument that locates another), a missing package in a parameter file path,
  a missing package inside an `if=` that is false (never evaluated, so not
  reported), a present package whose launch file locates one more missing
  package, and a node whose own `pkg` is not installed (not a package lookup).
- `all_present.launch.xml`: every package installed.
- `parent.launch.yaml`, `parent.launch.py`: the YAML and Python frontends.
- `find_package_share.launch.py`: `FindPackageShare` only, so its default-mode
  error is the parser's own whatever is importable.
- `default_mode_untouched.launch.py`: fails if collect mode's changes to
  `ament_index_python` are still in place in the default mode.
