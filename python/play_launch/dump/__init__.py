"""dump_launch - Records ROS2 launch execution to JSON."""

import argparse
import json
import os
from collections import OrderedDict
from typing import List, Text, Tuple

from ament_index_python.packages import PackageNotFoundError
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from ros2launch.api import MultipleLaunchFilesError, get_share_file_path_from_package

from .inspector import LaunchInspector

# The record shape this package emits. The Rust side reads it through PyO3
# immediately after importing this module and refuses to run an install older
# than it requires (`ros/launch_dump.rs::MIN_DUMP_FORMAT_VERSION`).
#
# Why a version rather than letting the parse fail: a stale install shadowing
# the current source on PYTHONPATH is the single most common way `--parser
# python` breaks, and every symptom of it is unrecognisable at the point it
# surfaces. Version 1 emitted container records carrying only `name` and
# `namespace`, so the Rust loader reported `missing field 'executable' at line
# 6 column 9` — true, and useless. An older install still omits
# `ScopeOrigin.path`, which produces no error at all, just a silently degraded
# model (see `ensure_python_scope_paths`).
#
# Bump this whenever the record shape gains a field the Rust side requires,
# and raise the Rust minimum in the same commit.
#
#   1 — pre-Phase-40.1: no `ScopeOrigin.path`; container records lacked
#       `executable`/`package`/`cmd`. Implied by the constant's ABSENCE, since
#       no such install defines it.
#   2 — full container records, scope paths.
#   3 — process records carry `env_unset`, `launch_prefix` and `cwd` (#0085,
#       #0087). A version-2 install omits them, which is no error at all: an
#       unset or a prefix silently does not reach the process.
#   4 — process records carry `sigterm_timeout`, `sigkill_timeout` and
#       `shutdown_on_exit_codes` (#0084, #0090). A version-3 install omits
#       them: a declared timeout and an `on_exit` function's shutdown would
#       be dropped, silently.
#   5 — current: process records carry `output` (#0112). A version-4
#       install omits it: a node declared `output='screen'` would print only
#       its stderr, silently.
DUMP_FORMAT_VERSION = 5


def main() -> int:
    """Entry point for dump_launch command."""
    parser = argparse.ArgumentParser()
    parser.add_argument("package_name")
    parser.add_argument("launch_file_name", nargs="?")
    parser.add_argument("launch_arguments", nargs="*")
    parser.add_argument("--debug", action="store_true")
    parser.add_argument("-o", "--output", default="record.json")
    args = parser.parse_args()

    launch_arguments = []
    if os.path.isfile(args.package_name):
        launch_path = args.package_name
        if args.launch_file_name is not None:
            # Since in single file mode, the "launch file" argument is
            # actually part of the launch arguments, if set.
            launch_arguments.append(args.launch_file_name)
    else:
        try:
            launch_path = get_share_file_path_from_package(
                package_name=args.package_name, file_name=args.launch_file_name
            )
        except PackageNotFoundError as exc:
            raise RuntimeError(f"Package '{args.package_name}' not found: {exc}") from exc
        except (FileNotFoundError, MultipleLaunchFilesError) as exc:
            raise RuntimeError(str(exc)) from exc

    launch_arguments.extend(args.launch_arguments)

    output_file = args.output

    # argv should be empty - launch_arguments are passed separately to IncludeLaunchDescription
    inspector = LaunchInspector(argv=[], noninteractive=True, debug=args.debug)

    parsed_args = parse_launch_arguments(launch_arguments)
    launch_description = LaunchDescription(
        [
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(launch_path),
                launch_arguments=parsed_args,
            )
        ]
    )
    inspector.include_launch_description(launch_description)

    # launch's `SetEnvironmentVariable`/`UnsetEnvironmentVariable` write
    # `os.environ` itself, and this module runs inside play_launch's process
    # (PyO3): left as they are, a launch file's top-level `<unset_env>` or
    # `<set_env>` would reach EVERY process play_launch then starts, those
    # declared before it too (#0085). What each process gets is in its record.
    saved_environ = dict(os.environ)
    try:
        # `ExecuteLocal` replaces every action's `output` with
        # `OVERRIDE_LAUNCH_PROCESS_OUTPUT` when it is constructed (#0112).
        # The record keeps what the launch file declared, as the Rust parser
        # does; play_launch applies the override when it runs the processes.
        os.environ.pop("OVERRIDE_LAUNCH_PROCESS_OUTPUT", None)
        inspector.run(shutdown_when_idle=True)
        dump = inspector.dump()
    finally:
        os.environ.clear()
        os.environ.update(saved_environ)

    with open(output_file, "w") as fp:
        json.dump(dump, fp, sort_keys=True, indent=4)

    return 0


def parse_launch_arguments(launch_arguments: list[str]) -> list[tuple[str, str]]:
    """Parse the given launch arguments from the command line, into list of tuples for launch."""
    parsed_launch_arguments = OrderedDict()  # type: ignore
    for argument in launch_arguments:
        count = argument.count(":=")
        if count == 0 or argument.startswith(":=") or (count == 1 and argument.endswith(":=")):
            raise RuntimeError(
                f"malformed launch argument '{argument}', expected format '<name>:=<value>'"
            )
        name, value = argument.split(":=", maxsplit=1)
        parsed_launch_arguments[name] = value  # last one wins is intentional
    return parsed_launch_arguments.items()


__all__ = ["LaunchInspector", "main", "parse_launch_arguments"]
