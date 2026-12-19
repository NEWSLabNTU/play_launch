"""CLI entry point that dispatches to Rust binary."""

import os
import shutil
import signal
import subprocess
import sys
from pathlib import Path


def _is_self(path: str) -> bool:
    """Whether `path` is the script running now (the console entry point)."""
    try:
        return os.path.samefile(path, sys.argv[0])
    except OSError:
        return False


def _find_binary(name: str) -> str:
    """Find bundled binary with fallback to PATH.

    Resolution order:
    1. The payload for the selected ROS distribution (``payload.py``): the
       one inside a locally built wheel, else the downloaded one, which a
       released front end downloads here on first use (``fetch.py``). A
       play_launch that serves payloads but none for this environment is an
       error, never a fall-through to whatever ``play_launch`` is on PATH.
    2. ROS2 install paths (colcon build)
    3. PATH search (fallback)
    """
    # Imported here, not at module level: the package's __init__ imports this
    # module, and `python -m play_launch.payload` would otherwise find the
    # payload module already loaded and warn.
    from play_launch import fetch, payload

    # 1. The payload (pip install)
    if payload.carried() or payload.manifest() or payload.downloaded():
        selected = payload.select()
        fetch.ensure(selected)
        bundled = selected.bin_dir / name
        if bundled.exists() and os.access(bundled, os.X_OK):
            return str(bundled)
        raise FileNotFoundError(f"{name} is missing from the payload: {bundled}")

    # 2. Check ROS2 install locations (colcon build)
    ros2_paths = [
        Path("/opt/ros/humble/lib/play_launch") / name,
        Path("/usr/lib/play_launch") / name,
        Path("install/play_launch/lib/play_launch") / name,
    ]
    for ros2_path in ros2_paths:
        if ros2_path.exists() and os.access(ros2_path, os.X_OK):
            return str(ros2_path)

    # 3. Fall back to PATH, skipping this wrapper's own entry point: the
    # console script is also called `play_launch`, and exec'ing it re-enters
    # here until the environment overflows ("Argument list too long").
    path_binary = shutil.which(name)
    if path_binary and not _is_self(path_binary):
        return path_binary

    raise FileNotFoundError(
        f"{name} not found. Ensure play_launch is properly installed.\n"
        f"Checked locations:\n"
        f"  - {Path(__file__).parent / 'dist' / '<distro>' / 'bin' / name}\n"
        f"  - /opt/ros/humble/lib/play_launch/{name}\n"
        f"  - /usr/lib/play_launch/{name}\n"
        f"  - install/play_launch/lib/play_launch/{name}\n"
        f"  - PATH"
    )


def payload_env(binary: str) -> dict[str, str]:
    """The environment to run a bundled binary in.

    The payload's ``lib`` goes on LD_LIBRARY_PATH and its prefix on
    AMENT_PREFIX_PATH. Both reach the nodes play_launch spawns, and both have
    to: the container is found through the ament index, and rosidl finds
    play_launch_msgs' typesupport libraries through LD_LIBRARY_PATH in a
    process (the container) that play_launch did not link. An RPATH on our
    own binaries cannot serve either lookup.
    """
    env = os.environ.copy()
    prefix = Path(binary).resolve().parent.parent
    if not (prefix / "share" / "ament_index").is_dir():
        return env  # not a wheel payload (colcon install or PATH)
    lib_dir = str(prefix / "lib")
    ld_path = env.get("LD_LIBRARY_PATH", "")
    env["LD_LIBRARY_PATH"] = f"{lib_dir}:{ld_path}" if ld_path else lib_dir
    ament_path = env.get("AMENT_PREFIX_PATH", "")
    env["AMENT_PREFIX_PATH"] = f"{prefix}:{ament_path}" if ament_path else str(prefix)
    return env


INSTALL_USAGE = """usage: play_launch install [--distro <d>] [--from <archive>]

Install the payload, the binaries built for one ROS distribution, for this
play_launch version. Without --from it is downloaded from the GitHub release
and checked against the size and sha256 this play_launch was released with;
any other command does the same on first use. --from installs an archive
already on disk (play_launch-<version>-<distro>-<arch>.tar.xz from the
release), for a host with no network. --distro overrides the distribution
otherwise chosen as for any command (PLAY_LAUNCH_ROS_DISTRO, ROS_DISTRO, the
only one under /opt/ros). Payloads go to $PLAY_LAUNCH_HOME (default
~/.local/share/play_launch)."""


def install_main(args: list[str]) -> int:
    """`play_launch install`: handled here, before any payload exists."""
    from play_launch import fetch, payload

    distro = None
    from_file = None
    it = iter(args)
    for a in it:
        if a in ("-h", "--help"):
            print(INSTALL_USAGE)
            return 0
        if a == "--distro":
            distro = next(it, None)
        elif a == "--from":
            from_file = next(it, None)
        else:
            print(f"Error: unknown argument {a!r}\n\n{INSTALL_USAGE}", file=sys.stderr)
            return 2
        if (a == "--distro" and not distro) or (a == "--from" and not from_file):
            print(f"Error: {a} needs a value", file=sys.stderr)
            return 2
    env = dict(os.environ)
    if distro:
        env[payload.OVERRIDE_VAR] = distro
    try:
        if from_file and distro is None:
            # Name the distribution after the archive when nothing else does.
            meta = Path(from_file).name.removesuffix(".tar.xz").split("-")
            if len(meta) >= 4 and not (env.get(payload.OVERRIDE_VAR) or env.get("ROS_DISTRO")):
                env[payload.OVERRIDE_VAR] = meta[-2]
        try:
            selected = payload.select(env)
        except payload.PayloadError:
            if not from_file:
                raise
            # An archive for a distribution the manifest does not name (a
            # local build) still installs where that distribution is looked for.
            d = env.get(payload.OVERRIDE_VAR) or env.get("ROS_DISTRO", "").strip()
            if not d:
                raise
            selected = payload.Payload(d, payload.install_dir(d, env), "--from")
        if selected.prefix.parent == payload.package_dir() / "dist":
            print(f"{selected.distro}: this build carries its payload ({selected.prefix})")
            return 0
        fetch.install(selected, Path(from_file) if from_file else None)
    except (payload.PayloadError, fetch.FetchError) as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1
    return 0


def version_without_payload() -> bool:
    """`--version` before a payload is installed: say so, download nothing."""
    from play_launch import __version__, payload

    try:
        selected = payload.select()
    except payload.PayloadError:
        selected = None
    if selected is None or selected.present:
        return False  # run it, or report why there is none, as any command does
    print(
        f"play_launch {__version__} (front end; the {selected.distro} payload"
        " is not installed: run `play_launch install`)"
    )
    return True


def main():
    """Main entry point - delegates to Rust binary."""
    from play_launch.fetch import FetchError
    from play_launch.payload import PayloadError

    if sys.argv[1:2] == ["install"]:
        sys.exit(install_main(sys.argv[2:]))
    if sys.argv[1:] in (["--version"], ["-V"]) and version_without_payload():
        sys.exit(0)

    try:
        binary = _find_binary("play_launch")
    except (FileNotFoundError, PayloadError, FetchError) as e:
        print(f"Error: {e}", file=sys.stderr)
        sys.exit(1)
    env = payload_env(binary)

    # Pass through all arguments.
    #
    # Ctrl-C delivers SIGINT to the whole foreground process group: the Rust
    # binary receives it directly and runs its staged shutdown (SIGINT, then
    # SIGTERM, then SIGKILL on repeat). This wrapper's only job is to keep
    # waiting for it -- subprocess.run() instead raises KeyboardInterrupt out
    # of the wait, dumping a Python traceback over the launcher's own shutdown
    # messages. Loop so a second or third Ctrl-C (force-terminate) is equally
    # quiet.
    #
    # But group delivery is a terminal behaviour, not a general one. Under
    # `systemd`, `KillMode=mixed` -- the default for a simple service -- signals
    # only the MainPID, which is THIS wrapper, not the binary it spawned. With
    # nothing forwarding, the Rust binary never learns it should shut down: the
    # unit sits until TimeoutStopSec, gets SIGKILLed, and ends in `failed`.
    # Measured on an aarch64 robot: every `systemctl --user stop` took the full
    # 90 s and the nodes were killed rather than asked to exit, which for a
    # vehicle means skipping the shutdown path that stops its motors.
    #
    # So forward explicitly instead of relying on the group. Forwarding is
    # idempotent with group delivery -- in a terminal the binary gets the signal
    # twice, and its staged shutdown already treats a repeat as
    # "force-terminate", which is what a second Ctrl-C means anyway.
    proc = subprocess.Popen([binary] + sys.argv[1:], env=env)

    def _forward(signum, _frame):
        try:
            proc.send_signal(signum)
        except (ProcessLookupError, OSError):
            pass  # already gone; nothing to forward to

    previous = {}
    for _sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        try:
            previous[_sig] = signal.signal(_sig, _forward)
        except (ValueError, OSError):
            pass  # not the main thread, or the platform lacks it

    try:
        while True:
            try:
                rc = proc.wait()
                break
            except KeyboardInterrupt:
                continue
    finally:
        for _sig, _handler in previous.items():
            try:
                signal.signal(_sig, _handler)
            except (ValueError, OSError):
                pass
    # A child killed by signal N reports -N; map it to the conventional
    # 128+N shell exit status rather than passing a negative to sys.exit().
    sys.exit(128 - rc if rc < 0 else rc)


if __name__ == "__main__":
    main()
