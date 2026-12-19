"""Pick the ROS distribution payload to run, and say where it is.

The binaries link one ROS distribution's libraries (rcl, rclcpp, message
typesupport), so each distribution has its own PAYLOAD: ``bin``, ``lib`` and
``share`` built against it. A released ``play_launch`` from PyPI is a small
front end that carries no payload. Its ``manifest.json`` names one payload
archive per (distribution, CPU) on the GitHub release, with its size and
sha256, and the front end downloads the one this host needs on first use
(``fetch.py``; ``play_launch install`` does it ahead of time) into

    $PLAY_LAUNCH_HOME/<version>/<distro>-<arch>/   (default ~/.local/share/play_launch)

A wheel built locally (``just build``) still carries its payload inside, under
``play_launch/dist/<distro>/``, and that copy wins.

Which distribution (phase 92):

1. ``PLAY_LAUNCH_ROS_DISTRO``, an override for tests and unusual setups;
2. ``ROS_DISTRO``, set by sourcing any ROS setup file;
3. the only ``/opt/ros/<d>`` present that this play_launch serves;
4. otherwise an error naming what it serves, what was found, and the fix.

Run ``python3 -m play_launch.payload`` to see what is served and installed
and which payload this shell would get.
"""

from __future__ import annotations

import json
import os
import platform
import sys
from dataclasses import dataclass
from pathlib import Path

from play_launch import __version__

# The Python each distribution's own Python packages use. play_launch's
# Python parser (`--parser python`) and analyzer run in the interpreter this
# front end is installed in, and they import that distribution's `launch`.
DISTRO_PYTHON = {
    "humble": "3.10",
    "jazzy": "3.12",
    "kilted": "3.12",
    "lyrical": "3.14",
    "rolling": "3.14",
}

OVERRIDE_VAR = "PLAY_LAUNCH_ROS_DISTRO"
HOME_VAR = "PLAY_LAUNCH_HOME"


class PayloadError(RuntimeError):
    """No payload can serve the environment."""


@dataclass(frozen=True)
class Payload:
    distro: str
    prefix: Path
    reason: str
    # The manifest entry to download it from, when it is not installed yet.
    artefact: dict | None = None

    @property
    def bin_dir(self) -> Path:
        return self.prefix / "bin"

    @property
    def lib_dir(self) -> Path:
        return self.prefix / "lib"

    @property
    def present(self) -> bool:
        return (self.bin_dir / "play_launch").exists()


def package_dir() -> Path:
    return Path(__file__).resolve().parent


def machine() -> str:
    m = platform.machine()
    return {"amd64": "x86_64", "arm64": "aarch64"}.get(m, m)


def home(env: dict[str, str] | None = None) -> Path:
    """Where downloaded payloads live."""
    env = os.environ if env is None else env
    if env.get(HOME_VAR):
        return Path(env[HOME_VAR])
    data = env.get("XDG_DATA_HOME") or str(Path.home() / ".local" / "share")
    return Path(data) / "play_launch"


def install_dir(distro: str, env: dict[str, str] | None = None, version: str = __version__) -> Path:
    return home(env) / version / f"{distro}-{machine()}"


def manifest(pkg_dir: Path | None = None) -> dict | None:
    """The release manifest, or None in a local build."""
    path = (pkg_dir or package_dir()) / "manifest.json"
    if not path.is_file():
        return None
    return json.loads(path.read_text())


def artefacts(man: dict | None) -> dict[str, dict]:
    """distro -> this CPU's archive entry, from the manifest."""
    if not man:
        return {}
    arch = machine()
    out = {}
    for distro, by_arch in (man.get("artefacts") or {}).items():
        if arch in by_arch:
            out[distro] = by_arch[arch]
    return out


def carried(pkg_dir: Path | None = None) -> list[str]:
    """Distributions the package carries a payload for inside it, sorted."""
    root = (pkg_dir or package_dir()) / "dist"
    if not root.is_dir():
        return []
    return sorted(d.name for d in root.iterdir() if (d / "bin" / "play_launch").exists())


def downloaded(env: dict[str, str] | None = None) -> list[str]:
    """Distributions whose payload for this version and CPU is installed, sorted."""
    root = home(env) / __version__
    suffix = f"-{machine()}"
    if not root.is_dir():
        return []
    return sorted(
        d.name.removesuffix(suffix)
        for d in root.iterdir()
        if d.name.endswith(suffix) and (d / "bin" / "play_launch").exists()
    )


def installed(opt_ros: Path = Path("/opt/ros")) -> list[str]:
    """Distributions installed under /opt/ros, sorted."""
    if not opt_ros.is_dir():
        return []
    return sorted(d.name for d in opt_ros.iterdir() if (d / "setup.bash").exists())


def _not_served(distro: str, source: str, have: list[str]) -> PayloadError:
    msg = f"{source} is '{distro}', but this play_launch serves {_list(have)}."
    if distro not in DISTRO_PYTHON:
        msg += f"\n  play_launch does not build for '{distro}'."
    elif have and not any(DISTRO_PYTHON.get(d) == DISTRO_PYTHON[distro] for d in have):
        msg += f"\n  ROS {distro} uses Python {DISTRO_PYTHON[distro]}."
    else:
        msg += f"\n  No {distro} build for {machine()} in this release."
    return PayloadError(msg)


def _list(items: list[str]) -> str:
    return ", ".join(items) if items else "no payload"


def select(
    env: dict[str, str] | None = None,
    pkg_dir: Path | None = None,
    opt_ros: Path = Path("/opt/ros"),
) -> Payload:
    """The payload to run (installed or not yet), or PayloadError saying why there is none."""
    env = os.environ if env is None else env
    pkg = pkg_dir or package_dir()
    inside = carried(pkg)
    remote = artefacts(manifest(pkg))
    have = sorted(set(inside) | set(remote) | set(downloaded(env)))

    def make(distro: str, reason: str) -> Payload:
        if distro in inside:
            return Payload(distro, pkg / "dist" / distro, reason)
        return Payload(distro, install_dir(distro, env), reason, remote.get(distro))

    for var in (OVERRIDE_VAR, "ROS_DISTRO"):
        distro = env.get(var, "").strip()
        if distro:
            if distro not in have:
                raise _not_served(distro, var, have)
            return make(distro, f"{var}={distro}")

    found = installed(opt_ros)
    usable = [d for d in found if d in have]
    if len(usable) == 1:
        return make(usable[0], f"the only distribution under {opt_ros} this play_launch serves")
    if not usable:
        detail = f"found under {opt_ros}: {_list(found)}"
    else:
        detail = f"several under {opt_ros} it serves: {_list(usable)}"
    hint = usable[0] if usable else (have[0] if have else "<distro>")
    raise PayloadError(
        f"No ROS distribution selected. This play_launch serves {_list(have)}; {detail}.\n"
        f"  Source one first: source /opt/ros/{hint}/setup.bash"
        f" (or set {OVERRIDE_VAR})."
    )


def report() -> str:
    """What this play_launch serves and has installed, and which payload this shell gets."""
    lines = [
        f"version:    {__version__}",
        f"package:    {package_dir()}",
        f"python:     {sys.version_info.major}.{sys.version_info.minor}",
        f"cpu:        {machine()}",
        f"carries:    {_list(carried())}",
        f"downloads:  {_list(sorted(artefacts(manifest())))}",
        f"installed:  {_list(downloaded())} (in {home() / __version__})",
        f"/opt/ros:   {_list(installed())}",
    ]
    try:
        p = select()
        state = "" if p.present else " (not installed yet: `play_launch install`)"
        lines.append(f"selected:   {p.distro} ({p.reason}){state}")
        lines.append(f"binary:     {p.bin_dir / 'play_launch'}")
    except PayloadError as e:
        lines.append(f"selected:   none\n{e}")
    return "\n".join(lines)


if __name__ == "__main__":
    print(report())
