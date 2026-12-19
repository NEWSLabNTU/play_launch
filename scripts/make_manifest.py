#!/usr/bin/env python3
"""Write python/play_launch/manifest.json from the release's payload archives.

    scripts/make_manifest.py <archive-dir> <url-base> [--expect d1,d2,...] [--arch a1,a2]

Each ``play_launch-<version>-<distro>-<arch>.tar.xz`` becomes one entry, with
its URL (``<url-base>/<name>``), size and sha256. Every archive must carry the
version pyproject.toml names, and with ``--expect``/``--arch`` every
(distribution, CPU) pair must be present exactly once, so a release can never
publish a front end that points at an archive the run did not build.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NAME = re.compile(r"play_launch-(?P<version>[^-]+)-(?P<distro>[a-z]+)-(?P<arch>[a-z0-9_]+)\.tar\.xz")


def version() -> str:
    text = (ROOT / "pyproject.toml").read_text()
    return re.search(r'^version = "(.*)"', text, re.M).group(1)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("archives", type=Path)
    ap.add_argument("url_base")
    ap.add_argument("--expect", default="")
    ap.add_argument("--arch", default="")
    ap.add_argument("--out", type=Path, default=ROOT / "python" / "play_launch" / "manifest.json")
    a = ap.parse_args()

    want = version()
    entries: dict[str, dict[str, dict]] = {}
    errors = []
    for path in sorted(a.archives.rglob("play_launch-*.tar.xz")):
        m = NAME.fullmatch(path.name)
        if not m:
            errors.append(f"unexpected archive name {path.name}")
            continue
        if m["version"] != want:
            errors.append(f"{path.name} is version {m['version']}, pyproject says {want}")
            continue
        slot = entries.setdefault(m["distro"], {})
        if m["arch"] in slot:
            errors.append(f"two archives for {m['distro']}-{m['arch']}")
            continue
        data = path.read_bytes()
        slot[m["arch"]] = {
            "url": f"{a.url_base.rstrip('/')}/{path.name}",
            "size": len(data),
            "sha256": hashlib.sha256(data).hexdigest(),
        }
    for d in filter(None, a.expect.split(",")):
        for arch in filter(None, a.arch.split(",")):
            if arch not in entries.get(d, {}):
                errors.append(f"no archive for {d}-{arch}")
    if errors:
        print("\n".join(errors), file=sys.stderr)
        return 1
    a.out.write_text(json.dumps({"version": want, "artefacts": entries}, indent=2) + "\n")
    print(f"wrote {a.out}: {sum(len(v) for v in entries.values())} archives")
    return 0


if __name__ == "__main__":
    sys.exit(main())
