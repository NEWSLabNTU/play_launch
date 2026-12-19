"""Download a payload archive, check it, and install it.

An archive is a ``.tar.xz`` of one distribution's ``bin``, ``lib`` and
``share`` (``scripts/pack_payload.sh``). It is checked against the manifest's
size and sha256 before anything is unpacked, unpacked into a scratch directory
beside its destination, and renamed into place, so a payload directory either
is complete or does not exist: an interrupted download leaves a ``.part``
file, never half a payload.
"""

from __future__ import annotations

import hashlib
import json
import os
import shutil
import sys
import tarfile
import tempfile
import urllib.error
import urllib.request
from pathlib import Path

from play_launch import payload

CHUNK = 1 << 20
NO_DOWNLOAD_VAR = "PLAY_LAUNCH_NO_DOWNLOAD"


class FetchError(RuntimeError):
    """A download, check or unpack that failed."""


def _mb(n: int) -> str:
    return f"{n / 1e6:.1f} MB"


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(CHUNK), b""):
            h.update(chunk)
    return h.hexdigest()


def download(art: dict, dest_dir: Path, quiet: bool = False) -> Path:
    """Download ``art`` (url, size, sha256) into ``dest_dir`` and check it.

    A cut connection is resumed where it ended (an HTTP Range request), at
    most three times. A file of the wrong size or hash is removed.
    """
    url, size, want = art["url"], int(art["size"]), art["sha256"]
    dest_dir.mkdir(parents=True, exist_ok=True)
    final = dest_dir / url.rsplit("/", 1)[-1]
    part = final.with_name(final.name + ".part")
    got = 0
    tries = 0
    if not quiet:
        print(f"play_launch: downloading {url} ({_mb(size)})", file=sys.stderr)
    with open(part, "wb") as out:
        while True:
            req = urllib.request.Request(url, headers={"User-Agent": "play_launch"})
            if got:
                req.add_header("Range", f"bytes={got}-")
            try:
                with urllib.request.urlopen(req, timeout=60) as resp:
                    if got and resp.status != 206:
                        raise FetchError(f"{url} does not resume (HTTP {resp.status})")
                    while chunk := resp.read(CHUNK):
                        out.write(chunk)
                        got += len(chunk)
            except urllib.error.HTTPError as e:
                part.unlink(missing_ok=True)
                raise FetchError(f"cannot download {url}: {e}") from e
            except (urllib.error.URLError, TimeoutError, OSError) as e:
                if tries >= 3:
                    part.unlink(missing_ok=True)
                    raise FetchError(f"cannot download {url}: {e}") from e
            if got >= size or tries >= 3:
                break
            tries += 1
    if got != size:
        part.unlink(missing_ok=True)
        raise FetchError(f"{url}: got {got} bytes, the release says {size}")
    if (have := sha256(part)) != want:
        part.unlink(missing_ok=True)
        raise FetchError(f"{url}: sha256 {have}, the release says {want}")
    part.replace(final)
    return final


def _safe_members(tar: tarfile.TarFile, root: Path):
    """Refuse a member that would land outside ``root`` or is a device."""
    for m in tar.getmembers():
        target = (root / m.name).resolve()
        if root not in target.parents and target != root:
            raise FetchError(f"archive member escapes the payload: {m.name}")
        if m.isdev():
            raise FetchError(f"archive member is a device: {m.name}")
        if m.islnk() or m.issym():
            link = (target.parent / m.linkname).resolve()
            if root not in link.parents:
                raise FetchError(f"archive link escapes the payload: {m.name} -> {m.linkname}")
        yield m


def unpack(archive: Path, dest: Path, distro: str) -> None:
    """Unpack ``archive`` to ``dest`` (replacing it), checking it is ``distro``'s payload."""
    dest.parent.mkdir(parents=True, exist_ok=True)
    scratch = Path(tempfile.mkdtemp(prefix=".unpack-", dir=dest.parent))
    try:
        root = scratch.resolve()
        with tarfile.open(archive, "r:*") as tar:
            members = list(_safe_members(tar, root))
            if hasattr(tarfile, "data_filter"):
                tar.extractall(root, members=members, filter="fully_trusted")
            else:
                tar.extractall(root, members=members)
        meta_path = root / "payload.json"
        meta = json.loads(meta_path.read_text()) if meta_path.is_file() else {}
        if meta.get("distro") != distro or meta.get("arch") != payload.machine():
            raise FetchError(
                f"{archive.name} is {meta.get('distro')}-{meta.get('arch')},"
                f" not {distro}-{payload.machine()}"
            )
        if meta.get("version") != payload.__version__:
            raise FetchError(
                f"{archive.name} is play_launch {meta.get('version')},"
                f" this front end is {payload.__version__}"
            )
        if not (root / "bin" / "play_launch").is_file():
            raise FetchError(f"{archive.name} holds no bin/play_launch")
        if dest.exists():
            shutil.rmtree(dest)
        root.rename(dest)
    finally:
        shutil.rmtree(scratch, ignore_errors=True)


def install(p: payload.Payload, from_file: Path | None = None, quiet: bool = False) -> None:
    """Install payload ``p`` from the release, or from an archive on disk."""
    if from_file is not None:
        unpack(from_file, p.prefix, p.distro)
    else:
        if not p.artefact:
            raise FetchError(
                f"this play_launch names no download for {p.distro}-{payload.machine()}"
                " (a local build?): install an archive with"
                " `play_launch install --from <play_launch-...tar.xz>`"
            )
        cache = p.prefix.parent / ".downloads"
        archive = download(p.artefact, cache, quiet)
        try:
            unpack(archive, p.prefix, p.distro)
        finally:
            archive.unlink(missing_ok=True)
    if not quiet:
        print(f"play_launch: installed {p.distro} payload in {p.prefix}", file=sys.stderr)


def ensure(p: payload.Payload) -> None:
    """Install ``p`` if it is missing, unless downloads are turned off."""
    if p.present:
        return
    if os.environ.get(NO_DOWNLOAD_VAR):
        raise FetchError(
            f"the {p.distro} payload is not installed in {p.prefix}, and"
            f" {NO_DOWNLOAD_VAR} is set. Run `play_launch install`, or on a host"
            " with no network `play_launch install --from <archive>` with the"
            " archive from the GitHub release."
        )
    try:
        install(p)
    except FetchError as e:
        raise FetchError(
            f"{e}\n  With no network, download play_launch-{payload.__version__}-"
            f"{p.distro}-{payload.machine()}.tar.xz from the GitHub release elsewhere"
            " and run `play_launch install --from <file>`."
        ) from e
