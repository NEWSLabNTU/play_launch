"""The released front end: a payload downloaded on first use (fetch.py)."""

import hashlib
import http.server
import io
import json
import sys
import tarfile
import threading
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "python"))

from play_launch import __version__, cli, fetch, payload  # noqa: E402

ARCH = payload.machine()


def make_archive(path: Path, distro: str, version: str = __version__, arch: str = ARCH, extra=None):
    """A payload archive as scripts/pack_payload.sh writes it."""
    meta = {"version": version, "distro": distro, "arch": arch, "describe": "test"}
    with tarfile.open(path, "w:xz") as tar:

        def add(name, data: bytes, mode=0o644):
            info = tarfile.TarInfo(name)
            info.size = len(data)
            info.mode = mode
            tar.addfile(info, io.BytesIO(data))

        add("./bin/play_launch", b"#!/bin/sh\necho payload\n", 0o755)
        add("./share/ament_index/resource_index/packages/play_launch_container", b"")
        add("./payload.json", json.dumps(meta).encode())
        for member, data in extra or []:
            add(member, data)
    return path


def entry(path: Path, url: str) -> dict:
    data = path.read_bytes()
    return {"url": url, "size": len(data), "sha256": hashlib.sha256(data).hexdigest()}


@pytest.fixture
def server(tmp_path):
    """Serve tmp_path/www over HTTP on localhost."""
    root = tmp_path / "www"
    root.mkdir()

    class Handler(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *a, **k):
            super().__init__(*a, directory=str(root), **k)

        def log_message(self, *a):
            pass

    httpd = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    yield root, f"http://127.0.0.1:{httpd.server_address[1]}"
    httpd.shutdown()


@pytest.fixture
def front_end(tmp_path, monkeypatch):
    """A released front end: a manifest and no payload inside."""
    pkg = tmp_path / "pkg"
    pkg.mkdir()
    monkeypatch.setattr(payload, "package_dir", lambda: pkg)
    monkeypatch.setenv("PLAY_LAUNCH_HOME", str(tmp_path / "home"))
    monkeypatch.delenv("PLAY_LAUNCH_ROS_DISTRO", raising=False)
    monkeypatch.delenv(fetch.NO_DOWNLOAD_VAR, raising=False)
    monkeypatch.setenv("ROS_DISTRO", "humble")

    def write(artefacts):
        (pkg / "manifest.json").write_text(
            json.dumps({"version": __version__, "artefacts": artefacts})
        )

    return pkg, write


def test_first_use_downloads_checks_and_installs(server, front_end, tmp_path):
    root, base = server
    _, write = front_end
    arc = make_archive(root / f"play_launch-{__version__}-humble-{ARCH}.tar.xz", "humble")
    write({"humble": {ARCH: entry(arc, f"{base}/{arc.name}")}})

    sel = payload.select()
    assert not sel.present and sel.artefact
    exe = cli._find_binary("play_launch")
    assert exe == str(tmp_path / "home" / __version__ / f"humble-{ARCH}" / "bin" / "play_launch")
    assert Path(exe).read_text().endswith("echo payload\n")
    assert payload.downloaded() == ["humble"]
    # The archive is not kept, and nothing half-unpacked is left behind.
    assert sorted(p.name for p in (tmp_path / "home" / __version__).iterdir()) == [
        ".downloads",
        f"humble-{ARCH}",
    ]
    assert list((tmp_path / "home" / __version__ / ".downloads").iterdir()) == []


def test_a_wrong_hash_installs_nothing(server, front_end, tmp_path):
    root, base = server
    _, write = front_end
    arc = make_archive(root / "a.tar.xz", "humble")
    bad = entry(arc, f"{base}/a.tar.xz") | {"sha256": "0" * 64}
    write({"humble": {ARCH: bad}})
    with pytest.raises(fetch.FetchError, match="sha256"):
        cli._find_binary("play_launch")
    assert payload.downloaded() == []


def test_a_wrong_size_installs_nothing(server, front_end):
    root, base = server
    _, write = front_end
    arc = make_archive(root / "a.tar.xz", "humble")
    write({"humble": {ARCH: entry(arc, f"{base}/a.tar.xz") | {"size": 10}}})
    with pytest.raises(fetch.FetchError, match="bytes"):
        cli._find_binary("play_launch")


def test_a_missing_file_names_the_offline_install(server, front_end):
    _, base = server
    _, write = front_end
    write({"humble": {ARCH: {"url": f"{base}/gone.tar.xz", "size": 1, "sha256": "0" * 64}}})
    with pytest.raises(fetch.FetchError) as e:
        cli._find_binary("play_launch")
    assert "404" in str(e.value) and "install --from" in str(e.value)


def test_no_download_when_turned_off(server, front_end, monkeypatch):
    root, base = server
    _, write = front_end
    arc = make_archive(root / "a.tar.xz", "humble")
    write({"humble": {ARCH: entry(arc, f"{base}/a.tar.xz")}})
    monkeypatch.setenv(fetch.NO_DOWNLOAD_VAR, "1")
    with pytest.raises(fetch.FetchError, match="play_launch install"):
        cli._find_binary("play_launch")


def test_an_archive_for_another_distro_is_refused(server, front_end):
    root, base = server
    _, write = front_end
    arc = make_archive(root / "a.tar.xz", "jazzy")
    write({"humble": {ARCH: entry(arc, f"{base}/a.tar.xz")}})
    with pytest.raises(fetch.FetchError, match="jazzy"):
        cli._find_binary("play_launch")
    assert payload.downloaded() == []


def test_an_archive_of_another_version_is_refused(tmp_path, front_end):
    _, write = front_end
    write({})
    arc = make_archive(tmp_path / "a.tar.xz", "humble", version="0.0.1")
    assert cli.install_main(["--from", str(arc)]) == 1
    assert payload.downloaded() == []


def test_a_member_outside_the_payload_is_refused(tmp_path, front_end):
    _, write = front_end
    write({})
    arc = make_archive(tmp_path / "a.tar.xz", "humble", extra=[("../escape", b"x")])
    assert cli.install_main(["--from", str(arc)]) == 1
    assert not (tmp_path / "home" / __version__ / "escape").exists()
    assert payload.downloaded() == []


def test_install_from_a_file_needs_no_network(tmp_path, front_end):
    _, write = front_end
    write({"humble": {ARCH: {"url": "http://127.0.0.1:9/none", "size": 1, "sha256": "0" * 64}}})
    arc = make_archive(tmp_path / f"play_launch-{__version__}-humble-{ARCH}.tar.xz", "humble")
    assert cli.install_main(["--from", str(arc)]) == 0
    assert payload.select().present
    assert cli._find_binary("play_launch").endswith(f"humble-{ARCH}/bin/play_launch")


def test_install_replaces_an_existing_payload(tmp_path, front_end):
    _, write = front_end
    write({})
    arc = make_archive(tmp_path / "a.tar.xz", "humble")
    assert cli.install_main(["--from", str(arc)]) == 0
    stale = payload.install_dir("humble") / "bin" / "stale"
    stale.write_text("")
    assert cli.install_main(["--from", str(arc)]) == 0
    assert not stale.exists()


def test_version_before_install_downloads_nothing(server, front_end, capsys):
    root, base = server
    _, write = front_end
    arc = make_archive(root / "a.tar.xz", "humble")
    write({"humble": {ARCH: entry(arc, f"{base}/a.tar.xz")}})
    assert cli.version_without_payload()
    assert "front end" in capsys.readouterr().out
    assert payload.downloaded() == []


def test_a_distro_the_release_lacks_names_what_it_serves(front_end, monkeypatch):
    _, write = front_end
    write({"jazzy": {ARCH: {"url": "x", "size": 1, "sha256": "0" * 64}}})
    monkeypatch.setenv("ROS_DISTRO", "humble")
    with pytest.raises(payload.PayloadError, match="serves jazzy"):
        payload.select()
