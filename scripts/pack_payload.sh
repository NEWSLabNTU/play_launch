#!/usr/bin/env bash
# Pack one distribution's payload (python/play_launch/dist/<distro>/, from
# scripts/bundle_wheel.sh) into the archive a released play_launch downloads:
#
#   scripts/pack_payload.sh <distro> <outdir>
#
# writes <outdir>/play_launch-<version>-<distro>-<arch>.tar.xz holding bin/,
# lib/, share/ and payload.json ({version, distro, arch, describe}), which
# fetch.py checks before it installs anything. The version is pyproject's.
set -euo pipefail

DISTRO=${1:?usage: pack_payload.sh <distro> <outdir>}
OUT=${2:?usage: pack_payload.sh <distro> <outdir>}
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$REPO_ROOT/python/play_launch/dist/$DISTRO"
[[ -x "$SRC/bin/play_launch" ]] || { echo "Error: no payload in $SRC (run scripts/bundle_wheel.sh)" >&2; exit 1; }

VERSION=$(grep -m1 '^version = ' "$REPO_ROOT/pyproject.toml" | sed 's/.*"\(.*\)".*/\1/')
case "$(uname -m)" in
  x86_64|amd64) ARCH=x86_64 ;;
  aarch64|arm64) ARCH=aarch64 ;;
  *) ARCH=$(uname -m) ;;
esac
DESCRIBE=${PLAY_LAUNCH_GIT_DESCRIBE:-$(git -C "$REPO_ROOT" describe --tags --match 'v*' --always --dirty 2>/dev/null || echo unknown)}

printf '{"version": "%s", "distro": "%s", "arch": "%s", "describe": "%s"}\n' \
  "$VERSION" "$DISTRO" "$ARCH" "$DESCRIBE" > "$SRC/payload.json"
mkdir -p "$OUT"
NAME="play_launch-$VERSION-$DISTRO-$ARCH.tar.xz"
# Sorted, owner-neutral and dated from the commit, so a rebuild of the same
# tree gives the same archive.
MTIME=$(git -C "$REPO_ROOT" log -1 --format=%cI 2>/dev/null || echo 2000-01-01)
XZ_OPT="-6 -T0" tar -C "$SRC" --sort=name --owner=0 --group=0 --numeric-owner \
  --mtime="$MTIME" -cJf "$OUT/$NAME" .
rm -f "$SRC/payload.json"
ls -l "$OUT/$NAME"
