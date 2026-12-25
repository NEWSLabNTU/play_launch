#!/usr/bin/env bash
# Fetch the ROS 2 apt repository key into the keyring apt's sources name, and
# refuse a download that is not that key.
#
# A plain `curl -sSL` passes an HTTP error page or a truncated body through
# silently, and the failure then surfaces later as `NO_PUBKEY F42ED6FBAB17C654`
# at `apt-get update`, which reads like an expired key (nightly 2026-12-24).
# So: fail on HTTP errors, retry, and check the fingerprint before apt sees
# the file. Needs curl and gpg (package gnupg).
set -euo pipefail

KEYRING=${1:-/usr/share/keyrings/ros-archive-keyring.gpg}
URL=https://raw.githubusercontent.com/ros/rosdistro/master/ros.key
FPR=C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654

curl --proto '=https' --tlsv1.2 -fsSL --retry 5 --retry-all-errors "$URL" -o "$KEYRING"
if ! gpg --show-keys --with-colons "$KEYRING" 2>/dev/null | grep -q "^fpr:*${FPR}:"; then
  echo "error: $URL did not give the ROS 2 key $FPR; got:" >&2
  head -c 300 "$KEYRING" >&2 || true
  echo >&2
  exit 1
fi
echo "ROS 2 key $FPR in $KEYRING"
