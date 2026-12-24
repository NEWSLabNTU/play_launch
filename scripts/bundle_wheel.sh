#!/usr/bin/env bash
# Bundle colcon install/ artifacts into
# python/play_launch/dist/$ROS_DISTRO/{bin,lib,share} for wheel packaging.
# Single source of truth — called by justfile and CI.
#
# Everything here links one ROS distribution, so it is that distribution's
# PAYLOAD (phase 92): a wheel can carry several, and play_launch/payload.py
# picks one when the tool runs. A local build bundles only the sourced
# distribution, so any other payload left in dist/ is removed first — a stale
# one would ship in the wheel, built from whatever tree last produced it.
set -euo pipefail

# ---------------------------------------------------------------------------
# Artifact manifest: "source_in_install:dest_in_python_play_launch"
# Glob patterns are supported in source paths.
# ---------------------------------------------------------------------------
ARTIFACTS=(
  "play_launch/lib/play_launch/play_launch:bin/"
  "play_launch/lib/play_launch/play_launch_io_helper:bin/"
  "play_launch/lib/play_launch/play_launch_rt_helper:bin/"
  # Built by `just build-bpf-helper` into the same directory.
  "play_launch/lib/play_launch/play_launch_bpf_helper:bin/"
  # Built by `just build-partition-helper`, likewise.
  "play_launch/lib/play_launch/play_launch_partition_helper:bin/"
  "play_launch_msgs/lib/libplay_launch_msgs*.so:lib/"
  "play_launch_container/lib/play_launch_container/component_container:lib/play_launch_container/"
  "play_launch_container/lib/play_launch_container/component_node:lib/play_launch_container/"
  "play_launch_container/lib/libobservable_component_manager.so:lib/"
)

# Directories/files to create (ament index markers, etc.)
MARKERS=(
  "share/ament_index/resource_index/packages/play_launch_container"
)

# ---------------------------------------------------------------------------
# Resolve paths
# ---------------------------------------------------------------------------
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
INSTALL_DIR="$REPO_ROOT/install"
PAYLOADS="$REPO_ROOT/python/play_launch/dist"

# ---------------------------------------------------------------------------
# --clean: remove all bundled artifacts and exit
# ---------------------------------------------------------------------------
# bin/lib/share directly under python/play_launch/ are the pre-phase-92
# layout; removed so they cannot ship beside the payload.
LEGACY=("$REPO_ROOT/python/play_launch/"{bin,lib,share})
if [[ "${1:-}" == "--clean" ]]; then
  rm -rf "$PAYLOADS" "${LEGACY[@]}"
  echo "Cleaned bundled artifacts from python/play_launch/dist"
  exit 0
fi

if [[ -z "${ROS_DISTRO:-}" ]]; then
  echo "Error: ROS_DISTRO is not set. Source the distribution to bundle (/opt/ros/<distro>/setup.bash)." >&2
  exit 1
fi
DEST_ROOT="$PAYLOADS/$ROS_DISTRO"
rm -rf "$PAYLOADS" "${LEGACY[@]}"

# ---------------------------------------------------------------------------
# Verify install/ exists
# ---------------------------------------------------------------------------
if [[ ! -d "$INSTALL_DIR" ]]; then
  echo "Error: $INSTALL_DIR not found. Run 'colcon build --base-paths src' first." >&2
  exit 1
fi

# ---------------------------------------------------------------------------
# Copy artifacts
# ---------------------------------------------------------------------------
copied=0
for entry in "${ARTIFACTS[@]}"; do
  src_pattern="${entry%%:*}"
  dest_rel="${entry##*:}"
  dest_dir="$DEST_ROOT/$dest_rel"

  # Expand globs
  # shellcheck disable=SC2206
  src_files=( $INSTALL_DIR/$src_pattern )

  for src in "${src_files[@]}"; do
    if [[ ! -e "$src" ]]; then
      echo "Error: artifact not found: $src" >&2
      exit 1
    fi
    mkdir -p "$dest_dir"
    cp "$src" "$dest_dir"
    basename_file="$(basename "$src")"
    dest_file="$dest_dir/$basename_file"
    # Make binaries and .so files executable
    if [[ "$dest_rel" == bin/* ]] || [[ "$basename_file" == *.so ]] || [[ ! "$basename_file" == *.* ]]; then
      chmod +x "$dest_file"
    fi
    echo "  $src_pattern -> $dest_rel$basename_file"
    copied=$((copied + 1))
  done
done

# ---------------------------------------------------------------------------
# Copy interception .so (built standalone via `just build-interception`; its
# own cargo workspace, outside colcon, so it is NOT under $INSTALL_DIR).
#
# NOTE: `ros-launch-resolve` is deliberately NOT bundled here. It is a
# developer/integration binary for consumers that resolve launch trees
# without a ROS runtime; `pip install play_launch` is the whole product as
# far as a user is concerned, and `play_launch` carries every verb a user
# needs (resolve, dump, check, plot, contract included). 0.9.0 briefly
# shipped it as a console script to make the then-current docs true; those
# docs were the bug, and both were reverted.
#
# RELEASE ONLY. This script's output goes to PyPI, so a debug artifact must
# never be substituted for a missing release one — a silent fallback would
# ship an unoptimized build to every pip user with nothing in the log to say
# so. Developer-local lookups elsewhere (the justfiles' `resolve_bin`) DO
# fall back to debug, correctly: those run a local build, not an artifact.
# ---------------------------------------------------------------------------
INTERCEPTION_SO="$REPO_ROOT/src/play_launch_interception/target/release/libplay_launch_interception.so"
if [[ ! -f "$INTERCEPTION_SO" ]]; then
  echo "Error: release build of libplay_launch_interception.so not found:" >&2
  echo "         $INTERCEPTION_SO" >&2
  if [[ -f "$REPO_ROOT/src/play_launch_interception/target/debug/libplay_launch_interception.so" ]]; then
    echo "       A debug build exists, but the wheel must not ship one." >&2
  fi
  echo "       Run 'just build-interception' first, or 'just build', which does it for you." >&2
  exit 1
fi
mkdir -p "$DEST_ROOT/lib"
cp "$INTERCEPTION_SO" "$DEST_ROOT/lib/"
chmod +x "$DEST_ROOT/lib/libplay_launch_interception.so"
echo "  libplay_launch_interception.so -> lib/libplay_launch_interception.so"
copied=$((copied + 1))

# The library that locks a real-time node's memory (src/play_launch_memlock).
MEMLOCK_SO="$REPO_ROOT/src/play_launch_memlock/target/release/libplay_launch_memlock.so"
if [[ ! -f "$MEMLOCK_SO" ]]; then
  echo "Error: release build of libplay_launch_memlock.so not found:" >&2
  echo "         $MEMLOCK_SO" >&2
  echo "       Run 'just build-memlock' first, or 'just build', which does it for you." >&2
  exit 1
fi
cp "$MEMLOCK_SO" "$DEST_ROOT/lib/"
chmod +x "$DEST_ROOT/lib/libplay_launch_memlock.so"
echo "  libplay_launch_memlock.so -> lib/libplay_launch_memlock.so"
copied=$((copied + 1))

# The library that measures lock holds (src/play_launch_locks, #124).
LOCKS_SO="$REPO_ROOT/src/play_launch_locks/target/release/libplay_launch_locks.so"
if [[ ! -f "$LOCKS_SO" ]]; then
  echo "Error: libplay_launch_locks.so not found:" >&2
  echo "         $LOCKS_SO" >&2
  echo "       Run 'just build-locks' first, or 'just build', which does it for you." >&2
  exit 1
fi
cp "$LOCKS_SO" "$DEST_ROOT/lib/"
chmod +x "$DEST_ROOT/lib/libplay_launch_locks.so"
echo "  libplay_launch_locks.so -> lib/libplay_launch_locks.so"
copied=$((copied + 1))

# The E2E preload library (`e2e:` in --config; src/play_launch_e2e). Release
# only, as above.
E2E_SO="$REPO_ROOT/src/play_launch_e2e/target/release/libplay_launch_e2e.so"
if [[ ! -f "$E2E_SO" ]]; then
  echo "Error: release build of libplay_launch_e2e.so not found:" >&2
  echo "         $E2E_SO" >&2
  echo "       Run 'just build-e2e' first, or 'just build', which does it for you." >&2
  exit 1
fi
cp "$E2E_SO" "$DEST_ROOT/lib/"
chmod +x "$DEST_ROOT/lib/libplay_launch_e2e.so"
echo "  libplay_launch_e2e.so -> lib/libplay_launch_e2e.so"
copied=$((copied + 1))

# Its fault-injection build (test only: named by e2e.library, never loaded
# otherwise) and the header a C or C++ node reads the verdict through.
E2E_FAULT_SO="$REPO_ROOT/src/play_launch_e2e/target/release/libplay_launch_e2e_fault.so"
if [[ ! -f "$E2E_FAULT_SO" ]]; then
  echo "Error: libplay_launch_e2e_fault.so not found: $E2E_FAULT_SO" >&2
  echo "       Run 'just build-e2e' first, or 'just build', which does it for you." >&2
  exit 1
fi
cp "$E2E_FAULT_SO" "$DEST_ROOT/lib/"
chmod +x "$DEST_ROOT/lib/libplay_launch_e2e_fault.so"
echo "  libplay_launch_e2e_fault.so -> lib/libplay_launch_e2e_fault.so"
mkdir -p "$DEST_ROOT/share/play_launch_e2e/include"
cp "$REPO_ROOT/src/play_launch_e2e/include/play_launch_e2e.h" "$DEST_ROOT/share/play_launch_e2e/include/"
echo "  play_launch_e2e.h -> share/play_launch_e2e/include/play_launch_e2e.h"
copied=$((copied + 2))

# ---------------------------------------------------------------------------
# Copy the parser's Python half (0897 W3). Also outside colcon — its own cargo
# workspace under src/ros-launch-resolve/parser — so it is NOT under
# $INSTALL_DIR either.
#
# Without it the wheel's `play_launch` cannot parse a `.launch.py` file or
# evaluate `$(eval ...)`: the driver links no libpython on purpose and
# discovers a CPython at runtime, so the two are separate artifacts. It looks
# beside the executable first and then in `../lib`, which from `bin/` is
# exactly this directory.
#
# RELEASE ONLY, for the same reason as the interception .so above.
# ---------------------------------------------------------------------------
PYEXEC_SO="$REPO_ROOT/build/.cargo_target/play_launch/release/libplay_launch_parser_pyexec.so"
if [[ ! -f "$PYEXEC_SO" ]]; then
  # The canonical path is a guess: this repo's colcon-generated
  # .cargo/config.toml redirects CARGO_TARGET_DIR and cargo's config walk
  # ignores workspace boundaries. Ask cargo where it actually put it.
  target_dir=$(cd "$REPO_ROOT/src/ros-launch-resolve/parser" \
    && cargo metadata --format-version 1 --no-deps 2>/dev/null \
    | python3 -c 'import json,sys; print(json.load(sys.stdin)["target_directory"])' 2>/dev/null || true)
  if [[ -n "$target_dir" && -f "$target_dir/release/libplay_launch_parser_pyexec.so" ]]; then
    PYEXEC_SO="$target_dir/release/libplay_launch_parser_pyexec.so"
  fi
fi
if [[ ! -f "$PYEXEC_SO" ]]; then
  echo "Error: release build of libplay_launch_parser_pyexec.so not found:" >&2
  echo "         $PYEXEC_SO" >&2
  echo "       Without it the wheel cannot parse .launch.py or \$(eval ...)." >&2
  echo "       Run 'just build-pyexec' first, or 'just build', which does it for you." >&2
  exit 1
fi
cp "$PYEXEC_SO" "$DEST_ROOT/lib/"
chmod +x "$DEST_ROOT/lib/libplay_launch_parser_pyexec.so"
echo "  libplay_launch_parser_pyexec.so -> lib/libplay_launch_parser_pyexec.so"
copied=$((copied + 1))

# ---------------------------------------------------------------------------
# Copy libz3. `play_launch` links it through the manifest checker's `smt`
# feature (the satisfiability rule), and it is neither a ROS package nor
# part of the base system: a Humble ros-core happens to pull in libz3-4,
# Jazzy and later do not, so every non-Humble wheel failed to start with
# `libz3.so.4: cannot open shared object file` (phase 92's smoke test).
# Copy the file the binary actually resolves; cli.py puts lib/ on
# LD_LIBRARY_PATH. libz3 itself needs only libstdc++/libgcc/libm/libc.
# ---------------------------------------------------------------------------
Z3_SO=$(ldd "$DEST_ROOT/bin/play_launch" | awk '$1 ~ /^libz3\.so/ { print $1 " " $3 }')
if [[ -n "$Z3_SO" ]]; then
  read -r z3_name z3_path <<<"$Z3_SO"
  if [[ ! -f "$z3_path" ]]; then
    echo "Error: play_launch links $z3_name but it does not resolve here ($z3_path)" >&2
    exit 1
  fi
  cp -L "$z3_path" "$DEST_ROOT/lib/$z3_name"
  chmod +x "$DEST_ROOT/lib/$z3_name"
  echo "  $z3_path -> lib/$z3_name"
  copied=$((copied + 1))
fi

# ---------------------------------------------------------------------------
# Create markers
# ---------------------------------------------------------------------------
for marker in "${MARKERS[@]}"; do
  marker_path="$DEST_ROOT/$marker"
  mkdir -p "$(dirname "$marker_path")"
  touch "$marker_path"
done

echo "Bundled $copied artifacts to python/play_launch/dist/$ROS_DISTRO/{bin,lib,share}"
