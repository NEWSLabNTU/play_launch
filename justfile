# The ROS 2 distribution to build against: the sourced one ($ROS_DISTRO), or
# a guess from the Ubuntu version when none is sourced. The guess cannot tell
# Jazzy from Kilted (24.04) or Lyrical from Rolling (26.04): source the one
# you want.
_ubuntu := `lsb_release -rs 2>/dev/null || echo "22.04"`
ros_distro := if env_var_or_default("ROS_DISTRO", "") != "" { env_var("ROS_DISTRO") } else if _ubuntu == "26.04" { "lyrical" } else if _ubuntu == "24.04" { "jazzy" } else { "humble" }
colcon_flags := "--symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --cargo-args --release"

# The binary that owns resolve/dump/check/plot/contract: play_launch itself.
#
# Layer 2 (`ros-launch-resolve`) is a LIBRARY here — a path dependency of the
# play_launch crate, built by the one colcon build. Its standalone CLI exists
# for nano-ros, which builds it from the nested workspace on its own side, and
# is deliberately not built or shipped by this repo: only the two privileged
# helpers (play_launch_io_helper, play_launch_rt_helper) are separate binaries.
#
# Driving that second binary from this repo's tooling is what forced a manual
# `cargo build --bin ros-launch-resolve` into `just build`, and it is why CI
# failed for a week — colcon-cargo-ros2 redirects cargo's target directory and
# the bucket differs between a developer checkout and the CI container, so the
# binary stopped landing where the lookups expected.
resolve_bin := `
    for p in install/play_launch/lib/play_launch/play_launch; do
        [ -x "$p" ] && { echo "$p"; exit 0; }
    done
    echo play_launch
`

# Show available recipes
default:
    @just --list

# Install all dependencies
install-deps:
    #!/usr/bin/env bash
    set -e

    # Check for conflicting colcon packages
    if pip show colcon-ros-cargo &>/dev/null || pip show colcon-cargo &>/dev/null; then
        echo "Warning: Conflicting packages detected:"
        pip show colcon-ros-cargo 2>/dev/null | grep -E '^(Name|Version):' || true
        pip show colcon-cargo 2>/dev/null | grep -E '^(Name|Version):' || true
        echo
        read -p "Uninstall colcon-ros-cargo and colcon-cargo? (Required for colcon-cargo-ros2) [y/N] " -n 1 -r
        echo
        if [[ $REPLY =~ ^[Yy]$ ]]; then
            pip uninstall -y colcon-ros-cargo colcon-cargo 2>/dev/null || true
        else
            echo "Warning: colcon-cargo-ros2 may conflict with existing packages."
        fi
    fi

    # Install colcon-cargo-ros2
    pip install 'colcon-cargo-ros2==0.5.1'
    # cargo-ament-build is what colcon actually invokes for an ament_cargo
    # package, and it parses `Cargo.toml` itself. 0.1.9 knows editions up to
    # 2021 only, so on this repository — Rust 2024 since 2026-03-03 — every
    # `colcon build` of `play_launch` dies with `unknown variant `2024`,
    # expected one of `2015`, `2018`, `2021``, which reads as a Rust toolchain
    # problem and is not one: the Rust compiler is fine, the build tool's
    # manifest parser is old. 0.1.11 accepts 2024.
    pip install 'cargo-ament-build>=0.1.11'
    # `just build` ends in `uv build --wheel`, so uv is a build
    # dependency, not an optional convenience. It was missing here while
    # both CI workflows install it explicitly, so a machine set up purely
    # by `just install-deps` failed at the last step of `just build` with
    # `uv: command not found` — after the whole colcon and cargo build had
    # already run.
    # ruff is `just check`'s Python linter, uv is `just build`'s wheel
    # frontend. Both were used by CI and by these recipes while install-deps
    # provided neither, so a machine set up only by install-deps failed partway
    # through a build or a check with `command not found`.
    pip install uv 'wheel>=0.40' ruff

    # `just check` runs ament_cpplint AND ament_clang_format over the C++
    # packages. cpplint ships with a normal desktop ROS install; clang-format
    # does NOT, and it has no PyPI distribution, so the two sat side by side
    # in the same recipe with only one of them ever present. `check` now
    # reports it as not-run rather than skipping every later gate, which is
    # how the gap became visible at all -- but reporting a gap is not closing
    # it, so install it here. Not fatal: a machine without apt, or an image
    # that deliberately omits it, still gets a usable `just check`.
    if command -v apt-get >/dev/null 2>&1; then
        # The helper that watches real-time CPUs compiles its program with it.
        sudo apt-get install -y clang
        sudo apt-get install -y ros-{{ros_distro}}-ament-clang-format ||
            echo 'WARNING: ament-clang-format not installed; just check will report that gate as not run.'
    fi

    source /opt/ros/{{ros_distro}}/setup.bash
    rosdep update
    rosdep install --from-paths src --ignore-src -r -y

# Refuse to build against a submodule that is not the one the superproject pins.
#
# A stale submodule does not fail loudly. It builds, installs, and produces a
# binary whose source is a commit behind — so a feature the Rust side now
# depends on is simply absent, and the tests that exercise it fail with
# ordinary-looking assertion errors that point anywhere but here. That is how
# five phase-64 tests were misread as a defect on `main`: the container had
# been bumped by a pull, the checkout had not, and `just build` said nothing.
#
# Same shape as the stale pip install of issue #0020 and the silently dropped
# capability of #0015 — the artifact looks right and behaves wrong.
#
# Deliberately refuses rather than updating: a `git submodule update` would
# discard work in a submodule someone is mid-edit on, which is a worse failure
# than the one it prevents. Set SKIP_SUBMODULE_CHECK=1 when the mismatch is
# intentional.
check-submodules:
    #!/usr/bin/env bash
    set -e
    if [ -n "${SKIP_SUBMODULE_CHECK:-}" ]; then
        echo "submodules: check skipped (SKIP_SUBMODULE_CHECK set)"
        exit 0
    fi
    # `git submodule status` marks a mismatch in column 1: '+' checked out at a
    # different commit, '-' not initialized, 'U' conflicted. A space means it
    # matches the pin.
    bad=$(git submodule status --recursive | grep -E '^[+-U]' || true)
    if [ -n "$bad" ]; then
        echo "error: submodule(s) do not match the commit this repo pins:" >&2
        echo "$bad" | sed 's/^/  /' >&2
        echo "" >&2
        echo "  '-' not initialized   '+' at a different commit   'U' conflicted" >&2
        echo "" >&2
        echo "Building now would compile a DIFFERENT source than the one the" >&2
        echo "Rust side expects, and the tests would fail somewhere unrelated." >&2
        echo "" >&2
        echo "  git submodule update --init --recursive" >&2
        echo "" >&2
        echo "If the mismatch is intentional, set SKIP_SUBMODULE_CHECK=1." >&2
        exit 1
    fi

# Full build: colcon + bundle + wheel
build: check-submodules
    #!/usr/bin/env bash
    set -e
    source /opt/ros/{{ros_distro}}/setup.bash
    colcon build {{colcon_flags}} --base-paths src
    just build-pyexec
    just build-interception
    just build-e2e
    just build-memlock
    just build-locks
    just build-bpf-helper
    just build-partition-helper
    # The layer-2 developer binary. `play_launch` carries every verb a user
    # needs, so this is NOT bundled into the wheel — but the integration
    # tests, `just compare-dumps` and the layer-2 isolation gate all run it,
    # and it's a standalone cargo workspace outside colcon, so `colcon build`
    # above never touches it. Release, to match colcon_flags'
    # `--cargo-args --release` for play_launch itself.
    # See build-wheel: setuptools' build/lib staging is never pruned.
    rm -rf build/lib build/bdist.*
    # The interception .so was verified present by `build-interception` above.
    # Check it again here: on the v0.9.0 release build it existed at that point
    # and was gone by the time bundle_wheel.sh looked, ~86s later, with only a
    # cargo build in another workspace in between. If that recurs, this says so
    # at the point of loss instead of blaming the build that did succeed.
    so="src/play_launch_interception/target/release/libplay_launch_interception.so"
    if [ ! -f "$so" ]; then
        echo "ERROR: $so was built earlier in this recipe and has since disappeared." >&2
        echo "       Nothing between those two points should remove it." >&2
        exit 1
    fi
    ROS_DISTRO={{ ros_distro }} scripts/bundle_wheel.sh
    uv build --wheel
    echo ""
    echo "Build complete:"
    ls -lh dist/*.whl
    # colcon COPIES the helpers into install/, and a fresh inode has an empty
    # capability set — so every build drops them. Reapply automatically when it
    # costs nothing (rootful Docker: no prompt); otherwise just say so, because
    # a sudo password prompt at the end of a build is exactly what this avoids.
    if command -v docker >/dev/null 2>&1 && docker info >/dev/null 2>&1 \
       && ! docker info --format '{{ "{{" }}.SecurityOptions{{ "}}" }}' 2>/dev/null | grep -q rootless; then
        echo ""
        just setcap
    else
        echo ""
        echo "Helper capabilities were dropped by the build — run 'just setcap'."
    fi

# C++ only (msgs + container)
build-cpp: check-submodules
    #!/usr/bin/env bash
    set -e
    source /opt/ros/{{ros_distro}}/setup.bash
    colcon build {{colcon_flags}} --packages-select play_launch_msgs play_launch_container --base-paths src

# Rust only (assumes C++ install/ exists)
build-rust:
    #!/usr/bin/env bash
    set -e
    source /opt/ros/{{ros_distro}}/setup.bash
    colcon build {{colcon_flags}} --packages-select play_launch --base-paths src
    just build-pyexec

# Build the parser's Python half (0897 W3) and place it beside the binary.
#
# The driver links no `libpython` on purpose — it discovers a CPython at
# runtime and `dlopen`s it, then this. That makes them TWO artifacts, and
# colcon builds only the first: `play_launch` is one ament_cargo package in
# `src/`, while `pyexec` lives in the parser's own cargo workspace under
# `src/ros-launch-resolve/parser`. Nothing built it, so on `main` the shipped
# binary could not parse a single `.launch.py` file or evaluate `$(eval ...)`
# — it warned and carried on, which reads as a parser limitation rather than
# a missing file.
#
# Two features, and both are load-bearing. `extension-module` stops pyo3
# emitting the link directive, so the artifact names no interpreter and its
# `Py_*` symbols stay undefined — that is what makes it LOADABLE against one
# chosen at runtime. `abi3` restricts pyo3 to the stable ABI, so those
# undefined symbols are ones every CPython >= 3.10 exports with unchanged
# semantics — that is what makes it CORRECT against a version other than the
# one it compiled against.
build-pyexec:
    #!/usr/bin/env bash
    set -e
    (cd src/ros-launch-resolve/parser \
        && cargo build --release -p play_launch_parser_pyexec \
             --features extension-module,abi3)
    # ASK cargo where it put the artifact; do not assume. Same reason as
    # build-interception: this repo's colcon-generated .cargo/config.toml
    # redirects CARGO_TARGET_DIR, and cargo's config walk ignores workspace
    # boundaries, so the canonical path is a guess and the real one is not.
    target_dir=$(cd src/ros-launch-resolve/parser \
        && cargo metadata --format-version 1 --no-deps 2>/dev/null \
        | python3 -c 'import json,sys; print(json.load(sys.stdin)["target_directory"])')
    so="${target_dir}/release/libplay_launch_parser_pyexec.so"
    if [ ! -f "$so" ]; then
        echo "ERROR: cargo reported success but $so does not exist." >&2
        exit 1
    fi
    # Beside the binary is the driver's FIRST search path; the wheel uses the
    # second (`../lib`), which bundle_wheel.sh fills.
    dest="install/play_launch/lib/play_launch"
    if [ -d "$dest" ]; then
        cp "$so" "$dest/"
        echo "Built: $so -> $dest/"
    else
        echo "Built: $so (no install/ yet — run after colcon)"
    fi
    # An undefined `Py_*` symbol set with no libpython DT_NEEDED is the whole
    # point; a build that quietly linked one would load only against the
    # interpreter it was compiled against.
    if ldd "$so" 2>/dev/null | grep -q libpython; then
        echo "ERROR: $so links libpython — the runtime-chosen interpreter cannot work." >&2
        exit 1
    fi

# Build interception .so (standalone, not in colcon workspace)
build-interception:
    #!/usr/bin/env bash
    set -e
    (cd src/spsc_shm && cargo build --release)
    # rcl_interception_sys generates its struct layouts from the sourced
    # distribution's headers (its build.rs), so no distro feature here.
    [ -n "${AMENT_PREFIX_PATH:-}" ] || source /opt/ros/{{ros_distro}}/setup.bash
    (cd src/play_launch_interception && cargo build --release)
    # ASK cargo where it put the artifact; do not assume.
    #
    # This used to be a bare `echo "Built: <hardcoded path>"`, which printed
    # whether or not anything existed. Replacing it with a check on that same
    # hardcoded path then showed the real problem in the v0.9.0 release build:
    # cargo compiled the crate and reported `Finished release`, while
    # `src/play_launch_interception/target/release/` did not exist at all.
    # The artifacts were going somewhere else — a `CARGO_TARGET_DIR` or a
    # `build.target-dir` in a `.cargo/config.toml` cargo picked up on its way
    # up the tree, neither of which this repo controls in a build container.
    #
    # `cargo metadata` reports the target directory in effect, so the path is
    # discovered rather than guessed. When it is not the canonical location,
    # the artifact is copied there, because bundle_wheel.sh and the
    # integration tests both look for it by that path.
    canonical="src/play_launch_interception/target/release/libplay_launch_interception.so"
    target_dir=$(cd src/play_launch_interception \
        && cargo metadata --format-version 1 --no-deps 2>/dev/null \
        | python3 -c 'import json,sys; print(json.load(sys.stdin)["target_directory"])')
    built="${target_dir}/release/libplay_launch_interception.so"
    if [ ! -f "$built" ]; then
        echo "ERROR: cargo reported success but produced no cdylib." >&2
        echo "       cargo says its target directory is: ${target_dir:-<unknown>}" >&2
        ls -la "${target_dir}/release/" 2>&1 | sed 's/^/  /' >&2
        exit 1
    fi
    if [ "$built" != "$canonical" ] && [ ! "$built" -ef "$canonical" ]; then
        echo "note: cargo built into $target_dir, not the canonical tree; copying"
        mkdir -p "$(dirname "$canonical")"
        cp -f "$built" "$canonical"
    fi
    echo "Built: $canonical ($(stat -c %s "$canonical") bytes)"

# Build the E2E preload library (standalone, not in colcon workspace).
# It needs no ROS to build: every rcl and rosidl type it touches is declared
# in the crate, and the symbols are found at run time. Same artifact dance as
# build-interception: ask cargo where it built, copy to the canonical path
# bundle_wheel.sh and the tests look in.
build-e2e:
    #!/usr/bin/env bash
    set -e
    # build.rs reads the publisher GID's size from this distribution's rmw.
    source /opt/ros/{{ ros_distro }}/setup.bash
    (cd src/play_launch_e2e && cargo build --release)
    canonical="src/play_launch_e2e/target/release/libplay_launch_e2e.so"
    target_dir=$(cd src/play_launch_e2e \
        && cargo metadata --format-version 1 --no-deps 2>/dev/null \
        | python3 -c 'import json,sys; print(json.load(sys.stdin)["target_directory"])')
    built="${target_dir}/release/libplay_launch_e2e.so"
    if [ ! -f "$built" ]; then
        echo "ERROR: cargo reported success but produced no cdylib in ${target_dir:-<unknown>}/release" >&2
        exit 1
    fi
    if [ "$built" != "$canonical" ] && [ ! "$built" -ef "$canonical" ]; then
        mkdir -p "$(dirname "$canonical")"
        cp -f "$built" "$canonical"
    fi
    echo "Built: $canonical ($(stat -c %s "$canonical") bytes)"
    # The fault-injection build, shipped beside it so a receiver can be
    # tested against corrupted frames without building play_launch
    # (docs/design/e2e-receiver.md). Never loaded unless e2e.library names it.
    (cd src/play_launch_e2e && cargo build --release --features fault-injection --target-dir "${target_dir}/fault")
    fault="src/play_launch_e2e/target/release/libplay_launch_e2e_fault.so"
    cp -f "${target_dir}/fault/release/libplay_launch_e2e.so" "$fault"
    echo "Built: $fault ($(stat -c %s "$fault") bytes)"

# Build the preload library that locks a real-time node's memory
build-memlock:
    #!/usr/bin/env bash
    set -e
    cd src/play_launch_memlock
    cargo build --release
    # Cargo's config walk can put the output elsewhere: ask it.
    dir=$(cargo metadata --format-version 1 --no-deps 2>/dev/null \
        | python3 -c 'import json,sys; print(json.load(sys.stdin)["target_directory"])')
    so=libplay_launch_memlock.so
    mkdir -p target/release
    [ "$dir/release/$so" -ef "target/release/$so" ] || cp -f "$dir/release/$so" target/release/
    echo "Built: src/play_launch_memlock/target/release/$so"

# The library that measures lock holds (#124), preloaded only where
# `interception.locks` asks. Plain C compiled alone: a Rust cdylib would
# export only Rust's own symbols, and this one exists to export pthread's.
build-locks:
    #!/usr/bin/env bash
    set -e
    cd src/play_launch_locks
    mkdir -p target/release
    cc -std=gnu11 -O2 -fPIC -shared -Wall -Werror -o target/release/libplay_launch_locks.so \
        src/locks.c -ldl
    echo "Built: src/play_launch_locks/target/release/libplay_launch_locks.so"

# Build the helper that watches real-time CPUs, beside the colcon-built ones.
# Needs clang: its kernel program is compiled from C.
build-bpf-helper:
    #!/usr/bin/env bash
    set -e
    cd src/play_launch_bpf_helper
    # Its own target directory, in this checkout. The colcon-generated
    # .cargo/config.toml names one shared target directory, and a worktree
    # under the repository inherits it; cargo then judges this checkout's
    # watch.bpf.c by its age against a build script another checkout ran,
    # and keeps that checkout's program (#243).
    export CARGO_TARGET_DIR="$PWD/target"
    cargo build --release
    built="$CARGO_TARGET_DIR/release/play_launch_bpf_helper"
    dest=../../install/play_launch/lib/play_launch
    # Replaced only when it differs, so an unchanged helper keeps its
    # capabilities.
    cmp -s "$built" "$dest/play_launch_bpf_helper" \
        || install -D "$built" "$dest/play_launch_bpf_helper"
    # The installed helper must carry this checkout's program. One built from
    # another source loads a program nobody reviewed here, and a refused one
    # reads as a kernel or capability problem at run time (#235).
    want=$(python3 ../../scripts/bpf_source_hash.py src/watch.bpf.c)
    have=$("$dest/play_launch_bpf_helper" --source-hash)
    if [ "$have" != "$want" ]; then
        echo "error: the installed play_launch_bpf_helper was compiled from another watch.bpf.c" >&2
        echo "  (its source hash $have, this checkout's $want). See #243." >&2
        exit 1
    fi
    echo "Built: install/play_launch/lib/play_launch/play_launch_bpf_helper"

# The CPU watch's BPF program has no loop in its control flow. A kernel that
# does not count the loader as bpf_capable (5.15 on the Orin's Ubuntu, #229)
# refuses any back-edge before it reads a single instruction, so the program
# must be loop-free whatever the newest kernel accepts. Compiled with the
# flags build.rs uses.
check-bpf-loops:
    #!/usr/bin/env bash
    set -euo pipefail
    mkdir -p tmp
    obj=tmp/watch.bpf.check.o
    clang -O2 -g -target bpf -mcpu=v3 -Wall -Werror \
        -c src/play_launch_bpf_helper/src/watch.bpf.c -o "$obj"
    python3 scripts/bpf_cfg_acyclic.py "$obj" tp_btf/sched_switch

# The helper that keeps other programs off the real-time CPUs. No ROS needed.
build-partition-helper:
    #!/usr/bin/env bash
    set -e
    cd src/play_launch_partition_helper
    cargo build --release
    dir=$(cargo metadata --format-version 1 --no-deps 2>/dev/null \
        | python3 -c 'import json,sys; print(json.load(sys.stdin)["target_directory"])')
    dest=../../install/play_launch/lib/play_launch
    # Replaced only when it differs, so an unchanged helper keeps its
    # capabilities.
    cmp -s "$dir/release/play_launch_partition_helper" "$dest/play_launch_partition_helper" \
        || install -D "$dir/release/play_launch_partition_helper" "$dest/play_launch_partition_helper"
    echo "Built: install/play_launch/lib/play_launch/play_launch_partition_helper"

# Bundle colcon artifacts + build wheel (no colcon rebuild)
build-wheel:
    #!/usr/bin/env bash
    set -e
    # setuptools stages into build/lib and NEVER prunes it, so a file deleted
    # from python/play_launch/ keeps shipping in the wheel until this is
    # cleared. That is how a removed module and an unbundled binary both
    # survived into a rebuilt 0.9.0 wheel. (build/<pkg>/ is colcon's; only the
    # setuptools staging dirs are removed here.)
    rm -rf build/lib build/bdist.*
    ROS_DISTRO={{ ros_distro }} scripts/bundle_wheel.sh
    uv build --wheel

# Run play_launch with optional arguments (e.g., just run launch demo_nodes_cpp talker_listener.launch.py)
run *ARGS:
    #!/usr/bin/env bash
    set -e
    source install/setup.bash
    ros2 run play_launch play_launch {{ARGS}}

# Apply CAP_SYS_PTRACE to the I/O helper and CAP_SYS_NICE to the RT helper.
# One capability per helper — never pooled onto one binary.
#
# Every colcon build COPIES the helpers into `install/` (differing inodes,
# nlink 1), and a fresh inode has an empty capability set, so this must run
# after every build. It therefore prefers a throwaway container over `sudo`:
# Docker's DEFAULT bounding set already holds CAP_SETFCAP, granting a file
# capability needs only CAP_SETFCAP (not the capability being granted), and the
# bind mount means the xattr lands on the host inode. Non-interactive, no host
# policy change. Falls back to `sudo` when Docker is unusable.
#
# This is a DEVELOPER convenience. The user-facing install procedure is still
# `sudo setcap` typed by the user.
#
# NOTE: the main play_launch binary is deliberately NOT capped — a file capability
# puts it in secure-execution mode (AT_SECURE), which makes the loader ignore
# LD_LIBRARY_PATH, and it needs LD_LIBRARY_PATH to find its ~22 ROS libraries.
# After this, RT scheduling (--sched) works WITHOUT root — play_launch delegates
# the apply syscalls to play_launch_rt_helper over IPC.
setcap:
    #!/bin/bash
    # One implementation, in scripts/setcap_container.sh, so the container
    # path and the sudo path cannot drift apart — and so the same logic is
    # reachable from CI and from examples/rt_av_demo without going through
    # `just`. The script tries rootful docker, then rootful podman, then
    # NON-INTERACTIVE sudo, refuses any rootless runtime (a capability set in
    # a user namespace reads correct on the host and does not work there), and
    # names the one-time admin action when none of them is available.
    set -e
    if ./scripts/setcap_container.sh; then
        echo
        echo "RT scheduling (--sched) now works WITHOUT root — no sudo/setuid needed"
        echo "to run play_launch itself."
    else
        rc=$?
        # Exit 2 means "no password-free mechanism", which is a normal state on
        # a machine whose user is not in the docker group. Interactive sudo is
        # the remaining option and only a human can supply the password.
        if [ "$rc" = "2" ]; then
            echo
            echo "You appear to have sudo. Run this yourself to finish:"
            echo "  sudo setcap cap_sys_ptrace+ep install/play_launch/lib/play_launch/play_launch_io_helper"
            echo "  sudo setcap cap_sys_nice+ep   install/play_launch/lib/play_launch/play_launch_rt_helper"
            echo "  sudo setcap cap_bpf,cap_perfmon+ep install/play_launch/lib/play_launch/play_launch_bpf_helper"
        fi
        exit $rc
    fi


# Verify capabilities: main binary has NONE, io_helper has CAP_SYS_PTRACE,
# rt_helper has CAP_SYS_NICE.
verify:
    #!/bin/bash
    ok=0

    # The main binary must have NO capabilities: one would set AT_SECURE, the
    # loader would ignore LD_LIBRARY_PATH, and it could not find its ROS libs.
    if [ -f install/play_launch/lib/play_launch/play_launch ]; then
        cap=$(getcap install/play_launch/lib/play_launch/play_launch 2>/dev/null)
        if [ -n "$cap" ]; then
            echo "✗ play_launch has file capabilities set: $cap"
            echo "  This BREAKS ROS library loading (AT_SECURE drops LD_LIBRARY_PATH)."
            echo "  Remove: sudo setcap -r install/play_launch/lib/play_launch/play_launch"
            ok=1
        else
            echo "✓ play_launch has no file capabilities (correct)"
        fi
    fi

    if [ ! -f install/play_launch/lib/play_launch/play_launch_io_helper ]; then
        echo "✗ I/O helper not found. Run 'just build' first."
        ok=1
    else
        cap=$(getcap install/play_launch/lib/play_launch/play_launch_io_helper 2>/dev/null)
        if [ -z "$cap" ]; then
            echo "✗ I/O helper has no capabilities set"
            echo "  Run 'just setcap' to enable I/O monitoring for privileged processes"
            ok=1
        elif echo "$cap" | grep -qE "cap_sys_ptrace[=+]ep"; then
            # getcap prints "=ep" while setcap takes "+ep" — accept both.
            echo "✓ I/O helper ready: $cap"
        else
            echo "⚠ I/O helper has unexpected capabilities: $cap"
            echo "  Expected: cap_sys_ptrace=ep"
            echo "  Run 'just setcap' to fix"
            ok=1
        fi
    fi

    if [ ! -f install/play_launch/lib/play_launch/play_launch_rt_helper ]; then
        echo "✗ RT helper not found. Run 'just build' first."
        ok=1
    else
        cap=$(getcap install/play_launch/lib/play_launch/play_launch_rt_helper 2>/dev/null)
        if [ -z "$cap" ]; then
            echo "✗ RT helper has no capabilities set"
            echo "  Run 'just setcap' to enable non-root RT scheduling"
            ok=1
        elif echo "$cap" | grep -qE "cap_sys_nice[=+]ep"; then
            # getcap prints "=ep" while setcap takes "+ep" — accept both.
            echo "✓ RT helper ready: $cap"
        else
            echo "⚠ RT helper has unexpected capabilities: $cap"
            echo "  Expected: cap_sys_nice=ep"
            echo "  Run 'just setcap' to fix"
            ok=1
        fi
    fi

    exit $ok

# Prove RT scheduling actually applies UNPRIVILEGED (no sudo — this is now the
# supported path: `just setcap` grants CAP_SYS_NICE to play_launch_rt_helper,
# which the unprivileged play_launch process delegates the apply syscalls to).
#
# Checks EVERY TID of every scheduled node (not just the main thread): Linux
# scheduling attributes are per-thread, and `chrt -p <pid>` alone only reads
# the main thread, which would silently miss composables (scheduled after
# ~11 DDS/rmw threads already exist). Fails non-zero if any thread of a
# scheduled node is not SCHED_FIFO.
verify-sched-rt:
    #!/usr/bin/env bash
    set -e
    source /opt/ros/{{ros_distro}}/setup.bash
    source install/setup.bash

    toml=$(mktemp /tmp/pl_sched_XXXXXX.toml)
    printf '%s\n' \
      '[tiers.rt]' \
      'class = "real_time"' \
      '[tiers.rt.posix]' \
      'priority = 20' \
      'sched_class = "SCHED_FIFO"' \
      'core = 0' \
      '[[assign]]' \
      'tier = "rt"' \
      'scope = "/"' > "$toml"
    echo "=== sched spec ==="; cat "$toml"

    logdir=$(mktemp -d /tmp/pl_rt_log_XXXXXX)
    echo; echo "=== launching UNPRIVILEGED (no sudo) with --sched (running ~8s) ==="
    echo "    (requires: 'just setcap' has granted cap_sys_nice to play_launch_rt_helper)"
    install/play_launch/lib/play_launch/play_launch launch \
        tests/fixtures/simple_test/launch/pure_nodes.launch.xml \
        --sched "$toml" --sched-apply warn \
        --log-dir "$logdir" --disable-web-ui --disable-diagnostics >/dev/null 2>&1 &
    pl=$!
    sleep 8

    echo; echo "=== per-TID check: did EVERY thread of EVERY node get SCHED_FIFO? ==="
    found=0
    fail=0
    for f in "$logdir"/latest/node/*/pid; do
        [ -f "$f" ] || continue
        name=$(basename "$(dirname "$f")")
        pid=$(cat "$f")
        if [ ! -d "/proc/$pid/task" ]; then
            printf '  %-22s pid=%-7s (process exited before check)\n' "$name" "$pid"
            continue
        fi
        found=1

        threads=0
        fifo=0
        prio="?"
        for tdir in /proc/"$pid"/task/*; do
            [ -d "$tdir" ] || continue
            threads=$((threads + 1))
            stat=$(cat "$tdir/stat" 2>/dev/null) || continue
            # comm (field 2) is parenthesized and may itself contain ')' or
            # whitespace — strip through the LAST ') ' before splitting the
            # remaining whitespace-separated fields.
            rest="${stat##*) }"
            read -ra fields <<< "$rest"
            # fields[] is 0-indexed starting at stat field 3 (state), so
            # field 40 (rt_priority) is fields[37] and field 41 (policy) is
            # fields[38].
            rt_priority="${fields[37]:-?}"
            policy="${fields[38]:-?}"
            # SCHED_FIFO == 1 (linux/sched.h)
            if [ "$policy" = "1" ]; then
                fifo=$((fifo + 1))
                prio="$rt_priority"
            fi
        done

        aff=$(taskset -cp "$pid" 2>/dev/null | sed -n 's/.*list: //p')
        printf '  %-22s pid=%-7s threads=%-3s fifo=%s/%s prio=%-3s cpu=%s\n' \
            "$name" "$pid" "$threads" "$fifo" "$threads" "$prio" "${aff:-?}"

        if [ "$fifo" != "$threads" ]; then
            fail=1
        fi
    done

    if [ "$found" != 1 ]; then
        echo "  (no live pid files under $logdir/latest/node/ — did nodes start?)"
        fail=1
    fi

    kill -TERM -"$(ps -o pgid= -p $pl | tr -d ' ')" 2>/dev/null || true
    wait $pl 2>/dev/null || true
    rm -f "$toml"

    echo
    if [ "$fail" = 1 ]; then
        echo "✗ FAIL: not every thread of every scheduled node is SCHED_FIFO"
        echo "  (did you run 'just setcap' to grant cap_sys_nice to play_launch_rt_helper?)"
        exit 1
    fi
    echo "✓ PASS: every thread of every scheduled node is SCHED_FIFO (prio=20, cpu=0)"

# Clean build artifacts
clean:
    rm -rf build install log dist target
    rm -rf tests/target
    rm -rf src/ros-launch-resolve/parser/target src/ros-launch-resolve/parser/build src/ros-launch-resolve/parser/install src/ros-launch-resolve/parser/log
    # The standalone crates — separate cargo workspaces outside colcon, so
    # nothing above touches them. Missing them made `clean` a partial clean
    # that could not reproduce a from-scratch build, which is precisely the
    # state that hid the v0.9.0 release failure: locally the interception .so
    # was always already present in the crate's own target/ from an earlier
    # standalone build, while a fresh container had only colcon's redirected
    # target dir and nothing in the canonical path.
    rm -rf src/ros-launch-resolve/target
    rm -rf src/play_launch_interception/target src/spsc_shm/target src/play_launch_e2e/target src/play_launch_memlock/target src/play_launch_locks/target src/play_launch_bpf_helper/target src/play_launch_partition_helper/target
    rm -rf .cargo/config.toml
    rm -rf play_log tmp *.egg-info
    scripts/bundle_wheel.sh --clean

# Deep clean (clean + node_modules, __pycache__, etc.)
clean-all: clean
    rm -rf node_modules __pycache__ python/**/__pycache__
    rm -f record.json junit.xml .tmp-extracted.js .tmp-extracted.css

# Build source distribution
build-sdist:
    #!/usr/bin/env bash
    set -e
    uv build --sdist

# Install wheel locally for testing
install-wheel:
    #!/usr/bin/env bash
    set -e
    # Install the newest wheel in dist/
    whl=$(ls -t dist/play_launch*.whl | head -1)
    echo "Installing $whl"
    pip install "$whl" --force-reinstall

# Publish wheel to PyPI (requires PYPI_TOKEN env var)
publish-pypi:
    #!/usr/bin/env bash
    set -e

    if [ -z "$PYPI_TOKEN" ]; then
        echo "Error: PYPI_TOKEN environment variable not set."
        echo "Get a token from https://pypi.org/manage/account/token/"
        exit 1
    fi

    if ! ls dist/*.whl &>/dev/null; then
        echo "Error: No wheel found in dist/. Run 'just build' first."
        exit 1
    fi

    # A local `just build` wheel carries one distribution's payload inside
    # and no manifest. A release is a front end whose manifest names the
    # payload archives on the GitHub release (phase 109); the release
    # workflow builds both on a v* tag and publishes the archives first.
    for whl in dist/*.whl; do
        if [[ $(basename "$whl") == *-py3-none-any.whl ]]; then
            echo "Error: $whl is a local build (one payload inside, no manifest)." >&2
            echo "       Release from CI: push a v* tag." >&2
            exit 1
        fi
    done

    pip install twine
    twine upload dist/*.whl -u __token__ -p "$PYPI_TOKEN"

# Publish wheel to TestPyPI (for testing)
publish-testpypi:
    #!/usr/bin/env bash
    set -e

    if [ -z "$TESTPYPI_TOKEN" ]; then
        echo "Error: TESTPYPI_TOKEN environment variable not set."
        echo "Get a token from https://test.pypi.org/manage/account/token/"
        exit 1
    fi

    if ! ls dist/*.whl &>/dev/null; then
        echo "Error: No wheel found in dist/. Run 'just build' first."
        exit 1
    fi

    # A local `just build` wheel carries one distribution's payload inside
    # and no manifest. A release is a front end whose manifest names the
    # payload archives on the GitHub release (phase 109); the release
    # workflow builds both on a v* tag and publishes the archives first.
    for whl in dist/*.whl; do
        if [[ $(basename "$whl") == *-py3-none-any.whl ]]; then
            echo "Error: $whl is a local build (one payload inside, no manifest)." >&2
            echo "       Release from CI: push a v* tag." >&2
            exit 1
        fi
    done

    pip install twine
    twine upload --repository testpypi dist/*.whl -u __token__ -p "$TESTPYPI_TOKEN"

# Run standard tests — parser unit tests + fast integration tests (~3s)
test:
    #!/usr/bin/env bash
    set -e
    echo "=== C++ build check ==="
    source /opt/ros/{{ros_distro}}/setup.bash
    colcon build --packages-select play_launch_msgs play_launch_container --symlink-install --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1
    echo ""
    just _run-suites fast

# CI's parallel jobs (`.github/workflows/ci.yml`): `just test-suites unit`, and
# `just test-suites integration count:K/N` once per shard. Together they run
# what `just test` runs.
test-suites mode partition="":
    #!/usr/bin/env bash
    set -e
    if [ "{{ mode }}" = "unit" ]; then
        echo "=== C++ build check ==="
        source /opt/ros/{{ros_distro}}/setup.bash
        colcon build --packages-select play_launch_msgs play_launch_container --symlink-install --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1
        echo ""
    fi
    just _run-suites {{ mode }} "{{ partition }}"

# Run the container's C++ unit tests (phase 64: control-channel JSON codec)
#
# Separate from `test` because it needs a colcon test run rather than cargo:
# `test`'s C++ step only checks that the package builds, which would not have
# caught a codec that compiles and mis-encodes.
test-cpp:
    #!/usr/bin/env bash
    set -e
    source /opt/ros/{{ros_distro}}/setup.bash
    colcon build --packages-select play_launch_msgs play_launch_container \
        --base-paths src --cmake-args -DBUILD_TESTING=ON
    colcon test --packages-select play_launch_container --base-paths src
    colcon test-result --test-result-base build/play_launch_container --all

# A guarded integration test that finds its fixture missing SKIPS and still
# reports PASSED, so `test-all` and CI's integration shards both build them
# first (CI skipped about 20 such tests until 2026-12-24).
# Build what integration tests need beyond `just build`
build-test-fixtures:
    #!/usr/bin/env bash
    set -e
    source /opt/ros/{{ros_distro}}/setup.bash
    echo "=== Fixture workspaces (guarded tests skip silently without these) ==="
    # A test that skips still reports as PASSED, so an unbuilt fixture hides
    # its whole suite behind a green summary. 27 of 108 integration tests
    # were skipping this way, concealing 4 real failures. Build them here so
    # `test-all` means what it says. Each is ~6s.
    (cd tests/fixtures/rt_workspace && just build)
    (cd tests/fixtures/io_stress && just build)
    echo ""
    echo "=== ros-launch-resolve CLI (the binary ~20 integration tests drive) ==="
    # `fixtures::resolve_cli_bin` runs the NEWEST `ros-launch-resolve` it
    # finds, and nothing else here rebuilds it, so a suite can assert
    # against an older resolver and pass (`rt_workspace`'s model check still
    # expected schema 3 after the schema-5 release, and a `test-all` on the
    # release branch did not catch it; an old binary writing an old schema is
    # the likely way). Building it here makes the newest one this checkout's.
    (cd src/ros-launch-resolve && cargo build -p ros-launch-resolve-cli --bin ros-launch-resolve 2>&1 | tail -1)
    echo ""
    echo "=== E2E receiver fixtures (the fault library, the rclrs listener) ==="
    # e2e_receiver.rs runs every process under the fault-injection build and
    # checks an rclrs listener beside the rclpy and C++ ones; without the
    # example it checks only those two, and says so.
    just build-e2e
    just build-memlock
    just build-locks
    just build-bpf-helper
    just build-partition-helper
    (cd src/play_launch && cargo build --release --example e2e_rclrs_listener 2>&1 | tail -1)


# Run all tests — parser unit + all integration including Autoware (~30s)
test-all:
    #!/usr/bin/env bash
    set -e
    echo "=== C++ build check ==="
    source /opt/ros/{{ros_distro}}/setup.bash
    colcon build --packages-select play_launch_msgs play_launch_container --symlink-install --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1
    echo ""
    echo "=== C++ unit tests ==="
    just test-cpp
    echo ""
    echo "=== Parser IR suite (--features ir) ==="
    just test-ir
    echo ""
    echo "=== Engine verdicts against ros-contract's Lean checker ==="
    just test-lean-rta
    echo ""
    just build-test-fixtures
    echo ""
    # Collect the parity result rather than aborting on it (`set -e` is on),
    # so a parity failure does not hide the test suites behind it — and vice
    # versa. Both are reported, and either one fails the recipe.
    parity=0
    ptlog=$(mktemp -t play_launch_parity.XXXXXX)
    just test-parity 2>&1 | tee "$ptlog"
    parity=${PIPESTATUS[0]}
    echo ""
    stock=0
    just test-stock-parity || stock=$?
    echo ""
    suites=0
    just _run-suites all || suites=$?
    # Parity runs FIRST, so its skips have scrolled past by the time the
    # skipped-test report prints. Repeat them there — a gate that quietly
    # stopped running is the failure this whole recipe is guarding against,
    # and it must not be visible only in scrollback.
    if grep -qE "^[[:space:]]*SKIP: parity" "$ptlog"; then
        grep -E "^[[:space:]]*SKIP: parity" "$ptlog" | sed 's/^[[:space:]]*/        1 /'
    fi
    rm -f "$ptlog"
    if [ "$parity" -ne 0 ]; then
        echo ""
        echo "Cross-parser parity FAILED — see the 'parity/' section above." >&2
    fi
    if [ "$stock" -ne 0 ]; then
        echo ""
        echo "Stock parity FAILED — see 'stock parity:' above." >&2
    fi
    exit $(( parity != 0 || stock != 0 || suites != 0 ))

# Internal: run every test suite ONCE, and derive both the console output and
# the skipped-test report from that single pass. `mode` is `fast` or `all`.
#
# Why one pass. The report needs each test's stdout, because a self-skipping
# test is a PASS that printed a reason. The obvious way to get it,
# `--no-capture`, forces `--test-threads 1` and would serialize the integration
# suite; the earlier version dodged that by running every suite a SECOND time,
# which doubled the slowest part of `test-all`. `--success-output final` gives
# the same stdout without serializing, so the run is teed to a log the report
# reads afterwards and filtered for the console.
#
# The filter exists because `--success-output` prints a harness block for
# every passing test ("running 1 test" / "test … ok" / "test result: ok"),
# which is ~900 blocks of nothing. Dropping exactly those lines leaves the
# PASS/FAIL lines, the summaries, real failure output — and the SKIP messages,
# which now appear inline where they happen instead of only in a trailing
# report.
# Modes: `fast` (`just test`), `all` (`just test-all`), and for CI's parallel
# jobs `unit` (the unit suites and the wheel's entry point) and `integration`
# (the fast integration set alone). `partition` (`count:K/N`) gives one CI
# shard its part of the integration set; the N shards together run exactly
# the set `fast` runs, so no test is dropped by splitting.
_run-suites mode="fast" partition="":
    #!/usr/bin/env bash
    # Deliberately no `set -e`/`set -u`: this recipe collects failures across
    # suites and reports them together, and ROS's own setup.bash reads unbound
    # variables, so `-u` kills it on line 8.
    # `just` runs each recipe in its OWN shell, so the ROS environment the
    # caller sourced is NOT inherited here. Six play_launch unit tests need it
    # and fail without it — which is exactly how this recipe behaved the first
    # time it ran. Source it here rather than relying on the caller.
    source /opt/ros/{{ ros_distro }}/setup.bash
    [ -f install/setup.bash ] && source install/setup.bash
    log=$(mktemp -t play_launch_suites.XXXXXX)
    trap 'rm -f "$log"' EXIT
    failed=0

    run() {
        local label="$1" dir="$2"; shift 2
        echo "=== $label ==="
        (cd "$dir" && cargo nextest run "$@" \
             --no-fail-fast --failure-output final --success-output immediate) 2>&1 \
          | tee -a "$log" \
          | grep -avE '^[[:space:]]*(running [0-9]+ tests?|test [^[:space:]]+ \.\.\. ok|test result: ok\.)'
        local rc=${PIPESTATUS[0]}
        [ "$rc" = 0 ] || failed=1
        echo ""
    }

    if [ "{{ mode }}" != "integration" ]; then
    run "Parser unit tests" src/ros-launch-resolve/parser -p play_launch_parser
    run "play_launch unit tests" src/play_launch --lib
    run "ros-launch-resolve unit tests (layer 2)" src/ros-launch-resolve -p ros-launch-resolve -p ros-launch-rt-engine
    # The wheel's entry point: which ROS distribution payload it runs (phase 92).
    echo "=== Wheel entry point (pytest) ==="
    python3 -m pytest -q tests/python 2>&1 | tee -a "$log" | tail -3
    [ "${PIPESTATUS[0]}" = 0 ] || failed=1
    echo ""
    fi
    part=()
    [ -n "{{ partition }}" ] && part=(--partition "{{ partition }}")
    if [ "{{ mode }}" = "all" ]; then
        run "Integration tests (all)" tests
    elif [ "{{ mode }}" != "unit" ]; then
        run "Integration tests (fast{{ if partition != "" { ", " + partition } else { "" } }})" tests \
            -E 'not binary(autoware) & not binary(io_stress) & not binary(rt_workspace) & not test(/launch/)' \
            "${part[@]}"
    fi

    # A test that skips still reports PASSED, so a guard that starts always
    # skipping is invisible unless it is named here. 27 of 108 integration
    # tests once skipped this way, concealing 4 real failures.
    echo "=== Silently-skipped tests ==="
    skips=$(grep -ahiE "^[[:space:]]*(SKIP|Skipping|skip):" "$log" | sed 's/^[[:space:]]*//' | sort | uniq -c) || true
    if [ -n "$skips" ]; then echo "$skips" | sed 's/^/  /'; else echo "  none"; fi

    # Anti-regression: a skip message the report cannot match is worse than no
    # message, because it reads as a plain pass. Catch the wrong form here
    # rather than after it has hidden a gate.
    bad=$(grep -rn "eprintln!\|println!" src/play_launch/src tests/tests tests/src 2>/dev/null \
          | grep -i "skip" | grep -viE "(SKIP|skip|Skipping):") || true
    if [ -n "$bad" ]; then
        echo ""
        echo "ERROR: skip messages the report cannot match (use 'SKIP: <test>: <reason>'):" >&2
        echo "$bad" | sed 's/^/  /' >&2
        failed=1
    fi

    exit "$failed"

# Run parser unit tests only
test-unit:
    #!/usr/bin/env bash
    set -e
    cd src/ros-launch-resolve/parser
    cargo nextest run -p play_launch_parser --no-fail-fast --failure-output final

# Run the parser's IR suite (`--features ir`, 43 tests not built by default).
#
# It has its own recipe because nothing ran it: the feature is off by default,
# so `cargo test -p play_launch_parser` never compiles `ir_builder.rs` or
# `ir_evaluator.rs`, and both sat uncompilable on `main` for as long as it took
# someone to add a field to `LaunchTraverser` (`dropped_actions`, the `<timer>`
# work). One of the two files had even been updated to READ the new field while
# its initializer was never given one — a half-finished edit that no default
# build could see. `test-all` calls this so a feature-gated module cannot rot
# behind a green summary again.
#
# Run the parser IR suite (`--features ir`, 43 tests, off by default)
test-ir:
    #!/usr/bin/env bash
    set -e
    cd src/ros-launch-resolve/parser
    cargo nextest run -p play_launch_parser --features ir --no-fail-fast --failure-output final

# The response-time engine's bounded verdicts, checked by ros-contract's Lean checker
# (#34): every claim on the bounded-check domain must be `bounded` by
# `lake exe rta-check`, whose answer `answer_sound` proves. Needs the
# executable built in ros-contract's `proofs/` (`lake build rta-check`); name it with
# RTA_CHECK, or set RLM_PROOFS to that `proofs/` directory. Without it the
# cases are written to tmp/rta_check_cases.jsonl and the check says SKIP.
test-lean-rta:
    #!/usr/bin/env bash
    set -e
    exe="${RTA_CHECK:-${RLM_PROOFS:-$HOME/repos/ros-launch-manifest/proofs}/.lake/build/bin/rta-check}"
    mkdir -p tmp
    cases="$PWD/tmp/rta_check_cases.jsonl"
    cd src/ros-launch-resolve
    if [ -x "$exe" ]; then
        RTA_CHECK="$exe" RTA_CHECK_CASES="$cases" \
            cargo test -p ros-launch-rt-engine --test lean_certificates -- --nocapture
        # A plan's own certificates, through `check`'s path.
        RTA_CHECK="$exe" cargo test -p ros-launch-resolve --lib -- --nocapture the_lean_checker composables_run_by_rank
    else
        echo "SKIP: lean-rta: no rta-check executable at $exe; cases written to $cases, not checked"
        env -u RTA_CHECK RTA_CHECK_CASES="$cases" \
            cargo test -p ros-launch-rt-engine --test lean_certificates -- --nocapture
        env -u RTA_CHECK -u RLM_PROOFS \
            cargo test -p ros-launch-resolve --lib -- --nocapture the_lean_checker composables_run_by_rank
    fi

# Every submodule pin is on its tracking branch on the remote (CI runs it).
check-submodule-pins:
    scripts/check_submodule_pins.sh

# Each surviving mutant is a change to `rt-engine` no test notices. Needs
# `cargo install cargo-mutants`. The copies go to a directory outside this
# repository on purpose: a copy under `tmp/` reads the colcon-generated
# `.cargo/config.toml`, whose shared `target-dir` makes the parallel jobs
# overwrite each other's binaries and the result meaningless.
#
# Mutation testing of the response-time arithmetic (issue #0127).
mutants-engine jobs="6":
    #!/usr/bin/env bash
    set -e
    command -v cargo-mutants >/dev/null || { echo "cargo-mutants is not installed: cargo install cargo-mutants"; exit 1; }
    out="$PWD/tmp/mutants"
    scratch=$(mktemp -d)
    trap 'rm -rf "$scratch"' EXIT
    cd src/ros-launch-resolve
    TMPDIR="$scratch" cargo mutants -p ros-launch-rt-engine \
        -f rt-engine/src/lib.rs -f rt-engine/src/cluster.rs \
        -j {{jobs}} -o "$out"
    echo "missed mutants: $out/mutants.out/missed.txt"

# Bump the pinned `ros-contract` tag (the repository was ros-launch-manifest;
# its crates keep the ros-launch-manifest-* names) everywhere it is named.
#
#     just bump-manifest v0.1.7
#
# THREE manifests name the tag and must move together: `src/play_launch`,
# `src/ros-launch-resolve` and `tests`. Naming the same tag is what makes cargo
# resolve ONE instance of the crate; two revisions would give two same-named
# packages from different sources, and `SystemModel` would become two
# incompatible types.
#
# `tests/` is the one that drifts unnoticed — it sat at v0.1.0 for five tags,
# because it uses the crate for one call (`fixture_dir()`) and drives
# play_launch as a subprocess, so no types cross the boundary and nothing fails
# to compile. The symptom is silent staleness, not an error. That is the whole
# reason this is a recipe instead of three edits.
#
# The lockfiles are updated and MUST be committed: a clean clone builds from
# the lock, and `--locked` fails against the old revision.
#
# Deliberately does not commit. Review the diff first — this changes what every
# consumer compiles against.
bump-manifest tag:
    #!/usr/bin/env bash
    set -euo pipefail
    # The URL the manifests already name, so a move of the repository
    # (nano-ros #7334) needs one edit there, not one here too.
    REPO="$(grep -m1 -oE 'https://github\.com/[^/"]+/ros-contract\.git' src/play_launch/Cargo.toml)"
    NEW="{{ tag }}"

    # Validate BEFORE editing anything. A bad tag caught here is a no-op; caught
    # after the manifests are rewritten it leaves the tree in the split state
    # this recipe exists to prevent.
    if ! git ls-remote --exit-code --tags "$REPO" "refs/tags/$NEW" >/dev/null 2>&1; then
        echo "ERROR: $REPO has no tag '$NEW'." >&2
        echo "Available:" >&2
        git ls-remote --tags "$REPO" \
          | sed -n 's#.*refs/tags/\(v[^^]*\)$#  \1#p' | sort -V | tail -5 >&2
        exit 1
    fi

    manifests=(src/play_launch/Cargo.toml src/ros-launch-resolve/Cargo.toml tests/Cargo.toml)
    # `|| true`: with `set -e` a non-matching grep would abort here, before
    # anything is printed — which is exactly how the first version of this
    # recipe failed, silently and with no output at all.
    old=$( (grep -h 'ros-contract\.git' "${manifests[@]}" || true) \
          | grep -o 'tag = "[^"]*"' | sed 's/tag = "//; s/"//' \
          | sort -u | paste -sd, - || true)
    echo "ros-launch-manifest: ${old:-<none>} -> $NEW"
    if [ "$old" = "$NEW" ]; then
        echo "(already at $NEW — re-resolving anyway, so a half-applied bump is repaired)"
    fi

    for m in "${manifests[@]}"; do
        # Only rewrite the tag on lines that name THIS repo, so an unrelated
        # git dependency pinned to a same-named tag is left alone.
        sed -i -E '/ros-contract\.git/ s/tag = "[^"]*"/tag = "'"$NEW"'"/g' "$m"
        echo "  manifest: $m"
    done

    # Layer 2 and the test workspace resolve standalone.
    #
    # One package at a time, each tolerated to fail: `tests` depends only on
    # `-check`, so naming all four aborts the whole call. The first version of
    # this recipe fell back to a bare `cargo update` on that failure, which
    # upgraded the ENTIRE dependency graph — 130 lines of unrelated crates for
    # a one-line tag bump. A pin bump must move the pin and nothing else, so
    # there is deliberately no global fallback: if a targeted update does not
    # take, the verification below fails and says so.
    for ws in src/ros-launch-resolve tests; do
        echo "  lock: $ws"
        for pkg in ros-launch-manifest-model ros-launch-manifest-types \
                   ros-launch-manifest-sched ros-launch-manifest-check; do
            (cd "$ws" && cargo update --quiet "$pkg" 2>/dev/null) || true
        done
    done

    # The ROOT workspace CANNOT be resolved by bare cargo: its ROS message
    # crates (`composition_interfaces` and friends) are generated into
    # `build/<pkg>/rosidl_cargo/` and reached through a source replacement
    # colcon supplies at build time. `cargo update` here fails with
    # "no matching package named `composition_interfaces`". So the root lock is
    # refreshed through the sanctioned build, which resolves in the right
    # environment.
    echo "  lock: . (via colcon — the only resolver that sees the ROS crates)"
    just build-rust >/dev/null

    # The invariant, checked rather than assumed: exactly ONE revision, and it
    # is the requested one. This is the failure mode the recipe exists for, so
    # it is verified even when every preceding step reported success.
    echo ""
    bad=0
    for lock in Cargo.lock src/ros-launch-resolve/Cargo.lock tests/Cargo.lock; do
        revs=$(grep -o 'ros-contract\.git?tag=[^#"]*' "$lock" | sed 's/.*tag=//' | sort -u)
        count=$(printf '%s\n' "$revs" | grep -c . || true)
        if [ "$revs" = "$NEW" ]; then
            echo "  ok   $lock -> $NEW"
        elif [ "$count" -gt 1 ]; then
            echo "  SPLIT $lock names $count revisions: $(echo $revs | tr '\n' ' ')" >&2
            bad=1
        else
            echo "  STALE $lock -> ${revs:-<none>} (wanted $NEW)" >&2
            bad=1
        fi
    done
    if [ "$bad" -ne 0 ]; then
        echo "" >&2
        echo "Lockfiles disagree. Do NOT commit this state: two revisions of the same" >&2
        echo "crate become two same-named packages, and SystemModel becomes two" >&2
        echo "incompatible types." >&2
        exit 1
    fi

    echo ""
    echo "Changed:"
    git diff --stat -- '*Cargo.toml' '*Cargo.lock' | sed 's/^/  /'
    echo ""
    echo "Review before committing — a lockfile here also picks up churn that has"
    echo "NOTHING to do with the bump, and it looks identical in a diff:"
    echo "  * [[patch.unused]] blocks — layer 2 and tests/ inherit this repo's"
    echo "    colcon-generated .cargo/config.toml (cargo's config walk ignores"
    echo "    workspace boundaries). Discard those hunks."
    echo "  * ROS message crate versions (std_msgs, diagnostic_msgs, ...) — these"
    echo "    track the ROS install on THIS machine, not the manifest tag."
    echo ""
    echo "Commit the manifests AND the lockfiles together:"
    echo "  git add -- '*Cargo.toml' '*Cargo.lock' && git commit"
    echo "(A clean clone builds from the lock, and --locked fails against the old revision.)"

# Stock parity: does `play_launch resolve` start what stock `ros2 launch`
# would? Unlike test-parity (Rust parser vs our Python parser), the oracle
# here is ROS's own `launch`/`launch_ros`, run with process spawning recorded
# instead of performed, so nothing is ever started. Known differences are
# listed per case in EXPECTED_DIFFS. `just test-stock-parity --file <launch>
# [args]` checks one arbitrary launch file. See tests/stock_parity/README.md.
test-stock-parity *ARGS:
    tests/stock_parity/run.sh {{ ARGS }}

# Cross-parser parity gates: does the Rust parser produce the same SystemModel
# as the Python one, on real launch trees?
#
# Why this is a recipe and not a comment in four fixture justfiles. The gates
# existed and ran only when somebody remembered. In that state one of them
# found #0021 — the Rust parser gave a composable node the CONTAINER's
# namespace where ROS 2 gives it the launch context's, doubling a segment for
# 8 nodes on a real Autoware stack — a defect that had changed the RUNNING
# topology (the model and the live graph were wrong together, so no graph
# check could see it) and had survived every automated check in the repo.
#
# A gate nobody runs is a gate that rots, so `test-all` runs them.
#
# Each fixture is guarded by its OWN precondition and reports `SKIP:` in the
# form the skipped-test report matches, because an Autoware-less machine must
# produce a visible skip rather than a red gate — and a gate that silently
# stops running is exactly what this recipe exists to prevent.
test-parity:
    #!/usr/bin/env bash
    # No `set -e`: gates are collected and reported together.
    set -u
    REPO_ROOT="$(pwd)"
    failed=0
    ran=0

    if [ ! -f "$REPO_ROOT/install/setup.bash" ]; then
        echo "  SKIP: parity: install/setup.bash missing — run 'just build' first"
        exit 0
    fi

    gate() {
        local name="$1" dir="$2" recipe="${3:-compare-dumps}"
        ran=$((ran + 1))
        echo "--- parity/$name"
        if (cd "$dir" && just "$recipe") > "/tmp/parity_$name.log" 2>&1; then
            grep -E "^  (Result|  total)" "/tmp/parity_$name.log" | sed 's/^/  /' || true
        else
            echo "  FAILED — full output:"
            sed 's/^/    /' "/tmp/parity_$name.log"
            failed=1
        fi
        # The recipes leave their models behind; they are build output.
        rm -f "$dir"/model_rust*.yaml "$dir"/model_python*.yaml
    }

    echo "=== Cross-parser parity (SystemModel: Rust vs Python) ==="

    gate simple_test      tests/fixtures/simple_test
    gate container_events tests/fixtures/container_events
    gate global_params    tests/fixtures/global_params

    # Phase 86. A `LifecycleNode` with no `autostart` is valid everywhere; the
    # `autostart` half needs a `launch_ros` that has it (Jazzy), because the
    # Python parser runs the installed one. Asked of `launch_ros` itself, not
    # inferred from $ROS_DISTRO.
    gate lifecycle tests/fixtures/lifecycle
    if (. /opt/ros/{{ros_distro}}/setup.bash && python3 -c \
          'import inspect, sys; from launch_ros.actions import LifecycleNode; sys.exit(0 if "autostart" in inspect.signature(LifecycleNode.__init__).parameters else 1)') \
          >/dev/null 2>&1; then
        gate lifecycle_autostart tests/fixtures/lifecycle compare-dumps-autostart
    else
        echo "  SKIP: parity/lifecycle_autostart: the installed launch_ros (${ROS_DISTRO:-{{ros_distro}}}) has no LifecycleNode autostart — Jazzy or later"
    fi

    if [ -d tests/fixtures/rt_workspace/install ]; then
        gate rt_workspace tests/fixtures/rt_workspace
    else
        echo "  SKIP: parity/rt_workspace: fixture not built (cd tests/fixtures/rt_workspace && just build)"
    fi

    # Autoware is the only corpus large enough to have exposed #0021, and the
    # least likely to be present. Its own `check-autoware` exits 1 when the
    # environment is absent, which would read as a parity failure — so the
    # precondition is checked HERE and reported as a skip.
    autoware_reason=""
    if [ ! -f tests/fixtures/autoware/activate_autoware.sh ]; then
        autoware_reason="activate_autoware.sh not present"
    elif ! (cd tests/fixtures/autoware && just check-autoware) >/dev/null 2>&1; then
        autoware_reason="Autoware environment not activatable (see activate_autoware.sh)"
    elif [ ! -d "${MAP_PATH:-$HOME/autoware_map/sample-map-planning}" ]; then
        autoware_reason="map not found at ${MAP_PATH:-$HOME/autoware_map/sample-map-planning}"
    fi
    if [ -n "$autoware_reason" ]; then
        echo "  SKIP: parity/autoware: $autoware_reason"
    else
        gate autoware tests/fixtures/autoware
    fi

    echo ""
    if [ "$failed" -ne 0 ]; then
        echo "Parity: FAILED ($ran gate(s) ran)" >&2
    else
        echo "Parity: ok ($ran gate(s) ran)"
    fi
    exit "$failed"

# Run all integration tests (simple + Autoware)
test-integration:
    #!/usr/bin/env bash
    set -e
    cd tests
    cargo nextest run --no-fail-fast --failure-output final

# Run simple workspace integration tests
test-simple:
    #!/usr/bin/env bash
    set -e
    cd tests
    cargo nextest run -E 'binary(simple_workspace)' --no-fail-fast --failure-output final

# Run Autoware smoke test (health check: node exits + LoadNode failures)
smoke-test-autoware:
    #!/usr/bin/env bash
    set -e
    cd tests
    cargo nextest run -E 'test(smoke_test)' --no-capture

# Run Autoware integration tests
test-autoware:
    #!/usr/bin/env bash
    set -e
    cd tests
    cargo nextest run -E 'binary(autoware)' --no-fail-fast --failure-output final

# Compare Rust vs Python parser outputs — SystemModel shape (Phase 47:
# scripts/compare_records.py + compare_parsers.sh are retired; the
# parser-parity gate runs on the model now, scripts/compare_models.py).
compare-parsers:
    #!/usr/bin/env bash
    set -e
    source /opt/ros/{{ros_distro}}/setup.bash
    source install/setup.bash
    # Put the colcon-built binary ahead of PATH — a stale pip-installed
    # play_launch on the host would otherwise silently win (same fix the
    # fixture justfiles' compare-dumps recipes already apply).
    export PATH="$(pwd)/install/play_launch/lib/play_launch:$PATH"
    export PYTHONPATH="$(pwd)/python:$PYTHONPATH"
    TMPDIR=$(mktemp -d)
    trap "rm -rf $TMPDIR" EXIT
    FAILED=0
    for case in \
        "tests/fixtures/simple_test/launch/pure_nodes.launch.xml:Simple nodes" \
        "tests/fixtures/simple_test/launch/composition.launch.xml:Composable nodes" \
    ; do
        file="${case%%:*}"
        desc="${case##*:}"
        echo "----------------------------------------"
        echo "Test: $desc ($file)"
        {{resolve_bin}} resolve --parser rust -o "$TMPDIR/rust.yaml" "$file"
        {{resolve_bin}} resolve --parser python -o "$TMPDIR/python.yaml" "$file"
        if python3 scripts/compare_models.py "$TMPDIR/rust.yaml" "$TMPDIR/python.yaml"; then
            echo "PASS: $desc"
        else
            echo "FAIL: $desc"
            FAILED=1
        fi
        echo ""
    done
    exit $FAILED

# Compare scope tables between Rust and Python parsers
compare-scopes PKG LAUNCH *ARGS:
    #!/usr/bin/env bash
    set -e
    source /opt/ros/{{ros_distro}}/setup.bash
    source install/setup.bash
    TMPDIR=$(mktemp -d)
    trap "rm -rf $TMPDIR" EXIT
    # Driven through the layer-2 binary because this is a parser-parity
    # harness that must not need a ROS runtime; `play_launch dump` is the
    # same verb over the same implementation. It emits the SystemModel now
    # that record.json is retired (Phase 47.B2) — hence `.yaml`, which
    # compare_scopes.py adapts.
    echo "=== Dumping with Rust parser ==="
    {{resolve_bin}} dump -o "$TMPDIR/rust.yaml" launch {{PKG}} {{LAUNCH}} {{ARGS}}
    echo "=== Dumping with Python parser ==="
    {{resolve_bin}} dump -o "$TMPDIR/python.yaml" launch --parser python {{PKG}} {{LAUNCH}} {{ARGS}}
    echo "=== Comparing scopes ==="
    python3 scripts/compare_scopes.py "$TMPDIR/rust.yaml" "$TMPDIR/python.yaml"

# Benchmark Rust vs Python parser performance
benchmark-parsers ITERATIONS="5":
    #!/usr/bin/env bash
    set -e
    source /opt/ros/{{ros_distro}}/setup.bash
    source install/setup.bash
    ITERATIONS={{ITERATIONS}} ./scripts/benchmark_parsers.sh

# Run checks (clippy + rustfmt check + ruff + cpplint + clang-format)
#
# EVERY step runs, even after one fails. `set -e` used to abort here, and the
# step order decided what got checked: a missing `ruff` module — a linter that
# is not even this project's code — took the web-UI lint, the layer-2 isolation
# gate, the field census, the RT doc gate and the phase-78 gate
# with it, and the recipe exited 1 having silently skipped six gates. The exit
# code was right and told you almost nothing.
#
# So failures ACCUMULATE and are summarised at the end. A tool that is not
# installed is reported separately from a check that failed, because they call
# for different actions: MISSING is the machine, FAILED is the code. Missing
# tools do not fail the recipe — the same ruling as `test-all`'s
# "Silently-skipped tests" summary and the parity gates' `SKIP:` lines, which
# exist so an unrunnable gate is VISIBLE rather than either green or red. A
# missing tool that stayed silent is the bug being fixed; one that is announced
# every run is doing its job.
check:
    #!/usr/bin/env bash
    # No `set -u`: colcon's own `install/setup.bash` reads `$COLCON_TRACE`
    # unbound, so `-u` kills the recipe on its first line.
    set -o pipefail
    source install/setup.bash

    failed=()
    failed_cmd=()
    failed_log=()
    missing=()

    # Per-step output lands in `tmp/check/` (gitignored) so the final report can
    # REPRODUCE the failure instead of naming it. Naming it was not enough: the
    # summary printed a label and the actual diagnostic was a few hundred lines
    # back up a stream whose bulk is ambient `[[patch.unused]]` warnings from
    # the colcon-generated `.cargo/config.toml`. On a long check that is not a
    # report, it is a pointer to a scrollback you may no longer have.
    log_dir="tmp/check"
    rm -rf "$log_dir"
    mkdir -p "$log_dir"

    # Drop the ambient noise from a REPORT excerpt — never from the log on disk.
    # Cargo's config walk ignores workspace boundaries, so every cargo
    # invocation in this tree prints one `was not used in the crate graph` line
    # per ROS message crate (dozens) plus a four-line `help:` block. CLAUDE.md's
    # standing ruling is that this churn is ambient and discardable; carrying it
    # into the excerpt buries the one line that matters.
    # The ANSI strip is not cosmetic: rustfmt and cargo colour their output even
    # when it is piped, so an un-stripped excerpt arrives as `[31m-fn foo(`,
    # which is exactly the line you most need to read.
    denoise() {
        sed 's/\x1b\[[0-9;]*[A-Za-z]//g; s/\x1b(B//g' "$1" |
            grep -vE 'was not used in the crate graph|^(help|      )' |
            grep -vE '^\s*(Compiling|Checking|Finished|Downloading|Updating|Fresh) ' |
            grep -v '^$'
    }

    # Run a step, capture its output, record it, keep going.
    #
    # Output is TEE'd rather than swallowed: a silent twenty-minute check is its
    # own problem, and `install/setup.bash` having already been sourced means a
    # step's own progress reporting is the only sign it is alive.
    step() {
        local label="$1"; shift
        local slug log
        slug=$(printf '%s' "$label" | tr -cs 'A-Za-z0-9' '-' | tr 'A-Z' 'a-z' | sed 's/^-//; s/-$//')
        log="$log_dir/$slug.log"
        echo ""
        echo "=== $label ==="
        # A pipe under `set -o pipefail`, not `> >(tee ...)`: process
        # substitution leaves tee still writing when the command returns, so
        # the report could read a log the step had not finished producing.
        # With the pipe, tee has exited by the time this `if` is evaluated, and
        # pipefail keeps the step's status rather than tee's.
        if "$@" 2>&1 | tee "$log"; then
            return 0
        fi
        echo "  FAILED: $label"
        failed+=("$label")
        # Most steps are `bash -c '<script>'`, and `printf %q` on that whole
        # argv produces `bash -c cd\ tests\ \&\&\ cargo\ ...` — pasteable and
        # unreadable. The inner script is what a human wants, and it is
        # pasteable as-is from the repository root.
        if [ "$1" = bash ] && [ "$2" = "-c" ]; then
            failed_cmd+=("$3")
        else
            failed_cmd+=("$*")
        fi
        failed_log+=("$log")
        return 0
    }

    # Same, for a step whose external tool may not be installed. The tool's
    # ABSENCE is not a failure; its verdict is.
    step_tool() {
        local label="$1" tool="$2"; shift 2
        if ! command -v "$tool" >/dev/null 2>&1; then
            echo ""
            echo "=== $label ==="
            echo "  SKIPPED: $tool is not installed (see \`just install-deps\`)"
            missing+=("$label ($tool)")
            return 0
        fi
        step "$label" "$@"
    }

    step "play_launch (clippy)" \
        bash -c 'cd src/play_launch && cargo clippy --all-targets --all-features -- -D warnings'

    step "play_launch (rustfmt)" \
        bash -c 'cd src/play_launch && cargo +nightly fmt --check'

    step "play_launch_parser (clippy + rustfmt)" \
        bash -c 'cd src/ros-launch-resolve/parser && just check'

    # The resolve/cli workspace had no rustfmt gate, and nine files drifted
    # from the nightly style its rustfmt.toml asks for.
    step "ros-launch-resolve (rustfmt)" \
        bash -c 'cd src/ros-launch-resolve && cargo +nightly fmt --check'

    # Nothing ran clippy on the resolver, and fourteen lints had piled up.
    step "ros-launch-resolve (clippy)" \
        bash -c 'cd src/ros-launch-resolve && cargo clippy -p ros-launch-resolve -p ros-launch-rt-engine --all-targets -- -D warnings'

    # `tests/` is excluded from the root workspace, so nothing here reached it
    # and 55 sites across 26 files had drifted from the root `rustfmt.toml`.
    # That is not cosmetic: the next person to run `cargo fmt` there gets a
    # 26-file diff mixed into whatever they were actually changing. Note
    # `+nightly` — the config asks for `format_code_in_doc_comments` and
    # `imports_granularity`, which stable rustfmt ignores with a warning, so
    # formatting this crate with stable produces a DIFFERENT result that this
    # gate would then reject.
    step "play-launch-tests (clippy + rustfmt)" \
        bash -c 'cd tests && cargo +nightly fmt --check && cargo clippy --all-targets -- -D warnings'

    # The E2E preload library: its own workspace, so nothing above reaches it.
    # Its unit tests run here too, in both CRC builds, because the frame
    # format is a contract with a receiver on another machine.
    step "play_launch_e2e (clippy + rustfmt + tests)" \
        bash -c 'cd src/play_launch_e2e && cargo +nightly fmt --check && cargo clippy --all-targets -- -D warnings && cargo test -q && cargo test -q --features crc32c'
    # The crate an rclrs node reads its verdict through: standalone too.
    step "play_launch_e2e_sys (clippy + rustfmt + tests)" \
        bash -c 'cd src/play_launch_e2e_sys && cargo +nightly fmt --check && cargo clippy --all-targets -- -D warnings && cargo test -q'

    step "play_launch_bpf_helper (clippy + rustfmt + tests)" \
        bash -c 'cd src/play_launch_bpf_helper && cargo +nightly fmt --check && cargo clippy --all-targets -- -D warnings && cargo test -q'

    step "play_launch_bpf_helper program has no loop (Linux 5.15 refuses one, #229)" \
        just check-bpf-loops

    step "play_launch_partition_helper (clippy + rustfmt + tests)" \
        bash -c 'cd src/play_launch_partition_helper && cargo +nightly fmt --check && cargo clippy --all-targets -- -D warnings && cargo test -q'

    step "play_launch_memlock (clippy + rustfmt + tests)" \
        bash -c 'cd src/play_launch_memlock && cargo +nightly fmt --check && cargo clippy --all-targets -- -D warnings && cargo test -q'

    # The lock measurement library (#124): its test runs the C it ships, in
    # release, since it also measures what each lock and unlock costs.
    step "play_launch_locks (clippy + rustfmt + tests)" \
        bash -c 'cd src/play_launch_locks && cargo +nightly fmt --check && cargo clippy --all-targets -- -D warnings && cargo test -q --release'

    step "Python (ruff)" python3 -m ruff check python/
    # #107: the parity comparator reads a node-keyed param section as that
    # node's only, so a file aimed at the wrong node still fails parity.
    step "Parity comparator self-test" python3 -I scripts/compare_models.py --self-test

    step_tool "C++ (cpplint)" ament_cpplint ament_cpplint {{cpp_packages}}

    # The style is the repository's (scripts/clang-format.yaml), not the
    # installed distribution's: Jazzy's ament_clang_format wraps braces after
    # an enum, Humble's does not (#145).
    step_tool "C++ (clang-format check)" ament_clang_format ament_clang_format --config scripts/clang-format.yaml {{cpp_packages}}

    step "Web UI (html/css/js lint + TypeScript)" just check-web-ui

    step "Web UI TypeScript bindings match the Rust types" just check-bindings

    step "layer-2 isolation" just check-layer2-isolation

    step "Contract field census (nothing new went unread)" just check-field-census

    step "RT scheduling doc drift (issue #0036)" just check-rt-docs


    step "phase 78: a promise is not a period (issue #0056)" just check-sched-rates

    step "phase 98: no retired word in user-facing text" just check-terms
    step "guarantees ledgers: ros-contract's pointers here, and the Linux ledger and page" just check-guarantees
    step "changelog: entries go in changelog.d/, not CHANGELOG.md" just check-changelog

    echo ""
    echo "──────────────────────────────────────────────────────────────────────"
    echo "check report"
    echo "──────────────────────────────────────────────────────────────────────"

    if [ ${#missing[@]} -ne 0 ]; then
        echo ""
        echo "NOT RUN — tool not installed (${#missing[@]}):"
        printf '  - %s\n' "${missing[@]}"
        echo '  These are NOT counted as passing. `just install-deps` installs them;'
        echo '  ament_clang_format ships in the ros-<distro>-ament-clang-format package.'
    fi

    if [ ${#failed[@]} -ne 0 ]; then
        echo ""
        echo "FAILED (${#failed[@]} of the steps that ran):"
        for i in "${!failed[@]}"; do
            echo ""
            echo "  [$((i + 1))/${#failed[@]}] ${failed[$i]}"
            echo "       reproduce: ${failed_cmd[$i]}"
            echo "       full log:  ${failed_log[$i]}"
            echo ""
            # The excerpt is the tail, because a linter prints its verdict last
            # and a compiler prints the first error first — the tail holds the
            # summary line either way ("N warnings emitted", "Diff in ... at
            # line N"). The log is named above for the rest.
            local_lines=$(denoise "${failed_log[$i]}" | wc -l)
            denoise "${failed_log[$i]}" | tail -25 | sed 's/^/       │ /'
            if [ "$local_lines" -gt 25 ]; then
                echo "       └ $((local_lines - 25)) earlier line(s) in ${failed_log[$i]}"
            fi
        done
        echo ""
        echo "Every step ran; the list above is complete, not the first failure."
        exit 1
    fi

    echo ""
    if [ ${#missing[@]} -ne 0 ]; then
        echo "All checks that could run passed (${#missing[@]} not run)."
    else
        echo "All checks passed."
    fi

# Phase 78 / issue #0056: `min_rate_hz` is read in exactly ONE scheduling path,
# and that read is written down.
#
# Phase 78's acceptance list ends with "No `min_rate_hz` read remains in any
# scheduling path of this repository (`git grep ...` returns nothing)". Nothing
# ever ran that grep -- it was a sentence in a roadmap document, and the roadmap
# is deliberately outside `check-rt-docs`'s scope, which reads what a USER reads.
# The claim is now false on purpose: issue #0056 restored one read, because
# phase 78's narrowing had silenced `rate_priority_contradictions`, the one rule
# whose subject IS the authored promises.
#
# So the gate is not "none" but "one, with its reason": it fails when a SECOND
# read appears. One read with a decision behind it is a decision; two is the
# phase being undone one call site at a time.
check-sched-rates:
    python3 scripts/check_sched_rates.py

# ros-contract's guarantees ledger (docs/design/guarantees.toml at the PINNED tag)
# names rules, monitor keys and symbols in this tree as evidence. Each
# consumer resolves its own pointers; this fails when one of play_launch's
# no longer names anything here. Its self-test makes each kind fail first.
#
# play_launch's own ledger, docs/design/linux-guarantees.toml, gives the
# Linux verdict for each of ros-contract's properties plus the host ones; the second
# script checks it against the pinned ros-contract and that docs/guide/guarantees.md
# is what it generates.
# Fold changelog.d/ fragments into CHANGELOG.md's Unreleased section and
# delete them. Run when a release is cut (changelog.d/README.md).
changelog:
    python3 scripts/changelog.py fold

# Fail a branch that adds lines to CHANGELOG.md's Unreleased section instead
# of a changelog.d/ fragment, or a fragment that is not an entry.
check-changelog:
    python3 scripts/changelog.py check

check-guarantees:
    python3 scripts/check_guarantees.py
    python3 scripts/linux_guarantees.py --check

# Regenerate docs/guide/guarantees.md from the guarantees ledgers.
gen-guarantees:
    python3 scripts/linux_guarantees.py

# Phase 98 N5: fail when a word phase 98 retired (rung, ladder,
# severity_levels, scope path, an old rule id, ...) reaches the guides, the
# README, a message the binaries print or the web UI. History (roadmap,
# design, issues, CLAUDE.md) is not scanned. The self-test injects one word
# per scanned kind first, so a scan that stopped seeing a kind fails.
check-terms:
    python3 scripts/check_terms.py --self-test
    python3 scripts/check_terms.py

# Issue #0036: fail when the user-facing docs or help text drift back to the
# phase-38 world. Same shape as the #0015 gate in `commands/cap_status.rs`
# (which greps its own runtime messages for a recommendation they must never
# make): a claim that is FALSE is worse than one that is missing, because a
# reader acts on it — they `sudo` when `play_launch setcap` was the answer, or
# they never try a reservation because a guide told them it does not exist.
#
# Scope is deliberately narrow: what a USER reads. `docs/guide/` plus the two
# CLIs' clap definitions. Roadmap entries and dated specs are excluded on
# purpose — they are records of what was decided then, and stamping them
# superseded is the right fix there, not rewriting them.
#
# Each pattern is tight rather than clever. A loose "needs root" would fire on
# `scripts/provision_rt_cpuset.sh`, which genuinely does need root, and a gate
# that cries wolf gets deleted.
check-rt-docs:
    #!/usr/bin/env bash
    set -uo pipefail

    scope=(docs/guide src/play_launch/src/cli src/ros-launch-resolve/cli/src)
    fail=0

    # $4 (optional) exempts lines that match it. Explaining why a mechanism was
    # REPLACED is the opposite of drifting back to it, and a gate that forbids
    # naming the old thing forbids the explanation too.
    check() {
        local label="$1" pattern="$2" why="$3" exempt="${4:-}"
        local hits
        hits=$(grep -rniE "$pattern" "${scope[@]}" 2>/dev/null || true)
        if [ -n "$hits" ] && [ -n "$exempt" ]; then
            hits=$(printf '%s\n' "$hits" | grep -viE "$exempt" || true)
        fi
        if [ -n "$hits" ]; then
            echo "FAIL: $label"
            echo "$hits" | sed 's/^/    /'
            echo "  why: $why"
            echo ""
            fail=1
        fi
    }

    # The apply layer is sched_setattr(2) (src/play_launch/src/sched.rs:11-13).
    # sched_setscheduler(2) cannot express SCHED_DEADLINE, uclamp, or any
    # sched_flags value -- which is the whole reason the syscall was changed.
    check "the apply layer does not call sched_setscheduler(2)" \
        'sched_setscheduler' \
        "the policy syscall is sched_setattr(2); see docs/guide/rt-scheduling.md 2.4" \
        'sched_setattr|(not|never|rather than|instead of) .{0,20}sched_setscheduler'

    # RT scheduling is applied through play_launch_rt_helper (CAP_SYS_NICE),
    # granted by `play_launch setcap`. Root is only the fallback when no helper
    # is capped. This pattern requires the claim to be adjacent -- "not root"
    # and "no root/sudo needed" are the truthful phrasings and must still pass.
    check "RT scheduling is not claimed to need root" \
        '(\brt\b|real-?time|--sched|scheduling|SCHED_)[^.]{0,60}(needs|requires|need|require) (root|sudo)' \
        "RT applies through the capped play_launch_rt_helper; root is the fallback"

    # Phase 60 shipped SCHED_DEADLINE (SchedPolicy::Deadline + Reservation
    # { runtime, deadline, period }), under `reservations: required`.
    check "SCHED_DEADLINE is not claimed to be unapplied" \
        'SCHED_DEADLINE[^.]{0,40}(is )?(not|never)( yet)? (applied|implemented|supported|available)|no SCHED_DEADLINE|SCHED_DEADLINE[^.]{0,30}(deferred|not yet)' \
        "phase 60 derives and applies it; see docs/guide/rt-scheduling.md 1.2.2"

    if [ "$fail" -ne 0 ]; then
        echo "RT scheduling documentation has drifted from the code (issue #0036)."
        echo "Fix the text, or -- if the CODE changed -- update this gate with it."
        exit 1
    fi
    echo "  ok: 3 claims checked across ${#scope[@]} paths"

# Phase 70: fail when a contract field becomes one that NOTHING reads.
#
# The grammar table says which keys are legal. It cannot say which are acted
# on, and that difference is where this campaign's recurring defect lives:
# `semantics: age`, an endpoint's `jitter`, `lifespan` and `max_response` were
# each declared, parsed, copied into the model — and read by no rule, no
# mapper and no monitor. Every one was found by hand, after shipping.
#
# The baseline is a list of accepted debts, not an exemption list. An empty
# file is the right end state.
#
# nano-ros is graded as it is on its `main`, the tree CI checks out, never a
# sibling working tree: `../nano-ros` may be on a feature branch, behind, or
# someone else's checkout, and a field it reads only on `main` then grades as
# write-only. So unless PLAY_LAUNCH_FIELD_CENSUS_NANO_ROS names a tree, this
# keeps its own shallow clone in external/nano-ros and moves it to the tip of
# `main` first. Offline, it grades what that clone already holds and says so.
check-field-census:
    #!/usr/bin/env bash
    set -euo pipefail
    if [ -z "${PLAY_LAUNCH_FIELD_CENSUS_NANO_ROS:-}" ]; then
        dir=external/nano-ros
        # A fixed URL, not origin's owner (a fork's clone would look for a
        # nano-ros of its own); PLAY_LAUNCH_NANO_ROS_URL moves it after the
        # org move (nano-ros #7334).
        url="${PLAY_LAUNCH_NANO_ROS_URL:-https://github.com/NEWSLabNTU/nano-ros.git}"
        if [ ! -d "$dir/.git" ]; then
            git clone -q --depth 1 --branch main "$url" "$dir" \
                || { echo "check-field-census: cannot clone nano-ros" >&2; exit 2; }
        elif git -C "$dir" fetch -q --depth 1 origin main; then
            git -C "$dir" checkout -q --detach FETCH_HEAD
        else
            echo "check-field-census: offline; grading nano-ros at $(git -C "$dir" rev-parse --short HEAD)" >&2
        fi
        export PLAY_LAUNCH_FIELD_CENSUS_NANO_ROS="$dir"
    fi
    ./scripts/field_census.py --check

# RFC-0060 layer-2 isolation gate: prove ros-launch-resolve still builds and
# resolves with NO ROS installation. The script strips the environment itself,
# so this is safe to run from a sourced shell -- that is the point, since every
# shell that would notice a regression has ROS sourced and would not notice.
# Phase 55 W1's acceptance criterion; useful on its own whether or not the
# merge happens.
check-layer2-isolation:
    ./src/ros-launch-resolve/scripts/check-layer2-isolation.sh

# Generate TypeScript bindings from Rust types (ts-rs)
generate-bindings:
    #!/usr/bin/env bash
    set -e
    source /opt/ros/{{ros_distro}}/setup.bash
    source install/setup.bash
    echo "Generating TypeScript bindings..."
    # JSON carries every integer as a number; ts-rs would say `bigint`.
    (cd src/play_launch && TS_RS_LARGE_INT=number cargo test --features bindings -- export_bindings)
    echo "Generated $(ls src/play_launch/bindings/*.ts | wc -l) type files in src/play_launch/bindings/"

# Fail when the committed TypeScript bindings (src/play_launch/bindings/)
# differ from what the Rust types generate (phase 105 W2). The web UI's
# typecheck reads those files, so a stale one checks the JS against a
# payload the server no longer sends. Regenerates in place: on a failure the
# diff is the fix, to review and commit.
check-bindings:
    #!/usr/bin/env bash
    set -e
    source /opt/ros/{{ros_distro}}/setup.bash
    source install/setup.bash
    (cd src/play_launch && TS_RS_LARGE_INT=number cargo test --lib --features bindings -- export_bindings >/dev/null)
    # Against the index, not HEAD, so staged bindings pass before the commit:
    # what matters is that the regenerated files are the ones to be
    # committed.
    changed=$( (git diff --name-only -- src/play_launch/bindings;
                git ls-files --others --exclude-standard -- src/play_launch/bindings) )
    if [ -n "$changed" ]; then
        echo "TypeScript bindings are stale; regenerated, review and commit:"
        echo "$changed"
        git --no-pager diff --stat -- src/play_launch/bindings
        exit 1
    fi
    echo "bindings match the Rust types ($(ls src/play_launch/bindings/*.ts | wc -l) files)"

# Check Web UI (HTML, CSS, JavaScript, TypeScript types)
check-web-ui:
    #!/usr/bin/env bash
    set -e

    # `npm ci` (not `install`): it installs exactly what package-lock.json
    # pins, so a lint failure is always our code and never a dependency that
    # drifted underneath us. Skipped entirely when node_modules is present —
    # which is what CI's cache restores.
    if [ ! -d "node_modules" ]; then
        echo "Installing Node.js dependencies..."
        npm ci
    fi

    echo "=== Web UI lint ==="
    npm run lint:html
    npm run lint:css
    npm run lint:js

    echo ""
    echo "=== TypeScript type check ==="
    npm run typecheck

    echo ""
    echo "=== Web UI unit tests (tests/web) ==="
    npm run test:web

# C++ packages to lint/format
cpp_packages := "src/play_launch_container"

# Format code (Rust + Python + C++)
format:
    #!/usr/bin/env bash
    (cd src/play_launch && cargo +nightly fmt)
    (cd src/ros-launch-resolve/parser && cargo +nightly fmt)
    (cd src/ros-launch-resolve && cargo +nightly fmt)
    ruff format python/
    ament_clang_format --reformat --config scripts/clang-format.yaml {{cpp_packages}}

# Run format and check
quality:
    #!/usr/bin/env bash
    set -e
    echo "Running format..."
    just format
    echo "Running checks..."
    just check

# Run Autoware planning simulation using the project build
run-autoware *ARGS:
    #!/usr/bin/env bash
    set -e
    source tests/fixtures/autoware/activate_autoware.sh
    source install/setup.bash
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export DISPLAY=${DISPLAY:-:1}
    ros2 run play_launch play_launch launch \
        --web-addr 0.0.0.0:8080 \
        {{ARGS}} \
        autoware_launch planning_simulator.launch.xml \
        map_path:="$HOME/autoware_map/sample-map-planning" \
        vehicle_model:=sample_vehicle \
        sensor_model:=sample_sensor_kit

# Profile play_launch during Autoware execution (default DDS config)
profile-autoware:
    scripts/profile_autoware.sh

# Profile play_launch with optimized CycloneDDS config
profile-autoware-tuned:
    scripts/profile_autoware.sh --dds-tuned

# Check version consistency across all files
version-check:
    python3 scripts/bump_version.py --check

# Bump version (patch, minor, or major)
bump-version TYPE:
    python3 scripts/bump_version.py {{TYPE}}

# Set explicit version
set-version VERSION:
    python3 scripts/bump_version.py --set {{VERSION}}
