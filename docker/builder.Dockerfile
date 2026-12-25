# Pre-built CI image for play_launch builds, tests, and wheel releases.
# Contains one ROS 2 distribution, Rust, and all build/test/lint dependencies.
# The distribution is a build argument: ROS_DISTRO=humble on Ubuntu 22.04 (the
# default, which every gated job uses) or ROS_DISTRO=jazzy on Ubuntu 24.04
# (the `jazzy` job). The release ships payloads for both, so both are built.
#
# Rebuild when:
#   - ROS2 packages are added/changed in CMakeLists.txt or package.xml
#   - Rust toolchain version needs updating
#   - Build tool versions change (colcon-cargo-ros2, uv, just, etc.)
#
# The image is built and pushed by .github/workflows/builder-image.yml
# and consumed by .github/workflows/ci.yml and release-wheel.yml.
#
# Manual build (amd64 only, for testing):
#   docker build -f docker/builder.Dockerfile -t play-launch-builder:humble .
#   docker build -f docker/builder.Dockerfile -t play-launch-builder:jazzy \
#     --build-arg UBUNTU=24.04 --build-arg ROS_DISTRO=jazzy .

ARG UBUNTU=22.04
FROM ubuntu:${UBUNTU}

ARG ROS_DISTRO=humble
# The scripts and justfile read ROS_DISTRO to pick /opt/ros/<distro>.
ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=${ROS_DISTRO} \
    PIP_BREAK_SYSTEM_PACKAGES=1
# PIP_BREAK_SYSTEM_PACKAGES: Ubuntu 24.04's Python refuses a system-wide pip
# install (PEP 668) and the image is throwaway, so the tools go in system-wide
# as on 22.04, whose pip ignores the variable.

# ---------------------------------------------------------------------------
# System packages + ROS 2 ($ROS_DISTRO)
# ---------------------------------------------------------------------------
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
      software-properties-common curl git build-essential pkg-config ca-certificates gnupg && \
    curl --proto '=https' --tlsv1.2 -fsSL --retry 5 --retry-all-errors \
      https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
      -o /usr/share/keyrings/ros-archive-keyring.gpg && \
    gpg --show-keys --with-colons /usr/share/keyrings/ros-archive-keyring.gpg \
      | grep -q '^fpr:*C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654:' \
      || { echo 'error: ros.key is not the ROS 2 key C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654' >&2; exit 1; } && \
    echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $VERSION_CODENAME) main" \
      > /etc/apt/sources.list.d/ros2.list && \
    apt-get update && \
    apt-get install -y --no-install-recommends \
      python3-pip python3-dev python3-venv python3-colcon-common-extensions \
      ros-${ROS_DISTRO}-ros-base \
      ros-${ROS_DISTRO}-ament-index-python \
      ros-${ROS_DISTRO}-launch \
      ros-${ROS_DISTRO}-rcl \
      ros-${ROS_DISTRO}-rcutils \
      ros-${ROS_DISTRO}-rmw \
      ros-${ROS_DISTRO}-rosidl-typesupport-c \
      ros-${ROS_DISTRO}-composition-interfaces \
      ros-${ROS_DISTRO}-rcl-interfaces \
      ros-${ROS_DISTRO}-builtin-interfaces \
      ros-${ROS_DISTRO}-action-msgs \
      ros-${ROS_DISTRO}-unique-identifier-msgs \
      ros-${ROS_DISTRO}-rosgraph-msgs \
      ros-${ROS_DISTRO}-example-interfaces \
      ros-${ROS_DISTRO}-test-msgs \
      ros-${ROS_DISTRO}-rclcpp-components \
      ros-${ROS_DISTRO}-class-loader \
      ros-${ROS_DISTRO}-ament-index-cpp \
      ros-${ROS_DISTRO}-ros2launch \
      ros-${ROS_DISTRO}-demo-nodes-cpp \
      ros-${ROS_DISTRO}-demo-nodes-py \
      ros-${ROS_DISTRO}-action-tutorials-cpp \
      ros-${ROS_DISTRO}-lifecycle \
      ros-${ROS_DISTRO}-composition \
      ros-${ROS_DISTRO}-ament-cpplint \
      ros-${ROS_DISTRO}-ament-clang-format \
      clang \
      llvm \
      libclang-dev \
      libz3-dev && \
    rm -rf /var/lib/apt/lists/*

# Node.js for the web UI lint + typecheck run by `just check`.
# NodeSource, not apt: jammy ships Node 12, on which the tooling fails inside
# its own minified dependencies.
RUN curl -fsSL https://deb.nodesource.com/setup_22.x | bash - && \
    apt-get install -y --no-install-recommends nodejs && \
    rm -rf /var/lib/apt/lists/* && \
    node --version && npm --version

# ---------------------------------------------------------------------------
# Rust (stable)
# ---------------------------------------------------------------------------
ENV RUSTUP_HOME=/usr/local/rustup \
    CARGO_HOME=/usr/local/cargo \
    PATH=/usr/local/cargo/bin:$PATH
# The version MUST match rust-toolchain.toml. Installing `stable` here is what
# let the image drift ahead of developer machines on every rebuild, so a lint
# gate could pass locally and fail in CI. Bump both in the same commit.
RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | \
    sh -s -- -y --default-toolchain 1.97.1 --profile minimal && \
    rustup component add clippy rustfmt && \
    rustup toolchain install nightly --profile minimal --component rustfmt && \
    rustc --version

# ---------------------------------------------------------------------------
# cargo-nextest (test runner)
# ---------------------------------------------------------------------------
RUN cargo install cargo-nextest --locked

# ---------------------------------------------------------------------------
# Python build/lint tools
# ---------------------------------------------------------------------------
RUN pip3 install --no-cache-dir 'colcon-cargo-ros2==0.5.1' 'cargo-ament-build>=0.1.11' build 'wheel>=0.40' ruff

# ---------------------------------------------------------------------------
# just (command runner)
# ---------------------------------------------------------------------------
# Pinned: without --tag the script asks the GitHub API for the latest
# release, an unauthenticated call that is rate-limited per IP and fails the
# build with a bare 403.
RUN curl --proto '=https' --tlsv1.2 -sSf https://just.systems/install.sh | \
    bash -s -- --tag 1.50.0 --to /usr/local/bin

# ---------------------------------------------------------------------------
# uv (fast Python package installer / wheel builder)
# ---------------------------------------------------------------------------
RUN curl -LsSf https://astral.sh/uv/install.sh | env UV_INSTALL_DIR=/usr/local/bin sh

WORKDIR /workspace
