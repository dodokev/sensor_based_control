#!/usr/bin/env bash
set -euo pipefail

# This branch targets ROS 2 Kilted.
ROS_DISTRO="kilted"
WORKSPACE_ROOT="${1:-$HOME/ros2_ws}"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_DIR="${WORKSPACE_ROOT}/src"
ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"

if [[ ! -f "${ROS_SETUP}" ]]; then
  echo "ROS 2 ${ROS_DISTRO} is not installed at /opt/ros/${ROS_DISTRO}." >&2
  echo "Install ROS 2 ${ROS_DISTRO} first; see the README for the full apt command." >&2
  exit 1
fi

sudo apt-get update
sudo apt-get install -y \
  build-essential \
  git \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool

sudo rosdep init 2>/dev/null || true
source "${ROS_SETUP}"
rosdep update

mkdir -p "${SRC_DIR}"
# Import every repository listed in dependencies.repos before resolving package manifests.
vcs import --recursive "${SRC_DIR}" < "${REPO_ROOT}/dependencies.repos"

# Install dependencies for all packages in the workspace, including imported repositories.
# --continue-on-error is rosdep's -r option; --dependency-types takes separate values.
rosdep install \
  --from-paths "${SRC_DIR}" \
  --ignore-src \
  --rosdistro "${ROS_DISTRO}" \
  --dependency-types build build_export exec test \
  --default-yes \
  --continue-on-error

echo "Dependencies installed. Build with: cd '${WORKSPACE_ROOT}' && colcon build --symlink-install"
