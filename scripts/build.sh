#!/usr/bin/env bash
# Builds the ROS 2 packages of the workspace (colcon build), from any folder.
#   - with ROS 2 installed (container, Ubuntu 24.04): builds here
#   - without ROS 2 (e.g. the Fedora host): builds in the Doublure container
# Extra arguments go to colcon, e.g.: scripts/build.sh --packages-select doublure_description
set -euo pipefail

REPO="$(realpath "$(dirname "$(realpath "$0")")/..")"

if ! command -v colcon >/dev/null && [ ! -d /opt/ros ]; then
  # No ROS 2 here: run this same script in the container
  if docker ps --format '{{.Names}}' | grep -qx doublure; then
    exec docker exec doublure /ws/scripts/build.sh "$@"   # container already open
  fi
  exec "$REPO/docker/run.sh" /ws/scripts/build.sh "$@"
fi

# Load ROS 2 if this shell has not done it (non-interactive shells skip the bashrc).
# ROS setup scripts read unset variables, so relax `set -u` while sourcing.
if [ -z "${AMENT_PREFIX_PATH:-}" ]; then
  set +u
  source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
  set -u
fi

# colcon creates build/, install/ and log/ in the current folder: always the workspace root
cd "$REPO"
colcon build --symlink-install "$@"
