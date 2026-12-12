#!/usr/bin/env bash
# Opens a shell (or runs one command) in the Doublure development container
# (image doublure:jazzy, see Dockerfile):
#   /ws = this repository (ROS 2 workspace root)
#   runs as your own user, so files created in the repository stay yours
#   with access to the display (X11) and the GPU, for Gazebo and RViz.
# The first call creates the container; while it is open, further calls
# open more terminals in the same container. Closing the first terminal
# stops the container and every terminal opened in it.
# Usage: docker/run.sh                 -> shell in the container
#        docker/run.sh colcon build    -> runs one command and exits
set -euo pipefail

REPO="$(realpath "$(dirname "$(realpath "$0")")/..")"
NAME=doublure

# Terminal only when there is one (a script or a CI job has none)
TTY=()
[ -t 0 ] && TTY=(-it)

if docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
  # Already open: another terminal in the same container.
  # docker exec skips the image entrypoint, so call it to load ROS 2 as docker run does.
  exec docker exec "${TTY[@]}" "$NAME" /ros_entrypoint.sh "${@:-bash}"
fi

# Allow windows from your own user only
xhost +SI:localuser:"$(id -un)" >/dev/null

exec docker run --rm "${TTY[@]}" --name "$NAME" \
  --net=host --ipc=host \
  --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  --device /dev/dri \
  -v "$REPO:/ws" \
  doublure:jazzy "${@:-bash}"
