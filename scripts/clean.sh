#!/usr/bin/env bash
# Removes the colcon build output (build/, install/, log/) from the workspace root,
# so the next colcon build starts from scratch. Source files are never touched.
# Works from any folder, on the host or in the container.
set -euo pipefail

REPO="$(realpath "$(dirname "$(realpath "$0")")/..")"

for dir in build install log; do
  if [ -d "$REPO/$dir" ]; then
    rm -rf "${REPO:?}/$dir"
    echo "removed $dir/"
  fi
done
