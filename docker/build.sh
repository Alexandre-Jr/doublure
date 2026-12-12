#!/usr/bin/env bash
# Builds the Doublure development image (doublure:jazzy) from docker/Dockerfile.
# Works from any folder. Extra arguments go to docker build (e.g. --no-cache).
set -euo pipefail

HERE="$(dirname "$(realpath "$0")")"

exec docker build -t doublure:jazzy "$@" "$HERE"
