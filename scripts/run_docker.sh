#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${PATROL_DOCKER_IMAGE:-patrol-ros2:humble}"

build_image() {
  # Use docker/ as build context so firmware/ and build artifacts are never uploaded.
  docker build -t "$IMAGE" -f "$WS_DIR/docker/Dockerfile" "$WS_DIR/docker"
}

if [ "${1:-}" = "build" ]; then
  build_image
  exit 0
fi

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  echo "Image '$IMAGE' belum ada, membangun sekarang..."
  build_image
fi

DOCKER_ARGS=(
  --rm
  --network host
  --device-cgroup-rule='c 13:* rmw'
  -v /dev/input:/dev/input
  -v "$WS_DIR:/patrol_ws"
  -w /patrol_ws
  -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
)

if [ -n "${RMW_IMPLEMENTATION:-}" ]; then
  DOCKER_ARGS+=(-e "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION")
fi

if [ -t 0 ] && [ -t 1 ]; then
  DOCKER_ARGS+=(-it)
elif [ -t 0 ]; then
  DOCKER_ARGS+=(-i)
fi

exec docker run "${DOCKER_ARGS[@]}" "$IMAGE" "$@"
