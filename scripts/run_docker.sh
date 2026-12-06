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

# Optional V4L2 camera & USB-serial GPS passthrough when attached
for dev in /dev/video* /dev/ttyACM* /dev/ttyUSB*; do
  if [ -c "$dev" ]; then
    DOCKER_ARGS+=(--device "$dev:$dev")
  fi
done

# Jetson (L4T): auto-enable NVIDIA runtime & mount isolated host CUDA/TensorRT bridge
EXTRA_LD_PATHS=()
if [ -f /etc/nv_tegra_release ]; then
  if [ -d /opt/trt-lib ]; then
    DOCKER_ARGS+=(-v /opt/trt-lib:/opt/trt-lib:ro)
    EXTRA_LD_PATHS+=(/opt/trt-lib)
  fi
  if [ -d /opt/trt-include ]; then
    DOCKER_ARGS+=(-v /opt/trt-include:/opt/trt-include:ro)
  fi
  if [ -d /usr/local/cuda-11.4 ]; then
    DOCKER_ARGS+=(-v /usr/local/cuda-11.4:/usr/local/cuda-11.4:ro)
    EXTRA_LD_PATHS+=(/usr/local/cuda-11.4/lib64)
  fi
  if docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -q '"nvidia"'; then
    DOCKER_ARGS+=(
      --runtime nvidia
      -e NVIDIA_VISIBLE_DEVICES=all
      -e NVIDIA_DRIVER_CAPABILITIES=compute,utility
    )
    EXTRA_LD_PATHS+=(/usr/lib/aarch64-linux-gnu/tegra)
  fi
fi

# Optional host ONNX Runtime C++ prebuilt mount (useful for Laptop Docker testing)
if [ -d /opt/onnxruntime ]; then
  DOCKER_ARGS+=(-v /opt/onnxruntime:/opt/onnxruntime:ro)
  if [ -d /opt/onnxruntime/lib ]; then
    EXTRA_LD_PATHS+=(/opt/onnxruntime/lib)
  fi
fi

if [ "${#EXTRA_LD_PATHS[@]}" -gt 0 ]; then
  LD_JOINED="$(IFS=:; echo "${EXTRA_LD_PATHS[*]}")"
  DOCKER_ARGS+=(-e "LD_LIBRARY_PATH=$LD_JOINED")
fi

if [ -t 0 ] && [ -t 1 ]; then
  DOCKER_ARGS+=(-it)
elif [ -t 0 ]; then
  DOCKER_ARGS+=(-i)
fi

exec docker run "${DOCKER_ARGS[@]}" "$IMAGE" "$@"
