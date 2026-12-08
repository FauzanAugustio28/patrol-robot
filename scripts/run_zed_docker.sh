#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARCH="$(uname -m)"
IS_JETSON=0
if [ "$ARCH" = "aarch64" ] || [ -f /etc/nv_tegra_release ]; then
  IS_JETSON=1
fi

if [ "$IS_JETSON" -eq 1 ]; then
  DEFAULT_IMAGE="patrol-zed:humble-jetson"
  DOCKERFILE="$WS_DIR/docker/Dockerfile.zed.jetson"
else
  DEFAULT_IMAGE="patrol-zed:humble-x86"
  DOCKERFILE="$WS_DIR/docker/Dockerfile.zed.x86"
fi
IMAGE="${PATROL_ZED_IMAGE:-$DEFAULT_IMAGE}"

ZED_RES_DIR="$WS_DIR/.zed_resources"
ZED_SET_DIR="$WS_DIR/.zed_settings"

usage() {
  cat >&2 <<EOF
Usage: $(basename "$0") <check|perf|build|clean|COMMAND...>

Commands:
  check             Verifikasi ZED 2 USB 3.0 SuperSpeed (2b03:f780 / 2b03:f781), ruang disk, & nvpmodel
  perf              (Jetson) Aktifkan mode daya penuh MAXN (nvpmodel -m 0 + jetson_clocks)
  build             Build image ZED Docker lokal ($IMAGE) menggunakan konteks minimal docker/
  clean             Bersihkan Docker build cache & dangling layers (hemat eMMC 28 GB)
  [COMMAND...]      Jalankan shell atau perintah ROS 2 di dalam container ZED (isolated di patrol_ws)

Examples:
  $(basename "$0") check
  $(basename "$0") build
  $(basename "$0") colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
  $(basename "$0") ros2 launch patrol_perception perception_zed2.launch.py
EOF
}

cmd_check() {
  echo "=== [ZED 2 USB 3.0 Check] (arch=$ARCH) ==="
  if ! command -v lsusb >/dev/null 2>&1; then
    echo "[WARN] 'lsusb' tidak terpasang (pasang dengan: sudo apt install usbutils)"
  else
    if lsusb | grep -qi "2b03:f780"; then
      local zed_bus
      zed_bus="$(lsusb | grep -i '2b03:f780' | awk '{print $2}' | head -n 1)"
      echo "[OK] ZED 2 Video Stereo terdeteksi (2b03:f780, Bus ${zed_bus})"
      if lsusb -t | awk -v b="Bus ${zed_bus}." '$0 ~ b {f=1} f && /uvcvideo/ {print; exit}' | grep -qE "5000M|10000M"; then
        echo "[OK] Link USB 3.0 SuperSpeed aktif (5000M/10000M)"
      else
        echo "[WARN] ZED 2 tidak berjalan di 5000M/10000M SuperSpeed! Cek port/kabel USB 3.0."
      fi
    else
      echo "[FAIL] ZED 2 Video Stereo (2b03:f780) TIDAK terdeteksi! Cek kabel USB 3.0."
    fi
    if lsusb | grep -qi "2b03:f781"; then
      echo "[OK] ZED 2 IMU/HID terdeteksi (2b03:f781)"
    else
      echo "[WARN] ZED 2 IMU (2b03:f781) tidak terdeteksi."
    fi
    echo "--- Topologi USB SuperSpeed (target: 5000M / 10000M pada Bus USB 3.0) ---"
    lsusb -t | grep -iE "Bus [0-9]+|uvcvideo|5000M|10000M" || true
  fi

  echo "=== [Disk Space Check] ==="
  df -h / "$WS_DIR" | awk 'NR==1 || !seen[$1]++'

  if [ "$IS_JETSON" -eq 1 ]; then
    echo "=== [Jetson Power Mode] ==="
    if command -v nvpmodel >/dev/null 2>&1; then
      nvpmodel -q || true
    fi
  fi
}

cmd_perf() {
  if [ "$IS_JETSON" -ne 1 ]; then
    echo "[INFO] Mode MAXN hanya berlaku di NVIDIA Jetson (host saat ini: $ARCH)."
    return 0
  fi
  echo "[JETSON] Mengaktifkan MAXN (nvpmodel -m 0) & jetson_clocks..."
  sudo nvpmodel -m 0
  sudo jetson_clocks
  nvpmodel -q || true
}

cmd_build() {
  local build_args=()
  if [ -n "${PATROL_ZED_BASE_IMAGE:-}" ]; then
    build_args+=(--build-arg "BASE_IMAGE=${PATROL_ZED_BASE_IMAGE}")
  fi
  if [ -n "${PATROL_ZED_BUILD_JOBS:-}" ]; then
    build_args+=(--build-arg "BUILD_JOBS=${PATROL_ZED_BUILD_JOBS}")
  fi
  echo "[BUILD] Image=$IMAGE | Dockerfile=$DOCKERFILE | Context=$WS_DIR/docker"
  docker build -t "$IMAGE" -f "$DOCKERFILE" "${build_args[@]}" "$WS_DIR/docker"
  docker system df || true
}

cmd_clean() {
  echo "[CLEAN] Membersihkan Docker build cache & dangling images..."
  docker builder prune -f
  docker image prune -f
  df -h / "$WS_DIR" | awk 'NR==1 || !seen[$1]++'
}

case "${1:-}" in
  check)
    cmd_check
    exit 0
    ;;
  perf)
    cmd_perf
    exit 0
    ;;
  build)
    cmd_build
    exit 0
    ;;
  clean)
    cmd_clean
    exit 0
    ;;
  -h|--help)
    usage
    exit 0
    ;;
esac

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  echo "Image '$IMAGE' belum tersedia. Jalankan '$(basename "$0") build' terlebih dahulu." >&2
  exit 1
fi

mkdir -p "$ZED_RES_DIR" "$ZED_SET_DIR"

DOCKER_ARGS=(
  --rm
  --privileged
  --network=host
  --ipc=host
  -v /dev/bus/usb:/dev/bus/usb
  -v /dev/input:/dev/input
  -v "$ZED_RES_DIR:/usr/local/zed/resources"
  -v "$ZED_SET_DIR:/usr/local/zed/settings"
  -v "$WS_DIR:/patrol_ws"
  -w /patrol_ws
  -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
)

if [ -n "${RMW_IMPLEMENTATION:-}" ]; then
  DOCKER_ARGS+=(-e "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION")
fi

if [ "$IS_JETSON" -eq 1 ]; then
  DOCKER_ARGS+=(--runtime=nvidia)
  if [ -f /etc/nv_tegra_release ]; then
    DOCKER_ARGS+=(-v /etc/nv_tegra_release:/etc/nv_tegra_release:ro)
  fi
else
  DOCKER_ARGS+=(--gpus all)
fi

if [ -n "${DISPLAY:-}" ] && [ -d /tmp/.X11-unix ]; then
  if command -v xhost >/dev/null 2>&1; then
    xhost +local:docker >/dev/null 2>&1 || true
  fi
  DOCKER_ARGS+=(
    -e "DISPLAY=$DISPLAY"
    -e QT_X11_NO_MITSHM=1
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw
  )
  if [ -n "${XAUTHORITY:-}" ] && [ -f "$XAUTHORITY" ]; then
    DOCKER_ARGS+=(-e "XAUTHORITY=$XAUTHORITY" -v "$XAUTHORITY:$XAUTHORITY:ro")
  fi
fi

if [ -t 0 ] && [ -t 1 ]; then
  DOCKER_ARGS+=(-it)
elif [ -t 0 ]; then
  DOCKER_ARGS+=(-i)
fi

exec docker run "${DOCKER_ARGS[@]}" "$IMAGE" "$@"
