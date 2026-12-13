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
ZED_WS_DIR="$WS_DIR/.zed_ws"
ZED_WRAPPER_TAG="${PATROL_ZED_WRAPPER_TAG:-v5.2.2}"
ZED_INTERFACES_TAG="${PATROL_ZED_INTERFACES_TAG:-5.2.1}"
ZED_DESCRIPTION_TAG="${PATROL_ZED_DESCRIPTION_TAG:-0.2.0}"

usage() {
  cat >&2 <<EOF
Usage: $(basename "$0") <check|perf|build|clean|COMMAND...>

Commands:
  check             Verifikasi ZED 2i/2 USB 3.0 SuperSpeed (2b03:f880 / 2b03:f780), ruang disk, & nvpmodel
  perf              (Jetson) Aktifkan mode daya penuh MAXN (nvpmodel -m 0 + jetson_clocks)
  build             Build image ZED Docker hemat eMMC ($IMAGE) + zed-ros2-wrapper ($ZED_WRAPPER_TAG)
  clean             Bersihkan Docker build cache & dangling layers (hemat eMMC 28 GB)
  [COMMAND...]      Jalankan shell atau perintah ROS 2 di dalam container ZED (isolated di patrol_ws)

Examples:
  $(basename "$0") check
  $(basename "$0") build
  $(basename "$0") colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
  $(basename "$0") ros2 launch patrol_vision perception_zed2.launch.py
EOF
}

build_docker_run_args() {
  mkdir -p "$ZED_RES_DIR" "$ZED_SET_DIR"
  DOCKER_ARGS=(
    --rm
    --privileged
    --network=host
    --ipc=host
    --pid=host
    -v /dev:/dev
    -v /dev/shm:/dev/shm
    -v "$ZED_RES_DIR:/usr/local/zed/resources"
    -v "$ZED_SET_DIR:/usr/local/zed/settings"
    -v "$WS_DIR:/patrol_ws"
    -w /patrol_ws
    -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
  )

  if [ -d /run/udev ]; then
    DOCKER_ARGS+=(-v /run/udev:/run/udev:ro)
  fi

  if [ -n "${RMW_IMPLEMENTATION:-}" ]; then
    DOCKER_ARGS+=(-e "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION")
  fi

  local extra_ld=("/usr/local/zed/lib")
  if [ "$IS_JETSON" -eq 1 ]; then
    DOCKER_ARGS+=(--runtime=nvidia)
    if [ -f /etc/nv_tegra_release ]; then
      DOCKER_ARGS+=(-v /etc/nv_tegra_release:/etc/nv_tegra_release:ro)
    fi
    if [ -d /usr/local/cuda-11.4 ]; then
      DOCKER_ARGS+=(
        -v /usr/local/cuda-11.4:/usr/local/cuda-11.4:ro
        -v /usr/local/cuda-11.4:/usr/local/cuda:ro
      )
      extra_ld+=(/usr/local/cuda-11.4/lib64)
    elif [ -d /usr/local/cuda ]; then
      DOCKER_ARGS+=(-v /usr/local/cuda:/usr/local/cuda:ro)
      extra_ld+=(/usr/local/cuda/lib64)
    fi
    if [ -d /opt/trt-lib ]; then
      DOCKER_ARGS+=(-v /opt/trt-lib:/opt/trt-lib:ro)
      extra_ld+=(/opt/trt-lib)
    elif [ -e /usr/lib/aarch64-linux-gnu/libnvinfer.so.8 ]; then
      for lib in /usr/lib/aarch64-linux-gnu/libnvinfer*.so* /usr/lib/aarch64-linux-gnu/libmyelin.so*; do
        if [ -f "$lib" ]; then
          DOCKER_ARGS+=(-v "$lib:/opt/trt-lib/$(basename "$lib"):ro")
        fi
      done
      extra_ld+=(/opt/trt-lib)
    fi
    if [ -d /opt/trt-include ]; then
      DOCKER_ARGS+=(-v /opt/trt-include:/opt/trt-include:ro)
    elif [ -f /usr/include/aarch64-linux-gnu/NvInfer.h ]; then
      for hdr in /usr/include/aarch64-linux-gnu/NvInfer*.h /usr/include/aarch64-linux-gnu/NvOnnx*.h; do
        if [ -f "$hdr" ]; then
          DOCKER_ARGS+=(-v "$hdr:/opt/trt-include/$(basename "$hdr"):ro")
        fi
      done
    fi
    if [ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ]; then
      DOCKER_ARGS+=(-v /usr/share/glvnd/egl_vendor.d/10_nvidia.json:/usr/share/glvnd/egl_vendor.d/10_nvidia.json:ro)
    fi
    extra_ld+=(/usr/lib/aarch64-linux-gnu/tegra /usr/lib/aarch64-linux-gnu/tegra-egl)
    DOCKER_ARGS+=(
      -e CUDA_HOME=/usr/local/cuda
      -e "PATH=/usr/local/cuda/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
    )
  else
    DOCKER_ARGS+=(--gpus all)
  fi

  local ld_joined
  ld_joined="$(IFS=:; echo "${extra_ld[*]}")"
  DOCKER_ARGS+=(-e "LD_LIBRARY_PATH=$ld_joined")

  if [ -n "${DISPLAY:-}" ] && [ -d /tmp/.X11-unix ]; then
    if command -v xhost >/dev/null 2>&1; then
      xhost +local:docker >/dev/null 2>&1 || true
      xhost +si:localuser:root >/dev/null 2>&1 || true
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
}

cmd_check() {
  echo "=== [ZED 2i / ZED 2 USB 3.0 Check] (arch=$ARCH) ==="
  if ! command -v lsusb >/dev/null 2>&1; then
    echo "[WARN] 'lsusb' tidak terpasang (pasang dengan: sudo apt install usbutils)"
  else
    if lsusb | grep -qiE "2b03:(f780|f880)"; then
      local zed_bus
      zed_bus="$(lsusb | grep -iE '2b03:(f780|f880)' | awk '{printf "%02d", $2+0; exit}')"
      echo "[OK] ZED 2i/2 Video Stereo terdeteksi (Bus ${zed_bus})"
      if lsusb -t | awk -v b="Bus ${zed_bus}." '$0 ~ b {f=1} f && /uvcvideo/ {print; exit}' | grep -qE "5000M|10000M"; then
        echo "[OK] Link USB 3.0 SuperSpeed aktif (5000M/10000M)"
      else
        echo "[WARN] ZED 2i/2 tidak berjalan di 5000M/10000M SuperSpeed! Cek port/kabel USB 3.0."
      fi
    else
      echo "[FAIL] ZED 2i/2 Video Stereo (2b03:f880 / 2b03:f780) TIDAK terdeteksi! Cek kabel USB 3.0."
    fi
    if lsusb | grep -qiE "2b03:(f781|f881)"; then
      echo "[OK] ZED 2i/2 IMU/HID terdeteksi"
    else
      echo "[WARN] ZED 2i/2 IMU (2b03:f881 / 2b03:f781) tidak terdeteksi."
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

  # On ultra-frugal Jetson (ros:humble-ros-base), compile zed-ros2-wrapper once inside
  # --runtime=nvidia with host CUDA 11.4 mounted into patrol_ws/.zed_ws/install (~60 MB).
  if [ "$IS_JETSON" -eq 1 ] && \
     { [ ! -f "$ZED_WS_DIR/install/share/zed_wrapper/launch/zed_camera.launch.py" ] || \
       [ ! -f "$ZED_WS_DIR/install/share/zed_description/package.xml" ]; }; then
    local jobs="${PATROL_ZED_BUILD_JOBS:-4}"
    build_docker_run_args
    echo "[BUILD] Memeriksa/membangun zed-ros2-wrapper ($ZED_WRAPPER_TAG) + zed_description ($ZED_DESCRIPTION_TAG) dengan CUDA host Jetson..."
    docker run "${DOCKER_ARGS[@]}" \
      -e "ZED_INTERFACES_TAG=$ZED_INTERFACES_TAG" \
      -e "ZED_DESCRIPTION_TAG=$ZED_DESCRIPTION_TAG" \
      -e "ZED_WRAPPER_TAG=$ZED_WRAPPER_TAG" \
      -e "BUILD_JOBS=$jobs" \
      "$IMAGE" bash -c '
set -euo pipefail
if [ -f /opt/zed_ws/install/share/zed_wrapper/launch/zed_camera.launch.py ] && \
   [ -f /opt/zed_ws/install/share/zed_description/package.xml ]; then
  echo "[OK] zed_wrapper & zed_description sudah tersedia di /opt/zed_ws"
  exit 0
fi
echo "--- Cek link libsl_zed.so ---"
ldd /usr/local/zed/lib/libsl_zed.so | grep "not found" || echo "[OK] Semua library ZED SDK terpenuhi"
if ! command -v nvcc >/dev/null 2>&1 && [ -f /usr/local/cuda/include/cuda_runtime_api.h ]; then
  cudart_ver="$(awk '\''$1 == "#define" && $2 == "CUDART_VERSION" {print $3; exit}'\'' /usr/local/cuda/include/cuda_runtime_api.h)"
  if [ -n "$cudart_ver" ]; then
    cuda_maj=$((cudart_ver / 1000))
    cuda_min=$(((cudart_ver % 1000) / 10))
    cat > /tmp/nvcc_ver_shim <<EOF
#!/bin/sh
if [ "\$1" = "--version" ] || [ "\$1" = "-V" ]; then
  echo "Cuda compilation tools, release ${cuda_maj}.${cuda_min}, V${cuda_maj}.${cuda_min}.0"
  exit 0
fi
echo "nvcc unavailable (header/runtime-only CUDA host)" >&2
exit 1
EOF
    chmod +x /tmp/nvcc_ver_shim
    export CUDA_NVCC_EXECUTABLE=/tmp/nvcc_ver_shim
    echo "[INFO] nvcc tidak terpasang di host; memakai CUDA ${cuda_maj}.${cuda_min} headers/libs untuk C++ zed_components."
  fi
fi
rm -rf /patrol_ws/.zed_ws/src /patrol_ws/.zed_ws/build /patrol_ws/.zed_ws/log /patrol_ws/.zed_ws/install /patrol_ws/.zed_ws/COLCON_IGNORE
mkdir -p /patrol_ws/.zed_ws/src
cd /patrol_ws/.zed_ws/src
curl -fsSL "https://github.com/stereolabs/zed-ros2-interfaces/archive/refs/tags/${ZED_INTERFACES_TAG}.tar.gz" | tar -xz
curl -fsSL "https://github.com/stereolabs/zed-ros2-description/archive/refs/tags/${ZED_DESCRIPTION_TAG}.tar.gz" | tar -xz
curl -fsSL "https://github.com/stereolabs/zed-ros2-wrapper/archive/refs/tags/${ZED_WRAPPER_TAG}.tar.gz" | tar -xz
rm -rf zed-ros2-wrapper-*/zed_debug
cd /patrol_ws/.zed_ws
colcon build --base-paths /patrol_ws/.zed_ws/src --merge-install --parallel-workers "${BUILD_JOBS}" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    -DCUDA_TOOLKIT_ROOT_DIR=/usr/local/cuda \
    -DCMAKE_CXX_FLAGS="-Wl,--allow-shlib-undefined" \
  --no-warn-unused-cli
test -f /patrol_ws/.zed_ws/install/share/zed_wrapper/launch/zed_camera.launch.py
test -f /patrol_ws/.zed_ws/install/share/zed_description/package.xml
touch /patrol_ws/.zed_ws/COLCON_IGNORE
rm -rf /patrol_ws/.zed_ws/build /patrol_ws/.zed_ws/log /patrol_ws/.zed_ws/src
echo "[OK] zed-ros2-wrapper & zed_description terpasang di patrol_ws/.zed_ws/install"
'
  fi

  docker system df || true
  df -h / "$WS_DIR" | awk 'NR==1 || !seen[$1]++'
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

build_docker_run_args

if [ -t 0 ] && [ -t 1 ]; then
  DOCKER_ARGS+=(-it)
elif [ -t 0 ]; then
  DOCKER_ARGS+=(-i)
fi

exec docker run "${DOCKER_ARGS[@]}" "$IMAGE" "$@"
