#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARCH="$(uname -m)"
MODELS_DIR="$WS_DIR/models"
ONNX_FILE="$MODELS_DIR/yolo11s.onnx"
ENGINE_FILE="$MODELS_DIR/yolo11s_fp16.engine"
TIMING_CACHE="$MODELS_DIR/trt_timing_${ARCH}.cache"
ONNX_OPSET="${ONNX_OPSET:-17}"
IMGSZ="${IMGSZ:-640}"

find_trtexec() {
  if [ -n "${TRTEXEC:-}" ] && [ -x "$TRTEXEC" ]; then
    echo "$TRTEXEC"
    return 0
  fi
  if command -v trtexec >/dev/null 2>&1; then
    command -v trtexec
    return 0
  fi
  local candidate
  for candidate in \
    /usr/src/tensorrt/bin/trtexec \
    /usr/local/tensorrt/bin/trtexec \
    /opt/tensorrt/bin/trtexec; do
    if [ -x "$candidate" ]; then
      echo "$candidate"
      return 0
    fi
  done
  return 1
}

usage() {
  cat >&2 <<EOF
Usage: $(basename "$0") <command> [args]

Commands:
  onnx [model_pt] [out_onnx]          Export static ONNX on Laptop (opset=$ONNX_OPSET, imgsz=$IMGSZ, nms=False, simplify=True)
  engine [onnx_in] [engine_out]       Compile local TensorRT FP16 engine (auto-detects x86_64 Laptop & aarch64 Jetson)
  benchmark [engine_in]               Benchmark local TensorRT engine (200 iterations, avg 100 runs)

Examples:
  $(basename "$0") onnx yolo11s.pt
  $(basename "$0") onnx best_person.pt models/person.onnx
  $(basename "$0") engine
  $(basename "$0") engine models/person.onnx models/person_fp16.engine
  $(basename "$0") benchmark
EOF
}

cmd_onnx() {
  local model_pt="${1:-yolo11s.pt}"
  local out_onnx="${2:-$ONNX_FILE}"

  if ! command -v yolo >/dev/null 2>&1; then
    echo "Error: 'yolo' CLI not found. Activate your venv and install requirements-yolo.txt first." >&2
    exit 1
  fi

  mkdir -p "$(dirname "$out_onnx")"

  echo "[EXPORT] $model_pt -> $out_onnx (imgsz=$IMGSZ, opset=$ONNX_OPSET, static batch=1, nms=False, simplify=True)"
  yolo export \
    model="$model_pt" \
    format=onnx \
    imgsz="$IMGSZ" \
    opset="$ONNX_OPSET" \
    simplify=True \
    dynamic=False \
    batch=1 \
    nms=False

  local exported="${model_pt%.pt}.onnx"
  if [ ! -f "$exported" ]; then
    exported="${model_pt%.*}.onnx"
  fi
  if [ ! -f "$exported" ]; then
    echo "Error: expected exported ONNX file not found for '$model_pt'." >&2
    exit 1
  fi

  if [ ! -f "$out_onnx" ] || [ ! "$exported" -ef "$out_onnx" ]; then
    mv -f "$exported" "$out_onnx"
  fi

  echo "[OK] Exported ONNX: $out_onnx"
}

cmd_engine() {
  local onnx_in="${1:-$ONNX_FILE}"
  local engine_out="${2:-$ENGINE_FILE}"
  local trtexec_bin

  if ! trtexec_bin="$(find_trtexec)"; then
    echo "Error: 'trtexec' not found (arch=$ARCH)." >&2
    if [ "$ARCH" = "aarch64" ]; then
      echo "Hint (Jetson): install 'libnvinfer-bin' on host (/usr/src/tensorrt/bin/trtexec)." >&2
    else
      echo "Hint (Laptop x86_64): install TensorRT ('libnvinfer-bin'/'tensorrt') or set TRTEXEC=/path/to/trtexec." >&2
    fi
    exit 1
  fi
  if [ ! -f "$onnx_in" ]; then
    echo "Error: '$onnx_in' not found. Export ONNX first and place it in models/." >&2
    exit 1
  fi

  mkdir -p "$(dirname "$engine_out")"

  local workspace_mib=4096
  if [ "$ARCH" = "aarch64" ]; then
    workspace_mib=2048
  fi

  echo "[BUILD] ($ARCH) $onnx_in -> $engine_out (FP16, workspace=${workspace_mib} MiB, trtexec=$trtexec_bin)"
  "$trtexec_bin" \
    --onnx="$onnx_in" \
    --saveEngine="$engine_out" \
    --fp16 \
    --memPoolSize="workspace:${workspace_mib}" \
    --timingCacheFile="$TIMING_CACHE"

  echo "[OK] Built local TensorRT FP16 engine ($ARCH): $engine_out"
}

cmd_benchmark() {
  local engine_in="${1:-$ENGINE_FILE}"
  local trtexec_bin

  if ! trtexec_bin="$(find_trtexec)"; then
    echo "Error: 'trtexec' not found (arch=$ARCH)." >&2
    exit 1
  fi
  if [ ! -f "$engine_in" ]; then
    echo "Error: '$engine_in' not found. Run '$(basename "$0") engine' first." >&2
    exit 1
  fi

  echo "[BENCHMARK] ($ARCH) $engine_in (iterations=200, avgRuns=100)"
  "$trtexec_bin" \
    --loadEngine="$engine_in" \
    --iterations=200 \
    --avgRuns=100
}

case "${1:-}" in
  onnx)
    cmd_onnx "${2:-yolo11s.pt}" "${3:-$ONNX_FILE}"
    ;;
  engine)
    cmd_engine "${2:-$ONNX_FILE}" "${3:-$ENGINE_FILE}"
    ;;
  benchmark)
    cmd_benchmark "${2:-$ENGINE_FILE}"
    ;;
  -h|--help)
    usage
    exit 0
    ;;
  *)
    usage
    exit 1
    ;;
esac
