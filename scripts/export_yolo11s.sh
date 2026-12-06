#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODELS_DIR="$WS_DIR/models"
ONNX_FILE="$MODELS_DIR/yolo11s.onnx"
ENGINE_FILE="$MODELS_DIR/yolo11s_fp16.engine"
TIMING_CACHE="$MODELS_DIR/trt_timing.cache"
TRTEXEC="/usr/src/tensorrt/bin/trtexec"

usage() {
  cat >&2 <<EOF
Usage: $(basename "$0") <command> [args]

Commands:
  onnx [model_pt]   Export static ONNX on Laptop (default: yolo11s.pt -> models/yolo11s.onnx)
  engine            Compile TensorRT FP16 engine on Jetson host (models/yolo11s.onnx -> models/yolo11s_fp16.engine)
  benchmark         Benchmark TensorRT engine on Jetson host (200 iterations, avg 100 runs)

Examples:
  $(basename "$0") onnx yolo11s.pt
  $(basename "$0") engine
  $(basename "$0") benchmark
EOF
}

cmd_onnx() {
  local model_pt="${1:-yolo11s.pt}"

  if ! command -v yolo >/dev/null 2>&1; then
    echo "Error: 'yolo' CLI not found. Activate your venv and install requirements-yolo.txt first." >&2
    exit 1
  fi

  mkdir -p "$MODELS_DIR"

  echo "[EXPORT] $model_pt -> $ONNX_FILE (imgsz=640, opset=12, static batch=1)"
  yolo export \
    model="$model_pt" \
    format=onnx \
    imgsz=640 \
    opset=12 \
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

  if [ ! -f "$ONNX_FILE" ] || [ ! "$exported" -ef "$ONNX_FILE" ]; then
    mv -f "$exported" "$ONNX_FILE"
  fi

  echo "[OK] Exported ONNX: $ONNX_FILE"
}

cmd_engine() {
  if [ ! -x "$TRTEXEC" ]; then
    echo "Error: '$TRTEXEC' not found. Run this command on the Jetson host with libnvinfer-bin installed." >&2
    exit 1
  fi
  if [ ! -f "$ONNX_FILE" ]; then
    echo "Error: '$ONNX_FILE' not found. Export ONNX on Laptop first and copy it to models/." >&2
    exit 1
  fi

  mkdir -p "$MODELS_DIR"

  echo "[BUILD] $ONNX_FILE -> $ENGINE_FILE (FP16, workspace=2048 MiB)"
  "$TRTEXEC" \
    --onnx="$ONNX_FILE" \
    --saveEngine="$ENGINE_FILE" \
    --fp16 \
    --memPoolSize=workspace:2048 \
    --timingCacheFile="$TIMING_CACHE"

  echo "[OK] Built TensorRT engine: $ENGINE_FILE"
}

cmd_benchmark() {
  if [ ! -x "$TRTEXEC" ]; then
    echo "Error: '$TRTEXEC' not found. Run this command on the Jetson host with libnvinfer-bin installed." >&2
    exit 1
  fi
  if [ ! -f "$ENGINE_FILE" ]; then
    echo "Error: '$ENGINE_FILE' not found. Run '$(basename "$0") engine' first." >&2
    exit 1
  fi

  echo "[BENCHMARK] $ENGINE_FILE (iterations=200, avgRuns=100)"
  "$TRTEXEC" \
    --loadEngine="$ENGINE_FILE" \
    --iterations=200 \
    --avgRuns=100
}

case "${1:-}" in
  onnx)
    cmd_onnx "${2:-yolo11s.pt}"
    ;;
  engine)
    cmd_engine
    ;;
  benchmark)
    cmd_benchmark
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
