#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARCH="$(uname -m)"
MODELS_DIR="$WS_DIR/models"
TIMING_CACHE="$MODELS_DIR/trt_timing_${ARCH}.cache"

# TensorRT 8.5.2 (JetPack 5.1.x / Volta) officially targets ONNX opset <= 16 & IR <= 8.
# Default opset=13 avoids opset-17 Reshape(allowzero) parser issues while keeping native 4D Softmax.
# Use ONNX_OPSET=12 (or --opset 12) if an older parser or OpenCV DNN fallback requires Split-12.
ONNX_OPSET="${ONNX_OPSET:-13}"
# Default 640x384 (WxH, 16:9) matches ZED 2i/2 640x360 stream (~40% faster than 640x640).
IMGSZ="${IMGSZ:-640x384}"

RES_W=640
RES_H=384

parse_res() {
  local spec="$1"
  if [[ "$spec" =~ ^([0-9]+)[xX]([0-9]+)$ ]]; then
    RES_W="${BASH_REMATCH[1]}"
    RES_H="${BASH_REMATCH[2]}"
  elif [[ "$spec" =~ ^([0-9]+)$ ]]; then
    RES_W="$spec"
    RES_H="$spec"
  else
    echo "Error: invalid resolution '$spec' (expected WxH like 640x384, 640x640, or 640)." >&2
    exit 1
  fi
  if [ "$RES_W" -le 0 ] || [ "$RES_H" -le 0 ] || [ $((RES_W % 32)) -ne 0 ] || [ $((RES_H % 32)) -ne 0 ]; then
    echo "Error: resolution ${RES_W}x${RES_H} must be positive multiples of 32." >&2
    exit 1
  fi
}

default_onnx_path() {
  if [ "$RES_W" -eq 640 ] && [ "$RES_H" -eq 640 ]; then
    echo "$MODELS_DIR/yolo11s.onnx"
  else
    echo "$MODELS_DIR/yolo11s_${RES_W}x${RES_H}.onnx"
  fi
}

default_engine_for_onnx() {
  local onnx_path="$1"
  local stem="${onnx_path%.onnx}"
  echo "${stem}_fp16.engine"
}

auto_pick_onnx() {
  if [ -f "$MODELS_DIR/yolo11s_640x384.onnx" ]; then
    echo "$MODELS_DIR/yolo11s_640x384.onnx"
  else
    echo "$MODELS_DIR/yolo11s.onnx"
  fi
}

find_yolo_python() {
  if command -v yolo >/dev/null 2>&1; then
    local yolo_bin
    yolo_bin="$(command -v yolo)"
    local shebang
    shebang="$(head -n 1 "$yolo_bin" | sed 's/^#!//')"
    if [ -n "$shebang" ] && [ -x "${shebang%% *}" ]; then
      echo "${shebang%% *}"
      return 0
    fi
  fi
  if command -v python3 >/dev/null 2>&1 && python3 -c "import ultralytics" >/dev/null 2>&1; then
    command -v python3
    return 0
  fi
  return 1
}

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

sanitize_onnx_trt85() {
  local py_bin="$1"
  local onnx_file="$2"
  local target_opset="$3"
  "$py_bin" - "$onnx_file" "$target_opset" <<'PY'
import sys
import onnx

path = sys.argv[1]
target_opset = int(sys.argv[2])
m = onnx.load(path)
changed = False

if target_opset <= 13:
    for node in m.graph.node:
        if node.op_type == "Reshape":
            for attr in list(node.attribute):
                if attr.name == "allowzero" and attr.i == 0:
                    node.attribute.remove(attr)
                    changed = True

for imp in m.opset_import:
    if imp.domain in ("", "ai.onnx") and imp.version > target_opset and target_opset >= 13:
        imp.version = target_opset
        changed = True

if target_opset <= 16 and m.ir_version > 8:
    m.ir_version = 8
    changed = True

if changed:
    onnx.checker.check_model(m)
    onnx.save(m, path)

in_dims = [d.dim_value or d.dim_param for d in m.graph.input[0].type.tensor_type.shape.dim]
out_dims = [d.dim_value or d.dim_param for d in m.graph.output[0].type.tensor_type.shape.dim]
opsets = [(o.domain or "ai.onnx", o.version) for o in m.opset_import]
print(f"[ONNX] Verified: {path} | input={in_dims} -> output={out_dims} | opset={opsets} | ir={m.ir_version}")
PY
}

usage() {
  cat >&2 <<EOF
Usage: $(basename "$0") <command> [options/args]

Commands:
  onnx [model_pt] [out_onnx] [--res WxH] [--opset N]
      Export static ONNX (default: --res $IMGSZ, --opset $ONNX_OPSET, nms=False, simplify=True).
      Supports rectangular 640x384 (16:9 ZED 2i/2) and square 640x640, plus opset 12 or 13 for TensorRT 8.5.2.

  engine [onnx_in] [engine_out]
      Compile local TensorRT FP16 .engine (auto-detects Jetson aarch64 TRT 8.5.2 & Laptop x86_64).

  fix-opset <onnx_in> [onnx_out] [opset]
      Sanitize an existing opset-17 YOLOv11 ONNX (strip Reshape allowzero=0, clamp opset=13 & IR=8) for TensorRT 8.5.2.

  benchmark [engine_in]
      Benchmark local TensorRT FP16 engine (200 iterations, avg 100 runs).

Examples:
  $(basename "$0") onnx yolo11s.pt                                     # -> models/yolo11s_640x384.onnx (opset 13)
  $(basename "$0") onnx yolo11s.pt --res 640x384 --opset 12            # -> opset 12 fallback for older parsers
  $(basename "$0") onnx yolo11s.pt models/yolo11s.onnx --res 640x640   # -> square 640x640
  $(basename "$0") engine                                              # -> models/yolo11s_640x384_fp16.engine (or yolo11s_fp16.engine)
  $(basename "$0") benchmark
EOF
}

cmd_onnx() {
  local positional=()
  local res_spec="$IMGSZ"
  local opset="$ONNX_OPSET"

  while [ $# -gt 0 ]; do
    case "$1" in
      --res|--imgsz)
        res_spec="${2:?Missing value for $1}"
        shift 2
        ;;
      --opset)
        opset="${2:?Missing value for $1}"
        shift 2
        ;;
      -*)
        echo "Error: unknown option '$1'" >&2
        usage
        exit 1
        ;;
      *)
        positional+=("$1")
        shift
        ;;
    esac
  done

  parse_res "$res_spec"
  local model_pt="${positional[0]:-yolo11s.pt}"
  local out_onnx="${positional[1]:-$(default_onnx_path)}"
  local py_bin

  if ! py_bin="$(find_yolo_python)"; then
    echo "Error: Ultralytics Python environment not found. Activate your venv and install requirements-yolo.txt." >&2
    exit 1
  fi

  mkdir -p "$(dirname "$out_onnx")"

  echo "[EXPORT] $model_pt -> $out_onnx (WxH=${RES_W}x${RES_H}, NCHW=[1,3,${RES_H},${RES_W}], opset=$opset, simplify=True)"
  "$py_bin" - "$model_pt" "$out_onnx" "$RES_H" "$RES_W" "$opset" <<'PY'
import shutil
import sys
from pathlib import Path
from ultralytics import YOLO

model_pt, out_onnx = sys.argv[1], sys.argv[2]
res_h, res_w, opset = int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5])

model = YOLO(model_pt)
# Ultralytics expects imgsz=[height, width] for NCHW [1, 3, H, W].
exported = model.export(
    format="onnx",
    imgsz=[res_h, res_w],
    opset=opset,
    simplify=True,
    dynamic=False,
    batch=1,
    nms=False,
)
exp_path = Path(exported[0] if isinstance(exported, (tuple, list)) else exported).resolve()
dst_path = Path(out_onnx).resolve()
if exp_path != dst_path:
    dst_path.parent.mkdir(parents=True, exist_ok=True)
    shutil.move(str(exp_path), str(dst_path))
PY

  if "$py_bin" -c "import onnx" >/dev/null 2>&1; then
    sanitize_onnx_trt85 "$py_bin" "$out_onnx" "$opset"
  fi

  echo "[OK] Exported ONNX: $out_onnx"
}

cmd_fix_opset() {
  local onnx_in="${1:?Usage: $(basename "$0") fix-opset <onnx_in> [onnx_out] [opset]}"
  local onnx_out="${2:-$onnx_in}"
  local target_opset="${3:-13}"

  if [ ! -f "$onnx_in" ]; then
    echo "Error: '$onnx_in' not found." >&2
    exit 1
  fi
  if [ "$onnx_in" != "$onnx_out" ]; then
    mkdir -p "$(dirname "$onnx_out")"
    cp -f "$onnx_in" "$onnx_out"
  fi

  local py_bin="python3"
  if find_yolo_python >/dev/null 2>&1; then
    py_bin="$(find_yolo_python)"
  fi
  if ! "$py_bin" -c "import onnx" >/dev/null 2>&1; then
    echo "Error: Python 'onnx' module not installed in '$py_bin'." >&2
    exit 1
  fi

  sanitize_onnx_trt85 "$py_bin" "$onnx_out" "$target_opset"
  echo "[OK] Sanitized ONNX for TensorRT 8.5.2: $onnx_out"
}

run_trtexec_build() {
  local trtexec_bin="$1"
  local onnx_in="$2"
  local engine_out="$3"
  local workspace_mib="$4"

  "$trtexec_bin" \
    --onnx="$onnx_in" \
    --saveEngine="$engine_out" \
    --fp16 \
    --memPoolSize="workspace:${workspace_mib}" \
    --timingCacheFile="$TIMING_CACHE"
}

cmd_engine() {
  local onnx_in="${1:-$(auto_pick_onnx)}"
  local engine_out="${2:-$(default_engine_for_onnx "$onnx_in")}"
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
  if ! run_trtexec_build "$trtexec_bin" "$onnx_in" "$engine_out" "$workspace_mib"; then
    echo "[WARN] trtexec gagal pada '$onnx_in' (sering terjadi di TensorRT 8.5.2 jika ONNX memakai opset 17 / Reshape allowzero)." >&2
    if command -v python3 >/dev/null 2>&1 && python3 -c "import onnx" >/dev/null 2>&1; then
      local sanitized_tmp="${onnx_in%.onnx}.trt85_opset13.onnx"
      echo "[RETRY] Menormalkan ONNX ke opset 13 / IR 8 -> $sanitized_tmp ..." >&2
      cp -f "$onnx_in" "$sanitized_tmp"
      sanitize_onnx_trt85 python3 "$sanitized_tmp" 13
      run_trtexec_build "$trtexec_bin" "$sanitized_tmp" "$engine_out" "$workspace_mib"
      rm -f "$sanitized_tmp"
    else
      echo "[HINT] Re-export model di Laptop dengan opset 13 atau 12:" >&2
      echo "       ./scripts/export_yolo11s.sh onnx yolo11s.pt --res 640x384 --opset 13" >&2
      echo "       ./scripts/export_yolo11s.sh onnx yolo11s.pt --res 640x384 --opset 12" >&2
      exit 1
    fi
  fi

  echo "[OK] Built local TensorRT FP16 engine ($ARCH): $engine_out"
}

cmd_benchmark() {
  local default_eng
  default_eng="$(default_engine_for_onnx "$(auto_pick_onnx)")"
  local engine_in="${1:-$default_eng}"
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
    shift
    cmd_onnx "$@"
    ;;
  engine)
    shift
    cmd_engine "$@"
    ;;
  fix-opset)
    shift
    cmd_fix_opset "$@"
    ;;
  benchmark)
    shift
    cmd_benchmark "$@"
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
