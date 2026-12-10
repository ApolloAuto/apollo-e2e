#!/usr/bin/env bash
# Run from any directory after buildtool build -p modules/e2e --gpu.

if (( $# > 1 )); then
  printf 'Usage: %s [MINIMAL_ONNX]\n' "$0" >&2
  exit 2
fi
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)
neo=/opt/apollo/neo
if [[ ! -x "$neo/bin/e2e_minimal_smoke" ]]; then
  printf 'Build and install the example with: buildtool build -p modules/e2e --gpu\n' >&2
  exit 1
fi
# Apollo's setup uses probes that can return nonzero.
source "$neo/setup.sh"
set -eo pipefail

work=$(mktemp -d /tmp/e2e-minimal.XXXXXX)
printf 'Smoke artifacts: %s\n' "$work"
model_dir="$neo/share/modules/e2e/planners/minimal/model"
cp -- "$model_dir/minimal.pb.txt" "$work/"
cp -- "${1:-$model_dir/minimal.onnx}" "$work/minimal.onnx"

export APOLLO_RUNTIME_PATH="$work"
export APOLLO_ENV_WORKROOT="$work"
export CYBER_PATH="$root/cyber"
export LD_LIBRARY_PATH="$neo/lib"
export GLOG_logtostderr=1
export APOLLO_ONNX_TRT_FORCE_FP32=1
export APOLLO_ONNX_TRT_NO_TF32=1
export APOLLO_ONNX_TRT_WORKSPACE_MB=8192
export APOLLO_ONNX_TRT_CUDA_GRAPH=0

# Load the common inference libraries before Cyber starts. Neo's bundled
# Paddle logging globals can be freed twice when first loaded by dlopen.
preload="$neo/lib/3rd-glog/libglog.so.0:$neo/lib/modules/e2e/engine/libapollo_e2e_engine.so"
run() {
  local phase=$1
  local log="$work/$phase.log"
  if ! LD_PRELOAD="$preload" "$neo/bin/e2e_minimal_smoke" "$work" > "$log" 2>&1; then
    tail -n 40 "$log" >&2
    return 1
  fi
  printf '%s\n' "$phase"
  grep -E '^(speed=|PASS:)' "$log"
}

run cold
cache="$work/minimal.onnx.fp32.trt.engine"
if [[ ! -s "$cache" ]] || ! grep -qF 'Saved serialized engine to' "$work/cold.log"; then
  printf 'FAIL: no cold build evidence in %s/cold.log\n' "$work" >&2
  exit 1
fi

run warm
if ! grep -qF 'Loading TensorRT engine from serialized model file' "$work/warm.log" ||
    grep -qF 'Saved serialized engine to' "$work/warm.log"; then
  printf 'FAIL: engine was not reused. See %s/warm.log\n' "$work" >&2
  exit 1
fi
printf 'PASS: cold engine build and warm cache load\n'
