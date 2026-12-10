#!/usr/bin/env bash
# Synthetic regressions only; --gpu also checks CUDA packing numerics.
# Does not launch model inference or control.
# First: buildtool build -p modules/e2e --gpu
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
# setup.sh contains probes that return nonzero; enable errexit afterwards.
source /opt/apollo/neo/setup.sh
set -eo pipefail
export CYBER_PATH="$ROOT/cyber"
export APOLLO_CONF_PATH="$ROOT:${APOLLO_CONF_PATH:-}"
# Never mix installed and bazel-bin copies of perception libraries: their Eigen
# build flags/layout may differ. This caused heap corruption in Object ctor.
export LD_LIBRARY_PATH=/opt/apollo/neo/lib
# Resolve logging symbols consistently before libraries bundling glog symbols.
export LD_PRELOAD=/opt/apollo/neo/lib/3rd-glog/libglog.so.0
tests=(e2e_converter_regression_test e2e_object_tracker_test e2e_object_transform_test e2e_pipeline_test e2e_flowad_input_test e2e_flowad_decoder_test)
if [[ ${1:-} == --gpu && $# == 1 ]]; then
  tests+=(e2e_image_preprocess_test)
elif [[ $# != 0 ]]; then
  printf 'Usage: %s [--gpu]\n' "$0" >&2
  exit 2
fi
WORK=$(mktemp -d /tmp/e2e-regressions.XXXXXX)
printf 'Regression logs: %s\n' "$WORK"
mkdir -p "$WORK/dumps"
cd "$WORK"
for test in "${tests[@]}"; do
  if ! /opt/apollo/neo/bin/"$test" > "$test.log" 2>&1; then
    printf 'FAILED: %s (see %s/%s.log)\n' "$test" "$WORK" "$test" >&2
    exit 1
  fi
  printf 'PASS: %s\n' "$test"
done
