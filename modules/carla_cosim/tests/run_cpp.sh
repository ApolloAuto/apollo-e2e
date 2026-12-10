#!/usr/bin/env bash
# Run against an already started, disposable CARLA renderer. Each case owns its DAG and actors.
set -euo pipefail
suite=all
case ${1:-} in
  --smoke) suite=smoke; shift ;;
  --profiles) suite=profiles; shift ;;
esac
if [[ $# -ne 3 || ${1:-} == --help ]]; then
  echo 'Usage: tests/run_cpp.sh [--smoke|--profiles] CARLA_RPC_PORT TRAFFIC_MANAGER_PORT CYBER_DOMAIN_ID'
  echo 'The full suite compares against ../../carla_cosim_python (override with CARLA_COSIM_PYTHON_REF).'
  echo '--smoke runs the C++ bridge and Compass without the Python reference checkout.'
  echo '--profiles checks the installed mode DAGs and channel switches without the Python reference checkout.'
  echo 'Example: tests/run_cpp.sh 2240 8240 144'
  [[ ${1:-} == --help ]] && exit 0
  exit 2
fi
rpc=$1 tm=$2 domain=$3
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
set +eu
source /opt/apollo/neo/setup.sh
set -eu
export CYBER_DOMAIN_ID="$domain" PYTHONNOUSERSITE=1 PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=cpp
export PYTHONPATH="$APOLLO_DISTRIBUTION_HOME/python:$APOLLO_DISTRIBUTION_HOME/python/modules/compass/onboard/executor_component:${PYTHONPATH:-}"
if [[ -n ${CARLA_COSIM_PYTHON_REF:-} ]]; then
  export CARLA_COSIM_PYTHON_REF="$(realpath -m -- "$CARLA_COSIM_PYTHON_REF")"
fi
logs=$(mktemp -d "${TMPDIR:-/tmp}/carla-cpp-tests.XXXXXXXX")
export GLOG_log_dir="$logs"
printf 'Test logs: %s\n' "$logs"
cd "$logs"
run_case() {
  local name=$1
  shift
  if python3 -u "$@" --port "$rpc" --tm-port "$tm" >"$name.log" 2>&1; then
    tail -n 1 "$name.log"
  else
    tail -n 30 "$name.log" >&2
    return 1
  fi
}
if [[ $suite == all ]]; then
  for mode in invalid truth compass stack goal collision lidar hd buffered compass_tm truth_tm stream_tm stream_truth left right straight; do
    run_case "$mode" "$root/tests/live_parity.py" "$mode"
  done
fi
if [[ $suite != profiles ]]; then run_case stream "$root/tests/live_mainboard.py"; fi
if [[ $suite != smoke ]]; then
  for profile in sensor obstacle carla_cosim_compass obstacle_lockstep compass_lockstep front_only road_only invalid_profiles; do
    run_case "profile_$profile" "$root/tests/live_profiles.py" "$profile"
  done
fi
