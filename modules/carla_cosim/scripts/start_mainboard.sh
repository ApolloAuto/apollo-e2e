#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
workspace=$(dirname "$root")
usage() {
  cat <<'HELP'
Usage: scripts/start_mainboard.sh [--build] [--bridge-only] [--conf FILE]
  Run the C++ bridge and Compass against a running CARLA server.
  --build        rebuild and install with buildtool before starting
  --bridge-only  start only the bridge, for an external Apollo planning/control stack
  --conf FILE    overlay a custom .pb.txt onto the selected mode DAG
  CARLA_HOST, CARLA_PORT, CARLA_TM_PORT     override the configured server and Traffic Manager
  CYBER_DOMAIN_ID                          Apollo discovery domain
  COSIM_MAINBOARD_DAG                      override the default DAG
HELP
}
build=0
conf=
dag=${COSIM_MAINBOARD_DAG:-$root/dag/carla_cosim_compass.dag}
while (($#)); do
  case $1 in
    --build) build=1; shift ;;
    --bridge-only) dag=$root/dag/carla_cosim.dag; shift ;;
    --conf)
      [[ $# -ge 2 && -f $2 && -r $2 ]] || { echo 'Expected a readable .pb.txt after --conf' >&2; exit 2; }
      conf=$(realpath -- "$2"); shift 2 ;;
    --help|-h) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
done
[[ -r $dag ]] || { echo "Missing DAG: $dag" >&2; exit 1; }
dag=$(realpath -- "$dag")
requested_domain=${CYBER_DOMAIN_ID:-}
requested_ip=${CYBER_IP:-}
requested_cyber_path=${CYBER_PATH:-}
requested_log_dir=${GLOG_log_dir:-}
set +eu
source /opt/apollo/neo/setup.sh
set -eu
if [[ -n $requested_domain ]]; then export CYBER_DOMAIN_ID="$requested_domain"; fi
if [[ -n $requested_cyber_path ]]; then export CYBER_PATH="$requested_cyber_path"; fi
if [[ -n $requested_ip ]]; then export CYBER_IP="$requested_ip"; fi
if [[ -n $requested_log_dir ]]; then export GLOG_log_dir="$requested_log_dir"; fi
if [[ $build == 1 || ! -r $APOLLO_LIB_PATH/modules/carla_cosim/libcarla_cosim_component.so ]]; then
  buildtool build -p modules/carla_cosim --cpu --opt
fi
export APOLLO_CONF_PATH="$workspace:$APOLLO_CONF_PATH"
export APOLLO_FLAG_PATH="$workspace:$APOLLO_FLAG_PATH"
export APOLLO_DAG_PATH="$workspace:$APOLLO_DAG_PATH"
cd "$workspace"
command=(mainboard -d "$dag" -p "${COSIM_MAINBOARD_PROCESS_GROUP:-carla_cosim}")
if [[ -z $conf ]]; then exec "${command[@]}"; fi

# Use Apollo's config search path so GetProtoConfig still reads the DAG's
# config_file_path. Quoted file names and relative rig paths work as usual.
# Only overlay the bridge config, including in DAGs that load other components.
key=$(sed -nE 's@^[[:space:]]*config_file_path:[[:space:]]*"(modules/carla_cosim/(conf/)?[[:alnum:]_]+\.pb\.txt)"[[:space:]]*$@\1@p' "$dag")
if [[ -z $key || $key == *$'\n'* ]]; then
  echo '--conf requires a DAG with one carla_cosim bridge config_file_path' >&2
  exit 2
fi
overlay=$(mktemp -d "${TMPDIR:-/tmp}/carla-config.XXXXXXXX")
trap 'rm -rf -- "$overlay"' EXIT
mkdir -p "$overlay/$(dirname "$key")"
ln -s -- "$conf" "$overlay/$key"
export APOLLO_CONF_PATH="$overlay:$APOLLO_CONF_PATH"
"${command[@]}" &
child=$!
trap 'kill -INT "$child" 2>/dev/null || true' INT TERM HUP
while true; do
  status=0
  wait "$child" || status=$?
  kill -0 "$child" 2>/dev/null || exit "$status"
done
