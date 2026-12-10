#!/usr/bin/env bash
# Run a native CARLA 1.0 authority and rendering secondary on the same host.
set -euo pipefail

usage() {
  printf '%s\n' \
    'Usage: start_carla_native.sh --carla-dir DIR [options]' \
    '  --carla-dir DIR      CARLA 1.0 shipping package root (or CARLA_DIR)' \
    '  --primary-port PORT Primary RPC port (default 2000)' \
    '  --secondary-port PORT Secondary RPC port (default 2004)' \
    '  --gpu INDEX          Vulkan adapter for the renderer (default 0)' \
    '  --quality Low|Medium|High|Epic   Render quality (default Medium)' \
    '  --vulkan-icd FILE    Vulkan ICD JSON (or CARLA_VULKAN_ICD)' \
    '  --ready-timeout SEC  Timeout for each readiness phase (default 150)' \
    '  -h, --help           Show this help' \
    'Both servers reserve RPC, RPC+1 and RPC+2. The renderer connects to primary RPC+2.' \
    'Requires Python 3 with the CARLA 1.0 module. Ctrl-C or TERM stops this pair.'
}

die() { printf 'CARLA native: %s\n' "$*" >&2; exit 1; }

carla_dir=${CARLA_DIR:-}
primary_port=2000
secondary_port=2004
gpu=0
quality=Medium
vulkan_icd=${CARLA_VULKAN_ICD:-}
ready_timeout=150

while (($#)); do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --carla-dir|--primary-port|--secondary-port|--gpu|--quality|--vulkan-icd|--ready-timeout)
      [[ $# -ge 2 && -n $2 && $2 != --* ]] || die "$1 requires a value"
      case "$1" in
        --carla-dir) carla_dir=$2 ;;
        --primary-port) primary_port=$2 ;;
        --secondary-port) secondary_port=$2 ;;
        --gpu) gpu=$2 ;;
        --quality) quality=$2 ;;
        --vulkan-icd) vulkan_icd=$2 ;;
        --ready-timeout) ready_timeout=$2 ;;
      esac
      shift 2
      ;;
    *) die "unknown option $1 (see --help)" ;;
  esac
done

for port in "$primary_port" "$secondary_port"; do
  if ! [[ $port =~ ^[0-9]{1,5}$ ]] || ! ((10#$port >= 1 && 10#$port <= 65533)); then
    die "RPC port must be between 1 and 65533: $port"
  fi
done
primary_port=$((10#$primary_port))
secondary_port=$((10#$secondary_port))
primary_link_port=$((primary_port + 2))
((primary_port + 2 < secondary_port || secondary_port + 2 < primary_port)) \
  || die 'primary and secondary RPC/streaming/connection port ranges overlap'
[[ $gpu =~ ^[0-9]+$ ]] || die '--gpu must be a nonnegative adapter index'
case "$quality" in
  Low|Medium|High|Epic) ;;
  *) die '--quality must be Low, Medium, High, or Epic' ;;
esac
[[ $ready_timeout =~ ^[1-9][0-9]{0,5}$ ]] || die '--ready-timeout must be a positive integer'
[[ -n $carla_dir ]] || die 'set --carla-dir or CARLA_DIR to the shipping package root'
carla_dir=$(realpath -e -- "$carla_dir") || die 'cannot resolve the CARLA distribution path'
shipping="$carla_dir/CarlaUnreal/Binaries/Linux/CarlaUnreal-Linux-Shipping"
[[ -f $shipping && -x $shipping ]] || die "shipping binary is missing or not executable: $shipping"
if [[ -z $vulkan_icd && -z ${VK_ICD_FILENAMES:-} && -z ${VK_DRIVER_FILES:-} && -f $carla_dir/nvidia_egl_icd.json ]]; then
  vulkan_icd="$carla_dir/nvidia_egl_icd.json"
fi
if [[ -n $vulkan_icd ]]; then
  vulkan_icd=$(realpath -e -- "$vulkan_icd") || die 'cannot resolve the Vulkan ICD path'
  [[ -f $vulkan_icd && -r $vulkan_icd ]] || die "Vulkan ICD is not readable: $vulkan_icd"
fi

# CARLA listens on wildcard TCP addresses. Check both port ranges before launch.
python3 -I - "$primary_port" "$secondary_port" <<'PY'
import socket
import sys

try:
    import carla  # Verify the readiness client is available before launching.
except ImportError as exc:
    raise SystemExit(f"Install the CARLA 1.0 Python module for python3: {exc}") from exc

for base in map(int, sys.argv[1:]):
    for port in range(base, base + 3):
        with socket.socket() as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                sock.bind(("0.0.0.0", port))
                sock.listen()
            except OSError as exc:
                raise SystemExit(f"CARLA TCP port {port} is unavailable: {exc}") from exc
PY

run_dir=$(mktemp -d "${TMPDIR:-/tmp}/cosim-carla-native.XXXXXX")
run_dir=$(realpath -- "$run_dir")
mkdir -- "$run_dir/primary" "$run_dir/secondary"
printf 'CARLA logs and user directories: %s\n' "$run_dir"

server_pids=()
probe_pid=
cleanup() {
  local pid attempt running
  if [[ -n $probe_pid ]]; then
    kill -TERM "$probe_pid" 2>/dev/null || true
    wait "$probe_pid" 2>/dev/null || true
  fi
  ((${#server_pids[@]})) || return 0
  kill -TERM "${server_pids[@]}" 2>/dev/null || true
  for ((attempt=0; attempt<20; attempt++)); do
    running=0
    for pid in "${server_pids[@]}"; do
      if kill -0 "$pid" 2>/dev/null; then running=1; fi
    done
    ((running)) || break
    sleep .2
  done
  for pid in "${server_pids[@]}"; do
    kill -KILL "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 0' INT TERM HUP

wait_for_primary() {
  local phase=$1 status=0
  python3 -I -u - "$primary_port" "$phase" "$ready_timeout" "${server_pids[@]}" <<'PY' &
import os
import socket
import sys
import time

import carla

port, phase, timeout, *server_pids = sys.argv[1:]
address = ("127.0.0.1", int(port))
expected_sync = phase == "sync"
deadline = time.monotonic() + int(timeout)
while (remaining := deadline - time.monotonic()) > 0:
    for pid in map(int, server_pids):
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            raise SystemExit(f"CARLA server process {pid} exited during {phase} readiness")
    try:
        with socket.create_connection(address, timeout=min(1, remaining)):
            pass
        client = carla.Client(*address)
        client.set_timeout(min(4, max(0.001, deadline - time.monotonic())))
        if client.get_world().get_settings().synchronous_mode == expected_sync:
            sys.exit(0)
    except (OSError, RuntimeError):
        pass
    time.sleep(min(1, max(0, deadline - time.monotonic())))
raise SystemExit(f"CARLA primary RPC {port} did not reach {phase} mode within {timeout}s")
PY
  probe_pid=$!
  wait "$probe_pid" || status=$?
  probe_pid=
  ((status == 0)) || die "readiness check failed; see $run_dir/primary.log and $run_dir/secondary.log"
}

(
  cd -- "$carla_dir"
  exec "$shipping" CarlaUnreal -nullrhi "-quality-level=$quality" -nosound \
    "-carla-rpc-port=$primary_port" "-carla-secondary-port=$primary_link_port" \
    "-UserDir=$run_dir/primary"
) </dev/null >"$run_dir/primary.log" 2>&1 &
server_pids+=("$!")
wait_for_primary async

(
  cd -- "$carla_dir"
  unset CUDA_VISIBLE_DEVICES
  if [[ -n $vulkan_icd ]]; then
    unset VK_DRIVER_FILES
    export VK_ICD_FILENAMES="$vulkan_icd"
  fi
  exec "$shipping" CarlaUnreal "-quality-level=$quality" "-graphicsadapter=$gpu" \
    -nosound -SkipVulkanProfileCheck -RenderOffScreen "-carla-rpc-port=$secondary_port" \
    -carla-primary-host=127.0.0.1 "-carla-primary-port=$primary_link_port" \
    "-UserDir=$run_dir/secondary"
) </dev/null >"$run_dir/secondary.log" 2>&1 &
server_pids+=("$!")
# The native connection switches the previously asynchronous primary to sync.
wait_for_primary sync
for pid in "${server_pids[@]}"; do
  kill -0 "$pid" 2>/dev/null || die "server process $pid exited; see $run_dir"
done
printf 'CARLA dual server ready (primary RPC %s, secondary RPC %s, native link %s, GPU %s, quality %s)\n' \
  "$primary_port" "$secondary_port" "$primary_link_port" "$gpu" "$quality"

# Tie the lifetime of both servers to this launcher after readiness.
while kill -0 "${server_pids[0]}" 2>/dev/null && kill -0 "${server_pids[1]}" 2>/dev/null; do
  sleep 1
done
die "a CARLA server exited; see $run_dir"
