#!/usr/bin/env bash
# Start the CARLA 1.0 server headless in a host-network container.
# Usage: start_carla.sh [--gpu N] [--port P] [--quality Low|Epic] [--window]
set -euo pipefail

IMAGE="${CARLA_IMAGE:-carlasim/carla:1.0}"
NAME="${CARLA_CONTAINER:-carla_1_0_server}"
GPU="${CARLA_GPU:-1}"
PORT="${CARLA_PORT:-2000}"
# Low keeps the calibrated camera geometry and RGB edges while leaving enough
# CPU/GPU headroom for 100 Hz state messages and six 10 Hz camera streams.
QUALITY="${CARLA_QUALITY:-Low}"
OFFSCREEN=1

while [[ $# -gt 0 ]]; do
  case "$1" in
    --gpu) GPU="$2"; shift 2 ;;
    --port) PORT="$2"; shift 2 ;;
    --quality) QUALITY="$2"; shift 2 ;;
    --window) OFFSCREEN=0; shift ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
done

if docker ps --format '{{.Names}}' | grep -qx "${NAME}"; then
  echo "CARLA container ${NAME} is already running"
  exit 0
fi
docker rm -f "${NAME}" >/dev/null 2>&1 || true

# -SkipVulkanProfileCheck: UE 5.8's SM6 Vulkan profile wants newer extensions
# than driver 550 reports (CARLA asks for 570+), but the RTX 3090 renders fine.
args=(-carla-rpc-port="${PORT}" -quality-level="${QUALITY}" -nosound -SkipVulkanProfileCheck)
display_opts=()
if [[ "${OFFSCREEN}" == 1 ]]; then
  args+=(-RenderOffScreen)
else
  display_opts=(-e DISPLAY="${DISPLAY:-:0}" -v /tmp/.X11-unix:/tmp/.X11-unix:rw)
fi

# --gpus does not inject the NVIDIA Vulkan ICD into this image; the legacy
# nvidia runtime hook does.
docker run -d --name "${NAME}" \
  --net=host \
  --runtime=nvidia \
  -e NVIDIA_VISIBLE_DEVICES="${GPU}" \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  "${display_opts[@]}" \
  "${IMAGE}" \
  /bin/bash ./CarlaUnreal.sh "${args[@]}"

echo "CARLA starting on GPU ${GPU}, rpc port ${PORT} (container ${NAME})"
echo "logs: docker logs -f ${NAME}"
