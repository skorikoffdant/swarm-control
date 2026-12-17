#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/_common.sh"
need_docker
command -v nvidia-smi >/dev/null || fail 'nvidia-smi unavailable on host; check NVIDIA driver'
[[ $# -eq 0 ]] || fail 'Usage: scripts/start.sh (choose the scenario with scripts/mission.sh)'
lock_workspace
image_for_run
running aerostack2-gpu && fail 'Old container is running. Stop its mission, then stop aerostack2-gpu before testing the new workspace.'
if docker container inspect "$NAME" >/dev/null 2>&1; then
  fail "Container $NAME already exists. Use scripts/stop.sh or inspect it before restarting."
fi
GUI=1
if [[ ${SWARM_HEADLESS:-0} == 1 ]]; then GUI=0; fi
GUI_ARGS=()
if [[ $GUI == 1 ]]; then
  [[ -n ${DISPLAY:-} ]] || fail 'DISPLAY is empty. Run in X11/XWayland, or set SWARM_HEADLESS=1.'
  command -v xhost >/dev/null || fail 'xhost is required for Gazebo GUI'
  GUI_ARGS=(-e "DISPLAY=$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix:rw)
  xhost +si:localuser:root >/dev/null
fi
cleanup_grant() {
  if [[ $GUI == 1 ]] && ! running "$NAME"; then xhost -si:localuser:root >/dev/null 2>&1 || true; fi
}
trap cleanup_grant EXIT
RUN_ID="$(date -u +%Y%m%dT%H%M%SZ)-$$"
mkdir -p "$ROOT/logs/$RUN_ID"
DOMAIN=${SWARM_ROS_DOMAIN_ID:-68}
PARTITION=${SWARM_IGN_PARTITION:-swarm_control_68}
printf 'Image: %s | logs/%s\n' "$IMAGE" "$RUN_ID"
docker run -d --rm --init --name "$NAME" --label "swarm-control.gui=$GUI" \
  --gpus all --network host --ipc private --shm-size=1g \
  -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display \
  -e QT_X11_NO_MITSHM=1 -e XDG_RUNTIME_DIR=/tmp/runtime-root \
  -e "ROS_DOMAIN_ID=$DOMAIN" -e "IGN_PARTITION=$PARTITION" \
  -e "PYTHONPATH=$WORK/src" -e PYTHONDONTWRITEBYTECODE=1 -e PYTHONUNBUFFERED=1 \
  -e "SWARM_GUI=$GUI" -e SWARM_LIFECYCLE=mission \
  -e "SWARM_LOG_ROOT=$WORK/logs/$RUN_ID" \
  -v "$ROOT:$WORK:rw" -w "$WORK" "${GUI_ARGS[@]}" \
  --entrypoint /bin/bash "$IMAGE" -c 'mkdir -p /tmp/runtime-root; chmod 700 /tmp/runtime-root; exec sleep infinity' >/dev/null
printf '\nContainer ready. No simulation started. Run ./scripts/mission.sh [scenario]\n'
