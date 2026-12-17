#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/_common.sh"
need_docker; image_for_run; profile "${1:-corridor}"
offline python3 -m swarm_control.main --control config/control.yaml --world "$WORLD_FILE" --formation "$MISSION_FILE" --check
