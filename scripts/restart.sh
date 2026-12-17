#!/usr/bin/env bash
# Reset only. The next mission.sh selects and starts its simulation.
set -euo pipefail
source "$(dirname -- "$0")/_common.sh"
need_docker; need_running; need_mission_lifecycle
[[ $# -eq 0 ]] || fail 'Usage: scripts/restart.sh (next mission.sh chooses the scenario)'
lock_workspace
docker exec "$NAME" bash launch/reset.sh
printf '\nContainer ready. Run ./scripts/mission.sh [scenario]\n'
