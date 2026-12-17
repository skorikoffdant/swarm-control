#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/_common.sh"
need_docker
[[ $# -eq 0 || ( $# -eq 1 && $1 == --force ) ]] || fail 'Usage: scripts/stop.sh [--force]'
guard_tuning
exec 9>"$ROOT/logs/.mission.lock"
if ! flock -n 9 && [[ ${1:-} != --force ]]; then fail 'Mission still running. Press Enter to land before stopping the simulation; --force is simulation-only.'; fi
if ! docker container inspect "$NAME" >/dev/null 2>&1; then echo 'No swarm-control container'; exit 0; fi
GUI=$(docker inspect -f '{{index .Config.Labels "swarm-control.gui"}}' "$NAME")
docker stop -t 10 "$NAME" >/dev/null
if [[ $GUI == 1 && -n ${DISPLAY:-} ]]; then xhost -si:localuser:root >/dev/null 2>&1 || true; fi
echo 'Simulation stopped. Workspace and logs retained.'
