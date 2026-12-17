#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/_common.sh"
need_docker; need_running; need_mission_lifecycle
selected=corridor
if [[ $# -gt 0 && $1 != --* ]]; then selected=$1; shift; fi
profile "$selected"
for arg in "$@"; do
  case "$arg" in --world|--world=*|--formation|--formation=*|--control|--control=*|--check|--help|-h) fail 'Select a scenario via mission.sh; use check.sh for validation and config/control.yaml for defaults';; esac
done
auto_land=0
for arg in "$@"; do
  case "$arg" in --auto-land|--auto-land=*) auto_land=1;; esac
done
trial=${SWARM_TUNING_TRIAL:-}
if [[ -n $trial ]]; then
  [[ $SCENARIO == tuning && ${SWARM_TUNING_OWNER:-} == 1 && $auto_land == 1 ]] || fail 'Trial overrides are reserved for tune.sh'
  [[ $trial == logs/*/trials/* && $trial != *..* && -f "$ROOT/$trial/mission.yaml" ]] || fail 'Invalid tuning trial path'
  MISSION_FILE="$trial/mission.yaml"
fi
[[ -t 0 || $auto_land == 1 ]] || fail 'Run mission.sh from an interactive terminal (Enter is used for landing)'
lock_workspace
# Validate before touching a previous simulation or starting physics.
docker exec "$NAME" python3 -m swarm_control.main --control config/control.yaml "$@" --world "$WORLD_FILE" --formation "$MISSION_FILE" --check
# Each flight gets its own fresh simulation. Never launch over an unconfirmed shutdown.
docker exec "$NAME" bash launch/reset.sh
logroot=$(docker exec "$NAME" printenv SWARM_LOG_ROOT)
[[ $logroot == "$WORK/logs/"* ]] || fail 'Invalid container log root'
run_id="$(date -u +%Y%m%dT%H%M%SZ)-$$-$SCENARIO"
logdir="$logroot/$run_id"
if [[ -n $trial ]]; then logdir="$WORK/$trial"; fi
logpath="$ROOT/${logdir#"$WORK/"}/mission.log"
mkdir -p "$ROOT/${logdir#"$WORK/"}"
printf 'Scenario: %s | Initializing fresh simulation (same container)\n' "$SCENARIO"
if ! docker exec -e "SWARM_SCENARIO=$SCENARIO" -e "SWARM_WORLD_FILE=$WORLD_FILE" \
    -e "SWARM_MISSION_FILE=$MISSION_FILE" -e "SWARM_WALLS=$WALLS" -e "SWARM_LOG_DIR=$logdir" \
    "$NAME" bash launch/simulation.sh; then
  printf 'Simulation startup failed. Container retained. Inspect %s and status.sh.\n' "$logdir" >&2
  exit 1
fi
docker exec "$NAME" test -e /tmp/swarm_ready || fail 'Readiness not confirmed'
# Revalidate interfaces before arming.
docker exec "$NAME" bash -c 'source /opt/ros/humble/setup.bash; timeout -k 2s 35s python3 -u -m tools.readiness --world "$1" --timeout 28' bash "$WORLD_FILE" 2>&1 | tee -a "$logpath"
docker exec "$NAME" touch /tmp/swarm_mission_started
if [[ -n $trial && -e "$ROOT/$trial/stop.request" ]]; then exit 130; fi
printf '\nSimulation ready. Starting mission %s.\n' "$SCENARIO"
exec_flags=()
if [[ $auto_land == 0 ]]; then exec_flags=(-it); fi
docker exec "${exec_flags[@]}" -e "SWARM_TUNING_TOKEN=${SWARM_TUNING_TOKEN:-}" -e "SWARM_LOG_DIR=$logdir" -e "SWARM_SCENARIO=$SCENARIO" -e "SWARM_WALLS=$WALLS" "$NAME" bash -c 'source /opt/ros/humble/setup.bash; if [[ -n $SWARM_TUNING_TOKEN ]]; then echo $$ > "$SWARM_LOG_DIR/mission.pid"; [[ ! -e "$SWARM_LOG_DIR/stop.request" ]] || exit 130; fi; exec python3 -u -m swarm_control.main "$@"' bash \
  --control config/control.yaml "$@" --world "$WORLD_FILE" --formation "$MISSION_FILE" 2>&1 | tee -a "$logpath"
