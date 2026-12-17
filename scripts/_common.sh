#!/usr/bin/env bash
# Shared host helpers. Source from scripts/*.sh.
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
NAME=swarm-control
WORK=/workspace/swarm_control
fail() { printf 'Error: %s\n' "$*" >&2; exit 1; }
need_docker() { command -v docker >/dev/null || fail 'Docker is not installed'; }
image_for_run() {
  if [[ -n ${SWARM_IMAGE:-} ]]; then IMAGE=$SWARM_IMAGE
  elif docker image inspect swarm-control:humble >/dev/null 2>&1; then IMAGE=swarm-control:humble
  else IMAGE=aerostack2-gpu:latest; fi
  docker image inspect "$IMAGE" >/dev/null 2>&1 || fail "Image $IMAGE not found. Run ./scripts/build.sh or set SWARM_IMAGE."
}
running() { [[ $(docker inspect -f '{{.State.Running}}' "$1" 2>/dev/null || true) == true ]]; }
need_running() { running "$NAME" || fail 'Start the container with ./scripts/start.sh first'; }
profile() {
  SCENARIO=${1:-corridor}; WALLS=0
  case "$SCENARIO" in
    corridor) MISSION=compact_path; WORLD=compact; WALLS=1;;
    path_open) MISSION=compact_path; WORLD=compact;;
    serpentine) MISSION=serpentine; WORLD=compact; WALLS=1;;
    serpentine_open) MISSION=serpentine; WORLD=compact;;
    serpentine_roundtrip) MISSION=serpentine_roundtrip; WORLD=compact; WALLS=1;;
    serpentine_roundtrip_open) MISSION=serpentine_roundtrip; WORLD=compact;;
    tuning) MISSION=tuning; WORLD=compact;;
    course_demo) MISSION=course_demo; WORLD=column;;
    compact_course|compact_parallel|compact_fast) MISSION=$SCENARIO; WORLD=compact;;
    one_leader|two_leaders|role_switch|square_to_line) MISSION=$SCENARIO; WORLD=wide;;
    *) fail "Unknown scenario: $SCENARIO. Use corridor, path_open, serpentine, serpentine_open, serpentine_roundtrip, serpentine_roundtrip_open, compact_course, compact_parallel, compact_fast, course_demo, tuning, one_leader, two_leaders, role_switch, square_to_line.";;
  esac
  MISSION_FILE="config/missions/$MISSION.yaml"
  WORLD_FILE="simulation/worlds/$WORLD.yaml"
}
# Run offline checks in the existing image without ROS, GPU or networking.
offline() {
  docker run --rm --network none --entrypoint /bin/bash \
    -v "$ROOT:$WORK:ro" -w "$WORK" -e PYTHONPATH="$WORK/src" \
    -e PYTHONDONTWRITEBYTECODE=1 "$IMAGE" -c 'exec "$@"' bash "$@"
}

guard_tuning() {
  mkdir -p "$ROOT/logs"
  if [[ ${SWARM_TUNING_OWNER:-} != 1 ]]; then
    exec 8>"$ROOT/logs/.tuning.lock"
    flock -sn 8 || fail 'Automatic tuning is running. Use scripts/tune.sh stop first.'
  fi
}
lock_workspace() {
  guard_tuning
  exec 9>"$ROOT/logs/.mission.lock"
  flock -n 9 || fail 'A mission or lifecycle operation is already running. Finish it first.'
}
need_mission_lifecycle() {
  [[ $(docker exec "$NAME" printenv SWARM_LIFECYCLE 2>/dev/null || true) == mission ]] || fail 'Old container lifecycle. Finish the flight, run stop.sh once, then start.sh without arguments.'
}
