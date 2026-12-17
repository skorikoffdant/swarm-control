#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/_common.sh"
need_docker; need_running; need_mission_lifecycle
docker exec "$NAME" bash -c '
  echo "Container running. Logs: $SWARM_LOG_ROOT"
  if test -e /tmp/swarm_restart_incomplete; then echo "Reset incomplete; stop/start required"; exit 1; fi
  if ! test -e /tmp/swarm_sim_active; then echo "Idle: no active simulation"; exit 0; fi
  echo "Scenario: $(cat /tmp/swarm_scenario)"; echo "Logs: $(cat /tmp/swarm_log_dir)"
  if test -e /tmp/swarm_ready; then echo "Startup complete"; else echo "Startup incomplete"; fi
  if test -e /tmp/swarm_mission_started; then echo "Mission attempted; next mission will reset simulation"; fi
  tmux list-sessions || true
  source /opt/ros/humble/setup.bash
  timeout -k 2s 10s ign model --list'
