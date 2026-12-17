#!/usr/bin/env bash
# Container-side reset. Called under the host lifecycle lock.
set -euo pipefail
[[ ! -e /tmp/swarm_restart_incomplete ]] || { echo 'Previous reset failed. Use stop.sh and start.sh.' >&2; exit 1; }
# A lingering flight after an interrupted docker exec must not be reset underneath.
if ps -eo args= | awk '$1 ~ /(^|\/)python3([.][0-9]+)?$/ && $0 ~ / -m swarm_control[.]main( |$)/ && $0 !~ / --check( |$)/ {found=1} END{exit !found}'; then
  echo 'Mission process still active. Finish the flight before resetting.' >&2; exit 1
fi
exec python3 -u "$(dirname -- "$0")/reset_processes.py"
