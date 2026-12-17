#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/_common.sh"
need_docker; need_running
docker exec -it "$NAME" bash -c 'source /opt/ros/humble/setup.bash; exec bash -i'
