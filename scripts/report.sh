#!/usr/bin/env bash
# Offline report; Python stdlib only. Run on the host, without Docker/ROS.
set -euo pipefail
source "$(dirname -- "$0")/_common.sh"
cd "$ROOT"
export PYTHONPATH="$ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
exec python3 -m tools.report "$@"
