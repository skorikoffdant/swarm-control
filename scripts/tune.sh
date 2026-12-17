#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "$0")/.." && pwd)"
cd "$ROOT"
export PYTHONPATH="$ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONUNBUFFERED=1
if ! python3 -c 'import yaml' >/dev/null 2>&1; then
  echo 'Tuning needs host PyYAML: sudo apt install python3-yaml' >&2
  exit 1
fi
exec python3 -m tools.tuning "$@"
