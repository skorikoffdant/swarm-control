#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/_common.sh"
need_docker
docker build --network=host -t swarm-control:humble -f "$ROOT/docker/Dockerfile" "$ROOT/docker"
