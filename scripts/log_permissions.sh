#!/usr/bin/env bash
# Restore host-user access to logs created by the Docker container.
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
LOGS="$ROOT/logs"

if [[ -L "$LOGS" || ( -e "$LOGS" && ! -d "$LOGS" ) ]]; then
    echo "Refusing to modify a non-directory or symlink: $LOGS" >&2
    exit 1
fi

if [[ $EUID -eq 0 ]]; then
    if [[ -z ${SUDO_UID:-} || -z ${SUDO_GID:-} || $SUDO_UID == 0 ]]; then
        echo "Run this script as your normal host user, not as root." >&2
        exit 1
    fi
    owner="$SUDO_UID:$SUDO_GID"
    admin=()
else
    owner="$(id -u):$(id -g)"
    admin=(sudo)
fi

if [[ ! -d "$LOGS" ]]; then
    mkdir -p -- "$LOGS"
fi

# Do not follow symlinks. Leave group/other permissions unchanged.
"${admin[@]}" chown -R -h -P -- "$owner" "$LOGS"
"${admin[@]}" chmod -R u+rwX -- "$LOGS"
printf 'Log access restored for %s: %s\n' "$owner" "$LOGS"
