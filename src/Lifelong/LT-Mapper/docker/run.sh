#!/usr/bin/env bash
set -euo pipefail
mkdir -p "${PWD}/data"
args=(--rm -it --network host --ipc host -v "${PWD}/data:/data")
if [[ -n "${DISPLAY:-}" ]]; then
    args+=(-e "DISPLAY=$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix:rw)
    if [[ -n "${XAUTHORITY:-}" && -f "$XAUTHORITY" ]]; then
        args+=(-e XAUTHORITY=/tmp/ltmapper.xauth -v "$XAUTHORITY:/tmp/ltmapper.xauth:ro")
    fi
fi
docker run "${args[@]}" lt-mapper:humble "$@"
