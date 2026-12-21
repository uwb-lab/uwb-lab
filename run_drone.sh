#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

if [ ! -x build/uwb_drone ]; then
    make drone
fi

mkdir -p csv
exec ./build/uwb_drone --cfg config/room_config.json "$@"
