#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

if command -v systemctl >/dev/null 2>&1; then
    sudo systemctl stop lightdm >/dev/null 2>&1 || true
    sudo systemctl stop gdm3 >/dev/null 2>&1 || true
fi

if [ ! -x build/uwb_lab ]; then
    make host
fi

mkdir -p csv
exec ./build/uwb_lab --cfg config/room_config.json "$@"
