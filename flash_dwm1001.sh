#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

if ! command -v JLinkExe >/dev/null 2>&1; then
  echo "ERROR: JLinkExe (Segger J-Link Software) not found in PATH." >&2
  exit 1
fi

if [ "${1:-}" = "--list" ] || [ $# -eq 0 ]; then
  echo "=== Connected Segger J-Link Probes ==="
  printf "ShowEmuList\nq\n" | JLinkExe -NoGui 1
  echo ""
  echo "Usage:"
  echo "  ./flash_dwm1001.sh <ROLE> [JLINK_SN]"
  echo "  ROLEs: A0 (ID 0), A1 (ID 1), A2 (ID 2), A3 (ID 3), A4 (ID 4), TAG_5 (ID 5), TAG_255 (ID 255)"
  echo "Example loop (all 6 boards):"
  echo "  for R in A0 A1 A2 A3 A4 TAG_255; do ./flash_dwm1001.sh \$R; done"
  exit 0
fi

ROLE="$1"
SN="${2:-}"
case "$ROLE" in
  0|A0) HEX="fw/A0_50hz.hex" ;;
  1|A1) HEX="fw/A1_50hz.hex" ;;
  2|A2) HEX="fw/A2_50hz.hex" ;;
  3|A3) HEX="fw/A3_50hz.hex" ;;
  4|A4) HEX="fw/A4_50hz.hex" ;;
  5|A5|TAG_5|TAG5) HEX="fw/TAG_5_50hz.hex" ;;
  255|TAG_255|TAG255) HEX="fw/TAG_255_50hz.hex" ;;
  *) echo "Unknown ROLE: $ROLE (use A0..A4, TAG_5, or TAG_255)" >&2; exit 1 ;;
esac

if [ ! -f "$HEX" ]; then
  echo "Missing binary firmware file: $HEX" >&2
  echo "See fw/README_FW.txt for binary 50 Hz DWM1001 firmware details." >&2
  exit 1
fi

if [ -z "$SN" ]; then
  printf "ShowEmuList\nq\n" | JLinkExe -NoGui 1
  read -r -p "Enter J-Link S/N for $ROLE ($HEX): " SN
fi

TMP_CMD="$(mktemp)"
trap 'rm -f "$TMP_CMD"' EXIT
cat > "$TMP_CMD" <<EOF
r
h
loadfile $HEX
r
g
q
EOF

JLinkExe -NoGui 1 -device nRF52832_xxAA -if SWD -speed 4000 -SelectEmuBySN "$SN" -CommanderScript "$TMP_CMD"
echo "Flashed $ROLE -> SN $SN cleanly."
