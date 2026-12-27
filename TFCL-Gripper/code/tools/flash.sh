#!/usr/bin/env bash
# Flash one board of the gripper by its name in config/devices.yaml.
#   tools/flash.sh gripper | loadcell_left | loadcell_right | flexitac_left | flexitac_right
#   tools/flash.sh gripper firmware/openrb_scan_ids    # override sketch
# Requires arduino-cli with arduino:avr and OpenRB-150:samd cores + Dynamixel2Arduino.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
NAME="${1:?device name}"

read -r PORT FQBN SKETCH SIDE < <(python3 - "$ROOT" "$NAME" <<'EOF'
import sys, yaml
root, name = sys.argv[1], sys.argv[2]
d = yaml.safe_load(open(f"{root}/config/devices.yaml"))[name]
port = d.get("by_id") or d["by_path"]
fw = d["firmware"]
if fw.startswith("FlexiTac"):
    fw = "firmware/flexitac/flexitac_32_16_fast"
print(port, d["fqbn"], f"{root}/{fw}", d.get("side", "-"))
EOF
)
if [ -n "${2:-}" ]; then SKETCH="$ROOT/$2"; fi

if [[ "$SKETCH" == *flexitac_32_16_fast ]] && ! grep -q SIDE_ID "$SKETCH/flexitac_32_16_fast.ino" 2>/dev/null; then
  bash "$ROOT/firmware/flexitac/fetch.sh"
fi

FLAGS=()
if [ "$SIDE" != "-" ]; then
  FLAGS=(--clean --build-property "compiler.cpp.extra_flags=-DSIDE_${SIDE^^}")
fi

[[ -c "$PORT" ]] || { echo "Set the correct serial port in config/devices.yaml" >&2; exit 1; }
PORT="$(realpath "$PORT")"  # bossac (OpenRB-150) cannot follow /dev/serial/by-id symlinks
echo "flash $NAME: $SKETCH -> $PORT ($FQBN, side=$SIDE)"
arduino-cli compile -b "$FQBN" "${FLAGS[@]}" "$SKETCH"
arduino-cli upload  -b "$FQBN" -p "$PORT" "$SKETCH"
