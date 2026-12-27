#!/usr/bin/env bash
# Fetch the FlexiTac firmware (not vendored: upstream repo has no license file) and
# patch in a side byte, so each pad identifies itself:
#   frame = 0xAA 0x55 <'L' | 'R'> + 512 bytes      (upstream: 0xAA 0x55 + 512 bytes)
# Build with -DSIDE_LEFT or -DSIDE_RIGHT (tools/flash.sh sets it from devices.yaml).
# Pinned to the commit that is flashed on both FlexiTac Nanos.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
COMMIT=9cf98bf5329c9d43cb1f46f7d598410693f2beac
INO="$HERE/flexitac_32_16_fast/flexitac_32_16_fast.ino"
mkdir -p "$HERE/flexitac_32_16_fast"
curl -fsSL "https://raw.githubusercontent.com/FlexiTac/FlexiTac_Hardware_Repo/$COMMIT/32_16_fast.ino" -o "$INO"


python3 - "$INO" <<'EOF'
import sys
p = sys.argv[1]
s = open(p).read()
header = """// Patched by fetch.sh: side byte after the 0xAA 0x55 frame header.
#if defined(SIDE_LEFT)
#define SIDE_ID 'L'
#elif defined(SIDE_RIGHT)
#define SIDE_ID 'R'
#else
#error "define SIDE_LEFT or SIDE_RIGHT (use tools/flash.sh)"
#endif
"""
marker = "  Serial.write(0x55);\n"
assert s.count(marker) == 1, "upstream frame header changed; update fetch.sh"
s = header + s.replace(marker, marker + "  Serial.write(SIDE_ID);\n")
open(p, "w").write(s)
EOF
echo "fetched + patched FlexiTac @ $COMMIT into $HERE"
