#!/bin/bash
# Firmware, then bitstream. Usage (Linux or WSL with Vivado 2024.2): scripts/build.sh [part] [image] [bit|synth]
#   e.g. scripts/build.sh                                  XC7S50, pinger and modem (the default)
#        scripts/build.sh xc7s25ftgb196-1 modem            XC7S25, modem only
# Builds in ~/acoustics_build_<part>_<image> (a Windows folder seen through WSL is slow); results go to out/<device>_<image>/.
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
VIV="${XILINX_VIVADO:-/tools/Xilinx/Vivado/2024.2}"; source "$VIV/settings64.sh" > /dev/null
PART="${1:-xc7s50ftgb196-1}"; IMAGE="${2:-both}"; LAST="${3:-bit}"
bash "$HERE/fw/build.sh"
B=~/acoustics_build_${PART}_${IMAGE}; rm -rf "$B"; mkdir -p "$B"
( cd "$B" && time vivado -mode batch -nojournal -log "$B/vivado.log" -source "$HERE/scripts/build.tcl" -tclargs "$HERE" "$B/proj" "$PART" "$IMAGE" "$LAST" )
D=$(echo "$PART" | sed -E 's/xc7(s[0-9]+).*/\1/')
cat "$HERE/out/${D}_${IMAGE}/times.txt"; [ -f "$HERE/out/${D}_${IMAGE}/summary.txt" ] && cat "$HERE/out/${D}_${IMAGE}/summary.txt"; true
