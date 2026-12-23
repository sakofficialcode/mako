#!/bin/bash
# Runs the testbenches in the Vivado simulator (xsim). Usage: tb/run.sh [testbench[:set] ...]   (default: all)
# Needs Vivado 2024.2 (set XILINX_VIVADO or edit the path below). Works on a copy in ~/acoustics_sim (or $SIM_DIR).
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
VIV="${XILINX_VIVADO:-/tools/Xilinx/Vivado/2024.2}"; source "$VIV/settings64.sh" > /dev/null
W="${SIM_DIR:-$HOME/acoustics_sim}"; rm -rf "$W"; mkdir -p "$W"; cp "$HERE"/rtl/*.sv "$HERE"/rtl/rom/*.mem "$HERE"/tb/*.sv "$HERE"/tb/vectors/* "$W"/; cd "$W"
TESTS="${@:-tb_pinger:p tb_pinger:q tb_modem_rx tb_modem_tx tb_core}"      # testbench[:test set]
xvlog -sv consts_pkg.sv $(ls *.sv | grep -v consts_pkg) > xvlog.log 2>&1 || { grep -E "ERROR|error" xvlog.log | head -20; exit 1; }
for t in $TESTS; do
  top="${t%%:*}"; set="${t#*:}"; [ "$set" = "$t" ] && set=""; t="${t/:/_}"
  xelab -debug off -O3 "$top" -s "$top" > "xelab_$t.log" 2>&1 || { grep -E "ERROR" "xelab_$t.log" | head -20; exit 1; }
  ( time xsim "$top" -R -testplusarg "set=$set" ) > "xsim_$t.log" 2>&1
  grep -E "MISMATCH|PASS|FAIL|ping [0-9]|packet|checked|mismatches|real" "xsim_$t.log" | head -40
done
