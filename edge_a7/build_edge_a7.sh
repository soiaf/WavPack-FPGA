#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause
# Edge Artix-7 Vivado build on Linux (same options as build_edge_a7.bat). Run from the repository root (the folder with common/ and
# edge_a7/):
#   edge_a7/build_edge_a7.sh [any|44|48] [25|75] [bram] [35t] [sweep|soak] [phase:N] [cas:N] [baud:N] [gen:NAME:VALUE]
#                            [explore] [bitonfail] [prog]
#   any | 192   default: any sample rate 6..192 kHz, SDRAM buffer
#   25 | 75     decoder clock 25 MHz (fallback) or 75 MHz (MAIN37 = 2, also the sweep at 75 MHz); default 37.5 MHz
#   bram        64 KB on-chip buffer instead of the SDRAM (run the host with  -- --bram)
#   phase:N     SDRAM chip clock phase in degrees (default 157.5 at 37.5 MHz, 292.5 at 75 MHz)
#   cas:N       SDRAM read capture clocks (default 2 at 37.5 MHz, 3 at 75 MHz)
#   explore     Explore placement / routing directives (slower, better timing)
#   bitonfail   write <name>_TIMINGFAIL.bit even when timing fails (experiments only)
#   sweep       SDRAM phase-sweep bitstream;  soak  PC-link soak test
#   prog        program the board over JTAG afterwards (needs the board on this PC's USB)
# Results in build_a7/: <name>.bit / .mcs and the review reports build_a7/<name>_rpt.tar.gz.
# Vivado: uses 'vivado' from PATH, otherwise sources settings64.sh from the usual install folders (or set VIVADO_SETTINGS).
# Ubuntu newer than 24.04 (e.g. 26.04, not supported by Vivado 2025.2): Vivado stops with 'couldn't load file
# "libxv_commontasks.so": libtinfo.so.5 / libncurses.so.5 ...' and drops to a bare Tcl prompt. Fix (Vivado 2025.2 on 26.04):
#   sudo ln -s /lib/x86_64-linux-gnu/libtinfo.so.6   /lib/x86_64-linux-gnu/libtinfo.so.5
#   sudo ln -s /lib/x86_64-linux-gnu/libncurses.so.6 /lib/x86_64-linux-gnu/libncurses.so.5
set -euo pipefail
[ -f common/rtl/m5_core.v ] && [ -d common/rtl/core ] || { echo "run from the repository root (the folder with common/ and edge_a7/)"; exit 1; }
if grep -q "PACKAGE_PIN TODO" edge_a7/edge_a7.xdc; then echo "edge_a7/edge_a7.xdc still has pins marked TODO"; exit 1; fi

if ! command -v vivado >/dev/null 2>&1; then
    for s in "${VIVADO_SETTINGS:-}" /tools/Xilinx/2025.2/Vivado/settings64.sh /tools/xilinx/2025.2/Vivado/settings64.sh /tools/Xilinx/Vivado/2025.2/settings64.sh \
             /opt/Xilinx/2025.2/Vivado/settings64.sh /opt/Xilinx/Vivado/2025.2/settings64.sh \
             "$HOME"/Xilinx/2025.2/Vivado/settings64.sh "$HOME"/Xilinx/Vivado/2025.2/settings64.sh \
             /tools/Xilinx/*/Vivado/settings64.sh /tools/Xilinx/Vivado/*/settings64.sh /opt/Xilinx/*/Vivado/settings64.sh \
             /opt/Xilinx/Vivado/*/settings64.sh "$HOME"/Xilinx/*/Vivado/settings64.sh "$HOME"/Xilinx/Vivado/*/settings64.sh; do
        if [ -n "$s" ] && [ -f "$s" ]; then echo "using $s"; set +u; source "$s"; set -u; break; fi
    done
fi
command -v vivado >/dev/null 2>&1 || { echo "vivado not found: run  source <install>/Vivado/settings64.sh  first, or set VIVADO_SETTINGS"; exit 1; }

TOP=edge_a7_top FAM=192 MAIN=37 BUF=sdram PART=xc7a100tftg256-1 PHASE="" CAS="" BAUD=12 STRAT=default BOF=0 PROG=0
EXTRA=()
for a in "$@"; do
    case "${a,,}" in
        any|192) FAM=192 ;;  44) FAM=44 ;;  48) FAM=48 ;;
        25) MAIN=25 ;;  75) MAIN=75 ;;  37) MAIN=37 ;;
        bram) BUF=bram ;;  35t) PART=xc7a35tftg256-1 ;;
        sweep) TOP=sdram_sweep_top ;;  soak) TOP=uart_soak_top ;;
        explore) STRAT=explore ;;  bitonfail) BOF=1 ;;  prog) PROG=1 ;;
        phase:*) PHASE="${a#*:}" ;;  cas:*) CAS="${a#*:}" ;;  baud:*) BAUD="${a#*:}" ;;
        gen:*) g="${a#gen:}"; EXTRA+=("${g%%:*}=${g#*:}") ;;
        *) echo "unknown option '$a' (see the header of $0)"; exit 1 ;;
    esac
done
ARGS=(top=$TOP family=$FAM main=$MAIN buffer=$BUF baud=$BAUD part=$PART strategy=$STRAT bitonfail=$BOF)
[ -n "$PHASE" ] && ARGS+=(phase=$PHASE)
[ -n "$CAS" ] && ARGS+=(cas=$CAS)
mkdir -p build_a7
echo "vivado $(vivado -version 2>/dev/null | head -1)"
if ! vivado -mode batch -nojournal -log build_a7/vivado_last.log -source edge_a7/build_edge_a7.tcl -tclargs "${ARGS[@]}" "${EXTRA[@]}"; then
    echo "BUILD FAILED - see build_a7/vivado_last.log (the reports in build_a7/*_rpt.tar.gz are still worth sending if they exist)"
    exit 1
fi
cdc=$(ls -t build_a7/*_rpt/routed_cdc.rpt 2>/dev/null | head -1)
[ -n "$cdc" ] && python3 common/tools/vivado_cdc_check.py "$cdc" | tail -12
if [ "$PROG" = 1 ]; then
    bit=$(ls -t build_a7/*.bit | head -1)
    vivado -mode batch -nojournal -nolog -source edge_a7/program_edge_a7.tcl -tclargs "$bit"
fi
