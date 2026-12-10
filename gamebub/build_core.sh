#!/bin/bash
# SPDX-License-Identifier: BSD-3-Clause
# build_core.sh: run upstream's fpga/scripts/build_core.py with Vivado found as edge_a7/build_edge_a7.sh finds it.
#   gamebub/build_core.sh NAME CORE_CLASS [build_core.py options]   e.g.  gamebub/build_core.sh gameboy net.gamebub.core.gameboy.HandheldGameboy
# Output: $GAMEBUB_UPSTREAM/fpga/build/NAME/NAME.bit (+ .bit.hs); GAMEBUB_UPSTREAM defaults to ~/gamebub-upstream. Uses ~/gb-venv (edalize, heatshrink2) when it exists.
set -e
[ $# -ge 2 ] || { echo "usage: $0 NAME CORE_CLASS [build_core.py options]"; exit 2; }
UP="${GAMEBUB_UPSTREAM:-$HOME/gamebub-upstream}"
[ -d "$UP/fpga" ] || { echo "no $UP: run  sh gamebub/fetch_upstream.sh  first"; exit 1; }
cd "$UP/fpga"
if ! command -v vivado >/dev/null 2>&1; then
    for s in "${VIVADO_SETTINGS:-}" /tools/xilinx/2025.2/Vivado/settings64.sh /tools/Xilinx/2025.2/Vivado/settings64.sh /tools/Xilinx/Vivado/2025.2/settings64.sh \
             /opt/Xilinx/2025.2/Vivado/settings64.sh /opt/Xilinx/Vivado/2025.2/settings64.sh \
             "$HOME"/Xilinx/2025.2/Vivado/settings64.sh "$HOME"/Xilinx/Vivado/2025.2/settings64.sh \
             /tools/Xilinx/*/Vivado/settings64.sh /tools/Xilinx/Vivado/*/settings64.sh /opt/Xilinx/*/Vivado/settings64.sh \
             /opt/Xilinx/Vivado/*/settings64.sh "$HOME"/Xilinx/*/Vivado/settings64.sh "$HOME"/Xilinx/Vivado/*/settings64.sh; do
        if [ -n "$s" ] && [ -f "$s" ]; then . "$s"; break; fi
    done
fi
command -v vivado >/dev/null 2>&1 || { echo "vivado not found: source <install>/Vivado/settings64.sh first, or set VIVADO_SETTINGS"; exit 1; }
[ -z "${VIRTUAL_ENV:-}" ] && [ -f "$HOME/gb-venv/bin/activate" ] && . "$HOME/gb-venv/bin/activate"
python3 scripts/build_core.py --name "$1" --target gamebub_rev4 --build-root "build/$1" --core-class "$2" "${@:3}"
