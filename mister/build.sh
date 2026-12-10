#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# build.sh -- the MiSTer core with Quartus Prime Lite 17.0.2 on Linux. Run in this folder (mister/).
#   1. the framework, once:  python3 setup_sys.py
#   2. ./build.sh  ->  output_files/WavPack.rbf  (copy it to the MiSTer SD card, e.g. /media/fat/_Utility/WavPack.rbf;
#      MiSTer's own network shares or scp work too)
# QUARTUS: the folder holding quartus_sh (default ~/intelFPGA_lite/17.0/quartus/bin).
QUARTUS=${QUARTUS:-$HOME/intelFPGA_lite/17.0/quartus/bin}
[ -f sys/sys.qip ] || { echo "sys/ is missing: run 'python3 setup_sys.py' first"; exit 1; }
"$QUARTUS/quartus_sh" --flow compile WavPack > build_log.txt 2>&1 || { echo "Quartus failed: see build_log.txt"; exit 1; }
echo "done: output_files/WavPack.rbf  (reports: output_files/WavPack.fit.summary, WavPack.sta.summary)"
