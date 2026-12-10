#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# Builds the PC tools on Linux (gcc or cc) into the repository root, like host\build_host.bat on Windows; run from any folder.
#   m5_host  m5_dev (the Game Bub's player engine on the PC)  m5_emu (software board on a pty, for testing m5_host)  wv_scan  uart_soak  us2_soak  dsd_hwcheck  dsd_check
#   wvc_check (the C model's hybrid lossless decoding against a reference: common/tools/wvc_check.c)
set -e
cd "$(dirname "$0")/.."
CC=${CC:-cc}
C=common/c; T=common/tools
GEN="$C/wv_stream_gen.c $C/dsd_ref.c $C/unpack_cap.c $C/wputils_cap.c $C/bits.c $C/metadata.c $C/words.c $C/float.c"
F="-O2 -I$C -Ihost"
$CC $F -o m5_host host/m5_host.c $C/wv_desc.c $C/wvs.c $GEN -lm
$CC $F -o m5_dev host/m5_dev.c $C/m5_player.c $C/wvs.c $C/unpack_cap.c $C/wputils_cap.c $C/bits.c $C/metadata.c $C/words.c $C/float.c $C/cap_none.c -lm
$CC $F -D_GNU_SOURCE -o m5_emu host/m5_emu.c $GEN -lm
$CC $F -o wv_scan host/wv_scan.c $C/dsd_hw.c $GEN -lm
$CC $F -o uart_soak edge_a7/uart_soak.c
$CC $F -o us2_soak ulx3s/us2_test/us2_soak.c
$CC $F -o dsd_hwcheck $T/dsd_hwcheck.c $C/dsd_hw.c $C/dsd_ref.c -lm
$CC $F -o dsd_check $T/dsd_check.c $C/dsd_ref.c -lm
$CC $F -DWVC_CHECK_STUBS -o wvc_check $T/wvc_check.c $C/unpack_cap.c $C/wputils_cap.c $C/bits.c $C/metadata.c $C/words.c $C/float.c -lm
echo "built m5_host m5_dev m5_emu wv_scan uart_soak us2_soak dsd_hwcheck dsd_check wvc_check in $(pwd)"
