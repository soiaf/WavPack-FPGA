#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# ULX3S US2 link-test bitstream (yosys + nextpnr-ecp5 + ecppack); outputs in build_ulx3s/us2_test/. Run from any folder.
# Program:  fujprog build_ulx3s/us2_test/us2_test.bit   (through US1), then plug in US2 and run us2_soak on its COM port.
set -e
cd "$(dirname "$0")/../.."
D=build_ulx3s/us2_test; mkdir -p $D
U=ulx3s/us2_test
SRC="$U/us2_test_top.v $U/pll_25_48.v $U/us2_soak_app.v $(ls $U/usb_cdc/*.v | tr '\n' ' ')"
yosys -q -l $D/yosys.log -p "read_verilog $SRC; synth_ecp5 -top us2_test_top -json $D/us2_test.json"
nextpnr-ecp5 --85k --package CABGA381 --json $D/us2_test.json --lpf ulx3s/ulx3s_v20.lpf --textcfg $D/us2_test.config \
    --freq 48 --seed 1 --report $D/timing_report.json 2> $D/nextpnr.log
grep -E "TRELLIS_FF|TRELLIS_COMB|DP16KD|EHXPLLL|Max frequency" $D/nextpnr.log | tail -8
ecppack $D/us2_test.config $D/us2_test.bit
echo "built $D/us2_test.bit"
