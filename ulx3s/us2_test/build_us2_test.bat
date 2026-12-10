@echo off
REM SPDX-License-Identifier: BSD-3-Clause
rem ULX3S US2 link-test bitstream (OSS CAD Suite shell; run from any folder); outputs in build_ulx3s\us2_test\
rem Program:  fujprog build_ulx3s\us2_test\us2_test.bit   (through US1), then plug in US2 and run us2_soak on its COM port.
setlocal
pushd "%~dp0..\.."
if not exist build_ulx3s\us2_test mkdir build_ulx3s\us2_test
set D=build_ulx3s\us2_test
set U=ulx3s\us2_test
set SRC=%U%\us2_test_top.v %U%\pll_25_48.v %U%\us2_soak_app.v %U%\usb_cdc\bulk_endp.v %U%\usb_cdc\ctrl_endp.v %U%\usb_cdc\in_fifo.v %U%\usb_cdc\out_fifo.v %U%\usb_cdc\phy_rx.v %U%\usb_cdc\phy_tx.v %U%\usb_cdc\sie.v %U%\usb_cdc\usb_cdc.v
yosys -q -l %D%\yosys.log -p "read_verilog %SRC%; synth_ecp5 -top us2_test_top -json %D%\us2_test.json"
if errorlevel 1 goto fail
nextpnr-ecp5 --85k --package CABGA381 --json %D%\us2_test.json --lpf ulx3s\ulx3s_v20.lpf --textcfg %D%\us2_test.config --freq 48 --seed 1 --report %D%\timing_report.json 2> %D%\nextpnr.log
if errorlevel 1 goto fail
findstr /C:"TRELLIS_FF" /C:"TRELLIS_COMB" /C:"DP16KD" /C:"Max frequency" %D%\nextpnr.log
ecppack %D%\us2_test.config %D%\us2_test.bit
if errorlevel 1 goto fail
echo built %D%\us2_test.bit
popd
exit /b 0
:fail
echo BUILD FAILED
popd
exit /b 1
