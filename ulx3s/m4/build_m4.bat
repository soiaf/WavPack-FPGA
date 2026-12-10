@echo off
REM SPDX-License-Identifier: BSD-3-Clause
rem M4 bitstream build for the ULX3S (legacy; OSS CAD Suite shell, any folder: ulx3s\m4\build_m4.bat; outputs in build_ulx3s\)
rem usage: build_m4.bat            -> build_ulx3s\m4_top.bit   (add "prog" to also program the board: build_m4.bat prog)
setlocal
pushd "%~dp0..\.."
if not exist build_ulx3s mkdir build_ulx3s
set SRC=ulx3s\m4\m4_top.v ulx3s\m4\m4_core.v common\rtl\stream_decoder.v common\rtl\stream_frame_rx.v common\rtl\stream_byte_fifo3.v common\rtl\stream_desc_q.v common\rtl\stream_status_tx.v common\rtl\stream_sample_fifo.v common\rtl\stream_samples_tx.v common\rtl\stream_bd_tx.v common\rtl\uart.v common\rtl\async_fifo.v common\rtl\uart_cdc_bridge.v ulx3s\pll_25_24_37p5.v
set CORE=common\rtl\core\gw_bitreader.v common\rtl\core\gw_decoder_common.v common\rtl\core_old\gw_decorr_fusion_general3.v common\rtl\core\gw_postproc.v common\rtl\core_old\decorr_generic.v common\rtl\core_old\decorr_mono_generic.v common\rtl\core_old\decorr_mono_term17.v common\rtl\core_old\decorr_mono_term18.v common\rtl\core_old\decorr_term17.v common\rtl\core_old\decorr_term18.v common\rtl\core_old\decorr_term_neg1.v common\rtl\core_old\decorr_term_neg2.v common\rtl\core_old\decorr_term_neg3.v common\rtl\core_old\decorr_mem_arbiter.v common\rtl\core_old\bram_sample_port.v common\rtl\core_old\sdram_sample_port.v

yosys -D OLD_DECORR -l build_ulx3s\yosys_m4.log -p "synth_ecp5 -top m4_top -json build_ulx3s\m4_top.json" %SRC% %CORE%
if errorlevel 1 goto fail
findstr /C:"Replacing memory" build_ulx3s\yosys_m4.log
nextpnr-ecp5 --85k --package CABGA381 --json build_ulx3s\m4_top.json --lpf ulx3s\ulx3s_v20.lpf --textcfg build_ulx3s\m4_top.config --freq 25 --seed 1 --report build_ulx3s\timing_report_m4.json 2> build_ulx3s\nextpnr_m4.log
if errorlevel 1 goto fail
findstr /C:"TRELLIS_FF" /C:"TRELLIS_COMB" /C:"DP16KD" /C:"MULT18X18D" /C:"Max frequency" build_ulx3s\nextpnr_m4.log
ecppack build_ulx3s\m4_top.config build_ulx3s\m4_top.bit
if errorlevel 1 goto fail
echo built build_ulx3s\m4_top.bit
if /I "%1"=="prog" fujprog build_ulx3s\m4_top.bit
popd
goto :eof
:fail
echo BUILD FAILED - see build_ulx3s\yosys_m4.log / build_ulx3s\nextpnr_m4.log
popd
exit /b 1
