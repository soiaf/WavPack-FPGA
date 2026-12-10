@echo off
REM SPDX-License-Identifier: BSD-3-Clause
rem M5 bitstream build for the ULX3S (OSS CAD Suite shell; can be run from any folder: ulx3s\build_m5.bat ...; outputs in build_ulx3s\)
rem usage: build_m5.bat FAMILY [25] [bram] [prog]
rem   FAMILY = any (= 192, the default choice: 49.17 MHz audio clock, ANY sample rate 6..192 kHz in one bitstream)
rem            96 (up to 96 kHz, 24.58 MHz, easier timing)   48 (up to 48 kHz)   44 (up to 88.2 kHz)   -- all of them play every rate up to their limit now
rem   (default)  the decoder runs at 37.5 MHz and the compressed-data buffer is in the SDRAM (4 MB ring, 32 block slots)
rem   25         = run the decoder at 25 MHz instead (fallback; slower, but more timing margin)
rem   bram       = fallback: 64 KB on-chip buffer instead of the SDRAM (4 block slots); run the host with  -- --bram
rem   prog       = also program the board
rem examples:  build_m5.bat any prog        build_m5.bat 44        build_m5.bat 96 prog        build_m5.bat 44 bram prog        build_m5.bat 44 25 prog
setlocal
pushd "%~dp0.."
if not exist build_ulx3s mkdir build_ulx3s
set FAM=%1
if "%FAM%"=="" goto usage
if /I "%FAM%"=="any" set FAM=192
set "M37=1"
set "SD=1"
set "NS=5"
set "FREQ=37.5"
set "TAG=%1"
set "PROG=0"
for %%A in (%2 %3 %4) do (
  if /I "%%A"=="25" set "M37=0"
  if /I "%%A"=="bram" set "SD=0"
  if /I "%%A"=="bram" set "NS=2"
  if /I "%%A"=="prog" set "PROG=1"
)
if "%M37%"=="0" set "FREQ=25"
if "%M37%"=="0" set "TAG=%TAG%_25"
if "%SD%"=="0" set "TAG=%TAG%_bram"
set SRC=ulx3s\m5_top.v common\rtl\m5_core.v common\rtl\m5_play.v common\rtl\audio_sink5.v common\rtl\audio_jack.v common\rtl\audio_ring.v common\rtl\crc32_frame.v common\rtl\i2s_tx_ce.v ulx3s\pll_audio_fam.v common\rtl\stream_decoder.v common\rtl\dsd\stream_dsd.v common\rtl\dsd\dsd_core.v common\rtl\dsd\dsd_hfilt.v common\rtl\dsd\dsd_pcm.v common\rtl\dsd\dsd_pcm_rom.v common\rtl\dsd\dsd_sink.v common\rtl\stream_frame_rx.v common\rtl\stream_byte_fifo3.v common\rtl\stream_byte_fifo_sd.v common\rtl\sdram_ctrl.v common\rtl\sdram_byte_port.v common\rtl\stream_desc_q.v common\rtl\cfg_queue.v common\rtl\stream_status_tx.v common\rtl\stream_sample_fifo.v common\rtl\stream_samples_tx.v common\rtl\stream_bd_tx.v common\rtl\uart.v common\rtl\async_fifo.v common\rtl\uart_cdc_bridge.v ulx3s\pll_25_24_37p5_sd.v
set CORE=common\rtl\core\gw_bitreader.v common\rtl\core\gw_decoder_common.v common\rtl\core_old\gw_decorr_fusion_general3.v common\rtl\core\gw_postproc.v common\rtl\core_old\decorr_generic.v common\rtl\core_old\decorr_mono_generic.v common\rtl\core_old\decorr_mono_term17.v common\rtl\core_old\decorr_mono_term18.v common\rtl\core_old\decorr_term17.v common\rtl\core_old\decorr_term18.v common\rtl\core_old\decorr_term_neg1.v common\rtl\core_old\decorr_term_neg2.v common\rtl\core_old\decorr_term_neg3.v common\rtl\core_old\decorr_mem_arbiter.v common\rtl\core_old\bram_sample_port.v common\rtl\core_old\sdram_sample_port.v

yosys -l build_ulx3s\yosys_m5_%TAG%.log -p "read_verilog -DOLD_DECORR %SRC% %CORE%; chparam -set FAMILY %FAM% -set MAIN37 %M37% -set SD_FIFO %SD% -set NS_LOG2 %NS% m5_top; synth_ecp5 -top m5_top -json build_ulx3s\m5_%TAG%.json"
if errorlevel 1 goto fail
nextpnr-ecp5 --85k --package CABGA381 --json build_ulx3s\m5_%TAG%.json --lpf ulx3s\ulx3s_v20.lpf --textcfg build_ulx3s\m5_%TAG%.config --freq %FREQ% --seed 1 --report build_ulx3s\timing_report_m5_%TAG%.json 2> build_ulx3s\nextpnr_m5_%TAG%.log
if errorlevel 1 goto fail
findstr /C:"TRELLIS_FF" /C:"TRELLIS_COMB" /C:"DP16KD" /C:"MULT18X18D" /C:"Max frequency" build_ulx3s\nextpnr_m5_%TAG%.log
ecppack build_ulx3s\m5_%TAG%.config build_ulx3s\m5_%TAG%.bit
if errorlevel 1 goto fail
echo built build_ulx3s\m5_%TAG%.bit
if "%PROG%"=="1" fujprog build_ulx3s\m5_%TAG%.bit
popd
goto :eof
:usage
echo usage: build_m5.bat any ^| 44 ^| 48 ^| 96 ^| 192 [25] [bram] [prog]
popd
exit /b 1
:fail
echo BUILD FAILED - see build_ulx3s\yosys_m5_%TAG%.log / build_ulx3s\nextpnr_m5_%TAG%.log
popd
exit /b 1
