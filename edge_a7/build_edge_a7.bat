@echo off
REM SPDX-License-Identifier: BSD-3-Clause
rem Edge Artix-7 build (Vivado in PATH, e.g. run C:\Xilinx\Vivado\<ver>\settings64.bat first). Run from the repository root
rem (the folder with common\ and edge_a7\):   edge_a7\build_edge_a7.bat any [25] [bram] [35t] [phase:157.5] [gen:NAME:VALUE] [prog]
rem   any | 192   default: any sample rate 6..192 kHz (49.17 MHz audio clock), 37.5 MHz decoder, SDRAM buffer
rem   44 | 48     slower audio clock builds (44.1 family up to 88.2 kHz, 48 family up to 48 kHz); 96 does not exist on this board
rem   25          25 MHz decoder fallback (then pass  -- --mhz 25  to run_m5_hw.py so the load figure is right)
rem   75          75 MHz decoder and SDRAM clock (MAIN37 = 2; with sweep: the 75 MHz sweep)
rem   cas:N       SDRAM read capture clocks (default 2 at 37.5 MHz, 3 at 75 MHz)
rem   explore     Explore placement / routing directives (slower, better timing)
rem   bitonfail   write <name>_TIMINGFAIL.bit even when timing fails (experiments only)
rem   bram        64 KB on-chip buffer instead of the SDRAM (run the host with  -- --bram)
rem   35t         XC7A35T part (the design does NOT fit it: about 101 % of the LUTs, 140 % of the block RAM)
rem   baud:N      PC link rate in Mbaud: 12 (default), 8, 6 or 3 (m5_host finds 12 and 3 by itself)
rem   phase:N     SDRAM chip clock phase in degrees (from sweep_report.py; default 157.5 at 37.5 MHz, 292.5 at 75 MHz)
rem   gen:N:V     extra top-level parameter, e.g. gen:SEG_AN_OFF:0  or  gen:BTN_POLARITY:1  (repeatable)
rem   (':' rather than '=' because cmd splits arguments at '=')
rem   sweep       build the SDRAM phase-sweep bitstream instead of the player (sdram_sweep_top)
rem   soak        build the PC-link soak test (uart_soak_top: echo at 12/8/6/3 Mbaud, chosen with the right button)
rem   prog        program the board over JTAG afterwards (volatile; the .mcs in build_a7\ is the SPI flash image)
setlocal EnableDelayedExpansion
findstr /C:"PACKAGE_PIN TODO" edge_a7\edge_a7.xdc >nul
if not errorlevel 1 (
  echo edge_a7\edge_a7.xdc still has pins marked TODO. Fill them in from the board's constraints file first:
  findstr /C:"PACKAGE_PIN TODO" edge_a7\edge_a7.xdc
  exit /b 1
)
if not exist build_a7 mkdir build_a7
set "TOP=edge_a7_top"
set "FAM=192"
set "MAIN=37"
set "BUF=sdram"
set "PART=xc7a100tftg256-1"
set "PHASE="
set "CAS="
set "STRAT=default"
set "BOF=0"
set "BAUD=12"
set "PROG=0"
set "EXTRA="
for %%A in (%*) do (
  set "ARG=%%~A"
  if /I "!ARG!"=="any"   set "FAM=192"
  if /I "!ARG!"=="192"   set "FAM=192"
  if /I "!ARG!"=="44"    set "FAM=44"
  if /I "!ARG!"=="48"    set "FAM=48"
  if /I "!ARG!"=="25"    set "MAIN=25"
  if /I "!ARG!"=="75"    set "MAIN=75"
  if /I "!ARG!"=="explore" set "STRAT=explore"
  if /I "!ARG!"=="bitonfail" set "BOF=1"
  if /I "!ARG:~0,4!"=="cas:" set "CAS=!ARG:~4!"
  if /I "!ARG!"=="bram"  set "BUF=bram"
  if /I "!ARG!"=="35t"   set "PART=xc7a35tftg256-1"
  if /I "!ARG!"=="sweep" set "TOP=sdram_sweep_top"
  if /I "!ARG!"=="soak"  set "TOP=uart_soak_top"
  if /I "!ARG:~0,5!"=="baud:" set "BAUD=!ARG:~5!"
  if /I "!ARG!"=="prog"  set "PROG=1"
  if /I "!ARG:~0,6!"=="phase:" set "PHASE=!ARG:~6!"
  if /I "!ARG:~0,4!"=="gen:" (
    set "G=!ARG:~4!"
    set "EXTRA=!EXTRA! !G::==!"
  )
)
set "PCA="
if not "%PHASE%"=="" set "PCA=phase=%PHASE%"
if not "%CAS%"=="" set "PCA=!PCA! cas=%CAS%"
vivado -mode batch -nojournal -log build_a7\vivado_last.log -source edge_a7\build_edge_a7.tcl -tclargs top=%TOP% family=%FAM% main=%MAIN% buffer=%BUF% baud=%BAUD% part=%PART% strategy=%STRAT% bitonfail=%BOF% !PCA! !EXTRA!
if errorlevel 1 (
  echo BUILD FAILED - see build_a7\vivado_last.log
  exit /b 1
)
set "CDCR="
for /f "delims=" %%D in ('dir /b /ad /o:-d build_a7\*_rpt 2^>nul') do if not defined CDCR set "CDCR=build_a7\%%D\routed_cdc.rpt"
if defined CDCR if exist "!CDCR!" python common\tools\vivado_cdc_check.py "!CDCR!"
if "%PROG%"=="1" (
  set "BIT="
  for /f "delims=" %%F in ('dir /b /o:-d build_a7\*.bit') do if not defined BIT set "BIT=build_a7\%%F"
  vivado -mode batch -nojournal -nolog -source edge_a7\program_edge_a7.tcl -tclargs !BIT!
)
