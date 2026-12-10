@echo off
REM SPDX-License-Identifier: BSD-3-Clause
rem build.bat -- the MiSTer core with Quartus Prime Lite 17.0.2. Run in this folder (mister\).
rem   1. the framework, once:  python setup_sys.py
rem   2. this script: output_files\WavPack.rbf (copy it to the MiSTer SD card, e.g. /media/fat/_Utility/WavPack.rbf)
rem QUARTUS: the folder holding quartus_sh.exe (default C:\intelFPGA_lite\17.0\quartus\bin64).
if "%QUARTUS%"=="" set QUARTUS=C:\intelFPGA_lite\17.0\quartus\bin64
if not exist sys\sys.qip (echo sys\ is missing: run "python setup_sys.py" first & exit /b 1)
"%QUARTUS%\quartus_sh.exe" --flow compile WavPack > build_log.txt 2>&1
if errorlevel 1 (echo Quartus failed: see build_log.txt & exit /b 1)
echo done: output_files\WavPack.rbf  (reports: output_files\WavPack.fit.summary, WavPack.sta.summary)
