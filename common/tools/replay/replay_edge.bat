@echo off
REM SPDX-License-Identifier: BSD-3-Clause
rem replay_edge.bat COMx [path\to\m5_host.exe]  --  the fuzz-generated files on the Edge board.
rem Run from the replay folder (the one holding pcm\, pcm_large\, dsd_44100\ ...). Needs the Edge's 75 MHz Vivado bitstream
rem (m5_a7_192_75) and an m5_host.exe built from this version of the repository (host\build_host.bat).
rem Each folder is played file by file (--no-gapless: one verdict per file). The logs go to logs\; the last line of each is
rem "M5 ALL PASS: N case(s), 0 failed" or "M5 FAIL: N case(s), K failed". Takes about 15-20 minutes in all.
setlocal
if "%~1"=="" (echo usage: replay_edge.bat COMx [m5_host.exe] & exit /b 2)
set PORT=%~1
set HOST=%~2
if "%HOST%"=="" set HOST=m5_host.exe
if not exist logs mkdir logs
call :run pcm
call :run pcm_large
call :run dsd_44100 --dsd-rate 44100
call :run dsd_88200 --dsd-rate 88200
call :run dsd_176400 --dsd-rate 176400
call :run dsd_native --dsd-native
echo.
echo ===== summary =====
for %%d in (pcm pcm_large dsd_44100 dsd_88200 dsd_176400 dsd_native) do (
    <nul set /p=%%d:
    findstr /C:"M5 ALL PASS" /C:"M5 FAIL:" logs\%%d.log
)
echo (send the logs folder back if anything failed)
exit /b 0

:run
set D=%1
shift
echo %D% ...
"%HOST%" %PORT% %D% --no-gapless %1 %2 > logs\%D%.log 2>&1
set RC=%errorlevel%
echo m5_host exit code %RC% >> logs\%D%.log
findstr /C:"M5 ALL PASS" /C:"M5 FAIL:" logs\%D%.log || echo   %D%: NO VERDICT - m5_host stopped early, exit code %RC% (see logs\%D%.log)
exit /b 0
