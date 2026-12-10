@echo off
REM SPDX-License-Identifier: BSD-3-Clause
rem Makes a snapshot of the repository for the Linux / Vivado machine: exactly the committed files (no build outputs, no
rem uncommitted edits), in a zip named after the commit, with VERSION stamped with that commit (the Vivado build reports it in
rem build_a7\<name>_rpt\summary.txt as "source ..."). Run from any folder:
rem   host\snapshot.bat              -> wavpack_fpga_<commit>.zip in the folder above the repository
rem   host\snapshot.bat D:\transfer  -> the zip in D:\transfer
rem On the Linux machine: unzip it into a NEW folder, build there (edge_a7/build_edge_a7.sh 75), never edit there.
setlocal
pushd "%~dp0.."
for /f %%h in ('git rev-parse --short HEAD') do set "H=%%h"
if "%H%"=="" (echo not a git repository, or git is not installed & popd & exit /b 1)
set "DEST=%~1"
if "%DEST%"=="" set "DEST=.."
git status --porcelain --untracked-files=no | findstr . >nul && (
  echo WARNING: there are uncommitted changes; they are NOT in the snapshot ^(git status shows them^).
)
git archive --format=zip --prefix=wavpack_fpga/ -o "%DEST%\wavpack_fpga_%H%.zip" HEAD
if errorlevel 1 (echo SNAPSHOT FAILED & popd & exit /b 1)
echo wrote %DEST%\wavpack_fpga_%H%.zip  (commit %H%)
popd
exit /b 0
