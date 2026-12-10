@echo off
REM SPDX-License-Identifier: BSD-3-Clause
rem Builds the PC tools in a Visual Studio Developer Command Prompt (x64 Native Tools). Can be run from any folder:
rem   host\build_host.bat
rem The .exe files go to the repository root (run them from there: m5_host COM5 FILE.wv ...); object files to build_host\.
rem   m5_host      plays generated cases (p\NAME, pfull\NAME) or any .wv file; see the top of host\m5_host.c
rem   wv_scan      chunk sizes, decoder load, link use and health of .wv files or folders (wv_scan [--recursive] [--csv out.csv] FOLDER ...)
rem   uart_soak    PC-link soak test for edge_a7\uart_soak_top.v
rem   us2_soak     ULX3S US2 (USB in the FPGA) link test for ulx3s\us2_test\us2_test_top.v (us2_soak COM9)
rem   dsd_hwcheck  checks the DSD hardware model against the reference (dsd_hwcheck --selftest, dsd_hwcheck FILE.wv ...)
rem   dsd_check    decodes a DSD .wv on the PC exactly as the FPGA does (dsd_check FILE.wv --wav out.wav)
rem   wvc_check    checks the C model's hybrid lossless (.wv + .wvc) decoding (wvc_check FILE.wv [--ref REF.raw ...]; see its source)
rem   m5_dev       the Game Bub's player engine on the PC (m5_dev COM5 FILE.wv ...): plays as the device will, no reference decode
if /I "%VSCMD_ARG_TGT_ARCH%"=="x86" echo NOTE: this is a 32-bit (x86) prompt; long files need more memory than a 32-bit program gets. Use the "x64 Native Tools Command Prompt" if a long file fails to prepare.
setlocal
pushd "%~dp0.."
set "C=common\c"
set "T=common\tools"
set "GEN=%C%\wv_stream_gen.c %C%\dsd_ref.c %C%\unpack_cap.c %C%\wputils_cap.c %C%\bits.c %C%\metadata.c %C%\words.c %C%\float.c"
set "CCX=cl /nologo /O2 /D_CRT_SECURE_NO_WARNINGS /I%C% /Ihost /Fobuild_host\"
if not exist build_host mkdir build_host
%CCX% /Zi /Fdbuild_host\m5_host_c.pdb host\m5_host.c %C%\wv_desc.c %C%\wvs.c %GEN% /Fe:m5_host.exe /link /DEBUG /PDB:m5_host.pdb
if errorlevel 1 goto fail
%CCX% host\m5_dev.c %C%\m5_player.c %C%\wvs.c %C%\unpack_cap.c %C%\wputils_cap.c %C%\bits.c %C%\metadata.c %C%\words.c %C%\float.c %C%\cap_none.c /Fe:m5_dev.exe
if errorlevel 1 goto fail
%CCX% host\wv_scan.c %C%\dsd_hw.c %GEN% /Fe:wv_scan.exe
if errorlevel 1 goto fail
%CCX% edge_a7\uart_soak.c /Fe:uart_soak.exe
if errorlevel 1 goto fail
%CCX% ulx3s\us2_test\us2_soak.c /Fe:us2_soak.exe
if errorlevel 1 goto fail
%CCX% %T%\dsd_hwcheck.c %C%\dsd_hw.c %C%\dsd_ref.c setargv.obj /Fe:dsd_hwcheck.exe
if errorlevel 1 goto fail
%CCX% %T%\dsd_check.c %C%\dsd_ref.c /Fe:dsd_check.exe
if errorlevel 1 goto fail
%CCX% /DWVC_CHECK_STUBS %T%\wvc_check.c %C%\unpack_cap.c %C%\wputils_cap.c %C%\bits.c %C%\metadata.c %C%\words.c %C%\float.c /Fe:wvc_check.exe
if errorlevel 1 goto fail
echo built m5_host.exe wv_scan.exe uart_soak.exe us2_soak.exe dsd_hwcheck.exe dsd_check.exe wvc_check.exe in %CD%
popd
exit /b 0
:fail
echo BUILD FAILED
popd
exit /b 1
