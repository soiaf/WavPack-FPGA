@echo off
REM SPDX-License-Identifier: BSD-3-Clause
rem Builds mkwvpak.exe and wvpak_check.exe with Visual Studio, in a Developer Command Prompt ("x64 Native Tools Command
rem Prompt"), as host\build_host.bat builds the other PC tools. Can be run from any folder:
rem   gamebub\pack\build_pack.bat
rem The .exe files go next to this file (gamebub\pack\), object files to build_pack\. With MSYS2 / MinGW-w64, "make" in this
rem folder does the same.
setlocal
pushd "%~dp0"
set "R=..\.."
set "P=%R%\tang\player_fw"
set "C=%R%\common\c"
set "CCX=cl /nologo /O2 /D_CRT_SECURE_NO_WARNINGS /D_CRT_NONSTDC_NO_WARNINGS /I. /I%R%\mister\linux /I%P% /I%C% /Fobuild_pack\"
if not exist build_pack mkdir build_pack
%CCX% /DWVS_FILE_HOOKS /DCOVER_N=120 /DCOVER_ACC=120 /Femkwvpak.exe mkwvpak.c %P%\tags.c %P%\cover.c %P%\tjpgd\tjpgd.c ^
  %C%\wvs.c %C%\m5_player.c %C%\unpack_cap.c %C%\wputils_cap.c %C%\bits.c %C%\metadata.c %C%\words.c %C%\float.c %C%\cap_none.c ^
  win\ff_win.c win\win_os.c shell32.lib || goto fail
%CCX% /Fewvpak_check.exe wvpak_check.c win\win_os.c shell32.lib || goto fail
echo Built gamebub\pack\mkwvpak.exe and gamebub\pack\wvpak_check.exe
popd
exit /b 0
:fail
echo BUILD FAILED
popd
exit /b 1
