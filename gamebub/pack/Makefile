# SPDX-License-Identifier: BSD-3-Clause
# Makefile -- mkwvpak (builds a Game Bub pack file) and wvpak_check (checks one).
#   make                    Linux / macOS (any C compiler)
#   make                    Windows with MSYS2 / MinGW-w64 (detected); or use build_pack.bat with Visual Studio
#   make win                from Linux: Windows .exe files with the MinGW-w64 cross compiler (x86_64-w64-mingw32-gcc)
#   make test               test/run_test.sh (Linux)
R = ../..
CC ?= cc
P = $(R)/tang/player_fw
C = $(R)/common/c
L = $(R)/mister/linux
COMMON = mkwvpak.c $(P)/tags.c $(P)/cover.c $(P)/tjpgd/tjpgd.c \
      $(C)/wvs.c $(C)/m5_player.c $(C)/unpack_cap.c $(C)/wputils_cap.c $(C)/bits.c $(C)/metadata.c $(C)/words.c $(C)/float.c $(C)/cap_none.c
CFLAGS ?= -O2 -Wall -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable
DEFS = -DWVS_FILE_HOOKS -DCOVER_N=120 -DCOVER_ACC=120 -I. -I$(L) -I$(P) -I$(C)
ifeq ($(OS),Windows_NT)
all: mkwvpak.exe wvpak_check.exe
mkwvpak.exe: $(COMMON) win/ff_win.c win/win_os.c wvpak.h pack_os.h
	$(CC) $(CFLAGS) $(DEFS) -D__USE_MINGW_ANSI_STDIO=1 -o $@ $(COMMON) win/ff_win.c win/win_os.c -lm -lshell32 -static
wvpak_check.exe: wvpak_check.c win/win_os.c wvpak.h pack_os.h $(C)/m2_proto.h
	$(CC) $(CFLAGS) -D__USE_MINGW_ANSI_STDIO=1 -I. -I$(C) -o $@ wvpak_check.c win/win_os.c -lshell32 -static
else
all: mkwvpak wvpak_check
endif
mkwvpak: $(COMMON) $(L)/ff_posix.c $(L)/posix_dir.c wvpak.h pack_os.h
	$(CC) $(CFLAGS) $(DEFS) -o $@ $(COMMON) $(L)/ff_posix.c $(L)/posix_dir.c -lm
wvpak_check: wvpak_check.c wvpak.h pack_os.h $(C)/m2_proto.h
	$(CC) $(CFLAGS) -I. -I$(C) -o $@ wvpak_check.c
WINCC ?= x86_64-w64-mingw32-gcc
win:
	$(MAKE) OS=Windows_NT CC=$(WINCC) mkwvpak.exe wvpak_check.exe
test: all
	sh test/run_test.sh
clean:
	rm -f mkwvpak wvpak_check mkwvpak.exe wvpak_check.exe
.PHONY: all win test clean
