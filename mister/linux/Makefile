# SPDX-License-Identifier: BSD-3-Clause
# Makefile -- wvplayer, the MiSTer player's Linux side.
#   make                 for the DE10-Nano: arm-linux-gnueabihf-gcc, one static executable (no library versions to match);
#                        Ubuntu / Debian: sudo apt install gcc-arm-linux-gnueabihf
#   make CC=cc STATIC=   for this PC (the tests in test/)
R = ../..
CC ?= arm-linux-gnueabihf-gcc
ifeq ($(origin CC),default)
CC = arm-linux-gnueabihf-gcc
endif
STATIC ?= -static
OUT ?= wvplayer
P = $(R)/tang/player_fw
C = $(R)/common/c
SRC = main.c ff_posix.c posix_dir.c $(P)/tags.c $(P)/cover.c $(P)/tjpgd/tjpgd.c \
      $(C)/wvs.c $(C)/m5_player.c $(C)/unpack_cap.c $(C)/wputils_cap.c $(C)/bits.c $(C)/metadata.c $(C)/words.c $(C)/float.c $(C)/cap_none.c
CFLAGS ?= -O2 -Wall -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable
$(OUT): $(SRC) ff.h $(P)/ui.inc.c $(P)/cover.h
	$(CC) $(CFLAGS) -DWVS_FILE_HOOKS -DCOVER_N=240 -DCOVER_ACC=240 -I. -I$(P) -I$(C) -o $@ $(SRC) -lm $(STATIC)
clean:
	rm -f wvplayer wvplayer_pc
.PHONY: clean
