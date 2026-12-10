# SPDX-License-Identifier: BSD-3-Clause
# Makefile -- the pack core's menu program (menu.c) for its PicoRV32 (RV32I), and the RAM module with it in
# (../rtl/gbpk_menu_ram.v, committed: rebuild only after changing the program).
#   make          needs a RISC-V GCC (Ubuntu / Debian: apt install gcc-riscv64-unknown-elf; any riscv*-elf-gcc with rv32i)
RVCC ?= riscv64-unknown-elf-gcc
RVOBJCOPY ?= $(subst gcc,objcopy,$(RVCC))
CFLAGS = -march=rv32i -mabi=ilp32 -Os -ffreestanding -fno-builtin -nostdlib -Wall -Wno-unused-function -ffunction-sections -fdata-sections
all: ../rtl/gbpk_menu_ram.v
menu.elf: start.S menu.c rt.c link.ld ../wvpak.h
	$(RVCC) $(CFLAGS) -T link.ld -Wl,--gc-sections -o $@ start.S menu.c rt.c
	$(subst gcc,size,$(RVCC)) $@
menu.bin: menu.elf
	$(RVOBJCOPY) -O binary $< $@
../rtl/gbpk_menu_ram.v: menu.bin make_menu_ram.py
	python3 make_menu_ram.py menu.bin $@
clean:
	rm -f menu.elf menu.bin
.PHONY: all clean
