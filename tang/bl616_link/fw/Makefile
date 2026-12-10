# SPDX-License-Identifier: BSD-3-Clause
# Build: make BL_SDK_BASE=<bouffalo_sdk> CROSS_COMPILE=<gcc-riscv-14.3.0>/bin/riscv64-unknown-elf-
# Output: build/build_out/bl616_linktest_bl616.bin (flash at 0x40000, after Sipeed's debugger at 0x0: ../README.md)
SDK_DEMO_PATH ?= $(abspath .)
BL_SDK_BASE ?= $(abspath ../../../../bl616/bouffalo_sdk_up)
CHIP ?= bl616
BOARD ?= bl616dk
CROSS_COMPILE ?= riscv64-unknown-elf-
export BL_SDK_BASE
include $(BL_SDK_BASE)/project.build
