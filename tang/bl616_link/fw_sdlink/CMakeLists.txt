# SPDX-License-Identifier: BSD-3-Clause
cmake_minimum_required(VERSION 3.15)
# bl616_sdlink: the microSD card through the FPGA (../sd_link_top.v) for the Tang Console (../README.md, test 3b).
# Bouffalo SDK 2.3.38+. FatFs R0.15 (ChaN; our ffconf.h: read only, exFAT, long names, fast seek) on diskio.c (sectors
# from the FPGA over UART1).
find_package(bouffalo_sdk REQUIRED HINTS $ENV{BL_SDK_BASE})
sdk_add_include_directories(fatfs)
target_sources(app PRIVATE fatfs/ff.c fatfs/ffunicode.c fatfs/diskio.c)
sdk_set_main_file(main.c)
project(bl616_sdlink)
