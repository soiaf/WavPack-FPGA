# SPDX-License-Identifier: BSD-3-Clause
cmake_minimum_required(VERSION 3.15)
# bl616_sdtest: BL616 SD card test for the Tang Console (see ../README.md, test 3). Bouffalo SDK 2.3.38+.
# FatFs R0.15 (ChaN, the copy in fatfs/ with our ffconf.h: read only, exFAT, long names) instead of the SDK's component.
find_package(bouffalo_sdk REQUIRED HINTS $ENV{BL_SDK_BASE})
sdk_add_include_directories(fatfs)
sdk_add_include_directories(sdh)
target_sources(app PRIVATE fatfs/ff.c fatfs/ffunicode.c fatfs/diskio.c)
# the SDK's SD host and SD card drivers (bsp/common/sdh, Apache-2.0), copied with a fix in sdh_host.c (slow clocks)
target_sources(app PRIVATE sdh/sdh_host.c sdh/sdh_sd.c sdh/sdh_osal.c)
sdk_set_main_file(main.c)
project(bl616_sdtest)
