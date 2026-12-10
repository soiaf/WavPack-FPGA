# SPDX-License-Identifier: BSD-3-Clause
cmake_minimum_required(VERSION 3.15)
# tang_player: the Tang Console 138K standalone player's BL616 firmware (README.md). Bouffalo SDK 2.3.38+.
# The stream builder and player engine are common/c (shared with the PC host and the Game Bub); FatFs R0.15 (ChaN) from
# ../bl616_link/fw_sdlink/fatfs (read only, exFAT, long names, fast seek; its diskio.c reads sectors through link_sd_read).
find_package(bouffalo_sdk REQUIRED HINTS $ENV{BL_SDK_BASE})
set(COMMON ${CMAKE_CURRENT_SOURCE_DIR}/../../common/c)
set(FATFS ${CMAKE_CURRENT_SOURCE_DIR}/../bl616_link/fw_sdlink/fatfs)
sdk_add_include_directories(${FATFS} ${COMMON} .)
sdk_add_compile_definitions(-DWVS_FILE_HOOKS)
target_sources(app PRIVATE ${FATFS}/ff.c ${FATFS}/ffunicode.c ${FATFS}/diskio.c fileio.c cover.c tags.c tjpgd/tjpgd.c
    ${COMMON}/wvs.c ${COMMON}/m5_player.c ${COMMON}/unpack_cap.c ${COMMON}/wputils_cap.c ${COMMON}/bits.c ${COMMON}/metadata.c
    ${COMMON}/words.c ${COMMON}/float.c ${COMMON}/cap_none.c)
sdk_set_main_file(main.c)
project(tang_player)
