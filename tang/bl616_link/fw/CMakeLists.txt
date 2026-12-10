# SPDX-License-Identifier: BSD-3-Clause
cmake_minimum_required(VERSION 3.15)
# bl616_linktest: BL616 side of the Tang Console BL616 link test (see ../README.md). Bouffalo SDK 2.3.38+.
find_package(bouffalo_sdk REQUIRED HINTS $ENV{BL_SDK_BASE})
sdk_set_main_file(main.c)
project(bl616_linktest)
