# SPDX-License-Identifier: BSD-3-Clause
# build.tcl -- Tang Console 138K: the FPGA side of the BL616 link test (gw_sh; Education edition).
# Run from this folder:   C:\Gowin\Gowin_V1.9.11.03_Education_x64\IDE\bin\gw_sh.exe build.tcl > build_log.txt 2>&1
# Output: impl\pnr\bl616_link.fs (program it to the board's FLASH: the test runs with no PC attached, README)
set_device GW5AST-LV138PG484AC1/I0 -device_version B
file mkdir impl
file delete -force impl/pnr/bl616_link.fs
foreach f {link_test_top.v sd_probe.v text_term.v font8x16.v msg_rom.v dvi_tx.v uart_rt.v pll_link.v} { add_file -type verilog $f }
add_file -type cst "link_test.cst"
add_file -type sdc "link_test.sdc"
set_option -top_module link_test_top
set_option -output_base_name bl616_link
set_option -synthesis_tool gowinsynthesis
set_option -verilog_std sysv2017
set_option -use_sspi_as_gpio 1
set_option -use_mspi_as_gpio 1
set_option -place_option 3
set_option -route_option 2
run all
