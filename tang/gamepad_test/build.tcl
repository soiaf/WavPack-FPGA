# SPDX-License-Identifier: BSD-3-Clause
# build.tcl -- Tang Console 138K, test 4: the gamepad on the USB-A ports (gw_sh; Education edition). Run from this folder:
#   C:\Gowin\Gowin_V1.9.11.03_Education_x64\IDE\bin\gw_sh.exe build.tcl > build_log.txt 2>&1
# Output: impl\pnr\gamepad_test.fs (load it into SRAM with the Programmer: the test needs no flash and no BL616)
set_device GW5AST-LV138PG484AC1/I0 -device_version B
file mkdir impl
file delete -force impl/pnr/gamepad_test.fs
foreach f {gamepad_test_top.v gp_screen.v ../bl616_link/font8x16.v ../bl616_link/dvi_tx.v ../bl616_link/pll_link.v
           ../../common/rtl/usb_hid_host/usb_hid_host.v ../../common/rtl/usb_hid_host/usb_hid_host_rom.v} { add_file -type verilog $f }
add_file -type cst "gamepad_test.cst"
add_file -type sdc "gamepad_test.sdc"
set_option -top_module gamepad_test_top
set_option -output_base_name gamepad_test
set_option -include_path {.}
set_option -synthesis_tool gowinsynthesis
set_option -verilog_std sysv2017
set_option -use_sspi_as_gpio 1
set_option -use_mspi_as_gpio 1
set_option -place_option 3
set_option -route_option 2
run all
