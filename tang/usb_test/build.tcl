# SPDX-License-Identifier: BSD-3-Clause
# build.tcl -- Tang Console 138K: USB full-speed link test on the FPGA USB-C port (gw_sh; Education edition is fine).
# Run from this folder:   C:\Gowin\Gowin_V1.9.11.03_Education_x64\IDE\bin\gw_sh.exe build.tcl > build_log.txt 2>&1
# Output: impl\pnr\tang_usb_test.fs
set_device GW5AST-LV138PG484AC1/I0 -device_version B
file mkdir impl
file delete -force impl/pnr/tang_usb_test.fs
add_file -type verilog "tang_usb_test_top.v"
add_file -type verilog "pll_usb48.v"
add_file -type verilog "../../ulx3s/us2_test/us2_soak_app.v"
foreach f {usb_cdc.v sie.v phy_rx.v phy_tx.v ctrl_endp.v bulk_endp.v in_fifo.v out_fifo.v} {
    add_file -type verilog "../../ulx3s/us2_test/usb_cdc/$f"
}
add_file -type cst "tang_usb_test.cst"
add_file -type sdc "tang_usb_test.sdc"
set_option -top_module tang_usb_test_top
set_option -output_base_name tang_usb_test
set_option -synthesis_tool gowinsynthesis
set_option -verilog_std sysv2017
set_option -use_sspi_as_gpio 1
set_option -use_mspi_as_gpio 1
set_option -oreg_in_iob 1
run all
