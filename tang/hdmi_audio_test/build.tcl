# SPDX-License-Identifier: BSD-3-Clause
# build.tcl -- Tang Console 138K: HDMI audio test (gw_sh; Education edition). Run from this folder:
#   C:\Gowin\Gowin_V1.9.11.03_Education_x64\IDE\bin\gw_sh.exe build.tcl > build_log.txt 2>&1
# Output: impl\pnr\hdmi_audio_test.fs (load it into SRAM with the Programmer: the test needs no flash and no BL616)
set_device GW5AST-LV138PG484AC1/I0 -device_version B
file mkdir impl
file delete -force impl/pnr/hdmi_audio_test.fs
foreach f {hdmi_audio_test_top.v ha_screen.v ../bl616_link/hdmi_tx.v ../bl616_link/dvi_tx.v ../bl616_link/font8x16.v
           ../bl616_link/pll_link.v ../m5/pll_aud45.v ../m5/pll_aud49.v ../m5/clk_mux_gf.v ../tone_test/tone_gen.v
           ../../common/rtl/i2s_tx_ce.v} { add_file -type verilog $f }
add_file -type cst "hdmi_audio_test.cst"
add_file -type sdc "hdmi_audio_test.sdc"
set_option -top_module hdmi_audio_test_top
set_option -output_base_name hdmi_audio_test
set_option -include_path {.}
set_option -synthesis_tool gowinsynthesis
set_option -verilog_std sysv2017
set_option -use_sspi_as_gpio 1
set_option -use_mspi_as_gpio 1
set_option -place_option 3
set_option -route_option 2
run all
