# SPDX-License-Identifier: BSD-3-Clause
# build.tcl -- Tang Console 138K tone test, command-line build with Gowin's gw_sh (Education edition is fine).
# Run from this folder:   C:\Gowin\Gowin_V1.9.xx\IDE\bin\gw_sh.exe build.tcl
# Output: impl\pnr\tang_tone.fs  (program it with the Gowin Programmer)
set_device GW5AST-LV138PG484AC1/I0 -device_version B
add_file -type verilog "tang_tone_top.v"
add_file -type verilog "tone_gen.v"
add_file -type verilog "pll_aud44.v"
add_file -type verilog "pll_aud48.v"
add_file -type verilog "../../common/rtl/i2s_tx_ce.v"
add_file -type cst "tang_tone.cst"
add_file -type sdc "tang_tone.sdc"
set_option -top_module tang_tone_top
set_option -output_base_name tang_tone
set_option -synthesis_tool gowinsynthesis
set_option -verilog_std v2001
set_option -use_sspi_as_gpio 1
set_option -use_mspi_as_gpio 1
set_option -oreg_in_iob 1
run all
