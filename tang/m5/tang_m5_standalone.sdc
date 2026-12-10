// SPDX-License-Identifier: BSD-3-Clause
// tang_m5_standalone.sdc -- the STANDALONE build's HDMI clocks (build.tcl appends it): 125 MHz serial from the PLL (u_pll_v), the
// 25 MHz pixel clock divided from it (u_clkdiv), asynchronous to every other clock (the screen's text crosses from the main clock through text_term's dual-clock RAM).
create_generated_clock -name clk_5x -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 5 -divide_by 2 [get_pins {u_pll_v/PLL_inst/CLKOUT0}]
create_generated_clock -name clk_pix -source [get_pins {u_pll_v/PLL_inst/CLKOUT0}] -master_clock clk_5x -divide_by 5 [get_pins {u_clkdiv/CLKOUT}]
set_clock_groups -asynchronous -group [get_clocks {clk_5x clk_pix}] -group [get_clocks {sys_clk}]
set_clock_groups -asynchronous -group [get_clocks {clk_5x clk_pix}] -group [get_clocks {clk_main}]
set_clock_groups -asynchronous -group [get_clocks {clk_5x clk_pix}] -group [get_clocks {clk_uart}]
set_clock_groups -asynchronous -group [get_clocks {clk_5x clk_pix}] -group [get_clocks {clk_usb}]
set_clock_groups -asynchronous -group [get_clocks {clk_5x clk_pix}] -group [get_clocks {clk_a45}]
set_clock_groups -asynchronous -group [get_clocks {clk_5x clk_pix}] -group [get_clocks {clk_a49}]
set_clock_groups -asynchronous -group [get_clocks {clk_5x clk_pix}] -group [get_clocks {clk_aud}]
set_clock_groups -asynchronous -group [get_clocks {clk_5x clk_pix}] -group [get_clocks {clk_ddr4x}]
set_clock_groups -asynchronous -group [get_clocks {clk_5x clk_pix}] -group [get_clocks {clk_ddr}]
