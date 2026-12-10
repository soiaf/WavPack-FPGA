// SPDX-License-Identifier: BSD-3-Clause
// link_test.sdc -- the 50 MHz board clock; the UART clock (120 MHz) and the HDMI clocks (125 MHz serial, 25 MHz pixel, from
// one PLL) are asynchronous to each other (the screen's text crosses through a dual-clock RAM).
create_clock -name sys_clk -period 20 -waveform {0 10} [get_ports {sys_clk}]
create_generated_clock -name clk_u -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 12 -divide_by 5 [get_pins {u_pll_u/PLL_inst/CLKOUT0}]
create_generated_clock -name clk_5x -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 5 -divide_by 2 [get_pins {u_pll_v/PLL_inst/CLKOUT0}]
create_generated_clock -name clk_pix -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 1 -divide_by 2 [get_pins {u_pll_v/PLL_inst/CLKOUT1}]
set_clock_groups -asynchronous -group [get_clocks {sys_clk}] -group [get_clocks {clk_u}] -group [get_clocks {clk_5x clk_pix}]
