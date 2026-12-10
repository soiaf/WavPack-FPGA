// SPDX-License-Identifier: BSD-3-Clause
// gamepad_test.sdc -- the 50 MHz board clock; USB 12 MHz and the HDMI clocks (125 / 25 MHz, one PLL) are asynchronous to each
// other (the screen synchronises the quasi-static values it shows).
create_clock -name sys_clk -period 20 -waveform {0 10} [get_ports {sys_clk}]
create_generated_clock -name clk_usb -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 6 -divide_by 25 [get_pins {u_pll_u/PLL_inst/CLKOUT0}]
create_generated_clock -name clk_5x -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 5 -divide_by 2 [get_pins {u_pll_v/PLL_inst/CLKOUT0}]
create_generated_clock -name clk_pix -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 1 -divide_by 2 [get_pins {u_pll_v/PLL_inst/CLKOUT1}]
set_clock_groups -asynchronous -group [get_clocks {sys_clk}] -group [get_clocks {clk_usb}] -group [get_clocks {clk_5x clk_pix}]
