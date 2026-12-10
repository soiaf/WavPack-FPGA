// SPDX-License-Identifier: BSD-3-Clause
// tang_usb_test.sdc -- 50 MHz board clock and the 48 MHz USB clock (PLL 50 x 24 / 25), asynchronous to each other
create_clock -name sys_clk -period 20 -waveform {0 10} [get_ports {sys_clk}]
create_generated_clock -name clk_usb -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 24 -divide_by 25 [get_pins {u_pll/PLL_inst/CLKOUT0}]
set_clock_groups -asynchronous -group [get_clocks {sys_clk}] -group [get_clocks {clk_usb}]
