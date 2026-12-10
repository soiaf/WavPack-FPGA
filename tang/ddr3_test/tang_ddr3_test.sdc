// SPDX-License-Identifier: BSD-3-Clause
// tang_ddr3_test.sdc -- as Sipeed's ddr3_1v4_hs.sdc (TangMega-138K-example ddr_memory_test_uart, Apache-2.0), with this design's
// clocks: the 50 MHz board clock, the 400 MHz DDR3 memory clock and the controller's 100 MHz user clock, asynchronous to each other.
create_clock -name sys_clk -period 20 -waveform {0 10} [get_ports {sys_clk}]
create_clock -name clk400 -period 2.5 -waveform {0 1.25} [get_nets {memory_clk}]
create_clock -name clk1x -period 10 -waveform {0 5} [get_pins {u_ddr3/gw3_top/u_ddr_phy_top/fclkdiv/CLKOUT}]
set_clock_groups -asynchronous -group [get_clocks {sys_clk}] -group [get_clocks {clk400}] -group [get_clocks {clk1x}]
