// SPDX-License-Identifier: BSD-3-Clause
// tang_m5_ddr3.sdc -- the DDR3 clocks of BUF_DDR3 builds (build.tcl adds this after tang_m5.sdc): the 400 MHz memory clock and
// the controller's 100 MHz user clock (as tang/ddr3_test, from Sipeed's ddr3_1v4_hs.sdc). Both are asynchronous to every other
// clock: the IP's own crossings (from the 50 MHz board clock) and ddr_phys_bridge's two-phase handshake (main clock <-> user clock).
create_clock -name clk_ddr4x -period 2.5 -waveform {0 1.25} [get_nets {memory_clk}]
create_clock -name clk_ddr -period 10 -waveform {0 5} [get_pins {u_ddr3/gw3_top/u_ddr_phy_top/fclkdiv/CLKOUT}]
set_clock_groups -asynchronous -group [get_clocks {clk_ddr4x}] -group [get_clocks {clk_ddr}] -group [get_clocks {sys_clk}]
set_clock_groups -asynchronous -group [get_clocks {clk_ddr4x}] -group [get_clocks {clk_main}]
set_clock_groups -asynchronous -group [get_clocks {clk_ddr4x}] -group [get_clocks {clk_uart}]
set_clock_groups -asynchronous -group [get_clocks {clk_ddr4x}] -group [get_clocks {clk_usb}]
set_clock_groups -asynchronous -group [get_clocks {clk_ddr4x}] -group [get_clocks {clk_a45}]
set_clock_groups -asynchronous -group [get_clocks {clk_ddr4x}] -group [get_clocks {clk_a49}]
set_clock_groups -asynchronous -group [get_clocks {clk_ddr4x}] -group [get_clocks {clk_aud}]
set_clock_groups -asynchronous -group [get_clocks {clk_ddr}] -group [get_clocks {clk_main}]
set_clock_groups -asynchronous -group [get_clocks {clk_ddr}] -group [get_clocks {clk_uart}]
set_clock_groups -asynchronous -group [get_clocks {clk_ddr}] -group [get_clocks {clk_usb}]
set_clock_groups -asynchronous -group [get_clocks {clk_ddr}] -group [get_clocks {clk_a45}]
set_clock_groups -asynchronous -group [get_clocks {clk_ddr}] -group [get_clocks {clk_a49}]
set_clock_groups -asynchronous -group [get_clocks {clk_ddr}] -group [get_clocks {clk_aud}]
