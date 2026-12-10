// SPDX-License-Identifier: BSD-3-Clause
// tang_m5_nopll.sdc -- for the bring-up experiment DEFINES=NO_MAINPLL (build.tcl picks it then): no main PLL, so only the board
// clock and the audio PLL's output.
create_clock -name sys_clk -period 20 -waveform {0 10} [get_ports {sys_clk}]
create_generated_clock -name clk_a45 -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 28 -divide_by 31 [get_pins {u_pll_a45/PLL_inst/CLKOUT0}]
create_generated_clock -name clk_a49 -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 58 -divide_by 59 [get_pins {u_pll_a49/PLL_inst/CLKOUT0}]
// the audio clock is one of the two through clk_mux_gf; they never clock the logic at the same time, and each is
// asynchronous to everything else. The switch's output (a LUT) does not pass the PLL clocks on in the analyser, which then made
// up a 100 MHz base clock there: define it, at the faster family's period, and put it in the groups.
create_clock -name clk_aud -period 20.345 -waveform {0 10.172} [get_nets {clk_aud}]
set_clock_groups -asynchronous -group [get_clocks {sys_clk}] -group [get_clocks {clk_a45}] -group [get_clocks {clk_a49}] -group [get_clocks {clk_aud}]
