// SPDX-License-Identifier: BSD-3-Clause
// hdmi_audio_test.sdc -- the 50 MHz board clock; the two audio PLLs and the switched audio clock (as tang/m5/tang_m5.sdc); the
// HDMI clocks (125 / 25 MHz, one PLL). The domains meet only through synchronisers (keys, the rate shown, i2s_rx's toggle).
create_clock -name sys_clk -period 20 -waveform {0 10} [get_ports {sys_clk}]
create_generated_clock -name clk_a45 -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 28 -divide_by 31 [get_pins {u_pll_a45/PLL_inst/CLKOUT0}]
create_generated_clock -name clk_a49 -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 58 -divide_by 59 [get_pins {u_pll_a49/PLL_inst/CLKOUT0}]
create_clock -name clk_aud -period 20.345 -waveform {0 10.172} [get_nets {clk_aud}]
create_generated_clock -name clk_5x -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 5 -divide_by 2 [get_pins {u_pll_v/PLL_inst/CLKOUT0}]
create_generated_clock -name clk_pix -source [get_pins {u_pll_v/PLL_inst/CLKOUT0}] -master_clock clk_5x -divide_by 5 [get_pins {u_clkdiv/CLKOUT}]
set_clock_groups -asynchronous -group [get_clocks {sys_clk}] -group [get_clocks {clk_a45}] -group [get_clocks {clk_a49}] -group [get_clocks {clk_aud}] -group [get_clocks {clk_5x clk_pix}]
