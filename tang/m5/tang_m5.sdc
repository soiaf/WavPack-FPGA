// SPDX-License-Identifier: BSD-3-Clause
// tang_m5.sdc -- the 50 MHz board clock; the timing analyser derives the PLL outputs (37.5, 60, 22.58 MHz) from it.
// The clock-domain crossings (main <-> UART, main <-> audio) go through synchronisers and async FIFOs (common/rtl): paths the
// analyser reports between those clocks are not real timing paths. The per-clock Fmax in the timing report is what matters.
create_clock -name sys_clk -period 20 -waveform {0 10} [get_ports {sys_clk}]
// The PLL outputs as named generated clocks (the analyser's own "default_gen_clk" names cannot be used in constraints).
// VCO = 50 x 24 = 1200 MHz. Main = 1200 / 32 = 37.5 MHz (MAIN75 = 1: change -divide_by 32 to 16). UART = 1200 / 20 = 60 MHz. USB = 1200 / 25 = 48 MHz.
// Audio (44.1k family) = 50 x 14 / 31 = 22.58 MHz. The SDRAM chip clock (CLKOUT2) only drives its pin and is left alone.
create_generated_clock -name clk_main -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 24 -divide_by 32 [get_pins {u_pll_main/PLL_inst/CLKOUT0}]
create_generated_clock -name clk_uart -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 24 -divide_by 20 [get_pins {u_pll_main/PLL_inst/CLKOUT1}]
create_generated_clock -name clk_usb  -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 24 -divide_by 25 [get_pins {u_pll_main/PLL_inst/CLKOUT3}]
create_generated_clock -name clk_a45 -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 28 -divide_by 31 [get_pins {u_pll_a45/PLL_inst/CLKOUT0}]
create_generated_clock -name clk_a49 -source [get_ports {sys_clk}] -master_clock sys_clk -multiply_by 58 -divide_by 59 [get_pins {u_pll_a49/PLL_inst/CLKOUT0}]
// the audio clock is one of the two through clk_mux_gf; they never clock the logic at the same time, and each is
// asynchronous to everything else. The switch's output (a LUT) does not pass the PLL clocks on in the analyser, which then made
// up a 100 MHz base clock there: define it, at the faster family's period, and put it in the groups.
create_clock -name clk_aud -period 20.345 -waveform {0 10.172} [get_nets {clk_aud}]
// The domains are asynchronous (synchronisers and async FIFOs between them), so place and route need not time the crossings
// (synthesis had reported a -9.5 ns "path" from the main clock into the audio FIFO).
set_clock_groups -asynchronous -group [get_clocks {sys_clk}] -group [get_clocks {clk_main}] -group [get_clocks {clk_uart}] -group [get_clocks {clk_usb}] -group [get_clocks {clk_a45}] -group [get_clocks {clk_a49}] -group [get_clocks {clk_aud}]
