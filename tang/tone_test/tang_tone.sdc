// SPDX-License-Identifier: BSD-3-Clause
// tang_tone.sdc -- the 50 MHz board clock; the PLL outputs (22.58 / 24.58 MHz) are derived from it by the timing analyser.
create_clock -name sys_clk -period 20 -waveform {0 10} [get_ports {sys_clk}]
