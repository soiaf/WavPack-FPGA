# SPDX-License-Identifier: BSD-3-Clause
# WavPack.sdc -- the core's own clock constraints. sys_top.sdc puts all of the core PLL's outputs in one group; here
# the three are made asynchronous to each other: every crossing between them is synchronised in the RTL (ddr_link and m5_core in
# the main clock, the player's audio side in the audio clock, the picture in the video clock).
set_clock_groups -asynchronous \
   -group [get_clocks {*|pll|pll_inst|altera_pll_i|*[0].*|divclk}] \
   -group [get_clocks {*|pll|pll_inst|altera_pll_i|*[1].*|divclk}] \
   -group [get_clocks {*|pll|pll_inst|altera_pll_i|*[2].*|divclk}]
