# SPDX-License-Identifier: BSD-3-Clause
# gbpk.xdc   timing constraints of the pack core (gamebub/pack/rtl/gbpk_core.v), added to upstream's rev_4.xdc / common.xdc by
# gamebub/build_pack_core.sh (through build_core.py's --additional-file-dirs). gamebub/fpga/gbwv.xdc's, for the pack core's
# crossings: the same four clocks; its async FIFOs are u_rx_x (system -> main: the pack's bytes), u_aud_x (audio -> main: the
# player's output for the 48 kHz converter) and m5_core's u_play/u_afifo. The converter's output reaches the system clock
# (AudioV0) through a held value and a toggle, covered by the max delays below.
#
# The MMCM output clocks are derived by Vivado from the 50 MHz input. Our clock domains (the system clock of the host bridge, the
# player's 75 MHz main clock, the two audio clocks) are unrelated as far as the logic is concerned: every crossing is a Gray-code
# async FIFO, a synchroniser, a value held stable by a handshake, or a quasi-static value. They still need a BOUNDED delay (a Gray
# pointer's bits must arrive within one clock of each other; a held value before the signal that qualifies it), so instead of
# set_clock_groups -asynchronous (which leaves the crossings untimed) every path between two of them gets -datapath_only max
# delay = the destination clock's period (UG949), and the Gray pointers a bus skew limit
# (common/tools/cdc_check.py's inventory). Periods: system 16.78 MHz = 59.6 ns, main 75 MHz = 13.333 ns, audio 45.158 MHz = 22.144 ns and
# 49.153 MHz = 20.345 ns. The two audio clocks share one net through the BUFGMUX_CTRL: only one of them clocks it at a time.
# The platform's own clocks (display, QSPI, HDMI) are not named here, so their relationships stay as upstream defines them.
# (During synthesis the queries may find no clocks yet and Vivado reports a warning; implementation applies them.)
set_clock_groups -name gbpk_aud_mux -logically_exclusive \
    -group [get_clocks -quiet -of_objects [get_pins -quiet -hierarchical -filter {NAME =~ */u_mmcm_a44/CLKOUT0}]] \
    -group [get_clocks -quiet -of_objects [get_pins -quiet -hierarchical -filter {NAME =~ */u_mmcm_a48/CLKOUT0}]]
set gbpk_sys [get_clocks -quiet -of_objects [get_pins -quiet -hierarchical -filter {NAME =~ */u_mmcm_p/CLKOUT0}]]
set gbpk_main [get_clocks -quiet -of_objects [get_pins -quiet -hierarchical -filter {NAME =~ */u_mmcm_d/CLKOUT0}]]
set gbpk_a44 [get_clocks -quiet -of_objects [get_pins -quiet -hierarchical -filter {NAME =~ */u_mmcm_a44/CLKOUT0}]]
set gbpk_a48 [get_clocks -quiet -of_objects [get_pins -quiet -hierarchical -filter {NAME =~ */u_mmcm_a48/CLKOUT0}]]
set_max_delay -datapath_only -from $gbpk_sys  -to $gbpk_main 13.333
set_max_delay -datapath_only -from $gbpk_main -to $gbpk_sys  59.6
set_max_delay -datapath_only -from $gbpk_sys  -to $gbpk_a44  22.144
set_max_delay -datapath_only -from $gbpk_sys  -to $gbpk_a48  20.345
set_max_delay -datapath_only -from $gbpk_a44  -to $gbpk_sys  59.6
set_max_delay -datapath_only -from $gbpk_a48  -to $gbpk_sys  59.6
set_max_delay -datapath_only -from $gbpk_main -to $gbpk_a44  22.144
set_max_delay -datapath_only -from $gbpk_main -to $gbpk_a48  20.345
set_max_delay -datapath_only -from $gbpk_a44  -to $gbpk_main 13.333
set_max_delay -datapath_only -from $gbpk_a48  -to $gbpk_main 13.333
# Gray pointer bus skew, one constraint per async FIFO and direction, limit = the faster clock's period (as XPM_CDC;
# one wildcard constraint over all the FIFOs gives TIMING-34 / TIMING-38). The pointer MSB is the binary counter's MSB, which
# synthesis merges into wbin / rbin, so those count as sources. All three FIFOs touch the 75 MHz main clock: 13.333 ns.
set_bus_skew -from [get_cells -quiet -hierarchical -filter {NAME =~ */u_rx_x/wgray_reg* || NAME =~ */u_rx_x/wbin_reg*}] -to [get_cells -quiet -hierarchical -filter {NAME =~ */u_rx_x/rq1_wgray_reg*}] 13.333
set_bus_skew -from [get_cells -quiet -hierarchical -filter {NAME =~ */u_rx_x/rgray_reg* || NAME =~ */u_rx_x/rbin_reg*}] -to [get_cells -quiet -hierarchical -filter {NAME =~ */u_rx_x/wq1_rgray_reg*}] 13.333
set_bus_skew -from [get_cells -quiet -hierarchical -filter {NAME =~ */u_aud_x/wgray_reg* || NAME =~ */u_aud_x/wbin_reg*}] -to [get_cells -quiet -hierarchical -filter {NAME =~ */u_aud_x/rq1_wgray_reg*}] 13.333
set_bus_skew -from [get_cells -quiet -hierarchical -filter {NAME =~ */u_aud_x/rgray_reg* || NAME =~ */u_aud_x/rbin_reg*}] -to [get_cells -quiet -hierarchical -filter {NAME =~ */u_aud_x/wq1_rgray_reg*}] 13.333
set_bus_skew -from [get_cells -quiet -hierarchical -filter {NAME =~ */u_play/u_afifo/wgray_reg* || NAME =~ */u_play/u_afifo/wbin_reg*}] -to [get_cells -quiet -hierarchical -filter {NAME =~ */u_play/u_afifo/rq1_wgray_reg*}] 13.333
set_bus_skew -from [get_cells -quiet -hierarchical -filter {NAME =~ */u_play/u_afifo/rgray_reg* || NAME =~ */u_play/u_afifo/rbin_reg*}] -to [get_cells -quiet -hierarchical -filter {NAME =~ */u_play/u_afifo/wq1_rgray_reg*}] 13.333

# the audio clock switch's select comes from the audio domain itself; the BUFGMUX_CTRL makes the switch glitch-free (UG472), the
# select timing only decides on which edge it happens
set_false_path -quiet -to [get_pins -quiet -hierarchical -filter {NAME =~ */u_bgm_aud/S*}]

# (No DAC pins: the framework drives the DAC from AudioV0; the player's I2S stays inside the core, for the converter.) SDRAM pins: registers packed into the I/O blocks (sdram_ctrl.v IOB attributes) and
# the chip-clock phase calibrated at power-up (gbpk_sdcal.v), so no I/O delay constraints.
set_false_path -quiet -to [get_ports -quiet {sdram_*}]
set_false_path -quiet -from [get_ports -quiet {sdram_dq[*]}]
