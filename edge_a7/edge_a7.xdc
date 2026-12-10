# SPDX-License-Identifier: BSD-3-Clause
## edge_a7.xdc   Edge Artix-7 board (XC7A100T-1FTG256C; the XC7A35T-1FTG256C board is pin-compatible) -- M5 WavPack player
##
## Pin sources: the vendor's "EDGE Artix 7 FPGA Kit XDC Pin Details" (allaboutfpga.com), cross-checked against the Vivado board file
## (github.com/AllAboutFPGA/EDGE-FPGA-Kit-Board-Files, edgeA7/1.0) for the clock, LEDs, buttons and UART. Both are written for the
## XC7A35T-FTG256, which is pin-compatible with the XC7A100T-FTG256. The SDRAM pins are those of the current board revision
## ("256Mb SDRAM, only available with latest version of board"); older boards had a 512 KB SRAM on the same pins instead.

## Used by both top levels: edge_a7_top (the player) and sdram_sweep_top (the SDRAM phase sweep). Ports a top does not have
## only produce a harmless "No ports matched" warning.

## ---------------- configuration ----------------
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]
set_property BITSTREAM.CONFIG.CONFIGRATE 33 [current_design]

## ---------------- 50 MHz oscillator ----------------
## N11 is a clock-capable pin. The vendor's board file text says "100 MHz" (template wording); the product page and manual say 50 MHz,
## which clocks_a7.v assumes. With a 100 MHz oscillator the audio MMCM could not lock and LED 0 would stay off.
set_property -dict {PACKAGE_PIN N11  IOSTANDARD LVCMOS33} [get_ports clk_50mhz]
create_clock -name clk_50mhz -period 20.000 [get_ports clk_50mhz]

## ---------------- push buttons ----------------
## Positions from the vendor XDC (K13 top, L14 bottom, M12 left, L13 right, M14 centre), which declares them with PULLDOWN, i.e.
## active high. (The Vivado board file labels them differently and calls the reset active high too; the user manual says active
## low.) btn_polarity.v learns each button's idle level at power-up anyway, so polarity does not matter; do not hold a button
## while the bitstream loads.
set_property -dict {PACKAGE_PIN M14  IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports {btn[0]}]   ;# centre: reset
set_property -dict {PACKAGE_PIN M12  IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports {btn[1]}]   ;# left: 1 kHz test tone
set_property -dict {PACKAGE_PIN L13  IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports {btn[2]}]   ;# right: unused
set_property -dict {PACKAGE_PIN K13  IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports {btn[3]}]   ;# top: volume up (louder)
set_property -dict {PACKAGE_PIN L14  IOSTANDARD LVCMOS33 PULLDOWN TRUE} [get_ports {btn[4]}]   ;# bottom: volume down (quieter)

## ---------------- LEDs (active high) ----------------
## 0 MMCMs locked, 1 running (START), 2 playing, 3 frame dropped, 4 UART error, 5 BLOCK_DONE mismatch / CONFIG refused,
## 6 overflow / underrun, 7 play done, 12:8 volume attenuation, 13 test tone, 14 audio-clock heartbeat, 15 held in reset
set_property -dict {PACKAGE_PIN J3   IOSTANDARD LVCMOS33} [get_ports {led[0]}]
set_property -dict {PACKAGE_PIN H3   IOSTANDARD LVCMOS33} [get_ports {led[1]}]
set_property -dict {PACKAGE_PIN J1   IOSTANDARD LVCMOS33} [get_ports {led[2]}]
set_property -dict {PACKAGE_PIN K1   IOSTANDARD LVCMOS33} [get_ports {led[3]}]
set_property -dict {PACKAGE_PIN L3   IOSTANDARD LVCMOS33} [get_ports {led[4]}]
set_property -dict {PACKAGE_PIN L2   IOSTANDARD LVCMOS33} [get_ports {led[5]}]
set_property -dict {PACKAGE_PIN K3   IOSTANDARD LVCMOS33} [get_ports {led[6]}]
set_property -dict {PACKAGE_PIN K2   IOSTANDARD LVCMOS33} [get_ports {led[7]}]
set_property -dict {PACKAGE_PIN K5   IOSTANDARD LVCMOS33} [get_ports {led[8]}]
set_property -dict {PACKAGE_PIN P6   IOSTANDARD LVCMOS33} [get_ports {led[9]}]
set_property -dict {PACKAGE_PIN R7   IOSTANDARD LVCMOS33} [get_ports {led[10]}]
set_property -dict {PACKAGE_PIN R6   IOSTANDARD LVCMOS33} [get_ports {led[11]}]
set_property -dict {PACKAGE_PIN T5   IOSTANDARD LVCMOS33} [get_ports {led[12]}]
set_property -dict {PACKAGE_PIN R5   IOSTANDARD LVCMOS33} [get_ports {led[13]}]
set_property -dict {PACKAGE_PIN T10  IOSTANDARD LVCMOS33} [get_ports {led[14]}]
set_property -dict {PACKAGE_PIN T9   IOSTANDARD LVCMOS33} [get_ports {led[15]}]

## ---------------- USB-UART (FT2232H) ----------------
## uart_rx = the FPGA input (the FT2232H's TXD), uart_tx = the FPGA output (the FT2232H's RXD).
## Vendor: usb_uart_rxd D4 (FPGA input), usb_uart_txd C4 (FPGA output).
set_property -dict {PACKAGE_PIN D4   IOSTANDARD LVCMOS33 PULLUP TRUE} [get_ports uart_rx]
set_property -dict {PACKAGE_PIN C4   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports uart_tx]

## ---------------- 7-segment digit enables: held off (see the SDRAM note) ----------------
## SEG_AN_OFF = 0 drives the digits off (verified on the board). The vendor manual suggested 1, which left the digits lit,
## showing the SDRAM address bits as flickering characters during playback. If another board revision lights up, build gen:SEG_AN_OFF:1.
set_property -dict {PACKAGE_PIN F2   IOSTANDARD LVCMOS33} [get_ports {seg_an[0]}]
set_property -dict {PACKAGE_PIN E1   IOSTANDARD LVCMOS33} [get_ports {seg_an[1]}]
set_property -dict {PACKAGE_PIN G5   IOSTANDARD LVCMOS33} [get_ports {seg_an[2]}]
set_property -dict {PACKAGE_PIN G4   IOSTANDARD LVCMOS33} [get_ports {seg_an[3]}]

## ---------------- stereo jack (one RC-filtered pin per channel) ----------------
## Fast, symmetric edges matter for a 1-bit modulator (rise / fall mismatch becomes distortion): 12 mA, fast slew.
set_property -dict {PACKAGE_PIN G11  IOSTANDARD LVCMOS33 DRIVE 12 SLEW FAST} [get_ports audio_l]
set_property -dict {PACKAGE_PIN G15  IOSTANDARD LVCMOS33 DRIVE 12 SLEW FAST} [get_ports audio_r]

## ---------------- I2S for an external DAC (e.g. a PCM5102A board) on the 20-pin expansion connector ----------------
## Connector pin 5 = BCK (M16), pin 6 = LRCK (N16), pin 7 = DIN (P15); pin 3 is 3V3, pin 4 GND, pin 1 5 V. These pins are shared
## with the camera connector. Any other free connector pins work too; BCK = 64 x Fs, LRCK low = left, standard I2S, 32-bit slots (reference 9.5).
set_property -dict {PACKAGE_PIN M16  IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports i2s_bck]
set_property -dict {PACKAGE_PIN N16  IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports i2s_lrck]
set_property -dict {PACKAGE_PIN P15  IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports i2s_din]
## I2S pins drive 4 mA, slow slew: gentler edges on jumper wires (tried against crackle on the Pmod I2S2)
## MCLK for DACs that need it (Pmod I2S2 / CS4344: connector pin 8 -> Pmod pin 1): the audio master clock
set_property -dict {PACKAGE_PIN P16  IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports i2s_mclk]

## ---------------- SDRAM (32 MB, x16, 4 banks, 8192 rows x 512 columns) ----------------
## The controller addresses 16 MB (12-bit row, reference 7.3); A12 is driven low.
## NOTE: on this board A5..A12 share their pins with the 7-segment display's segment lines (G2 G1 H1 J5 H2 J4 H4 H5), so the
## display's digit enables (seg_an below) are driven off, or it would flicker with SDRAM addresses.
set_property -dict {PACKAGE_PIN D13  IOSTANDARD LVCMOS33 DRIVE 12 SLEW FAST} [get_ports sdram_clk]
set_property -dict {PACKAGE_PIN A15  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports sdram_cke]
set_property -dict {PACKAGE_PIN C12  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports sdram_csn]
set_property -dict {PACKAGE_PIN B16  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports sdram_rasn]
set_property -dict {PACKAGE_PIN C13  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports sdram_casn]
set_property -dict {PACKAGE_PIN C11  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports sdram_wen]
set_property -dict {PACKAGE_PIN B14  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_ba[0]}]
set_property -dict {PACKAGE_PIN B15  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_ba[1]}]
set_property -dict {PACKAGE_PIN E12  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_dqm[0]}]
set_property -dict {PACKAGE_PIN C16  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_dqm[1]}]
set_property -dict {PACKAGE_PIN D11  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_a[0]}]
set_property -dict {PACKAGE_PIN E11  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_a[1]}]
set_property -dict {PACKAGE_PIN E13  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_a[2]}]
set_property -dict {PACKAGE_PIN D14  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_a[3]}]
set_property -dict {PACKAGE_PIN F3   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_a[4]}]
set_property -dict {PACKAGE_PIN G2   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_a[5]}]
set_property -dict {PACKAGE_PIN G1   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_a[6]}]
set_property -dict {PACKAGE_PIN H1   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_a[7]}]
set_property -dict {PACKAGE_PIN J5   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_a[8]}]
set_property -dict {PACKAGE_PIN H2   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_a[9]}]
set_property -dict {PACKAGE_PIN J4   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_a[10]}]
set_property -dict {PACKAGE_PIN H4   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_a[11]}]
set_property -dict {PACKAGE_PIN H5   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_a[12]}]
set_property -dict {PACKAGE_PIN D8   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[0]}]
set_property -dict {PACKAGE_PIN C8   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[1]}]
set_property -dict {PACKAGE_PIN A8   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[2]}]
set_property -dict {PACKAGE_PIN A9   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[3]}]
set_property -dict {PACKAGE_PIN B9   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[4]}]
set_property -dict {PACKAGE_PIN A10  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[5]}]
set_property -dict {PACKAGE_PIN B10  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[6]}]
set_property -dict {PACKAGE_PIN C14  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[7]}]
set_property -dict {PACKAGE_PIN A14  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[8]}]
set_property -dict {PACKAGE_PIN A13  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[9]}]
set_property -dict {PACKAGE_PIN D9   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[10]}]
set_property -dict {PACKAGE_PIN D10  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[11]}]
set_property -dict {PACKAGE_PIN C9   IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[12]}]
set_property -dict {PACKAGE_PIN A12  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[13]}]
set_property -dict {PACKAGE_PIN B12  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[14]}]
set_property -dict {PACKAGE_PIN B11  IOSTANDARD LVCMOS33 DRIVE 8 SLEW FAST} [get_ports {sdram_d[15]}]

## ================= timing =================
## The MMCM output clocks are derived automatically from clk_50mhz. The clock groups (main / UART / audio unrelated: every crossing is
## a Gray-code async FIFO or a synchroniser, reference 11.1) are applied by build_edge_a7.tcl after synthesis, because the two top
## levels have different MMCMs. Main and UART come from one VCO, so without the groups Vivado would time them as related clocks.

## Asynchronous / human-speed I/O: buttons (synchronised and debounced), LEDs, UART (oversampled), I2S and jack (an external DAC
## locks to BCK; the jack is RC-filtered). No timing requirement.
set_false_path -from [get_ports -quiet {btn[*] uart_rx}]
set_false_path -to   [get_ports -quiet {led[*] seg_an[*] uart_tx audio_l audio_r i2s_bck i2s_lrck i2s_din i2s_mclk}]

## SDRAM: the address / command / write-data registers and the read-capture register are packed into the I/O blocks (IOB attributes in
## sdram_ctrl.v), so the pin timing is fixed by the silicon, not by placement. The chip-clock phase is then chosen by measurement
## (sdram_sweep_top.v), as on the ULX3S (reference 15.2), rather than by I/O delay constraints.
set_false_path -to   [get_ports -quiet {sdram_*}]
set_false_path -from [get_ports -quiet {sdram_d[*]}]
