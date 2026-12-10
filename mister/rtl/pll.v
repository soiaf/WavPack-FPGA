// SPDX-License-Identifier: BSD-3-Clause
// pll.v -- the core's clocks from the board's 50 MHz (MiSTer framework convention: a module "pll" in rtl/, instance "pll" in emu,
// so sys_top.sdc's clock group *|pll|pll_inst|altera_pll_i|* covers it). One Cyclone V fractional PLL, VCO 737.5 MHz
// (50 x 59 / 4, integer M and N), all outputs integer divisions of it. BSD.
//   outclk_0  36.875 MHz  (VCO / 20)  main: decoder, player, link, hps_io        (the other boards: 37.5 MHz)
//   outclk_1  49.1667 MHz (VCO / 15)  audio: m5_play FAMILY 192 (any rate 6-192 kHz; F_AUD 49,166,667 Hz, the ULX3S / Edge value)
//   outclk_2  24.583 MHz  (VCO / 30)  video: 640 x 480 at 59.0 Hz for the framework's scaler
// Quartus works out the counters from the frequencies below (altera_pll in "direct" mode), as the IP generator's file would.
module pll (
    input  wire refclk,
    input  wire rst,
    output wire outclk_0,
    output wire outclk_1,
    output wire outclk_2,
    output wire locked
);
    pll_core pll_inst (.refclk(refclk), .rst(rst), .outclk_0(outclk_0), .outclk_1(outclk_1), .outclk_2(outclk_2), .locked(locked));
endmodule

module pll_core (
    input  wire refclk,
    input  wire rst,
    output wire outclk_0,
    output wire outclk_1,
    output wire outclk_2,
    output wire locked
);
    altera_pll #(
        .fractional_vco_multiplier("false"),
        .reference_clock_frequency("50.0 MHz"),
        .operation_mode("direct"),
        .number_of_clocks(3),
        .output_clock_frequency0("36.875000 MHz"), .phase_shift0("0 ps"), .duty_cycle0(50),
        .output_clock_frequency1("49.166666 MHz"), .phase_shift1("0 ps"), .duty_cycle1(50),
        .output_clock_frequency2("24.583333 MHz"), .phase_shift2("0 ps"), .duty_cycle2(50),
        .pll_type("General"),
        .pll_subtype("General")
    ) altera_pll_i (
        .rst(rst), .outclk({outclk_2, outclk_1, outclk_0}), .locked(locked), .fboutclk(), .fbclk(1'b0), .refclk(refclk)
    );
endmodule
