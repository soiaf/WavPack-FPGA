// SPDX-License-Identifier: BSD-3-Clause
// pll_audio_fam.v
//
// One ECP5 PLL (EHXPLLL): 25 MHz oscillator -> audio master clock for one of
// three sample-rate families. Same structure and attribute set as
// pll_25_audio.v / pll_25_24_37p5.v (both proven on this board); only the
// divider values differ.  f_vco = 25 MHz / CLKI_DIV * CLKFB_DIV * CLKOP_DIV,
// f_audio = f_vco / CLKOS_DIV  (found with a search over every legal
// combination; see the table below).
//
//   FAMILY  CLKI FB OP OS   f_vco     f_audio       error     Fs = f_audio/(256*div)
//   44      1    1  28 31   700.00    22.580645 MHz   +64 ppm   div 2 -> 44.1k, 4 -> 22.05k, 8 -> 11.025k, 1 -> 88.2k
//   48      1    1  29 59   725.00    12.288136 MHz   +11 ppm   div 1 -> 48k,   2 -> 24k,    3 -> 16k,    6 -> 8k
//   96      7    3  39 17   417.857   24.579832 MHz  +156 ppm   div 1 -> 96k,   2 -> 48k,    3 -> 32k,    6 -> 16k, 12 -> 8k
//   192     2    1  59 15   737.500   49.166667 MHz  +298 ppm   div 1 -> 192k,  2 -> 96k,    3 -> 64k,    4 -> 48k,  6 -> 32k, 8 -> 24k, 12 -> 16k, 24 -> 8k
//
// FAMILY 96 is the least conventional: its phase detector runs at 3.57 MHz
// (inside the 3.125-400 MHz limit), CLKOP (the feedback output) at 10.71 MHz
// (inside 10-400), and the VCO at 417.9 MHz (inside 400-800), but all three
// are close to a limit and this combination has NOT been run on hardware.
// If the PLL does not lock, `locked` stays low and the design stays in reset
// (LED shows it); fall back to FAMILY 48 for rates up to 48 kHz.
//
// `locked` goes high once the PLL has locked.

module pll_audio_fam #(
    parameter FAMILY = 44
) (
    input  wire clki,
    output wire clk_25,
    output wire clk_aud,
    output wire locked
);

    localparam integer CLKI = (FAMILY == 96) ? 7  : (FAMILY == 192) ? 2 : 1;
    localparam integer FB   = (FAMILY == 96) ? 3  : 1;
    localparam integer OP   = (FAMILY == 44) ? 28 : (FAMILY == 48) ? 29 : (FAMILY == 192) ? 59 : 39;
    localparam integer OS   = (FAMILY == 44) ? 31 : (FAMILY == 48) ? 59 : (FAMILY == 192) ? 15 : 17;

    (* FREQUENCY_PIN_CLKI="25" *)
    (* ICP_CURRENT="12" *) (* LPF_RESISTOR="8" *) (* MFG_ENABLE_FILTEROPAMP="1" *) (* MFG_GMCREF_SEL="2" *)
    EHXPLLL #(
        .PLLRST_ENA("DISABLED"),
        .INTFB_WAKE("DISABLED"),
        .STDBY_ENABLE("DISABLED"),
        .DPHASE_SOURCE("DISABLED"),
        .OUTDIVIDER_MUXA("DIVA"),
        .OUTDIVIDER_MUXB("DIVB"),
        .OUTDIVIDER_MUXC("DIVC"),
        .OUTDIVIDER_MUXD("DIVD"),
        .CLKI_DIV(CLKI),
        .CLKFB_DIV(FB),
        .FEEDBK_PATH("CLKOP"),
        .CLKOP_ENABLE("ENABLED"),
        .CLKOP_DIV(OP),
        .CLKOP_CPHASE(OP - 1),
        .CLKOP_FPHASE(0),
        .CLKOS_ENABLE("ENABLED"),
        .CLKOS_DIV(OS),
        .CLKOS_CPHASE(OS - 1),
        .CLKOS_FPHASE(0)
    ) pll_i (
        .RST(1'b0),
        .STDBY(1'b0),
        .CLKI(clki),
        .CLKOP(clk_25),
        .CLKOS(clk_aud),
        .CLKFB(clk_25),
        .CLKINTFB(),
        .PHASESEL0(1'b0),
        .PHASESEL1(1'b0),
        .PHASEDIR(1'b1),
        .PHASESTEP(1'b1),
        .PHASELOADREG(1'b1),
        .PLLWAKESYNC(1'b0),
        .ENCLKOP(1'b0),
        .ENCLKOS(1'b0),
        .ENCLKOS2(1'b0),
        .LOCK(locked)
    );

endmodule
