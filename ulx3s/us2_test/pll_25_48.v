// SPDX-License-Identifier: BSD-3-Clause
// pll_25_48.v -- ULX3S: 48 MHz (exact) from the 25 MHz board clock, for the full-speed USB core on US2.
// 25 / CLKI_DIV 5 = 5 MHz at the phase detector; feedback from CLKOP: CLKOP = 5 * CLKFB_DIV 8 = 40 MHz, VCO = 40 * CLKOP_DIV 12
// = 480 MHz (ECP5 range 400-800); CLKOS = 480 / 10 = 48 MHz. USB full speed allows +-0.25 %; this is exact.
// (The same VCO would also give 24 MHz on /20: one PLL for 24 / 40 / 48 MHz if the player ever used it.)
module pll_25_48 (
    input  wire clki,       // 25 MHz (clk_25mhz pin)
    output wire clk_40,     // CLKOP (feedback; unused otherwise)
    output wire clk_48,     // CLKOS
    output wire locked
);
    (* FREQUENCY_PIN_CLKI="25" *)
    (* FREQUENCY_PIN_CLKOP="40" *)
    (* FREQUENCY_PIN_CLKOS="48" *)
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
        .CLKI_DIV(5),
        .CLKFB_DIV(8),
        .FEEDBK_PATH("CLKOP"),
        .CLKOP_ENABLE("ENABLED"),
        .CLKOP_DIV(12),
        .CLKOP_CPHASE(11),
        .CLKOP_FPHASE(0),
        .CLKOS_ENABLE("ENABLED"),
        .CLKOS_DIV(10),
        .CLKOS_CPHASE(9),
        .CLKOS_FPHASE(0)
    ) pll_i (
        .RST(1'b0),
        .STDBY(1'b0),
        .CLKI(clki),
        .CLKOP(clk_40),
        .CLKOS(clk_48),
        .CLKOS2(),
        .CLKOS3(),
        .CLKFB(clk_40),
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
