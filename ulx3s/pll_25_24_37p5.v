// SPDX-License-Identifier: BSD-3-Clause
// pll_25_24_37p5.v   ECP5 EHXPLLL: 25 MHz in -> 25 / 24 / 37.5 MHz out
//
// All three outputs come from one 600 MHz VCO with integer dividers: f_pfd = 25 (CLKI_DIV 1), CLKOP 25 (feedback, divider 24 -> VCO 600), CLKOS = 600/25 = 24 MHz
// (UART domain: 3,000,000 baud is exactly 8 clocks per bit), CLKOS2 = 600/16 = 37.5 MHz. Zero phase offset: CPHASE = DIV-1, FPHASE = 0.
// The outputs are not integer-related, so crossings between clk_24 and the others are real CDCs (reference 15.4). `locked` goes high once the PLL
// has locked; hold everything in reset until then. The dividers match `ecppll -i 25 --clkout0 25 --clkout1 24 --clkout2 37.5`.

module pll_25_24_37p5 (
    input  wire clki,
    output wire clk_25,
    output wire clk_24,
    output wire clk_37p5,
    output wire locked
);

    (* FREQUENCY_PIN_CLKI="25" *)
    (* FREQUENCY_PIN_CLKOP="25" *)
    (* FREQUENCY_PIN_CLKOS="24" *)
    (* FREQUENCY_PIN_CLKOS2="37.5" *)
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
        .CLKI_DIV(1),
        .CLKFB_DIV(1),
        .FEEDBK_PATH("CLKOP"),
        .CLKOP_ENABLE("ENABLED"),
        .CLKOP_DIV(24),
        .CLKOP_CPHASE(23),
        .CLKOP_FPHASE(0),
        .CLKOS_ENABLE("ENABLED"),
        .CLKOS_DIV(25),
        .CLKOS_CPHASE(24),
        .CLKOS_FPHASE(0),
        .CLKOS2_ENABLE("ENABLED"),
        .CLKOS2_DIV(16),
        .CLKOS2_CPHASE(15),
        .CLKOS2_FPHASE(0)
    ) pll_i (
        .RST(1'b0),
        .STDBY(1'b0),
        .CLKI(clki),
        .CLKOP(clk_25),
        .CLKOS(clk_24),
        .CLKOS2(clk_37p5),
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
