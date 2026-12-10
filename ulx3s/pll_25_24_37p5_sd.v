// SPDX-License-Identifier: BSD-3-Clause
// pll_25_24_37p5_sd.v -- pll_25_24_37p5.v plus a fourth output, CLKOS3 = 37.5 MHz with an adjustable phase, for the SDRAM chip clock pin
// (driven through an ODDRX1F, see m5_top.v). The phase (SD_CPHASE_ADD*8+SD_FPHASE)*0.2083 ns = 10.83 ns at 6/4 is the centre of the
// window measured on the real board (passes from 2.7 to 18.8 ns, about 8 ns margin each side).
// The other three outputs are identical to pll_25_24_37p5.v.
module pll_25_24_37p5_sd #(
    parameter SD_CPHASE_ADD = 6,
    parameter SD_FPHASE     = 4
) (
    input  wire clki,       // 25 MHz reference (clk_25mhz pin)
    output wire clk_25,     // CLKOP
    output wire clk_24,     // CLKOS
    output wire clk_37p5,   // CLKOS2
    output wire clk_sd,     // CLKOS3: 37.5 MHz, phase-shifted copy for the SDRAM chip clock pin
    output wire locked
);

    (* FREQUENCY_PIN_CLKI="25" *)
    (* FREQUENCY_PIN_CLKOP="25" *)
    (* FREQUENCY_PIN_CLKOS="24" *)
    (* FREQUENCY_PIN_CLKOS2="37.5" *)
    (* FREQUENCY_PIN_CLKOS3="37.5" *)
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
        .CLKOS2_FPHASE(0),
        .CLKOS3_ENABLE("ENABLED"),
        .CLKOS3_DIV(16),
        .CLKOS3_CPHASE(15 + SD_CPHASE_ADD),
        .CLKOS3_FPHASE(SD_FPHASE)
    ) pll_i (
        .RST(1'b0),
        .STDBY(1'b0),
        .CLKI(clki),
        .CLKOP(clk_25),
        .CLKOS(clk_24),
        .CLKOS2(clk_37p5),
        .CLKOS3(clk_sd),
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
