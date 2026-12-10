// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// Behavioural stand-in for pll_25_24_37p5.v (the real one instantiates the ECP5 EHXPLLL primitive,
// which a plain iverilog run does not have).  Same ports; used only by m2_top_tb.v.
module pll_25_24_37p5 (
    input  wire clki,
    output wire clk_25,
    output wire clk_24,
    output wire clk_37p5,
    output wire locked
);
    reg c24 = 1'b0;
    always #20.8333 c24 = ~c24;           // 24 MHz
    reg c37 = 1'b0;
    always #13.3333 c37 = ~c37;           // 37.5 MHz
    assign clk_25 = clki;
    assign clk_24 = c24;
    assign clk_37p5 = c37;
    reg lk = 1'b0;
    initial #2000 lk = 1'b1;
    assign locked = lk;
endmodule

// stand-in for pll_audio_fam (simulation only): the audio master clock of each family
module pll_audio_fam #(
    parameter FAMILY = 44
) (
    input  wire clki,
    output wire clk_25,
    output wire clk_aud,
    output wire locked
);
    localparam real HALF = (FAMILY == 44) ? 22.1428 : (FAMILY == 48) ? 40.6901 : (FAMILY == 192) ? 10.1695 : 20.3451;     // ns (22.5806 / 12.2881 / 24.5798 / 49.1667 MHz)
    reg ca = 1'b0;
    always #(HALF) ca = ~ca;
    assign clk_25 = clki;
    assign clk_aud = ca;
    reg lk = 1'b0;
    initial #2500 lk = 1'b1;
    assign locked = lk;
endmodule

// stand-in for pll_25_24_37p5_sd (simulation only): clk_sd = the 37.5 MHz clock inverted (what the controller's own sd_clk = ~clk is)
module pll_25_24_37p5_sd #(
    parameter SD_CPHASE_ADD = 6,
    parameter SD_FPHASE = 4
) (
    input  wire clki,
    output wire clk_25,
    output wire clk_24,
    output wire clk_37p5,
    output wire clk_sd,
    output wire locked
);
    reg c24 = 1'b0;
    always #20.8333 c24 = ~c24;
    reg c37 = 1'b0;
    always #13.3333 c37 = ~c37;
    assign clk_25 = clki;
    assign clk_24 = c24;
    assign clk_37p5 = c37;
    assign clk_sd = ~c37;
    reg lk = 1'b0;
    initial #2000 lk = 1'b1;
    assign locked = lk;
endmodule

// stand-in for the ECP5 ODDRX1F output register (D0 on the rising edge, D1 on the falling edge): with D0=1, D1=0 it is a copy of SCLK
module ODDRX1F (input D0, input D1, input SCLK, input RST, output Q);
    assign Q = SCLK;
endmodule
