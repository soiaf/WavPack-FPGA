// SPDX-License-Identifier: BSD-3-Clause
// pll_sim.v -- behavioural stand-in for pll_link (simulation only): CLKOUT0 / CLKOUT1 from 50 MHz x MDIV / ODIVn.
`timescale 1ps/1ps
module pll_link #(parameter integer MDIV = 24, parameter integer ODIV0 = 10, parameter integer ODIV1 = 8, parameter EN1 = "FALSE")
                 (output reg lock, output reg clkout0, output reg clkout1, input clkin);
    localparam real VCO_PS = 20000.0 / MDIV;
    initial begin lock = 0; clkout0 = 0; clkout1 = 0; #1000000 lock = 1; end
    always #(VCO_PS * ODIV0 / 2.0) clkout0 = ~clkout0;
    always #(VCO_PS * ODIV1 / 2.0) clkout1 = ~clkout1;
endmodule
