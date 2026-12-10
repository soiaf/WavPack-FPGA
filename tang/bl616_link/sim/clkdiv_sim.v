// SPDX-License-Identifier: BSD-3-Clause
// clkdiv_sim.v -- behavioural stand-in for Gowin's CLKDIV (simulation only): CLKOUT = HCLKIN / 5 (DIV_MODE "5").
`timescale 1ps/1ps
module CLKDIV (input HCLKIN, input RESETN, input CALIB, output reg CLKOUT);
    parameter DIV_MODE = "2";
    reg [2:0] c = 3'd0;
    initial CLKOUT = 1'b0;
    always @(posedge HCLKIN or negedge RESETN)
        if (!RESETN) begin c <= 3'd0; CLKOUT <= 1'b0; end
        else begin c <= (c == 3'd4) ? 3'd0 : c + 3'd1; if (c == 3'd4 || c == 3'd1) CLKOUT <= ~CLKOUT; end
endmodule
