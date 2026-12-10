// SPDX-License-Identifier: BSD-3-Clause
// clk_mux_gf.v -- glitch-free switch between two free-running clocks, in fabric logic (GowinSynthesis on the GW5AST-138 has no
// BUFGMUX / DCS / DQCE primitive it accepts: tang/m5/README.md). The textbook circuit: each clock's enable is set on that clock's
// falling edge, two flops deep, and only after the other clock's enable has gone low, so the output never sees a short pulse:
// it stops on one clock's low phase and restarts on the other's. Both clocks must run (both PLLs are always on).
//   sel = 0: clk0;  sel = 1: clk1.  sel may come from any clock domain (it is synchronised here).
module clk_mux_gf (
    input  wire clk0,
    input  wire clk1,
    input  wire sel,
    output wire clk_out
);
    reg e0a = 1'b1, e0b = 1'b1;               // clk0 selected at configuration
    reg e1a = 1'b0, e1b = 1'b0;
    always @(negedge clk0) begin e0a <= ~sel & ~e1b; e0b <= e0a; end
    always @(negedge clk1) begin e1a <=  sel & ~e0b; e1b <= e1a; end
    assign clk_out = (clk0 & e0b) | (clk1 & e1b);
endmodule
