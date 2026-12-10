// SPDX-License-Identifier: BSD-3-Clause
// pll_sim.v -- behavioural stand-ins for pll_aud44 / pll_aud48 (simulation only; timescale 1 ps)
`timescale 1ps/1ps
module pll_aud44 (output reg lock, output reg clkout0, input clkin);
    initial begin lock = 0; clkout0 = 0; #2000000 lock = 1; end
    always #22143 clkout0 = ~clkout0;          // 22.5806 MHz
endmodule
module pll_aud48 (output reg lock, output reg clkout0, input clkin);
    initial begin lock = 0; clkout0 = 0; #2500000 lock = 1; end
    always #20345 clkout0 = ~clkout0;          // 24.5763 MHz
endmodule
