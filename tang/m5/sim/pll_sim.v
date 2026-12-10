// SPDX-License-Identifier: BSD-3-Clause
// pll_sim.v -- behavioural stand-ins for pll_main / pll_aud44 / pll_aud45 / pll_aud49 (simulation only; timescale 1 ps)
`timescale 1ps/1ps
module pll_main #(parameter integer ODIV_MAIN = 16, parameter integer SD_COARSE = 8, parameter integer SD_FINE = 0)
                 (output reg lock, output reg clk_main, output reg clk_uart, output reg clk_sd, output reg clk_usb, input clkin);
    localparam integer HP = ODIV_MAIN * 833 / 2;                 // half period in ps (VCO 1200 MHz = 833.3 ps)
    initial begin lock = 0; clk_main = 0; clk_uart = 0; clk_sd = 0; clk_usb = 0; #3000000 lock = 1; end
    always #HP clk_main = ~clk_main;
    always #8333 clk_uart = ~clk_uart;                            // 60 MHz
`ifdef USB_HOST_SIM
    always #10375 clk_usb = ~clk_usb;                             // 48.19 MHz: 4 x the USB host model's bit rate (its bit time is 83 ns)
`else
    always #10417 clk_usb = ~clk_usb;                             // 48 MHz (10416.7 ps)
`endif
    initial begin #(SD_COARSE * 833); forever #HP clk_sd = ~clk_sd; end
endmodule
module pll_aud44 (output reg lock, output reg clkout0, input clkin);
    initial begin lock = 0; clkout0 = 0; #2000000 lock = 1; end
    always #22143 clkout0 = ~clkout0;                             // 22.5806 MHz
endmodule
module pll_aud45 (output reg lock, output reg clkout0, input clkin);
    initial begin lock = 0; clkout0 = 0; #3000000 lock = 1; end
    always #11071 clkout0 = ~clkout0;                              // 45.161 MHz (50 x 14 / 15.5)
endmodule
module pll_aud49 (output reg lock, output reg clkout0, input clkin);
    initial begin lock = 0; clkout0 = 0; #3000000 lock = 1; end
    always #10173 clkout0 = ~clkout0;                              // 49.153 MHz (50 / 2 x 29 / 14.75)
endmodule
