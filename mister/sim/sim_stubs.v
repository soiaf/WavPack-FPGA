// SPDX-License-Identifier: BSD-3-Clause
// sim_stubs.v -- stand-ins for the simulation of the MiSTer core (tb_emu.v): the core PLL (exact clock periods) and hps_io
// (MiSTer's link to the ARM: here only the joystick and the status bits, driven by the testbench). BSD.
`timescale 1ns/1ps
module pll (input wire refclk, input wire rst, output reg outclk_0 = 1'b0, output reg outclk_1 = 1'b0, output reg outclk_2 = 1'b0,
            output reg locked = 1'b0);
    always #13.559 outclk_0 = ~outclk_0;     // 36.875 MHz
    always #10.169 outclk_1 = ~outclk_1;     // 49.1667 MHz
    always #20.339 outclk_2 = ~outclk_2;     // 24.583 MHz
    initial #2000 locked = 1'b1;
endmodule
module hps_io #(parameter CONF_STR = "", CONF_STR_BRAM = 0, PS2DIV = 0, WIDE = 0, VDNUM = 1, BLKSZ = 2, PS2WE = 0, STRLEN = 1,
                F12KEYMOD = 0, FFB = 0) (
    input  wire         clk_sys,
    inout  wire [45:0]  HPS_BUS,
    inout  wire [35:0]  EXT_BUS,
    inout  wire [21:0]  gamma_bus,
    output wire         forced_scandoubler,
    output wire [1:0]   buttons,
    output wire [127:0] status,
    input  wire [15:0]  status_menumask,
    output wire [31:0]  joystick_0,
    output wire [10:0]  ps2_key
);
    reg [31:0] joy = 32'd0;                  // set by the testbench: tb.dut.hps_io.joy
    assign forced_scandoubler = 1'b0; assign buttons = 2'b00; assign status = 128'd0; assign joystick_0 = joy; assign ps2_key = 11'd0;
endmodule
