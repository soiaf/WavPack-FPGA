`timescale 1ns/1ps
// SPDX-License-Identifier: CERN-OHL-S-2.0
// sim_prims_gb.v   Behavioural stand-ins for the Xilinx 7-series primitives used by gamebub/fpga/rtl/gbwv_core.v (simulation only;
// iverilog has no UNISIM library). Same approach as edge_a7/sim_prims_a7.v: every MMCM output period comes from the real
// parameters, the VCO / PFD ranges of a -1 device are checked, outputs free-run from time 0 (LOCKED after 1.5 us).
// Outputs faster than 6 ns (the 188 MHz QSPI clock, which the testbench does not use) are not generated, to keep the simulation fast.
// MMCME2_ADV models CLKOUT0 and CLKOUT1 with dynamic fine phase shift on CLKOUT1 (PSEN / PSINCDEC / PSDONE: one step = 1/56 VCO
// period, PSDONE 12 PSCLK cycles after PSEN, as UG472).
module MMCME2_BASE #(
    parameter BANDWIDTH = "OPTIMIZED",
    parameter real CLKIN1_PERIOD = 10.0,
    parameter integer DIVCLK_DIVIDE = 1,
    parameter real CLKFBOUT_MULT_F = 5.0,
    parameter real CLKFBOUT_PHASE = 0.0,
    parameter real CLKOUT0_DIVIDE_F = 1.0, parameter real CLKOUT0_PHASE = 0.0,
    parameter integer CLKOUT1_DIVIDE = 1,  parameter real CLKOUT1_PHASE = 0.0,
    parameter integer CLKOUT2_DIVIDE = 1,  parameter real CLKOUT2_PHASE = 0.0,
    parameter STARTUP_WAIT = "FALSE"
) (
    input  CLKIN1, input CLKFBIN, input RST, input PWRDWN,
    output CLKFBOUT, output CLKFBOUTB,
    output reg CLKOUT0 = 1'b0, output CLKOUT0B, output reg CLKOUT1 = 1'b0, output CLKOUT1B,
    output reg CLKOUT2 = 1'b0, output CLKOUT2B, output CLKOUT3, output CLKOUT3B,
    output CLKOUT4, output CLKOUT5, output CLKOUT6,
    output reg LOCKED = 1'b0
);
    localparam real TVCO = CLKIN1_PERIOD * DIVCLK_DIVIDE / CLKFBOUT_MULT_F;   // ns
    localparam real P0 = TVCO * CLKOUT0_DIVIDE_F, P1 = TVCO * CLKOUT1_DIVIDE, P2 = TVCO * CLKOUT2_DIVIDE;
    initial begin
        $display("MMCM %m: VCO %.4f MHz, PFD %.3f MHz, CLKOUT0 %.6f MHz, CLKOUT1 %.6f, CLKOUT2 %.6f",
                 1000.0 / TVCO, 1000.0 / (CLKIN1_PERIOD * DIVCLK_DIVIDE), 1000.0 / P0, 1000.0 / P1, 1000.0 / P2);
        if (1000.0 / TVCO < 600.0 || 1000.0 / TVCO > 1200.0) $display("ERROR: MMCM %m VCO %.3f MHz outside 600..1200 (-1 grade)", 1000.0 / TVCO);
        if (1000.0 / (CLKIN1_PERIOD * DIVCLK_DIVIDE) < 10.0) $display("ERROR: MMCM %m PFD below 10 MHz");
        #1500 LOCKED = 1'b1;
    end
    always #(P0 / 2.0) CLKOUT0 = ~CLKOUT0;
    generate if (P1 >= 6.0) begin : g1 always #(P1 / 2.0) CLKOUT1 = ~CLKOUT1; end endgenerate
    generate if (P2 >= 6.0) begin : g2 always #(P2 / 2.0) CLKOUT2 = ~CLKOUT2; end endgenerate
    assign CLKFBOUT = 1'b0; assign CLKFBOUTB = 1'b1;
    assign CLKOUT0B = ~CLKOUT0; assign CLKOUT1B = ~CLKOUT1; assign CLKOUT2B = ~CLKOUT2;
    assign CLKOUT3 = 1'b0; assign CLKOUT3B = 1'b1; assign CLKOUT4 = 1'b0; assign CLKOUT5 = 1'b0; assign CLKOUT6 = 1'b0;
endmodule

module MMCME2_ADV #(
    parameter BANDWIDTH = "OPTIMIZED",
    parameter real CLKIN1_PERIOD = 10.0,
    parameter integer DIVCLK_DIVIDE = 1,
    parameter real CLKFBOUT_MULT_F = 5.0,
    parameter real CLKFBOUT_PHASE = 0.0,
    parameter real CLKOUT0_DIVIDE_F = 1.0, parameter real CLKOUT0_PHASE = 0.0,
    parameter integer CLKOUT1_DIVIDE = 1,  parameter real CLKOUT1_PHASE = 0.0, parameter CLKOUT1_USE_FINE_PS = "FALSE",
    parameter STARTUP_WAIT = "FALSE"
) (
    input CLKIN1, input CLKIN2, input CLKINSEL, input CLKFBIN, output CLKFBOUT, output CLKFBOUTB,
    output reg CLKOUT0 = 1'b0, output CLKOUT0B, output reg CLKOUT1 = 1'b0, output CLKOUT1B, output CLKOUT2, output CLKOUT2B,
    output CLKOUT3, output CLKOUT3B, output CLKOUT4, output CLKOUT5, output CLKOUT6,
    input PSCLK, input PSEN, input PSINCDEC, output reg PSDONE = 1'b0,
    input [6:0] DADDR, input DCLK, input DEN, input [15:0] DI, input DWE, output [15:0] DO, output DRDY,
    output reg LOCKED = 1'b0, output CLKINSTOPPED, output CLKFBSTOPPED, input PWRDWN, input RST
);
    localparam real TVCO = CLKIN1_PERIOD * DIVCLK_DIVIDE / CLKFBOUT_MULT_F;
    localparam real P0 = TVCO * CLKOUT0_DIVIDE_F, P1 = TVCO * CLKOUT1_DIVIDE;
    integer steps = 0;                                   // fine phase steps applied (testbenches read it)
    real    ph1 = CLKOUT1_PHASE / 360.0 * P1;            // CLKOUT1 delay after CLKOUT0's rising edge, ns
    initial begin
        $display("MMCM %m: VCO %.4f MHz, CLKOUT0 %.6f MHz, CLKOUT1 %.6f MHz (fine PS %s, step %.4f ns, %0d steps per period)",
                 1000.0 / TVCO, 1000.0 / P0, 1000.0 / P1, CLKOUT1_USE_FINE_PS, TVCO / 56.0, $rtoi(P1 / (TVCO / 56.0) + 0.5));
        if (1000.0 / TVCO < 600.0 || 1000.0 / TVCO > 1200.0) $display("ERROR: MMCM %m VCO %.3f MHz outside 600..1200 (-1 grade)", 1000.0 / TVCO);
        #1500 LOCKED = 1'b1;
    end
    always #(P0 / 2.0) CLKOUT0 = ~CLKOUT0;
    // CLKOUT1 = CLKOUT0's waveform (same divider) delayed by ph1 modulo one period (transport delay)
    always @(CLKOUT0) CLKOUT1 <= #(ph1) CLKOUT0;
    reg [3:0] ps_cnt = 4'd0;
    reg       ps_busy = 1'b0;
    always @(posedge PSCLK) begin
        PSDONE <= 1'b0;
        if (PSEN && !ps_busy) begin
            if (CLKOUT1_USE_FINE_PS != "TRUE") $display("ERROR: MMCM %m: PSEN without CLKOUT1_USE_FINE_PS");
            ps_busy <= 1'b1; ps_cnt <= 4'd0;
        end else if (PSEN) $display("ERROR: MMCM %m: PSEN while a phase shift is in progress");
        if (ps_busy) begin
            ps_cnt <= ps_cnt + 4'd1;
            if (ps_cnt == 4'd10) begin
                steps = steps + (PSINCDEC ? 1 : -1);
                ph1 = CLKOUT1_PHASE / 360.0 * P1 + steps * TVCO / 56.0;
                while (ph1 >= P1) ph1 = ph1 - P1;
                while (ph1 < 0.0) ph1 = ph1 + P1;
                PSDONE <= 1'b1; ps_busy <= 1'b0;
            end
        end
    end
    assign CLKFBOUT = 1'b0; assign CLKFBOUTB = 1'b1; assign CLKOUT0B = ~CLKOUT0; assign CLKOUT1B = ~CLKOUT1;
    assign CLKOUT2 = 1'b0; assign CLKOUT2B = 1'b1; assign CLKOUT3 = 1'b0; assign CLKOUT3B = 1'b1;
    assign CLKOUT4 = 1'b0; assign CLKOUT5 = 1'b0; assign CLKOUT6 = 1'b0;
    assign DO = 16'd0; assign DRDY = 1'b0; assign CLKINSTOPPED = 1'b0; assign CLKFBSTOPPED = 1'b0;
endmodule

module BUFG (input I, output O);
    assign O = I;
endmodule

// BUFGMUX_CTRL: glitch-free switch. Model: the output follows the selected input; on a change of S it waits for the old input to
// go low, holds low until the new input is low, then follows the new input (no runt pulses). S = x / z counts as 1.
module BUFGMUX_CTRL (input I0, input I1, input S, output O);
    reg sel = 1'b1, gate = 1'b1;
    wire want = (S === 1'b0) ? 1'b0 : 1'b1;
    always @(want) begin
        if (want != sel) begin
            if (sel ? I1 : I0) @(negedge (sel ? I1 : I0));
            gate = 1'b0; sel = want;
            if (sel ? I1 : I0) @(negedge (sel ? I1 : I0));
            gate = 1'b1;
        end
    end
    assign O = gate & (sel ? I1 : I0);
endmodule

// ODDR, OPPOSITE_EDGE: D1 on the rising edge, D2 on the falling edge
module ODDR #(parameter DDR_CLK_EDGE = "OPPOSITE_EDGE", parameter INIT = 1'b0, parameter SRTYPE = "SYNC") (
    output reg Q = 1'b0, input C, input CE, input D1, input D2, input R, input S
);
    always @(posedge C) if (CE) Q <= D1;
    always @(negedge C) if (CE) Q <= D2;
endmodule
