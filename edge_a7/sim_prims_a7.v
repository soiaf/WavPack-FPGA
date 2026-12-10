// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// sim_prims_a7.v   Behavioural stand-ins for the Xilinx 7-series primitives used by clocks_a7.v / edge_a7_top.v (simulation only,
// iverilog has no UNISIM library). The MMCM model derives every output period from the real parameters
// (CLKIN1_PERIOD x DIVCLK_DIVIDE x CLKOUTn_DIVIDE / CLKFBOUT_MULT_F) and applies CLKOUTn_PHASE, so a wrong divider in clocks_a7.v
// shows up as a wrong frequency in simulation (the testbench measures the I2S frame period). It also checks the VCO / PFD ranges
// of a -1 speed grade device. It free-runs from time 0 and ignores CLKIN1 (no jitter, no lock tracking).
module MMCME2_BASE #(
    parameter BANDWIDTH = "OPTIMIZED",
    parameter real CLKIN1_PERIOD = 10.0,
    parameter integer DIVCLK_DIVIDE = 1,
    parameter real CLKFBOUT_MULT_F = 5.0,
    parameter real CLKFBOUT_PHASE = 0.0,
    parameter real CLKOUT0_DIVIDE_F = 1.0, parameter real CLKOUT0_PHASE = 0.0, parameter real CLKOUT0_DUTY_CYCLE = 0.5,
    parameter integer CLKOUT1_DIVIDE = 1,  parameter real CLKOUT1_PHASE = 0.0, parameter real CLKOUT1_DUTY_CYCLE = 0.5,
    parameter integer CLKOUT2_DIVIDE = 1,  parameter real CLKOUT2_PHASE = 0.0, parameter real CLKOUT2_DUTY_CYCLE = 0.5,
    parameter integer CLKOUT3_DIVIDE = 1,  parameter real CLKOUT3_PHASE = 0.0, parameter real CLKOUT3_DUTY_CYCLE = 0.5,
    parameter integer CLKOUT4_DIVIDE = 1,  parameter real CLKOUT4_PHASE = 0.0, parameter real CLKOUT4_DUTY_CYCLE = 0.5,
    parameter integer CLKOUT5_DIVIDE = 1,  parameter real CLKOUT5_PHASE = 0.0, parameter real CLKOUT5_DUTY_CYCLE = 0.5,
    parameter integer CLKOUT6_DIVIDE = 1,  parameter real CLKOUT6_PHASE = 0.0, parameter real CLKOUT6_DUTY_CYCLE = 0.5,
    parameter CLKOUT4_CASCADE = "FALSE",
    parameter real REF_JITTER1 = 0.0,
    parameter STARTUP_WAIT = "FALSE"
) (
    input  CLKIN1, input CLKFBIN, input RST, input PWRDWN,
    output CLKFBOUT, output CLKFBOUTB,
    output reg CLKOUT0 = 1'b0, output CLKOUT0B, output reg CLKOUT1 = 1'b0, output CLKOUT1B,
    output reg CLKOUT2 = 1'b0, output CLKOUT2B, output reg CLKOUT3 = 1'b0, output CLKOUT3B,
    output reg CLKOUT4 = 1'b0, output CLKOUT5, output CLKOUT6,
    output reg LOCKED = 1'b0
);
    localparam real TVCO = CLKIN1_PERIOD * DIVCLK_DIVIDE / CLKFBOUT_MULT_F;   // ns
    localparam real P0 = TVCO * CLKOUT0_DIVIDE_F, P1 = TVCO * CLKOUT1_DIVIDE, P2 = TVCO * CLKOUT2_DIVIDE, P3 = TVCO * CLKOUT3_DIVIDE, P4 = TVCO * CLKOUT4_DIVIDE;
    initial begin
        $display("MMCM %m: VCO %.4f MHz, PFD %.3f MHz, CLKOUT0 %.6f MHz, CLKOUT1 %.6f, CLKOUT2 %.6f (phase %.4f deg = %.3f ns), CLKOUT3 %.6f, CLKOUT4 %.6f",
                 1000.0 / TVCO, 1000.0 / (CLKIN1_PERIOD * DIVCLK_DIVIDE), 1000.0 / P0, 1000.0 / P1, 1000.0 / P2, CLKOUT2_PHASE, P2 * CLKOUT2_PHASE / 360.0, 1000.0 / P3, 1000.0 / P4);
        if (1000.0 / TVCO < 600.0 || 1000.0 / TVCO > 1200.0) $display("ERROR: MMCM %m VCO %.3f MHz outside 600..1200 (-1 grade)", 1000.0 / TVCO);
        if (1000.0 / (CLKIN1_PERIOD * DIVCLK_DIVIDE) < 10.0) $display("ERROR: MMCM %m PFD below 10 MHz");
        #1500 LOCKED = 1'b1;
    end
    always #(P0 / 2.0) CLKOUT0 = ~CLKOUT0;
    always #(P1 / 2.0) CLKOUT1 = ~CLKOUT1;
    initial begin #(P2 * CLKOUT2_PHASE / 360.0); forever #(P2 / 2.0) CLKOUT2 = ~CLKOUT2; end
    always #(P3 / 2.0) CLKOUT3 = ~CLKOUT3;
    always #(P4 / 2.0) CLKOUT4 = ~CLKOUT4;
    assign CLKFBOUT = 1'b0; assign CLKFBOUTB = 1'b1;
    assign CLKOUT0B = ~CLKOUT0; assign CLKOUT1B = ~CLKOUT1; assign CLKOUT2B = ~CLKOUT2; assign CLKOUT3B = ~CLKOUT3;
    assign CLKOUT5 = 1'b0; assign CLKOUT6 = 1'b0;
endmodule

module BUFG (input I, output O);
    assign O = I;
endmodule

// ODDR, OPPOSITE_EDGE: D1 on the rising edge, D2 on the falling edge
module ODDR #(parameter DDR_CLK_EDGE = "OPPOSITE_EDGE", parameter INIT = 1'b0, parameter SRTYPE = "SYNC") (
    output reg Q = 1'b0, input C, input CE, input D1, input D2, input R, input S
);
    always @(posedge C) if (CE) Q <= D1;
    always @(negedge C) if (CE) Q <= D2;
endmodule

// MMCME2_ADV: CLKOUT0 and CLKOUT2 (what sdram_sweep_top.v uses), with RST, LOCKED and the dynamic reconfiguration port (DRP).
// The DRP holds the XAPP888 registers; CLKOUT2's phase is taken from them each time the MMCM leaves reset:
//   ClkReg1 0x0C [15:13] PHASE_MUX (1/8 VCO period), ClkReg2 0x0D [5:0] DELAY_TIME (VCO periods).
// Their power-up values come from CLKOUT2_PHASE / CLKOUT2_DIVIDE, as the bitstream would set them. Reads return the register,
// DRDY pulses 3 DCLK cycles after DEN. While RST is high the outputs stop (low) and LOCKED is low; LOCKED returns 2 us after RST
// falls, when the outputs restart (CLKOUT0 at 0, CLKOUT2 at its phase). Other outputs are not modelled.
module MMCME2_ADV #(
    parameter BANDWIDTH = "OPTIMIZED",
    parameter real CLKIN1_PERIOD = 10.0,
    parameter integer DIVCLK_DIVIDE = 1,
    parameter real CLKFBOUT_MULT_F = 5.0,
    parameter real CLKFBOUT_PHASE = 0.0,
    parameter real CLKOUT0_DIVIDE_F = 1.0, parameter real CLKOUT0_PHASE = 0.0,
    parameter integer CLKOUT1_DIVIDE = 1,  parameter real CLKOUT1_PHASE = 0.0,
    parameter integer CLKOUT2_DIVIDE = 1,  parameter real CLKOUT2_PHASE = 0.0, parameter CLKOUT2_USE_FINE_PS = "FALSE",
    parameter integer CLKOUT3_DIVIDE = 1,  parameter real CLKOUT3_PHASE = 0.0,
    parameter STARTUP_WAIT = "FALSE"
) (
    input CLKIN1, input CLKIN2, input CLKINSEL, input CLKFBIN, output CLKFBOUT, output CLKFBOUTB,
    output reg CLKOUT0 = 1'b0, output CLKOUT0B, output CLKOUT1, output CLKOUT1B, output reg CLKOUT2 = 1'b0, output CLKOUT2B,
    output CLKOUT3, output CLKOUT3B, output CLKOUT4, output CLKOUT5, output CLKOUT6,
    input PSCLK, input PSEN, input PSINCDEC, output PSDONE,
    input [6:0] DADDR, input DCLK, input DEN, input [15:0] DI, input DWE, output reg [15:0] DO = 16'd0, output DRDY,
    output reg LOCKED = 1'b0, output CLKINSTOPPED, output CLKFBSTOPPED, input PWRDWN, input RST
);
    localparam real TVCO = CLKIN1_PERIOD * DIVCLK_DIVIDE / CLKFBOUT_MULT_F;
    localparam real P0 = TVCO * CLKOUT0_DIVIDE_F, P2 = TVCO * CLKOUT2_DIVIDE;
    localparam integer U2 = $rtoi(CLKOUT2_PHASE / 360.0 * CLKOUT2_DIVIDE * 8.0 + 0.5);   // phase in 1/8 VCO units
    localparam [5:0] HT2 = CLKOUT2_DIVIDE / 2, LT2 = CLKOUT2_DIVIDE - CLKOUT2_DIVIDE / 2, DT2 = U2 / 8;
    localparam [2:0] PM2 = U2 % 8;
    reg [15:0] drp [0:127];
    integer i;
    initial begin
        for (i = 0; i < 128; i = i + 1) drp[i] = 16'd0;
        drp[7'h0C] = {PM2, 1'b0, HT2, LT2};
        drp[7'h0D] = {10'd0, DT2};
    end
    // DRP
    reg [2:0] rdy_sh = 3'b000;
    always @(posedge DCLK) begin
        rdy_sh <= {rdy_sh[1:0], DEN};
        if (DEN && DWE) drp[DADDR] <= DI;
        if (DEN && !DWE) DO <= drp[DADDR];
    end
    assign DRDY = rdy_sh[2];
    // reset / lock / clocks
    reg run = 1'b0;
    integer epoch = 0;
    real ph2 = 0.0;
    real ph2_ns = 0.0;                 // last applied CLKOUT2 delay, for testbenches
    real p2_ns  = P2;                  // CLKOUT2 period from the DRP HIGH_TIME + LOW_TIME (a wrong DRP divider went unseen)
    reg  dead2  = 1'b0;                // CLKOUT2 off: PHASE_MUX not 0 / 4 with the power register (0x28) not all ones, as on the board
    task apply2;
        begin
            ph2_ns = ((drp[7'h0D] & 63) * 8 + drp[7'h0C][15:13]) * TVCO / 8.0;
            p2_ns  = (drp[7'h0C][11:6] + drp[7'h0C][5:0]) * TVCO;
            dead2  = (drp[7'h28] !== 16'hFFFF) && (drp[7'h0C][14:13] != 2'b00);
            if (dead2) $display("MMCME2_ADV %m: CLKOUT2 PHASE_MUX %0d with POWER (0x28) = %h: no clock (the board needs 0xFFFF)", drp[7'h0C][15:13], drp[7'h28]);
        end
    endtask
    initial begin #1500; if (RST !== 1'b1) begin apply2; epoch = epoch + 1; run = 1'b1; LOCKED = 1'b1; end end
    always @(posedge RST) begin run = 1'b0; LOCKED = 1'b0; epoch = epoch + 1; end
    always @(negedge RST) begin
        #2000;
        if (RST === 1'b0) begin
            apply2;
            epoch = epoch + 1; run = 1'b1; LOCKED = 1'b1;
        end
    end
    always begin : g0
        integer my;
        wait (run); my = epoch; CLKOUT0 = 1'b0;
        while (run && my == epoch) begin #(P0 / 2.0); if (run && my == epoch) CLKOUT0 = ~CLKOUT0; end
        CLKOUT0 = 1'b0;
    end
    always begin : g2
        integer my;
        wait (run); my = epoch; CLKOUT2 = 1'b0;
        #(ph2_ns);
        while (run && my == epoch) begin #(p2_ns / 2.0); if (run && my == epoch && !dead2) CLKOUT2 = ~CLKOUT2; end
        CLKOUT2 = 1'b0;
    end
    assign CLKFBOUT = 1'b0; assign CLKFBOUTB = 1'b1; assign CLKOUT0B = ~CLKOUT0; assign CLKOUT2B = ~CLKOUT2;
    assign CLKOUT1 = 1'b0; assign CLKOUT1B = 1'b1; assign CLKOUT3 = 1'b0; assign CLKOUT3B = 1'b1;
    assign CLKOUT4 = 1'b0; assign CLKOUT5 = 1'b0; assign CLKOUT6 = 1'b0;
    assign PSDONE = 1'b0; assign CLKINSTOPPED = 1'b0; assign CLKFBSTOPPED = 1'b0;
endmodule
