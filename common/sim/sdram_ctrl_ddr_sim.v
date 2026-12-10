// SPDX-License-Identifier: BSD-3-Clause
// sdram_ctrl_ddr_sim.v -- simulation only (BSD, like common/): a module named sdram_ctrl with sdram_ctrl's ports whose two
// channels go through ddr_phys_bridge to ddr3_ui_model (the Tang Console 138K's DDR3 stream buffer) instead of an SDR SDRAM.
// Compiled in place of common/rtl/sdram_ctrl.v, it lets an existing board simulation (edge_a7/sim_edge_tests.py --ddr) play
// every test case through the DDR3 bridge with no change to the board top. The DDR user clock is 100 MHz, made here.
// The SDRAM pins are left idle (the board's sdram_model sees no command).
`timescale 1ns/1ps
module sdram_ctrl #(
    parameter CLK_FREQ_HZ = 25_000_000, parameter ROW_WIDTH = 12, parameter BANK_WIDTH = 2, parameter COL_WIDTH = 9,
    parameter CHAN_ADDR_WIDTH = ROW_WIDTH + BANK_WIDTH + COL_WIDTH, parameter DATA_WIDTH = 16,
    parameter RASCAS_DELAY = 3, parameter CAS_LATENCY = 3, parameter CAS_WAIT_TOTAL = 2, parameter RECOVER_CYCLES = 3,
    parameter REFRESH_CYCLES = 3, parameter REFRESH_INTERVAL_CYCLES = 150, parameter INIT_WAIT_CYCLES = 2500,
    parameter WORKAROUND_DQ0_INVERT_ON_READ = 0, parameter SPLIT_DQ = 0
) (
    input  wire clk, input wire rst_n,
    inout  wire [DATA_WIDTH-1:0] sd_data, output wire [DATA_WIDTH-1:0] sd_data_o, output wire sd_data_oe, input wire [DATA_WIDTH-1:0] sd_data_i,
    output reg [12:0] sd_addr, output reg [1:0] sd_dqm, output reg [BANK_WIDTH-1:0] sd_ba,
    output wire sd_cs, output wire sd_we, output wire sd_ras, output wire sd_cas, output wire sd_cke, output wire sd_clk,
    input  wire ch0_req, input wire ch0_wr_en, input wire [CHAN_ADDR_WIDTH-1:0] ch0_addr, input wire [DATA_WIDTH-1:0] ch0_wr_data,
    input  wire [1:0] ch0_wr_mask, output wire ch0_ready, output wire ch0_rd_valid, output wire [DATA_WIDTH-1:0] ch0_rd_data,
    input  wire ch1_req, input wire ch1_wr_en, input wire [CHAN_ADDR_WIDTH-1:0] ch1_addr, input wire [DATA_WIDTH-1:0] ch1_wr_data,
    input  wire [1:0] ch1_wr_mask, output wire ch1_ready, output wire ch1_rd_valid, output wire [DATA_WIDTH-1:0] ch1_rd_data
);
    assign sd_data = {DATA_WIDTH{1'bz}}; assign sd_data_o = 0; assign sd_data_oe = 1'b0;
    initial begin sd_addr = 13'd0; sd_dqm = 2'b11; sd_ba = 0; end
    assign sd_cs = 1'b1; assign sd_we = 1'b1; assign sd_ras = 1'b1; assign sd_cas = 1'b1; assign sd_cke = 1'b1; assign sd_clk = 1'b0;
    reg clk_ddr = 1'b0;
    always #5 clk_ddr = ~clk_ddr;
    wire calib, cmd_ready, cmd_en, wr_rdy, wr_en, rd_valid; wire [2:0] cmd; wire [28:0] addr;
    wire [255:0] wr_data, rd_data; wire [31:0] wr_mask;
    ddr_phys_bridge #(.CHAN_AW(CHAN_ADDR_WIDTH)) u_bridge (.clk(clk), .rst_n(rst_n),
        .ch0_req(ch0_req), .ch0_wr_en(ch0_wr_en), .ch0_addr(ch0_addr), .ch0_wr_data(ch0_wr_data), .ch0_wr_mask(ch0_wr_mask),
        .ch0_ready(ch0_ready), .ch0_rd_valid(ch0_rd_valid), .ch0_rd_data(ch0_rd_data),
        .ch1_req(ch1_req), .ch1_wr_en(ch1_wr_en), .ch1_addr(ch1_addr), .ch1_wr_data(ch1_wr_data), .ch1_wr_mask(ch1_wr_mask),
        .ch1_ready(ch1_ready), .ch1_rd_valid(ch1_rd_valid), .ch1_rd_data(ch1_rd_data), .n_trans(), .n_miss(),
        .clk_ddr(clk_ddr), .calib(calib), .cmd_ready(cmd_ready), .cmd(cmd), .cmd_en(cmd_en), .addr(addr),
        .wr_rdy(wr_rdy), .wr_data(wr_data), .wr_en(wr_en), .wr_mask(wr_mask), .rd_data(rd_data), .rd_valid(rd_valid));
    ddr3_ui_model #(.IDX_BITS(18), .HI_BIT(17)) u_model (.clk(clk_ddr), .calib(calib), .cmd_ready(cmd_ready), .cmd(cmd), .cmd_en(cmd_en),
        .addr(addr), .wr_rdy(wr_rdy), .wr_data(wr_data), .wr_en(wr_en), .wr_mask(wr_mask), .rd_data(rd_data), .rd_valid(rd_valid));
    always @(posedge clk_ddr) if (u_model.errors != 0) begin $display("ERROR: DDR model: %0d protocol errors", u_model.errors); $finish; end
endmodule
