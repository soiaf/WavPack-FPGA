// SPDX-License-Identifier: BSD-3-Clause
// ddr3_ip_sim.v -- simulation stand-ins for the BUF_DDR3 build's DDR3 parts (simulation only): pll_ddr3_400 (lock only) and
// DDR3_Memory_Interface_Top (the Gowin IP's ports, 32-bit / 1 GB as tang/ddr3_test) made of common/sim/ddr3_ui_model.v with a
// 100 MHz user clock. The memory pins are left floating.
`timescale 1ps/1ps
module pll_ddr3_400 (input clkin, input init_clk, input reset, input enclk0, input enclk1, input enclk2,
                     output clkout0, output clkout1, output clkout2, output reg lock);
    assign clkout0 = 1'b0; assign clkout1 = 1'b0; assign clkout2 = 1'b0;
    initial begin lock = 0; #2000000 lock = 1; end
endmodule
module DDR3_Memory_Interface_Top (
    input memory_clk, output pll_stop, input clk, input rst_n,
    output cmd_ready, input [2:0] cmd, input cmd_en, input [28:0] addr,
    output wr_data_rdy, input [255:0] wr_data, input wr_data_en, input wr_data_end, input [31:0] wr_data_mask,
    output [255:0] rd_data, output rd_data_valid, output rd_data_end,
    input sr_req, input ref_req, output sr_ack, output ref_ack,
    output init_calib_complete, output reg clk_out, input pll_lock, input burst, output ddr_rst,
    output [14:0] O_ddr_addr, output [2:0] O_ddr_ba, output O_ddr_cs_n, output O_ddr_ras_n, output O_ddr_cas_n, output O_ddr_we_n,
    output O_ddr_clk, output O_ddr_clk_n, output O_ddr_cke, output O_ddr_odt, output O_ddr_reset_n, output [3:0] O_ddr_dqm,
    inout [31:0] IO_ddr_dq, inout [3:0] IO_ddr_dqs, inout [3:0] IO_ddr_dqs_n
);
    initial clk_out = 1'b0;
    always #5000 clk_out = ~clk_out;
    assign pll_stop = 1'b0; assign rd_data_end = rd_data_valid; assign sr_ack = 1'b0; assign ref_ack = 1'b0; assign ddr_rst = 1'b0;
    ddr3_ui_model #(.IDX_BITS(18), .HI_BIT(17), .CAL_CLKS(20000)) u_model (.clk(clk_out), .calib(init_calib_complete),
        .cmd_ready(cmd_ready), .cmd(cmd), .cmd_en(cmd_en), .addr(addr), .wr_rdy(wr_data_rdy), .wr_data(wr_data), .wr_en(wr_data_en),
        .wr_mask(wr_data_mask), .rd_data(rd_data), .rd_valid(rd_data_valid));
    always @(posedge clk_out) if (u_model.errors != 0) begin $display("ERROR: DDR model: %0d protocol errors", u_model.errors); $finish; end
endmodule
