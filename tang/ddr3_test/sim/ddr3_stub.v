// SPDX-License-Identifier: BSD-3-Clause
// ddr3_stub.v -- simulation stand-ins for the Console 138K DDR3 chain (pll_ddr3_400, DDR3_Memory_Interface_Top: 32-bit), enough to
// check tang_ddr3_test_top's test logic: a 1024-burst memory (address bits [12:3]), cmd_ready / wr_data_rdy with random stalls,
// reads returned in order 20 clocks later, calibration after 2 us; ref_ack 10 clocks after ref_req, and a refresh request
// while reads are in flight or with a command is counted (rf_busy_errs); BAD_ADDR's data comes back with bit 5 flipped (once per pass).
`timescale 1ns/1ps
module pll_ddr3_400 (input clkin, input init_clk, input reset, input enclk0, input enclk1, input enclk2,
                  output clkout0, output clkout1, output clkout2, output lock);
    assign clkout0 = 1'b0; assign clkout1 = 1'b0; assign clkout2 = 1'b0; assign lock = 1'b1;
endmodule
module DDR3_Memory_Interface_Top #(parameter BAD_ADDR = 29'd800) (
    input memory_clk, output pll_stop, input clk, input rst_n,
    output reg cmd_ready, input [2:0] cmd, input cmd_en, input [28:0] addr,
    output reg wr_data_rdy, input [255:0] wr_data, input wr_data_en, input wr_data_end, input [31:0] wr_data_mask,
    output reg [255:0] rd_data, output reg rd_data_valid, output rd_data_end,
    input sr_req, input ref_req, output sr_ack, output ref_ack,
    output reg init_calib_complete, output reg clk_out, input pll_lock, input burst, output reg ddr_rst,
    output [14:0] O_ddr_addr, output [2:0] O_ddr_ba, output O_ddr_cs_n, output O_ddr_ras_n, output O_ddr_cas_n, output O_ddr_we_n,
    output O_ddr_clk, output O_ddr_clk_n, output O_ddr_cke, output O_ddr_odt, output O_ddr_reset_n, output [3:0] O_ddr_dqm,
    inout [31:0] IO_ddr_dq, inout [3:0] IO_ddr_dqs, inout [3:0] IO_ddr_dqs_n
);
    assign pll_stop = 1'b0; assign rd_data_end = rd_data_valid; assign sr_ack = 1'b0;
    initial begin clk_out = 0; ddr_rst = 1; init_calib_complete = 0; cmd_ready = 0; wr_data_rdy = 0; rd_data_valid = 0;
        #500 ddr_rst = 0; #2000 init_calib_complete = 1; end
    always #5 clk_out = ~clk_out;
    reg [3:0] rfc = 0;                     // refresh: ack 10 clocks after a request
    assign ref_ack = (rfc == 4'd10);
    always @(posedge clk_out) rfc <= ref_req ? ((rfc == 4'd10) ? 4'd0 : rfc + 4'd1) : 4'd0;
    reg [255:0] mem [0:1023];
    reg [255:0] pipe_d [0:19]; reg [19:0] pipe_v = 0; integer i;
    integer rf_busy_errs = 0;              // the board's controller loses reads when a refresh comes while they are in flight
    always @(posedge clk_out) if (cmd_en && addr[28:13] != 0) begin $display("address above the test range: %h", addr); $finish; end
    always @(posedge clk_out) if (ref_req && (|pipe_v || cmd_en)) rf_busy_errs = rf_busy_errs + 1;
    always @(posedge clk_out) begin
        cmd_ready <= ($random % 5) != 0; wr_data_rdy <= ($random % 7) != 0;
        if (cmd_en && cmd == 3'b000) mem[addr[12:3]] <= wr_data;
        for (i = 19; i > 0; i = i - 1) pipe_d[i] <= pipe_d[i-1];
        pipe_v <= {pipe_v[18:0], cmd_en && cmd == 3'b001};
        pipe_d[0] <= mem[addr[12:3]] ^ ((addr == BAD_ADDR) ? 256'h20 : 256'h0);
        rd_data_valid <= pipe_v[19]; rd_data <= pipe_d[19];
    end
endmodule
