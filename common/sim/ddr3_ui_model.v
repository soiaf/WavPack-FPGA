// SPDX-License-Identifier: BSD-3-Clause
// ddr3_ui_model.v -- simulation model of a DDR controller's user interface as the Gowin DDR3 Memory Interface IP presents it
// (1:4: one command = one LINE_BITS-bit burst; cmd 000 write with wr_data / wr_data_en in the command's clock, 001 read;
// rd_data_valid some clocks later, in command order; wr_data_mask 1 = byte not written). BSD, like common/.
// Random stalls of cmd_ready and wr_data_rdy, random read latency (RD_MIN .. RD_MIN + 31 clocks), calibration after CAL_CLKS.
// Memory: 2^IDX_BITS lines, indexed by {line[HI_BIT], line[IDX_BITS-2:0]} (two regions: the stream buffers' FIFO 1 at 0 and
// FIFO 2 at line bit HI_BIT); an access with other line bits set is reported (it would alias).
// Content starts as X (a read of a never-written byte shows X, which the testbenches catch).
`timescale 1ns/1ps
module ddr3_ui_model #(
    parameter LINE_BITS = 256,
    parameter DDR_AW    = 29,
    parameter IDX_BITS  = 14,
    parameter HI_BIT    = 17,
    parameter RD_MIN    = 12,
    parameter CAL_CLKS  = 200,
    parameter STALL     = 1         // 1: random cmd_ready / wr_data_rdy stalls
) (
    input  wire                   clk,
    output reg                    calib,
    output reg                    cmd_ready,
    input  wire [2:0]             cmd,
    input  wire                   cmd_en,
    input  wire [DDR_AW-1:0]      addr,
    output reg                    wr_rdy,
    input  wire [LINE_BITS-1:0]   wr_data,
    input  wire                   wr_en,
    input  wire [LINE_BITS/8-1:0] wr_mask,
    output reg  [LINE_BITS-1:0]   rd_data,
    output reg                    rd_valid
);
    reg [LINE_BITS-1:0] mem [0:(1<<IDX_BITS)-1];
    integer cyc = 0, errors = 0, n_rd = 0, n_wr = 0, k;
    initial begin calib = 0; cmd_ready = 0; wr_rdy = 0; rd_valid = 0; rd_data = 0; end
    wire [DDR_AW-4:0] line = addr[DDR_AW-1:3];
    wire [IDX_BITS-1:0] idx = {line[HI_BIT], line[IDX_BITS-2:0]};
    // read queue: data and the clock it is due
    reg [LINE_BITS-1:0] q_d [0:63];
    integer q_t [0:63];
    integer q_w = 0, q_r = 0, last_due = 0, due;
    reg [LINE_BITS-1:0] cur;
    always @(posedge clk) begin
        cyc = cyc + 1;
        if (cyc == CAL_CLKS) calib <= 1'b1;
        cmd_ready <= calib && (STALL == 0 || ($random % 4) != 0);
        wr_rdy    <= calib && (STALL == 0 || ($random % 5) != 0);
        rd_valid  <= 1'b0;
        if (cmd_en) begin
            if (!calib) begin errors = errors + 1; $display("DDR model: command before calibration"); end
            if (addr[2:0] != 3'b000) begin errors = errors + 1; $display("DDR model: address %h not burst aligned", addr); end
            if ((line & ~((1 << (IDX_BITS-1)) - 1) & ~(1 << HI_BIT)) != 0) begin
                errors = errors + 1; $display("DDR model: line %h outside the modelled regions", line);
            end
            if (cmd == 3'b000) begin
                if (!wr_en) begin errors = errors + 1; $display("DDR model: write command without wr_data_en"); end
                cur = mem[idx];
                for (k = 0; k < LINE_BITS/8; k = k + 1) if (!wr_mask[k]) cur[8*k +: 8] = wr_data[8*k +: 8];
                mem[idx] <= cur;
                n_wr = n_wr + 1;
            end else if (cmd == 3'b001) begin
                due = cyc + RD_MIN + ($random & 31);
                if (due <= last_due) due = last_due + 1;
                last_due = due;
                q_d[q_w % 64] = mem[idx]; q_t[q_w % 64] = due; q_w = q_w + 1;
                n_rd = n_rd + 1;
            end else begin errors = errors + 1; $display("DDR model: command %b", cmd); end
        end else if (wr_en) begin errors = errors + 1; $display("DDR model: wr_data_en without a command"); end
        if (q_r != q_w && q_t[q_r % 64] <= cyc) begin rd_valid <= 1'b1; rd_data <= q_d[q_r % 64]; q_r = q_r + 1; end
    end
endmodule
