// SPDX-License-Identifier: BSD-3-Clause
`timescale 1ns/1ps
// sdram_model.v -- SIMULATION ONLY. Behavioural SDRAM chip for the M7 testbenches: CL=3, burst length 2 (read data valid for exactly two sd_clk periods, so the controller's capture cycle is checked, unlike the lenient model in sdram_ctrl_tb.v).
// The real capture window was measured on the board. Memory is 2**MEM_AW words (addresses alias above that).
module sdram_model #(parameter MEM_AW = 21) (
    input  wire        sd_clk, sd_cs, sd_ras, sd_cas, sd_we,
    input  wire [1:0]  sd_ba,
    input  wire [12:0] sd_addr,
    input  wire [1:0]  sd_dqm,
    inout  wire [15:0] sd_data
);
    wire [3:0] cmd = {sd_cs, sd_ras, sd_cas, sd_we};
    reg [15:0] mem [0:(1<<MEM_AW)-1];
    reg        bank_active [0:3];
    reg [11:0] bank_row    [0:3];
    reg [15:0] model_dout;
    reg        model_drive = 0;
    reg        read_pending = 0;
    reg [2:0]  read_pending_ctr = 0;
    reg [22:0] read_pending_addr = 0;
    reg [3:0]  drive_hold = 0;
    integer    bi, errs = 0, n_wr = 0, n_rd = 0;
    initial for (bi = 0; bi < 4; bi = bi + 1) bank_active[bi] = 0;
    assign sd_data = model_drive ? model_dout : 16'hzzzz;
    wire [22:0] cur = {sd_ba, bank_row[sd_ba], sd_addr[8:0]};
    always @(posedge sd_clk) begin
        if (cmd == 4'b0011) begin
            if (bank_active[sd_ba]) begin errs = errs + 1; $display("SDRAM MODEL ERROR @%0t: ACTIVE to active bank %0d", $time, sd_ba); end
            bank_active[sd_ba] <= 1'b1; bank_row[sd_ba] <= sd_addr[11:0];
        end
        if (cmd == 4'b0010) begin
            if (sd_addr[10]) for (bi = 0; bi < 4; bi = bi + 1) bank_active[bi] <= 1'b0; else bank_active[sd_ba] <= 1'b0;
        end
        if (cmd == 4'b0101 || cmd == 4'b0100) begin
            if (!bank_active[sd_ba]) begin errs = errs + 1; $display("SDRAM MODEL ERROR @%0t: access to inactive bank %0d", $time, sd_ba); end
            if (sd_addr[10]) bank_active[sd_ba] <= 1'b0;
        end
        if (cmd == 4'b0100) begin
            n_wr = n_wr + 1;
            if (!sd_dqm[0]) mem[cur[MEM_AW-1:0]][7:0]  <= sd_data[7:0];
            if (!sd_dqm[1]) mem[cur[MEM_AW-1:0]][15:8] <= sd_data[15:8];
        end
        if (cmd == 4'b0101) begin n_rd = n_rd + 1; read_pending_addr = cur; read_pending_ctr = 2; read_pending = 1; end      // CL=3: data driven at the 3rd sd_clk edge after READ
        if (read_pending) begin
            if (read_pending_ctr == 0) begin
                model_dout <= mem[read_pending_addr[MEM_AW-1:0]]; model_drive <= 1'b1; drive_hold <= 4'd1; read_pending <= 0;       // burst length 2: valid for two sd_clk periods
            end else read_pending_ctr <= read_pending_ctr - 1;
        end else if (drive_hold != 0) drive_hold <= drive_hold - 1;
        else model_drive <= 1'b0;
    end
endmodule
