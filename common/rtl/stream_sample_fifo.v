// SPDX-License-Identifier: BSD-3-Clause
// stream_sample_fifo.v -- 32-bit word FIFO between the decoder output and the SAMPLES sender.
// Synchronous, maps to block RAM.  rd_data is registered: it is valid in the cycle AFTER rd_en
// and keeps its value until the next rd_en.  free[] feeds the decoder's out_space.
module stream_sample_fifo #(
    parameter AW = 12                       // depth = 2**AW words
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          clear,
    input  wire          wr_en,
    input  wire [31:0]   wr_data,
    input  wire          rd_en,             // only when count != 0
    output reg  [31:0]   rd_data,
    output wire [AW:0]   count,
    output wire [15:0]   free,
    output reg           overflow           // sticky: a word was written while full (must never happen)
);
    reg [31:0] mem [0:(1<<AW)-1];
    reg [AW:0] wp, rp;
    assign count = wp - rp;
    assign free  = (16'd1 << AW) - {{(15-AW){1'b0}}, count};

    always @(posedge clk) begin
        if (wr_en) mem[wp[AW-1:0]] <= wr_data;
        if (rd_en) rd_data <= mem[rp[AW-1:0]];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin wp <= 0; rp <= 0; overflow <= 1'b0; end
        else if (clear) begin wp <= 0; rp <= 0; end
        else begin
            if (wr_en) begin
                if (count == (1 << AW)) overflow <= 1'b1;
                else wp <= wp + 1'b1;
            end
            if (rd_en && count != 0) rp <= rp + 1'b1;
        end
    end
endmodule
