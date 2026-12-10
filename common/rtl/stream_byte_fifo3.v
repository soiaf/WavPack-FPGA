// SPDX-License-Identifier: BSD-3-Clause
// stream_byte_fifo3.v
//
// The compressed-byte FIFO in block RAM (the `bram` builds, the MiSTer core). Writes are
// provisional (committed or dropped per frame); the read side is "peek then advance"
// instead of "pop one byte":
//   - `rd_off` selects the byte at (read pointer + rd_off); `rd_data` shows
//     it ONE clock after rd_off was presented (registered read).
//   - `adv_en` / `adv_n` moves the read pointer forward by adv_n bytes
//     (adv_n must not exceed `fill`).  A peek issued in the same cycle as
//     an advance still sees the old pointer.
// The decoder window is re-read from the same bytes until the decoder says
// how many it really consumed, so nothing is ever popped speculatively.

module stream_byte_fifo3 #(
    parameter AW = 16
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          clear,
    input  wire          wr_en,
    input  wire [7:0]    wr_data,
    input  wire          wr_commit,
    input  wire          wr_abort,
    output wire [AW:0]   free,
    input  wire [11:0]   rd_off,
    output reg  [7:0]    rd_data,
    input  wire          adv_en,
    input  wire [12:0]   adv_n,
    output wire [AW:0]   fill,
    output wire          empty
);
    reg [7:0] mem [0:(1<<AW)-1];

    reg [AW:0] wp;
    reg [AW:0] swp;
    reg [AW:0] rp;

    // fill is a register holding exactly wp - rp (computed from the pointers' next values), so the consumers' compares do not
    // start with a subtraction (for 75 MHz timing, FIFO rp -> wp - rp -> the decoder's fill compares was the critical path).
    reg  [AW:0] fill_r;
    wire [AW:0] wp_nx = wr_commit ? swp : wp;
    wire [AW:0] rp_nx = adv_en ? rp + {{(AW-12){1'b0}}, adv_n} : rp;
    assign fill  = fill_r;
    assign free  = (1 << AW) - fill_r;
    assign empty = (wp == rp);

    wire [AW-1:0] raddr = rp[AW-1:0] + {{(AW-12){1'b0}}, rd_off};

    always @(posedge clk) begin
        if (wr_en) mem[swp[AW-1:0]] <= wr_data;
    end
    always @(posedge clk) begin
        rd_data <= mem[raddr];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wp <= {(AW+1){1'b0}}; swp <= {(AW+1){1'b0}}; rp <= {(AW+1){1'b0}}; fill_r <= {(AW+1){1'b0}};
        end else if (clear) begin
            wp <= {(AW+1){1'b0}}; swp <= {(AW+1){1'b0}}; rp <= {(AW+1){1'b0}}; fill_r <= {(AW+1){1'b0}};
        end else begin
            fill_r <= wp_nx - rp_nx;
            if (wr_en)     swp <= swp + 1'b1;
            if (wr_commit) wp  <= swp;
            if (wr_abort)  swp <= wp;
            if (adv_en)    rp  <= rp + {{(AW-12){1'b0}}, adv_n};
        end
    end
`ifdef FORMAL
    // the formal specification: common/formal/byte_fifo3.sby, byte_fifo_sd.sby
    `include "stream_byte_fifo3_fv.vh"
`endif
endmodule
