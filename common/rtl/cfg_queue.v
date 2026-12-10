// SPDX-License-Identifier: BSD-3-Clause
// cfg_queue.v   (main clock domain)
//
// Gapless playback: a CONFIG frame that arrives in the middle of the stream describes the NEXT track.  It must not take effect when the frame
// is received (the compressed bytes of the previous track are still buffered and decoding, possibly megabytes ahead), but at the track boundary:
// after the last block received before it has been completely decoded.
//
// Each CONFIG is stored with a tag = the number of BLOCK frames accepted before it.  It is "due" when the decoder has finished that many blocks
// (blocks_done, which counts every block, including bad ones).  While a CONFIG is due, `due` stops the decoder from starting the next block;
// once the decoder is idle and the sample path has drained (SETTLE clocks) the CONFIG is applied (apply_ev, with its fields) and the decoder
// goes on.  The very first CONFIG after a RESET has tag 0, so it is applied at once.
//
// Depth 32 entries: the host never has more blocks outstanding than the descriptor queue holds, so distinct tags are bounded by that;
// a CONFIG that arrives while the queue is full is dropped and `ovf` is set (sticky until RESET).
module cfg_queue #(
    parameter AW     = 5,
    parameter SETTLE = 6
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,
    input  wire        in_ev,
    input  wire [7:0]  in_mode,
    input  wire [31:0] in_rate,
    input  wire [7:0]  in_bits,
    input  wire [7:0]  in_ch,
    input  wire [7:0]  in_flags,
    input  wire [15:0] in_ext,
    input  wire        blk_in,
    input  wire [15:0] blk_done,
    input  wire        dec_busy,
    output wire        due,                  // a CONFIG is waiting for the decoder: do not start another block
    output reg         apply_ev,
    output reg  [7:0]  out_mode,
    output reg  [31:0] out_rate,
    output reg  [7:0]  out_bits,
    output reg  [7:0]  out_ch,
    output reg  [7:0]  out_flags,
    output reg  [15:0] out_ext,
    output reg         ovf
);
    localparam DEPTH = 1 << AW;
    reg [87:0] mem [0:DEPTH-1];
    reg [15:0] tag [0:DEPTH-1];
    reg [AW:0] wp, rp;
    reg [15:0] nblk;
    reg [3:0]  settle;

    wire nonempty = (wp != rp);
    wire [15:0] head_tag = tag[rp[AW-1:0]];
    assign due = nonempty && (head_tag == blk_done);
    // The apply logic uses a registered copy (for 75 MHz timing): the tag read + compare drove the enables of the 88 output bits.
    // `due` itself stays combinational (m5_core's run_ok must stop the next block at once). Safe: an apply needs SETTLE + 1 clocks of
    // due_r and resets settle, so the one stale clock of due_r after rp moves only counts settle to 1.
    reg due_r;

    always @(posedge clk) begin
        if (!rst_n || clear) begin
            wp <= 0; rp <= 0; nblk <= 16'd0; settle <= 4'd0; apply_ev <= 1'b0; ovf <= 1'b0; due_r <= 1'b0;
            out_mode <= 8'd0; out_rate <= 32'd0; out_bits <= 8'd0; out_ch <= 8'd0; out_flags <= 8'd0; out_ext <= 16'd0;
        end else begin
            apply_ev <= 1'b0;
            due_r    <= due;
            if (blk_in) nblk <= nblk + 16'd1;
            if (in_ev) begin
                if ((wp - rp) == DEPTH) ovf <= 1'b1;
                else begin
                    mem[wp[AW-1:0]] <= {in_mode, in_rate, in_bits, in_ch, in_flags, in_ext};
                    tag[wp[AW-1:0]] <= nblk;
                    wp <= wp + 1'b1;
                end
            end
            if (due_r && !dec_busy) begin
                if (settle == SETTLE) begin
                    {out_mode, out_rate, out_bits, out_ch, out_flags, out_ext} <= mem[rp[AW-1:0]];
                    apply_ev <= 1'b1; rp <= rp + 1'b1; settle <= 4'd0;
                end else settle <= settle + 4'd1;
            end else settle <= 4'd0;
        end
    end
endmodule
