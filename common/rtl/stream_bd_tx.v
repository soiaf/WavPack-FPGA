// SPDX-License-Identifier: BSD-3-Clause
// stream_bd_tx.v -- queues BLOCK_DONE records from the decoder and sends them as frames (type 0x82).
//
// Frame: A5 82 seq_lo seq_hi 10 00 <16 payload bytes> crc_lo crc_hi   (24 bytes)
// Payload (little endian): [0:3] block_index, [4:7] flags (bits 7:0 used: 0 CRC mismatch, 1 core error,
//          2 muted, 3 bad descriptor, 4 hang), [8:11] crc (the CRC the hardware computed), [12:15] frames.
// EXT = 1 (M5): 32-byte payload, A5 82 seq_lo seq_hi 20 00 <32> crc (40 bytes), adding the decoder diagnostics
//          [16:19] header CRC (raw CRC-32 of the descriptor bytes the decoder loaded), [20:23] mute position (frame of the block
//          where the decoder muted, FFFFFFFF = not muted), [24:27] the sample value that caused the mute, [28:31] CRC-32 of the
//          compressed bytes copied into the decoder core for the block's first chunk (its first min(payload, 4096) bytes).
// seq counts BD frames since the last RESET.  No retransmission; an 8-deep queue absorbs bursts and
// `overflow` (sticky) reports a lost record.
module stream_bd_tx #(
    parameter EXT = 0
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,
    input  wire        bd_valid,
    input  wire [31:0] bd_index,
    input  wire [7:0]  bd_flags,
    input  wire [31:0] bd_crc,
    input  wire [31:0] bd_frames,
    input  wire [127:0] bd_ext,      // EXT: {first-chunk copy CRC, mute value, mute position, header CRC}
    input  wire        go,
    output wire        want,
    output wire        sending,
    output reg  [7:0]  tx_data,
    output reg         tx_send,
    input  wire        tx_busy,
    output reg         overflow
);
    function [15:0] crc16_byte;
        input [15:0] c; input [7:0] d; reg [15:0] x; integer i;
        begin
            x = c ^ {d, 8'h00};
            for (i = 0; i < 8; i = i + 1) x = x[15] ? ((x << 1) ^ 16'h1021) : (x << 1);
            crc16_byte = x;
        end
    endfunction

    localparam PL = EXT ? 32 : 16;          // payload bytes
    localparam QW = EXT ? 256 : 128;
    reg [QW-1:0] q [0:7];
    reg [3:0]   wp, rp;
    wire        nonempty = (wp != rp);
    reg         active;
    reg [5:0]   idx;
    reg [15:0]  crc, seq, sq;
    reg [QW-1:0] snap;
    assign want    = nonempty && !active;
    assign sending = active;

    // payload shifted out of snap a byte at a time (as stream_status_tx: no variable part-select)
    reg [7:0] cur;
    always @* begin
        if (idx == 6'd0)       cur = 8'hA5;
        else if (idx == 6'd1)  cur = 8'h82;
        else if (idx == 6'd2)  cur = sq[7:0];
        else if (idx == 6'd3)  cur = sq[15:8];
        else if (idx == 6'd4)  cur = PL;
        else if (idx == 6'd5)  cur = 8'd0;
        else if (idx < 6 + PL)  cur = snap[7:0];
        else if (idx == 6 + PL) cur = crc[7:0];
        else                   cur = crc[15:8];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wp <= 0; rp <= 0; active <= 1'b0; idx <= 0; crc <= 16'hFFFF; seq <= 0; sq <= 0; snap <= 0;
            tx_data <= 0; tx_send <= 1'b0; overflow <= 1'b0;
        end else begin
            tx_send <= 1'b0;
            // A RESET never cuts a frame in half: a frame already started is completed.
            if (clear) begin
                wp <= 0; rp <= 0; seq <= 0;
            end else begin
                if (bd_valid) begin
                    if ((wp - rp) == 4'd8) overflow <= 1'b1;
                    else begin q[wp[2:0]] <= EXT ? {bd_ext, bd_frames, bd_crc, 24'd0, bd_flags, bd_index} : {bd_frames, bd_crc, 24'd0, bd_flags, bd_index}; wp <= wp + 1'b1; end
                end
                if (!active && nonempty && go) begin
                    snap <= q[rp[2:0]]; rp <= rp + 1'b1; sq <= seq; seq <= seq + 1'b1;
                    active <= 1'b1; idx <= 0; crc <= 16'hFFFF;
                end
                if (active && !tx_busy && !tx_send) begin
                    tx_data <= cur; tx_send <= 1'b1;
                    if (idx >= 6'd1 && idx <= 5 + PL) crc <= crc16_byte(crc, cur);
                    if (idx >= 6'd6 && idx <= 5 + PL) snap <= {8'd0, snap[QW-1:8]};
                    if (idx == 7 + PL) active <= 1'b0; else idx <= idx + 1'b1;
                end
            end
        end
    end
endmodule
