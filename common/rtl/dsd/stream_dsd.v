// SPDX-License-Identifier: BSD-3-Clause
// stream_dsd.v   DSD blocks in the player: descriptor queue + compressed-byte FIFO -> dsd_core -> byte FIFO -> dsd_pcm -> words
//
// The counterpart of stream_decoder for a DSD stream (CONFIG flags bit 2; m5_core routes the descriptor queue and the FIFO here
// while that CONFIG is applied). Per BLOCK (24-byte descriptor, gen/wv_stream_gen.c gen_dsd):
//   [0:3] block_index  [4:7] DSD bytes per channel  [8:11] header CRC  [12:15] payload bytes  [20] 0xD5  [21] bit 0 mono
//   [22] mode  [23] multiplier log2 (both informative: the core reads them from the payload itself)
//   optional (32-byte descriptor): [24:27] skip, [28:31] keep = byte window in DSD bytes per channel (keep 0 = to the
//   end of the block): the block is decoded in full (CRC check unchanged) but only those bytes go on to the byte FIFO, so native
//   DSD and the decimator see exactly the window. 24-byte descriptors: the whole block.
// the payload streams from the FIFO into dsd_core (peeked one byte per clock, the FIFO advanced in steps of up to 2 KB), the
// DSD bytes go through a 256-byte FIFO to dsd_pcm and leave as 24-bit PCM words (zero-extended, L, R, ...) whenever the
// playback ring has room (out_space). Then a BLOCK_DONE record: flags 0 ok / 0x01 CRC mismatch / 0x04 undecodable /
// 0x08 bad descriptor (its payload is skipped if the length is known), crc = the computed CRC, frames = DSD bytes per channel.
// pcm_init (with the half-band plan from CONFIG byte 10) restarts the decimator for a new track.
// busy stays high until the last word of the last block has left, so a following CONFIG (gapless) waits for it.
//
// Native DSD (native = CONFIG flags bit 3): the decimator is bypassed. The DSD bytes are packed 4 per channel into 32-bit
// words (first byte in bits 31:24, so bit 31 is the first bit in time), L then R. Blocks need not be multiples of 4 bytes: the
// partial word carries over into the next block. At the end of a track (flush: the next CONFIG is due, or END and no descriptor
// left) a partial word is completed with DSD silence 0x69; busy stays high until that has happened. Same words as gen/wv_stream_gen.c.
//
// Silence descriptor (layout in stream_decoder.v: 24 bytes, [4:7] N, [12:15] 0, [20] 0x51): N DSD bytes per channel of
// the DSD idle pattern 0x69 go into the byte FIFO after the previous block's bytes, as if the core had decoded them (L, R, L, R ...,
// also for mono, like the core's output). So native DSD packs them into words like real DSD (a partial word carries on), and the
// decimator turns them into PCM silence on the normal timeline. BLOCK_DONE: flags 0x20, crc 0, frames N.

module stream_dsd #(
    parameter FIFO_AW = 16
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,
    input  wire        run_ok,
    input  wire        head_valid,
    input  wire [11:0] head_len,
    output wire [10:0] dq_rd_addr,
    input  wire [7:0]  dq_rd_data,
    output reg         dq_release,
    input  wire [FIFO_AW:0] fifo_fill,
    output wire [11:0] fifo_rd_off,
    input  wire [7:0]  fifo_rd_data,
    output reg         fifo_adv_en,
    output reg  [12:0] fifo_adv_n,
    input  wire        pcm_init,
    input  wire [7:0]  pcm_plan,         // (first stage << 4) | number of stages; bit 6: the 1411.2 kHz stage first (DSD256)
    input  wire        native,           // native DSD: 32 DSD bits per channel per word instead of PCM
    input  wire        flush,            // end of the track: complete a partial native word with 0x69
    input  wire [15:0] out_space,
    output reg         out_valid,
    output reg  [31:0] out_data,
    output reg  [31:0] consumed_bytes,
    output reg  [31:0] descs_consumed,
    output reg         bd_valid,
    output reg  [31:0] bd_index,
    output reg  [7:0]  bd_flags,
    output reg  [31:0] bd_crc,
    output reg  [31:0] bd_frames,
    output reg  [15:0] blocks_done,
    output reg  [15:0] blocks_bad,
    output wire        busy,
    output reg  [31:0] work_clks,        // clocks the block decoder was working (not stalled on input or output)
    output reg  [31:0] max_block_clks
);
    localparam Q_IDLE = 3'd0, Q_HDR = 3'd1, Q_CHK = 3'd2, Q_RUN = 3'd3, Q_WAIT = 3'd4, Q_SKIP = 3'd5, Q_BD = 3'd6, Q_SIL = 3'd7;
    reg [2:0]  qs;
    reg [7:0]  hdr [0:31];
    reg [5:0]  ra;
    reg        rv1;
    reg [4:0]  ri1;
    reg        rv2;                                       // descriptor byte used two clocks after the address (dq_d, see stream_decoder.v)
    reg [4:0]  ri2;
    reg [7:0]  dq_d;
    reg        bad;
    reg [11:0] dlen;
    assign dq_rd_addr = {5'd0, ra};

    wire [31:0] h_index = {hdr[3], hdr[2], hdr[1], hdr[0]};
    wire [31:0] h_frames = {hdr[7], hdr[6], hdr[5], hdr[4]};
    wire [31:0] h_crc = {hdr[11], hdr[10], hdr[9], hdr[8]};
    wire [31:0] h_plen = {hdr[15], hdr[14], hdr[13], hdr[12]};
    wire        h_ok = (dlen >= 12'd24) && (hdr[20] == 8'hD5) && (h_frames != 32'd0) && (h_frames <= 32'd1048576) &&
                       (h_plen < 32'd16777216);
    wire        h_sil = (dlen == 12'd24) && (hdr[20] == 8'h51) && (h_plen == 32'd0) && (h_frames != 32'd0) &&
                        (h_frames <= 32'd16777216) && (hdr[21][7:1] == 7'd0);
    wire [5:0]  h_len  = (dlen >= 12'd32) ? 6'd32 : 6'd24;          // descriptor bytes read (32: with the byte window)
    wire [31:0] h_skip = (dlen >= 12'd32) ? {hdr[27], hdr[26], hdr[25], hdr[24]} : 32'd0;
    wire [31:0] h_keep = (dlen >= 12'd32) ? {hdr[31], hdr[30], hdr[29], hdr[28]} : 32'd0;
    reg  [21:0] win_s, win_e;            // byte window (2 bytes per DSD byte per channel: L, R), registered at block start
    reg         win_open;
    reg  [21:0] bcnt;                    // decoded bytes of this block so far
    reg  [25:0] sil_n;                   // silence bytes still to write (2 per DSD byte per channel)

    // ---------------- payload reader: peek the FIFO, hand the bytes to the core through a small skid buffer
    reg  [31:0] prem;                    // payload bytes not yet peeked
    reg  [11:0] ro;                      // bytes peeked since the last advance
    reg         pv1;                     // a peeked byte arrives next clock
    reg  [1:0]  advg;                    // clocks to wait after an advance (fill is stale)
    reg  [7:0]  sk [0:7];
    reg  [3:0]  skw, skr;                // skid write / read pointers (4-bit: full when they differ by 8)
    wire [3:0]  skn = skw - skr;
    wire [31:0] fill32 = {{(31-FIFO_AW){1'b0}}, fifo_fill};
    wire        can_peek = (qs == Q_RUN) && (prem != 32'd0) && ({20'd0, ro} < fill32) && (ro != 12'd4095) && (advg == 2'd0) &&
                           (skn + {3'd0, pv1} < 4'd7) && !fifo_adv_en;
    assign fifo_rd_off = ro;

    // ---------------- DSD byte FIFO (256) between the decoder and the decimator
    // read through a register at the next read position (block RAM on chips without usable LUT RAM, the Gowin GW5A;
    // Vivado / Yosys keep LUT RAM); bf_q = bfm[br] at all times, a write to that entry in the same clock forwarded
    `ifdef GOWIN
    (* syn_ramstyle = "block_ram" *)
    `else
    (* ram_style = "distributed" *)
    `endif
    reg  [7:0]  bfm [0:255];
    reg  [8:0]  bw, br;
    wire [8:0]  bn = bw - br;
    wire        bf_space = (bn < 9'd255);
    wire        p_in_ready;
    wire        p_busy_init, p_out_valid;
    wire [23:0] p_out;
    // native packer
    reg  [31:0] nw_l, nw_r;              // words being filled
    reg  [1:0]  nb;                      // complete byte pairs in them
    reg         nph;                     // 0: next byte is L, 1: R
    reg  [1:0]  npend;                   // words waiting to go out (2: L and R, 1: R)
    reg         npad;                    // completing the last word with 0x69
    wire        n_ready = native && (npend == 2'd0);
    wire        n_part  = (nb != 2'd0) || nph;
    wire        bf_take = (bn != 9'd0) && (native ? n_ready && !npad : p_in_ready);
    wire        n_take  = n_ready && ((bn != 9'd0 && !npad) || npad);
    wire [7:0]  bf_q;
    wire [7:0]  n_byte  = npad ? 8'h69 : bf_q;

    // a RESET (clear) also restarts the decoder and the decimator
    reg  [2:0]  clr_q;
    always @(posedge clk or negedge rst_n) if (!rst_n) clr_q <= 3'd0; else clr_q <= clear ? 3'd7 : {clr_q[1:0], 1'b0};
    wire        sub_rst_n = rst_n & ~clr_q[2];

    // ---------------- block decoder
    wire        c_out_valid;
    wire [7:0]  c_out;
    reg         c_start;
    wire        c_busy, c_in_ready, c_done, c_active;
    wire [1:0]  c_res;
    wire [31:0] c_crc, c_cyc;
    wire        c_in_valid = (skn != 4'd0);
    dsd_core u_core (.clk(clk), .rst_n(sub_rst_n), .start(c_start), .frames_i(h_frames[20:0]), .mono_i(hdr[21][0]), .hdr_crc_i(h_crc),
                     .plen_i(h_plen[23:0]), .busy(c_busy), .in_valid(c_in_valid), .in_data(sk[skr[2:0]]), .in_ready(c_in_ready),
                     .out_valid(c_out_valid), .out_data(c_out), .out_ready(bf_space), .done(c_done), .result(c_res),
                     .mode_o(), .mult_o(), .crc_o(c_crc), .cycles_o(c_cyc), .active(c_active));
    wire        c_take = c_out_valid && bf_space;                          // the core hands a byte over
    wire        c_keep = (bcnt >= win_s) && (win_open || bcnt < win_e);      // ... and it is inside the window
    wire        sil_wr = (qs == Q_SIL) && !c_busy && (sil_n != 26'd0) && bf_space;
    wire        bf_we = (c_take && c_keep) || sil_wr;
    wire [7:0]  bf_wd = sil_wr ? 8'h69 : c_out;
    wire [8:0]  br_n  = clear ? 9'd0 : br + {8'd0, bf_take};          // br after this clock
    reg  [7:0]  bf_r, bf_fwd_d;
    reg         bf_fwd;
    always @(posedge clk) begin
        if (bf_we) bfm[bw[7:0]] <= bf_wd;
        bf_r     <= bfm[br_n[7:0]];
        bf_fwd   <= bf_we && (bw[7:0] == br_n[7:0]);
        bf_fwd_d <= bf_wd;
    end
    assign bf_q = bf_fwd ? bf_fwd_d : bf_r;
`ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && !clear && bn != 9'd0 && bf_q !== bfm[br[7:0]]) begin
        $display("ERROR: stream_dsd: registered bfm read %h != bfm[%0d] %h (t=%0t)", bf_q, br[7:0], bfm[br[7:0]], $time); $finish;
    end
`endif


    // ---------------- decimator, and the words to the playback ring
    reg         ospace_ok;
    wire        p_take = p_out_valid && ospace_ok && !out_valid;
    wire        p_idle;
    dsd_pcm u_pcm (.clk(clk), .rst_n(sub_rst_n), .init(pcm_init), .first_i(pcm_plan[5:4]), .count_i(pcm_plan[2:0]), .pre_i(pcm_plan[6]),
                   .busy_init(p_busy_init), .in_valid((bn != 9'd0) && !native), .in_data(bf_q), .in_ready(p_in_ready),
                   .out_valid(p_out_valid), .out_data(p_out), .out_ready(p_take), .idle(p_idle));

    assign busy = (qs != Q_IDLE) || c_busy || (bn != 9'd0) || !p_idle || p_out_valid || out_valid || p_busy_init ||
                  (npend != 2'd0) || npad || (native && flush && n_part);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            qs <= Q_IDLE; ra <= 6'd0; rv1 <= 1'b0; dq_release <= 1'b0; fifo_adv_en <= 1'b0; fifo_adv_n <= 13'd0;
            rv2 <= 1'b0; ri2 <= 5'd0; dq_d <= 8'd0;
            out_valid <= 1'b0; out_data <= 32'd0; consumed_bytes <= 32'd0; descs_consumed <= 32'd0;
            bd_valid <= 1'b0; bd_index <= 32'd0; bd_flags <= 8'd0; bd_crc <= 32'd0; bd_frames <= 32'd0;
            blocks_done <= 16'd0; blocks_bad <= 16'd0; work_clks <= 32'd0; max_block_clks <= 32'd0;
            prem <= 32'd0; ro <= 12'd0; pv1 <= 1'b0; advg <= 2'd0; skw <= 4'd0; skr <= 4'd0; c_start <= 1'b0;
            bw <= 9'd0; br <= 9'd0; ospace_ok <= 1'b0; bad <= 1'b0; dlen <= 12'd0; sil_n <= 26'd0;
            bcnt <= 22'd0; win_s <= 22'd0; win_e <= 22'd0; win_open <= 1'b1;
            nw_l <= 32'd0; nw_r <= 32'd0; nb <= 2'd0; nph <= 1'b0; npend <= 2'd0; npad <= 1'b0;
        end else if (clear) begin
            qs <= Q_IDLE; ra <= 6'd0; rv1 <= 1'b0; rv2 <= 1'b0; dq_release <= 1'b0; fifo_adv_en <= 1'b0;
            out_valid <= 1'b0; consumed_bytes <= 32'd0; descs_consumed <= 32'd0; bd_valid <= 1'b0;
            blocks_done <= 16'd0; blocks_bad <= 16'd0; work_clks <= 32'd0; max_block_clks <= 32'd0;
            prem <= 32'd0; ro <= 12'd0; pv1 <= 1'b0; advg <= 2'd0; skw <= 4'd0; skr <= 4'd0; c_start <= 1'b0;
            bw <= 9'd0; br <= 9'd0;
            nb <= 2'd0; nph <= 1'b0; npend <= 2'd0; npad <= 1'b0;
        end else begin
            dq_release <= 1'b0; fifo_adv_en <= 1'b0; bd_valid <= 1'b0; c_start <= 1'b0; rv1 <= 1'b0; out_valid <= 1'b0;
            rv2 <= rv1; ri2 <= ri1; dq_d <= dq_rd_data;
            ospace_ok <= (out_space >= 16'd8);
            if (c_active) work_clks <= work_clks + 32'd1;      // decoding, not waiting for input or for room
            if (advg != 2'd0) advg <= advg - 2'd1;
            // payload peeks
            pv1 <= can_peek;
            if (can_peek) begin ro <= ro + 12'd1; prem <= prem - 32'd1; end
            if (pv1) begin sk[skw[2:0]] <= fifo_rd_data; end
            skw <= skw + {3'd0, pv1};
            skr <= skr + {3'd0, (c_in_valid && c_in_ready)};
            // byte FIFO
            bw <= bw + {8'd0, ((c_take && c_keep) || sil_wr)};
            if (c_take) bcnt <= bcnt + 22'd1;
            if (sil_wr) sil_n <= sil_n - 26'd1;
            br <= br + {8'd0, bf_take};
            // words out
            if (p_take) begin out_valid <= 1'b1; out_data <= {8'd0, p_out}; end
            // native: pack bytes, then send L and R (one word per two clocks, when the ring has room)
            if (n_take) begin
                if (!nph) nw_l <= {nw_l[23:0], n_byte};
                else begin
                    nw_r <= {nw_r[23:0], n_byte}; nb <= nb + 2'd1;
                    if (nb == 2'd3) begin npend <= 2'd2; npad <= 1'b0; end
                end
                nph <= ~nph;
            end
            if (npend != 2'd0 && ospace_ok && !out_valid) begin
                out_valid <= 1'b1; out_data <= (npend == 2'd2) ? nw_l : nw_r; npend <= npend - 2'd1;
            end
            if (native && flush && n_part && !npad && qs == Q_IDLE && !c_busy && bn == 9'd0 && npend == 2'd0) npad <= 1'b1;

            case (qs)
            Q_IDLE: if (run_ok && head_valid) begin dlen <= head_len; ra <= 6'd0; qs <= Q_HDR; end
            Q_HDR: begin                         // read the 24-byte descriptor (1 byte per clock, used 2 clocks after the address)
                if (ra < h_len) begin ra <= ra + 6'd1; rv1 <= 1'b1; ri1 <= ra[4:0]; end
                if (rv2) hdr[ri2] <= dq_d;
                if (ra == h_len && !rv1 && !rv2) qs <= Q_CHK;
            end
            Q_CHK: begin
                dq_release <= 1'b1; descs_consumed <= descs_consumed + 32'd1;
                // a DSD descriptor is 24 or 32 bytes: any other length is not one, so its payload length field means nothing and
                // nothing is skipped (fault test f_dsd: a 50-byte descriptor's random field would make the skip eat the rest
                // of the stream)
                if (dlen != 12'd24 && dlen != 12'd32) begin bad <= 1'b1; prem <= 32'd0; qs <= Q_BD; end
                else if (h_sil) begin bad <= 1'b0; prem <= 32'd0; sil_n <= {h_frames[24:0], 1'b0}; qs <= Q_SIL; end
                else if (!h_ok) begin bad <= 1'b1; prem <= h_plen; ro <= 12'd0; qs <= Q_SKIP; end
                else begin
                    bad <= 1'b0; prem <= h_plen; ro <= 12'd0; c_start <= 1'b1; qs <= Q_RUN;
                    bcnt <= 22'd0; win_s <= {h_skip[20:0], 1'b0}; win_e <= {h_skip[20:0] + h_keep[20:0], 1'b0}; win_open <= (h_keep == 32'd0);
                end
            end
            Q_RUN: begin                         // the core takes the payload; advance the FIFO behind it
                if (!pv1 && !can_peek && ro != 12'd0 && (ro >= 12'd2048 || prem == 32'd0) && !fifo_adv_en && advg == 2'd0) begin
                    fifo_adv_en <= 1'b1; fifo_adv_n <= {1'b0, ro}; consumed_bytes <= consumed_bytes + {20'd0, ro};
                    ro <= 12'd0; advg <= 2'd2;
                end
                if (c_done) qs <= Q_WAIT;
            end
            Q_WAIT: begin                        // core finished: its last bytes may still be in flight to the FIFO
                if (c_cyc > max_block_clks) max_block_clks <= c_cyc;
                bd_flags <= (c_res == 2'd0) ? 8'h00 : (c_res == 2'd1) ? 8'h01 : 8'h04;
                bd_crc <= c_crc;
                if (ro != 12'd0 && !fifo_adv_en && advg == 2'd0) begin
                    fifo_adv_en <= 1'b1; fifo_adv_n <= {1'b0, ro}; consumed_bytes <= consumed_bytes + {20'd0, ro}; ro <= 12'd0; advg <= 2'd2;
                end else if (ro == 12'd0 && !fifo_adv_en) qs <= Q_BD;
            end
            Q_SKIP: begin                        // bad descriptor with a known payload length: discard the payload
                if (prem == 32'd0) qs <= Q_BD;
                else if (!fifo_adv_en && advg == 2'd0 && fill32 != 32'd0) begin
                    fifo_adv_en <= 1'b1;
                    fifo_adv_n <= (prem < fill32 ? (prem < 32'd4096 ? prem[12:0] : 13'd4096) : (fill32 < 32'd4096 ? fill32[12:0] : 13'd4096));
                    consumed_bytes <= consumed_bytes + (prem < fill32 ? (prem < 32'd4096 ? prem : 32'd4096) : (fill32 < 32'd4096 ? fill32 : 32'd4096));
                    prem <= prem - (prem < fill32 ? (prem < 32'd4096 ? prem : 32'd4096) : (fill32 < 32'd4096 ? fill32 : 32'd4096));
                    advg <= 2'd2;
                end
            end
            Q_BD: begin
                bd_valid <= 1'b1; bd_index <= h_index;
                if (bad) begin bd_flags <= 8'h08; bd_crc <= 32'd0; bd_frames <= 32'd0; end
                else bd_frames <= h_frames;
                blocks_done <= blocks_done + 16'd1;
                if (bad || bd_flags != 8'h00) blocks_bad <= blocks_bad + 16'd1;
                qs <= Q_IDLE;
            end
            Q_SIL: if (sil_n == 26'd0 && !sil_wr) begin    // silence written to the byte FIFO (it drains like decoded bytes)
                bd_valid <= 1'b1; bd_index <= h_index; bd_flags <= 8'h20; bd_crc <= 32'd0; bd_frames <= h_frames;
                blocks_done <= blocks_done + 16'd1;
                qs <= Q_IDLE;
            end
            default: qs <= Q_IDLE;
            endcase
        end
    end
`ifdef FORMAL
    // the formal specification: common/formal/stream_dsd.sby
    `include "stream_dsd_fv.vh"
`endif
endmodule
