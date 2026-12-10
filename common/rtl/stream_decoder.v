// SPDX-License-Identifier: BSD-3-Clause
// stream_decoder.v
//
// Milestone M3: the streaming sequencer around the (unchanged) fusion core
// gw_decorr_fusion_general3.  It takes over the job the PC does in the
// current UART-wrapper flow:
//
//   per BLOCK descriptor  : load the header registers and the stage
//                           configuration (once), then run the block in
//                           chunks of `chunk_frames` frames
//   per chunk             : copy up to 4096 compressed bytes (a PEEK of the
//                           data FIFO) into the core's byte window, start
//                           the core, wait for it, move the post-processed
//                           output words to the output port, copy every
//                           stage's result state (weights, sample history)
//                           back into the stage inputs, remember the entropy
//                           state / CRC / bit position, and ADVANCE the
//                           FIFO by the number of bytes the core consumed
//   chunk retry: when the core reads past a window that was cut
//                           at 4096 bytes (bit-reader error, codes 2 / 3, and
//                           more payload follows), the chunk's results are
//                           dropped (nothing was output, no state latched, the
//                           FIFO not advanced) and the same chunk is decoded
//                           again with half the frames, down to 64; the next
//                           chunk goes back to the descriptor's size. Such a
//                           block reports flag 0x40 in BLOCK_DONE (information,
//                           not an error). An error with the whole rest of the
//                           payload in the window is real damage.
//   at the end of a block : discard the unused tail of the block's payload,
//                           check the running CRC against the one in the
//                           descriptor and report a BLOCK_DONE record.
//
// State completeness (design doc section 4): everything the next call
// needs is either (a) kept inside the core and copied result->stage here
// (per-stage weight_A/B and samples_A/B), or (b) kept in registers here
// (medians, holding bits, zeros_acc, error_limit, slow_level, bitrate_acc,
// CRC, bit offset, shift register value).  Per-block constants (term and
// delta of each stage, bitrate_delta, flags, clamp bounds ...) never change
// within a block.  The core's mute behaviour is mirrored: once a chunk is
// muted, the rest of the block is output as zeros without decoding.
//
// Descriptor layout (BLOCK frame payload, little endian):
//   [0:3] block_index  [4:7] total_frames  [8:11] expected_crc
//   [12:15] payload_bytes  [16:17] chunk_frames (last chunk = remainder)
//   [18:20] skip_frames, [21:23] keep_frames (frame window; both 0 = the whole block): the block is decoded in full
//           (the CRC check covers it all) but only frames skip .. skip+keep-1 are output (keep 0 = to the end of the block).
//           For sample-accurate seek and for tracks that start or end inside a block (cue sheets). BLOCK_DONE is unchanged.
//   [24:119]  the 96 bytes [3:98] of the UART-wrapper request header
//             (wrapper offset k is at descriptor offset k+21; the
//             sample_count and compressed_byte_count fields are ignored)
//   [120:]    num_terms x 80 bytes of stage configuration (same as wrapper)
// "frames" are WavPack's sample_count unit (the wire sample_count is
// frames for mono, 2*frames for stereo).
//
// Silence descriptor (the same 24-byte layout is read by stream_dsd.v):
//   [0:3] index (informational, reported back)  [4:7] N = frames of silence (1 .. 2^24)
//   [8:11] 0  [12:15] payload_bytes = 0  [16:19] 0  [20] 0x51 (marker)  [21] bit 0: mono  [22:23] 0
// exactly 24 bytes, no DATA. It plays N frames of zero samples (N words mono, 2N stereo) through the normal output port, in its
// place in the stream (it is a BLOCK frame, so gapless CONFIG tags count it like a block), and reports BLOCK_DONE with
// flags 0x20, crc 0, frames N. A 24-byte descriptor that is not a valid silence descriptor is a bad descriptor (flags 0x08).
//
// Correction extension (hybrid lossless): descriptor byte 91 bit 6 = 32 more bytes after
// the term data (offset 120 + 80 x terms): +0 flags (bit 0 CROSS_DECORR, bit 1 HYBRID_SHAPE, bit 2 NEW_SHAPING), +4 the block's
// correction bytes (FIFO 2), +8 / +12 shaping error[0] / [1], +16 / +20 acc[0] / [1], +24 / +28 delta[0] / [1]. Such a block takes
// its correction bitstream from FIFO 2 (fifo2_*: a second window, copied side by side with the first, consumption measured per
// chunk); the shaping state and the second bit position loop back like the entropy state; a chunk is retried when it overruns
// either cut window (error codes 2 / 3 main, 6 correction); BLOCK_DONE flag 0x80. A block without it never touches FIFO 2.
// data2_crc: raw CRC-32 of every FIFO 2 byte the decoder took, in order: the core's reader CRCs the bytes it consumes (latched
// for good chunks only), S_SKIP2R the skipped rest of each block (the bitstream's unread tail, or a damaged block's remainder).
//
// Output: one 32-bit word per cycle on out_valid/out_data, in the order of
// the core's output memory (stereo L,R,L,R...; mono one word per frame;
// false-stereo already expanded to two words per frame).  A chunk is only
// started when `out_space` (free words) can hold all of it.

module stream_decoder #(
    parameter FIFO_AW = 16
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,
    input  wire        ld,
    input  wire [31:0] ld_consumed,
    input  wire [31:0] ld_descs,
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
    input  wire [FIFO_AW:0] fifo2_fill,
    output wire [11:0] fifo2_rd_off,
    input  wire [7:0]  fifo2_rd_data,
    output reg         fifo2_adv_en,
    output reg  [12:0] fifo2_adv_n,
    input  wire [31:0] ld_consumed2,
    output reg  [31:0] consumed2,
    output reg  [31:0] data2_crc,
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
    output reg  [127:0] bd_ext,      // diagnostics: {first-chunk copy CRC, mute value, mute position in the block (FFFFFFFF = none), header CRC}
    output reg  [15:0] blocks_done,
    output reg  [15:0] blocks_bad,
    output reg         chunk_ev,
    output reg  [12:0] chunk_bytes,
    output wire        busy,
    output wire [4:0]  dbg_state,
    output reg  [31:0] max_chunk_clks,
    output reg  [31:0] work_clks
);
    localparam MAXB = 4096;
    localparam PAD  = 256;

    // ------------------------------------------------------------------
    // states
    // ------------------------------------------------------------------
    localparam S_IDLE  = 5'd0,  S_LH    = 5'd1,  S_LS    = 5'd2,  S_BINIT = 5'd3,
               S_CWAIT = 5'd4,  S_COPY  = 5'd5,  S_START = 5'd6,  S_WB    = 5'd7,
               S_RUN   = 5'd8,  S_CAP   = 5'd9,  S_OUT   = 5'd10, S_CPA    = 5'd11,
               S_CPB   = 5'd12, S_CPC   = 5'd13, S_ADV   = 5'd14, S_SKIP  = 5'd15,
               S_BDONE = 5'd16, S_BAD   = 5'd17, S_HANG  = 5'd18, S_CAPW = 5'd19, S_PAD = 5'd20, S_RST = 5'd21,
               S_SIL0  = 5'd22, S_SIL   = 5'd23, S_SKIP2 = 5'd24, S_SKIP2R = 5'd25;
    reg [4:0] st;
    assign dbg_state = st;
`ifdef DEC_DEBUG
    // DEC_DEBUG builds: BLOCK_DONE carries hashes of the decoder's inputs instead of the result
    // (crc = hash of the block's first chunk, frames = FIFO advances after chunks 0 and 1).
    reg [31:0] dbg_dh, dbg_fh;
    reg        dbg_first;
    reg [1:0]  dbg_nadv;
`endif
    assign busy = (st != S_IDLE);

    // ------------------------------------------------------------------
    // descriptor header
    // ------------------------------------------------------------------
    reg [7:0] hdr [0:127];
    reg [7:0] ext [0:31];        // the correction extension
    // diagnostics: CRC-32 of the descriptor bytes as loaded (S_LH / S_LS), and where / on what value the block muted
    reg [31:0] hcrc, mpos_r, mval_r, ccrc;   // ccrc: CRC-32 of the bytes copied into the core for the block's first chunk
    reg        cfirst;
`ifdef RETRY_DEBUG
    reg [31:0] dbg_cc; integer dbg_nx;
`endif
    function [31:0] crc32_b8; input [31:0] c; input [7:0] d; reg [31:0] x; integer k;
        begin x = c ^ {24'd0, d}; for (k = 0; k < 8; k = k + 1) x = x[0] ? ((x >> 1) ^ 32'hEDB88320) : (x >> 1); crc32_b8 = x; end
    endfunction
    `define H32(o) {hdr[(o)+3], hdr[(o)+2], hdr[(o)+1], hdr[(o)]}
    `define E32(o) {ext[(o)+3], ext[(o)+2], ext[(o)+1], ext[(o)]}

    wire [31:0] d_block_index   = `H32(0);
    wire [31:0] d_total_frames  = `H32(4);
    wire [31:0] d_expected_crc  = `H32(8);
    wire [31:0] d_payload_bytes = `H32(12);
    wire [15:0] d_chunk_frames  = {hdr[17], hdr[16]};
    wire        d_mono       = hdr[24][0];
    wire        d_hybrid     = hdr[24][3];
    wire        d_hbr        = hdr[24][4];
    wire        d_hbal       = hdr[24][5];
    wire        d_joint      = hdr[24][6];
    wire        d_fstereo    = hdr[24][7];
    wire [4:0]  d_nterms     = hdr[88][4:0];
    wire [4:0]  d_shift      = hdr[91][4:0];
    wire        d_int32pv    = hdr[91][5];
    wire        d_float      = hdr[91][7];
    wire        d_wvc        = hdr[91][6];
    wire [31:0] d_len2       = d_wvc ? `E32(4) : 32'd0;
    wire [11:0] ls_tend      = 12'd120 + {1'b0, d_nterms, 6'd0} + {3'd0, d_nterms, 4'd0};   // end of the term data
    wire [11:0] ls_lim       = ls_tend + (d_wvc ? 12'd32 : 12'd0);                          // end of the descriptor
    wire [23:0] d_skip       = {hdr[20], hdr[19], hdr[18]};
    wire [23:0] d_keep       = {hdr[23], hdr[22], hdr[21]};
    reg  [25:0] win_s, win_e;   // output window in words (frames x words per frame), registered at S_BINIT
    reg         win_open;       // keep = 0: no end
    reg  [25:0] blk_w;          // words of this block produced by the core so far (output or not)
    // silence descriptor (see the header)
    reg  [32:0] sil_w;          // silence words still to send
    reg  [5:0]  sil_b;          // words left in the current burst
    reg  [2:0]  sil_gap;        // clocks to wait after a burst (out_space follows the writes with a few clocks' delay)
    // dq_release reaches the queue a clock later and its head moves the clock after that: S_IDLE must not look at head_valid
    // until then (it would take the same bad descriptor twice and release the next one as well)
    reg         rel_d;

    // ------------------------------------------------------------------
    // loop-back state
    // ------------------------------------------------------------------
    reg [31:0] c0m0, c0m1, c0m2, c1m0, c1m1, c1m2, zacc;
    reg [31:0] c0el, c1el, c0sl, c1sl, bacc0, bacc1;
    reg        hold1, hold0;
    reg [31:0] crc_r;
    reg [3:0]  sbo;
    reg [15:0] ssr;
    // correction bitstream / noise shaping
    reg [3:0]  sbo2;
    reg [15:0] ssr2;
    reg [31:0] off2, skip_rem2;
    reg [12:0] wl2, endb2, ci2;
    reg        cv2, cv2s;
    reg [12:0] sk2_n;
    reg [11:0] cidx2;
    reg        cap_win2;
    reg [31:0] sh_e0, sh_e1, sh_a0, sh_a1;
    assign fifo2_rd_off = ci2[11:0];

    reg [31:0] frames_done;
    reg [31:0] off;
    // Circular input windows: the window starts at rbase (rbase2) in the core's byte buffer, and its first have (have2)
    // bytes are already there, left by the previous chunk of the block; S_COPY copies only the rest. A chunk that is decoded again
    // (window retry) copies nothing. The core sees an ordinary 4096-byte window (offsets from its start), so its decoding,
    // its window-overrun errors and the bytes-consumed count do not depend on the ring. A new block starts empty.
    reg [11:0] rbase, rbase2;
    reg [12:0] have, have2;
    reg        muted_blk, err_blk, hang_blk;
    reg [31:0] n_fr;
    reg [12:0] wl;
    reg [12:0] vbc;
    reg [12:0] padn;
    reg [12:0] wcount;
    reg [13:0] ocount;
    reg        last_chunk;
    reg [31:0] bidx_r;
    // chunk retry
    reg [15:0] cf_blk;          // the descriptor's chunk size, clamped to the core's 4096-word output memory (S_BINIT)
    reg [15:0] cf_cur;          // this chunk's size: cf_blk, halved by retries
    reg        cap_win;         // this chunk's window was cut at 4096 bytes (more payload follows)
    reg        retry_r;         // S_CAPW: the chunk ran past its cut window and can be retried smaller
    reg        retried_blk;     // a chunk of this block was retried (BLOCK_DONE flag 0x40)

    // remain_fr is registered (for 75 MHz timing): the plan below is a second stage, valid with pad_plan_r (S_CWAIT's third clock)
    reg  [31:0] remain_fr;
    always @(posedge clk) remain_fr <= d_total_frames - frames_done;
    wire [31:0] n_plan    = (remain_fr > {16'd0, cf_cur}) ? {16'd0, cf_cur} : remain_fr;
    wire [31:0] w_plan    = d_mono ? n_plan : {n_plan[30:0], 1'b0};
    wire [31:0] o_plan    = d_fstereo ? {w_plan[30:0], 1'b0} : w_plan;
    wire [31:0] pay_rem   = d_payload_bytes - off;
    wire [31:0] wl_plan   = (pay_rem > MAXB) ? MAXB : pay_rem;
    wire        at_end    = (wl_plan == pay_rem);
    wire [12:0] pad_plan  = at_end ? (((13'd4096 - wl_plan[12:0]) > PAD) ? PAD : (13'd4096 - wl_plan[12:0])) : 13'd0;
    wire [31:0] pay_rem2  = d_len2 - off2;
    wire [31:0] wl2_plan  = (pay_rem2 > MAXB) ? MAXB : pay_rem2;
    wire        plan_ok   = (n_plan != 32'd0) && (w_plan <= 32'd4096) && (o_plan <= 32'd4096) &&
                            (cf_cur != 16'd0);

    // The chunk plan is registered (for 75 MHz timing): the plan arithmetic, the space / fill compares and the fan-out of the
    // S_CWAIT decision were one path. Its inputs (descriptor, frames_done, off) do not change while the decoder is in S_CWAIT, and S_CWAIT
    // acts only from its third clock (cw_ready), when the registers hold this chunk's plan. pad_plan is a second stage: it is computed
    // from the registered wl_plan / at_end.
    reg [31:0] n_plan_r, w_plan_r, o_plan_r, wl_plan_r, pay_rem_r;
    reg [12:0] pad_plan_r;
    reg        plan_ok_r, last_plan_r, cw_ready, cw_ready1, at_end_r;
    reg [31:0] wl2_plan_r, pay_rem2_r;
    reg        at_end2_r;
    always @(posedge clk) begin
        n_plan_r    <= n_plan;
        w_plan_r    <= w_plan;
        o_plan_r    <= o_plan;
        wl_plan_r   <= wl_plan;
        pay_rem_r   <= pay_rem;
        at_end_r    <= at_end;
        wl2_plan_r  <= wl2_plan;
        pay_rem2_r  <= pay_rem2;
        at_end2_r   <= (wl2_plan == pay_rem2);
        pad_plan_r  <= at_end_r ? (((13'd4096 - wl_plan_r[12:0]) > PAD) ? PAD : (13'd4096 - wl_plan_r[12:0])) : 13'd0;
        plan_ok_r   <= plan_ok;
        last_plan_r <= (n_plan == remain_fr);
        cw_ready1   <= (st == S_CWAIT);
        cw_ready    <= cw_ready1 && (st == S_CWAIT);
    end

    // ------------------------------------------------------------------
    // fusion core
    // ------------------------------------------------------------------
    reg         core_rst_n;
    reg         dec_start;
    reg         buf_wr_en;
    reg  [11:0] buf_wr_addr;
    reg  [7:0]  buf_wr_data;
    reg         cfg_wr_en;
    reg  [3:0]  cfg_wr_stage;
    reg  [4:0]  cfg_wr_field;
    reg  [31:0] cfg_wr_data;
    reg  [3:0]  cfg_rd_stage;
    reg  [4:0]  cfg_rd_field;
    wire signed [31:0] cfg_rd_data;
    reg         stage_commit;       // the term pipeline writes its stage state back after a good chunk
    wire        commit_busy;
    reg  [11:0] out_rd_addr;
    wire signed [31:0] out_rd_data;

    wire dec_done, dec_busy, dec_error;
`ifndef SYNTHESIS
    // Simulation-only fault injection: +fault_hang=N makes the core look as if it never
    // started on the first chunk of the N-th descriptor (0 = the first; silence and bad descriptors count), so the start
    // watchdog (S_WB -> S_HANG) resets it; the test checks that block's report and that the blocks after it decode exactly.
    integer flt_hang_n = -1, flt_desc = 0;
    reg     flt_first = 1'b0, flt_hang = 1'b0;
    initial if (!$value$plusargs("fault_hang=%d", flt_hang_n)) flt_hang_n = -1;
    wire dec_busy_v = dec_busy && !flt_hang;
`else
    wire dec_busy_v = dec_busy;
`endif
    wire [2:0] dec_error_code;
    reg         buf2_wr_en;
    reg  [11:0] buf2_wr_addr;
    reg  [7:0]  buf2_wr_data;
    wire [12:0] o_end2_byte;
    wire [3:0]  o_end2_bo;
    wire [15:0] o_end2_sr;
    wire [31:0] o_crc2, o_se0, o_se1, o_sa0, o_sa1;
    wire [31:0] o_c0m0, o_c0m1, o_c0m2, o_c1m0, o_c1m1, o_c1m2, o_zacc;
    wire [31:0] o_c0el, o_c1el, o_c0sl, o_c1sl, o_bacc0, o_bacc1;
    wire        o_h1, o_h0;
    wire [12:0] o_end_byte;
    wire [3:0]  o_end_bo;
    wire [15:0] o_end_sr;
    wire signed [31:0] o_crc;
    wire        o_muted;
    wire [15:0] o_mutepos;
    wire [31:0] o_muteval;

    // Core reset through a global buffer (for 75 MHz timing): core_rst_n reaches the asynchronous clear of thousands of flip-flops,
    // and in fabric routing that net set Fmax. core_rst_q is the active-high reset one clock later; with RST_BUFG (Edge A7 builds) it drives
    // a BUFG, and the core's rst_n = ~BUFG output, so after synthesis the clear pins hang directly on the global net (no inverter).
    reg  core_rst_q;
    wire core_rst_g;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) core_rst_q <= 1'b0;
        else        core_rst_q <= ~core_rst_n;
`ifdef RST_BUFG
    BUFG u_core_rst_bufg (.I(core_rst_q), .O(core_rst_g));
`else
    assign core_rst_g = core_rst_q;
`endif

`ifndef OLD_DECORR
    // the decorrelation term pipeline (the default 
    // OLD_DECORR: the old core with the nine decorrelation cores)
`ifdef PIPE_PPB
    gw_decorr_pipe #(.MAX_BYTES(4096), .MAX_SAMPLES(4096), .PP_STREAM(0)) u_core (      // gw_postproc after the pipeline
`else
    gw_decorr_pipe #(.MAX_BYTES(4096), .MAX_SAMPLES(4096)) u_core (
`endif
        .stage_commit(stage_commit), .commit_busy(commit_busy),
`else
    assign commit_busy = 1'b0;
    gw_decorr_fusion_general3 #(.MAX_BYTES(4096), .MAX_SAMPLES(4096), .SAMPLE_MEM(1)) u_core (
`endif
        .clk(clk), .rst_n(~core_rst_g),
        .buf_wr_en(buf_wr_en), .buf_wr_addr(buf_wr_addr), .buf_wr_data(buf_wr_data),
        .start(dec_start), .sample_count(wcount), .mono(d_mono),
        .hybrid_flag(d_hybrid), .hybrid_bitrate(d_hbr), .hybrid_balance(d_hbal),
        .start_byte_addr(12'd0), .ring_base(rbase), .ring2_base(rbase2),
        .start_bit_offset(sbo), .start_sr_value(ssr),
        .valid_byte_count(vbc),
        .buf2_wr_en(buf2_wr_en), .buf2_wr_addr(buf2_wr_addr), .buf2_wr_data(buf2_wr_data),
        .wvc_mode(d_wvc), .wvc_rd(d_wvc && (d_len2 != 32'd0)),
        .cross_decorr(ext[0][0]), .shape_en(ext[0][1]), .new_shape(ext[0][2]),
        .start2_bit_offset(sbo2), .start2_sr_value(ssr2), .valid2_byte_count(wl2), .crc2_in(data2_crc),
        .end2_byte_addr(o_end2_byte), .end2_bit_offset(o_end2_bo), .end2_sr_value(o_end2_sr), .crc2_out(o_crc2),
        .shape_delta0(`E32(24)), .shape_delta1(`E32(28)),
        .shape_err_in0(sh_e0), .shape_err_in1(sh_e1), .shape_acc_in0(sh_a0), .shape_acc_in1(sh_a1),
        .shape_err_out0(o_se0), .shape_err_out1(o_se1), .shape_acc_out0(o_sa0), .shape_acc_out1(o_sa1),
        .c0_median0_in(c0m0), .c0_median1_in(c0m1), .c0_median2_in(c0m2),
        .c1_median0_in(c1m0), .c1_median1_in(c1m1), .c1_median2_in(c1m2),
        .holding_one_in(hold1), .holding_zero_in(hold0), .zeros_acc_in(zacc),
        .c0_error_limit_in(c0el), .c1_error_limit_in(c1el),
        .c0_slow_level_in(c0sl), .c1_slow_level_in(c1sl),
        .bitrate_delta0_in(`H32(72)), .bitrate_delta1_in(`H32(76)),
        .bitrate_acc0_in(bacc0), .bitrate_acc1_in(bacc1),
        .c0_median0_out(o_c0m0), .c0_median1_out(o_c0m1), .c0_median2_out(o_c0m2),
        .c1_median0_out(o_c1m0), .c1_median1_out(o_c1m1), .c1_median2_out(o_c1m2),
        .holding_one_out(o_h1), .holding_zero_out(o_h0), .zeros_acc_out(o_zacc),
        .c0_error_limit_out(o_c0el), .c1_error_limit_out(o_c1el),
        .c0_slow_level_out(o_c0sl), .c1_slow_level_out(o_c1sl),
        .bitrate_acc0_out(o_bacc0), .bitrate_acc1_out(o_bacc1),
        .num_terms(d_nterms),
        .cfg_wr_en(cfg_wr_en), .cfg_wr_stage(cfg_wr_stage), .cfg_wr_field(cfg_wr_field), .cfg_wr_data(cfg_wr_data),
        .cfg_rd_stage(cfg_rd_stage), .cfg_rd_field(cfg_rd_field), .cfg_rd_data(cfg_rd_data),
        .done(dec_done), .busy(dec_busy), .error(dec_error), .error_code(dec_error_code),
        .debug_dc_state(), .debug_copy_addr(), .debug_hostbus_rd_valid(), .debug_hostbus_rd_req(),
        .end_byte_addr(o_end_byte), .end_bit_offset(o_end_bo), .end_sr_value(o_end_sr),
        .out_rd_addr(out_rd_addr), .out_rd_data(out_rd_data),
        .dbg_final_rd_en(1'b0), .dbg_final_rd_addr(12'd0), .dbg_final_rd_data(), .dbg_final_wr_count(),
        .joint_stereo(d_joint), .false_stereo(d_fstereo), .shift(d_shift),
        .float_mode(d_float), .float_shift_amount(hdr[116]),
        .int32_per_value_mode(d_int32pv),
        .int32_zeros(hdr[117]), .int32_ones(hdr[118]), .int32_dups(hdr[119]),
        .mute_limit(`H32(92)),
        .min_value(`H32(96)), .max_value(`H32(100)), .min_shifted(`H32(104)), .max_shifted(`H32(108)),
        .crc_in(crc_r), .crc_out(o_crc), .muted(o_muted), .mute_position(o_mutepos), .mute_value(o_muteval),
        .sample_mem_oor(),
        .sdram_phys_req(), .sdram_phys_wr_en(), .sdram_phys_addr(), .sdram_phys_wr_data(),
        .sdram_phys_wr_mask(), .sdram_phys_ready(1'b0), .sdram_phys_rd_valid(1'b0), .sdram_phys_rd_data(16'd0)
    );

`ifdef RETRY_DEBUG
    // first clock (per decode run) at which a key register of the entropy decoder / bit reader holds X
    reg dbg_seen; integer dbg_run;
    `define E u_core.u_entropy
    `define B u_core.u_entropy.u_bitreader
    wire dbg_x = (^{`E.c0_median[0], `E.c0_median[1], `E.c0_median[2], `E.c1_median[0], `E.c1_median[1], `E.c1_median[2], `E.zeros_acc,
                    `E.holding_one, `E.holding_zero, `E.c0_error_limit, `E.c1_error_limit, `E.c0_slow_level, `E.c1_slow_level,
                    `E.bitrate_acc[0], `E.bitrate_acc[1]} === 1'bx);
    wire dbg_xb = (^{`B.byte_addr, `B.sr, `B.bc, `B.valid_bytes, `B.state} === 1'bx);
    wire dbg_xs = (^{`E.state, `E.ones_count, `E.low, `E.high, `E.code, `E.cbits, `E.out_wr_addr} === 1'bx);
    initial begin dbg_seen = 0; dbg_run = 0; end
    always @(posedge clk) begin
        if (dec_start) begin dbg_seen <= 0; dbg_run <= dbg_run + 1;
            $display("RETRYDBG start run %0d: topst %0d busy %b entX %b brX %b stX %b  sbo %h ssr %h vbc %0d wcount %0d m0in %h", dbg_run + 1, u_core.state, dec_busy, dbg_x, dbg_xb, dbg_xs, sbo, ssr, vbc, wcount, c0m0); end
        else if (!dbg_seen && dec_busy && (dbg_x || dbg_xb || dbg_xs)) begin dbg_seen <= 1;
            $display("RETRYDBG run %0d first X at t=%0t: entX %b brX %b stX %b  ent state %0d br state %0d byte_addr %h bc %h sr %h out_wr_addr %h",
                     dbg_run, $time, dbg_x, dbg_xb, dbg_xs, `E.state, `B.state, `B.byte_addr, `B.bc, `B.sr, `E.out_wr_addr); end
    end
`endif
    // ------------------------------------------------------------------
    // datapath helpers
    // ------------------------------------------------------------------
    // descriptor reader (same 1-byte/clock pipeline as the M2 consumer)
    reg [11:0] ra;
    reg        v1;
    reg [11:0] idx1;
    // descriptor bytes are used two clocks after the address (75 MHz): the queue's block RAM output goes to
    // dq_d only (async reset, so it cannot be absorbed into the RAM), and dq_d fans out to the header registers
    reg        v2;
    reg [11:0] idx2;
    (* max_fanout = 32 *) reg [7:0] dq_d;     // Vivado replicates it (about 130 loads per bit; +0.09 ns slack without)
    assign dq_rd_addr = ra[10:0];
    reg [11:0] dlen;
    wire        d_sil_ok     = (dlen == 12'd24) && (hdr[20] == 8'h51) && (d_payload_bytes == 32'd0) &&
                               (d_total_frames != 32'd0) && (d_total_frames <= 32'd16777216) && (hdr[21][7:1] == 7'd0);

    reg [1:0]  s_b;
    reg [4:0]  s_f;
    reg [3:0]  s_s;
    reg [23:0] s_asm;

    reg [12:0] ci;
    reg        cv1;
    reg [11:0] cidx1;
    assign fifo_rd_off = ci[11:0];

    reg [3:0]  cp_s;
    reg [4:0]  cp_f;

    reg [13:0] oi;
    reg        ov1, ov2;
    reg        out_zero;
    reg        after_out_cp;

    reg [12:0] endb;
    reg        cap_err, cap_muted;

    reg [31:0] skip_rem;
    reg        have_desc;
    reg [2:0]  capw;

    reg [25:0] wd;
    reg [31:0] run_clks;
    reg [4:0]  hang_cnt;

    wire [31:0] skip_take_w = (skip_rem > {{(31-FIFO_AW){1'b0}}, fifo_fill}) ? {{(31-FIFO_AW){1'b0}}, fifo_fill} : skip_rem;
    wire [31:0] skip_take   = (skip_take_w > 32'd4096) ? 32'd4096 : skip_take_w;

    wire [31:0] fill32 = {{(31-FIFO_AW){1'b0}}, fifo_fill};
    wire [31:0] fill2_32 = {{(31-FIFO_AW){1'b0}}, fifo2_fill};
    wire [31:0] skip2_take_w = (skip_rem2 > fill2_32) ? fill2_32 : skip_rem2;
    wire [31:0] skip2_take   = (skip2_take_w > 32'd4096) ? 32'd4096 : skip2_take_w;
    reg  [31:0] skip2_take_r;
    always @(posedge clk) skip2_take_r <= skip2_take;

    // skip_take registered (for 75 MHz timing). S_SKIP acts only after sk_wait has counted 2 clocks, on entry and after each
    // advance, so skip_take_r is computed from the updated skip_rem and FIFO fill (the fill register updates the clock after the advance).
    reg [31:0] skip_take_r;
    reg [1:0]  sk_wait;
    always @(posedge clk) skip_take_r <= skip_take;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE;
            core_rst_n <= 1'b1; dec_start <= 1'b0; buf_wr_en <= 1'b0; buf_wr_addr <= 12'd0; buf_wr_data <= 8'd0;
            cfg_wr_en <= 1'b0; cfg_wr_stage <= 4'd0; cfg_wr_field <= 5'd0; cfg_wr_data <= 32'd0;
            cfg_rd_stage <= 4'd0; cfg_rd_field <= 5'd0; out_rd_addr <= 12'd0; stage_commit <= 1'b0;
            dq_release <= 1'b0; fifo_adv_en <= 1'b0; fifo_adv_n <= 13'd0;
            out_valid <= 1'b0; out_data <= 32'd0;
            consumed_bytes <= 32'd0; descs_consumed <= 32'd0;
            bd_valid <= 1'b0; bd_index <= 32'd0; bd_flags <= 8'd0; bd_crc <= 32'd0; bd_frames <= 32'd0;
            bd_ext <= 128'd0; hcrc <= 32'hFFFFFFFF; mpos_r <= 32'hFFFFFFFF; mval_r <= 32'd0; ccrc <= 32'hFFFFFFFF; cfirst <= 1'b0;
            blocks_done <= 16'd0; blocks_bad <= 16'd0; chunk_ev <= 1'b0; chunk_bytes <= 13'd0;
            max_chunk_clks <= 32'd0; work_clks <= 32'd0;
            ra <= 12'd0; v1 <= 1'b0; idx1 <= 12'd0; dlen <= 12'd0; v2 <= 1'b0; idx2 <= 12'd0; dq_d <= 8'd0;
            sil_w <= 33'd0; sil_b <= 6'd0; sil_gap <= 3'd0; rel_d <= 1'b0;
            win_s <= 26'd0; win_e <= 26'd0; win_open <= 1'b1; blk_w <= 26'd0;
            s_b <= 2'd0; s_f <= 5'd0; s_s <= 4'd0; s_asm <= 24'd0;
            ci <= 13'd0; cv1 <= 1'b0; cidx1 <= 12'd0; rbase <= 12'd0; rbase2 <= 12'd0; have <= 13'd0; have2 <= 13'd0; cp_s <= 4'd0; cp_f <= 5'd0;
            oi <= 14'd0; ov1 <= 1'b0; ov2 <= 1'b0; out_zero <= 1'b0; after_out_cp <= 1'b0;
            endb <= 13'd0; cap_err <= 1'b0; cap_muted <= 1'b0; skip_rem <= 32'd0; have_desc <= 1'b0; capw <= 3'd0;
            wd <= 26'd0; run_clks <= 32'd0; hang_cnt <= 5'd0;
            frames_done <= 32'd0; off <= 32'd0; muted_blk <= 1'b0; err_blk <= 1'b0; hang_blk <= 1'b0;
            cf_blk <= 16'd0; cf_cur <= 16'd0; cap_win <= 1'b0; retry_r <= 1'b0; retried_blk <= 1'b0;
            n_fr <= 32'd0; wl <= 13'd0; vbc <= 13'd0; padn <= 13'd0; wcount <= 13'd0; ocount <= 14'd0; last_chunk <= 1'b0; bidx_r <= 32'd0;
            c0m0 <= 32'd0; c0m1 <= 32'd0; c0m2 <= 32'd0; c1m0 <= 32'd0; c1m1 <= 32'd0; c1m2 <= 32'd0; zacc <= 32'd0;
            c0el <= 32'd0; c1el <= 32'd0; c0sl <= 32'd0; c1sl <= 32'd0; bacc0 <= 32'd0; bacc1 <= 32'd0;
            hold1 <= 1'b0; hold0 <= 1'b0; crc_r <= 32'hFFFFFFFF; sbo <= 4'd0; ssr <= 16'd0;
            fifo2_adv_en <= 1'b0; fifo2_adv_n <= 13'd0; consumed2 <= 32'd0; data2_crc <= 32'hFFFFFFFF;
            buf2_wr_en <= 1'b0; buf2_wr_addr <= 12'd0; buf2_wr_data <= 8'd0;
            sbo2 <= 4'd0; ssr2 <= 16'd0; off2 <= 32'd0; skip_rem2 <= 32'd0; wl2 <= 13'd0; endb2 <= 13'd0; ci2 <= 13'd0;
            cv2 <= 1'b0; cv2s <= 1'b0; sk2_n <= 13'd0; cidx2 <= 12'd0; cap_win2 <= 1'b0; sh_e0 <= 32'd0; sh_e1 <= 32'd0; sh_a0 <= 32'd0; sh_a1 <= 32'd0;
        end else begin
            dec_start   <= 1'b0;
            buf_wr_en   <= 1'b0;
            cfg_wr_en   <= 1'b0;
            stage_commit <= 1'b0;
            dq_release  <= 1'b0;
            fifo_adv_en <= 1'b0;
            fifo2_adv_en <= 1'b0;
            buf2_wr_en  <= 1'b0;
            out_valid   <= 1'b0;
            bd_valid    <= 1'b0;
            if (st==S_COPY || st==S_PAD || st==S_START || st==S_WB || st==S_RUN || st==S_CAP || st==S_CAPW || st==S_OUT ||
                st==S_CPA || st==S_CPB || st==S_CPC || st==S_ADV) work_clks <= work_clks + 32'd1;
            chunk_ev    <= 1'b0;
            v1          <= 1'b0;
            rel_d       <= dq_release;
            v2          <= v1;
            idx2        <= idx1;
            dq_d        <= dq_rd_data;
            if (v2 && (st == S_LH || st == S_LS)) hcrc <= crc32_b8(hcrc, dq_d);
            if (cv1 && cfirst) ccrc <= crc32_b8(ccrc, fifo_rd_data);
`ifdef RETRY_DEBUG
            if (st == S_CWAIT) begin dbg_cc <= 32'hFFFFFFFF; dbg_nx <= 0; end
            if (cv1) begin dbg_cc <= crc32_b8(dbg_cc, fifo_rd_data); if (^fifo_rd_data === 1'bx) dbg_nx <= dbg_nx + 1; end
`endif
            if (st == S_COPY && ci >= wl && !cv1) cfirst <= 1'b0;
            if (st != S_SKIP && st != S_SKIP2 && st != S_SKIP2R) sk_wait <= 2'd2;
            cv2s        <= 1'b0;
            if (cv2s) data2_crc <= crc32_b8(data2_crc, fifo2_rd_data);
            cv1         <= 1'b0;
            cv2         <= 1'b0;

            if (ld) begin
                st <= S_RST;
                core_rst_n <= 1'b0;
                hang_cnt <= 5'd0;
                have_desc <= 1'b0;
                consumed_bytes <= ld_consumed; descs_consumed <= ld_descs;
                consumed2 <= ld_consumed2; data2_crc <= 32'hFFFFFFFF;
                blocks_done <= 16'd0; blocks_bad <= 16'd0;
                max_chunk_clks <= 32'd0; work_clks <= 32'd0;
            end else begin
                if (cv1) begin
                    buf_wr_en   <= 1'b1;
                    buf_wr_addr <= cidx1;
                    buf_wr_data <= fifo_rd_data;
                end
                if (cv2) begin
                    buf2_wr_en   <= 1'b1;
                    buf2_wr_addr <= cidx2;
                    buf2_wr_data <= fifo2_rd_data;
                end
`ifdef DEC_DEBUG
                // debug v4: dbg_fh = hash of every byte of the block's FIRST chunk; dbg_dh = the FIFO advance after chunk 0 (bits 31:16)
                // and after chunk 1 (bits 15:0)
                if (cv1 && dbg_first) dbg_fh <= {dbg_fh[26:0], 5'd0} - dbg_fh + {24'd0, fifo_rd_data};
                if (st == S_COPY && ci >= wl && !cv1) dbg_first <= 1'b0;
                if (st == S_ADV && !cfg_wr_en && dbg_nadv < 2'd2) begin
                    dbg_nadv <= dbg_nadv + 2'd1;
                    if (dbg_nadv == 2'd0) dbg_dh[31:16] <= {3'd0, endb}; else dbg_dh[15:0] <= {3'd0, endb};
                end
`endif

                case (st)
                // ---------------------------------------------------------
                S_IDLE: begin
                    core_rst_n <= 1'b1;
                    if (run_ok && head_valid && !dq_release && !rel_d) begin
                        dlen <= head_len;
                        ra   <= 12'd0;
                        have_desc <= 1'b1;
                        hcrc <= 32'hFFFFFFFF; mpos_r <= 32'hFFFFFFFF; mval_r <= 32'd0; ccrc <= 32'hFFFFFFFF; cfirst <= 1'b1;
                        if (head_len < 12'd120 && head_len != 12'd24) st <= S_BAD;
                        else                                         st <= S_LH;     // 24 bytes: silence (checked after the load)
                    end
                end
                // ---------------------------------------------------------
                S_LH: begin
                    if (ra < 12'd120) begin
                        ra   <= ra + 1'b1;
                        v1   <= 1'b1;
                        idx1 <= ra;
                    end
                    if (v2) hdr[idx2[6:0]] <= dq_d;
                    if (ra >= 12'd120 && !v1 && !v2) begin
                        st <= (dlen == 12'd24) ? (d_sil_ok ? S_SIL0 : S_BAD) : S_LS;
                        ra <= 12'd120;
                        s_b <= 2'd0; s_f <= 5'd0; s_s <= 4'd0;
                    end
                end
                // ---------------------------------------------------------
                S_LS: begin
                    // term data (cfg fields), then the correction extension when byte 91 bit 6 says one follows
                    if (d_nterms > 5'd16 || dlen < ls_lim) begin
                        st <= S_BAD;
                    end else begin
                        if (ra < ls_lim) begin
                            ra   <= ra + 1'b1;
                            v1   <= 1'b1;
                            idx1 <= ra;
                        end
                        if (v2 && idx2 >= ls_tend) begin
                            ext[idx2[4:0] - ls_tend[4:0]] <= dq_d;
                        end else if (v2) begin
                            if (s_b == 2'd3) begin
                                cfg_wr_en    <= 1'b1;
                                cfg_wr_stage <= s_s;
                                cfg_wr_field <= s_f;
                                cfg_wr_data  <= {dq_d, s_asm};
                                s_b <= 2'd0;
                                if (s_f == 5'd19) begin
                                    s_f <= 5'd0;
                                    s_s <= s_s + 1'b1;
                                end else begin
                                    s_f <= s_f + 1'b1;
                                end
                            end else begin
                                case (s_b)
                                    2'd0: s_asm[7:0]   <= dq_d;
                                    2'd1: s_asm[15:8]  <= dq_d;
                                    2'd2: s_asm[23:16] <= dq_d;
                                    default: ;
                                endcase
                                s_b <= s_b + 1'b1;
                            end
                        end
                        if (ra >= ls_lim && !v1 && !v2 && !cfg_wr_en) begin
                            dq_release     <= 1'b1;
                            have_desc      <= 1'b0;
                            descs_consumed <= descs_consumed + 1'b1;
                            st <= S_BINIT;
                        end
                    end
                end
                // ---------------------------------------------------------
                S_BINIT: begin
                    frames_done <= 32'd0; off <= 32'd0;
                    rbase <= 12'd0; rbase2 <= 12'd0; have <= 13'd0; have2 <= 13'd0;
                    // frame window in words: 2 words per frame unless mono without false stereo
                    win_s    <= (d_mono && !d_fstereo) ? {2'd0, d_skip} : {1'b0, d_skip, 1'b0};
                    win_e    <= (d_mono && !d_fstereo) ? ({2'd0, d_skip} + {2'd0, d_keep}) : ({1'b0, d_skip, 1'b0} + {1'b0, d_keep, 1'b0});
                    win_open <= (d_keep == 24'd0);
                    blk_w    <= 26'd0;
                    muted_blk <= 1'b0; err_blk <= 1'b0; hang_blk <= 1'b0; retried_blk <= 1'b0;
                    bidx_r <= d_block_index;
                    // chunk size: at most 2048 frames (the core's 4096-word output memory: 2048 stereo frames), 1024 for false stereo
                    // (two output words per decoded word); 0 stays 0 (a bad descriptor, refused by the plan)
                    if (d_fstereo && d_chunk_frames > 16'd1024)  begin cf_blk <= 16'd1024; cf_cur <= 16'd1024; end
                    else if (d_chunk_frames > 16'd2048)           begin cf_blk <= 16'd2048; cf_cur <= 16'd2048; end
                    else                                          begin cf_blk <= d_chunk_frames; cf_cur <= d_chunk_frames; end
`ifdef DEC_DEBUG
                    dbg_fh <= 32'd0; dbg_dh <= 32'd0; dbg_first <= 1'b1; dbg_nadv <= 2'd0;
`endif
                    c0m0 <= `H32(28); c0m1 <= `H32(32); c0m2 <= `H32(36);
                    c1m0 <= `H32(40); c1m1 <= `H32(44); c1m2 <= `H32(48);
                    zacc <= `H32(52);
                    c0el <= `H32(56); c1el <= `H32(60); c0sl <= `H32(64); c1sl <= `H32(68);
                    bacc0 <= `H32(80); bacc1 <= `H32(84);
                    hold1 <= hdr[24][1]; hold0 <= hdr[24][2];
                    crc_r <= `H32(112);
                    sbo <= hdr[25][3:0];
                    ssr <= {hdr[27], hdr[26]};
                    if (d_total_frames == 32'd0) st <= S_SKIP;
                    else                         st <= S_CWAIT;
                    skip_rem <= d_payload_bytes;
                    skip_rem2 <= d_len2;
                    off2 <= 32'd0; sbo2 <= 4'd0; ssr2 <= 16'd0;
                    sh_e0 <= `E32(8); sh_e1 <= `E32(12); sh_a0 <= `E32(16); sh_a1 <= `E32(20);
                end
                // ---------------------------------------------------------
                S_CWAIT: begin
                    if (!cw_ready) begin
                        // first clock: the plan registers load
                    end else if (!plan_ok_r) begin
                        err_blk  <= 1'b1;
                        skip_rem <= pay_rem_r;
                        skip_rem2 <= pay_rem2_r;
                        st       <= S_SKIP;
                    end else if (run_ok && (out_space >= o_plan_r[15:0])) begin
                        n_fr       <= n_plan_r;
                        wcount     <= w_plan_r[12:0];
                        ocount     <= o_plan_r[13:0];
                        last_chunk <= last_plan_r;
                        if (muted_blk || err_blk) begin
                            out_zero     <= 1'b1;
                            oi           <= 14'd0;
                            after_out_cp <= 1'b0;
                            chunk_ev     <= 1'b1;
                            chunk_bytes  <= 13'd0;
                            st <= S_OUT;
                        end else if (!fifo_adv_en && fill32 >= wl_plan_r &&  // !fifo_adv_en: the previous chunk's advance is still in flight, fill is stale
                                     !fifo2_adv_en && fill2_32 >= wl2_plan_r) begin
                            wl2  <= wl2_plan_r[12:0];
                            cap_win2 <= !at_end2_r;
                            ci2  <= have2;            // the bytes already in the buffer are not copied again
                            wl   <= wl_plan_r[12:0];
                            padn <= pad_plan_r;
                            vbc  <= wl_plan_r[12:0] + pad_plan_r;
                            cap_win <= !at_end_r;
                            ci <= have;
                            st <= S_COPY;
                        end
                    end
                end
                // ---------------------------------------------------------
                S_COPY: begin
                    if (ci < wl) begin
                        ci    <= ci + 1'b1;
                        cv1   <= 1'b1;
                        cidx1 <= rbase + ci[11:0];
                    end
                    if (ci2 < wl2) begin            // the correction window, side by side (wl2 = 0 for a block without one)
                        ci2   <= ci2 + 1'b1;
                        cv2   <= 1'b1;
                        cidx2 <= rbase2 + ci2[11:0];
                    end
                    if (ci >= wl && !cv1 && !buf_wr_en && ci2 >= wl2 && !cv2 && !buf2_wr_en) begin
                        ci <= wl;
                        have <= wl; have2 <= wl2;
                        st <= (padn != 13'd0) ? S_PAD : S_START;
                    end
                end
                S_RST: begin
                    hang_cnt <= hang_cnt + 1'b1;
                    if (hang_cnt == 5'd20) begin
                        core_rst_n <= 1'b1;
                        st <= S_IDLE;
                    end
                end
                S_PAD: begin
                    if (ci < vbc) begin
                        buf_wr_en   <= 1'b1;
                        buf_wr_addr <= rbase + ci[11:0];
                        buf_wr_data <= 8'hFF;
                        ci          <= ci + 1'b1;
                    end else if (!buf_wr_en) begin
                        st <= S_START;
                    end
                end
                // ---------------------------------------------------------
                S_START: begin
                    dec_start <= 1'b1;
                    run_clks  <= 32'd0;
                    wd        <= 26'd0;
                    st        <= S_WB;
                end
                S_WB: begin
                    run_clks <= run_clks + 1'b1;
                    wd       <= wd + 1'b1;
                    if (dec_busy_v) st <= S_RUN;
                    else if (wd[5]) begin hang_blk <= 1'b1; st <= S_HANG; hang_cnt <= 5'd0; core_rst_n <= 1'b0; end
                end
                S_RUN: begin
                    run_clks <= run_clks + 1'b1;
                    wd       <= wd + 1'b1;
                    if (!dec_busy_v) begin capw <= 3'd0; st <= S_CAPW; end
                    else if (&wd) begin hang_blk <= 1'b1; st <= S_HANG; hang_cnt <= 5'd0; core_rst_n <= 1'b0; end
                end
                S_HANG: begin
                    hang_cnt <= hang_cnt + 1'b1;
                    if (&hang_cnt) begin
                        core_rst_n <= 1'b1;
                        err_blk <= 1'b1;
                        out_zero <= 1'b1; oi <= 14'd0; after_out_cp <= 1'b0;
                        st <= S_OUT;
                    end
                end
                // ---------------------------------------------------------
                S_CAPW: begin
                    capw <= capw + 1'b1;
                    retry_r <= dec_error && (((dec_error_code == 3'd2 || dec_error_code == 3'd3) && cap_win) ||
                                             (dec_error_code == 3'd6 && cap_win2)) && (n_fr > 32'd64);
                    if (capw == 3'd3) st <= S_CAP;
                end
                S_CAP: if (retry_r) begin
`ifdef RETRY_DEBUG
                    $display("RETRYDBG retry: blk %0d frames_done %0d n_fr %0d wl %0d off %0d code %0d end_byte %0d copycrc %h xbytes %0d", bidx_r, frames_done, n_fr, wl, off, dec_error_code, o_end_byte, dbg_cc, dbg_nx);
`endif
                    // the chunk ran past its cut window: keep every state register as it was before the chunk (the stage state
                    // is only copied back after a good chunk, the FIFO only advances after one) and decode it again, half as long
                    if (run_clks > max_chunk_clks) max_chunk_clks <= run_clks;
                    cf_cur      <= n_fr[16:1];
                    retried_blk <= 1'b1;
                    st          <= S_CWAIT;
                end else begin
`ifdef RETRY_DEBUG
                    $display("RETRYDBG chunk: clks %0d topst %0d entst %0d busy %b off %0d copycrc %h xbytes %0d blk %0d frames_done %0d n_fr %0d wl %0d capwin %0d err %b code %0d retry %b end_byte %0d crc %h m0 %h", run_clks, u_core.state, u_core.u_entropy.state, dec_busy, off, dbg_cc, dbg_nx, bidx_r, frames_done, n_fr, wl, cap_win, dec_error, dec_error_code, retry_r, o_end_byte, o_crc, o_c0m0);
`endif
                    if (run_clks > max_chunk_clks) max_chunk_clks <= run_clks;
                    cap_err   <= dec_error;
                    cap_muted <= o_muted;
                    endb      <= (o_end_byte > wl) ? wl : o_end_byte;
                    c0m0 <= o_c0m0; c0m1 <= o_c0m1; c0m2 <= o_c0m2;
                    c1m0 <= o_c1m0; c1m1 <= o_c1m1; c1m2 <= o_c1m2;
                    zacc <= o_zacc;
                    c0el <= o_c0el; c1el <= o_c1el; c0sl <= o_c0sl; c1sl <= o_c1sl;
                    bacc0 <= o_bacc0; bacc1 <= o_bacc1;
                    hold1 <= o_h1; hold0 <= o_h0;
                    crc_r <= o_crc;
                    sbo <= o_end_bo; ssr <= o_end_sr;
                    endb2 <= (o_end2_byte > wl2) ? wl2 : o_end2_byte;
                    sbo2 <= o_end2_bo; ssr2 <= o_end2_sr;
                    sh_e0 <= o_se0; sh_e1 <= o_se1; sh_a0 <= o_sa0; sh_a1 <= o_sa1;
                    if (d_wvc && !dec_error && !o_muted) data2_crc <= o_crc2;
                    if (dec_error) err_blk <= 1'b1;
                    if (o_muted)   muted_blk <= 1'b1;
                    if (o_muted && !muted_blk) begin mpos_r <= frames_done + {16'd0, o_mutepos}; mval_r <= o_muteval; end
                    out_zero <= dec_error | o_muted;
                    oi <= 14'd0;
                    after_out_cp <= !(dec_error | o_muted) && !last_chunk;
                    chunk_ev <= 1'b1;
                    chunk_bytes <= o_end_byte;
                    st <= S_OUT;
                end
                // ---------------------------------------------------------
                S_OUT: begin
                    if (oi < ocount) begin
                        out_rd_addr <= oi[11:0];
                        oi  <= oi + 1'b1;
                        ov1 <= 1'b1;
                    end else begin
                        ov1 <= 1'b0;
                    end
                    ov2 <= ov1;
                    if (ov2) begin
                        out_valid <= (blk_w >= win_s) && (win_open || blk_w < win_e);     // frame window
                        out_data  <= out_zero ? 32'd0 : out_rd_data;
                        blk_w     <= blk_w + 26'd1;
                    end
                    if (oi >= ocount && !ov1 && !ov2) begin
                        if (after_out_cp) begin
                            cp_s <= 4'd0; cp_f <= 5'd2;
`ifndef OLD_DECORR
                            stage_commit <= 1'b1;
`endif
                            st <= S_CPA;
                        end else begin
                            st <= S_ADV;
                        end
                    end
                end
                // ---------------------------------------------------------
`ifndef OLD_DECORR
                // the stages copy their working state back themselves (18 clocks, all in parallel)
                S_CPA: if (!stage_commit && !commit_busy) st <= S_ADV;
`else
                S_CPA: begin
                    cfg_rd_stage <= cp_s;
                    cfg_rd_field <= cp_f;
                    st <= S_CPB;
                end
`endif
                S_CPB: begin
                    st <= S_CPC;
                end
                S_CPC: begin
                    cfg_wr_en    <= 1'b1;
                    cfg_wr_stage <= cp_s;
                    cfg_wr_field <= cp_f;
                    cfg_wr_data  <= cfg_rd_data;
                    if ((d_mono && cp_f == 5'd11) || cp_f == 5'd19) begin
                        cp_f <= 5'd2;
                        if ({1'b0, cp_s} + 5'd1 >= d_nterms) st <= S_ADV;
                        else begin cp_s <= cp_s + 1'b1; st <= S_CPA; end
                    end else begin
                        if (cp_f == 5'd2 && d_mono) cp_f <= 5'd4;
                        else cp_f <= cp_f + 1'b1;
                        st <= S_CPA;
                    end
                end
                // ---------------------------------------------------------
                S_ADV: begin
                    if (!cfg_wr_en) begin
                        if (!out_zero && !(muted_blk || err_blk)) begin
                            fifo_adv_en    <= 1'b1;
                            fifo_adv_n     <= endb;
                            off            <= off + {19'd0, endb};
                            consumed_bytes <= consumed_bytes + {19'd0, endb};
                            rbase          <= rbase + endb[11:0];     // the window moves on by what was consumed
                            have           <= wl - endb;
                            if (d_wvc) begin
                                fifo2_adv_en <= 1'b1;
                                fifo2_adv_n  <= endb2;
                                off2         <= off2 + {19'd0, endb2};
                                consumed2    <= consumed2 + {19'd0, endb2};
                                rbase2       <= rbase2 + endb2[11:0];
                                have2        <= wl2 - endb2;
                            end
                        end
                        frames_done <= frames_done + n_fr;
                        cf_cur      <= cf_blk;
                        if (last_chunk) begin
                            // pay_rem_r = d_payload_bytes - off, registered; off has not changed since the previous advance (for 75 MHz timing)
                            skip_rem <= pay_rem_r - ((!out_zero && !(muted_blk || err_blk)) ? {19'd0, endb} : 32'd0);
                            skip_rem2 <= pay_rem2_r - ((!out_zero && !(muted_blk || err_blk)) ? {19'd0, endb2} : 32'd0);
                            st <= S_SKIP;
                        end else begin
                            st <= S_CWAIT;
                        end
                    end
                end
                // ---------------------------------------------------------
                S_SKIP: begin
                    if (sk_wait != 2'd0) begin
                        sk_wait <= sk_wait - 2'd1;
                    end else if (skip_rem == 32'd0) begin
                        sk_wait <= 2'd2;
                        st <= S_SKIP2;
                    end else if (skip_take_r != 32'd0) begin
                        fifo_adv_en    <= 1'b1;
                        fifo_adv_n     <= skip_take_r[12:0];
                        skip_rem       <= skip_rem - skip_take_r;
                        off            <= off + skip_take_r;
                        consumed_bytes <= consumed_bytes + skip_take_r;
                        sk_wait        <= 2'd2;
                    end
                end
                S_SKIP2: begin                      // the rest of the block's correction bytes (FIFO 2)
                    if (sk_wait != 2'd0) begin
                        sk_wait <= sk_wait - 2'd1;
                    end else if (skip_rem2 == 32'd0) begin
                        st <= S_BDONE;
                    end else if (skip2_take_r != 32'd0) begin
                        sk2_n <= skip2_take_r[12:0];
                        ci2   <= 13'd0;
                        st    <= S_SKIP2R;
                    end
                end
                S_SKIP2R: begin                     // read the skipped bytes for data2_crc (it covers every FIFO 2 byte taken), then advance
                    if (ci2 < sk2_n) begin
                        ci2  <= ci2 + 1'b1;
                        cv2s <= 1'b1;
                    end else if (!cv2s) begin
                        fifo2_adv_en <= 1'b1;
                        fifo2_adv_n  <= sk2_n;
                        skip_rem2    <= skip_rem2 - {19'd0, sk2_n};
                        off2         <= off2 + {19'd0, sk2_n};
                        consumed2    <= consumed2 + {19'd0, sk2_n};
                        sk_wait      <= 2'd2;
                        st           <= S_SKIP2;
                    end
                end
                // ---------------------------------------------------------
                S_BDONE: begin
                    bd_valid  <= 1'b1;
                    bd_index  <= bidx_r;
`ifdef DEC_DEBUG
                    bd_crc    <= dbg_fh;
                    bd_frames <= dbg_dh;
`else
                    bd_crc    <= crc_r;
                    bd_frames <= frames_done;
`endif
                    bd_flags  <= {d_wvc, retried_blk, 1'b0, hang_blk, 1'b0, muted_blk, err_blk, (!muted_blk && !err_blk && (crc_r != d_expected_crc))};
                    bd_ext    <= {ccrc, mval_r, mpos_r, hcrc};
                    blocks_done <= blocks_done + 1'b1;
                    if (muted_blk || err_blk || (crc_r != d_expected_crc)) blocks_bad <= blocks_bad + 1'b1;
                    st <= S_IDLE;
                end
                // ---------------------------------------------------------
                // silence: N frames of zero words, sent in bursts of up to 32 words when the output has room for 64
                S_SIL0: begin
                    dq_release <= 1'b1; have_desc <= 1'b0; descs_consumed <= descs_consumed + 1'b1;
                    bidx_r  <= d_block_index;
                    sil_w   <= hdr[21][0] ? {1'b0, d_total_frames} : {d_total_frames, 1'b0};
                    sil_b   <= 6'd0; sil_gap <= 3'd0;
                    st <= S_SIL;
                end
                S_SIL: begin
                    if (sil_b != 6'd0) begin
                        out_valid <= 1'b1; out_data <= 32'd0;
                        sil_w <= sil_w - 33'd1; sil_b <= sil_b - 6'd1;
                        if (sil_b == 6'd1) sil_gap <= 3'd6;
                    end else if (sil_gap != 3'd0) begin
                        sil_gap <= sil_gap - 3'd1;
                    end else if (sil_w == 33'd0) begin
                        bd_valid <= 1'b1; bd_index <= bidx_r; bd_flags <= 8'h20; bd_crc <= 32'd0; bd_frames <= d_total_frames; bd_ext <= {96'h0000000000000000FFFFFFFF, hcrc};
                        blocks_done <= blocks_done + 1'b1;
                        st <= S_IDLE;
                    end else if (run_ok && out_space >= 16'd64) begin
                        sil_b <= (sil_w > 33'd32) ? 6'd32 : sil_w[5:0];
                    end
                end
                // ---------------------------------------------------------
                S_BAD: begin
                    if (have_desc && head_valid) begin
                        dq_release <= 1'b1; descs_consumed <= descs_consumed + 1'b1;
                    end
                    have_desc <= 1'b0;
                    bd_valid <= 1'b1; bd_index <= d_block_index; bd_crc <= 32'd0; bd_frames <= 32'd0;
                    bd_flags <= 8'h08; bd_ext <= {96'h0000000000000000FFFFFFFF, hcrc};
                    blocks_done <= blocks_done + 1'b1; blocks_bad <= blocks_bad + 1'b1;
                    st <= S_IDLE;
                end
                default: st <= S_IDLE;
                endcase
            end
        end
    end
`ifndef SYNTHESIS
    // the fault injection's counters (see flt_hang above): descriptors entering the header load, then the first chunk run of each
    reg [4:0] flt_st_d = 5'd0;
    always @(posedge clk) begin
        flt_st_d <= st;
        if ((st == S_LH || st == S_BAD) && flt_st_d == S_IDLE) begin flt_desc <= flt_desc + 1; flt_first <= 1'b1; end
        if (st == S_START) begin flt_hang <= flt_first && (flt_desc - 1 == flt_hang_n); flt_first <= 1'b0; end
        else if (st == S_HANG) flt_hang <= 1'b0;
    end
`endif
endmodule
