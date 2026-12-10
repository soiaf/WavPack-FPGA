// SPDX-License-Identifier: BSD-3-Clause
// m5_core.v   transport + streaming decoder + playback + uplink senders
//
// PC -> FPGA frames enter stream_frame_rx; the data/descriptor path goes through the SDRAM ring to stream_decoder; the decoded words feed m5_play
// (PLAY) and/or the sample FIFO (VERIFY: SAMPLES frames 0x83 back to the PC). BLOCK_DONE records go through a BD queue (0x82); STATUS (0x81) is periodic
// and after PING / dropped frames. One UART transmit port is shared by the senders; a small arbiter grants it one whole frame at a time
// (priority STATUS > BD > SAMPLES). The decoder's out_space is the sample FIFO's free word count, so a slow uplink makes the decoder wait, never lose samples.
// STATUS flags_ext (payload byte 2, bits 7:1): bits 5:1 come from the top level (rx_ovf, tx_ovf, framing error, pll locked, tx fifo was full),
// bit 6 = BD queue overflowed, bit 7 = sample FIFO overflowed (both must stay 0). data_crc = raw CRC-32 over all output words (4 LE bytes each);
// desc_crc = {blocks_bad, blocks_done}.
// WVC = 1 (correction files): DATA2 frames fill a second compressed-byte FIFO (SDRAM ring on the sd2_*
// port = sdram_ctrl channel 0, its own region; or block RAM without SD_FIFO) that stream_decoder reads for lossless blocks; STATUS is
// 96 bytes and capability bit 8 is set.
module m5_core #(
    parameter FIFO_AW        = 16,
    parameter NS_LOG2        = 2,
    parameter RX_TIMEOUT     = 50000,
    parameter STATUS_PERIOD  = 250000,
    parameter SF_AW          = 12,       // sample FIFO depth 2**SF_AW words (must be >= the largest chunk output)
    parameter MINW           = 64,
    parameter MAXW           = 128,
    parameter FLUSH          = 25000,
    parameter FAMILY         = 44,
    parameter RING_AW        = 13,
    parameter START_FILL     = 4096,
    parameter SD_FIFO        = 1,
    parameter SD_RING_AW     = 22,
    parameter JACK_BITS      = 4,
    parameter NATIVE         = 0,        // 1: native DSD on the jack (needs clk_dsd; Edge board)
    parameter I2S_EXACT      = 0,        // 1: exact clock division for MCLK-clocked DACs (Pmod I2S2; audio_sink5 EXACT)
    parameter WVC            = 1,        // 1: FIFO 2 and hybrid lossless decoding (capability bit 8)
    parameter DUAL           = 0,        // 1: Game Bub audio: two audio clocks, DAC programmed per rate (m5_play DUAL)
    parameter SD2_BASE_W     = 23'h200000, // FIFO 2's SDRAM ring: word address (byte 4 MB)
    parameter DSD256         = 0,        // 1: the main clock is fast enough for DSD256 (75 MHz builds; STATUS capability bit 7)
    parameter LINK_USB       = 0,        // 1: the PC link is USB through a microcontroller (Game Bub): bursts and buffering delay the
                                         //    acknowledgements, so the host uses a longer resend timeout (STATUS capability bit 9)
    parameter REF            = 0,        // 1: the microSD card reader (sd_ref.v, the Tang standalone player): DATA_REF frames
                                         //    fill the FIFOs from the card, SECTOR_READ frames are answered with SECTOR frames (capability bit 10)
    parameter [7:0] SDC_SLOW_HALF = 8'd150,  // REF: sd_spi clock dividers for this clk (clocks per half SCK): <= 400 kHz while
    parameter [7:0] SDC_FAST_HALF = 8'd4,    //      initialising, <= 25 MHz after (2 is the least)
    parameter [31:0] SDC_RETRY    = 32'd12000000,  // REF: clocks between card initialisation attempts while it fails
    parameter AUX            = 0,        // 1 (with WVC): STATUS carries 4 more bytes, aux (the Tang standalone player's gamepad,
                                         //    ; capability bit 11); aux_ev asks for a STATUS at once
    parameter TEXT_L1        = 0,        // 1: the board's TEXT frames go to a Latin-1 terminal with 0x02 / 0x03 for inverted text
                                         //    (tang/bl616_link/text_term.v capability bit 12). Only reported here.
    parameter HDMI_AUD       = 0,        // 1: HDMI audio, its mode set by IMAGE command 3 (tang/m5/cover_frames.v;
                                         //    capability bit 13). Only reported here.
    parameter AUX2           = 0         // 1 (with AUX): STATUS carries 4 more bytes, aux2 (the Tang standalone player's EDID window,
                                         //    ; capability bit 14)
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        rx_valid,
    input  wire [7:0]  rx_data,
    output wire [7:0]  tx_data,
    output wire        tx_send,
    input  wire        tx_busy,
    input  wire [5:1]  flags_ext5,
    output wire [31:0] consumed_bytes,
    output wire [31:0] descs_consumed,
    output wire [31:0] data_crc,
    output wire [31:0] desc_crc,
    output wire [1:0]  state,
    output wire [FIFO_AW:0] fifo_fill,
    output wire [15:0] expected_seq,
    output wire [31:0] frames_ok,
    output wire [31:0] frames_bad,
    output wire [31:0] drop_seq,
    output wire [31:0] drop_ovf,
    output wire        drop_ev_o,
    output wire        bd_valid,
    output wire        out_valid,
    output wire [31:0] bd_index,
    output wire [7:0]  bd_flags,
    output wire [31:0] bd_crc,
    output wire [31:0] bd_frames,
    output wire        chunk_ev,
    output wire [12:0] chunk_bytes,
    output wire [31:0] max_chunk_clks,
    output wire [31:0] work_clks,
    output wire        dec_busy,
    output wire [FIFO_AW:0] fifo_free_o,
    output wire        dq_has_space_o,
    output wire [FIFO_AW:0] fifo2_free_o,   // (the Game Bub pack core's frame gate) FIFO 2's free bytes, as the receiver sees them
    output wire [31:0] play_frames_o,       // (the pack core's menu) STATUS's consumer frames (m5_play's snapshot, steady for ~SNAP_GAP clocks)
    output wire [SF_AW:0] sf_count,
    output wire        bd_ovf,
    output wire        sf_ovf,
    input  wire        clk_aud,
    input  wire        rst_aud_n,
    input  wire        clk_dsd,             // native DSD bit clock domain (NATIVE = 1); tie off otherwise
    input  wire        rst_dsd_n,
    output wire        i2s_bck,
    output wire        i2s_lrck,
    output wire        i2s_sdata,
    input  wire [4:0]  vol,
    input  wire        tone_en,
    output wire [3:0]  dac_l,
    output wire [3:0]  dac_r,
    output wire        vol_set_ev,
    output wire [4:0]  vol_set_val,
    output wire        play_en_o,
    output wire        play_done_o,
    output wire        under_seen_o,
    output wire        play_mode_o,
    output wire        cfg_refused_o,
    output wire        sd_req,
    output wire        sd_wr_en,
    output wire [22:0] sd_addr,
    output wire [15:0] sd_wr_data,
    output wire [1:0]  sd_wr_mask,
    input  wire        sd_ready,
    input  wire        sd_rd_valid,
    input  wire [15:0] sd_rd_data,
    output wire        sd2_req,
    output wire        sd2_wr_en,
    output wire [22:0] sd2_addr,
    output wire [15:0] sd2_wr_data,
    output wire [1:0]  sd2_wr_mask,
    input  wire        sd2_ready,
    input  wire        sd2_rd_valid,
    input  wire [15:0] sd2_rd_data,
    // DUAL (audio clock domain): rate handshake with the DAC programmer and the audio clock family select
    output wire        rate_req_tgl,
    output wire [31:0] rate_req_code,
    input  wire        rate_ack_tgl,
    output wire        fam_sel,
    // REF: the microSD card in SPI mode (unconnected / unused otherwise)
    output wire        sdc_sck,
    output wire        sdc_mosi,
    output wire        sdc_cs,
    input  wire        sdc_miso,
    // AUX: in this clock domain, steady between aux_ev pulses (unconnected / unused otherwise)
    input  wire [31:0] aux,
    input  wire        aux_ev,
    input  wire [31:0] aux2
);
    wire        dec_busy_i;
    assign dec_busy = dec_busy_i;
    wire [7:0]  st_data;
    wire        st_send, want_st, act_st, go_st;
    wire [15:0] out_space, sf_space, play_space;
    // the out_space registers, one per decoder (see the sample FIFO section)
`ifdef GOWIN
    (* syn_preserve = 1 *) reg [15:0] out_space_p, out_space_s;
`else
    (* keep = "true" *) reg [15:0] out_space_p, out_space_s;
`endif
    wire        play_mode, block_run;
    wire [191:0] play_status;
    wire [31:0] out_data;
    // flags_ext5 comes from other domains or straight from a PLL / MMCM lock output: synchronised before the STATUS snapshot takes
    // it (a metastable status bit could corrupt the STATUS frame's CRC). CDC review.
    (* ASYNC_REG = "TRUE" *) reg [5:1] fx_a, fx_b;
    always @(posedge clk) begin fx_a <= flags_ext5; fx_b <= fx_a; end
    wire [7:1]  flags_ext = {sf_ovf, bd_ovf, fx_b};
    // ---------------- frame receiver ----------------
    wire         f_wr_en, f_commit, f_abort;
    wire [7:0]   f_wr_data;
    wire [FIFO_AW:0] f_free;
    wire         q_start, q_wr_en, q_commit, q_abort, q_space;
    wire [7:0]   q_wr_data;
    wire [11:0]  q_len;
    wire         ping_ev, reset_ev, cfg_ev, ctl_ev, drop_ev;
    wire [7:0]   cfg_mode, cfg_bits, cfg_ch, cfg_flags;
    wire [15:0]  cfg_ext;
    wire [31:0]  cfg_rate;
    wire [31:0]  reset_c, reset_d, ctl_arg, reset_c2;
    wire         f2_wr_en, f2_commit, f2_abort;
    wire [FIFO_AW:0] f2_free;
    wire [7:0]   ctl_cmd;
    wire         ref_ev, ref_space, sread_ev;
    wire [7:0]   ref_fifo, sread_n;
    wire [31:0]  ref_lba, ref_len, sread_lba;
    wire [15:0]  ref_skip;

    stream_frame_rx #(.FIFO_AW(FIFO_AW), .RX_TIMEOUT(RX_TIMEOUT)) u_rx (
        .clk(clk), .rst_n(rst_n), .rx_valid(rx_valid), .rx_data(rx_data),
        .fifo_wr_en(f_wr_en), .fifo_wr_data(f_wr_data), .fifo_commit(f_commit), .fifo_abort(f_abort),
        .fifo_free(f_free),
        .fifo2_wr_en(f2_wr_en), .fifo2_commit(f2_commit), .fifo2_abort(f2_abort), .fifo2_free(f2_free), .reset_c2(reset_c2),
        .dq_wr_start(q_start), .dq_wr_en(q_wr_en), .dq_wr_data(q_wr_data), .dq_commit(q_commit),
        .dq_len(q_len), .dq_abort(q_abort), .dq_has_space(q_space),
        .ping_ev(ping_ev), .reset_ev(reset_ev), .reset_c(reset_c), .reset_d(reset_d),
        .cfg_ev(cfg_ev), .cfg_mode(cfg_mode), .cfg_rate(cfg_rate), .cfg_bits(cfg_bits), .cfg_ch(cfg_ch), .cfg_flags(cfg_flags), .cfg_ext(cfg_ext), .ctl_ev(ctl_ev), .ctl_cmd(ctl_cmd), .ctl_arg(ctl_arg), .drop_ev(drop_ev),
        .ref_ev(ref_ev), .ref_fifo(ref_fifo), .ref_lba(ref_lba), .ref_skip(ref_skip), .ref_len(ref_len), .ref_space(ref_space),
        .sread_ev(sread_ev), .sread_lba(sread_lba), .sread_n(sread_n),
        .expected_seq(expected_seq), .frames_ok(frames_ok), .frames_bad(frames_bad),
        .drop_seq(drop_seq), .drop_ovf(drop_ovf)
    );
    assign drop_ev_o = drop_ev;
    assign fifo_free_o = f_free;
    assign dq_has_space_o = q_space;
    assign fifo2_free_o = f2_free;
    assign play_frames_o = play_status[31:0];

    // ---------------- REF: the card reader (sd_ref.v) writes the FIFOs too ----------------
    // A stream carries either DATA / DATA2 frames or DATA_REF frames, never both at once, so the two writers do not collide.
    wire         x1_wr, x2_wr, x1_commit, x2_commit;
    wire [7:0]   x_wr_data;
    wire         w1_en  = f_wr_en | x1_wr;
    wire         w2_en  = f2_wr_en | x2_wr;
    wire [7:0]   w_data = (x1_wr | x2_wr) ? x_wr_data : f_wr_data;
    wire         w1_commit = f_commit | x1_commit;
    wire         w2_commit = f2_commit | x2_commit;

    // ---------------- queues ----------------
    wire         d_head_valid, d_release;
    wire [11:0]  d_head_len;
    wire [10:0]  d_rd_addr;
    wire [7:0]   d_rd_data;
    wire [11:0]  p_off;
    wire [7:0]   p_data;
    wire         p_adv_en;
    wire [12:0]  p_adv_n;
    wire         c_empty;

    wire [FIFO_AW:0] dec_fill;
    wire [31:0]      buf_fill;
    wire [31:0]      buf_crc;      // STATUS [76:79]: CRC-32 of the compressed bytes after the buffer memory (see stream_status_tx.v)
    generate
        if (SD_FIFO != 0) begin : g_sd
            stream_byte_fifo_sd #(.AW(FIFO_AW), .RING_AW(SD_RING_AW)) u_fifo (
                .clk(clk), .rst_n(rst_n), .clear(reset_ev),
                .wr_en(w1_en), .wr_data(w_data), .wr_commit(w1_commit), .wr_abort(f_abort),
                .free(f_free),
                .rd_off(p_off), .rd_data(p_data), .adv_en(p_adv_en), .adv_n(p_adv_n),
                .fill(dec_fill), .fill_all(buf_fill), .empty(c_empty), .buf_crc(buf_crc),
                .phys_req(sd_req), .phys_wr_en(sd_wr_en), .phys_addr(sd_addr), .phys_wr_data(sd_wr_data), .phys_wr_mask(sd_wr_mask),
                .phys_ready(sd_ready), .phys_rd_valid(sd_rd_valid), .phys_rd_data(sd_rd_data)
            );
        end else begin : g_bram
            stream_byte_fifo3 #(.AW(FIFO_AW)) u_fifo (
                .clk(clk), .rst_n(rst_n), .clear(reset_ev),
                .wr_en(w1_en), .wr_data(w_data), .wr_commit(w1_commit), .wr_abort(f_abort),
                .free(f_free),
                .rd_off(p_off), .rd_data(p_data), .adv_en(p_adv_en), .adv_n(p_adv_n),
                .fill(dec_fill), .empty(c_empty)
            );
            assign buf_fill = {{(31-FIFO_AW){1'b0}}, dec_fill};
            // on-chip buffer: the same CRC over the committed bytes as they enter it (no external memory to check, but the host
            // check works the same way on every build)
            reg [31:0] bc_main, bc_tmp;
            always @(posedge clk or negedge rst_n)
                if (!rst_n) begin bc_main <= 32'hFFFFFFFF; bc_tmp <= 32'hFFFFFFFF; end   // (asynchronous reset alone: Quartus refuses a mixed condition)
                else if (reset_ev) begin bc_main <= 32'hFFFFFFFF; bc_tmp <= 32'hFFFFFFFF; end
                else if (f_abort)  bc_tmp <= bc_main;
                else if (w1_commit) bc_main <= bc_tmp;
                else if (w1_en)    bc_tmp <= crc32_byte_b(bc_tmp, w_data);
            assign buf_crc = bc_main;
            assign sd_req = 1'b0; assign sd_wr_en = 1'b0; assign sd_addr = 23'd0; assign sd_wr_data = 16'd0; assign sd_wr_mask = 2'b11;
        end
    endgenerate
    // ---------------- FIFO 2: correction-file bytes (DATA2) ----------------
    wire [11:0]      p2_off;
    wire [7:0]       p2_data;
    wire             p2_adv_en;
    wire [12:0]      p2_adv_n;
    wire [FIFO_AW:0] dec2_fill;
    wire [31:0]      buf2_fill, buf2_crc;
    generate
        if (WVC == 0) begin : g_nofifo2
            assign f2_free = {(FIFO_AW+1){1'b0}}; assign p2_data = 8'd0; assign dec2_fill = {(FIFO_AW+1){1'b0}};
            assign buf2_fill = 32'd0; assign buf2_crc = 32'hFFFFFFFF;
            assign sd2_req = 1'b0; assign sd2_wr_en = 1'b0; assign sd2_addr = 23'd0; assign sd2_wr_data = 16'd0; assign sd2_wr_mask = 2'b11;
        end else if (SD_FIFO != 0) begin : g_sd2
            stream_byte_fifo_sd #(.AW(FIFO_AW), .RING_AW(SD_RING_AW), .BASE_W(SD2_BASE_W)) u_fifo2 (
                .clk(clk), .rst_n(rst_n), .clear(reset_ev),
                .wr_en(w2_en), .wr_data(w_data), .wr_commit(w2_commit), .wr_abort(f2_abort),
                .free(f2_free),
                .rd_off(p2_off), .rd_data(p2_data), .adv_en(p2_adv_en), .adv_n(p2_adv_n),
                .fill(dec2_fill), .fill_all(buf2_fill), .empty(), .buf_crc(buf2_crc),
                .phys_req(sd2_req), .phys_wr_en(sd2_wr_en), .phys_addr(sd2_addr), .phys_wr_data(sd2_wr_data), .phys_wr_mask(sd2_wr_mask),
                .phys_ready(sd2_ready), .phys_rd_valid(sd2_rd_valid), .phys_rd_data(sd2_rd_data)
            );
        end else begin : g_bram2
            stream_byte_fifo3 #(.AW(FIFO_AW)) u_fifo2 (
                .clk(clk), .rst_n(rst_n), .clear(reset_ev),
                .wr_en(w2_en), .wr_data(w_data), .wr_commit(w2_commit), .wr_abort(f2_abort),
                .free(f2_free),
                .rd_off(p2_off), .rd_data(p2_data), .adv_en(p2_adv_en), .adv_n(p2_adv_n),
                .fill(dec2_fill), .empty()
            );
            assign buf2_fill = {{(31-FIFO_AW){1'b0}}, dec2_fill};
            reg [31:0] bc2_main, bc2_tmp;
            always @(posedge clk or negedge rst_n)
                if (!rst_n) begin bc2_main <= 32'hFFFFFFFF; bc2_tmp <= 32'hFFFFFFFF; end   // (asynchronous reset alone: Quartus refuses a mixed condition)
                else if (reset_ev) begin bc2_main <= 32'hFFFFFFFF; bc2_tmp <= 32'hFFFFFFFF; end
                else if (f2_abort)  bc2_tmp <= bc2_main;
                else if (w2_commit) bc2_main <= bc2_tmp;
                else if (w2_en)     bc2_tmp <= crc32_byte_b(bc2_tmp, w_data);
            assign buf2_crc = bc2_main;
            assign sd2_req = 1'b0; assign sd2_wr_en = 1'b0; assign sd2_addr = 23'd0; assign sd2_wr_data = 16'd0; assign sd2_wr_mask = 2'b11;
        end
    endgenerate

    assign fifo_fill = (buf_fill[31:FIFO_AW+1] != 0) ? {(FIFO_AW+1){1'b1}} : buf_fill[FIFO_AW:0];

    stream_desc_q #(.NS_LOG2(NS_LOG2)) u_dq (
        .clk(clk), .rst_n(rst_n), .clear(reset_ev),
        .wr_start(q_start), .wr_en(q_wr_en), .wr_data(q_wr_data), .wr_commit(q_commit),
        .wr_len(q_len), .wr_abort(q_abort), .has_space(q_space),
        .head_valid(d_head_valid), .head_len(d_head_len),
        .rd_addr(d_rd_addr), .rd_data(d_rd_data), .rel(d_release)
    );

    assign vol_set_ev  = ctl_ev && (ctl_cmd == 8'd6);
    assign vol_set_val = (ctl_arg[7:0] > 8'd23) ? 5'd23 : ctl_arg[4:0];

    // ---------------- CONFIG queue (gapless): a CONFIG takes effect at its track boundary, not when it is received ----------------
    wire        cfg_due, q_cfg_ev, cfg_q_ovf;
    wire [7:0]  q_cfg_mode, q_cfg_bits, q_cfg_ch, q_cfg_flags;
    wire [31:0] q_cfg_rate;
    wire [15:0] q_cfg_ext;
    wire [15:0] blk_done, blk_bad;
    cfg_queue u_cq (
        .clk(clk), .rst_n(rst_n), .clear(reset_ev),
        .in_ev(cfg_ev), .in_mode(cfg_mode), .in_rate(cfg_rate), .in_bits(cfg_bits), .in_ch(cfg_ch), .in_flags(cfg_flags), .in_ext(cfg_ext),
        .blk_in(q_commit), .blk_done(blk_done), .dec_busy(dec_busy_i),
        .due(cfg_due), .apply_ev(q_cfg_ev), .out_mode(q_cfg_mode), .out_rate(q_cfg_rate), .out_bits(q_cfg_bits), .out_ch(q_cfg_ch), .out_flags(q_cfg_flags), .out_ext(q_cfg_ext),
        .ovf(cfg_q_ovf)
    );

    // ---------------- control registers ----------------
    reg         running, paused, ended, prefilled;
    reg [31:0]  prefill_thr;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            running <= 1'b0; paused <= 1'b0; ended <= 1'b0; prefilled <= 1'b0; prefill_thr <= 32'd0;
        end else if (reset_ev) begin
            running <= 1'b0; paused <= 1'b0; ended <= 1'b0; prefilled <= 1'b0; prefill_thr <= 32'd0;
        end else begin
            if (ctl_ev) begin
                case (ctl_cmd)
                    8'd1: begin running <= 1'b1; paused <= 1'b0; prefill_thr <= ctl_arg; end
                    8'd2: paused <= 1'b1;
                    8'd3: paused <= 1'b0;
                    8'd5: ended  <= 1'b1;
                    default: ;
                endcase
            end
            if (ctl_ev && ctl_cmd == 8'd1) prefilled <= 1'b0;
            else if (buf_fill >= prefill_thr) prefilled <= 1'b1;
        end
    end

    wire run_ok = running && !paused && (prefilled || ended) && !block_run && !cfg_due;
    assign state = ended ? 2'd3 : (paused ? 2'd2 : (running ? 2'd1 : 2'd0));

    // ---------------- decoders: WavPack PCM (stream_decoder) or DSD (stream_dsd), chosen by the applied CONFIG (flags bit 2) ----------------
    reg         dsd_mode, dsd_init, dsd_native;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin dsd_mode <= 1'b0; dsd_init <= 1'b0; dsd_native <= 1'b0; end
        else if (reset_ev) begin dsd_mode <= 1'b0; dsd_init <= 1'b0; dsd_native <= 1'b0; end
        else begin
            dsd_init <= q_cfg_ev && q_cfg_flags[2];
            if (q_cfg_ev) begin dsd_mode <= q_cfg_flags[2]; dsd_native <= q_cfg_flags[2] && q_cfg_flags[3]; end
        end
    end
    // end of a native track: the next CONFIG is due, or END came and no descriptor is left (completes a partial word)
    wire dsd_flush = cfg_due || (ended && !d_head_valid);

    wire [10:0] p_dq_addr, s_dq_addr;
    wire        p_dq_rel, s_dq_rel, p_adv_en_p, s_adv_en, p_ov, s_ov, p_bd, s_bd, p_busy, s_busy;
    wire [11:0] p_off_p, s_off;
    wire [12:0] p_adv_n_p, s_adv_n;
    wire [31:0] p_od, s_od, p_cons, s_cons, p_descs, s_descs, p_bdi, s_bdi, p_bdc, s_bdc, p_bdf, s_bdf;
    wire [7:0]  p_bdfl, s_bdfl;
    wire [127:0] p_bdx;               // PCM decoder diagnostics for BLOCK_DONE (DSD blocks report none)
    wire [127:0] bd_ext;
    wire [15:0] p_bdone, s_bdone, p_bbad, s_bbad;
    wire [31:0] p_maxc, p_work, s_maxc, s_work;
    wire [4:0]  p_dbg_st;
    wire [31:0] p_cons2, p_d2crc;

    stream_decoder #(.FIFO_AW(FIFO_AW)) u_dec (
        .clk(clk), .rst_n(rst_n), .clear(reset_ev),
        .ld(reset_ev), .ld_consumed(reset_c), .ld_descs(reset_d),
        .run_ok(run_ok && !dsd_mode),
        .head_valid(d_head_valid && !dsd_mode), .head_len(d_head_len),
        .dq_rd_addr(p_dq_addr), .dq_rd_data(d_rd_data), .dq_release(p_dq_rel),
        .fifo_fill(dec_fill), .fifo_rd_off(p_off_p), .fifo_rd_data(p_data),
        .fifo_adv_en(p_adv_en_p), .fifo_adv_n(p_adv_n_p),
        .fifo2_fill(dec2_fill), .fifo2_rd_off(p2_off), .fifo2_rd_data(p2_data), .fifo2_adv_en(p2_adv_en), .fifo2_adv_n(p2_adv_n),
        .ld_consumed2(reset_c2), .consumed2(p_cons2), .data2_crc(p_d2crc),
        .out_space(out_space), .out_valid(p_ov), .out_data(p_od),
        .consumed_bytes(p_cons), .descs_consumed(p_descs),
        .bd_valid(p_bd), .bd_index(p_bdi), .bd_flags(p_bdfl), .bd_crc(p_bdc), .bd_frames(p_bdf), .bd_ext(p_bdx),
        .blocks_done(p_bdone), .blocks_bad(p_bbad),
        .chunk_ev(chunk_ev), .chunk_bytes(chunk_bytes),
        .busy(p_busy), .dbg_state(p_dbg_st), .max_chunk_clks(p_maxc), .work_clks(p_work)
    );

`ifdef NO_DSD
    // build experiment only (Tang routing bisection): no DSD decoder; DSD streams are not decoded
    assign s_dq_addr = 11'd0; assign s_dq_rel = 1'b0; assign s_off = 12'd0; assign s_adv_en = 1'b0; assign s_adv_n = 13'd0;
    assign s_ov = 1'b0; assign s_od = 32'd0; assign s_cons = 32'd0; assign s_descs = 32'd0; assign s_bd = 1'b0;
    assign s_bdi = 32'd0; assign s_bdfl = 8'd0; assign s_bdc = 32'd0; assign s_bdf = 32'd0; assign s_bdone = 16'd0;
    assign s_bbad = 16'd0; assign s_busy = 1'b0; assign s_work = 32'd0; assign s_maxc = 32'd0;
`else
    stream_dsd #(.FIFO_AW(FIFO_AW)) u_dsd (
        .clk(clk), .rst_n(rst_n), .clear(reset_ev),
        .run_ok(run_ok && dsd_mode),
        .head_valid(d_head_valid && dsd_mode), .head_len(d_head_len),
        .dq_rd_addr(s_dq_addr), .dq_rd_data(d_rd_data), .dq_release(s_dq_rel),
        .fifo_fill(dec_fill), .fifo_rd_off(s_off), .fifo_rd_data(p_data),
        .fifo_adv_en(s_adv_en), .fifo_adv_n(s_adv_n),
        .pcm_init(dsd_init), .pcm_plan(q_cfg_ext[15:8]), .native(dsd_native), .flush(dsd_flush),
        .out_space(out_space_s), .out_valid(s_ov), .out_data(s_od),
        .consumed_bytes(s_cons), .descs_consumed(s_descs),
        .bd_valid(s_bd), .bd_index(s_bdi), .bd_flags(s_bdfl), .bd_crc(s_bdc), .bd_frames(s_bdf),
        .blocks_done(s_bdone), .blocks_bad(s_bbad),
        .busy(s_busy), .work_clks(s_work), .max_block_clks(s_maxc)
    );
`endif

    assign d_rd_addr      = dsd_mode ? s_dq_addr : p_dq_addr;
    assign d_release      = p_dq_rel | s_dq_rel;
    assign p_off          = dsd_mode ? s_off : p_off_p;
    assign p_adv_en       = p_adv_en_p | s_adv_en;
    assign p_adv_n        = s_adv_en ? s_adv_n : p_adv_n_p;
    assign out_valid      = p_ov | s_ov;
    assign out_data       = s_ov ? s_od : p_od;
    assign consumed_bytes = p_cons + s_cons;
    assign descs_consumed = p_descs + s_descs;
    assign bd_valid       = p_bd | s_bd;
    assign bd_index       = s_bd ? s_bdi : p_bdi;
    assign bd_flags       = s_bd ? s_bdfl : p_bdfl;
    assign bd_crc         = s_bd ? s_bdc : p_bdc;
    assign bd_frames      = s_bd ? s_bdf : p_bdf;
    assign bd_ext         = s_bd ? {64'd0, 32'hFFFFFFFF, 32'd0} : p_bdx;
    assign blk_done       = p_bdone + s_bdone;
    assign blk_bad        = p_bbad + s_bbad;
    assign dec_busy_i     = p_busy | s_busy;
    assign max_chunk_clks = dsd_mode ? s_maxc : p_maxc;
    assign work_clks      = dsd_mode ? s_work : p_work;

    // ---------------- output checksum ----------------
    // ---------------- playback path (M5) ----------------
    wire fin = ended && !d_head_valid && !dec_busy;
    m5_play #(.FAMILY(FAMILY), .RING_AW(RING_AW), .START_FILL(START_FILL), .JACK_BITS(JACK_BITS), .NATIVE(NATIVE), .I2S_EXACT(I2S_EXACT), .DUAL(DUAL)) u_play (
        .clk(clk), .rst_n(rst_n), .clear(reset_ev),
        .cfg_ev(q_cfg_ev), .cfg_mode(q_cfg_mode), .cfg_rate(q_cfg_rate), .cfg_bits(q_cfg_bits), .cfg_ch(q_cfg_ch), .cfg_flags(q_cfg_flags),
        .running(running), .fin(fin),
        .out_valid(out_valid & play_mode), .out_data(out_data), .out_space(play_space),
        .play_mode(play_mode), .block_run(block_run), .cfg_ok(), .cfg_refused(cfg_refused_o),
        .clk_aud(clk_aud), .rst_aud_n(rst_aud_n), .clk_dsd(clk_dsd), .rst_dsd_n(rst_dsd_n),
        .i2s_bck(i2s_bck), .i2s_lrck(i2s_lrck), .i2s_sdata(i2s_sdata),
        .vol(vol), .tone_en(tone_en), .dac_l(dac_l), .dac_r(dac_r),
        .play_status(play_status), .play_en_o(play_en_o), .done_o(play_done_o), .under_seen_o(under_seen_o),
        .rate_req_tgl(rate_req_tgl), .rate_req_code(rate_req_code), .rate_ack_tgl(rate_ack_tgl), .fam_sel(fam_sel)
    );
    assign play_mode_o = play_mode;

    function [31:0] crc32_word;
        input [31:0] c;
        input [31:0] d;
        reg   [31:0] x;
        integer i;
        begin
            x = c ^ d;
            for (i = 0; i < 32; i = i + 1)
                x = x[0] ? ((x >> 1) ^ 32'hEDB88320) : (x >> 1);
            crc32_word = x;
        end
    endfunction
    function [31:0] crc32_byte_b;     // one byte (the on-chip buffer's buffer CRC)
        input [31:0] c;
        input [7:0]  d;
        reg   [31:0] x;
        integer i;
        begin
            x = c ^ {24'd0, d};
            for (i = 0; i < 8; i = i + 1)
                x = x[0] ? ((x >> 1) ^ 32'hEDB88320) : (x >> 1);
            crc32_byte_b = x;
        end
    endfunction

    reg [31:0] ocrc;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) ocrc <= 32'hFFFFFFFF;
        else if (reset_ev) ocrc <= 32'hFFFFFFFF;
        else if (out_valid) ocrc <= crc32_word(ocrc, out_data);
    end
    assign data_crc = ocrc;
    assign desc_crc = {blk_bad, blk_done};

    // ---------------- STATUS sender ----------------
    stream_status_tx #(.STATUS_PERIOD(STATUS_PERIOD), .EXT2(WVC), .EXT3(AUX != 0 && WVC != 0), .EXT4(AUX2 != 0 && AUX != 0 && WVC != 0)) u_st (
        .clk(clk), .rst_n(rst_n), .clear(reset_ev),
        .drop_ev(drop_ev), .ping_ev(ping_ev),
        .expected_seq(expected_seq), .flags_ext(flags_ext),
        .consumed_bytes(consumed_bytes), .descs_consumed(descs_consumed),
`ifdef DEC_DEBUG
        .state({p_dbg_st, 1'b0, state}),      // DEC_DEBUG: bits 7..3 = the PCM decoder's state
`else
        .state({6'd0, state}),
`endif
        .fifo_fill(buf_fill),
        .data_crc(data_crc), .desc_crc(desc_crc),
        .frames_ok(frames_ok), .frames_bad(frames_bad), .drop_seq(drop_seq), .drop_ovf(drop_ovf), .play({17'd0, (AUX2 != 0 && AUX != 0 && WVC != 0), (HDMI_AUD != 0), (TEXT_L1 != 0), (AUX != 0 && WVC != 0), (REF != 0), (LINK_USB != 0), (WVC != 0), (DSD256 != 0), 1'b1, 1'b1, 1'b1, 1'b1, 1'b1, (NATIVE != 0), 1'b1, max_chunk_clks, work_clks, play_status}),   // capabilities: bit 14 EDID window in STATUS [100:103], bit 13 HDMI audio, bit 12 Latin-1 text terminal, bit 11 gamepad in STATUS [96:99], bit 10 microSD card reader (DATA_REF / SECTOR_READ), bit 9 USB link, bit 8 correction files (FIFO 2), bit 7 DSD256 (75 MHz builds), bit 6 chunk retry, bit 5 BLOCK_DONE diagnostics, bit 4 buffer CRC, bit 3 frame window, bit 2 silence descriptors, bit 1 native DSD, bit 0 DSD
        .buf_crc(buf_crc),
        .ext2({buf2_crc, p_d2crc, buf2_fill, p_cons2}), .ext3(aux), .ext3_ev(aux_ev), .ext4(aux2),
        .tx_data(st_data), .tx_send(st_send), .tx_busy(tx_busy), .go(go_st), .want(want_st), .sending(act_st)
    );
    // ---------------- sample FIFO + SAMPLES sender ----------------
    // Registered (for 75 MHz timing): the ring's free-space arithmetic and the decoder's chunk decision were one combinational path.
    // One clock of staleness is safe: the free count keeps 8 frames in reserve, and the decoder only writes after its decision.
    // One register per decoder (Tang build): the same value in the same clock, but each copy can sit next to the
    // decoder that compares it (a single shared register was placed across the chip from the PCM decoder: an 11 ns net).
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin out_space_p <= 16'd0; out_space_s <= 16'd0; end
        else begin
            out_space_p <= play_mode ? play_space : sf_space;
            out_space_s <= play_mode ? play_space : sf_space;
        end
    assign out_space = out_space_p;
    wire        sf_rd_en;
    wire [31:0] sf_rd_data;
    stream_sample_fifo #(.AW(SF_AW)) u_sf (
        .clk(clk), .rst_n(rst_n), .clear(reset_ev),
        .wr_en(out_valid & ~play_mode), .wr_data(out_data),
        .rd_en(sf_rd_en), .rd_data(sf_rd_data),
        .count(sf_count), .free(sf_space), .overflow(sf_ovf)
    );

    wire [7:0] sm_data, bd_data;
    wire       sm_send, bd_send, want_sm, want_bd, act_sm, act_bd, go_sm, go_bd;
    stream_samples_tx #(.SW(SF_AW+1), .MINW(MINW), .MAXW(MAXW), .FLUSH(FLUSH)) u_sm (
        .clk(clk), .rst_n(rst_n), .clear(reset_ev), .count(sf_count),
        .sf_rd_en(sf_rd_en), .sf_rd_data(sf_rd_data),
        .go(go_sm), .want(want_sm), .sending(act_sm),
        .tx_data(sm_data), .tx_send(sm_send), .tx_busy(tx_busy)
    );

    // ---------------- BLOCK_DONE sender ----------------
    stream_bd_tx #(.EXT(1)) u_bd (
        .clk(clk), .rst_n(rst_n), .clear(reset_ev),
        .bd_valid(bd_valid), .bd_index(bd_index), .bd_flags(bd_flags), .bd_crc(bd_crc), .bd_frames(bd_frames), .bd_ext(bd_ext),
        .go(go_bd), .want(want_bd), .sending(act_bd),
        .tx_data(bd_data), .tx_send(bd_send), .tx_busy(tx_busy), .overflow(bd_ovf)
    );

    // ---------------- REF: the microSD card reader ----------------
    wire [7:0] sc_data;
    wire       sc_send, want_sc, act_sc, go_sc;
    generate
        if (REF != 0) begin : g_ref
            sd_ref #(.AW(FIFO_AW), .SLOW_HALF(SDC_SLOW_HALF), .FAST_HALF(SDC_FAST_HALF), .RETRY(SDC_RETRY)) u_ref (
                .clk(clk), .rst_n(rst_n), .clear(reset_ev),
                .ref_ev(ref_ev), .ref_fifo(ref_fifo), .ref_lba(ref_lba), .ref_skip(ref_skip), .ref_len(ref_len), .ref_space(ref_space),
                .sread_ev(sread_ev), .sread_lba(sread_lba), .sread_n(sread_n),
                .f1_wr_en(x1_wr), .f2_wr_en(x2_wr), .f_wr_data(x_wr_data), .f1_commit(x1_commit), .f2_commit(x2_commit),
                .f1_free(f_free), .f2_free(f2_free),
                .go(go_sc), .want(want_sc), .sending(act_sc), .tx_data(sc_data), .tx_send(sc_send), .tx_busy(tx_busy),
                .sd_sck(sdc_sck), .sd_mosi(sdc_mosi), .sd_cs(sdc_cs), .sd_miso(sdc_miso),
                .card_ready(), .refs_done(), .ref_bytes(), .card_errors(), .last_error()
            );
        end else begin : g_noref
            assign ref_space = 1'b0;
            assign x1_wr = 1'b0; assign x2_wr = 1'b0; assign x_wr_data = 8'd0; assign x1_commit = 1'b0; assign x2_commit = 1'b0;
            assign want_sc = 1'b0; assign act_sc = 1'b0; assign sc_data = 8'd0; assign sc_send = 1'b0;
            assign sdc_sck = 1'b0; assign sdc_mosi = 1'b1; assign sdc_cs = 1'b1;
        end
    endgenerate

    // ---------------- transmit arbiter: one whole frame at a time ----------------
    reg  [2:0] own;
    reg        seen;
    reg  [4:0] wd;
    reg  [1:0] rel;
    wire act = (own == 3'd1) ? act_st : (own == 3'd2) ? act_bd : (own == 3'd4) ? act_sc : act_sm;
    assign go_st = (own == 3'd1);
    assign go_bd = (own == 3'd2);
    assign go_sm = (own == 3'd3);
    assign go_sc = (own == 3'd4);
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin own <= 3'd0; seen <= 1'b0; wd <= 5'd0; rel <= 2'd0; end
        else if (own == 3'd0) begin
            seen <= 1'b0; wd <= 5'd0; rel <= 2'd0;
            if (want_st)      own <= 3'd1;
            else if (want_bd) own <= 3'd2;
            else if (want_sc) own <= 3'd4;
            else if (want_sm) own <= 3'd3;
        end else begin
            wd <= wd + 1'b1;
            if (act) begin seen <= 1'b1; rel <= 2'd0; end
            else if (seen) begin
                rel <= rel + 1'b1;
                if (rel == 2'd3) own <= 3'd0;
            end
            if (!seen && wd == 5'd31) own <= 3'd0;       // sender never started: give up the grant
        end
    end
    assign tx_data = (own == 3'd1) ? st_data : (own == 3'd2) ? bd_data : (own == 3'd4) ? sc_data : sm_data;
    assign tx_send = st_send | bd_send | sm_send | sc_send;
endmodule
