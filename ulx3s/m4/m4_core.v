// SPDX-License-Identifier: BSD-3-Clause
// m4_core.v
//
// Milestone M4 core = m3_core (transport + streaming decoder) with a real output sink:
//   decoded words -> sample FIFO (BRAM) -> SAMPLES frames (0x83) to the PC
//   BLOCK_DONE records -> BD queue -> BD frames (0x82) to the PC
//   STATUS frames (0x81).
// One UART transmit port is shared by the three senders; a small arbiter grants it to one whole
// frame at a time (priority STATUS > BD > SAMPLES).  The decoder's out_space is the sample FIFO's
// free word count, so a slow uplink simply makes the decoder wait (no samples are ever lost).
//
// STATUS flags_ext (byte 2 of the payload, bits 7:1): bits 5:1 come from the top level
// (rx_ovf, tx_ovf, framing error, pll locked, tx fifo was full), bit 6 = BD queue overflowed,
// bit 7 = sample FIFO overflowed (both must stay 0).
// STATUS data_crc = raw CRC-32 over all output words (4 LE bytes each); desc_crc = {blocks_bad, blocks_done}.
module m4_core #(
    parameter FIFO_AW        = 16,
    parameter NS_LOG2        = 2,
    parameter RX_TIMEOUT     = 50000,
    parameter STATUS_PERIOD  = 250000,
    parameter SF_AW          = 12,       // sample FIFO depth 2**SF_AW words (must be >= the largest chunk output)
    parameter MINW           = 64,
    parameter MAXW           = 128,
    parameter FLUSH          = 25000
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        rx_valid,
    input  wire [7:0]  rx_data,
    output wire [7:0]  tx_data,
    output wire        tx_send,
    input  wire        tx_busy,
    input  wire [5:1]  flags_ext5,
    // observation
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
    output wire        dec_busy,
    output wire [FIFO_AW:0] fifo_free_o,
    output wire        dq_has_space_o,
    output wire [SF_AW:0] sf_count,
    output wire        bd_ovf,
    output wire        sf_ovf
);
    wire [7:0]  st_data;
    wire        st_send, want_st, act_st, go_st;
    wire [15:0] out_space;
    wire [31:0] out_data;
    wire [7:1]  flags_ext = {sf_ovf, bd_ovf, flags_ext5};
    // ---------------- frame receiver ----------------
    wire         f_wr_en, f_commit, f_abort;
    wire [7:0]   f_wr_data;
    wire [FIFO_AW:0] f_free;
    wire         q_start, q_wr_en, q_commit, q_abort, q_space;
    wire [7:0]   q_wr_data;
    wire [11:0]  q_len;
    wire         ping_ev, reset_ev, cfg_ev, ctl_ev, drop_ev;
    wire [31:0]  reset_c, reset_d, ctl_arg;
    wire [7:0]   ctl_cmd;

    stream_frame_rx #(.FIFO_AW(FIFO_AW), .RX_TIMEOUT(RX_TIMEOUT)) u_rx (
        .clk(clk), .rst_n(rst_n), .rx_valid(rx_valid), .rx_data(rx_data),
        .fifo_wr_en(f_wr_en), .fifo_wr_data(f_wr_data), .fifo_commit(f_commit), .fifo_abort(f_abort),
        .fifo_free(f_free),
        .dq_wr_start(q_start), .dq_wr_en(q_wr_en), .dq_wr_data(q_wr_data), .dq_commit(q_commit),
        .dq_len(q_len), .dq_abort(q_abort), .dq_has_space(q_space),
        .ping_ev(ping_ev), .reset_ev(reset_ev), .reset_c(reset_c), .reset_d(reset_d),
        .cfg_ev(cfg_ev), .ctl_ev(ctl_ev), .ctl_cmd(ctl_cmd), .ctl_arg(ctl_arg), .drop_ev(drop_ev),
        .expected_seq(expected_seq), .frames_ok(frames_ok), .frames_bad(frames_bad),
        .drop_seq(drop_seq), .drop_ovf(drop_ovf)
    );
    assign drop_ev_o = drop_ev;
    assign fifo_free_o = f_free;
    assign dq_has_space_o = q_space;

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

    stream_byte_fifo3 #(.AW(FIFO_AW)) u_fifo (
        .clk(clk), .rst_n(rst_n), .clear(reset_ev),
        .wr_en(f_wr_en), .wr_data(f_wr_data), .wr_commit(f_commit), .wr_abort(f_abort),
        .free(f_free),
        .rd_off(p_off), .rd_data(p_data), .adv_en(p_adv_en), .adv_n(p_adv_n),
        .fill(fifo_fill), .empty(c_empty)
    );

    stream_desc_q #(.NS_LOG2(NS_LOG2)) u_dq (
        .clk(clk), .rst_n(rst_n), .clear(reset_ev),
        .wr_start(q_start), .wr_en(q_wr_en), .wr_data(q_wr_data), .wr_commit(q_commit),
        .wr_len(q_len), .wr_abort(q_abort), .has_space(q_space),
        .head_valid(d_head_valid), .head_len(d_head_len),
        .rd_addr(d_rd_addr), .rd_data(d_rd_data), .rel(d_release)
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
            else if ({{(31-FIFO_AW){1'b0}}, fifo_fill} >= prefill_thr) prefilled <= 1'b1;
        end
    end

    wire run_ok = running && !paused && (prefilled || ended);
    assign state = ended ? 2'd3 : (paused ? 2'd2 : (running ? 2'd1 : 2'd0));

    // ---------------- decoder ----------------
    wire [15:0] blk_done, blk_bad;
    stream_decoder #(.FIFO_AW(FIFO_AW)) u_dec (
        .clk(clk), .rst_n(rst_n), .clear(reset_ev),
        .ld(reset_ev), .ld_consumed(reset_c), .ld_descs(reset_d),
        .run_ok(run_ok),
        .head_valid(d_head_valid), .head_len(d_head_len),
        .dq_rd_addr(d_rd_addr), .dq_rd_data(d_rd_data), .dq_release(d_release),
        .fifo_fill(fifo_fill), .fifo_rd_off(p_off), .fifo_rd_data(p_data),
        .fifo_adv_en(p_adv_en), .fifo_adv_n(p_adv_n),
        .fifo2_fill({(FIFO_AW+1){1'b0}}), .fifo2_rd_off(), .fifo2_rd_data(8'd0), .fifo2_adv_en(), .fifo2_adv_n(), .ld_consumed2(32'd0), .consumed2(), .data2_crc(),
        .out_space(out_space), .out_valid(out_valid), .out_data(out_data),
        .consumed_bytes(consumed_bytes), .descs_consumed(descs_consumed),
        .bd_valid(bd_valid), .bd_index(bd_index), .bd_flags(bd_flags), .bd_crc(bd_crc), .bd_frames(bd_frames),
        .blocks_done(blk_done), .blocks_bad(blk_bad),
        .chunk_ev(chunk_ev), .chunk_bytes(chunk_bytes),
        .busy(dec_busy), .dbg_state(), .max_chunk_clks(max_chunk_clks)
    );

    // ---------------- output checksum ----------------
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

    reg [31:0] ocrc;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) ocrc <= 32'hFFFFFFFF;
        else if (reset_ev) ocrc <= 32'hFFFFFFFF;
        else if (out_valid) ocrc <= crc32_word(ocrc, out_data);
    end
    assign data_crc = ocrc;
    assign desc_crc = {blk_bad, blk_done};

    // ---------------- STATUS sender ----------------
    stream_status_tx #(.STATUS_PERIOD(STATUS_PERIOD)) u_st (
        .buf_crc(32'd0),
        .clk(clk), .rst_n(rst_n), .clear(reset_ev),
        .drop_ev(drop_ev), .ping_ev(ping_ev),
        .expected_seq(expected_seq), .flags_ext(flags_ext),
        .consumed_bytes(consumed_bytes), .descs_consumed(descs_consumed),
        .state({6'd0, state}), .fifo_fill({{(31-FIFO_AW){1'b0}}, fifo_fill}),
        .data_crc(data_crc), .desc_crc(desc_crc),
        .frames_ok(frames_ok), .frames_bad(frames_bad), .drop_seq(drop_seq), .drop_ovf(drop_ovf),
        .tx_data(st_data), .tx_send(st_send), .tx_busy(tx_busy), .go(go_st), .want(want_st), .sending(act_st)
    );
    // ---------------- sample FIFO + SAMPLES sender ----------------
    wire        sf_rd_en;
    wire [31:0] sf_rd_data;
    stream_sample_fifo #(.AW(SF_AW)) u_sf (
        .clk(clk), .rst_n(rst_n), .clear(reset_ev),
        .wr_en(out_valid), .wr_data(out_data),
        .rd_en(sf_rd_en), .rd_data(sf_rd_data),
        .count(sf_count), .free(out_space), .overflow(sf_ovf)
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
    stream_bd_tx u_bd (
        .clk(clk), .rst_n(rst_n), .clear(reset_ev),
        .bd_valid(bd_valid), .bd_index(bd_index), .bd_flags(bd_flags), .bd_crc(bd_crc), .bd_frames(bd_frames), .bd_ext(128'd0),
        .go(go_bd), .want(want_bd), .sending(act_bd),
        .tx_data(bd_data), .tx_send(bd_send), .tx_busy(tx_busy), .overflow(bd_ovf)
    );

    // ---------------- transmit arbiter: one whole frame at a time ----------------
    reg  [1:0] own;                         // 0 none, 1 STATUS, 2 BD, 3 SAMPLES
    reg        seen;
    reg  [4:0] wd;
    reg  [1:0] rel;
    wire act = (own == 2'd1) ? act_st : (own == 2'd2) ? act_bd : act_sm;
    assign go_st = (own == 2'd1);
    assign go_bd = (own == 2'd2);
    assign go_sm = (own == 2'd3);
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin own <= 2'd0; seen <= 1'b0; wd <= 5'd0; rel <= 2'd0; end
        else if (own == 2'd0) begin
            seen <= 1'b0; wd <= 5'd0; rel <= 2'd0;
            if (want_st)      own <= 2'd1;
            else if (want_bd) own <= 2'd2;
            else if (want_sm) own <= 2'd3;
        end else begin
            wd <= wd + 1'b1;
            if (act) begin seen <= 1'b1; rel <= 2'd0; end
            else if (seen) begin
                rel <= rel + 1'b1;                       // keep the mux for 3 more cycles so the last byte gets out
                if (rel == 2'd3) own <= 2'd0;
            end
            if (!seen && wd == 5'd31) own <= 2'd0;       // sender never started: give up the grant
        end
    end
    assign tx_data = (own == 2'd1) ? st_data : (own == 2'd2) ? bd_data : sm_data;
    assign tx_send = st_send | bd_send | sm_send;
endmodule
