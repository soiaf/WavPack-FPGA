// SPDX-License-Identifier: BSD-3-Clause
// gw_decorr_pipe.v   the decode core with decorrelation as a term pipeline
//
// Replaces gw_decorr_fusion_general3 (same ports, plus stage_commit / commit_busy): instead of running each term over the whole
// chunk after entropy decoding, 16 universal stages (decorr_stage.v, one term each) take the frames while the entropy decoder
// is still producing them:
//   entropy decoder -> its output memory (read while decoding, RD_STREAM) -> feeder -> stage 0 -> ... -> stage 15 -> writer
//   -> gw_postproc_stream (PP_STREAM = 1, the default: post-processing as one more pipeline step) -> its output memory, read by
//   stream_decoder.  PP_STREAM = 0: final_stage_buf / corr_mem, then gw_postproc after the pipeline, as the old core.
// A frame (stereo pair or mono value) moves one stage per slot of 4 clocks; stages at index >= num_terms pass it on unchanged.
// So decorrelation costs about 4 clocks per frame in parallel with entropy decoding (at least about 30 clocks per frame
// outside zero runs), plus about 70 clocks per chunk to drain, however many terms there are (the old core's seed copy, shared
// sample buffer, per-stage history loads / stores and final read-out are not needed).
// The feeder takes frame k once the entropy decoder has written both of its corrections (each value's correction is written
// with or after the value itself, so that also covers the values). Hybrid lossless: corrections travel with the frame
// (CROSS_DECORR changes them in -1 / -2 stages) to the post-processing.
// Stage state: cfg_wr_* writes each stage's committed state (fields 0..19). Each call loads it into the stages (20
// clocks, during the entropy decoder's start); stage_commit (after a good chunk) writes the working state back (18 clocks); commit_busy is high meanwhile. A chunk that is decoded again (window retry)
// therefore starts from the same state. cfg_rd_data is not provided (0).
// Error and empty-call behaviour is the old core's: an entropy error ends the call at once (no post-processing, so muted / crc
// keep their previous values), sample_count 0 does nothing.

module gw_decorr_pipe #(
    parameter MAX_BYTES   = 4096,
    parameter MAX_SAMPLES = 4096,
    parameter MAX_NTERMS  = 16,
    parameter SAMPLE_MEM  = 0,
    parameter BRAM_DEPTH_LOG2 = $clog2(MAX_SAMPLES),
    parameter LOGICAL_ADDR_WIDTH = 22,
    parameter PP_STREAM = 1             // 1: post-processing as the pipeline's last stage (gw_postproc_stream), 0: gw_postproc after it
) (
    input  wire clk,
    input  wire rst_n,

    input  wire                        buf_wr_en,
    input  wire [$clog2(MAX_BYTES)-1:0] buf_wr_addr,
    input  wire [7:0]                  buf_wr_data,

    input  wire                        start,
    input  wire [$clog2(MAX_SAMPLES):0] sample_count,
    input  wire                        mono,
    input  wire                        hybrid_flag, hybrid_bitrate, hybrid_balance,
    input  wire [$clog2(MAX_BYTES)-1:0] start_byte_addr,
    input  wire [$clog2(MAX_BYTES)-1:0] ring_base, ring2_base,     // window starts in the byte buffers
    input  wire [3:0]                  start_bit_offset,
    input  wire [15:0]                 start_sr_value,
    input  wire [$clog2(MAX_BYTES):0]  valid_byte_count,

    input  wire                        buf2_wr_en,
    input  wire [$clog2(MAX_BYTES)-1:0] buf2_wr_addr,
    input  wire [7:0]                  buf2_wr_data,
    input  wire                        wvc_mode,
    input  wire                        wvc_rd,
    input  wire                        cross_decorr, shape_en, new_shape,
    input  wire [3:0]                  start2_bit_offset,
    input  wire [15:0]                 start2_sr_value,
    input  wire [$clog2(MAX_BYTES):0]  valid2_byte_count,
    input  wire [31:0]                 crc2_in,
    output wire [$clog2(MAX_BYTES):0]  end2_byte_addr,
    output wire [3:0]                  end2_bit_offset,
    output wire [15:0]                 end2_sr_value,
    output wire [31:0]                 crc2_out,
    input  wire signed [31:0]          shape_delta0, shape_delta1,
    input  wire signed [31:0]          shape_err_in0, shape_err_in1, shape_acc_in0, shape_acc_in1,
    output wire signed [31:0]          shape_err_out0, shape_err_out1, shape_acc_out0, shape_acc_out1,

    input  wire [31:0] c0_median0_in, c0_median1_in, c0_median2_in,
    input  wire [31:0] c1_median0_in, c1_median1_in, c1_median2_in,
    input  wire        holding_one_in, holding_zero_in,
    input  wire [31:0] zeros_acc_in,
    input  wire signed [31:0] c0_error_limit_in, c1_error_limit_in,
    input  wire [31:0] c0_slow_level_in, c1_slow_level_in,
    input  wire signed [31:0] bitrate_delta0_in, bitrate_delta1_in,
    input  wire signed [31:0] bitrate_acc0_in, bitrate_acc1_in,

    output wire [31:0] c0_median0_out, c0_median1_out, c0_median2_out,
    output wire [31:0] c1_median0_out, c1_median1_out, c1_median2_out,
    output wire        holding_one_out, holding_zero_out,
    output wire [31:0] zeros_acc_out,
    output wire signed [31:0] c0_error_limit_out, c1_error_limit_out,
    output wire [31:0] c0_slow_level_out, c1_slow_level_out,
    output wire signed [31:0] bitrate_acc0_out, bitrate_acc1_out,

    input  wire [4:0]          num_terms,
    input  wire                cfg_wr_en,
    input  wire [3:0]          cfg_wr_stage,
    input  wire [4:0]          cfg_wr_field,
    input  wire signed [31:0]  cfg_wr_data,
    input  wire [3:0]          cfg_rd_stage,
    input  wire [4:0]          cfg_rd_field,
    output reg  signed [31:0]  cfg_rd_data,
    input  wire                stage_commit,
    output wire                commit_busy,

    output reg  done,
    output reg  busy,
    output wire error,
    output wire [2:0] error_code,

    output wire [4:0] debug_dc_state,

    output wire [15:0] debug_copy_addr,
    output wire        debug_hostbus_rd_valid,
    output wire        debug_hostbus_rd_req,

    output wire [$clog2(MAX_BYTES):0] end_byte_addr,
    output wire [3:0]                 end_bit_offset,
    output wire [15:0]                end_sr_value,

    input  wire [$clog2(MAX_SAMPLES)-1:0] out_rd_addr,
    output wire signed [31:0]             out_rd_data,

    input  wire                           dbg_final_rd_en,
    input  wire [$clog2(MAX_SAMPLES)-1:0] dbg_final_rd_addr,
    output wire signed [31:0]             dbg_final_rd_data,

    output wire [15:0]                    dbg_final_wr_count,

    input  wire        joint_stereo, false_stereo,
    input  wire        float_mode,
    input  wire signed [7:0] float_shift_amount,
    input  wire        int32_per_value_mode,
    input  wire [7:0]  int32_zeros, int32_ones, int32_dups,
    input  wire [4:0]  shift,
    input  wire signed [31:0] mute_limit,
    input  wire signed [31:0] min_value, max_value, min_shifted, max_shifted,
    input  wire signed [31:0] crc_in,
    output wire signed [31:0] crc_out,
    output wire        muted,
    output wire [15:0] mute_position,
    output wire [31:0] mute_value,

    output wire        sample_mem_oor,

    output wire                         sdram_phys_req,
    output wire                         sdram_phys_wr_en,
    output wire [LOGICAL_ADDR_WIDTH:0]  sdram_phys_addr,
    output wire [15:0]                  sdram_phys_wr_data,
    output wire [1:0]                   sdram_phys_wr_mask,
    input  wire                         sdram_phys_ready,
    input  wire                         sdram_phys_rd_valid,
    input  wire [15:0]                  sdram_phys_rd_data
);
    localparam AW = $clog2(MAX_SAMPLES);
    localparam NS = 16;                                   // physical stages (= the most terms a block can have)

    // ---------------------------------------------------------------- entropy decoder
    reg               gw_start;
    wire              gw_done, gw_busy;
    reg  [AW-1:0]     f_rd_addr;
    wire signed [31:0] e_q;
    wire              e_corr_wr_en;
    wire [AW-1:0]     e_corr_wr_addr;
    wire signed [31:0] e_corr_wr_data;

    gw_decoder_common #(.MAX_BYTES(MAX_BYTES), .MAX_SAMPLES(MAX_SAMPLES), .RD_STREAM(1)) u_entropy (
        .clk(clk), .rst_n(rst_n),
        .buf_wr_en(buf_wr_en), .buf_wr_addr(buf_wr_addr), .buf_wr_data(buf_wr_data),
        .start(gw_start), .sample_count(sample_count), .mono(mono),
        .hybrid_flag(hybrid_flag), .hybrid_bitrate(hybrid_bitrate), .hybrid_balance(hybrid_balance),
        .start_byte_addr(start_byte_addr), .ring_base(ring_base), .ring2_base(ring2_base),
        .start_bit_offset(start_bit_offset), .start_sr_value(start_sr_value),
        .valid_byte_count(valid_byte_count),
        .c0_median0_in(c0_median0_in), .c0_median1_in(c0_median1_in), .c0_median2_in(c0_median2_in),
        .c1_median0_in(c1_median0_in), .c1_median1_in(c1_median1_in), .c1_median2_in(c1_median2_in),
        .holding_one_in(holding_one_in), .holding_zero_in(holding_zero_in), .zeros_acc_in(zeros_acc_in),
        .c0_error_limit_in(c0_error_limit_in), .c1_error_limit_in(c1_error_limit_in),
        .c0_slow_level_in(c0_slow_level_in), .c1_slow_level_in(c1_slow_level_in),
        .bitrate_delta0_in(bitrate_delta0_in), .bitrate_delta1_in(bitrate_delta1_in),
        .bitrate_acc0_in(bitrate_acc0_in), .bitrate_acc1_in(bitrate_acc1_in),
        .c0_median0_out(c0_median0_out), .c0_median1_out(c0_median1_out), .c0_median2_out(c0_median2_out),
        .c1_median0_out(c1_median0_out), .c1_median1_out(c1_median1_out), .c1_median2_out(c1_median2_out),
        .holding_one_out(holding_one_out), .holding_zero_out(holding_zero_out), .zeros_acc_out(zeros_acc_out),
        .c0_error_limit_out(c0_error_limit_out), .c1_error_limit_out(c1_error_limit_out),
        .c0_slow_level_out(c0_slow_level_out), .c1_slow_level_out(c1_slow_level_out),
        .bitrate_acc0_out(bitrate_acc0_out), .bitrate_acc1_out(bitrate_acc1_out),
        .done(gw_done), .busy(gw_busy), .error(error), .error_code(error_code),
        .end_byte_addr(end_byte_addr), .end_bit_offset(end_bit_offset), .end_sr_value(end_sr_value),
        .out_rd_addr(f_rd_addr), .out_rd_data(e_q),
        .buf2_wr_en(buf2_wr_en), .buf2_wr_addr(buf2_wr_addr), .buf2_wr_data(buf2_wr_data),
        .wvc_rd(wvc_rd && wvc_mode), .start2_bit_offset(start2_bit_offset), .start2_sr_value(start2_sr_value),
        .valid2_byte_count(valid2_byte_count), .crc2_in(crc2_in),
        .end2_byte_addr(end2_byte_addr), .end2_bit_offset(end2_bit_offset), .end2_sr_value(end2_sr_value), .crc2_out(crc2_out),
        .corr_wr_en(e_corr_wr_en), .corr_wr_addr(e_corr_wr_addr), .corr_wr_data(e_corr_wr_data)
    );

    // the entropy decoder's corrections, in arrival order (the count tells the feeder how far it may read)
    reg signed [31:0] cin_mem [0:MAX_SAMPLES-1];
    reg signed [31:0] cin_q;
    always @(posedge clk) begin
        if (e_corr_wr_en) cin_mem[e_corr_wr_addr] <= e_corr_wr_data;
        cin_q <= cin_mem[f_rd_addr];
    end

    // ---------------------------------------------------------------- the stages
    reg  [1:0]  ph;                                       // slot phase, free-running
    reg         st_clr, st_load;
    reg         fv;
    reg  signed [31:0] fa, fb, fca, fcb;
    wire [NS:0] sv;
    wire signed [31:0] sa [0:NS], sb [0:NS], sca [0:NS], scb [0:NS];
    wire [NS-1:0] s_cbusy;
    wire cross_en = wvc_mode && cross_decorr && !mono;
    assign sv[0] = fv; assign sa[0] = fa; assign sb[0] = fb; assign sca[0] = fca; assign scb[0] = fcb;
    genvar g;
    generate for (g = 0; g < NS; g = g + 1) begin : stg
        decorr_stage u_st (.clk(clk), .rst_n(rst_n), .ph(ph), .clr(st_clr), .en(g < num_terms), .mono(mono), .cross_en(cross_en),
            .cfg_we(cfg_wr_en && (cfg_wr_stage == g)), .cfg_field(cfg_wr_field), .cfg_data(cfg_wr_data),
            .load(st_load), .commit(stage_commit), .cbusy(s_cbusy[g]),
            .in_v(sv[g]), .in_a(sa[g]), .in_b(sb[g]), .in_ca(sca[g]), .in_cb(scb[g]),
            .out_v(sv[g + 1]), .out_a(sa[g + 1]), .out_b(sb[g + 1]), .out_ca(sca[g + 1]), .out_cb(scb[g + 1]));
    end endgenerate
    assign commit_busy = |s_cbusy;
    always @(posedge clk) cfg_rd_data <= 32'sd0;

    localparam S_IDLE = 3'd0, S_RUN_ENTROPY = 3'd1, S_RUN = 3'd2, S_RUN_POSTPROC = 3'd3, S_WAIT_POSTPROC = 3'd4,
               S_DONE = 3'd5, S_ERROR = 3'd6;
    reg  [2:0]  state;

    // ---------------------------------------------------------------- writer: the last stage's frames into final_stage_buf / corr_mem
    reg               wv;
    reg signed [31:0] wa, wb, wca, wcb;
    reg  [AW:0]       wp;                                 // next word
    reg  [AW:0]       fo;                                 // frames written
    wire              fsb_we   = wv && ((ph == 2'd1) || (ph == 2'd2 && !mono));
    wire [AW-1:0]     fsb_addr = wp[AW-1:0] + ((ph == 2'd2) ? 1'b1 : 1'b0);
    wire signed [31:0] fsb_d   = (ph == 2'd2) ? wb : wa;
    wire signed [31:0] fsb_cd  = (ph == 2'd2) ? wcb : wca;

    reg  [15:0] units;
    reg         postproc_start, pp_publish;
    wire        postproc_done;
    wire [15:0] pp_n;
    wire        pp_start = (state == S_IDLE) && start;
    generate if (PP_STREAM) begin : g_pps
        gw_postproc_stream #(.MAX_SAMPLES(MAX_SAMPLES)) u_postproc (
            .clk(clk), .rst_n(rst_n), .start(pp_start), .publish(pp_publish),
            .in_v(wv && (ph == 2'd1)), .in_a(wa), .in_b(wb), .in_ca(wca), .in_cb(wcb), .n_out(pp_n),
            .mono(mono), .joint_stereo(joint_stereo), .false_stereo(false_stereo), .hybrid_flag(hybrid_flag),
            .float_mode(float_mode), .float_shift_amount(float_shift_amount),
            .int32_per_value_mode(int32_per_value_mode),
            .int32_zeros(int32_zeros), .int32_ones(int32_ones), .int32_dups(int32_dups),
            .shift(shift),
            .mute_limit(mute_limit),
            .min_value(min_value), .max_value(max_value), .min_shifted(min_shifted), .max_shifted(max_shifted),
            .wvc_mode(wvc_mode), .shape_en(shape_en), .new_shape(new_shape),
            .shape_delta0(shape_delta0), .shape_delta1(shape_delta1),
            .shape_err_in0(shape_err_in0), .shape_err_in1(shape_err_in1), .shape_acc_in0(shape_acc_in0), .shape_acc_in1(shape_acc_in1),
            .shape_err_out0(shape_err_out0), .shape_err_out1(shape_err_out1), .shape_acc_out0(shape_acc_out0), .shape_acc_out1(shape_acc_out1),
            .crc_in(crc_in), .crc_out(crc_out), .muted(muted), .mute_position(mute_position), .mute_value(mute_value),
            .out_rd_addr(out_rd_addr), .out_rd_data(out_rd_data)
        );
        assign postproc_done = 1'b0;
        assign dbg_final_rd_data = 32'sd0;
    end else begin : g_ppb
        reg signed [31:0] final_stage_buf [0:MAX_SAMPLES-1];
        reg signed [31:0] final_stage_rd_data;
        reg signed [31:0] corr_mem [0:MAX_SAMPLES-1];
        reg signed [31:0] corr_q;
        wire [AW-1:0] postproc_in_rd_addr;
        wire [AW-1:0] final_rd_addr = dbg_final_rd_en ? dbg_final_rd_addr : postproc_in_rd_addr;
        always @(posedge clk) begin
            if (fsb_we) final_stage_buf[fsb_addr] <= fsb_d;
            final_stage_rd_data <= final_stage_buf[final_rd_addr];
        end
        always @(posedge clk) begin
            if (fsb_we) corr_mem[fsb_addr] <= fsb_cd;
            corr_q <= corr_mem[postproc_in_rd_addr];
        end
        assign dbg_final_rd_data = final_stage_rd_data;
        wire postproc_busy;
        gw_postproc #(.SAMPLE_WIDTH(32), .MAX_SAMPLES(MAX_SAMPLES)) u_postproc (
            .clk(clk), .rst_n(rst_n),
            .start(postproc_start), .unit_count(units),
            .mono(mono), .joint_stereo(joint_stereo), .false_stereo(false_stereo), .hybrid_flag(hybrid_flag),
            .float_mode(float_mode), .float_shift_amount(float_shift_amount),
            .int32_per_value_mode(int32_per_value_mode),
            .int32_zeros(int32_zeros), .int32_ones(int32_ones), .int32_dups(int32_dups),
            .shift(shift),
            .mute_limit(mute_limit),
            .min_value(min_value), .max_value(max_value), .min_shifted(min_shifted), .max_shifted(max_shifted),
            .wvc_mode(wvc_mode), .shape_en(shape_en), .new_shape(new_shape),
            .shape_delta0(shape_delta0), .shape_delta1(shape_delta1),
            .shape_err_in0(shape_err_in0), .shape_err_in1(shape_err_in1), .shape_acc_in0(shape_acc_in0), .shape_acc_in1(shape_acc_in1),
            .shape_err_out0(shape_err_out0), .shape_err_out1(shape_err_out1), .shape_acc_out0(shape_acc_out0), .shape_acc_out1(shape_acc_out1),
            .in_c_rd_data(corr_q),
            .crc_in(crc_in), .crc_out(crc_out), .muted(muted), .mute_position(mute_position), .mute_value(mute_value),
            .done(postproc_done), .busy(postproc_busy),
            .in_rd_addr(postproc_in_rd_addr), .in_rd_data(final_stage_rd_data),
            .out_rd_addr(out_rd_addr), .out_rd_data(out_rd_data)
        );
        assign pp_n = 16'd0;
    end endgenerate
    assign dbg_final_wr_count = {{(15-AW){1'b0}}, wp};

    // ---------------------------------------------------------------- control
    reg         ent_done, frd;
    reg  [AW:0] rp, ccnt;                                 // feeder's next word; corrections written so far
    reg  [AW:0] nfed;                                     // frames fed
    wire [AW:0] wpf = mono ? 1 : 2;
    wire        feed_ok = (state == S_RUN) && !commit_busy && (nfed < units) && (ccnt >= rp + wpf);
    wire        pipe_busy = (state == S_RUN);             // (sd_tb's profile)
    wire        pp_busy   = (state == S_RUN_POSTPROC) || (state == S_WAIT_POSTPROC);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE; done <= 1'b0; busy <= 1'b0; gw_start <= 1'b0; postproc_start <= 1'b0; pp_publish <= 1'b0;
            ph <= 2'd0; st_clr <= 1'b0; st_load <= 1'b0; fv <= 1'b0; frd <= 1'b0; wv <= 1'b0;
            ent_done <= 1'b0; rp <= 0; ccnt <= 0; nfed <= 0; wp <= 0; fo <= 0; units <= 16'd0; f_rd_addr <= 0;
        end else begin
            ph <= ph + 2'd1;
            gw_start <= 1'b0; postproc_start <= 1'b0; pp_publish <= 1'b0; done <= 1'b0; st_clr <= 1'b0; st_load <= 1'b0;

            // corrections written by the entropy decoder (one per value, in order)
            if (state == S_IDLE) ccnt <= 0;
            else if (e_corr_wr_en) ccnt <= ccnt + 1'b1;

            // feeder: frame (rp, rp + 1) read at ph 0 / 1, presented to stage 0 from ph 3 (it latches at the next ph 0)
            case (ph)
                2'd0: begin frd <= feed_ok; if (feed_ok) f_rd_addr <= rp[AW-1:0]; end
                2'd1: if (frd && !mono) f_rd_addr <= rp[AW-1:0] + 1'b1;
                2'd2: if (frd) begin fa <= e_q; fca <= cin_q; end
                2'd3: begin
                    fv <= frd && (state == S_RUN);
                    if (frd) begin
                        fb  <= mono ? 32'sd0 : e_q;
                        fcb <= mono ? 32'sd0 : cin_q;
                        rp   <= rp + wpf;
                        nfed <= nfed + 1'b1;
                    end
                end
            endcase

            // writer
            if (ph == 2'd0) begin
                wv <= sv[NS] && (state == S_RUN);
                wa <= sa[NS]; wb <= sb[NS]; wca <= sca[NS]; wcb <= scb[NS];
            end
            if (ph == 2'd3 && wv) begin wp <= wp + wpf; fo <= fo + 1'b1; end

            case (state)
                S_IDLE: if (start) begin
                    busy  <= 1'b1;
                    units <= mono ? {{(15-AW){1'b0}}, sample_count} : {{(16-AW){1'b0}}, sample_count[AW:1]};
                    rp <= 0; nfed <= 0; wp <= 0; fo <= 0; ent_done <= 1'b0; fv <= 1'b0; frd <= 1'b0; wv <= 1'b0;
                    st_clr <= 1'b1; st_load <= 1'b1;
                    state <= (sample_count == 0) ? S_DONE : S_RUN_ENTROPY;
                end
                S_RUN_ENTROPY: begin
                    gw_start <= 1'b1;
                    state    <= S_RUN;
                end
                S_RUN: begin
                    if (gw_done) ent_done <= 1'b1;
                    else if (error && !gw_start && !ent_done) begin
                        // as the old core: the call ends at once (see gw_decorr_fusion_general3 S_WAIT_ENTROPY on the guard)
                        frd <= 1'b0; fv <= 1'b0; wv <= 1'b0;
                        state <= S_ERROR;
                    end
                    if (PP_STREAM) begin
                        if (ent_done && pp_n == units) begin pp_publish <= 1'b1; state <= S_DONE; end
                    end else if (ent_done && fo == units) state <= S_RUN_POSTPROC;
                end
                S_RUN_POSTPROC: begin
                    postproc_start <= 1'b1;
                    state          <= S_WAIT_POSTPROC;
                end
                S_WAIT_POSTPROC: if (postproc_done) state <= S_DONE;
                S_DONE:  begin busy <= 1'b0; done <= 1'b1; state <= S_IDLE; end
                S_ERROR: begin busy <= 1'b0; done <= 1'b1; state <= S_IDLE; end
                default: state <= S_IDLE;
            endcase
        end
    end

    assign debug_dc_state = {2'b00, state};
    assign debug_copy_addr = {{(15-AW){1'b0}}, rp};
    assign debug_hostbus_rd_valid = 1'b0;
    assign debug_hostbus_rd_req   = 1'b0;
    assign sample_mem_oor = 1'b0;
    assign sdram_phys_req = 1'b0; assign sdram_phys_wr_en = 1'b0; assign sdram_phys_addr = 0;
    assign sdram_phys_wr_data = 16'd0; assign sdram_phys_wr_mask = 2'd0;
endmodule
