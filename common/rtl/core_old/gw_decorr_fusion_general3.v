// SPDX-License-Identifier: BSD-3-Clause
// gw_decorr_fusion_general3.v   the nine decorrelation cores, their stage sequencing and the shared sample buffer
//
// One call decodes a block of entropy-coded samples and then runs every decorrelation stage over them:
//   entropy decode -> S_SEED (copy into the sample buffer) -> stage loop (per term: load 8 sample values, run one core, store 8 back)
//   -> S_FINAL (stream the finished stage out into final_stage_buf) -> gw_postproc.
// The nine cores (t17, t18, neg1..3, generic, mono t17/t18/generic) never run together. All of them share ONE flat sample buffer, reached through
// decorr_mem_arbiter and a single port: bram_sample_port (default) or sdram_sample_port (SAMPLE_MEM). Because every core uses BASE_ADDR = 0 and the
// same addressing, a finished stage's output is already where the next stage reads it, so there is no per-stage copy; only the one-time seed and
// the final read-out remain.
// Per-stage state (stage_samples_A/B, result_samples_A/B) is stored in flat linear arrays (address = stage*8 + index) and staged through
// cur_samples_A/B[0:7] registers by 8 sequential load and 8 store cycles, so that it maps to block RAM (reference 15.5).
// final_stage_buf holds the completed result so gw_postproc can read it with a fixed latency.
// With the BRAM sample buffer (SAMPLE_MEM != 0) the seed copy and the final read-out use its streaming side (S_SEED_STREAM, S_FINAL_STREAM):
// one word per clock instead of about ten, as do the generic cores' passes. The SDRAM option keeps the handshake loops.
// Hybrid lossless: corr_mem holds one correction per sample (same layout as the samples). The entropy
// decoder writes it (from the correction bitstream, buf2_* window), the -1 / -2 cores update it with CROSS_DECORR (cross_en), and
// gw_postproc reads it with the samples (wvc_mode: correction, joint stereo on both pairs, noise shaping).

module gw_decorr_fusion_general3 #(
    parameter MAX_BYTES   = 4096,
    parameter MAX_SAMPLES = 4096,
    parameter MAX_NTERMS  = 16,
    parameter SAMPLE_MEM  = 0,
    parameter BRAM_DEPTH_LOG2 = $clog2(MAX_SAMPLES),
    parameter LOGICAL_ADDR_WIDTH = 22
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
    input  wire                        wvc_mode,          // decode this call lossless (correction add, shaping, ...)
    input  wire                        wvc_rd,            // ... reading the correction bitstream (0: the block has none, corrections 0)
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

    localparam RAW_ADDR_WIDTH = $clog2(MAX_SAMPLES);
    localparam PAIR_COUNT_WIDTH = 16;
    localparam FLAT_ADDR_WIDTH = $clog2(MAX_NTERMS*8);

    localparam CORE_TERM17  = 3'd0;
    localparam CORE_TERM18  = 3'd1;
    localparam CORE_NEG1    = 3'd2;
    localparam CORE_NEG2    = 3'd3;
    localparam CORE_NEG3    = 3'd4;
    localparam CORE_GENERIC = 3'd5;

    function [2:0] term_to_core;
        input signed [5:0] term;
        begin
            case (term)
                6'sd17:  term_to_core = CORE_TERM17;
                6'sd18:  term_to_core = CORE_TERM18;
                -6'sd1:  term_to_core = CORE_NEG1;
                -6'sd2:  term_to_core = CORE_NEG2;
                -6'sd3:  term_to_core = CORE_NEG3;
                default: term_to_core = CORE_GENERIC;
            endcase
        end
    endfunction

    reg                       gw_start;
    wire                      gw_done, gw_busy;
    reg  [RAW_ADDR_WIDTH-1:0] gw_out_rd_addr;
    wire signed [31:0]        gw_out_rd_data;

    reg postproc_active;
    wire [RAW_ADDR_WIDTH-1:0] postproc_in_rd_addr;

    wire                      e_corr_wr_en;
    wire [RAW_ADDR_WIDTH-1:0] e_corr_wr_addr;
    wire signed [31:0]        e_corr_wr_data;

    gw_decoder_common #(.MAX_BYTES(MAX_BYTES), .MAX_SAMPLES(MAX_SAMPLES)) u_entropy (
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
        .out_rd_addr(gw_out_rd_addr), .out_rd_data(gw_out_rd_data),
        .buf2_wr_en(buf2_wr_en), .buf2_wr_addr(buf2_wr_addr), .buf2_wr_data(buf2_wr_data),
        .wvc_rd(wvc_rd && wvc_mode), .start2_bit_offset(start2_bit_offset), .start2_sr_value(start2_sr_value),
        .valid2_byte_count(valid2_byte_count), .crc2_in(crc2_in),
        .end2_byte_addr(end2_byte_addr), .end2_bit_offset(end2_bit_offset), .end2_sr_value(end2_sr_value), .crc2_out(crc2_out),
        .corr_wr_en(e_corr_wr_en), .corr_wr_addr(e_corr_wr_addr), .corr_wr_data(e_corr_wr_data)
    );

    // ---- correction buffer (hybrid lossless) ----
    wire                      n1_c_wr_en, n2_c_wr_en;
    wire [RAW_ADDR_WIDTH-1:0] n1_c_wr_addr, n2_c_wr_addr, n1_c_rd_addr, n2_c_rd_addr;
    wire signed [31:0]        n1_c_wr_data, n2_c_wr_data;
    reg  signed [31:0]        corr_mem [0:MAX_SAMPLES-1];
    reg  signed [31:0]        corr_q, corr_q2;
    wire                      corr_we    = e_corr_wr_en | n1_c_wr_en | n2_c_wr_en;
    wire [RAW_ADDR_WIDTH-1:0] corr_waddr = e_corr_wr_en ? e_corr_wr_addr : n1_c_wr_en ? n1_c_wr_addr : n2_c_wr_addr;
    wire signed [31:0]        corr_wdata = e_corr_wr_en ? e_corr_wr_data : n1_c_wr_en ? n1_c_wr_data : n2_c_wr_data;
    wire [RAW_ADDR_WIDTH-1:0] corr_raddr;     // below: the postproc's address while it runs, else the selected -1 / -2 core's
    always @(posedge clk) begin
        if (corr_we) corr_mem[corr_waddr] <= corr_wdata;
        corr_q <= corr_mem[corr_raddr];
    end
    always @(posedge clk) corr_q2 <= corr_q;      // the cores see read data two clocks after their address, like the sample buffer
    wire cross_en = wvc_mode && cross_decorr && !mono;

    reg signed [5:0]  stage_term        [0:MAX_NTERMS-1];
    reg signed [15:0] stage_delta       [0:MAX_NTERMS-1];
    reg signed [15:0] stage_weight_A    [0:MAX_NTERMS-1];
    reg signed [15:0] stage_weight_B    [0:MAX_NTERMS-1];
    reg signed [15:0] result_weight_A   [0:MAX_NTERMS-1];
    reg signed [15:0] result_weight_B   [0:MAX_NTERMS-1];

    reg signed [31:0] stage_samples_A_flat  [0:MAX_NTERMS*8-1];
    reg signed [31:0] stage_samples_B_flat  [0:MAX_NTERMS*8-1];
    reg signed [31:0] result_samples_A_flat [0:MAX_NTERMS*8-1];
    reg signed [31:0] result_samples_B_flat [0:MAX_NTERMS*8-1];
    always @(posedge clk) begin
        if (cfg_wr_en) begin
            case (cfg_wr_field)
                5'd0: stage_term[cfg_wr_stage]     <= cfg_wr_data[5:0];
                5'd1: stage_delta[cfg_wr_stage]    <= cfg_wr_data[15:0];
                5'd2: stage_weight_A[cfg_wr_stage] <= cfg_wr_data[15:0];
                5'd3: stage_weight_B[cfg_wr_stage] <= cfg_wr_data[15:0];
                default: ;
            endcase
        end
    end

    wire cfg_wr_is_a = cfg_wr_en && (cfg_wr_field >= 5'd4)  && (cfg_wr_field <= 5'd11);
    wire cfg_wr_is_b = cfg_wr_en && (cfg_wr_field >= 5'd12) && (cfg_wr_field <= 5'd19);
    wire [4:0] cfg_wr_a_offset_full = cfg_wr_field - 5'd4;
    wire [4:0] cfg_wr_b_offset_full = cfg_wr_field - 5'd12;
    wire [FLAT_ADDR_WIDTH-1:0] cfg_wr_a_addr = {cfg_wr_stage, cfg_wr_a_offset_full[2:0]};
    wire [FLAT_ADDR_WIDTH-1:0] cfg_wr_b_addr = {cfg_wr_stage, cfg_wr_b_offset_full[2:0]};

    always @(posedge clk) begin
        if (cfg_wr_is_a) stage_samples_A_flat[cfg_wr_a_addr] <= cfg_wr_data;
    end
    always @(posedge clk) begin
        if (cfg_wr_is_b) stage_samples_B_flat[cfg_wr_b_addr] <= cfg_wr_data;
    end

    wire [4:0] cfg_rd_a_offset_full = cfg_rd_field - 5'd4;
    wire [4:0] cfg_rd_b_offset_full = cfg_rd_field - 5'd12;
    wire [FLAT_ADDR_WIDTH-1:0] cfg_rd_a_addr = {cfg_rd_stage, cfg_rd_a_offset_full[2:0]};
    wire [FLAT_ADDR_WIDTH-1:0] cfg_rd_b_addr = {cfg_rd_stage, cfg_rd_b_offset_full[2:0]};
    wire signed [31:0] result_a_rd = result_samples_A_flat[cfg_rd_a_addr];
    wire signed [31:0] result_b_rd = result_samples_B_flat[cfg_rd_b_addr];

    always @(posedge clk) begin
        case (cfg_rd_field)
            5'd0:  cfg_rd_data <= {26'sd0, stage_term[cfg_rd_stage]};
            5'd2:  cfg_rd_data <= {{16{result_weight_A[cfg_rd_stage][15]}}, result_weight_A[cfg_rd_stage]};
            5'd3:  cfg_rd_data <= {{16{result_weight_B[cfg_rd_stage][15]}}, result_weight_B[cfg_rd_stage]};
            5'd4, 5'd5, 5'd6, 5'd7, 5'd8, 5'd9, 5'd10, 5'd11:  cfg_rd_data <= result_a_rd;
            5'd12, 5'd13, 5'd14, 5'd15, 5'd16, 5'd17, 5'd18, 5'd19: cfg_rd_data <= result_b_rd;
            default: cfg_rd_data <= 32'sd0;
        endcase
    end
    localparam ARB_T17          = 4'd0;
    localparam ARB_T18          = 4'd1;
    localparam ARB_NEG1         = 4'd2;
    localparam ARB_NEG2         = 4'd3;
    localparam ARB_NEG3         = 4'd4;
    localparam ARB_GENERIC      = 4'd5;
    localparam ARB_MONO_T17     = 4'd6;
    localparam ARB_MONO_T18     = 4'd7;
    localparam ARB_MONO_GENERIC = 4'd8;

    reg [3:0] cur_stage;
    // The current stage's term, delta, weights and core selection are registered (for 75 MHz timing): the 16:1 stage mux, the
    // term-to-core decode and the start / port-select fan-out were one path. They lag cur_stage by a clock; cur_stage changes at least
    // 24 clocks (S_LOAD_SAMPLES_*) before the next S_RUN_STAGE, and the seed / final copies do not use them.
    reg signed [5:0]  cur_term;
    reg signed [15:0] cur_delta, cur_weight_A, cur_weight_B;
    // fsm_encoding none: yosys 0.45's FSM extraction mistook cur_core_sel for a state machine and crashed (segfault)
    (* fsm_encoding = "none" *) reg [2:0] cur_core_sel;
    (* fsm_encoding = "none" *) reg [3:0] fusion_core_sel;
    reg               sel_t17, sel_t18, sel_n1, sel_n2, sel_n3, sel_gen, sel_t17m, sel_t18m, sel_genm;
    wire signed [5:0] cur_term_w = stage_term[cur_stage];
    wire [2:0]        cur_core_sel_w = term_to_core(cur_term_w);
    always @(posedge clk) begin
        cur_term     <= cur_term_w;
        cur_delta    <= stage_delta[cur_stage];
        cur_weight_A <= stage_weight_A[cur_stage];
        cur_weight_B <= stage_weight_B[cur_stage];
        cur_core_sel <= cur_core_sel_w;
        fusion_core_sel <= mono ? ((cur_core_sel_w == CORE_TERM17) ? ARB_MONO_T17 :
                                   (cur_core_sel_w == CORE_TERM18) ? ARB_MONO_T18 : ARB_MONO_GENERIC)
                                : {1'b0, cur_core_sel_w};
        sel_t17  <= (cur_core_sel_w == CORE_TERM17)  && !mono;
        sel_t18  <= (cur_core_sel_w == CORE_TERM18)  && !mono;
        sel_n1   <= (cur_core_sel_w == CORE_NEG1)    && !mono;
        sel_n2   <= (cur_core_sel_w == CORE_NEG2)    && !mono;
        sel_n3   <= (cur_core_sel_w == CORE_NEG3)    && !mono;
        sel_gen  <= (cur_core_sel_w == CORE_GENERIC) && !mono;
        sel_t17m <= (cur_core_sel_w == CORE_TERM17)  && mono;
        sel_t18m <= (cur_core_sel_w == CORE_TERM18)  && mono;
        sel_genm <= (cur_core_sel_w == CORE_GENERIC) && mono;
    end

    reg signed [31:0] cur_samples_A [0:7];
    reg signed [31:0] cur_samples_B [0:7];

    reg  [PAIR_COUNT_WIDTH-1:0]  dc_pair_count;
    reg  [PAIR_COUNT_WIDTH-1:0]  dc_mono_count;
    reg                          dc_start_pulse;

    wire dc_start0 = sel_t17 && dc_start_pulse;
    wire dc_start1 = sel_t18 && dc_start_pulse;
    wire dc_start2 = sel_n1  && dc_start_pulse;
    wire dc_start3 = sel_n2  && dc_start_pulse;
    wire dc_start4 = sel_n3  && dc_start_pulse;
    wire dc_start5 = sel_gen && dc_start_pulse;

    wire dc_start0m = sel_t17m && dc_start_pulse;
    wire dc_start1m = sel_t18m && dc_start_pulse;
    wire dc_start5m = sel_genm && dc_start_pulse;

    wire dc_done0, dc_done1, dc_done2, dc_done3, dc_done4, dc_done5;
    wire dc_done0m, dc_done1m, dc_done5m;
    wire signed [15:0] dc_wA0, dc_wB0, dc_wA1, dc_wB1, dc_wA2, dc_wB2, dc_wA3, dc_wB3, dc_wA4, dc_wB4, dc_wA5, dc_wB5;
    wire signed [15:0] dc_wA0m, dc_wA1m, dc_wA5m;


    // fusion_core_sel is registered above, with cur_core_sel.

    reg                        hostbus_wr_req;
    reg  [RAW_ADDR_WIDTH-1:0]  hostbus_wr_addr;
    reg  signed [31:0]         hostbus_wr_data;
    wire                       hostbus_wr_ready;

    reg                        hostbus_rd_req;
    reg  [RAW_ADDR_WIDTH-1:0]  hostbus_rd_addr;
    wire                       hostbus_rd_valid;
    wire signed [31:0]         hostbus_rd_data;

    wire hb_wr_req_t17  = hostbus_wr_req && (fusion_core_sel == ARB_T17);
    wire hb_wr_req_t18  = hostbus_wr_req && (fusion_core_sel == ARB_T18);
    wire hb_wr_req_n1   = hostbus_wr_req && (fusion_core_sel == ARB_NEG1);
    wire hb_wr_req_n2   = hostbus_wr_req && (fusion_core_sel == ARB_NEG2);
    wire hb_wr_req_n3   = hostbus_wr_req && (fusion_core_sel == ARB_NEG3);
    wire hb_wr_req_gen  = hostbus_wr_req && (fusion_core_sel == ARB_GENERIC);
    wire hb_wr_req_t17m = hostbus_wr_req && (fusion_core_sel == ARB_MONO_T17);
    wire hb_wr_req_t18m = hostbus_wr_req && (fusion_core_sel == ARB_MONO_T18);
    wire hb_wr_req_genm = hostbus_wr_req && (fusion_core_sel == ARB_MONO_GENERIC);

    wire hb_rd_req_t17  = hostbus_rd_req && (fusion_core_sel == ARB_T17);
    wire hb_rd_req_t18  = hostbus_rd_req && (fusion_core_sel == ARB_T18);
    wire hb_rd_req_n1   = hostbus_rd_req && (fusion_core_sel == ARB_NEG1);
    wire hb_rd_req_n2   = hostbus_rd_req && (fusion_core_sel == ARB_NEG2);
    wire hb_rd_req_n3   = hostbus_rd_req && (fusion_core_sel == ARB_NEG3);
    wire hb_rd_req_gen  = hostbus_rd_req && (fusion_core_sel == ARB_GENERIC);
    wire hb_rd_req_t17m = hostbus_rd_req && (fusion_core_sel == ARB_MONO_T17);
    wire hb_rd_req_t18m = hostbus_rd_req && (fusion_core_sel == ARB_MONO_T18);
    wire hb_rd_req_genm = hostbus_rd_req && (fusion_core_sel == ARB_MONO_GENERIC);

    wire hb_wr_ready_t17, hb_wr_ready_t18, hb_wr_ready_n1, hb_wr_ready_n2, hb_wr_ready_n3, hb_wr_ready_gen;
    wire hb_wr_ready_t17m, hb_wr_ready_t18m, hb_wr_ready_genm;
    wire hb_rd_valid_t17, hb_rd_valid_t18, hb_rd_valid_n1, hb_rd_valid_n2, hb_rd_valid_n3, hb_rd_valid_gen;
    wire hb_rd_valid_t17m, hb_rd_valid_t18m, hb_rd_valid_genm;
    wire signed [31:0] hb_rd_data_t17, hb_rd_data_t18, hb_rd_data_n1, hb_rd_data_n2, hb_rd_data_n3, hb_rd_data_gen;
    wire signed [31:0] hb_rd_data_t17m, hb_rd_data_t18m, hb_rd_data_genm;

    reg hostbus_wr_ready_r, hostbus_rd_valid_r;
    reg signed [31:0] hostbus_rd_data_r;
    always @(*) begin
        case (fusion_core_sel)
            ARB_T17:      begin hostbus_wr_ready_r = hb_wr_ready_t17;  hostbus_rd_valid_r = hb_rd_valid_t17;  hostbus_rd_data_r = hb_rd_data_t17;  end
            ARB_T18:      begin hostbus_wr_ready_r = hb_wr_ready_t18;  hostbus_rd_valid_r = hb_rd_valid_t18;  hostbus_rd_data_r = hb_rd_data_t18;  end
            ARB_NEG1:     begin hostbus_wr_ready_r = hb_wr_ready_n1;   hostbus_rd_valid_r = hb_rd_valid_n1;   hostbus_rd_data_r = hb_rd_data_n1;   end
            ARB_NEG2:     begin hostbus_wr_ready_r = hb_wr_ready_n2;   hostbus_rd_valid_r = hb_rd_valid_n2;   hostbus_rd_data_r = hb_rd_data_n2;   end
            ARB_NEG3:     begin hostbus_wr_ready_r = hb_wr_ready_n3;   hostbus_rd_valid_r = hb_rd_valid_n3;   hostbus_rd_data_r = hb_rd_data_n3;   end
            ARB_GENERIC:  begin hostbus_wr_ready_r = hb_wr_ready_gen;  hostbus_rd_valid_r = hb_rd_valid_gen;  hostbus_rd_data_r = hb_rd_data_gen;  end
            ARB_MONO_T17: begin hostbus_wr_ready_r = hb_wr_ready_t17m; hostbus_rd_valid_r = hb_rd_valid_t17m; hostbus_rd_data_r = hb_rd_data_t17m; end
            ARB_MONO_T18: begin hostbus_wr_ready_r = hb_wr_ready_t18m; hostbus_rd_valid_r = hb_rd_valid_t18m; hostbus_rd_data_r = hb_rd_data_t18m; end
            default:      begin hostbus_wr_ready_r = hb_wr_ready_genm; hostbus_rd_valid_r = hb_rd_valid_genm; hostbus_rd_data_r = hb_rd_data_genm; end
        endcase
    end
    assign hostbus_wr_ready = hostbus_wr_ready_r;
    assign hostbus_rd_valid = hostbus_rd_valid_r;
    assign hostbus_rd_data  = hostbus_rd_data_r;

    wire                           t17_mem_req,  t18_mem_req,  n1_mem_req,  n2_mem_req,  n3_mem_req,  gen_mem_req;
    wire                           t17m_mem_req, t18m_mem_req, genm_mem_req;
    wire                           t17_mem_wr_en,  t18_mem_wr_en,  n1_mem_wr_en,  n2_mem_wr_en,  n3_mem_wr_en,  gen_mem_wr_en;
    wire                           t17m_mem_wr_en, t18m_mem_wr_en, genm_mem_wr_en;
    wire [LOGICAL_ADDR_WIDTH-1:0]  t17_mem_addr,  t18_mem_addr,  n1_mem_addr,  n2_mem_addr,  n3_mem_addr,  gen_mem_addr;
    wire [LOGICAL_ADDR_WIDTH-1:0]  t17m_mem_addr, t18m_mem_addr, genm_mem_addr;
    wire signed [31:0]             t17_mem_wr_data,  t18_mem_wr_data,  n1_mem_wr_data,  n2_mem_wr_data,  n3_mem_wr_data,  gen_mem_wr_data;
    wire signed [31:0]             t17m_mem_wr_data, t18m_mem_wr_data, genm_mem_wr_data;
    wire                           t17_mem_ready,  t18_mem_ready,  n1_mem_ready,  n2_mem_ready,  n3_mem_ready,  gen_mem_ready;
    wire                           t17m_mem_ready, t18m_mem_ready, genm_mem_ready;
    wire                           t17_mem_rd_valid,  t18_mem_rd_valid,  n1_mem_rd_valid,  n2_mem_rd_valid,  n3_mem_rd_valid,  gen_mem_rd_valid;
    wire                           t17m_mem_rd_valid, t18m_mem_rd_valid, genm_mem_rd_valid;
    wire signed [31:0]             t17_mem_rd_data,  t18_mem_rd_data,  n1_mem_rd_data,  n2_mem_rd_data,  n3_mem_rd_data,  gen_mem_rd_data;
    wire signed [31:0]             t17m_mem_rd_data, t18m_mem_rd_data, genm_mem_rd_data;

    wire                           arb_port_req, arb_port_wr_en, arb_port_ready, arb_port_rd_valid;
    wire [LOGICAL_ADDR_WIDTH-1:0]  arb_port_addr;
    wire signed [31:0]             arb_port_wr_data, arb_port_rd_data;

    decorr_mem_arbiter #(.SAMPLE_WIDTH(32), .LOGICAL_ADDR_WIDTH(LOGICAL_ADDR_WIDTH)) u_mem_arb (
        .core_sel(fusion_core_sel),

        .t17_mem_req(t17_mem_req), .t17_mem_wr_en(t17_mem_wr_en), .t17_mem_addr(t17_mem_addr),
        .t17_mem_wr_data(t17_mem_wr_data), .t17_mem_ready(t17_mem_ready),
        .t17_mem_rd_valid(t17_mem_rd_valid), .t17_mem_rd_data(t17_mem_rd_data),

        .t18_mem_req(t18_mem_req), .t18_mem_wr_en(t18_mem_wr_en), .t18_mem_addr(t18_mem_addr),
        .t18_mem_wr_data(t18_mem_wr_data), .t18_mem_ready(t18_mem_ready),
        .t18_mem_rd_valid(t18_mem_rd_valid), .t18_mem_rd_data(t18_mem_rd_data),

        .n1_mem_req(n1_mem_req), .n1_mem_wr_en(n1_mem_wr_en), .n1_mem_addr(n1_mem_addr),
        .n1_mem_wr_data(n1_mem_wr_data), .n1_mem_ready(n1_mem_ready),
        .n1_mem_rd_valid(n1_mem_rd_valid), .n1_mem_rd_data(n1_mem_rd_data),

        .n2_mem_req(n2_mem_req), .n2_mem_wr_en(n2_mem_wr_en), .n2_mem_addr(n2_mem_addr),
        .n2_mem_wr_data(n2_mem_wr_data), .n2_mem_ready(n2_mem_ready),
        .n2_mem_rd_valid(n2_mem_rd_valid), .n2_mem_rd_data(n2_mem_rd_data),

        .n3_mem_req(n3_mem_req), .n3_mem_wr_en(n3_mem_wr_en), .n3_mem_addr(n3_mem_addr),
        .n3_mem_wr_data(n3_mem_wr_data), .n3_mem_ready(n3_mem_ready),
        .n3_mem_rd_valid(n3_mem_rd_valid), .n3_mem_rd_data(n3_mem_rd_data),

        .gen_mem_req(gen_mem_req), .gen_mem_wr_en(gen_mem_wr_en), .gen_mem_addr(gen_mem_addr),
        .gen_mem_wr_data(gen_mem_wr_data), .gen_mem_ready(gen_mem_ready),
        .gen_mem_rd_valid(gen_mem_rd_valid), .gen_mem_rd_data(gen_mem_rd_data),

        .t17m_mem_req(t17m_mem_req), .t17m_mem_wr_en(t17m_mem_wr_en), .t17m_mem_addr(t17m_mem_addr),
        .t17m_mem_wr_data(t17m_mem_wr_data), .t17m_mem_ready(t17m_mem_ready),
        .t17m_mem_rd_valid(t17m_mem_rd_valid), .t17m_mem_rd_data(t17m_mem_rd_data),

        .t18m_mem_req(t18m_mem_req), .t18m_mem_wr_en(t18m_mem_wr_en), .t18m_mem_addr(t18m_mem_addr),
        .t18m_mem_wr_data(t18m_mem_wr_data), .t18m_mem_ready(t18m_mem_ready),
        .t18m_mem_rd_valid(t18m_mem_rd_valid), .t18m_mem_rd_data(t18m_mem_rd_data),

        .genm_mem_req(genm_mem_req), .genm_mem_wr_en(genm_mem_wr_en), .genm_mem_addr(genm_mem_addr),
        .genm_mem_wr_data(genm_mem_wr_data), .genm_mem_ready(genm_mem_ready),
        .genm_mem_rd_valid(genm_mem_rd_valid), .genm_mem_rd_data(genm_mem_rd_data),

        .port_req(arb_port_req), .port_wr_en(arb_port_wr_en), .port_addr(arb_port_addr),
        .port_wr_data(arb_port_wr_data), .port_ready(arb_port_ready),
        .port_rd_valid(arb_port_rd_valid), .port_rd_data(arb_port_rd_data)
    );

    // Streaming seed / final: fusion-side drive of the sample buffer's streaming port, and a two-deep address/valid tag pipeline
    // (both sources, the entropy output buffer and the sample buffer, return data a fixed number of clocks after the address).
    reg                      fs_rd_en, fs_wr_en;
    reg [RAW_ADDR_WIDTH-1:0] fs_rd_addr, fs_wr_addr;
    reg signed [31:0]        fs_wr_data;
    reg                      cp_go;
    reg [RAW_ADDR_WIDTH-1:0] cp_ptr;
    reg                      cp_av, cp_bv, cp_alast, cp_blast;
    reg [RAW_ADDR_WIDTH-1:0] cp_aaddr, cp_baddr;

    // Streaming side of the BRAM sample buffer: every core's pass, plus the seed copy and final read-out below. The selected core's signals go
    // through (a mux on fusion_core_sel, like the arbiter); the cores hold their enables at 0 outside their streaming run anyway.
    wire                          t17_s_rd_en, t17_s_wr_en;
    wire [LOGICAL_ADDR_WIDTH-1:0] t17_s_rd_addr, t17_s_wr_addr;
    wire signed [31:0]            t17_s_wr_data;
    wire                          t18_s_rd_en, t18_s_wr_en;
    wire [LOGICAL_ADDR_WIDTH-1:0] t18_s_rd_addr, t18_s_wr_addr;
    wire signed [31:0]            t18_s_wr_data;
    wire                          n1_s_rd_en, n1_s_wr_en;
    wire [LOGICAL_ADDR_WIDTH-1:0] n1_s_rd_addr, n1_s_wr_addr;
    wire signed [31:0]            n1_s_wr_data;
    wire                          n2_s_rd_en, n2_s_wr_en;
    wire [LOGICAL_ADDR_WIDTH-1:0] n2_s_rd_addr, n2_s_wr_addr;
    wire signed [31:0]            n2_s_wr_data;
    wire                          n3_s_rd_en, n3_s_wr_en;
    wire [LOGICAL_ADDR_WIDTH-1:0] n3_s_rd_addr, n3_s_wr_addr;
    wire signed [31:0]            n3_s_wr_data;
    wire                          t17m_s_rd_en, t17m_s_wr_en;
    wire [LOGICAL_ADDR_WIDTH-1:0] t17m_s_rd_addr, t17m_s_wr_addr;
    wire signed [31:0]            t17m_s_wr_data;
    wire                          t18m_s_rd_en, t18m_s_wr_en;
    wire [LOGICAL_ADDR_WIDTH-1:0] t18m_s_rd_addr, t18m_s_wr_addr;
    wire signed [31:0]            t18m_s_wr_data;
    wire                          gen_s_rd_en, gen_s_wr_en;
    wire [LOGICAL_ADDR_WIDTH-1:0] gen_s_rd_addr, gen_s_wr_addr;
    wire signed [31:0]            gen_s_wr_data;
    wire                          genm_s_rd_en, genm_s_wr_en;
    wire [LOGICAL_ADDR_WIDTH-1:0] genm_s_rd_addr, genm_s_wr_addr;
    wire signed [31:0]            genm_s_wr_data;
    wire                          st_rd_valid;
    wire signed [31:0]            st_rd_data;
    reg                           c_rd_en, c_wr_en;
    reg  [LOGICAL_ADDR_WIDTH-1:0] c_rd_addr, c_wr_addr;
    reg  signed [31:0]            c_wr_data;
    always @* begin
        c_rd_en = 1'b0; c_rd_addr = {LOGICAL_ADDR_WIDTH{1'b0}}; c_wr_en = 1'b0; c_wr_addr = {LOGICAL_ADDR_WIDTH{1'b0}}; c_wr_data = 32'sd0;
        case (fusion_core_sel)
            ARB_T17: begin c_rd_en = t17_s_rd_en; c_rd_addr = t17_s_rd_addr; c_wr_en = t17_s_wr_en; c_wr_addr = t17_s_wr_addr; c_wr_data = t17_s_wr_data; end
            ARB_T18: begin c_rd_en = t18_s_rd_en; c_rd_addr = t18_s_rd_addr; c_wr_en = t18_s_wr_en; c_wr_addr = t18_s_wr_addr; c_wr_data = t18_s_wr_data; end
            ARB_NEG1: begin c_rd_en = n1_s_rd_en; c_rd_addr = n1_s_rd_addr; c_wr_en = n1_s_wr_en; c_wr_addr = n1_s_wr_addr; c_wr_data = n1_s_wr_data; end
            ARB_NEG2: begin c_rd_en = n2_s_rd_en; c_rd_addr = n2_s_rd_addr; c_wr_en = n2_s_wr_en; c_wr_addr = n2_s_wr_addr; c_wr_data = n2_s_wr_data; end
            ARB_NEG3: begin c_rd_en = n3_s_rd_en; c_rd_addr = n3_s_rd_addr; c_wr_en = n3_s_wr_en; c_wr_addr = n3_s_wr_addr; c_wr_data = n3_s_wr_data; end
            ARB_MONO_T17: begin c_rd_en = t17m_s_rd_en; c_rd_addr = t17m_s_rd_addr; c_wr_en = t17m_s_wr_en; c_wr_addr = t17m_s_wr_addr; c_wr_data = t17m_s_wr_data; end
            ARB_MONO_T18: begin c_rd_en = t18m_s_rd_en; c_rd_addr = t18m_s_rd_addr; c_wr_en = t18m_s_wr_en; c_wr_addr = t18m_s_wr_addr; c_wr_data = t18m_s_wr_data; end
            ARB_GENERIC: begin c_rd_en = gen_s_rd_en; c_rd_addr = gen_s_rd_addr; c_wr_en = gen_s_wr_en; c_wr_addr = gen_s_wr_addr; c_wr_data = gen_s_wr_data; end
            ARB_MONO_GENERIC: begin c_rd_en = genm_s_rd_en; c_rd_addr = genm_s_rd_addr; c_wr_en = genm_s_wr_en; c_wr_addr = genm_s_wr_addr; c_wr_data = genm_s_wr_data; end
            default: ;
        endcase
    end
    // The fusion FSM's own seed / final streaming (fs_*) comes first; no core is running then.
    wire                          st_rd_en   = fs_rd_en | c_rd_en;
    wire [LOGICAL_ADDR_WIDTH-1:0] st_rd_addr = fs_rd_en ? {{(LOGICAL_ADDR_WIDTH-RAW_ADDR_WIDTH){1'b0}}, fs_rd_addr} : c_rd_addr;
    wire                          st_wr_en   = fs_wr_en | c_wr_en;
    wire [LOGICAL_ADDR_WIDTH-1:0] st_wr_addr = fs_wr_en ? {{(LOGICAL_ADDR_WIDTH-RAW_ADDR_WIDTH){1'b0}}, fs_wr_addr} : c_wr_addr;
    wire signed [31:0]            st_wr_data = fs_wr_en ? fs_wr_data : c_wr_data;

    generate
        if (SAMPLE_MEM != 0) begin : g_sample_bram
            bram_sample_port #(.LOGICAL_ADDR_WIDTH(LOGICAL_ADDR_WIDTH), .DEPTH_LOG2(BRAM_DEPTH_LOG2)) u_bram_port (
                .clk(clk), .rst_n(rst_n),
                .req(arb_port_req), .wr_en(arb_port_wr_en), .addr(arb_port_addr), .wr_data(arb_port_wr_data),
                .ready(arb_port_ready), .rd_valid(arb_port_rd_valid), .rd_data(arb_port_rd_data),
                .s_rd_en(st_rd_en), .s_rd_addr(st_rd_addr), .s_rd_valid(st_rd_valid), .s_rd_data(st_rd_data),
                .s_wr_en(st_wr_en), .s_wr_addr(st_wr_addr), .s_wr_data(st_wr_data),
                .oor_sticky(sample_mem_oor)
            );
            assign sdram_phys_req     = 1'b0;
            assign sdram_phys_wr_en   = 1'b0;
            assign sdram_phys_addr    = {(LOGICAL_ADDR_WIDTH+1){1'b0}};
            assign sdram_phys_wr_data = 16'd0;
            assign sdram_phys_wr_mask = 2'b00;
        end else begin : g_sample_sdram
            sdram_sample_port #(.LOGICAL_ADDR_WIDTH(LOGICAL_ADDR_WIDTH)) u_sdram_port (
                .clk(clk), .rst_n(rst_n),
                .req(arb_port_req), .wr_en(arb_port_wr_en), .addr(arb_port_addr), .wr_data(arb_port_wr_data),
                .ready(arb_port_ready), .rd_valid(arb_port_rd_valid), .rd_data(arb_port_rd_data),
                .phys_req(sdram_phys_req), .phys_wr_en(sdram_phys_wr_en), .phys_addr(sdram_phys_addr),
                .phys_wr_data(sdram_phys_wr_data), .phys_wr_mask(sdram_phys_wr_mask),
                .phys_ready(sdram_phys_ready), .phys_rd_valid(sdram_phys_rd_valid), .phys_rd_data(sdram_phys_rd_data)
            );
            assign sample_mem_oor = 1'b0;
            assign st_rd_valid    = 1'b0;
            assign st_rd_data     = 32'sd0;
        end
    endgenerate

    wire signed [31:0] dc_sA0_0, dc_sB0_0;
    wire signed [31:0] dc_sA0_1, dc_sB0_1;
    wire signed [31:0] dc_sA1_0, dc_sB1_0;
    wire signed [31:0] dc_sA1_1, dc_sB1_1;
    wire signed [31:0] dc_sA2_0, dc_sB2_0;
    wire signed [31:0] dc_sA2_1, dc_sB2_1;
    wire signed [31:0] dc_sA3_0, dc_sB3_0;
    wire signed [31:0] dc_sA3_1, dc_sB3_1;
    wire signed [31:0] dc_sA4_0, dc_sB4_0;
    wire signed [31:0] dc_sA4_1, dc_sB4_1;
    wire signed [31:0] dc_sA5_0, dc_sB5_0;
    wire signed [31:0] dc_sA5_1, dc_sB5_1;
    wire signed [31:0] dc_sA5_2, dc_sB5_2;
    wire signed [31:0] dc_sA5_3, dc_sB5_3;
    wire signed [31:0] dc_sA5_4, dc_sB5_4;
    wire signed [31:0] dc_sA5_5, dc_sB5_5;
    wire signed [31:0] dc_sA5_6, dc_sB5_6;
    wire signed [31:0] dc_sA5_7, dc_sB5_7;

    decorr_term17 #(.SAMPLE_WIDTH(32), .WEIGHT_WIDTH(16), .MAX_SAMPLES(MAX_SAMPLES/2), .LOGICAL_ADDR_WIDTH(LOGICAL_ADDR_WIDTH), .STREAM(SAMPLE_MEM != 0)) u_t17 (
        .clk(clk), .rst_n(rst_n),
        .start(dc_start0), .sample_count(dc_pair_count), .done(dc_done0), .busy(),
        .delta(cur_delta), .weight_A_in(cur_weight_A), .weight_B_in(cur_weight_B),
        .samples_A0_in(cur_samples_A[0]), .samples_B0_in(cur_samples_B[0]),
        .samples_A1_in(cur_samples_A[1]), .samples_B1_in(cur_samples_B[1]),
        .weight_A_out(dc_wA0), .weight_B_out(dc_wB0),
        .samples_A0_out(dc_sA0_0), .samples_B0_out(dc_sB0_0),
        .samples_A1_out(dc_sA0_1), .samples_B1_out(dc_sB0_1),
        .host_wr_req(hb_wr_req_t17), .host_wr_addr(hostbus_wr_addr), .host_wr_data(hostbus_wr_data), .host_wr_ready(hb_wr_ready_t17),
        .host_rd_req(hb_rd_req_t17), .host_rd_addr(hostbus_rd_addr), .host_rd_valid(hb_rd_valid_t17), .host_rd_data(hb_rd_data_t17),
        .mem_req(t17_mem_req), .mem_wr_en(t17_mem_wr_en), .mem_addr(t17_mem_addr), .mem_wr_data(t17_mem_wr_data),
        .mem_ready(t17_mem_ready), .mem_rd_valid(t17_mem_rd_valid), .mem_rd_data(t17_mem_rd_data),
        .s_rd_en(t17_s_rd_en), .s_rd_addr(t17_s_rd_addr), .s_rd_valid(st_rd_valid), .s_rd_data(st_rd_data),
        .s_wr_en(t17_s_wr_en), .s_wr_addr(t17_s_wr_addr), .s_wr_data(t17_s_wr_data)
    );

    decorr_term18 #(.SAMPLE_WIDTH(32), .WEIGHT_WIDTH(16), .MAX_SAMPLES(MAX_SAMPLES/2), .LOGICAL_ADDR_WIDTH(LOGICAL_ADDR_WIDTH), .STREAM(SAMPLE_MEM != 0)) u_t18 (
        .clk(clk), .rst_n(rst_n),
        .start(dc_start1), .sample_count(dc_pair_count), .done(dc_done1), .busy(),
        .delta(cur_delta), .weight_A_in(cur_weight_A), .weight_B_in(cur_weight_B),
        .samples_A0_in(cur_samples_A[0]), .samples_B0_in(cur_samples_B[0]),
        .samples_A1_in(cur_samples_A[1]), .samples_B1_in(cur_samples_B[1]),
        .weight_A_out(dc_wA1), .weight_B_out(dc_wB1),
        .samples_A0_out(dc_sA1_0), .samples_B0_out(dc_sB1_0),
        .samples_A1_out(dc_sA1_1), .samples_B1_out(dc_sB1_1),
        .host_wr_req(hb_wr_req_t18), .host_wr_addr(hostbus_wr_addr), .host_wr_data(hostbus_wr_data), .host_wr_ready(hb_wr_ready_t18),
        .host_rd_req(hb_rd_req_t18), .host_rd_addr(hostbus_rd_addr), .host_rd_valid(hb_rd_valid_t18), .host_rd_data(hb_rd_data_t18),
        .mem_req(t18_mem_req), .mem_wr_en(t18_mem_wr_en), .mem_addr(t18_mem_addr), .mem_wr_data(t18_mem_wr_data),
        .mem_ready(t18_mem_ready), .mem_rd_valid(t18_mem_rd_valid), .mem_rd_data(t18_mem_rd_data),
        .s_rd_en(t18_s_rd_en), .s_rd_addr(t18_s_rd_addr), .s_rd_valid(st_rd_valid), .s_rd_data(st_rd_data),
        .s_wr_en(t18_s_wr_en), .s_wr_addr(t18_s_wr_addr), .s_wr_data(t18_s_wr_data)
    );

    decorr_term_neg1 #(.SAMPLE_WIDTH(32), .WEIGHT_WIDTH(16), .MAX_SAMPLES(MAX_SAMPLES/2), .LOGICAL_ADDR_WIDTH(LOGICAL_ADDR_WIDTH), .STREAM(SAMPLE_MEM != 0)) u_n1 (
        .clk(clk), .rst_n(rst_n),
        .start(dc_start2), .sample_count(dc_pair_count), .done(dc_done2), .busy(),
        .delta(cur_delta), .weight_A_in(cur_weight_A), .weight_B_in(cur_weight_B),
        .samples_A0_in(cur_samples_A[0]), .samples_B0_in(cur_samples_B[0]),
        .samples_A1_in(cur_samples_A[1]), .samples_B1_in(cur_samples_B[1]),
        .weight_A_out(dc_wA2), .weight_B_out(dc_wB2),
        .samples_A0_out(dc_sA2_0), .samples_B0_out(dc_sB2_0),
        .samples_A1_out(dc_sA2_1), .samples_B1_out(dc_sB2_1),
        .host_wr_req(hb_wr_req_n1), .host_wr_addr(hostbus_wr_addr), .host_wr_data(hostbus_wr_data), .host_wr_ready(hb_wr_ready_n1),
        .host_rd_req(hb_rd_req_n1), .host_rd_addr(hostbus_rd_addr), .host_rd_valid(hb_rd_valid_n1), .host_rd_data(hb_rd_data_n1),
        .mem_req(n1_mem_req), .mem_wr_en(n1_mem_wr_en), .mem_addr(n1_mem_addr), .mem_wr_data(n1_mem_wr_data),
        .mem_ready(n1_mem_ready), .mem_rd_valid(n1_mem_rd_valid), .mem_rd_data(n1_mem_rd_data),
        .s_rd_en(n1_s_rd_en), .s_rd_addr(n1_s_rd_addr), .s_rd_valid(st_rd_valid), .s_rd_data(st_rd_data),
        .s_wr_en(n1_s_wr_en), .s_wr_addr(n1_s_wr_addr), .s_wr_data(n1_s_wr_data),
        .cross_en(cross_en), .c_rd_addr(n1_c_rd_addr), .c_rd_data(corr_q2),
        .c_wr_en(n1_c_wr_en), .c_wr_addr(n1_c_wr_addr), .c_wr_data(n1_c_wr_data)
    );

    decorr_term_neg2 #(.SAMPLE_WIDTH(32), .WEIGHT_WIDTH(16), .MAX_SAMPLES(MAX_SAMPLES/2), .LOGICAL_ADDR_WIDTH(LOGICAL_ADDR_WIDTH), .STREAM(SAMPLE_MEM != 0)) u_n2 (
        .clk(clk), .rst_n(rst_n),
        .start(dc_start3), .sample_count(dc_pair_count), .done(dc_done3), .busy(),
        .delta(cur_delta), .weight_A_in(cur_weight_A), .weight_B_in(cur_weight_B),
        .samples_A0_in(cur_samples_A[0]), .samples_B0_in(cur_samples_B[0]),
        .samples_A1_in(cur_samples_A[1]), .samples_B1_in(cur_samples_B[1]),
        .weight_A_out(dc_wA3), .weight_B_out(dc_wB3),
        .samples_A0_out(dc_sA3_0), .samples_B0_out(dc_sB3_0),
        .samples_A1_out(dc_sA3_1), .samples_B1_out(dc_sB3_1),
        .host_wr_req(hb_wr_req_n2), .host_wr_addr(hostbus_wr_addr), .host_wr_data(hostbus_wr_data), .host_wr_ready(hb_wr_ready_n2),
        .host_rd_req(hb_rd_req_n2), .host_rd_addr(hostbus_rd_addr), .host_rd_valid(hb_rd_valid_n2), .host_rd_data(hb_rd_data_n2),
        .mem_req(n2_mem_req), .mem_wr_en(n2_mem_wr_en), .mem_addr(n2_mem_addr), .mem_wr_data(n2_mem_wr_data),
        .mem_ready(n2_mem_ready), .mem_rd_valid(n2_mem_rd_valid), .mem_rd_data(n2_mem_rd_data),
        .s_rd_en(n2_s_rd_en), .s_rd_addr(n2_s_rd_addr), .s_rd_valid(st_rd_valid), .s_rd_data(st_rd_data),
        .s_wr_en(n2_s_wr_en), .s_wr_addr(n2_s_wr_addr), .s_wr_data(n2_s_wr_data),
        .cross_en(cross_en), .c_rd_addr(n2_c_rd_addr), .c_rd_data(corr_q2),
        .c_wr_en(n2_c_wr_en), .c_wr_addr(n2_c_wr_addr), .c_wr_data(n2_c_wr_data)
    );

    decorr_term_neg3 #(.SAMPLE_WIDTH(32), .WEIGHT_WIDTH(16), .MAX_SAMPLES(MAX_SAMPLES/2), .LOGICAL_ADDR_WIDTH(LOGICAL_ADDR_WIDTH), .STREAM(SAMPLE_MEM != 0)) u_n3 (
        .clk(clk), .rst_n(rst_n),
        .start(dc_start4), .sample_count(dc_pair_count), .done(dc_done4), .busy(),
        .delta(cur_delta), .weight_A_in(cur_weight_A), .weight_B_in(cur_weight_B),
        .samples_A0_in(cur_samples_A[0]), .samples_B0_in(cur_samples_B[0]),
        .samples_A1_in(cur_samples_A[1]), .samples_B1_in(cur_samples_B[1]),
        .weight_A_out(dc_wA4), .weight_B_out(dc_wB4),
        .samples_A0_out(dc_sA4_0), .samples_B0_out(dc_sB4_0),
        .samples_A1_out(dc_sA4_1), .samples_B1_out(dc_sB4_1),
        .host_wr_req(hb_wr_req_n3), .host_wr_addr(hostbus_wr_addr), .host_wr_data(hostbus_wr_data), .host_wr_ready(hb_wr_ready_n3),
        .host_rd_req(hb_rd_req_n3), .host_rd_addr(hostbus_rd_addr), .host_rd_valid(hb_rd_valid_n3), .host_rd_data(hb_rd_data_n3),
        .mem_req(n3_mem_req), .mem_wr_en(n3_mem_wr_en), .mem_addr(n3_mem_addr), .mem_wr_data(n3_mem_wr_data),
        .mem_ready(n3_mem_ready), .mem_rd_valid(n3_mem_rd_valid), .mem_rd_data(n3_mem_rd_data),
        .s_rd_en(n3_s_rd_en), .s_rd_addr(n3_s_rd_addr), .s_rd_valid(st_rd_valid), .s_rd_data(st_rd_data),
        .s_wr_en(n3_s_wr_en), .s_wr_addr(n3_s_wr_addr), .s_wr_data(n3_s_wr_data)
    );

    decorr_generic #(.SAMPLE_WIDTH(32), .WEIGHT_WIDTH(16), .MAX_SAMPLES(MAX_SAMPLES/2), .LOGICAL_ADDR_WIDTH(LOGICAL_ADDR_WIDTH),
                    .STREAM(SAMPLE_MEM != 0)) u_gen (
        .clk(clk), .rst_n(rst_n),
        .start(dc_start5), .sample_count(dc_pair_count), .term_in(cur_term[3:0]),
        .done(dc_done5), .busy(),
        .delta(cur_delta), .weight_A_in(cur_weight_A), .weight_B_in(cur_weight_B),
        .samples_A0_in(cur_samples_A[0]), .samples_B0_in(cur_samples_B[0]),
        .samples_A1_in(cur_samples_A[1]), .samples_B1_in(cur_samples_B[1]),
        .samples_A2_in(cur_samples_A[2]), .samples_B2_in(cur_samples_B[2]),
        .samples_A3_in(cur_samples_A[3]), .samples_B3_in(cur_samples_B[3]),
        .samples_A4_in(cur_samples_A[4]), .samples_B4_in(cur_samples_B[4]),
        .samples_A5_in(cur_samples_A[5]), .samples_B5_in(cur_samples_B[5]),
        .samples_A6_in(cur_samples_A[6]), .samples_B6_in(cur_samples_B[6]),
        .samples_A7_in(cur_samples_A[7]), .samples_B7_in(cur_samples_B[7]),
        .weight_A_out(dc_wA5), .weight_B_out(dc_wB5),
        .samples_A0_out(dc_sA5_0), .samples_B0_out(dc_sB5_0),
        .samples_A1_out(dc_sA5_1), .samples_B1_out(dc_sB5_1),
        .samples_A2_out(dc_sA5_2), .samples_B2_out(dc_sB5_2),
        .samples_A3_out(dc_sA5_3), .samples_B3_out(dc_sB5_3),
        .samples_A4_out(dc_sA5_4), .samples_B4_out(dc_sB5_4),
        .samples_A5_out(dc_sA5_5), .samples_B5_out(dc_sB5_5),
        .samples_A6_out(dc_sA5_6), .samples_B6_out(dc_sB5_6),
        .samples_A7_out(dc_sA5_7), .samples_B7_out(dc_sB5_7),
        .host_wr_req(hb_wr_req_gen), .host_wr_addr(hostbus_wr_addr), .host_wr_data(hostbus_wr_data), .host_wr_ready(hb_wr_ready_gen),
        .host_rd_req(hb_rd_req_gen), .host_rd_addr(hostbus_rd_addr), .host_rd_valid(hb_rd_valid_gen), .host_rd_data(hb_rd_data_gen),
        .mem_req(gen_mem_req), .mem_wr_en(gen_mem_wr_en), .mem_addr(gen_mem_addr), .mem_wr_data(gen_mem_wr_data),
        .mem_ready(gen_mem_ready), .mem_rd_valid(gen_mem_rd_valid), .mem_rd_data(gen_mem_rd_data),
        .s_rd_en(gen_s_rd_en), .s_rd_addr(gen_s_rd_addr), .s_rd_valid(st_rd_valid), .s_rd_data(st_rd_data),
        .s_wr_en(gen_s_wr_en), .s_wr_addr(gen_s_wr_addr), .s_wr_data(gen_s_wr_data)
    );

    wire signed [31:0] dc_sA0m_0, dc_sA0m_1;
    wire signed [31:0] dc_sA1m_0, dc_sA1m_1;
    wire signed [31:0] dc_sA5m_0, dc_sA5m_1, dc_sA5m_2, dc_sA5m_3, dc_sA5m_4, dc_sA5m_5, dc_sA5m_6, dc_sA5m_7;

    decorr_mono_term17 #(.SAMPLE_WIDTH(32), .WEIGHT_WIDTH(16), .MAX_SAMPLES(MAX_SAMPLES), .LOGICAL_ADDR_WIDTH(LOGICAL_ADDR_WIDTH), .STREAM(SAMPLE_MEM != 0)) u_t17m (
        .clk(clk), .rst_n(rst_n),
        .start(dc_start0m), .sample_count(dc_mono_count), .done(dc_done0m), .busy(),
        .delta(cur_delta), .weight_A_in(cur_weight_A),
        .samples_A0_in(cur_samples_A[0]), .samples_A1_in(cur_samples_A[1]),
        .weight_A_out(dc_wA0m),
        .samples_A0_out(dc_sA0m_0), .samples_A1_out(dc_sA0m_1),
        .host_wr_req(hb_wr_req_t17m), .host_wr_addr(hostbus_wr_addr), .host_wr_data(hostbus_wr_data), .host_wr_ready(hb_wr_ready_t17m),
        .host_rd_req(hb_rd_req_t17m), .host_rd_addr(hostbus_rd_addr), .host_rd_valid(hb_rd_valid_t17m), .host_rd_data(hb_rd_data_t17m),
        .mem_req(t17m_mem_req), .mem_wr_en(t17m_mem_wr_en), .mem_addr(t17m_mem_addr), .mem_wr_data(t17m_mem_wr_data),
        .mem_ready(t17m_mem_ready), .mem_rd_valid(t17m_mem_rd_valid), .mem_rd_data(t17m_mem_rd_data),
        .s_rd_en(t17m_s_rd_en), .s_rd_addr(t17m_s_rd_addr), .s_rd_valid(st_rd_valid), .s_rd_data(st_rd_data),
        .s_wr_en(t17m_s_wr_en), .s_wr_addr(t17m_s_wr_addr), .s_wr_data(t17m_s_wr_data)
    );

    decorr_mono_term18 #(.SAMPLE_WIDTH(32), .WEIGHT_WIDTH(16), .MAX_SAMPLES(MAX_SAMPLES), .LOGICAL_ADDR_WIDTH(LOGICAL_ADDR_WIDTH), .STREAM(SAMPLE_MEM != 0)) u_t18m (
        .clk(clk), .rst_n(rst_n),
        .start(dc_start1m), .sample_count(dc_mono_count), .done(dc_done1m), .busy(),
        .delta(cur_delta), .weight_A_in(cur_weight_A),
        .samples_A0_in(cur_samples_A[0]), .samples_A1_in(cur_samples_A[1]),
        .weight_A_out(dc_wA1m),
        .samples_A0_out(dc_sA1m_0), .samples_A1_out(dc_sA1m_1),
        .host_wr_req(hb_wr_req_t18m), .host_wr_addr(hostbus_wr_addr), .host_wr_data(hostbus_wr_data), .host_wr_ready(hb_wr_ready_t18m),
        .host_rd_req(hb_rd_req_t18m), .host_rd_addr(hostbus_rd_addr), .host_rd_valid(hb_rd_valid_t18m), .host_rd_data(hb_rd_data_t18m),
        .mem_req(t18m_mem_req), .mem_wr_en(t18m_mem_wr_en), .mem_addr(t18m_mem_addr), .mem_wr_data(t18m_mem_wr_data),
        .mem_ready(t18m_mem_ready), .mem_rd_valid(t18m_mem_rd_valid), .mem_rd_data(t18m_mem_rd_data),
        .s_rd_en(t18m_s_rd_en), .s_rd_addr(t18m_s_rd_addr), .s_rd_valid(st_rd_valid), .s_rd_data(st_rd_data),
        .s_wr_en(t18m_s_wr_en), .s_wr_addr(t18m_s_wr_addr), .s_wr_data(t18m_s_wr_data)
    );

    decorr_mono_generic #(.SAMPLE_WIDTH(32), .WEIGHT_WIDTH(16), .MAX_SAMPLES(MAX_SAMPLES), .LOGICAL_ADDR_WIDTH(LOGICAL_ADDR_WIDTH),
                         .STREAM(SAMPLE_MEM != 0)) u_genm (
        .clk(clk), .rst_n(rst_n),
        .start(dc_start5m), .sample_count(dc_mono_count), .term_in(cur_term[3:0]), .done(dc_done5m), .busy(),
        .delta(cur_delta), .weight_A_in(cur_weight_A),
        .samples_A0_in(cur_samples_A[0]), .samples_A1_in(cur_samples_A[1]),
        .samples_A2_in(cur_samples_A[2]), .samples_A3_in(cur_samples_A[3]),
        .samples_A4_in(cur_samples_A[4]), .samples_A5_in(cur_samples_A[5]),
        .samples_A6_in(cur_samples_A[6]), .samples_A7_in(cur_samples_A[7]),
        .weight_A_out(dc_wA5m),
        .samples_A0_out(dc_sA5m_0), .samples_A1_out(dc_sA5m_1), .samples_A2_out(dc_sA5m_2), .samples_A3_out(dc_sA5m_3),
        .samples_A4_out(dc_sA5m_4), .samples_A5_out(dc_sA5m_5), .samples_A6_out(dc_sA5m_6), .samples_A7_out(dc_sA5m_7),
        .host_wr_req(hb_wr_req_genm), .host_wr_addr(hostbus_wr_addr), .host_wr_data(hostbus_wr_data), .host_wr_ready(hb_wr_ready_genm),
        .host_rd_req(hb_rd_req_genm), .host_rd_addr(hostbus_rd_addr), .host_rd_valid(hb_rd_valid_genm), .host_rd_data(hb_rd_data_genm),
        .mem_req(genm_mem_req), .mem_wr_en(genm_mem_wr_en), .mem_addr(genm_mem_addr), .mem_wr_data(genm_mem_wr_data),
        .mem_ready(genm_mem_ready), .mem_rd_valid(genm_mem_rd_valid), .mem_rd_data(genm_mem_rd_data),
        .s_rd_en(genm_s_rd_en), .s_rd_addr(genm_s_rd_addr), .s_rd_valid(st_rd_valid), .s_rd_data(st_rd_data),
        .s_wr_en(genm_s_wr_en), .s_wr_addr(genm_s_wr_addr), .s_wr_data(genm_s_wr_data)
    );

    reg dc_done_cur;
    always @(*) begin
        if (mono) begin
            case (cur_core_sel)
                CORE_TERM17:  dc_done_cur = dc_done0m;
                CORE_TERM18:  dc_done_cur = dc_done1m;
                default:      dc_done_cur = dc_done5m;
            endcase
        end else case (cur_core_sel)
            CORE_TERM17:  dc_done_cur = dc_done0;
            CORE_TERM18:  dc_done_cur = dc_done1;
            CORE_NEG1:    dc_done_cur = dc_done2;
            CORE_NEG2:    dc_done_cur = dc_done3;
            CORE_NEG3:    dc_done_cur = dc_done4;
            default:      dc_done_cur = dc_done5;
        endcase
    end

    assign corr_raddr = postproc_active ? postproc_in_rd_addr : (sel_n2 ? n2_c_rd_addr : n1_c_rd_addr);

    reg signed [31:0] final_stage_buf [0:MAX_SAMPLES-1];
    reg signed [31:0] final_stage_rd_data;
    wire [RAW_ADDR_WIDTH-1:0] final_stage_rd_addr_mux =
        dbg_final_rd_en ? dbg_final_rd_addr : postproc_in_rd_addr;
    always @(posedge clk) begin
        final_stage_rd_data <= final_stage_buf[final_stage_rd_addr_mux];
    end
    assign dbg_final_rd_data = final_stage_rd_data;

    reg                       postproc_start;
    wire                      postproc_done, postproc_busy;
    wire signed [31:0]        postproc_crc_out;
    wire                      postproc_muted;
    wire [15:0]                postproc_mute_position;
    wire [31:0]                postproc_mute_value;

    gw_postproc #(.SAMPLE_WIDTH(32), .MAX_SAMPLES(MAX_SAMPLES)) u_postproc (
        .clk(clk), .rst_n(rst_n),
        .start(postproc_start), .unit_count(mono ? dc_mono_count : dc_pair_count),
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
        .crc_in(crc_in), .crc_out(postproc_crc_out), .muted(postproc_muted), .mute_position(postproc_mute_position), .mute_value(postproc_mute_value),
        .done(postproc_done), .busy(postproc_busy),
        .in_rd_addr(postproc_in_rd_addr), .in_rd_data(final_stage_rd_data),
        .out_rd_addr(out_rd_addr), .out_rd_data(out_rd_data)
    );

    assign crc_out       = postproc_crc_out;
    assign muted          = postproc_muted;
    assign mute_position = postproc_mute_position;
    assign mute_value    = postproc_mute_value;

    reg signed [15:0] cap_weight_A, cap_weight_B;
    always @(*) begin
        if (mono) begin
            cap_weight_B = stage_weight_B[cur_stage];
            case (cur_core_sel)
                CORE_TERM17:  cap_weight_A = dc_wA0m;
                CORE_TERM18:  cap_weight_A = dc_wA1m;
                default:      cap_weight_A = dc_wA5m;
            endcase
        end else begin
            case (cur_core_sel)
                CORE_TERM17:  begin cap_weight_A = dc_wA0; cap_weight_B = dc_wB0; end
                CORE_TERM18:  begin cap_weight_A = dc_wA1; cap_weight_B = dc_wB1; end
                CORE_NEG1:    begin cap_weight_A = dc_wA2; cap_weight_B = dc_wB2; end
                CORE_NEG2:    begin cap_weight_A = dc_wA3; cap_weight_B = dc_wB3; end
                CORE_NEG3:    begin cap_weight_A = dc_wA4; cap_weight_B = dc_wB4; end
                default:      begin cap_weight_A = dc_wA5; cap_weight_B = dc_wB5; end
            endcase
        end
    end

    reg signed [31:0] cap_samples_A [0:7];
    reg signed [31:0] cap_samples_B [0:7];
    integer cap_j;
    always @(*) begin
        if (mono) begin
            for (cap_j = 0; cap_j < 8; cap_j = cap_j + 1)
                cap_samples_B[cap_j] = cur_samples_B[cap_j];
            case (cur_core_sel)
                CORE_TERM17: begin
                    cap_samples_A[0]=dc_sA0m_0; cap_samples_A[1]=dc_sA0m_1;
                    for (cap_j=2; cap_j<8; cap_j=cap_j+1) cap_samples_A[cap_j]=cur_samples_A[cap_j];
                end
                CORE_TERM18: begin
                    cap_samples_A[0]=dc_sA1m_0; cap_samples_A[1]=dc_sA1m_1;
                    for (cap_j=2; cap_j<8; cap_j=cap_j+1) cap_samples_A[cap_j]=cur_samples_A[cap_j];
                end
                default: begin
                    cap_samples_A[0]=dc_sA5m_0; cap_samples_A[1]=dc_sA5m_1; cap_samples_A[2]=dc_sA5m_2; cap_samples_A[3]=dc_sA5m_3;
                    cap_samples_A[4]=dc_sA5m_4; cap_samples_A[5]=dc_sA5m_5; cap_samples_A[6]=dc_sA5m_6; cap_samples_A[7]=dc_sA5m_7;
                end
            endcase
        end else begin
            case (cur_core_sel)
                CORE_TERM17: begin cap_samples_A[0]=dc_sA0_0; cap_samples_B[0]=dc_sB0_0; cap_samples_A[1]=dc_sA0_1; cap_samples_B[1]=dc_sB0_1;
                    for (cap_j=2; cap_j<8; cap_j=cap_j+1) begin cap_samples_A[cap_j]=cur_samples_A[cap_j]; cap_samples_B[cap_j]=cur_samples_B[cap_j]; end end
                CORE_TERM18: begin cap_samples_A[0]=dc_sA1_0; cap_samples_B[0]=dc_sB1_0; cap_samples_A[1]=dc_sA1_1; cap_samples_B[1]=dc_sB1_1;
                    for (cap_j=2; cap_j<8; cap_j=cap_j+1) begin cap_samples_A[cap_j]=cur_samples_A[cap_j]; cap_samples_B[cap_j]=cur_samples_B[cap_j]; end end
                CORE_NEG1: begin cap_samples_A[0]=dc_sA2_0; cap_samples_B[0]=dc_sB2_0; cap_samples_A[1]=dc_sA2_1; cap_samples_B[1]=dc_sB2_1;
                    for (cap_j=2; cap_j<8; cap_j=cap_j+1) begin cap_samples_A[cap_j]=cur_samples_A[cap_j]; cap_samples_B[cap_j]=cur_samples_B[cap_j]; end end
                CORE_NEG2: begin cap_samples_A[0]=dc_sA3_0; cap_samples_B[0]=dc_sB3_0; cap_samples_A[1]=dc_sA3_1; cap_samples_B[1]=dc_sB3_1;
                    for (cap_j=2; cap_j<8; cap_j=cap_j+1) begin cap_samples_A[cap_j]=cur_samples_A[cap_j]; cap_samples_B[cap_j]=cur_samples_B[cap_j]; end end
                CORE_NEG3: begin cap_samples_A[0]=dc_sA4_0; cap_samples_B[0]=dc_sB4_0; cap_samples_A[1]=dc_sA4_1; cap_samples_B[1]=dc_sB4_1;
                    for (cap_j=2; cap_j<8; cap_j=cap_j+1) begin cap_samples_A[cap_j]=cur_samples_A[cap_j]; cap_samples_B[cap_j]=cur_samples_B[cap_j]; end end
                default: begin
                    cap_samples_A[0]=dc_sA5_0; cap_samples_A[1]=dc_sA5_1; cap_samples_A[2]=dc_sA5_2; cap_samples_A[3]=dc_sA5_3;
                    cap_samples_A[4]=dc_sA5_4; cap_samples_A[5]=dc_sA5_5; cap_samples_A[6]=dc_sA5_6; cap_samples_A[7]=dc_sA5_7;
                    cap_samples_B[0]=dc_sB5_0; cap_samples_B[1]=dc_sB5_1; cap_samples_B[2]=dc_sB5_2; cap_samples_B[3]=dc_sB5_3;
                    cap_samples_B[4]=dc_sB5_4; cap_samples_B[5]=dc_sB5_5; cap_samples_B[6]=dc_sB5_6; cap_samples_B[7]=dc_sB5_7;
                end
            endcase
        end
    end
    localparam S_IDLE               = 0;
    localparam S_RUN_ENTROPY        = 1;
    localparam S_WAIT_ENTROPY       = 2;
    localparam S_SEED_READ_ISSUE    = 3;
    localparam S_SEED_READ_WAIT     = 4;
    localparam S_SEED_WRITE_ISSUE   = 5;
    localparam S_SEED_WRITE_WAIT    = 6;
    localparam S_LOAD_SAMPLES_ISSUE = 7;
    localparam S_LOAD_SAMPLES_WAIT  = 8;
    localparam S_LOAD_SAMPLES_CAP   = 9;
    localparam S_RUN_STAGE          = 10;
    localparam S_WAIT_STAGE         = 11;
    localparam S_CAPTURE_RESULT     = 12;
    localparam S_STORE_SAMPLES      = 13;
    localparam S_STAGE_ADVANCE      = 14;
    localparam S_FINAL_READ_ISSUE   = 15;
    localparam S_FINAL_READ_WAIT    = 16;
    localparam S_RUN_POSTPROC       = 17;
    localparam S_WAIT_POSTPROC      = 18;
    localparam S_DONE               = 19;
    localparam S_ERROR              = 20;
    localparam S_SEED_STREAM        = 21;
    localparam S_FINAL_STREAM       = 22;
    // num_terms == 0 (no decorrelation, e.g. a digital-silence block): go from the seed straight to the final read-out
    // (running stage 0 would use whatever stage-0 configuration and samples the previous block left, and a block without terms
    // decoded after one with terms would come out wrong). Two clocks of
    // wait let the last seed write land before the read-out starts.
    localparam S_NOTERMS            = 23;
    localparam STREAM_IO            = (SAMPLE_MEM != 0);


    reg [4:0] state;
    reg [RAW_ADDR_WIDTH-1:0] copy_addr;
    reg [RAW_ADDR_WIDTH-1:0] last_raw_addr;
    reg [2:0] sample_idx;
    integer fi;

    reg  [FLAT_ADDR_WIDTH-1:0] load_flat_addr;
    reg  signed [31:0] load_a_data, load_b_data;
    always @(posedge clk) begin
        load_a_data <= stage_samples_A_flat[load_flat_addr];
        load_b_data <= stage_samples_B_flat[load_flat_addr];
    end

    // Write ports of result_samples_A/B_flat and final_stage_buf live in their own small always blocks: Yosys only infers block RAM for a memory
    // written from a dedicated process (not from the big FSM block with an asynchronous reset). Falling back to flip-flops overflowed the ECP5
    // budget (reference 15.5). The FSM still decides when and where each write happens.
    wire result_store_en = (state == S_STORE_SAMPLES);
    wire [FLAT_ADDR_WIDTH-1:0] result_store_addr = {cur_stage, sample_idx};
    always @(posedge clk) begin
        if (result_store_en) begin
            result_samples_A_flat[result_store_addr] <= cap_samples_A[sample_idx];
            result_samples_B_flat[result_store_addr] <= cap_samples_B[sample_idx];
        end
    end

    // Streaming final read-out: the read presented in cycle c (fs_rd_en) returns data in c+2, together with cp_bv.
    wire fin_st_wr   = (state == S_FINAL_STREAM) && cp_bv;
    wire final_wr_en = ((state == S_FINAL_READ_WAIT) && hostbus_rd_valid) || fin_st_wr;
    wire [RAW_ADDR_WIDTH-1:0] final_wr_addr = fin_st_wr ? cp_baddr : copy_addr;
    wire signed [31:0]        final_wr_data = fin_st_wr ? st_rd_data : hostbus_rd_data;
    always @(posedge clk) begin
        if (final_wr_en) final_stage_buf[final_wr_addr] <= final_wr_data;
    end

    reg [15:0] final_wr_count;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            final_wr_count <= 16'd0;
        end else if (start) begin
            final_wr_count <= 16'd0;
        end else if (final_wr_en) begin
            final_wr_count <= final_wr_count + 16'd1;
        end
    end
    assign dbg_final_wr_count = final_wr_count;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            done           <= 1'b0;
            busy           <= 1'b0;
            gw_start       <= 1'b0;
            copy_addr      <= 0;
            last_raw_addr  <= 0;
            dc_pair_count  <= 0;
            dc_mono_count  <= 0;
            gw_out_rd_addr <= 0;
            cur_stage      <= 0;
            sample_idx     <= 0;
            dc_start_pulse <= 1'b0;
            hostbus_wr_req <= 1'b0;
            hostbus_rd_req <= 1'b0;
            postproc_start  <= 1'b0;
            postproc_active <= 1'b0;
            fs_rd_en <= 1'b0; fs_wr_en <= 1'b0; fs_rd_addr <= 0; fs_wr_addr <= 0; fs_wr_data <= 0;
            cp_go <= 1'b0; cp_ptr <= 0; cp_av <= 1'b0; cp_bv <= 1'b0;
        end else begin
            gw_start       <= 1'b0;
            fs_rd_en       <= 1'b0;
            fs_wr_en       <= 1'b0;
            dc_start_pulse <= 1'b0;
            postproc_start <= 1'b0;
            done           <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (start) begin
                        busy          <= 1'b1;
                        // sample_count == 0 is a legal request ("no new samples"): without this guard sample_count-1 wraps to all ones and the seed and
                        // final-readout loops would run for 4096 iterations.
                        last_raw_addr <= (sample_count == 0) ? {RAW_ADDR_WIDTH{1'b0}}
                                                              : (sample_count[RAW_ADDR_WIDTH-1:0] - 1'b1);
                        dc_pair_count <= sample_count[RAW_ADDR_WIDTH:1];
                        dc_mono_count <= sample_count;
                        cur_stage     <= 0;

                        // With no new samples, skip the whole pipeline. Do NOT clear busy / set done here in the same cycle as busy <= 1 above (the last
                        // non-blocking assignment wins and busy would never pulse); route to S_DONE and let it clear busy one cycle later (reference 15.3).
                        if (sample_count == 0) begin
                            state <= S_DONE;
                        end else begin
                            state <= S_RUN_ENTROPY;
                        end
                    end
                end

                S_RUN_ENTROPY: begin
                    gw_start <= 1'b1;
                    state    <= S_WAIT_ENTROPY;
                end

                S_WAIT_ENTROPY: begin
                    if (gw_done) begin
                        copy_addr <= 0;
                        cp_go     <= 1'b1; cp_ptr <= 0; cp_av <= 1'b0; cp_bv <= 1'b0;
                        state     <= STREAM_IO ? S_SEED_STREAM : S_SEED_READ_ISSUE;
                    end else if (error && !gw_start) begin
                        // !gw_start: the entropy decoder clears a previous run's error one clock after it sees start, i.e. at
                        // the end of this state's first clock; without the guard a stale error ended the new run at once (the chunk
                        // after a failed one - a chunk retry, or the first chunk of the block after a damaged block - decoded nothing)
                        state <= S_ERROR;
                    end
                end

                S_SEED_READ_ISSUE: begin
                    gw_out_rd_addr <= copy_addr;
                    state          <= S_SEED_READ_WAIT;
                end

                S_SEED_READ_WAIT: begin
                    state <= S_SEED_WRITE_ISSUE;
                end

                S_SEED_WRITE_ISSUE: begin
                    hostbus_wr_req  <= 1'b1;
                    hostbus_wr_addr <= copy_addr;
                    hostbus_wr_data <= gw_out_rd_data;
                    state           <= S_SEED_WRITE_WAIT;
                end

                S_SEED_WRITE_WAIT: begin
                    if (!hostbus_wr_ready) begin
                        hostbus_wr_req <= 1'b1;
                    end else begin
                        hostbus_wr_req <= 1'b0;
                        if (copy_addr == last_raw_addr) begin
                            sample_idx <= 0;
                            state      <= (num_terms == 5'd0) ? S_NOTERMS : S_LOAD_SAMPLES_ISSUE;
                        end else begin
                            copy_addr <= copy_addr + 1;
                            state     <= S_SEED_READ_ISSUE;
                        end
                    end
                end

                // Seed, streaming: entropy output word p (address register set in cycle c-1, data register valid in c+1) is written to
                // sample-buffer word p one clock later from registers (fs_wr_*).
                S_SEED_STREAM: begin
                    if (cp_go) begin
                        gw_out_rd_addr <= cp_ptr;
                        cp_ptr         <= cp_ptr + 1'b1;
                        if (cp_ptr == last_raw_addr) cp_go <= 1'b0;
                    end
                    cp_av <= cp_go;  cp_aaddr <= cp_ptr;   cp_alast <= cp_go && (cp_ptr == last_raw_addr);
                    cp_bv <= cp_av;  cp_baddr <= cp_aaddr; cp_blast <= cp_alast;
                    if (cp_bv) begin
                        fs_wr_en   <= 1'b1;
                        fs_wr_addr <= cp_baddr;
                        fs_wr_data <= gw_out_rd_data;
                        if (cp_blast) begin
                            sample_idx <= 0;
                            state      <= (num_terms == 5'd0) ? S_NOTERMS : S_LOAD_SAMPLES_ISSUE;
                        end
                    end
                end

                // Final read-out, streaming: sample-buffer word p is read (presented in cycle c, data in c+2 with cp_bv) into final_stage_buf.
                S_FINAL_STREAM: begin
                    if (cp_go) begin
                        fs_rd_en   <= 1'b1;
                        fs_rd_addr <= cp_ptr;
                        cp_ptr     <= cp_ptr + 1'b1;
                        if (cp_ptr == last_raw_addr) cp_go <= 1'b0;
                    end
                    cp_av <= fs_rd_en; cp_aaddr <= fs_rd_addr; cp_alast <= fs_rd_en && (fs_rd_addr == last_raw_addr);
                    cp_bv <= cp_av;    cp_baddr <= cp_aaddr;   cp_blast <= cp_alast;
                    if (cp_bv && cp_blast) begin
                        postproc_active <= 1'b1;
                        state           <= S_RUN_POSTPROC;
                    end
                end

                S_NOTERMS: begin
                    if (sample_idx == 3'd2) begin
                        copy_addr <= 0;
                        cp_go     <= 1'b1; cp_ptr <= 0; cp_av <= 1'b0; cp_bv <= 1'b0;
                        state     <= STREAM_IO ? S_FINAL_STREAM : S_FINAL_READ_ISSUE;
                    end else begin
                        sample_idx <= sample_idx + 3'd1;
                    end
                end

                S_LOAD_SAMPLES_ISSUE: begin
                    load_flat_addr <= {cur_stage, sample_idx};
                    state          <= S_LOAD_SAMPLES_WAIT;
                end

                S_LOAD_SAMPLES_WAIT: begin
                    state <= S_LOAD_SAMPLES_CAP;
                end

                S_LOAD_SAMPLES_CAP: begin
                    cur_samples_A[sample_idx] <= load_a_data;
                    cur_samples_B[sample_idx] <= load_b_data;

                    if (sample_idx == 3'd7) begin
                        state <= S_RUN_STAGE;
                    end else begin
                        sample_idx <= sample_idx + 3'd1;
                        state      <= S_LOAD_SAMPLES_ISSUE;
                    end
                end

                S_RUN_STAGE: begin
                    dc_start_pulse <= 1'b1;
                    state          <= S_WAIT_STAGE;
                end

                S_WAIT_STAGE: begin
                    if (dc_done_cur) begin
                        state <= S_CAPTURE_RESULT;
                    end
                end

                S_CAPTURE_RESULT: begin
                    result_weight_A[cur_stage] <= cap_weight_A;
                    result_weight_B[cur_stage] <= cap_weight_B;
                    sample_idx    <= 0;
                    state         <= S_STORE_SAMPLES;
                end

                S_STORE_SAMPLES: begin
                    if (sample_idx == 3'd7) begin
                        state <= S_STAGE_ADVANCE;
                    end else begin
                        sample_idx <= sample_idx + 3'd1;
                    end
                end

                S_STAGE_ADVANCE: begin
                    if (cur_stage + 1 >= num_terms) begin
                        copy_addr <= 0;
                        cp_go     <= 1'b1; cp_ptr <= 0; cp_av <= 1'b0; cp_bv <= 1'b0;
                        state     <= STREAM_IO ? S_FINAL_STREAM : S_FINAL_READ_ISSUE;
                    end else begin
                        cur_stage  <= cur_stage + 1;
                        sample_idx <= 0;
                        state      <= S_LOAD_SAMPLES_ISSUE;
                    end
                end

                S_FINAL_READ_ISSUE: begin
                    hostbus_rd_req  <= 1'b1;
                    hostbus_rd_addr <= copy_addr;
                    state           <= S_FINAL_READ_WAIT;
                end

                S_FINAL_READ_WAIT: begin
                    if (!hostbus_rd_valid) begin
                        hostbus_rd_req <= 1'b1;
                    end else begin
                        hostbus_rd_req <= 1'b0;
                        if (copy_addr == last_raw_addr) begin
                            postproc_active <= 1'b1;
                            state           <= S_RUN_POSTPROC;
                        end else begin
                            copy_addr <= copy_addr + 1;
                            state     <= S_FINAL_READ_ISSUE;
                        end
                    end
                end

                S_RUN_POSTPROC: begin
                    postproc_start <= 1'b1;
                    state          <= S_WAIT_POSTPROC;
                end

                S_WAIT_POSTPROC: begin
                    if (postproc_done) begin
                        postproc_active <= 1'b0;
                        state           <= S_DONE;
                    end
                end

                S_DONE: begin
                    busy      <= 1'b0;
                    done      <= 1'b1;
                    copy_addr <= 0;
                    state     <= S_IDLE;
                end

                S_ERROR: begin
                    busy      <= 1'b0;
                    done      <= 1'b1;
                    copy_addr <= 0;
                    cur_stage <= 0;
                    state     <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    assign debug_dc_state = state;
    assign debug_copy_addr = {{(16-RAW_ADDR_WIDTH){1'b0}}, copy_addr};
    assign debug_hostbus_rd_valid = hostbus_rd_valid;
    assign debug_hostbus_rd_req   = hostbus_rd_req;

endmodule