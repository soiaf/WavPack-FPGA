// SPDX-License-Identifier: BSD-3-Clause
// gw_postproc.v   post-decorrelation processing (the tail of the reference unpack_samples())
//
// For each unit (a stereo pair, or one mono value):
//   1. JOINT_STEREO (stereo only): bptr[0] += (bptr[1] -= (bptr[0] >> 1)); b is updated first and a uses the new b, as in the reference.
//   2. Mute check: if |x| > mute_limit (a per-block constant precomputed by the host) processing stops at that point and `muted` /
//      `mute_position` report it. The caller's policy of zeroing the output is NOT applied here (reference 15.9).
//   3. CRC: crc = (crc*3 + a)*3 + b for stereo, crc*3 + a for mono, only over values processed before a mute. x*3 is (x<<1)+x.
//   4. fixup_samples: FLOAT has absolute priority; otherwise the INT32 per-value transform runs first and its result then goes through the
//      hybrid clamp-then-shift (min_value/max_value decide whether to clamp, min_shifted/max_shifted are the replacement values) or the plain
//      per-block shift. The two INT32 sub-cases: "fold into shift" needs no hardware (the host passes the adjusted shift); the per-value one is here.
//   5. FALSE_STEREO: the mono-path values are processed first (steps 1..4), then each is duplicated into a stereo pair, iterating backwards so
//      no write lands on a source value that has not been read yet.
// Reads the decorrelated values (registered read: data one clock after the address) and writes its own output memory, which the host reads the same way.
// Timing: two registered pipeline stages, S_COMBINE (joint-stereo adds) and S_FIXUP1 (float negate/shift or INT32 transform); reference 15.19.
// Hybrid lossless (wvc): S_W0 .. S_W4 replace S_COMBINE. The corrections (in_c_rd_data, read
// with the samples) are added to the lossy values, joint stereo runs on the corrected and on the lossy pair, and with shape_en noise
// shaping per channel: acc += delta, w = acc >> 16, temp = -apply_weight(w, error); NEW_SHAPING with w < 0 and temp != 0:
// temp == error moves temp one toward zero and error = temp - corr, otherwise error = -corr (corr = corrected - lossy after joint
// stereo); the value is corrected - temp. Mute check, CRC and fixups then run on it. error / acc carry across calls
// (shape_*_in at start, shape_*_out at the end).

module gw_postproc #(
    parameter SAMPLE_WIDTH = 32,
    parameter MAX_SAMPLES  = 4096
) (
    input  wire clk,
    input  wire rst_n,

    input  wire        start,
    input  wire [15:0] unit_count,
                                      // number of VALUES to process (the reference's own sample_count), not the doubled raw count used elsewhere
    input  wire         mono,
    input  wire         joint_stereo,
    input  wire         false_stereo,
    input  wire         hybrid_flag,
    input  wire         float_mode,
    input  wire signed [7:0] float_shift_amount,
    input  wire         int32_per_value_mode,
                                       // INT32 per-value transform enable (the host decides which sub-case applies).
    input  wire [7:0]   int32_zeros, int32_ones, int32_dups,
    input  wire [4:0]   shift,

    input  wire signed [31:0] mute_limit,
    input  wire signed [31:0] min_value,   max_value,
    input  wire signed [31:0] min_shifted, max_shifted,

    input  wire         wvc_mode,
    input  wire         shape_en,
    input  wire         new_shape,
    input  wire signed [31:0] shape_delta0, shape_delta1,
    input  wire signed [31:0] shape_err_in0, shape_err_in1, shape_acc_in0, shape_acc_in1,
    output reg  signed [31:0] shape_err_out0, shape_err_out1, shape_acc_out0, shape_acc_out1,
    input  wire signed [31:0] in_c_rd_data,

    input  wire signed [31:0] crc_in,
    output reg  signed [31:0] crc_out,
    output reg                muted,
    output reg  [15:0]        mute_position,
    output reg  [31:0]        mute_value,      // the sample that caused the mute (diagnostics)

    output reg  done,
    output reg  busy,

    output wire [$clog2(MAX_SAMPLES)-1:0] in_rd_addr,
    input  wire signed [31:0]             in_rd_data,

    input  wire [$clog2(MAX_SAMPLES)-1:0] out_rd_addr,
    output wire signed [31:0]             out_rd_data
);

    localparam ADDR_WIDTH = $clog2(MAX_SAMPLES);

    // Own output memory. The write side is combinational from `state`: a registered write enable/address/data was one clock stale against the memory block and shifted every output by one position (reference 15.19).
    reg signed [SAMPLE_WIDTH-1:0] out_mem [0:MAX_SAMPLES-1];

    reg signed [31:0] out_rd_data_reg;
    always @(posedge clk) begin
        out_rd_data_reg <= out_mem[out_rd_addr];
    end
    assign out_rd_data = out_rd_data_reg;

    // --- Working state ---
    reg [ADDR_WIDTH-1:0] rd_addr_a, rd_addr_b;
    reg signed [31:0]    val_a, val_b;
    reg signed [31:0]    val_a_final, val_b_final;
    reg signed [31:0]    crc;
    reg [15:0]            idx;
    reg [ADDR_WIDTH-1:0] mono_out_idx;

    // --- Joint-stereo transform (stereo only) -- exact evaluation order:
    // bptr[1] is computed first, bptr[0] uses that NEW value. ---
    wire signed [31:0] js_new_b = val_b - (val_a >>> 1);
    wire signed [31:0] js_new_a = val_a + js_new_b;

    wire signed [31:0] final_a = (joint_stereo && !mono) ? js_new_a : val_a;
    wire signed [31:0] final_b = (joint_stereo && !mono) ? js_new_b : val_b;

    // Registered joint-stereo result (S_COMBINE): the two chained 32-bit adds were the critical path (reference 15.19).
    reg signed [31:0] final_a_reg, final_b_reg;

    wire signed [31:0] abs_a = final_a_reg[31] ? -final_a_reg : final_a_reg;
    wire signed [31:0] abs_b = final_b_reg[31] ? -final_b_reg : final_b_reg;
    wire this_unit_muted = (abs_a > mute_limit) || (!mono && (abs_b > mute_limit));

    wire signed [31:0] crc_after_a = (crc <<< 1) + crc + final_a_reg;
    // crc_after_a is registered in S_FIXUP0 (crc_a_reg); S_PROCESS adds channel B from it (for 75 MHz timing)
    reg  signed [31:0] crc_a_reg, pre_a_reg, pre_b_reg;
    wire signed [31:0] crc_after_b = (crc_a_reg <<< 1) + crc_a_reg + final_b_reg;
    wire signed [31:0] crc_next = mono ? crc_a_reg : crc_after_b;

    // fixup_value is split in two: stage 1 (float negate + shift, or the INT32 transform) is registered in S_FIXUP1, stage 2 (overflow clamp, or hybrid clamp-then-shift) runs in S_PROCESS. Float has priority; INT32 and the shift are sequential, not exclusive (reference 15.19).
    function signed [31:0] fixup_stage1;
        input signed [31:0] v;
        input                is_float;
        input signed [7:0]   float_sh;
        input                int32_pv;
        input [7:0]          i32_zeros, i32_ones, i32_dups;
        reg [5:0]            float_sh_abs;
                                              // Shift amount is [5:0]: the host clamps it to [-32,32]; the narrow width removes dead barrel-shifter stages.
        reg                  vbit;
        begin
            if (is_float) begin
                // float_values(): shift applied in the direction of its sign; the overflow clamp is in fixup_stage2.
                float_sh_abs = float_sh[7] ? -float_sh : float_sh;
                if (float_sh > 0)
                    fixup_stage1 = v <<< float_sh_abs;
                else if (float_sh < 0)
                    fixup_stage1 = v >>> float_sh_abs;
                else
                    fixup_stage1 = v;
            end else begin
                // INT32 per-value transform (no-op when int32_pv is clear); exactly one of i32_zeros/ones/dups is non-zero.
                if (int32_pv && i32_zeros != 0)
                    fixup_stage1 = v <<< i32_zeros;
                else if (int32_pv && i32_ones != 0)
                    fixup_stage1 = ((v + 32'sd1) <<< i32_ones) - 32'sd1;
                else if (int32_pv && i32_dups != 0) begin
                    vbit = v[0];
                    fixup_stage1 = ((v + {31'b0, vbit}) <<< i32_dups) - {31'b0, vbit};
                end else
                    fixup_stage1 = v;
            end
        end
    endfunction

    // fixup_stage1 split for 75 MHz: fixup_pre (S_FIXUP0) does the INT32 "+ 1" / "+ v[0]" add, fixup_post (S_FIXUP1) the
    // shift and the final subtract. fixup_post(fixup_pre(v), v[0]) == fixup_stage1(v) for every mode.
    function signed [31:0] fixup_pre;
        input signed [31:0] v;
        input                is_float;
        input                int32_pv;
        input [7:0]          i32_zeros, i32_ones, i32_dups;
        begin
            if (!is_float && int32_pv && i32_zeros == 0 && i32_ones != 0)      fixup_pre = v + 32'sd1;
            else if (!is_float && int32_pv && i32_zeros == 0 && i32_dups != 0) fixup_pre = v + {31'b0, v[0]};
            else                                                               fixup_pre = v;
        end
    endfunction
    function signed [31:0] fixup_post;
        input signed [31:0] p;
        input                vbit;
        input                is_float;
        input signed [7:0]   float_sh;
        input                int32_pv;
        input [7:0]          i32_zeros, i32_ones, i32_dups;
        reg [5:0]            float_sh_abs;
        begin
            if (is_float) begin
                float_sh_abs = float_sh[7] ? -float_sh : float_sh;
                if (float_sh > 0)      fixup_post = p <<< float_sh_abs;
                else if (float_sh < 0) fixup_post = p >>> float_sh_abs;
                else                   fixup_post = p;
            end else if (int32_pv && i32_zeros != 0) fixup_post = p <<< i32_zeros;
            else if (int32_pv && i32_ones != 0)      fixup_post = (p <<< i32_ones) - 32'sd1;
            else if (int32_pv && i32_dups != 0)      fixup_post = (p <<< i32_dups) - {31'b0, vbit};
            else                                     fixup_post = p;
        end
    endfunction

    // The block's shift mode and amount for fixup_post, registered (for 75 MHz timing): they are block constants, set long before the first
    // sample reaches S_FIXUP1. pp_amt is 6 bits: the float shift is clamped to [-32, 32] by the host, INT32 shifts are below 32.
    reg       pp_left, pp_right;
    reg [5:0] pp_amt;
    reg [1:0] pp_sub;             // 0: none, 1: subtract 1 (INT32 ones), 2: subtract v[0] (INT32 dups)
    always @(posedge clk) begin
        pp_left  <= float_mode ? (float_shift_amount > 0)
                               : (int32_per_value_mode && (int32_zeros != 0 || int32_ones != 0 || int32_dups != 0));
        pp_right <= float_mode && (float_shift_amount < 0);
        pp_amt   <= float_mode ? (float_shift_amount[7] ? -float_shift_amount[5:0] : float_shift_amount[5:0])
                 : (int32_zeros != 0) ? int32_zeros[5:0] : (int32_ones != 0) ? int32_ones[5:0] : int32_dups[5:0];
        pp_sub   <= (float_mode || !int32_per_value_mode || int32_zeros != 0) ? 2'd0
                 : (int32_ones != 0) ? 2'd1 : (int32_dups != 0) ? 2'd2 : 2'd0;
    end
    function signed [31:0] fixup_post_r;
        input signed [31:0] p;
        input                vbit;
        reg   signed [31:0]  sh;
        begin
            sh = pp_left ? (p <<< pp_amt) : pp_right ? (p >>> pp_amt) : p;
            fixup_post_r = sh - ((pp_sub == 2'd1) ? 32'sd1 : (pp_sub == 2'd2) ? {31'b0, vbit} : 32'sd0);
        end
    endfunction

    function signed [31:0] fixup_stage2;
        input signed [31:0] stage1;
        input                hybrid;
        input                is_float;
        input [4:0]          sh;
        input signed [31:0]  minv, maxv, min_sh, max_sh;
        reg                  ovf;
        begin
            if (is_float) begin
                // Fits in 24 bits iff bits [31:23] all equal the sign bit; the sign says which way to clamp.
                ovf = |(stage1[31:23] ^ {9{stage1[31]}});
                if (ovf)
                    fixup_stage2 = stage1[31] ? -32'sd8388608 : 32'sd8388607;
                else
                    fixup_stage2 = stage1;
            end else begin
                if (hybrid) begin
                    if (stage1 < minv)
                        fixup_stage2 = min_sh;
                    else if (stage1 > maxv)
                        fixup_stage2 = max_sh;
                    else
                        fixup_stage2 = stage1 <<< sh;
                end else begin
                    fixup_stage2 = stage1 <<< sh;
                end
            end
        end
    endfunction

    reg signed [31:0] stage1_a_reg, stage1_b_reg;

    wire signed [31:0] fixup_a = fixup_stage2(stage1_a_reg, hybrid_flag, float_mode, shift, min_value, max_value, min_shifted, max_shifted);
    wire signed [31:0] fixup_b = fixup_stage2(stage1_b_reg, hybrid_flag, float_mode, shift, min_value, max_value, min_shifted, max_shifted);

    // FSM per unit: read A (and B) -> combine -> fixup stage 1 -> process (mute check, CRC, fixup stage 2, write) -> advance or stop if muted.
    // False stereo then runs a second pass over the written mono values, backwards from unit_count-1 to 0.
    localparam S_IDLE               = 0;
    localparam S_READ_A_ISSUE       = 1;
    localparam S_READ_A_WAIT        = 2;
    localparam S_READ_B_ISSUE       = 3;
    localparam S_READ_B_WAIT        = 4;
    localparam S_PROCESS            = 5;
    localparam S_WRITE_A            = 6;
    localparam S_WRITE_B            = 7;
    localparam S_ADVANCE            = 8;
    localparam S_FALSE_STEREO_ISSUE = 9;
    localparam S_FALSE_STEREO_WAIT  = 10;
    localparam S_FALSE_STEREO_WRITE1 = 11;
    localparam S_FALSE_STEREO_WRITE2 = 12;
    localparam S_DONE               = 13;
    // S_COMBINE has value 14 so no existing state value changes; the 4-bit state register is then full except for value 15.
    localparam S_COMBINE             = 14;
    // S_FIXUP1 has value 15, the last spare 4-bit state value: widen `state` before adding another state.
    localparam S_FIXUP1               = 15;
    localparam S_FIXUP0               = 16;   // for 75 MHz timing: fixup stage 1's add, before S_FIXUP1's shift / subtract
    localparam S_W0 = 17, S_W1 = 18, S_W2 = 19, S_W3 = 20, S_W4 = 21;   // hybrid lossless (see the header)

    reg signed [31:0] cor_a, cor_b, lc_r, rc_r, lj_r, rj_r, lcj_r, rcj_r, ca_r, cb_r, ta_r, tb_r;
    reg signed [31:0] s_err0, s_err1, s_acc0, s_acc1;
    reg signed [47:0] pa_r, pb_r;
    reg               nsa_r, nsb_r;
    wire signed [31:0] w_rcj = rc_r - (lc_r >>> 1);
    wire signed [31:0] w_lcj = lc_r + w_rcj;
    wire signed [47:0] pa_rnd = pa_r + 48'sd512;
    wire signed [47:0] pb_rnd = pb_r + 48'sd512;

    reg [4:0] state;
    // fs_idx is one bit narrower so {fs_idx, bit} is as wide as out_wr_addr.
    reg [ADDR_WIDTH-2:0] fs_idx;
    reg signed [31:0]    fs_val;

    // Internal read port for the false-stereo pass (the host-facing read address is an input).
    reg  [ADDR_WIDTH-2:0] fs_rd_addr;
    reg  signed [31:0]    fs_rd_data;
    always @(posedge clk) begin
        fs_rd_data <= out_mem[fs_rd_addr];
    end

    reg [ADDR_WIDTH-1:0] out_wr_addr;
    reg signed [31:0]    out_wr_data;
    always @(*) begin
        case (state)
            S_WRITE_A:              begin out_wr_addr = mono_out_idx;         out_wr_data = val_a_final; end
            S_WRITE_B:              begin out_wr_addr = mono_out_idx + 1'b1;  out_wr_data = val_b_final; end
            S_FALSE_STEREO_WRITE1:  begin out_wr_addr = {fs_idx, 1'b0};       out_wr_data = fs_val;      end
            S_FALSE_STEREO_WRITE2:  begin out_wr_addr = {fs_idx, 1'b1};       out_wr_data = fs_val;      end
            default:                begin out_wr_addr = 0;                   out_wr_data = 0;           end
        endcase
    end
    wire out_wr_en = (state == S_WRITE_A) || (state == S_WRITE_B) ||
                      (state == S_FALSE_STEREO_WRITE1) || (state == S_FALSE_STEREO_WRITE2);

    always @(posedge clk) begin
        if (out_wr_en)
            out_mem[out_wr_addr] <= out_wr_data;
    end

    // in_rd_addr must be combinational like the write path: an external memory samples it on the same edge the FSM enters the issue state (reference 15.19).
    assign in_rd_addr = (state == S_READ_B_ISSUE || state == S_READ_B_WAIT) ? rd_addr_b : rd_addr_a;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            busy     <= 1'b0;
            done     <= 1'b0;
        end else begin
            done      <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (start) begin
                        crc           <= crc_in;
                        idx           <= 16'd0;
                        mono_out_idx  <= 0;
                        muted         <= 1'b0;
                        mute_position <= 16'd0;
                        mute_value    <= 32'd0;
                        busy          <= 1'b1;
                        s_err0 <= shape_err_in0; s_err1 <= shape_err_in1; s_acc0 <= shape_acc_in0; s_acc1 <= shape_acc_in1;
                        if (unit_count == 0) begin
                            state <= S_DONE;
                        end else begin
                            rd_addr_a <= 0;
                            rd_addr_b <= 1;
                            state     <= S_READ_A_ISSUE;
                        end
                    end
                end

                S_READ_A_ISSUE: begin
                    state      <= S_READ_A_WAIT;
                end

                S_READ_A_WAIT: begin
                    val_a <= in_rd_data;
                    cor_a <= in_c_rd_data;
                    state <= mono ? (wvc_mode ? S_W0 : S_COMBINE) : S_READ_B_ISSUE;
                end

                S_READ_B_ISSUE: begin
                    state      <= S_READ_B_WAIT;
                end

                S_READ_B_WAIT: begin
                    val_b <= in_rd_data;
                    cor_b <= in_c_rd_data;
                    state <= wvc_mode ? S_W0 : S_COMBINE;
                end

                // --- hybrid lossless ---
                S_W0: begin
                    lc_r <= val_a + cor_a;
                    rc_r <= val_b + cor_b;
                    lj_r <= final_a;               // the lossy pair after joint stereo
                    rj_r <= final_b;
                    if (shape_en) begin
                        s_acc0 <= s_acc0 + shape_delta0;
                        if (!mono) s_acc1 <= s_acc1 + shape_delta1;
                    end
                    state <= S_W1;
                end
                S_W1: begin
                    lcj_r <= (joint_stereo && !mono) ? w_lcj : lc_r;
                    rcj_r <= (joint_stereo && !mono) ? w_rcj : rc_r;
                    pa_r  <= $signed(s_acc0[31:16]) * s_err0;
                    pb_r  <= $signed(s_acc1[31:16]) * s_err1;
                    state <= S_W2;
                end
                S_W2: begin
                    ca_r <= lcj_r - lj_r;
                    cb_r <= rcj_r - rj_r;
                    ta_r <= shape_en ? -(pa_rnd[41:10]) : 32'sd0;
                    tb_r <= shape_en ? -(pb_rnd[41:10]) : 32'sd0;
                    state <= S_W3;
                end
                S_W3: begin
                    nsa_r <= new_shape && s_acc0[31] && (ta_r != 0);
                    nsb_r <= new_shape && s_acc1[31] && (tb_r != 0);
                    if (new_shape && s_acc0[31] && (ta_r != 0) && (ta_r == s_err0)) ta_r <= ta_r[31] ? ta_r + 32'sd1 : ta_r - 32'sd1;
                    if (new_shape && s_acc1[31] && (tb_r != 0) && (tb_r == s_err1)) tb_r <= tb_r[31] ? tb_r + 32'sd1 : tb_r - 32'sd1;
                    state <= S_W4;
                end
                S_W4: begin
                    if (shape_en) begin
                        s_err0 <= nsa_r ? (ta_r - ca_r) : -ca_r;
                        if (!mono) s_err1 <= nsb_r ? (tb_r - cb_r) : -cb_r;
                    end
                    final_a_reg <= lcj_r - ta_r;
                    final_b_reg <= rcj_r - tb_r;
                    state <= S_FIXUP0;
                end

                S_COMBINE: begin
                    final_a_reg <= final_a;
                    final_b_reg <= final_b;
                    state       <= S_FIXUP0;
                end

                S_FIXUP0: begin
                    pre_a_reg <= fixup_pre(final_a_reg, float_mode, int32_per_value_mode, int32_zeros, int32_ones, int32_dups);
                    pre_b_reg <= fixup_pre(final_b_reg, float_mode, int32_per_value_mode, int32_zeros, int32_ones, int32_dups);
                    crc_a_reg <= crc_after_a;
                    state     <= S_FIXUP1;
                end

                S_FIXUP1: begin
                    stage1_a_reg <= fixup_post_r(pre_a_reg, final_a_reg[0]);
                    stage1_b_reg <= fixup_post_r(pre_b_reg, final_b_reg[0]);
                    state        <= S_PROCESS;
                end

                // Settle the mute flag, CRC and fixups here; register what the write/advance steps need.
                S_PROCESS: begin
                    if (this_unit_muted) begin
                        muted         <= 1'b1;
                        mute_position <= idx;
                        mute_value    <= (abs_a > mute_limit) ? final_a_reg : final_b_reg;
                        state         <= S_DONE;
                    end else begin
                        crc          <= crc_next;
                        val_a_final  <= fixup_a;
                        val_b_final  <= fixup_b;
                        state        <= S_WRITE_A;
                    end
                end

                S_WRITE_A: begin
                    state       <= mono ? S_ADVANCE : S_WRITE_B;
                end

                S_WRITE_B: begin
                    state       <= S_ADVANCE;
                end

                S_ADVANCE: begin
                    mono_out_idx <= mono_out_idx + (mono ? 1'b1 : 2'd2);

                    if (idx + 1 == unit_count) begin
                        if (false_stereo) begin
                            fs_idx    <= unit_count - 1'b1;
                            fs_rd_addr <= unit_count - 1'b1;
                            state      <= S_FALSE_STEREO_ISSUE;
                        end else begin
                            state <= S_DONE;
                        end
                    end else begin
                        idx       <= idx + 1;
                        rd_addr_a <= mono ? (rd_addr_a + 1'b1) : (rd_addr_a + 2'd2);
                        rd_addr_b <= rd_addr_b + 2'd2;
                        state     <= S_READ_A_ISSUE;
                    end
                end

                // Wait for the registered read (address already set).
                S_FALSE_STEREO_ISSUE: begin
                    state <= S_FALSE_STEREO_WAIT;
                end

                S_FALSE_STEREO_WAIT: begin
                    fs_val <= fs_rd_data;
                    state  <= S_FALSE_STEREO_WRITE1;
                end

                S_FALSE_STEREO_WRITE1: begin
                    state       <= S_FALSE_STEREO_WRITE2;
                end

                S_FALSE_STEREO_WRITE2: begin
                    if (fs_idx == 0) begin
                        state <= S_DONE;
                    end else begin
                        fs_idx     <= fs_idx - 1'b1;
                        fs_rd_addr <= fs_idx - 1'b1;
                        state      <= S_FALSE_STEREO_ISSUE;
                    end
                end

                S_DONE: begin
                    crc_out <= crc;
                    shape_err_out0 <= s_err0; shape_err_out1 <= s_err1; shape_acc_out0 <= s_acc0; shape_acc_out1 <= s_acc1;
                    busy    <= 1'b0;
                    done    <= 1'b1;
                    state   <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
