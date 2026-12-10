// SPDX-License-Identifier: BSD-3-Clause
// gw_postproc_stream.v   post-processing as the last stage of the term pipeline:
// gw_postproc's arithmetic, step for step, on frames as they leave the last decorrelation stage instead of a pass
// over a buffer afterwards.
//
// A frame arrives with in_v (at most one every 4 clocks: the pipeline's slot) and goes down a fixed pipeline of one clock per
// step, the same steps as gw_postproc:
//   c1  hybrid lossless: corrected = value + correction, the lossy pair after joint stereo, shaping acc += delta (S_W0)
//       otherwise: joint stereo (S_COMBINE), then carried to c5
//   c2  joint stereo of the corrected pair, shaping product acc[31:16] * error (S_W1)
//   c3  correction after joint stereo, temp = -round(product) (S_W2)
//   c4  NEW_SHAPING adjustment of temp (S_W3)
//   c5  error update, value = corrected - temp (S_W4)
//   c6  fixup stage 1 add, CRC with A (S_FIXUP0)      c7  fixup stage 1 shift / subtract (S_FIXUP1)
//   c8  mute check, CRC with B, fixup stage 2 (S_PROCESS)   c9 / c10  output writes (A, B; false stereo: the value twice)
// The loops close within 4 clocks (shaping error: read c2, written c5; CRC: c6 / c8), so frames 4 clocks apart see each
// other's state exactly as in the one-unit-at-a-time FSM. After a mute nothing more is written or counted into the CRC (the
// chunk is zeroed by stream_decoder anyway); frames are still counted (n_out) so the call ends normally.
// False stereo writes each value to both words of its pair directly (gw_postproc writes the mono values, then expands them
// backwards: the same memory contents for every unmuted chunk).
// Results (crc_out, muted, mute_position, mute_value, shape_*_out) change only on `publish` (the end of a call without
// entropy error), so after an aborted call they keep their previous values, as gw_postproc's do when it is not started.

module gw_postproc_stream #(
    parameter MAX_SAMPLES = 4096
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,               // call start: load crc_in / shape state, unit counter 0
    input  wire        publish,             // call end: results out

    input  wire        in_v,
    input  wire signed [31:0] in_a, in_b, in_ca, in_cb,
    output reg  [15:0] n_out,               // frames fully through (written or skipped after a mute)

    input  wire         mono, joint_stereo, false_stereo, hybrid_flag,
    input  wire         float_mode,
    input  wire signed [7:0] float_shift_amount,
    input  wire         int32_per_value_mode,
    input  wire [7:0]   int32_zeros, int32_ones, int32_dups,
    input  wire [4:0]   shift,
    input  wire signed [31:0] mute_limit,
    input  wire signed [31:0] min_value, max_value, min_shifted, max_shifted,
    input  wire         wvc_mode, shape_en, new_shape,
    input  wire signed [31:0] shape_delta0, shape_delta1,
    input  wire signed [31:0] shape_err_in0, shape_err_in1, shape_acc_in0, shape_acc_in1,
    output reg  signed [31:0] shape_err_out0, shape_err_out1, shape_acc_out0, shape_acc_out1,
    input  wire signed [31:0] crc_in,
    output reg  signed [31:0] crc_out,
    output reg                muted,
    output reg  [15:0]        mute_position,
    output reg  [31:0]        mute_value,

    input  wire [$clog2(MAX_SAMPLES)-1:0] out_rd_addr,
    output wire signed [31:0]             out_rd_data
);
    localparam AW = $clog2(MAX_SAMPLES);

    reg signed [31:0] out_mem [0:MAX_SAMPLES-1];
    reg signed [31:0] out_rd_data_reg;
    always @(posedge clk) out_rd_data_reg <= out_mem[out_rd_addr];
    assign out_rd_data = out_rd_data_reg;

    // ---- block constants for fixup_post (as gw_postproc)
    reg       pp_left, pp_right;
    reg [5:0] pp_amt;
    reg [1:0] pp_sub;
    always @(posedge clk) begin
        pp_left  <= float_mode ? (float_shift_amount > 0)
                               : (int32_per_value_mode && (int32_zeros != 0 || int32_ones != 0 || int32_dups != 0));
        pp_right <= float_mode && (float_shift_amount < 0);
        pp_amt   <= float_mode ? (float_shift_amount[7] ? -float_shift_amount[5:0] : float_shift_amount[5:0])
                 : (int32_zeros != 0) ? int32_zeros[5:0] : (int32_ones != 0) ? int32_ones[5:0] : int32_dups[5:0];
        pp_sub   <= (float_mode || !int32_per_value_mode || int32_zeros != 0) ? 2'd0
                 : (int32_ones != 0) ? 2'd1 : (int32_dups != 0) ? 2'd2 : 2'd0;
    end
    function signed [31:0] fixup_pre;
        input signed [31:0] v;
        begin
            if (!float_mode && int32_per_value_mode && int32_zeros == 0 && int32_ones != 0)      fixup_pre = v + 32'sd1;
            else if (!float_mode && int32_per_value_mode && int32_zeros == 0 && int32_dups != 0) fixup_pre = v + {31'b0, v[0]};
            else                                                                                 fixup_pre = v;
        end
    endfunction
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
        reg                  ovf;
        begin
            if (float_mode) begin
                ovf = |(stage1[31:23] ^ {9{stage1[31]}});
                fixup_stage2 = ovf ? (stage1[31] ? -32'sd8388608 : 32'sd8388607) : stage1;
            end else if (hybrid_flag) begin
                if (stage1 < min_value)      fixup_stage2 = min_shifted;
                else if (stage1 > max_value) fixup_stage2 = max_shifted;
                else                         fixup_stage2 = stage1 <<< shift;
            end else
                fixup_stage2 = stage1 <<< shift;
        end
    endfunction

    wire js = joint_stereo && !mono;

    // ---- pipeline registers (dN: frame valid at step N)
    reg d1, d2, d3, d4, d5, d6, d7, d8, d9, d10;
    reg signed [31:0] va, vb, cora, corb;
    reg signed [31:0] lc_r, rc_r, lj_r, rj_r, lcj_r, rcj_r, ca_r, cb_r, ta_r, tb_r;
    reg signed [31:0] f2a, f2b, f3a, f3b, f4a, f4b;      // non-hybrid value, carried c1 -> c5
    reg signed [47:0] pa_r, pb_r;
    reg               nsa_r, nsb_r;
    reg signed [31:0] s_err0, s_err1, s_acc0, s_acc1;
    reg signed [31:0] k_err0, k_err1, k_acc0, k_acc1;   // shaping state after the last frame taken (snapshot at c5)
    reg signed [31:0] fin_a, fin_b, pre_a, pre_b, st1_a, st1_b, crc, crc_a, out_a, out_b;
    reg               fin_a0, fin_b0;
    reg               stop;                              // muted: the rest of the call is not processed
    reg               m_muted; reg [15:0] m_pos; reg [31:0] m_val;
    reg [15:0]        idx;
    reg [AW-1:0]      wp;
    reg               w9;                               // the frame in c9 / c10 is written

    wire signed [31:0] lossy_b = vb - (va >>> 1);
    wire signed [31:0] lossy_a = va + lossy_b;
    wire signed [31:0] w_rcj   = rc_r - (lc_r >>> 1);
    wire signed [31:0] w_lcj   = lc_r + w_rcj;
    wire signed [47:0] pa_rnd  = pa_r + 48'sd512;
    wire signed [47:0] pb_rnd  = pb_r + 48'sd512;
    wire signed [31:0] abs_a   = fin_a[31] ? -fin_a : fin_a;
    wire signed [31:0] abs_b   = fin_b[31] ? -fin_b : fin_b;
    wire               mute_now = (abs_a > mute_limit) || (!mono && (abs_b > mute_limit));

    // output writes: c9 A (or the false-stereo value at 2k), c10 B (or the value again at 2k + 1)
    wire          wr_en   = w9 && (d9 || (d10 && (!mono || false_stereo)));
    wire [AW-1:0] wr_addr = d10 ? wp + 1'b1 : wp;
    wire signed [31:0] wr_data = (d10 && !mono) ? out_b : out_a;
    always @(posedge clk) if (wr_en) out_mem[wr_addr] <= wr_data;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            d1 <= 0; d2 <= 0; d3 <= 0; d4 <= 0; d5 <= 0; d6 <= 0; d7 <= 0; d8 <= 0; d9 <= 0; d10 <= 0;
            n_out <= 16'd0; muted <= 1'b0; mute_position <= 16'd0; mute_value <= 32'd0; crc_out <= 32'sd0;
            shape_err_out0 <= 0; shape_err_out1 <= 0; shape_acc_out0 <= 0; shape_acc_out1 <= 0;
            stop <= 1'b0; w9 <= 1'b0;
        end else begin
            d1 <= in_v && !start; d2 <= d1; d3 <= d2; d4 <= d3; d5 <= d4; d6 <= d5; d7 <= d6; d8 <= d7; d9 <= d8; d10 <= d9;
            if (start) begin
                crc <= crc_in; idx <= 16'd0; wp <= 0; n_out <= 16'd0; stop <= 1'b0;
                m_muted <= 1'b0; m_pos <= 16'd0; m_val <= 32'd0;
                s_err0 <= shape_err_in0; s_err1 <= shape_err_in1; s_acc0 <= shape_acc_in0; s_acc1 <= shape_acc_in1;
                k_err0 <= shape_err_in0; k_err1 <= shape_err_in1; k_acc0 <= shape_acc_in0; k_acc1 <= shape_acc_in1;
                d2 <= 0; d3 <= 0; d4 <= 0; d5 <= 0; d6 <= 0; d7 <= 0; d8 <= 0; d9 <= 0; d10 <= 0;
            end else begin
                if (in_v) begin va <= in_a; vb <= in_b; cora <= in_ca; corb <= in_cb; end
                // c1
                if (d1) begin
                    lc_r <= va + cora; rc_r <= vb + corb;
                    lj_r <= js ? lossy_a : va; rj_r <= js ? lossy_b : vb;
                    if (wvc_mode && shape_en) begin
                        s_acc0 <= s_acc0 + shape_delta0;
                        if (!mono) s_acc1 <= s_acc1 + shape_delta1;
                    end
                end
                // c2
                if (d2) begin
                    lcj_r <= js ? w_lcj : lc_r;
                    rcj_r <= js ? w_rcj : rc_r;
                    pa_r  <= $signed(s_acc0[31:16]) * s_err0;
                    pb_r  <= $signed(s_acc1[31:16]) * s_err1;
                    f2a <= lj_r; f2b <= rj_r;
                end
                // c3
                if (d3) begin
                    ca_r <= lcj_r - f2a;
                    cb_r <= rcj_r - f2b;
                    ta_r <= shape_en ? -(pa_rnd[41:10]) : 32'sd0;
                    tb_r <= shape_en ? -(pb_rnd[41:10]) : 32'sd0;
                    f3a <= f2a; f3b <= f2b;
                end
                // c4
                if (d4) begin
                    nsa_r <= new_shape && s_acc0[31] && (ta_r != 0);
                    nsb_r <= new_shape && s_acc1[31] && (tb_r != 0);
                    if (new_shape && s_acc0[31] && (ta_r != 0) && (ta_r == s_err0)) ta_r <= ta_r[31] ? ta_r + 32'sd1 : ta_r - 32'sd1;
                    if (new_shape && s_acc1[31] && (tb_r != 0) && (tb_r == s_err1)) tb_r <= tb_r[31] ? tb_r + 32'sd1 : tb_r - 32'sd1;
                    f4a <= f3a; f4b <= f3b;
                end
                // c5
                if (d5) begin
                    // the state after this frame, kept unless an earlier frame was muted: gw_postproc stops after the muted unit's
                    // shaping update, and a later frame may already have passed c1 when the mute is found at c8
                    if (!stop) begin
                        k_acc0 <= s_acc0; k_acc1 <= s_acc1;
                        k_err0 <= (wvc_mode && shape_en) ? (nsa_r ? (ta_r - ca_r) : -ca_r) : s_err0;
                        k_err1 <= (wvc_mode && shape_en && !mono) ? (nsb_r ? (tb_r - cb_r) : -cb_r) : s_err1;
                    end
                    if (wvc_mode) begin
                        if (shape_en) begin
                            s_err0 <= nsa_r ? (ta_r - ca_r) : -ca_r;
                            if (!mono) s_err1 <= nsb_r ? (tb_r - cb_r) : -cb_r;
                        end
                        fin_a <= lcj_r - ta_r;
                        fin_b <= rcj_r - tb_r;
                    end else begin
                        fin_a <= f4a; fin_b <= f4b;
                    end
                end
                // c6
                if (d6) begin
                    pre_a <= fixup_pre(fin_a); pre_b <= fixup_pre(fin_b);
                    fin_a0 <= fin_a[0]; fin_b0 <= fin_b[0];
                    crc_a <= (crc <<< 1) + crc + fin_a;
                end
                // c7
                if (d7) begin
                    st1_a <= fixup_post_r(pre_a, fin_a0);
                    st1_b <= fixup_post_r(pre_b, fin_b0);
                end
                // c8: fin_* still hold this frame's values (the next frame reaches c5 at the earliest one clock later)
                w9 <= 1'b0;
                if (d8 && !stop) begin
                    if (mute_now) begin
                        stop <= 1'b1;
                        m_muted <= 1'b1; m_pos <= idx; m_val <= (abs_a > mute_limit) ? fin_a : fin_b;
                    end else begin
                        crc   <= mono ? crc_a : (crc_a <<< 1) + crc_a + fin_b;
                        out_a <= fixup_stage2(st1_a);
                        out_b <= fixup_stage2(st1_b);
                        w9    <= 1'b1;
                    end
                end
                if (d8) idx <= idx + 1'b1;
                if (d9) w9 <= w9;                       // held through c10
                if (d10) begin
                    if (w9) wp <= wp + ((mono && !false_stereo) ? 1'b1 : 2'd2);
                    n_out <= n_out + 1'b1;
                end
            end
            if (publish) begin
                crc_out <= crc; muted <= m_muted; mute_position <= m_pos; mute_value <= m_val;
                shape_err_out0 <= k_err0; shape_err_out1 <= k_err1; shape_acc_out0 <= k_acc0; shape_acc_out1 <= k_acc1;
            end
        end
    end

`ifndef SYNTHESIS
    // frames must come at least 4 clocks apart (the loops above rely on it)
    reg [2:0] gap;
    always @(posedge clk) begin
        if (in_v && !start && gap < 3'd3 && rst_n) begin
            $display("ERROR: gw_postproc_stream: frames %0d clocks apart (t=%0t)", gap + 1, $time); $finish;
        end
        gap <= in_v ? 3'd0 : (gap == 3'd7 ? 3'd7 : gap + 3'd1);
    end
`endif
endmodule
