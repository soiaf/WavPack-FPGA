// SPDX-License-Identifier: BSD-3-Clause
// gbpk_src48.v   Game Bub pack core: the sample-rate converter to 48 kHz (main clock). BSD (as common/rtl).
//
// Exactly the integer model gamebub/pack/src48/src48.c (its header explains the method: band-limited interpolation with a
// Kaiser-windowed sinc, and a slow correction of the step that keeps the input buffer half full, so the player's own audio clocks
// and the 48 kHz tick need not be in an exact ratio); gbpk_src48_tb.v checks this against the model's vectors bit for bit.
//
//   rate_set  (pulse) a new input rate {fam48, nm1} (the player's DUAL code): everything starts again (the buffer is cleared);
//   in_valid  an input frame (24-bit samples), at the input rate, at any time;
//   tick      (pulse) make a 48 kHz frame: out_valid pulses with it some hundreds of clocks later (at most ~700: 192 kHz input);
//             a tick while busy is ignored (the caller ticks every 1562.5 clocks).
// Until the buffer holds D frames, and after it has run out of its window (the input stopped or ran away), the output is 0.
module gbpk_src48 (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        rate_set,
    input  wire        fam48,
    input  wire [4:0]  nm1,
    input  wire        in_valid,
    input  wire [23:0] in_l,
    input  wire [23:0] in_r,
    input  wire        tick,
    output reg         out_valid,
    output reg  [15:0] out_l,
    output reg  [15:0] out_r,
    output reg         busy,
    output reg         running,
    output reg  [15:0] restarts
);
    localparam integer D = 128, DMIN = 74, DMAX = 184, KS = 19, FB = 18, HB = 16, NH = 2048;
    localparam [27:0] LIM = 28'd2048 << 16;          // NZ x NP in 16.16

    // ---------------- the rate ----------------
    reg         fam_r;
    reg  [4:0]  nm1_r;
    wire [39:0] r_step;
    wire [23:0] r_rho;
    wire [17:0] r_gain;
    gbpk_src48_rates u_rates (.fam48(fam_r), .nm1(nm1_r), .step(r_step), .rho_np(r_rho), .gain(r_gain));

    // ---------------- the input buffer: 256 frames, dual port (write: pushes and the clear; read: the engine) ----------------
    reg  [47:0] buf_m [0:255];
    reg  [7:0]  rd_a;
    reg  [47:0] rd_q;
    reg  [15:0] wcount;
    reg         clr;                                 // clearing (after rate_set or a restart): 255 down to 0, skipping the
    reg  [7:0]  clr_a;                               // entries already pushed since (below wcount; at most one comes meanwhile)
    wire        do_push = in_valid;
    wire        clr_wr = clr && !do_push && ({8'd0, clr_a} >= wcount);
    wire [7:0]  wr_a = do_push ? wcount[7:0] : clr_a;
    wire [47:0] wr_d = do_push ? {in_l, in_r} : 48'd0;
    always @(posedge clk) begin
        if (do_push || clr_wr) buf_m[wr_a] <= wr_d;
        rd_q <= buf_m[rd_a];
    end

    // ---------------- the filter table ----------------
    reg  [10:0] ha0, ha1;
    wire signed [17:0] hq0, hq1;
    gbpk_src48_rom u_rom (.clk(clk), .a0(ha0), .a1(ha1), .q0(hq0), .q1(hq1));

    // ---------------- the engine ----------------
    localparam [3:0] E_IDLE = 4'd0, E_START = 4'd1, E_WING = 4'd2, E_TAP0 = 4'd3, E_TAP1 = 4'd4, E_TAP2 = 4'd5, E_TAP3 = 4'd6,
                     E_TAP4 = 4'd7, E_TAP5 = 4'd8, E_FIN0 = 4'd9, E_FIN1 = 4'd10;
    reg  [3:0]  e;
    reg  [47:0] p;
    reg  signed [47:0] err;                          // distance - D, 16.32, from the tick
    reg  [15:0] n;
    reg  [17:0] fr;
    reg         wing;
    reg  [15:0] ti;                                  // tap index
    reg  [27:0] pos;
    reg  [9:0]  hf;
    reg  signed [17:0] h0r, h1r, hh;
    reg  signed [29:0] dh;                           // (h1 - h0) x f
    reg  signed [47:0] al, ar;
    reg  signed [31:0] yl, yr;

    wire [15:0] n_k = wing ? (n + ti) : (n - ti);
    wire [18:0] f0 = wing ? (19'd262144 - {1'b0, fr}) : {1'b0, fr};
    wire [42:0] f0r = f0 * r_rho;
    // (wcount << 32) - p, mod 2^48, as a signed number
    wire [47:0] dst_u = {wcount, 32'd0} - p;
    wire signed [47:0] dst = $signed(dst_u);
    wire        lost = (dst < (48'sd74 <<< 32)) || (dst > (48'sd184 <<< 32));
    wire signed [18:0] hdiff = {h1r[17], h1r} - {h0r[17], h0r};
    wire signed [10:0] hfs = {1'b0, hf};
    wire signed [18:0] gs = {1'b0, r_gain};
    function [15:0] sat16; input signed [31:0] v; reg signed [31:0] t;
        begin t = (v + 32'sd128) >>> 8; sat16 = (t < -32'sd32768) ? 16'h8000 : (t > 32'sd32767) ? 16'h7FFF : t[15:0]; end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fam_r <= 1'b1; nm1_r <= 5'd3; wcount <= 16'd0; clr <= 1'b1; clr_a <= 8'd255; running <= 1'b0;
            restarts <= 16'd0; e <= E_IDLE; busy <= 1'b0; out_valid <= 1'b0; out_l <= 16'd0; out_r <= 16'd0; p <= 48'd0;
            rd_a <= 8'd0; ha0 <= 11'd0; ha1 <= 11'd0; al <= 48'sd0; ar <= 48'sd0; err <= 48'sd0;
        end else begin
            out_valid <= 1'b0;
            if (clr && !do_push) begin
                if (clr_a == 8'd0) clr <= 1'b0;
                clr_a <= clr_a - 8'd1;
            end
            if (do_push) wcount <= wcount + 16'd1;
            if (rate_set) begin
                fam_r <= fam48; nm1_r <= nm1; wcount <= 16'd0; clr <= 1'b1; clr_a <= 8'd255; running <= 1'b0; e <= E_IDLE; busy <= 1'b0;
            end else case (e)
                E_IDLE: if (tick) begin
                    if (!running) begin
                        if (wcount >= 16'd128) begin running <= 1'b1; p <= {wcount - 16'd128, 32'd0}; end
                        out_l <= 16'd0; out_r <= 16'd0; out_valid <= 1'b1;
                    end else if (lost) begin              // the input stopped or ran away: start again
                        running <= 1'b0; wcount <= 16'd0; clr <= 1'b1; clr_a <= 8'd255; restarts <= restarts + 16'd1;
                        out_l <= 16'd0; out_r <= 16'd0; out_valid <= 1'b1;
                    end else begin
                        busy <= 1'b1; err <= dst - (48'sd128 <<< 32);
                        n <= p[47:32]; fr <= p[31:14]; wing <= 1'b0; al <= 48'sd0; ar <= 48'sd0;
                        e <= E_WING;
                    end
                end
                E_WING: begin                            // the wing's first position
                    pos <= {3'd0, f0r[42:18]}; ti <= wing ? 16'd1 : 16'd0; e <= E_TAP0;
                end
                E_TAP0: begin                            // the table and buffer reads
                    if (pos >= LIM) begin
                        if (!wing) begin wing <= 1'b1; e <= E_WING; end
                        else e <= E_FIN0;
                    end else begin
                        ha0 <= pos[26:16]; ha1 <= pos[26:16] + 11'd1; hf <= pos[15:6];
                        rd_a <= n_k[7:0];
                        e <= E_TAP1;
                    end
                end
                E_TAP1: e <= E_TAP2;                     // (the reads land)
                E_TAP2: begin h0r <= hq0; h1r <= (ha0 == 11'd2047) ? 18'sd0 : hq1; e <= E_TAP3; end   // the point after the last is 0
                E_TAP3: begin dh <= hdiff * hfs; e <= E_TAP4; end
                E_TAP4: begin hh <= h0r + (dh >>> 10); e <= E_TAP5; end
                E_TAP5: begin
                    al <= al + $signed(rd_q[47:24]) * hh;
                    ar <= ar + $signed(rd_q[23:0]) * hh;
                    pos <= pos + {4'd0, r_rho}; ti <= ti + 16'd1;
                    e <= E_TAP0;
                end
                E_FIN0: begin
                    yl <= ((al >>> HB) * gs) >>> 17;
                    yr <= ((ar >>> HB) * gs) >>> 17;
                    e <= E_FIN1;
                end
                E_FIN1: begin
                    out_l <= sat16(yl); out_r <= sat16(yr); out_valid <= 1'b1;
                    p <= p + {8'd0, r_step} + $unsigned(err >>> KS);
                    busy <= 1'b0; e <= E_IDLE;
                end
                default: e <= E_IDLE;
            endcase
        end
    end
endmodule
