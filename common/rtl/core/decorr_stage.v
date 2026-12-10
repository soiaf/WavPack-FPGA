// SPDX-License-Identifier: BSD-3-Clause
// decorr_stage.v   one universal decorrelation stage of the term pipeline (gw_decorr_pipe.v)
//
// Any term in any position: the stage holds one term's state (term, delta, weights A / B, 8 history values per channel) and runs
// it on one frame (a stereo pair, or one mono value) per slot of 4 clocks. Every stage of the pipeline works in lockstep on the
// same slot phase `ph` (0..3): at ph 0 a stage latches its input (the previous stage's out_* registers, written during the
// previous slot), and its own out_* registers are written by ph 3 at the latest. Frame-major order is bit-exact with the
// term-major order of the old core (section 1 of the doc), and the arithmetic is the old cores' to the bit:
//   - weights 16 bits wide (wrap), products exact (16 x 34 bits), round (p + 512) >>> 10, results kept to 32 bits;
//   - terms 17 / 18: prediction 2*s0 - s1 / (3*s0 - s1) >> 1, 34 bits wide, no wrap;
//   - every other positive or unknown term (and, in mono, the negative ones, as decorr_mono_generic): the value `term` frames
//     back, from a circular history (read at m, written at (m + term) & 7, m + 1 per frame), as the C model keeps it;
//   - -1 / -2: the second channel uses the first's new value of the same frame; weights clipped to +-1024;
//   - -3: both channels from the other channel's previous value;
//   - CROSS_DECORR (cross_en, hybrid lossless) on -1 / -2: the other channel's correction gets
//       apply_weight(w, sam + d) - apply_weight(w, sam)  = floor(w*d / 1024) + carry of the low 10 bits
//     (identical to the old cores' (product + product_D + 512) >>> 10 - (product + 512) >>> 10, modulo 2^32).
// One multiplier, shared over the slot (operands chosen per class and phase); p = its product register:
//   generic : ph0 p = wA*hA[m]   ph1 A = rnd(p) + xA, p = wB*hB[m]   ph2 B
//   17 / 18 : ph0 predict        ph1 p = wA*predA                    ph2 A, p = wB*predB          ph3 B
//   -3      : ph0 p = wA*hA0     ph1 A, p = wB*hB0                   ph2 B; hB0 = A, hA0 = B
//   -1      : ph0 p = wA*hA0     ph1 A, p = wB*dA (cross)            ph2 dB part, p = wB*A        ph3 B, dB
//   -2      : the same with A and B exchanged
//   disabled (stage index >= num_terms): ph1 out = in, state untouched.  Mono: channel A only.
// State storage: per channel a 16-entry RAM, entries 0..7 the committed history (as the old core's cfg fields 4..11 /
// 12..19, "rotated": entry 0 is the next source), 8..15 the working circular buffer; h0 / h1 registers hold the two values the
// 17 / 18 and negative terms use. cfg_we / cfg_field / cfg_data write the committed state (0 term, 1 delta, 2 / 3 weights,
// 4..19 history). `load` copies committed -> working (9 clocks), `commit` working -> committed after a good chunk (9 clocks,
// rotated back so that entry 0 is the next source), so a chunk that is decoded again (the 4096-byte window retry) starts from
// the same state.
// The RAMs are read through a register (so they map to block RAM on chips without usable LUT RAM, the Gowin GW5A;
// Vivado / Yosys keep them in LUT RAM): qA / qB hold ramA / ramB[rd_addr] of the previous clock. Outside load / commit
// rd_addr is {1, m}; the generic term uses hA[m] in ph 0 / 1 and hB[m] in ph 1 / 2, writes A at the end of ph 1 and B at the
// end of ph 2 and moves m at the end of ph 2 (ph 1 in mono), so the value read at the end of ph 3 (or ph 0) is the current one.
// Load / commit read entry sq in clock sq (0..7) and write it in clock sq + 1 (1..8); clock 8 reads {1, m} again.

module decorr_stage (
    input  wire               clk,
    input  wire               rst_n,
    input  wire [1:0]         ph,
    input  wire               clr,            // start of a call: no frame in flight
    input  wire               en,             // this stage carries a term (index < num_terms)
    input  wire               mono,
    input  wire               cross_en,

    input  wire               cfg_we,
    input  wire [4:0]         cfg_field,
    input  wire signed [31:0] cfg_data,
    input  wire               load,
    input  wire               commit,
    output wire               cbusy,          // loading or committing

    input  wire               in_v,
    input  wire signed [31:0] in_a, in_b, in_ca, in_cb,
    output reg                out_v,
    output reg  signed [31:0] out_a, out_b, out_ca, out_cb
);
    // ---------------------------------------------------------------- state
    reg signed [5:0]  c_term, term;               // committed / working
    reg signed [15:0] c_delta, delta, c_wA, c_wB, wA, wB;
    reg signed [31:0] h0A, h1A, h0B, h1B;         // 17 / 18: s0, s1; negative terms: s0
    reg [2:0]         m;                          // generic: circular history read index
    reg c_t17, c_t18, c_n1, c_n2, c_n3;           // term class (none: generic), registered at the end of a load
    wire c_tt = c_t17 | c_t18;
    wire c_gen = !(c_tt | c_n1 | c_n2 | c_n3);

    // history RAMs: one write port and one registered read port each
    `ifdef GOWIN
    (* syn_ramstyle = "block_ram" *)
    `else
    (* ram_style = "distributed" *)
    `endif
    reg signed [31:0] ramA [0:15];
    `ifdef GOWIN
    (* syn_ramstyle = "block_ram" *)
    `else
    (* ram_style = "distributed" *)
    `endif
    reg signed [31:0] ramB [0:15];
    reg        ld_on, cm_on;
    reg [3:0]  sq;                                // load / commit clock (0..8)
    wire [2:0] sq3 = sq[2:0];
    wire [2:0] sqw = sq3 - 3'd1;                  // load / commit: the entry written in this clock (sq >= 1)
    wire       cp_rd = (sq != 4'd8);              // load / commit: this clock reads (0..7)
    wire [2:0] wk = m + term[2:0];                // generic: write index
    wire [2:0] cm_i = m + sq3;                    // commit: working entry for committed entry sq
    wire [3:0] rd_addr = (ld_on && cp_rd) ? {1'b0, sq3} : (cm_on && cp_rd) ? {1'b1, cm_i} : {1'b1, m};
    reg  signed [31:0] qA, qB;                    // ramA / ramB[rd_addr] of the previous clock
    always @(posedge clk) begin
        qA <= ramA[rd_addr];
        qB <= ramB[rd_addr];
    end

    reg                v;
    reg signed [31:0]  xa, xb, ca, cb;
    reg signed [33:0]  sa, sb;                    // 17 / 18 predictions
    reg signed [31:0]  s1;                        // -1 / -2: the first channel's new value; -3: A's new value
    reg signed [31:0]  cxd;                       // -1: cB + (pD >>> 10); -2: cA + (pD >>> 10)
    reg [9:0]          pd10;                      // low bits of the cross product
    reg signed [49:0]  p;

    // write ports
    reg               wA_en, wB_en;
    reg  [3:0]        wA_addr, wB_addr;
    reg  signed [31:0] wA_d, wB_d;
    always @(posedge clk) begin
        if (wA_en) ramA[wA_addr] <= wA_d;
        if (wB_en) ramB[wB_addr] <= wB_d;
    end

    // ---------------------------------------------------------------- the multiplier and the result adder
    wire signed [33:0] qAx  = {{2{qA[31]}}, qA};
    wire signed [33:0] qBx  = {{2{qB[31]}}, qB};
    wire signed [33:0] h0Ax = {{2{h0A[31]}}, h0A};
    wire signed [33:0] h0Bx = {{2{h0B[31]}}, h0B};
    wire signed [33:0] s1x  = {{2{s1[31]}}, s1};
    wire signed [33:0] cax  = {{2{ca[31]}}, ca};
    wire signed [33:0] cbx  = {{2{cb[31]}}, cb};
    // 34-bit modular arithmetic is exact here: both predictions always fit in 34 signed bits
    wire signed [34:0] t3A  = {h0A[31], h0A[31], h0A, 1'b0} + {{3{h0A[31]}}, h0A} - {{3{h1A[31]}}, h1A};   // 3*s0 - s1 (no multiplier)
    wire signed [34:0] t3B  = {h0B[31], h0B[31], h0B, 1'b0} + {{3{h0B[31]}}, h0B} - {{3{h1B[31]}}, h1B};
    wire signed [33:0] prA  = c_t17 ? ({h0A[31], h0A, 1'b0} - {{2{h1A[31]}}, h1A}) : t3A[34:1];
    wire signed [33:0] prB  = c_t17 ? ({h0B[31], h0B, 1'b0} - {{2{h1B[31]}}, h1B}) : t3B[34:1];

    reg               mw_b;                       // weight B (else A)
    reg signed [33:0] mop;
    always @(*) begin
        mw_b = 1'b0; mop = qAx;
        case (ph)
            2'd0: begin
                if (c_gen)      begin mw_b = 1'b0; mop = qAx;  end
                else if (c_n2)  begin mw_b = 1'b1; mop = h0Bx; end
                else            begin mw_b = 1'b0; mop = h0Ax; end   // -1, -3
            end
            2'd1: begin
                if (c_gen)      begin mw_b = 1'b1; mop = qBx;  end
                else if (c_tt)  begin mw_b = 1'b0; mop = sa;   end
                else if (c_n3)  begin mw_b = 1'b1; mop = h0Bx; end
                else if (c_n1)  begin mw_b = 1'b1; mop = cax;  end
                else            begin mw_b = 1'b0; mop = cbx;  end   // -2
            end
            default: begin                                           // ph2: 17 / 18 B, -1 / -2 second channel
                if (c_tt)       begin mw_b = 1'b1; mop = sb;   end
                else if (c_n1)  begin mw_b = 1'b1; mop = s1x;  end
                else            begin mw_b = 1'b0; mop = s1x;  end   // -2
            end
        endcase
    end
    wire signed [15:0] mw = mw_b ? wB : wA;
    wire signed [49:0] mul = mw * mop;
    // result: rnd(p) + x, x = A's or B's input
    reg  rx_b;
    always @(*) begin
        case (ph)
            2'd1:    rx_b = c_n2;                     // generic / -3 / -1: A; -2: B
            2'd2:    rx_b = !(c_tt);                  // generic / -3: B; 17 / 18: A
            default: rx_b = !c_n2;                    // ph3: 17 / 18 B, -1 B, -2 A
        endcase
    end
    wire signed [31:0] rp  = (p + 50'sd512) >>> 10;  // low 32 bits of the rounded product
    wire signed [31:0] nv  = rp + (rx_b ? xb : xa);
    wire signed [31:0] pdr = p >>> 10;
    wire               cy  = ({1'b0, p[9:0] ^ 10'h200} + {1'b0, pd10}) >> 10;

    // weight updates: plain (positive / generic terms) and clipped (negative terms); sd = the signs differ
    function signed [15:0] wupd;
        input signed [15:0] w, d; input act, sd;
        wupd = !act ? w : sd ? w - d : w + d;
    endfunction
    function signed [15:0] wclip;
        input signed [15:0] w, d; input act, sd;
        reg signed [15:0] t;
        begin
            t = sd ? w - d : w + d;
            wclip = !act ? w : sd ? ((t < -16'sd1024) ? -16'sd1024 : t) : ((t > 16'sd1024) ? 16'sd1024 : t);
        end
    endfunction

    assign cbusy = ld_on | cm_on | load | commit;

    always @(*) begin
        // RAM writes: configuration, load (committed -> working), commit (working -> committed), generic results
        wA_en = 1'b0; wA_addr = 4'd0; wA_d = cfg_data;
        wB_en = 1'b0; wB_addr = 4'd0; wB_d = cfg_data;
        if (cfg_we) begin
            wA_en = (cfg_field >= 5'd4) && (cfg_field <= 5'd11); wA_addr = {1'b0, cfg_field[2:0] ^ 3'd4};
            wB_en = (cfg_field >= 5'd12);                         wB_addr = {1'b0, cfg_field[2:0] ^ 3'd4};
        end else if (ld_on) begin
            wA_en = (sq != 4'd0); wA_addr = {1'b1, sqw}; wA_d = qA;
            wB_en = (sq != 4'd0); wB_addr = {1'b1, sqw}; wB_d = qB;
        end else if (cm_on) begin
            wA_en = (sq != 4'd0); wA_addr = {1'b0, sqw};
            wA_d  = (sqw == 3'd0 && !c_gen) ? h0A : (sqw == 3'd1 && c_tt) ? h1A : qA;
            wB_en = (sq != 4'd0); wB_addr = {1'b0, sqw};
            wB_d  = (sqw == 3'd0 && !c_gen) ? h0B : (sqw == 3'd1 && c_tt) ? h1B : qB;
        end else if (v && en && c_gen) begin
            wA_en = (ph == 2'd1);          wA_addr = {1'b1, wk}; wA_d = nv;
            wB_en = (ph == 2'd2) && !mono; wB_addr = {1'b1, wk}; wB_d = nv;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v <= 1'b0; out_v <= 1'b0; ld_on <= 1'b0; cm_on <= 1'b0; sq <= 4'd0; m <= 3'd0;
            c_t17 <= 1'b0; c_t18 <= 1'b0; c_n1 <= 1'b0; c_n2 <= 1'b0; c_n3 <= 1'b0;
        end else begin
            // ---- configuration (between calls)
            if (cfg_we) case (cfg_field)
                5'd0: c_term  <= cfg_data[5:0];
                5'd1: c_delta <= cfg_data[15:0];
                5'd2: c_wA    <= cfg_data[15:0];
                5'd3: c_wB    <= cfg_data[15:0];
                default: ;
            endcase
            if (load) begin
                ld_on <= 1'b1; sq <= 4'd0; m <= 3'd0;
                term <= c_term; delta <= c_delta; wA <= c_wA; wB <= c_wB;
            end else if (ld_on) begin
                if (sq == 4'd1) begin h0A <= qA; h0B <= qB; end     // committed entries 0 / 1, read in clocks 0 / 1
                if (sq == 4'd2) begin h1A <= qA; h1B <= qB; end
                if (sq == 4'd8) begin
                    ld_on <= 1'b0;
                    c_t17 <= (term == 6'sd17);
                    c_t18 <= (term == 6'sd18);
                    c_n1  <= (term == -6'sd1) && !mono;
                    c_n2  <= (term == -6'sd2) && !mono;
                    c_n3  <= (term == -6'sd3) && !mono;
                end
                sq <= sq + 4'd1;
            end
            if (commit) begin
                cm_on <= 1'b1; sq <= 4'd0;
                c_wA <= wA; c_wB <= wB;
            end else if (cm_on) begin
                if (sq == 4'd8) cm_on <= 1'b0;
                sq <= sq + 4'd1;
            end

            // ---- the slot
            if (clr) begin
                v <= 1'b0; out_v <= 1'b0;
            end else begin
                if (ph == 2'd0) begin
                    v <= in_v; xa <= in_a; xb <= in_b; ca <= in_ca; cb <= in_cb;
                    sa <= prA; sb <= prB;
                end
                if (ph == 2'd1) out_v <= v;
                if (v && !en) begin
                    if (ph == 2'd1) begin out_a <= xa; out_b <= xb; out_ca <= ca; out_cb <= cb; end
                end else if (v || (ph == 2'd0 && in_v)) begin
                    p <= mul;                                  // (ph 0: the frame being latched now)
                    if (c_gen) begin
                        if (ph == 2'd1) begin
                            out_a <= nv; out_ca <= ca; out_cb <= cb;
                            wA <= wupd(wA, delta, (qA != 0) && (xa != 0), qA[31] ^ xa[31]);     // qA: hA[m], the source
                            if (mono) begin out_b <= xb; m <= m + 3'd1; end
                        end
                        if (ph == 2'd2 && !mono) begin
                            out_b <= nv;
                            wB <= wupd(wB, delta, (qB != 0) && (xb != 0), qB[31] ^ xb[31]);
                            m <= m + 3'd1;
                        end
                    end else if (c_tt) begin
                        if (ph == 2'd2) begin
                            h1A <= h0A; h0A <= nv; out_a <= nv; out_ca <= ca; out_cb <= cb;
                            wA <= wupd(wA, delta, (sa != 0) && (xa != 0), sa[33] ^ xa[31]);
                            if (mono) out_b <= xb;
                        end
                        if (ph == 2'd3 && !mono) begin
                            h1B <= h0B; h0B <= nv; out_b <= nv;
                            wB <= wupd(wB, delta, (sb != 0) && (xb != 0), sb[33] ^ xb[31]);
                        end
                    end else if (c_n3) begin
                        if (ph == 2'd1) begin
                            s1 <= nv; out_a <= nv; out_ca <= ca; out_cb <= cb;
                            wA <= wclip(wA, delta, (h0A != 0) && (xa != 0), h0A[31] ^ xa[31]);
                        end
                        if (ph == 2'd2) begin
                            out_b <= nv; h0A <= nv; h0B <= s1;
                            wB <= wclip(wB, delta, (h0B != 0) && (xb != 0), h0B[31] ^ xb[31]);
                        end
                    end else if (c_n1) begin
                        if (ph == 2'd1) begin
                            s1 <= nv; out_a <= nv;
                            wA <= wclip(wA, delta, (h0A != 0) && (xa != 0), h0A[31] ^ xa[31]);
                        end
                        if (ph == 2'd2) begin cxd <= cb + pdr; pd10 <= p[9:0]; end
                        if (ph == 2'd3) begin
                            h0A <= nv; out_b <= nv; out_ca <= ca;
                            wB <= wclip(wB, delta, (s1 != 0) && (xb != 0), s1[31] ^ xb[31]);
                            out_cb <= cross_en ? cxd + {31'd0, cy} : cb;
                        end
                    end else begin                             // -2
                        if (ph == 2'd1) begin
                            s1 <= nv; out_b <= nv;
                            wB <= wclip(wB, delta, (h0B != 0) && (xb != 0), h0B[31] ^ xb[31]);
                        end
                        if (ph == 2'd2) begin cxd <= ca + pdr; pd10 <= p[9:0]; end
                        if (ph == 2'd3) begin
                            h0B <= nv; out_a <= nv; out_cb <= cb;
                            wA <= wclip(wA, delta, (s1 != 0) && (xa != 0), s1[31] ^ xa[31]);
                            out_ca <= cross_en ? cxd + {31'd0, cy} : ca;
                        end
                    end
                end
            end
        end
    end
endmodule
