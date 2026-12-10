// SPDX-License-Identifier: BSD-3-Clause
// dsd_pcm.v   DSD -> PCM: WavPack's fs/8 table decimator followed by 0 .. 4 half-band /2 stages (= gen/dsd_ref.c dsd_pcm_run).
//
//   fs/8:  per channel 7 delay bytes (start 0x55); a new byte shifts in and x = (sum of conv[i][delay[i]] + 8) >> 4
//          (7 table ROMs read in parallel, dsd_pcm_rom.v, generated from the reference's own tables).
//   stages: stage s keeps the last n_s inputs per channel (ring buffers in one LUT RAM, all zero at init); on every 2nd input
//          y = sat24( floor( (sum h[k] * x[n-k] + 2^22) / 2^23 ) ), computed as sum over the folded symmetric non-zero taps,
//          coef * (x[a] + x[b]) (centre tap alone): 6 / 6 / 8 / 37 products for stages 0..3, one per clock.
//   DSD64 enters at stage 1 (352.8 kHz), DSD128 at stage 0 (705.6 kHz); `count` stages run (0 = output at fs/8, truncated
//   to 24 bits). Histories carry across blocks; `init` (when idle) clears everything for a new stream.
//   DSD256: pre_i = 1 runs the 1411.2 -> 705.6 kHz stage (hb_s1411, 15 taps, 5 products) before stage first_i
//   (first_i = 0, as for DSD128). first_i / count_i / pre_i keep the reference's plan encoding (dsd_ref.c n_hb, bit 6 = pre);
//   inside, the stages are numbered in running order: 0 = 1411.2, 1 = 705.6, 2 = 352.8, 3 = 176.4, 4 = 88.2 kHz.
//
// Input: DSD bytes L, R, L, R ... (in_valid / in_ready). Output: 24-bit PCM words L, R, ... (out_valid / out_ready).
// Clocks per stereo input frame: 4 (fs/8) + per stage reached: 2 (push) + on its output frames 2 x (products + 2);
// e.g. DSD128 -> 44.1 kHz averages about 30 clocks per frame (budget 53 at 37.5 MHz).

module dsd_pcm (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        init,
    input  wire [1:0]  first_i,
    input  wire [2:0]  count_i,
    input  wire        pre_i,                // DSD256: the 1411.2 kHz stage first
    output wire        busy_init,
    input  wire        in_valid,
    input  wire [7:0]  in_data,
    output wire        in_ready,
    output wire        out_valid,
    output wire [23:0] out_data,
    input  wire        out_ready,
    output wire        idle                  // waiting for input with nothing in progress or waiting to be sent
);
    localparam P_CLR = 4'd0, P_IN = 4'd1, P_SUM = 4'd2, P_PUSH = 4'd3, P_MAC = 4'd4, P_RND = 4'd5, P_EMIT = 4'd6, P_MDRN = 4'd7,
               P_MD2 = 4'd8, P_MD3 = 4'd9;      // for 75 MHz timing: two more drain clocks for the pipelined multiply-accumulate
    reg [3:0]  ps;
    reg [2:0]  first;                    // running-order stage index (see the header)
    reg [2:0]  count;
    reg [8:0]  clr;
    reg        ich;                      // channel of the next input byte
    reg [7:0]  dl0, dl1, dl2, dl3, dl4, dl5, dl6;    // fs/8 delay, left
    reg [7:0]  dr0, dr1, dr2, dr3, dr4, dr5, dr6;    // fs/8 delay, right
    reg signed [25:0] xl, xr;            // current stage input
    reg signed [25:0] yl;                // left output of the stage being computed
    reg [2:0]  st;                       // current stage (running order)
    reg [2:0]  done_st;                  // stages done this frame
    reg        mch;                      // channel being computed
    reg        pph;                      // push phase (0 = L, 1 = R)
    reg [5:0]  j;                        // product index within the stage
    reg signed [55:0] acc;
    reg [7:0]  wp0, wp1, wp2, wp3, wp4;
    reg [4:0]  pos;                      // per stage: inputs so far, bit 0
    reg        ovalid, oph;
    reg [23:0] ol, orr;                  // the word pair being sent
    reg [23:0] el, er;                   // the next pair, loaded into ol / orr once they are free

    assign busy_init = (ps == P_CLR);
    assign idle      = (ps == P_IN) && !ich && !ovalid;
    assign in_ready  = (ps == P_IN);
    wire   take      = in_valid && in_ready;
    assign out_valid = ovalid;
    assign out_data  = oph ? orr : ol;

    // ---------------------------------------------------------------- fs/8 tables
    wire [7:0] a0 = ich ? dr1 : dl1, a1 = ich ? dr2 : dl2, a2 = ich ? dr3 : dl3, a3 = ich ? dr4 : dl4,
               a4 = ich ? dr5 : dl5, a5 = ich ? dr6 : dl6, a6 = in_data;          // the delay after shifting in the new byte
    wire signed [27:0] c0, c1, c2, c3, c4, c5, c6;
    dsd_conv_rom0 u_c0 (.clk(clk), .a(a0), .d(c0));
    dsd_conv_rom1 u_c1 (.clk(clk), .a(a1), .d(c1));
    dsd_conv_rom2 u_c2 (.clk(clk), .a(a2), .d(c2));
    dsd_conv_rom3 u_c3 (.clk(clk), .a(a3), .d(c3));
    dsd_conv_rom4 u_c4 (.clk(clk), .a(a4), .d(c4));
    dsd_conv_rom5 u_c5 (.clk(clk), .a(a5), .d(c5));
    dsd_conv_rom6 u_c6 (.clk(clk), .a(a6), .d(c6));
    wire signed [30:0] csum = c0 + c1 + c2 + c3 + c4 + c5 + c6;
    wire signed [30:0] cx   = (csum + 31'sd8) >>> 4;

    // ---------------------------------------------------------------- half-band stages
    wire [7:0] hn; wire [5:0] hfirst, hcnt; wire [8:0] hbase;
    dsd_hb_info u_info (.st(st), .n(hn), .first(hfirst), .cnt(hcnt), .hbase(hbase));
    wire signed [23:0] coef; wire [7:0] ka, kb;
    dsd_hb_rom u_rom (.i(hfirst + j), .coef(coef), .ka(ka), .kb(kb));

    wire [7:0] wp  = (st == 3'd0) ? wp0 : (st == 3'd1) ? wp1 : (st == 3'd2) ? wp2 : (st == 3'd3) ? wp3 : wp4;
    // the reference's plan in running order: the 1411.2 kHz stage is index 0, the others move up by one
    wire [2:0] first_ro = pre_i ? 3'd0 : ({1'b0, first_i} + 3'd1);
    wire [2:0] count_ro = count_i + {2'd0, pre_i};
    wire [7:0] wpn = (wp == hn - 8'd1) ? 8'd0 : wp + 8'd1;
    wire [8:0] ia9 = (wp >= ka) ? ({1'b0, wp} - {1'b0, ka}) : ({1'b0, wp} + {1'b0, hn} - {1'b0, ka});   // ring position of x[n - ka]
    wire [8:0] ib9 = (wp >= kb) ? ({1'b0, wp} - {1'b0, kb}) : ({1'b0, wp} + {1'b0, hn} - {1'b0, kb});
    wire [7:0] ia  = ia9[7:0], ib = ib9[7:0];
    wire [8:0] cbase = hbase + (mch ? {1'b0, hn} : 9'd0);

    // History rings in one block RAM (two ports, registered reads): port A writes (clear / push) or reads x[n - ka], port B
    // reads x[n - kb]. P_MAC issues the addresses of product j and accumulates product j-1 (its data arrive one clock later),
    // so each stage output takes one extra clock (P_MDRN; two more, P_MD2 / P_MD3, since the MAC pipeline). Was LUT RAM with two asynchronous reads: 144 RAM64M and their read
    // multiplexers, the worst routing hotspot of the design.
    reg  signed [25:0] hist [0:511];
    wire        h_we = (ps == P_CLR) || (ps == P_PUSH);
    wire [8:0]  h_wa = (ps == P_CLR) ? clr : (hbase + (pph ? {1'b0, hn} : 9'd0) + {1'b0, wpn});
    wire signed [25:0] h_wd = (ps == P_CLR) ? 26'sd0 : (pph ? xr : xl);
    wire [8:0]  h_aa = h_we ? h_wa : (cbase + {1'b0, ia});
    wire [8:0]  h_ab = cbase + {1'b0, ib};
    reg  signed [25:0] ha, hb;
    // Port A reads only when it does not write ("normal" mode): the read-before-write form (read on every clock) is not
    // supported by the Gowin GW5A's dual-port RAM. The value read during a write was never used: mv is clear in the clock after
    // P_CLR / P_PUSH, so ha only matters for addresses issued in P_MAC.
    always @(posedge clk) begin
        if (h_we) hist[h_aa] <= h_wd;
        else      ha <= hist[h_aa];
    end
    always @(posedge clk) hb <= hist[h_ab];
    reg                mv;                                        // a product's data are in ha / hb this clock
    reg                msame;                                     // its taps coincide (centre tap)
    reg  signed [23:0] mcoef;
    wire signed [26:0] ha27 = ha, hb27 = hb;                      // (sign-extended; keep every operand signed)
    wire signed [26:0] psum = msame ? ha27 : (ha27 + hb27);
    // Multiply-accumulate pipelined (for 75 MHz timing): data clock -> psum_r / coef_r -> prod_r -> acc. The block RAM read, the
    // tap add, the 24 x 27 multiply (two DSPs) and the 56-bit accumulate were one clock; on the board a 75 MHz build placed so the path
    // was long decoded DSD to PCM wrongly although the timing report passed it. Throughput stays one product per clock.
    reg  signed [26:0] psum_r;
    reg  signed [23:0] coef_r;
    reg  signed [50:0] prod_r;
    reg                pv1, pv2;
    wire signed [50:0] prod = coef_r * psum_r;
    wire signed [55:0] accn = acc + prod_r;
    wire signed [55:0] rnd  = (acc + 56'sd4194304) >>> 23;
    wire signed [25:0] sat  = (rnd > 56'sd8388607) ? 26'sd8388607 : (rnd < -56'sd8388608) ? -26'sd8388608 : rnd[25:0];
    wire        last_stage = (done_st + 3'd1 == count);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pv1 <= 1'b0; pv2 <= 1'b0;
            ps <= P_CLR; clr <= 9'd0; first <= 3'd2; count <= 3'd3; ovalid <= 1'b0; oph <= 1'b0; ich <= 1'b0;
            {dl0, dl1, dl2, dl3, dl4, dl5, dl6} <= {7{8'h55}}; {dr0, dr1, dr2, dr3, dr4, dr5, dr6} <= {7{8'h55}};
            wp0 <= 8'd0; wp1 <= 8'd0; wp2 <= 8'd0; wp3 <= 8'd0; wp4 <= 8'd0; pos <= 5'd0; mv <= 1'b0;
        end else begin
            if (ovalid && out_ready) begin
                if (oph) begin ovalid <= 1'b0; oph <= 1'b0; end else oph <= 1'b1;
            end
            // MAC pipeline: a product's data are in ha / hb when mv is set in P_MAC or P_MDRN
            psum_r <= psum;
            coef_r <= mcoef;
            pv1    <= mv && (ps == P_MAC || ps == P_MDRN);
            prod_r <= prod;
            pv2    <= pv1;
            if (pv2) acc <= accn;
            if (init && ps != P_CLR) begin
                // a new stream (only while idle between frames)
                first <= first_ro; count <= count_ro; clr <= 9'd0; ps <= P_CLR; ich <= 1'b0;
                {dl0, dl1, dl2, dl3, dl4, dl5, dl6} <= {7{8'h55}}; {dr0, dr1, dr2, dr3, dr4, dr5, dr6} <= {7{8'h55}};
                wp0 <= 8'd0; wp1 <= 8'd0; wp2 <= 8'd0; wp3 <= 8'd0; wp4 <= 8'd0; pos <= 5'd0; ovalid <= 1'b0; oph <= 1'b0;
            end else case (ps)
            P_CLR: begin
                if (init) begin first <= first_ro; count <= count_ro; end
                clr <= clr + 9'd1;
                if (clr == 9'd511) ps <= P_IN;
            end
            P_IN: if (take) begin
                if (ich) {dr0, dr1, dr2, dr3, dr4, dr5, dr6} <= {dr1, dr2, dr3, dr4, dr5, dr6, in_data};
                else     {dl0, dl1, dl2, dl3, dl4, dl5, dl6} <= {dl1, dl2, dl3, dl4, dl5, dl6, in_data};
                ps <= P_SUM;
            end
            P_SUM: begin                                     // the ROM outputs for the byte just taken
                if (!ich) begin xl <= cx[25:0]; ich <= 1'b1; ps <= P_IN; end
                else begin
                    xr <= cx[25:0]; ich <= 1'b0;
                    st <= first; done_st <= 3'd0; pph <= 1'b0;
                    if (count == 3'd0) begin el <= xl[23:0]; er <= cx[23:0]; ps <= P_EMIT; end
                    else ps <= P_PUSH;
                end
            end
            P_PUSH: begin                                    // write x into the stage's ring, L then R
                if (!pph) pph <= 1'b1;
                else begin
                    pph <= 1'b0;
                    case (st) 3'd0: wp0 <= wpn; 3'd1: wp1 <= wpn; 3'd2: wp2 <= wpn; 3'd3: wp3 <= wpn; default: wp4 <= wpn; endcase
                    pos[st] <= ~pos[st];
                    if (!pos[st]) ps <= P_IN;                // no output from this stage on this frame
                    else begin mch <= 1'b0; j <= 6'd0; acc <= 56'sd0; mv <= 1'b0; ps <= P_MAC; end
                end
            end
            P_MAC: begin                                     // issue product j, accumulate product j-1
                mv <= 1'b1; msame <= (ka == kb); mcoef <= coef;
                if (j + 6'd1 == hcnt) ps <= P_MDRN; else j <= j + 6'd1;
            end
            P_MDRN: begin                                    // the last product's data; it reaches acc two clocks later
                mv <= 1'b0;
                ps <= P_MD2;
            end
            P_MD2: ps <= P_MD3;
            P_MD3: ps <= P_RND;
            P_RND: begin
                if (!mch) begin yl <= sat; mch <= 1'b1; j <= 6'd0; acc <= 56'sd0; mv <= 1'b0; ps <= P_MAC; end
                else begin
                    if (last_stage) begin el <= yl[23:0]; er <= sat[23:0]; ps <= P_EMIT; end
                    else begin xl <= yl; xr <= sat; st <= st + 3'd1; done_st <= done_st + 3'd1; pph <= 1'b0; ps <= P_PUSH; end
                end
            end
            P_EMIT: if (!ovalid) begin ol <= el; orr <= er; ovalid <= 1'b1; oph <= 1'b0; ps <= P_IN; end
            default: ps <= P_IN;
            endcase
        end
    end
endmodule
