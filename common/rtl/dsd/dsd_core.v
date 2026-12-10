// SPDX-License-Identifier: BSD-3-Clause
// dsd_core.v   WavPack DSD block decoder (modes 0 raw, 1 fast, 3 high), one block at a time.
//
// Behaviour = gen/dsd_hw.c = gen/dsd_ref.c = libwavpack 5.9.0 asked for one frame at a time:
//   * frames are emitted as they complete (L then R; a mono block emits each byte twice);
//   * a bad block header or table mutes the whole block (0x55), result 2;
//   * an error inside the data (range coder out of step, data ran out) mutes the frame being decoded and every later one, result 2;
//   * a CRC mismatch mutes only the final frame (it is held until the CRC is known), result 1.
// Exactly frames * 2 bytes come out and exactly plen bytes are taken in (the rest of a payload is drained after an error).
//
// Fast mode without dividers: at block start each used bin's total d gets L = ceil(log2 d) and rp = ceil(2^(32+L) / d) - 2^32
// (a bit-serial division); per byte mult = ((range << 32) + range * rp) >> (32 + L) = range / d exactly, and the byte is found by an
// 8-step search comparing sum[c] * mult with (value - low), two clocks per step (one until the for 75 MHz timing; all builds).
// Only the cumulative table is stored (8192 x 16).
// High mode: 2 clocks per coded bit (stereo; 3 for mono) plus 1 per input byte; the 256-entry probability table is LUT RAM.
//
// Interface: `start` (when !busy) latches frames_i (1 .. 2^20 bytes per channel), mono_i, hdr_crc_i, plen_i (payload bytes, the
// ID_DSD_BLOCK data whose first byte is the multiplier log2 and second the mode). Payload bytes arrive on in_valid/in_data/in_ready,
// output bytes leave on out_valid/out_data/out_ready. `done` pulses once at the end with result (0 ok, 1 CRC mismatch, 2 undecodable),
// mode_o, mult_o, crc_o (computed CRC) and cycles_o (clocks from start to done).

module dsd_core (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [20:0] frames_i,
    input  wire        mono_i,
    input  wire [31:0] hdr_crc_i,
    input  wire [23:0] plen_i,
    output wire        busy,
    input  wire        in_valid,
    input  wire [7:0]  in_data,
    output wire        in_ready,
    output wire        out_valid,
    output wire [7:0]  out_data,
    input  wire        out_ready,
    output reg         done,
    output reg  [1:0]  result,
    output reg  [7:0]  mode_o,
    output reg  [7:0]  mult_o,
    output reg  [31:0] crc_o,
    output reg  [31:0] cycles_o,
    output wire        active            // busy and not waiting for input bytes or for room on the output
);
    // ------------------------------------------------------------------ states
    localparam S_IDLE   = 6'd0,  S_ML     = 6'd1,  S_MODE   = 6'd2,  S_RAW    = 6'd3,
               S_EMIT   = 6'd4,  S_MUTE   = 6'd5,  S_DRAIN  = 6'd6,  S_DONE   = 6'd7,
               F_HB     = 6'd8,  F_MAXP   = 6'd9,  F_RLE    = 6'd10, F_ZERO   = 6'd11,
               F_RLEND  = 6'd12, F_RAWT   = 6'd13, F_TOT    = 6'd14, F_RCP0   = 6'd15,
               F_RCP    = 6'd16, F_VAL    = 6'd17, F_M0     = 6'd18, F_M1     = 6'd19,
               F_M2     = 6'd20, F_RELOAD = 6'd21, F_S      = 6'd22, F_FIN    = 6'd23,
               S_RN     = 6'd24, H_HDR    = 6'd25, H_PTL    = 6'd26, H_PTW1   = 6'd27,
               H_PTW2   = 6'd28, H_FILT   = 6'd29, H_VAL    = 6'd30, H_HV     = 6'd31,
               H_A      = 6'd32, H_B      = 6'd33, H_FE     = 6'd34,
               F_RCPW   = 6'd35,   // division result write (for 75 MHz timing)
               F_M1B    = 6'd36;   // fm_q registered before F_M2 (for 75 MHz timing)

    reg [5:0]  st;
    reg [20:0] frames, fcnt;
    reg        mono;
    reg [31:0] hcrc, crc;
    reg [23:0] rem;                 // payload bytes not yet taken
    reg [7:0]  mode;
    reg [1:0]  rc;
    reg        crc_ok;              // a CRC was computed (the reference reports 0 for a header it could not use)
    reg [2:0]  cnt3;                // small byte counters
    reg [5:0]  hcnt;                // header byte counter (high mode)
    reg [2:0]  hbits;               // fast mode: history bits
    reg [13:0] idx;                 // fast mode: table entry 0 .. 8192
    wire [13:0] nent  = 14'd256 << hbits;
    wire [5:0]  nbins = 6'd1 << hbits;

    // range coder (shared by fast and high)
    reg [31:0] rv, rl, rh;
    wire       rn_need_cur = ((rh ^ rl) & 32'hff000000) == 32'd0;

    // output frame register
    reg        fo_full, fo_ph;
    reg [7:0]  fo_l, fo_r;
    assign out_valid = fo_full;
    assign out_data  = fo_ph ? fo_r : fo_l;
    wire       fo_take = fo_full & out_ready & fo_ph;     // the R byte leaves this clock
    reg [7:0]  e_l, e_r;                                  // frame waiting in S_EMIT
    reg [5:0]  e_ret;

    assign busy = (st != S_IDLE);
    wire [21:0] fcnt_p1 = fcnt + 21'd1;
    wire        last_frame = (fcnt_p1 == {1'b0, frames});

    // ------------------------------------------------------------------ input handshake
    reg rd;                                               // this state wants a byte now
    always @* begin
        rd = 1'b0;
        case (st)
            S_ML, S_MODE, S_RAW, F_HB, F_MAXP, F_VAL, F_RELOAD, H_HDR, H_FILT, H_VAL, S_DRAIN: rd = 1'b1;
            F_RLE, F_RAWT: rd = (idx != nent);
            F_RLEND: rd = (idx == nent);
            S_RN:    rd = rn_need_cur;
            default: rd = 1'b0;
        endcase
    end
    assign in_ready = rd & (rem != 24'd0);
    wire take = in_ready & in_valid;
    assign active = (st != S_IDLE) && !(in_ready && !in_valid) && !((st == S_EMIT || st == S_MUTE || st == S_DONE) && fo_full && !fo_take);

    // ------------------------------------------------------------------ fast-mode tables
    (* ram_style = "block" *) reg  [15:0] sumtab [0:8191];   // block RAM (Vivado otherwise builds it from 2,952 LUTs)
    reg  [12:0] sa_next;                                  // read address (combinational, below)
    reg  [15:0] sd;                                       // sum read data (one clock after the address)
    reg         st_we;
    reg  [12:0] st_wa;
    reg  [15:0] st_wd;
    always @(posedge clk) begin
        if (st_we) sumtab[st_wa] <= st_wd;
        sd <= sumtab[sa_next];
    end
    reg  [15:0] tot  [0:31];
    reg  [31:0] rpm  [0:31];
    reg  [4:0]  lsm  [0:31];

    reg  [4:0]  bmask;
    reg  [7:0]  maxp;
    reg  [15:0] run;
    reg  [7:0]  zrun;
    reg  [21:0] total;
    reg  [5:0]  rb;                                       // reciprocal: bin
    reg  [5:0]  rstep;                                    // reciprocal: division step 48 .. 0 (+ setup)
    reg  [16:0] rrem;
    reg  [33:0] rq;
    reg  [33:0] rq_fin;      // F_RCP's final quotient and remainder flag, written to rpm in F_RCPW
    reg         rq_nz;
    reg  [4:0]  rl2;
    reg  [15:0] rd_d;


    // symbol decode
    reg  [4:0]  p0, p1;
    reg         fch;                                      // stereo: 0 = L symbol, 1 = R symbol
    reg  [7:0]  hold_l;
    reg  [31:0] fa;                                       // range for the multiply
    reg  [31:0] frp;
    reg  [4:0]  fls;
    reg  [63:0] fprod;
    reg  [31:0] mult;
    reg  [31:0] fmq_r;      // fm_q registered in F_M1B (for 75 MHz timing)
    reg  [31:0] vv;
    reg         reloaded;
    reg  [2:0]  sb;                                       // search bit
    reg  [7:0]  tcur, c8;
    reg  [31:0] plow;
    // Two clocks per search step (75 MHz; Vivado timed the one-clock loop at 17.3 ns): ph 0 registers the product
    // sp_r = sd * mult (sd = table read from the previous step), ph 1 compares it and issues the next table read. F_FIN the same.
    reg         ph;
    reg  [47:0] sp_r;

    wire [32:0] fm_sum  = {1'b0, fa} + {1'b0, fprod[63:32]};
    wire [32:0] fm_q    = fm_sum >> fls;
    wire        s_take  = (sp_r <= {16'd0, vv});
    wire [7:0]  c_new   = s_take ? (tcur + 8'd1) : c8;
    wire [7:0]  t_next  = c_new + ((8'd1 << sb) >> 1) - 8'd1;     // for sb > 0: c_new + 2^(sb-1) - 1
    wire [31:0] f_low_n  = rl + plow;
    wire [31:0] f_high_n = rl + sp_r[31:0] - 32'd1;
    wire        f_rn_need = ((f_low_n ^ f_high_n) & 32'hff000000) == 32'd0;

    always @* begin
        sa_next = 13'd0;
        if (st == F_M2)                  sa_next = {p0, 8'd127};
        else if (st == F_S && ph)        sa_next = (sb != 3'd0) ? {p0, t_next} : {p0, c_new};
    end

    // ------------------------------------------------------------------ high mode
    // Probability table: two identical copies, one per channel, each read through a register every clock at the index of its
    // channel's *next* filter value (dsd_hfilt value_n), so pq0 / pq1 always hold ptab[value[15:8]] of the current value and
    // table (a write in the same clock is forwarded). H_A then needs no extra clock. Was one table read combinationally
    // (registered reads map to block RAM on chips without usable LUT RAM, the Gowin GW5A; Vivado / Yosys keep LUT RAM).
    `ifdef GOWIN
    (* syn_ramstyle = "block_ram" *)
    `else
    (* ram_style = "distributed" *)
    `endif
    reg  [24:0] ptab0 [0:255];
    `ifdef GOWIN
    (* syn_ramstyle = "block_ram" *)
    `else
    (* ram_style = "distributed" *)
    `endif
    reg  [24:0] ptab1 [0:255];

    reg         hc;                                       // channel of the current bit
    reg  [4:0]  hbit;                                     // decisions done in this frame
    reg  [7:0]  h_idx;
    reg  [24:0] h_pp;
    reg  [31:0] h_split;
    reg  [7:0]  rate_i;
    reg  signed [31:0] pv;                                // table build value
    reg  [39:0] prate;
    reg  [31:0] pcnt;
    reg  [7:0]  pti;

    wire signed [31:0] hval0, hval1, hval0_n, hval1_n;
    wire [7:0]  hbyte0, hbyte1;
    wire        hbusy0, hbusy1;
    wire signed [31:0] hval_c = hc ? hval1 : hval0;
    wire        hbusy_c = hc ? hbusy1 : hbusy0;
    wire [7:0]  a_idx   = hval_c[15:8];
    reg  [24:0] pr0, pr1, pfw_d;
    reg         pfw0, pfw1;
    wire [24:0] a_pp    = hc ? (pfw1 ? pfw_d : pr1) : (pfw0 ? pfw_d : pr0);   // = ptab[a_idx]
    wire [31:0] a_split = rl + ((rh - rl) >> 8) * {23'd0, a_pp[24:16]};
    wire        b_f0    = (rv <= h_split);
    wire [31:0] b_rh    = b_f0 ? h_split : rh;
    wire [31:0] b_rl    = b_f0 ? rl : h_split + 32'd1;
    wire signed [31:0] b_ppd = b_f0 ? (32'sh010000fe - $signed({7'd0, h_pp})) : (32'sh00010000 - $signed({7'd0, h_pp}));
    wire signed [31:0] b_ppd_s = b_ppd >>> 8;
    wire [31:0] b_ppn   = {7'd0, h_pp} + b_ppd_s;
    wire        b_rn_need = ((b_rh ^ b_rl) & 32'hff000000) == 32'd0;
    wire [4:0]  hbits_frame = mono ? 5'd8 : 5'd16;
    // the write is in the same clock as H_B, so the next bit (possibly the same entry) reads the new value
    wire        pt_we = (st == H_B) || (st == H_PTW1) || (st == H_PTW2);
    wire [7:0]  pt_wa = (st == H_B) ? h_idx : (st == H_PTW1) ? pti : (8'd255 - pti);
    wire [24:0] pt_wd = (st == H_B) ? b_ppn[24:0] : (st == H_PTW1) ? pv[24:0] : (25'h100ffff - pv[24:0]);
    wire [7:0]  n_idx0  = hval0_n[15:8], n_idx1 = hval1_n[15:8];
    always @(posedge clk) begin
        if (pt_we) begin ptab0[pt_wa] <= pt_wd; ptab1[pt_wa] <= pt_wd; end
        pr0 <= ptab0[n_idx0];
        pr1 <= ptab1[n_idx1];
        pfw0 <= pt_we && (pt_wa == n_idx0);
        pfw1 <= pt_we && (pt_wa == n_idx1);
        pfw_d <= pt_wd;
    end
`ifndef SYNTHESIS
    // check: the registered read equals the combinational table read wherever H_A takes it
    reg [24:0] ptab_ref [0:255];
    always @(posedge clk) begin
        if (pt_we) ptab_ref[pt_wa] <= pt_wd;
        if (st == H_A && !hbusy_c && a_pp !== ptab_ref[a_idx]) begin
            $display("ERROR: dsd_core: registered ptab read %h != table %h at index %0d (t=%0t)", a_pp, ptab_ref[a_idx], a_idx, $time);
            $finish;
        end
    end
`endif

    wire        emit_ok = !fo_full || fo_take;
    wire        hs1_en0 = (st == H_B) && !hc;
    wire        hs1_en1 = (st == H_B) &&  hc;
    wire        hfe_en  = (st == H_FE) && !hbusy0 && (mono || !hbusy1);
    wire        hhv_en  = (st == H_HV) || (st == S_EMIT && mode == 8'd3 && emit_ok && !last_frame);
    wire        hl_en0  = (st == H_FILT) && take && (hcnt < 6'd7);
    wire        hl_en1  = (st == H_FILT) && take && (hcnt >= 6'd7);
    wire [2:0]  hl_sel  = (hcnt < 6'd7) ? hcnt[2:0] : (hcnt[2:0] - 3'd7);
    dsd_hfilt u_f0 (.clk(clk), .ld_en(hl_en0), .ld_sel(hl_sel), .ld_byte(in_data), .s1_en(hs1_en0), .f0(b_f0),
                    .fe_en(hfe_en), .hv_en(hhv_en), .value(hval0), .value_n(hval0_n), .byte_o(hbyte0), .busy(hbusy0));
    dsd_hfilt u_f1 (.clk(clk), .ld_en(hl_en1), .ld_sel(hl_sel), .ld_byte(in_data), .s1_en(hs1_en1), .f0(b_f0),
                    .fe_en(hfe_en), .hv_en(hhv_en), .value(hval1), .value_n(hval1_n), .byte_o(hbyte1), .busy(hbusy1));

    // table build helpers
    wire signed [31:0] pv_step = pv + ((32'sh00010000 - pv) >>> 8);
    wire [39:0] prate_n = prate + ((prate * 40'd20 + 40'd128) >> 8);
    wire [39:0] pcnt_n  = (prate_n + 40'd64) >> 7;

    // CRC helper
    function [31:0] crc_b; input [31:0] c; input [7:0] b; crc_b = c + (c << 1) + {24'd0, b}; endfunction

    integer i;
    // ------------------------------------------------------------------ main sequencer
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; done <= 1'b0; fo_full <= 1'b0; fo_ph <= 1'b0; st_we <= 1'b0; ph <= 1'b0;
            result <= 2'd0; mode_o <= 8'd0; mult_o <= 8'd0; crc_o <= 32'd0; cycles_o <= 32'd0;
        end else begin
            done <= 1'b0; st_we <= 1'b0;
            if (take) rem <= rem - 24'd1;
            if (st != S_IDLE) cycles_o <= cycles_o + 32'd1;
            // output frame register
            if (fo_full && out_ready) begin
                if (fo_ph) begin fo_full <= 1'b0; fo_ph <= 1'b0; end else fo_ph <= 1'b1;
            end

            case (st)
            S_IDLE: if (start) begin
                frames <= frames_i; mono <= mono_i; hcrc <= hdr_crc_i; rem <= plen_i; fcnt <= 21'd0;
                crc <= 32'hffffffff; rc <= 2'd0; crc_ok <= 1'b0; cycles_o <= 32'd0; mode <= 8'hff;
                mode_o <= 8'hff; mult_o <= 8'hff; crc_o <= 32'd0;
                st <= (plen_i < 24'd2 || frames_i == 21'd0) ? S_MUTE : S_ML;
                if (plen_i < 24'd2 || frames_i == 21'd0) rc <= 2'd2;
            end
            S_ML: if (take) begin
                mult_o <= in_data;
                if (in_data > 8'd31) begin rc <= 2'd2; st <= S_MUTE; mult_o <= 8'hff; end else st <= S_MODE;
            end
            S_MODE: if (take) begin
                mode <= in_data; mode_o <= in_data;
                if (in_data == 8'd0) begin
                    // raw: the payload must be exactly the frames' bytes
                    if ((rem - 24'd1) != (mono ? {3'd0, frames} : {2'd0, frames, 1'b0})) begin rc <= 2'd2; st <= S_MUTE; end
                    else begin fch <= 1'b0; crc_ok <= 1'b1; st <= S_RAW; end
                end else if (in_data == 8'd1) begin crc_ok <= 1'b1; st <= F_HB; end
                else if (in_data == 8'd3) begin
                    if ((rem - 24'd1) < (mono ? 24'd13 : 24'd20)) begin rc <= 2'd2; crc_ok <= 1'b1; st <= S_MUTE; end
                    else begin hcnt <= 6'd0; crc_ok <= 1'b1; st <= H_HDR; end
                end else begin rc <= 2'd2; st <= S_MUTE; end
            end

            // ---------------------------------------------------------- raw
            S_RAW: if (take) begin
                crc <= crc_b(crc, in_data);
                if (mono) begin e_l <= in_data; e_r <= in_data; e_ret <= S_RAW; st <= S_EMIT; end
                else if (!fch) begin hold_l <= in_data; fch <= 1'b1; end
                else begin e_l <= hold_l; e_r <= in_data; fch <= 1'b0; e_ret <= S_RAW; st <= S_EMIT; end
            end

            // ---------------------------------------------------------- emit one frame (the final one is checked first)
            S_EMIT: if (emit_ok) begin
                fo_full <= 1'b1; fo_ph <= 1'b0;
                if (last_frame && crc != hcrc) begin fo_l <= 8'h55; fo_r <= 8'h55; rc <= 2'd1; end
                else begin fo_l <= e_l; fo_r <= e_r; end
                fcnt <= fcnt + 21'd1;                     // (high mode: hhv_en computes the next frame's value now)
                st <= last_frame ? S_DRAIN : e_ret;
            end
            S_MUTE: begin
                if (fcnt == frames) st <= S_DRAIN;
                else if (emit_ok) begin
                    fo_full <= 1'b1; fo_ph <= 1'b0; fo_l <= 8'h55; fo_r <= 8'h55; fcnt <= fcnt + 21'd1;
                end
            end
            S_DRAIN: if (rem == 24'd0 || (rem == 24'd1 && take)) st <= S_DONE;
            S_DONE: if (!fo_full) begin
                done <= 1'b1; result <= rc; crc_o <= crc_ok ? crc : 32'd0; st <= S_IDLE;
            end

            // ---------------------------------------------------------- fast mode: tables
            F_HB: begin
                if (rem == 24'd0) begin rc <= 2'd2; st <= S_MUTE; end
                else if (take) begin
                    if (rem == 24'd1 || in_data > 8'd5) begin rc <= 2'd2; st <= S_MUTE; end
                    else begin hbits <= in_data[2:0]; bmask <= (5'd1 << in_data[2:0]) - 5'd1; st <= F_MAXP; end
                end
            end
            F_MAXP: if (take) begin
                maxp <= in_data; idx <= 14'd0; run <= 16'd0; total <= 22'd0;
                if (in_data != 8'hff) st <= F_RLE;
                else if (rem - 24'd1 > {10'd0, nent}) st <= F_RAWT;
                else begin rc <= 2'd2; st <= S_MUTE; end
            end
            F_RLE: begin
                if (idx == nent || rem == 24'd0) st <= F_RLEND;
                else if (take) begin
                    if (in_data > maxp) begin zrun <= in_data - maxp; st <= F_ZERO; end
                    else if (in_data != 8'd0) begin
                        st_we <= 1'b1; st_wa <= idx[12:0];
                        st_wd <= ((idx[7:0] == 8'd0) ? 16'd0 : run) + {8'd0, in_data};
                        run   <= ((idx[7:0] == 8'd0) ? 16'd0 : run) + {8'd0, in_data};
                        if (idx[7:0] == 8'd255) tot[idx[12:8]] <= ((idx[7:0] == 8'd0) ? 16'd0 : run) + {8'd0, in_data};
                        idx <= idx + 14'd1;
                    end else st <= F_RLEND;                // code 0: end of the table
                end
            end
            F_ZERO: begin
                if (idx == nent || zrun == 8'd0) st <= F_RLE;
                else begin
                    st_we <= 1'b1; st_wa <= idx[12:0];
                    st_wd <= (idx[7:0] == 8'd0) ? 16'd0 : run;
                    run   <= (idx[7:0] == 8'd0) ? 16'd0 : run;
                    if (idx[7:0] == 8'd255) tot[idx[12:8]] <= (idx[7:0] == 8'd0) ? 16'd0 : run;
                    idx <= idx + 14'd1; zrun <= zrun - 8'd1;
                end
            end
            F_RLEND: begin
                if (idx != nent) begin rc <= 2'd2; st <= S_MUTE; end
                else if (rem == 24'd0) begin rb <= 6'd0; st <= F_TOT; end
                else if (take) begin
                    if (in_data != 8'd0) begin rc <= 2'd2; st <= S_MUTE; end
                    else begin rb <= 6'd0; st <= F_TOT; end
                end
            end
            F_RAWT: begin
                if (idx == nent) begin rb <= 6'd0; st <= F_TOT; end
                else if (take) begin
                    st_we <= 1'b1; st_wa <= idx[12:0];
                    st_wd <= ((idx[7:0] == 8'd0) ? 16'd0 : run) + {8'd0, in_data};
                    run   <= ((idx[7:0] == 8'd0) ? 16'd0 : run) + {8'd0, in_data};
                    if (idx[7:0] == 8'd255) tot[idx[12:8]] <= ((idx[7:0] == 8'd0) ? 16'd0 : run) + {8'd0, in_data};
                    idx <= idx + 14'd1;
                end
            end
            F_TOT: begin                                   // sum the bin totals, then check
                if (rb != nbins) begin total <= total + {6'd0, tot[rb[4:0]]}; rb <= rb + 6'd1; end
                else if (total > ({16'd0, nbins} * 22'd1280) || rem < 24'd4) begin rc <= 2'd2; st <= S_MUTE; end
                else begin rb <= 6'd0; st <= F_RCP0; end
            end
            F_RCP0: begin                                  // next bin: L = ceil(log2 d), start the division of 2^(32+L) by d
                if (rb == nbins) begin cnt3 <= 3'd0; rv <= 32'd0; st <= F_VAL; end
                else if (tot[rb[4:0]] == 16'd0) rb <= rb + 6'd1;
                else begin
                    rd_d <= tot[rb[4:0]];
                    rl2 <= 5'd0;
                    for (i = 0; i < 16; i = i + 1) if ((17'd1 << i) < {1'b0, tot[rb[4:0]]}) rl2 <= i + 1;
                    rrem <= 17'd0; rq <= 34'd0; rstep <= 6'd48; st <= F_RCP;
                end
            end
            F_RCP: begin                                   // restoring division, one quotient bit per clock (49 bits)
                begin : rcp_step
                    reg [16:0] r2;
                    r2 = {rrem[15:0], (rstep == {1'b0, rl2} + 6'd32) ? 1'b1 : 1'b0};
                    if (r2 >= {1'b0, rd_d}) begin rrem <= r2 - {1'b0, rd_d}; rq <= {rq[32:0], 1'b1}; end
                    else begin rrem <= r2; rq <= {rq[32:0], 1'b0}; end
                    if (rstep == 6'd0) begin
                        rq_fin <= (r2 >= {1'b0, rd_d}) ? {rq[32:0], 1'b1} : {rq[32:0], 1'b0};
                        rq_nz  <= ((r2 >= {1'b0, rd_d}) ? (r2 - {1'b0, rd_d}) : r2) != 17'd0;
                        st <= F_RCPW;
                    end else rstep <= rstep - 6'd1;
                end
            end
            F_RCPW: begin                                  // ceiling, minus 2^32 (the quotient is 2^32 .. 2^33 - 1)
                rpm[rb[4:0]] <= rq_fin + (rq_nz ? 34'd1 : 34'd0);
                lsm[rb[4:0]] <= rl2;
                rb <= rb + 6'd1; st <= F_RCP0;
            end
            F_VAL: if (take) begin
                rv <= {rv[23:0], in_data};
                if (cnt3 == 3'd3) begin rl <= 32'd0; rh <= 32'hffffffff; p0 <= 5'd0; p1 <= 5'd0; fch <= 1'b0; reloaded <= 1'b0; st <= F_M0; end
                cnt3 <= cnt3 + 3'd1;
            end

            // ---------------------------------------------------------- fast mode: one symbol
            F_M0: begin
                if (tot[p0] == 16'd0) begin rc <= 2'd2; st <= S_MUTE; end
                else begin fa <= rh - rl; frp <= rpm[p0]; fls <= lsm[p0]; st <= F_M1; end
            end
            F_M1: begin fprod <= fa * frp; st <= F_M1B; end
            F_M1B: begin fmq_r <= fm_q[31:0]; st <= F_M2; end
            F_M2: begin
                if (fmq_r == 32'd0) begin
                    if (reloaded) begin rc <= 2'd2; st <= S_MUTE; end
                    else if (rem < 24'd4) begin rc <= 2'd2; st <= S_MUTE; end
                    else begin cnt3 <= 3'd0; st <= F_RELOAD; end
                end else begin
                    mult <= fmq_r; vv <= rv - rl; sb <= 3'd7; tcur <= 8'd127; c8 <= 8'd0; plow <= 32'd0; ph <= 1'b0; st <= F_S;
                end
            end
            F_RELOAD: if (take) begin
                rv <= {rv[23:0], in_data};
                if (cnt3 == 3'd3) begin rl <= 32'd0; rh <= 32'hffffffff; reloaded <= 1'b1; st <= F_M0; end
                cnt3 <= cnt3 + 3'd1;
            end
            F_S: if (!ph) begin
                sp_r <= sd * mult; ph <= 1'b1;
            end else begin
                if (s_take) plow <= sp_r[31:0];
                c8 <= c_new;
                tcur <= t_next;
                ph <= 1'b0;
                if (sb == 3'd0) st <= F_FIN; else sb <= sb - 3'd1;
            end
            F_FIN: if (!ph) begin
                sp_r <= sd * mult; ph <= 1'b1;
            end else begin
                ph <= 1'b0;
                reloaded <= 1'b0;
                if (sp_r <= {16'd0, vv}) begin rc <= 2'd2; st <= S_MUTE; end     // "index >= total"
                else begin
                    rl <= f_low_n; rh <= f_high_n;
                    crc <= crc_b(crc, c8);
                    if (mono) p0 <= c8[4:0] & bmask;
                    else begin p0 <= p1; p1 <= c8[4:0] & bmask; end
                    if (f_rn_need) st <= S_RN;
                    else begin
                        // symbol complete
                        if (mono) begin e_l <= c8; e_r <= c8; e_ret <= F_M0; st <= S_EMIT; end
                        else if (!fch) begin hold_l <= c8; fch <= 1'b1; st <= F_M0; end
                        else begin e_l <= hold_l; e_r <= c8; fch <= 1'b0; e_ret <= F_M0; st <= S_EMIT; end
                    end
                end
            end

            // ---------------------------------------------------------- renormalisation (fast and high)
            S_RN: begin
                if (rn_need_cur) begin
                    if (rem == 24'd0) begin rc <= 2'd2; st <= S_MUTE; end
                    else if (take) begin rv <= {rv[23:0], in_data}; rh <= {rh[23:0], 8'hff}; rl <= {rl[23:0], 8'h00}; end
                end else if (mode == 8'd1) begin
                    if (mono) begin e_l <= c8; e_r <= c8; e_ret <= F_M0; st <= S_EMIT; end
                    else if (!fch) begin hold_l <= c8; fch <= 1'b1; st <= F_M0; end
                    else begin e_l <= hold_l; e_r <= c8; fch <= 1'b0; e_ret <= F_M0; st <= S_EMIT; end
                end else begin
                    if (hbit == hbits_frame) st <= H_FE;
                    else begin hc <= mono ? 1'b0 : hbit[0]; st <= H_A; end
                end
            end

            // ---------------------------------------------------------- high mode: header, table, filters
            H_HDR: if (take) begin
                if (hcnt == 6'd0) rate_i <= in_data;
                else if (in_data != 8'd20) begin rc <= 2'd2; st <= S_MUTE; end
                else begin
                    pv <= 32'sh00808000; prate <= {24'd0, rate_i, 8'd0}; pcnt <= {24'd0, rate_i}; pti <= 8'd0; st <= H_PTL;
                end
                hcnt <= hcnt + 6'd1;
            end
            H_PTL: begin
                if (pcnt != 32'd0 && pv != 32'sh00010000) begin pv <= pv_step; pcnt <= pcnt - 32'd1; end
                else st <= H_PTW1;
            end
            H_PTW1: st <= H_PTW2;                           // table[i] = value (pt_we)
            H_PTW2: begin                                   // table[255 - i] = 0x100ffff - value
                if (pv > 32'sh00010000) begin prate <= prate_n; pcnt <= pcnt_n[31:0]; end
                else pcnt <= 32'd0;
                pti <= pti + 8'd1;
                if (pti == 8'd127) begin hcnt <= 6'd0; st <= H_FILT; end else st <= H_PTL;
            end
            H_FILT: if (take) begin                       // 7 bytes per channel (loaded by hl_en0 / hl_en1)
                if (hcnt == (mono ? 6'd6 : 6'd13)) begin cnt3 <= 3'd0; rv <= 32'd0; st <= H_VAL; end
                hcnt <= hcnt + 6'd1;
            end
            H_VAL: if (take) begin
                rv <= {rv[23:0], in_data};
                if (cnt3 == 3'd3) begin rl <= 32'd0; rh <= 32'hffffffff; st <= H_HV; end
                cnt3 <= cnt3 + 3'd1;
            end
            H_HV: begin hbit <= 5'd0; hc <= 1'b0; st <= H_A; end    // hhv_en: value = f1 - f5

            // ---------------------------------------------------------- high mode: one coded bit (H_A, H_B), frame end
            H_A: if (!hbusy_c) begin
                h_idx <= a_idx; h_pp <= a_pp; h_split <= a_split; st <= H_B;
            end
            H_B: begin
                rh <= b_rh; rl <= b_rl;
                // (pt_we: probability update; hs1_en0 / hs1_en1: filter stage 1, both now)
                hbit <= hbit + 5'd1;
                if (b_rn_need) st <= S_RN;
                else if (hbit + 5'd1 == hbits_frame) st <= H_FE;
                else begin hc <= mono ? 1'b0 : ~hc; st <= H_A; end
            end
            H_FE: if (hfe_en) begin
                // bytes, CRC, factor decay; the next frame's value is computed in S_EMIT (hhv_en)
                if (mono) begin crc <= crc_b(crc, hbyte0); e_l <= hbyte0; e_r <= hbyte0; end
                else begin crc <= crc_b(crc_b(crc, hbyte0), hbyte1); e_l <= hbyte0; e_r <= hbyte1; end
                hbit <= 5'd0; hc <= 1'b0;
                e_ret <= H_A; st <= S_EMIT;
            end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule
