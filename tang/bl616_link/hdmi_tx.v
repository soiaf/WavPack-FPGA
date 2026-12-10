// SPDX-License-Identifier: BSD-3-Clause
// hdmi_tx.v -- HDMI output with 2-channel audio for the 640 x 480 picture of dvi_tx.v (Tang Console 138K). BSD, like
// common/. Written from the HDMI 1.2a / 1.4 specification (sections 5.2 - 5.4, 7, 8) with hdl-util/hdmi (Sameer Puri, MIT OR
// Apache-2.0) as a reference for the packet layouts and the BCH ECC; no code copied.
//
//   i2s_rx       (audio clock)  takes the samples back from an I2S stream made in the same clock domain (i2s_tx_ce: 32-bit
//                               slots, 64 bit clocks a frame), so HDMI plays exactly what the DAC gets; a toggle per frame.
//   hdmi_tx      (pixel clock)  the audio side (toggle synchroniser, an 8-sample FIFO, the sample-rate meter, the measured
//                               CTS) and the HDMI side: data islands of up to 4 packets in every line's horizontal blanking
//                               (preamble, guard bands, TERC4, BCH ECC), the video preamble and guard band, TMDS 8b/10b.
//                               Packets: audio clock regeneration (N, measured CTS), audio samples (up to 4 a packet, IEC
//                               60958 channel status with the measured rate), the Audio InfoFrame and the AVI InfoFrame
//                               (video format 1, RGB full range) once a frame, null packets otherwise. hdmi_en = 0 gives plain
//                               DVI, the same characters as dvi_out.
//   tmds_serial                 the OSER10 serialisers and ELVDS_OBUF outputs (as dvi_out; SIM_DVI: none).
//
// Timing (dvi_timing): 800 x 525, active x < 640, y < 480, HSYNC x 656..751, VSYNC lines 490..491 (both active low). In each
// line: control 640..651 (the data island preamble at 644..651), leading guard band 652..653, 4 packets 654..781, trailing
// guard band 782..783, control 784..797 (the video preamble at 790..797) and the video guard band 798..799 before an active
// line. Control periods are 12 and 14 characters (at least 12 required).
// Rates: 32, 44.1, 48, 88.2, 96, 176.4 and 192 kHz (HDMI allows 2-channel audio up to 192 kHz at 640 x 480: spec table 7-5).
// N is the specification's value for a non-standard pixel clock (ours is 25.000 MHz); CTS is counted: pixel clocks per N / 128
// samples, so the screen rebuilds exactly our sample rate.

// ---------------- I2S receiver (audio clock) ----------------
module i2s_rx (
    input  wire        clk,
    input  wire        bck,              // made in this clock domain, at most clk / 4
    input  wire        lrck,             // 0 = left; standard I2S: the MSB one bit clock after LRCK changes
    input  wire        din,
    output reg  [47:0] lr = 48'd0,       // {left[23:0], right[23:0]}: the top 24 bits of each 32-bit slot; steady between toggles
    output reg         tgl = 1'b0        // toggles when lr has a new frame
);
    reg        bck_d = 1'b0, lr_d = 1'b0;
    reg [31:0] sh = 32'd0;
    reg [23:0] lh = 24'd0;
    always @(posedge clk) begin
        bck_d <= bck;
        if (bck && !bck_d) begin
            sh <= {sh[30:0], din};
            lr_d <= lrck;
            if (lrck != lr_d) begin                      // this bit is the LSB of the word just ended: {sh, din} is the slot
                if (lrck) lh <= sh[30:7];                // left ended
                else begin lr <= {lh, sh[30:7]}; tgl <= ~tgl; end
            end
        end
    end
endmodule

// ---------------- one TMDS channel: video, control, TERC4, guard bands ----------------
module hdmi_ch #(parameter CH = 0) (
    input  wire       clk,
    input  wire [2:0] mode,              // 0 control, 1 video, 2 video guard band, 3 data island, 4 data island guard band
    input  wire [7:0] d,
    input  wire [1:0] c,                 // control: {c1, c0}
    input  wire [3:0] t,                 // TERC4 data (data island; channel 0 also in its guard band)
    output reg  [9:0] q = 10'b1101010100
);
    function [3:0] ones8(input [7:0] v); integer k; begin ones8 = 4'd0; for (k = 0; k < 8; k = k + 1) ones8 = ones8 + v[k]; end endfunction
    function [9:0] terc4(input [3:0] v);
        case (v)
            4'h0: terc4 = 10'b1010011100; 4'h1: terc4 = 10'b1001100011; 4'h2: terc4 = 10'b1011100100; 4'h3: terc4 = 10'b1011100010;
            4'h4: terc4 = 10'b0101110001; 4'h5: terc4 = 10'b0100011110; 4'h6: terc4 = 10'b0110001110; 4'h7: terc4 = 10'b0100111100;
            4'h8: terc4 = 10'b1011001100; 4'h9: terc4 = 10'b0100111001; 4'hA: terc4 = 10'b0110011100; 4'hB: terc4 = 10'b1011000110;
            4'hC: terc4 = 10'b1010001110; 4'hD: terc4 = 10'b1001110001; 4'hE: terc4 = 10'b0101100011; default: terc4 = 10'b1011000011;
        endcase
    endfunction
    wire [3:0] n1d = ones8(d);
    wire       xn  = (n1d > 4'd4) || (n1d == 4'd4 && !d[0]);
    reg  [8:0] qm;
    integer k;
    always @(*) begin
        qm[0] = d[0];
        for (k = 1; k < 8; k = k + 1) qm[k] = xn ? !(qm[k-1] ^ d[k]) : (qm[k-1] ^ d[k]);
        qm[8] = !xn;
    end
    wire [3:0] n1 = ones8(qm[7:0]);
    wire [3:0] n0 = 4'd8 - n1;
    reg signed [5:0] cnt = 6'sd0;        // running disparity (video only)
    always @(posedge clk) begin
        if (mode != 3'd1) cnt <= 6'sd0;
        case (mode)
            3'd1: begin
                if (cnt == 0 || n1 == n0) begin
                    q <= {!qm[8], qm[8], qm[8] ? qm[7:0] : ~qm[7:0]};
                    cnt <= qm[8] ? cnt + $signed({2'b00, n1}) - $signed({2'b00, n0}) : cnt + $signed({2'b00, n0}) - $signed({2'b00, n1});
                end else if ((cnt > 0 && n1 > n0) || (cnt < 0 && n0 > n1)) begin
                    q <= {1'b1, qm[8], ~qm[7:0]};
                    cnt <= cnt + $signed({4'b0000, qm[8], 1'b0}) + $signed({2'b00, n0}) - $signed({2'b00, n1});
                end else begin
                    q <= {1'b0, qm[8], qm[7:0]};
                    cnt <= cnt - $signed({4'b0000, !qm[8], 1'b0}) + $signed({2'b00, n1}) - $signed({2'b00, n0});
                end
            end
            3'd2: q <= (CH == 1) ? 10'b0100110011 : 10'b1011001100;
            3'd3: q <= terc4(t);
            3'd4: q <= (CH == 0) ? terc4(t) : 10'b0100110011;
            default:
                case (c)
                    2'b00: q <= 10'b1101010100;
                    2'b01: q <= 10'b0010101011;
                    2'b10: q <= 10'b0101010100;
                    default: q <= 10'b1010101011;
                endcase
        endcase
    end
endmodule

// ---------------- the HDMI transmitter (pixel clock) ----------------
module hdmi_tx (
    input  wire        clk,              // pixel clock
    input  wire        hdmi_en,          // 1 HDMI (data islands, audio), 0 DVI; change it only in vertical blanking
    input  wire        aud_en,           // 0: no audio sample or clock regeneration packets (InfoFrames and null packets only)
    input  wire [9:0]  x,                // dvi_timing's position, aligned with de / hs / vs / r / g / b
    input  wire [9:0]  y,
    input  wire        de,
    input  wire        hs,
    input  wire        vs,
    input  wire [7:0]  r,
    input  wire [7:0]  g,
    input  wire [7:0]  b,
    input  wire [47:0] aud,              // from i2s_rx (another clock): steady for a whole sample frame after aud_tgl toggles
    input  wire        aud_tgl,
    output wire [9:0]  q0,               // TMDS characters, channels 0..2 (2 clocks after x / y)
    output wire [9:0]  q1,
    output wire [9:0]  q2,
    output reg  [2:0]  rate = 3'd0,      // 0 none, 1 32 k, 2 44.1 k, 3 48 k, 4 88.2 k, 5 96 k, 6 176.4 k, 7 192 kHz
    output reg  [19:0] cts = 20'd0,      // the last CTS measured
    output reg  [15:0] n_ovf = 16'd0     // samples lost (FIFO full) while audio is sent: stays 0
);
    // ---- the samples into the pixel clock domain ----
    (* ASYNC_REG = "TRUE" *) reg [2:0] at_s = 3'b000;
    always @(posedge clk) at_s <= {at_s[1:0], aud_tgl};
    wire a_ev = at_s[2] ^ at_s[1];       // aud has been steady for over a pixel clock by now (it changed with aud_tgl)
    (* syn_ramstyle = "registers" *)       // (the GW5AST version B has no LUT RAM; 8 x 48 flip-flops)
    reg  [47:0] fifo [0:7];
    reg  [2:0]  wp = 3'd0, rp = 3'd0;
    reg  [3:0]  fill = 4'd0;

    // ---- the sample rate: pixel clocks per 128 samples ----
    reg [17:0] rm_cnt = 18'd0;
    reg [6:0]  rm_ev = 7'd0;
    function [2:0] classify(input [17:0] c);
        classify = (c > 18'd130000) ? 3'd0 : (c > 18'd86000) ? 3'd1 : (c > 18'd69600) ? 3'd2 : (c > 18'd51500) ? 3'd3 :
                   (c > 18'd34800) ? 3'd4 : (c > 18'd25700) ? 3'd5 : (c > 18'd17400) ? 3'd6 : (c > 18'd12000) ? 3'd7 : 3'd0;
    endfunction
    function [19:0] n_of(input [2:0] rc);
        case (rc) 3'd1: n_of = 20'd4096; 3'd2: n_of = 20'd6272; 3'd3: n_of = 20'd6144; 3'd4: n_of = 20'd12544;
                  3'd5: n_of = 20'd12288; 3'd6: n_of = 20'd25088; 3'd7: n_of = 20'd24576; default: n_of = 20'd6144; endcase
    endfunction
    function [3:0] csf_of(input [2:0] rc);    // IEC 60958 channel status bits 27..24
        case (rc) 3'd1: csf_of = 4'b0011; 3'd2: csf_of = 4'b0000; 3'd3: csf_of = 4'b0010; 3'd4: csf_of = 4'b1000;
                  3'd5: csf_of = 4'b1010; 3'd6: csf_of = 4'b1100; 3'd7: csf_of = 4'b1110; default: csf_of = 4'b0001; endcase   // (0001: not indicated)
    endfunction
    wire [19:0] n_cur = n_of(rate);
    wire [7:0]  n128  = n_cur[14:7];      // N / 128 samples per CTS period (32 .. 196)

    // ---- CTS: pixel clocks per N / 128 samples ----
    reg [19:0] cts_cnt = 20'd0;
    reg [7:0]  cts_ev = 8'd0;
    reg        acr_pend = 1'b0;

    // ---- packets ----
    localparam [9:0] DI0 = 10'd654;      // the first packet's first pixel
    wire       in_di  = hdmi_en && x >= DI0 && x < DI0 + 10'd128;
    wire [9:0] dx     = x - DI0;
    wire [4:0] pix    = dx[4:0];
    wire       decide = hdmi_en && (x == DI0 - 10'd1 || x == DI0 + 10'd31 || x == DI0 + 10'd63 || x == DI0 + 10'd95);
    reg  [23:0] hdr = 24'd0;
    reg  [55:0] sp0 = 56'd0, sp1 = 56'd0, sp2 = 56'd0, sp3 = 56'd0;
    reg  [7:0]  par4 = 8'd0, par0 = 8'd0, par1 = 8'd0, par2 = 8'd0, par3 = 8'd0;
    reg         aif_pend = 1'b0, avi_pend = 1'b0;
    reg  [7:0]  fc = 8'd0;                // IEC 60958 frame (0..191) of the next sample
    function [7:0] ecc1(input [7:0] e, input bt); ecc1 = (e >> 1) ^ ((e[0] ^ bt) ? 8'b10000011 : 8'd0); endfunction
    function [7:0] ecc2(input [7:0] e, input b0, input b1); ecc2 = ecc1(ecc1(e, b0), b1); endfunction
    // channel status (consumer, linear PCM, copyright not asserted, category general, channel 1 / 2, the rate, 24-bit words)
    function cs_bit(input [7:0] i, input right, input [3:0] f);
        reg [39:0] v;
        begin
            v = {4'b0000, 4'b1011, 2'b00, 2'b00, f, right ? 4'd2 : 4'd1, 4'd0, 8'd0, 2'b00, 3'b000, 1'b1, 1'b0, 1'b0};
            cs_bit = (i < 8'd40) ? v[i[5:0]] : 1'b0;
        end
    endfunction
    // a sample subpacket: {P_R, C_R, U_R, V_R, P_L, C_L, U_L, V_L, right, left}
    function [55:0] smp(input [47:0] s, input [7:0] i, input [3:0] f);
        reg cl, cr;
        begin
            cl = cs_bit(i, 1'b0, f); cr = cs_bit(i, 1'b1, f);
            smp = {^{cr, s[23:0]}, cr, 1'b0, 1'b0, ^{cl, s[47:24]}, cl, 1'b0, 1'b0, s[23:0], s[47:24]};
        end
    endfunction
    function [7:0] fc_add(input [7:0] a, input [2:0] k); reg [8:0] s; begin s = a + k; fc_add = (s >= 9'd192) ? s - 9'd192 : s[7:0]; end endfunction
    // InfoFrames (constant): AVI version 2, length 13: RGB, underscanned (S = 10: show the whole picture, no overscan), 4:3,
    // IT content (ITC = 1, content type 0 "graphics": a TV should show it as a computer picture, unscaled), full range, video
    // format 1 (an LG TV cut the top and bottom rows with S = 00, ITC = 0); Audio version 1, length 10: 2 channels,
    // the rest from the stream. PB0 is the checksum (all header and payload bytes sum to 0).
    localparam [7:0] AVI_PB1 = 8'h02, AVI_PB2 = 8'h18, AVI_PB3 = 8'h88, AVI_PB4 = 8'h01;
    localparam [7:0] AVI_CK  = 8'h00 - (8'h82 + 8'h02 + 8'h0D + AVI_PB1 + AVI_PB2 + AVI_PB3 + AVI_PB4);
    localparam [7:0] AIF_PB1 = 8'h01;
    localparam [7:0] AIF_CK  = 8'h00 - (8'h84 + 8'h01 + 8'h0A + AIF_PB1);

    wire [47:0] f0 = fifo[rp], f1 = fifo[rp + 3'd1], f2 = fifo[rp + 3'd2], f3 = fifo[rp + 3'd3];
    wire [2:0]  ns = (fill >= 4'd4) ? 3'd4 : fill[2:0];      // samples in the next audio packet
    wire [3:0]  csf = csf_of(rate);
    wire        take = decide && !(acr_pend && aud_en) && ns != 3'd0;     // an audio packet now (it reads the FIFO; with !aud_en the samples are dropped)
    wire        wr   = a_ev && (fill != 4'd8 || take);
    wire [2:0]  rate_m = classify(rm_cnt);
    reg  [2:0]  rate_c = 3'd0;            // the last window's class: a new rate needs two windows that agree (board run)
    wire        rate_chg = a_ev && rm_ev == 7'd127 && rm_cnt != 18'h3FFFF && rate_m != rate && rate_m == rate_c;

    always @(posedge clk) begin
        // FIFO
        if (wr) begin fifo[wp] <= aud; wp <= wp + 3'd1; end
        if (a_ev && !wr && hdmi_en && aud_en) n_ovf <= n_ovf + 16'd1;   // (DVI / no audio: nothing drains it, by design)
        if (take) rp <= rp + ns;
        fill <= fill + {3'd0, wr} - (take ? {1'b0, ns} : 4'd0);

        // rate meter
        if (a_ev) rm_ev <= rm_ev + 7'd1;
        if (rm_cnt == 18'h3FFFF) begin rate <= 3'd0; rm_cnt <= 18'd0; rm_ev <= 7'd0; end
        else if (a_ev && rm_ev == 7'd127) begin
            rate_c <= rate_m;
            if (rate_m == rate_c) rate <= rate_m;
            rm_cnt <= 18'd0;
        end else rm_cnt <= rm_cnt + 18'd1;

        // once a frame (at the start of vertical blanking): the two InfoFrames
        if (x == 10'd0 && y == 10'd480) begin aif_pend <= 1'b1; avi_pend <= 1'b1; end

        // the next packet (decided in the pixel before it starts; the pixel being sent now uses only the ECC bits)
        if (decide) begin
            if (acr_pend && aud_en) begin
                acr_pend <= 1'b0;
                hdr <= 24'h000001;
                sp0 <= {n_cur[7:0], n_cur[15:8], 4'd0, n_cur[19:16], cts[7:0], cts[15:8], 4'd0, cts[19:16], 8'd0};
                sp1 <= {n_cur[7:0], n_cur[15:8], 4'd0, n_cur[19:16], cts[7:0], cts[15:8], 4'd0, cts[19:16], 8'd0};
                sp2 <= {n_cur[7:0], n_cur[15:8], 4'd0, n_cur[19:16], cts[7:0], cts[15:8], 4'd0, cts[19:16], 8'd0};
                sp3 <= {n_cur[7:0], n_cur[15:8], 4'd0, n_cur[19:16], cts[7:0], cts[15:8], 4'd0, cts[19:16], 8'd0};
            end else if (ns != 3'd0 && aud_en) begin
                // HB0 2; HB1 {000, layout 0, sample present 3..0}; HB2 {B 3..0, flat 3..0}
                hdr <= {(ns > 3'd3 && fc_add(fc, 3'd3) == 8'd0) ? 1'b1 : 1'b0, (ns > 3'd2 && fc_add(fc, 3'd2) == 8'd0) ? 1'b1 : 1'b0,
                        (ns > 3'd1 && fc_add(fc, 3'd1) == 8'd0) ? 1'b1 : 1'b0, (fc == 8'd0) ? 1'b1 : 1'b0, 4'b0000,
                        4'b0000, ns > 3'd3, ns > 3'd2, ns > 3'd1, 1'b1, 8'h02};
                sp0 <= smp(f0, fc, csf);
                sp1 <= (ns > 3'd1) ? smp(f1, fc_add(fc, 3'd1), csf) : 56'd0;
                sp2 <= (ns > 3'd2) ? smp(f2, fc_add(fc, 3'd2), csf) : 56'd0;
                sp3 <= (ns > 3'd3) ? smp(f3, fc_add(fc, 3'd3), csf) : 56'd0;
                fc <= fc_add(fc, ns);
            end else if (aif_pend) begin
                aif_pend <= 1'b0;
                hdr <= {8'h0A, 8'h01, 8'h84};
                sp0 <= {8'h00, 8'h00, 8'h00, 8'h00, 8'h00, AIF_PB1, AIF_CK};
                sp1 <= 56'd0; sp2 <= 56'd0; sp3 <= 56'd0;
            end else if (avi_pend) begin
                avi_pend <= 1'b0;
                hdr <= {8'h0D, 8'h02, 8'h82};
                sp0 <= {8'h00, 8'h00, AVI_PB4, AVI_PB3, AVI_PB2, AVI_PB1, AVI_CK};
                sp1 <= 56'd0; sp2 <= 56'd0; sp3 <= 56'd0;
            end else begin
                hdr <= 24'd0; sp0 <= 56'd0; sp1 <= 56'd0; sp2 <= 56'd0; sp3 <= 56'd0;
            end
        end

        // CTS (after the packet choice, so a new CTS in the same pixel stays pending; counting starts afresh when the rate changes)
        if (rate_chg) begin cts_cnt <= 20'd0; cts_ev <= 8'd0; end
        else if (a_ev && cts_ev + 8'd1 >= n128) begin
            cts <= cts_cnt + 20'd1; cts_cnt <= 20'd0; cts_ev <= 8'd0; if (rate != 3'd0) acr_pend <= 1'b1;
        end else begin
            cts_cnt <= cts_cnt + 20'd1;
            if (a_ev) cts_ev <= cts_ev + 8'd1;
        end

        // ECC, as the bits go out: the header's 24 bits one a pixel, each subpacket's 56 bits two a pixel
        if (in_di && pix != 5'd31) begin
            if (pix < 5'd24) par4 <= ecc1(par4, hdr[pix]);
            if (pix < 5'd28) begin
                par0 <= ecc2(par0, sp0[{pix, 1'b0}], sp0[{pix, 1'b1}]);
                par1 <= ecc2(par1, sp1[{pix, 1'b0}], sp1[{pix, 1'b1}]);
                par2 <= ecc2(par2, sp2[{pix, 1'b0}], sp2[{pix, 1'b1}]);
                par3 <= ecc2(par3, sp3[{pix, 1'b0}], sp3[{pix, 1'b1}]);
            end
        end else begin par4 <= 8'd0; par0 <= 8'd0; par1 <= 8'd0; par2 <= 8'd0; par3 <= 8'd0; end
    end

    // the bits of this pixel: data, then the ECC bytes
    wire [31:0] b4 = {par4, hdr};
    wire [63:0] b0 = {par0, sp0}, b1 = {par1, sp1}, b2 = {par2, sp2}, b3 = {par3, sp3};
    wire [5:0]  pe = {pix, 1'b0}, po = {pix, 1'b1};

    // ---- periods, then the characters ----
    wire nl     = (y < 10'd479) || (y == 10'd524);              // an active line follows
    wire di_pre = hdmi_en && x >= 10'd644 && x < 10'd652;
    wire di_gb  = hdmi_en && ((x >= 10'd652 && x < 10'd654) || (x >= 10'd782 && x < 10'd784));
    wire v_pre  = hdmi_en && nl && x >= 10'd790 && x < 10'd798;
    wire v_gb   = hdmi_en && nl && x >= 10'd798;
    reg  [2:0] mode = 3'd0;
    reg  [23:0] vd = 24'd0;
    reg  [1:0] c0 = 2'b00, c1 = 2'b00, c2 = 2'b00;
    reg  [3:0] t0 = 4'd0, t1 = 4'd0, t2 = 4'd0;
    always @(posedge clk) begin
        mode <= di_gb ? 3'd4 : in_di ? 3'd3 : v_gb ? 3'd2 : de ? 3'd1 : 3'd0;
        vd <= {r, g, b};
        c0 <= {vs, hs}; c1 <= {1'b0, v_pre || di_pre}; c2 <= {1'b0, di_pre};
        t0 <= di_gb ? {2'b11, vs, hs} : {x != DI0, b4[pix], vs, hs};   // bit 3: 0 in the island's first pixel only
        t1 <= {b3[pe], b2[pe], b1[pe], b0[pe]};
        t2 <= {b3[po], b2[po], b1[po], b0[po]};
    end
    hdmi_ch #(.CH(0)) e0 (.clk(clk), .mode(mode), .d(vd[7:0]),   .c(c0), .t(t0), .q(q0));
    hdmi_ch #(.CH(1)) e1 (.clk(clk), .mode(mode), .d(vd[15:8]),  .c(c1), .t(t1), .q(q1));
    hdmi_ch #(.CH(2)) e2 (.clk(clk), .mode(mode), .d(vd[23:16]), .c(c2), .t(t2), .q(q2));
endmodule

// ---------------- serialisers and output buffers (as dvi_out) ----------------
module tmds_serial (
    input  wire       clk_pix,
    input  wire       clk_5x,
    input  wire       rst,
    input  wire [9:0] q0, input wire [9:0] q1, input wire [9:0] q2,
    output wire       tmds_clk_p, output wire tmds_clk_n,
    output wire [2:0] tmds_d_p,   output wire [2:0] tmds_d_n
);
    wire [9:0] qc = 10'b0000011111;
`ifdef SIM_DVI
    assign tmds_clk_p = 1'b0; assign tmds_clk_n = 1'b1; assign tmds_d_p = 3'b000; assign tmds_d_n = 3'b111;
`else
    wire [3:0] ser;
    OSER10 s0 (.Q(ser[0]), .D0(q0[0]), .D1(q0[1]), .D2(q0[2]), .D3(q0[3]), .D4(q0[4]), .D5(q0[5]), .D6(q0[6]), .D7(q0[7]),
               .D8(q0[8]), .D9(q0[9]), .PCLK(clk_pix), .FCLK(clk_5x), .RESET(rst));
    OSER10 s1 (.Q(ser[1]), .D0(q1[0]), .D1(q1[1]), .D2(q1[2]), .D3(q1[3]), .D4(q1[4]), .D5(q1[5]), .D6(q1[6]), .D7(q1[7]),
               .D8(q1[8]), .D9(q1[9]), .PCLK(clk_pix), .FCLK(clk_5x), .RESET(rst));
    OSER10 s2 (.Q(ser[2]), .D0(q2[0]), .D1(q2[1]), .D2(q2[2]), .D3(q2[3]), .D4(q2[4]), .D5(q2[5]), .D6(q2[6]), .D7(q2[7]),
               .D8(q2[8]), .D9(q2[9]), .PCLK(clk_pix), .FCLK(clk_5x), .RESET(rst));
    OSER10 sc (.Q(ser[3]), .D0(qc[0]), .D1(qc[1]), .D2(qc[2]), .D3(qc[3]), .D4(qc[4]), .D5(qc[5]), .D6(qc[6]), .D7(qc[7]),
               .D8(qc[8]), .D9(qc[9]), .PCLK(clk_pix), .FCLK(clk_5x), .RESET(rst));
    ELVDS_OBUF ob0 (.I(ser[0]), .O(tmds_d_p[0]), .OB(tmds_d_n[0]));
    ELVDS_OBUF ob1 (.I(ser[1]), .O(tmds_d_p[1]), .OB(tmds_d_n[1]));
    ELVDS_OBUF ob2 (.I(ser[2]), .O(tmds_d_p[2]), .OB(tmds_d_n[2]));
    ELVDS_OBUF obc (.I(ser[3]), .O(tmds_clk_p), .OB(tmds_clk_n));
`endif
endmodule
