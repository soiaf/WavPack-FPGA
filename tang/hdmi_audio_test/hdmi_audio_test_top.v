// SPDX-License-Identifier: BSD-3-Clause
// hdmi_audio_test_top.v -- Tang Console 138K: HDMI audio test. A tone goes over HDMI (bl616_link/hdmi_tx.v: data
// islands with audio sample, clock regeneration and InfoFrame packets) and, the same samples, to the Pmod DAC on both PMOD
// connectors, as the player does. The screen shows the rate sent and what hdmi_tx measures (rate, N, CTS). No BL616 involved.
// BSD, like common/.
//   S0: rate x1 / x2 / x4 (44.1 / 88.2 / 176.4 kHz, or 48 / 96 / 192 kHz)      S1: the 44.1 or the 48 kHz family
//   S1 held 1 s: HDMI with audio -> HDMI without audio packets (InfoFrames only) -> DVI -> ... (shows whether picture or audio
//   glitches come with the data islands, the audio packets, or neither)
//   S0 held 1 s: the Pmod outputs on / off (rules out the DAC wiring's MCLK, at up to 24.6 MHz,
//   next to the 25 MHz pixel clock, as a cause of picture glitches). The screen also counts PLL lock drops and rate changes.
// The audio clocks are the player's (pll_aud45 / pll_aud49 and the glitch-free switch); the I2S runs on a clock enable every 4th,
// 2nd or every audio clock (1024 / 512 / 256 audio clocks a frame), MCLK = audio clock / 2.
module hdmi_audio_test_top (
    input  wire       sys_clk,              // 50 MHz (V22)
    input  wire       key0,                 // S0 (polarity learnt at power-up)
    input  wire       key1,                 // S1
    output wire       tmds_clk_p, output wire tmds_clk_n,
    output wire [2:0] tmds_d_p,   output wire [2:0] tmds_d_n,
    output wire       i2s_mclk, output wire i2s_lrck, output wire i2s_bck, output wire i2s_din,       // PMOD0, layout A
    output wire       i2s1_mclk, output wire i2s1_lrck, output wire i2s1_bck, output wire i2s1_din    // PMOD1, layout A
);
    // ---------------- clocks ----------------
    // 125 MHz serial clock from the PLL; the 25 MHz pixel clock divided from it by CLKDIV (version 6), as Gowin's own
    // DVI / HDMI designs do, so the OSER10s' PCLK and FCLK have a fixed relation. (From two PLL outputs on different clock
    // networks, their skew would depend on each build's placement, with picture and audio errors that come and go with the build.)
    wire clk_5x, clk_pix, lock_v;
    pll_link #(.MDIV(20), .ODIV0(8)) u_pll_v (.clkin(sys_clk), .clkout0(clk_5x), .clkout1(), .lock(lock_v));          // 125 MHz
    CLKDIV u_clkdiv (.HCLKIN(clk_5x), .RESETN(lock_v), .CALIB(1'b0), .CLKOUT(clk_pix));
    defparam u_clkdiv.DIV_MODE = "5";
    wire clk_a45, clk_a49, lk45, lk49, clk_aud;
    pll_aud45 u_pll_a45 (.clkin(sys_clk), .clkout0(clk_a45), .lock(lk45));
    pll_aud49 u_pll_a49 (.clkin(sys_clk), .clkout0(clk_a49), .lock(lk49));
    reg fam = 1'b0;                         // 0: 44.1 kHz family, 1: 48 kHz family (board clock)
    clk_mux_gf u_aud_mux (.clk0(clk_a45), .clk1(clk_a49), .sel(fam), .clk_out(clk_aud));

    // ---------------- keys (board clock): idle level learnt 50 ms after configuration, 20 ms debounce ----------------
    reg  [1:0]  k0_s = 2'b00, k1_s = 2'b00;
    reg  [21:0] learn = 22'd0;
    reg         ready = 1'b0, idle0 = 1'b1, idle1 = 1'b1, p0 = 1'b0, p1 = 1'b0;
    reg  [19:0] d0 = 20'd0, d1 = 20'd0;
    reg  [1:0]  mult = 2'd0;                // 0 x1, 1 x2, 2 x4
    reg         dac_on = 1'b1;
    reg  [1:0]  hmode = 2'd0;               // 0 HDMI + audio, 1 HDMI without audio packets, 2 DVI
    reg  [25:0] hold1 = 26'd0;
    reg  [25:0] hold = 26'd0;               // S0 held: 1 s = 50,000,000 clocks
    always @(posedge sys_clk) begin
        k0_s <= {k0_s[0], key0}; k1_s <= {k1_s[0], key1};
        if (!ready) begin
            learn <= learn + 22'd1;
            if (learn == 22'd2_500_000) begin ready <= 1'b1; idle0 <= k0_s[1]; idle1 <= k1_s[1]; end
        end else begin
            if ((k0_s[1] != idle0) == p0) d0 <= 20'd0;
            else if (d0 == 20'd1_000_000) begin
                d0 <= 20'd0; p0 <= ~p0;
                if (p0 && hold < 26'd50_000_000) mult <= (mult == 2'd2) ? 2'd0 : mult + 2'd1;   // released after a short press
            end else d0 <= d0 + 20'd1;
            if (!p0) hold <= 26'd0;
            else if (hold != 26'h3FFFFFF) begin hold <= hold + 26'd1; if (hold == 26'd50_000_000) dac_on <= ~dac_on; end
            if ((k1_s[1] != idle1) == p1) d1 <= 20'd0;
            else if (d1 == 20'd1_000_000) begin
                d1 <= 20'd0; p1 <= ~p1;
                if (p1 && hold1 < 26'd50_000_000) fam <= ~fam;      // released after a short press
            end else d1 <= d1 + 20'd1;
            if (!p1) hold1 <= 26'd0;
            else if (hold1 != 26'h3FFFFFF) begin hold1 <= hold1 + 26'd1; if (hold1 == 26'd50_000_000) hmode <= (hmode == 2'd2) ? 2'd0 : hmode + 2'd1; end
        end
    end

    // ---------------- the tone and its I2S (audio clock) ----------------
    // reset once both audio PLLs have locked (held for 1.3 ms): later lock drops are only counted (as in the player;
    // resetting the tone on every drop breaks it up)
    reg  [1:0]  la_m = 2'b00;
    reg  [16:0] la_n = 17'd0;
    always @(posedge sys_clk) begin la_m <= {la_m[0], lk45 & lk49}; if (!la_n[16]) la_n <= la_m[1] ? la_n + 17'd1 : 17'd0; end
    wire       lock_a = la_n[16];
    reg  [3:0] ar = 4'd0;
    always @(posedge clk_aud or negedge lock_a) if (!lock_a) ar <= 4'd0; else if (!ar[3]) ar <= ar + 4'd1;
    // lock drops after the first lock (board clock), 4 bits each, saturating
    reg [1:0] dl45 = 2'b00, dl49 = 2'b00, dlv = 2'b00;
    reg [3:0] n45 = 4'd0, n49 = 4'd0, nv = 4'd0;
    always @(posedge sys_clk) begin
        dl45 <= {dl45[0], lk45}; dl49 <= {dl49[0], lk49}; dlv <= {dlv[0], lock_v};
        if (dl45 == 2'b10 && n45 != 4'hF) n45 <= n45 + 4'd1;
        if (dl49 == 2'b10 && n49 != 4'hF) n49 <= n49 + 4'd1;
        if (dlv == 2'b10 && nv != 4'hF) nv <= nv + 4'd1;
    end
    wire       arst_n = ar[3];
    (* ASYNC_REG = "TRUE" *) reg [1:0] m_s1 = 2'd0, m_s2 = 2'd0;
    always @(posedge clk_aud) begin m_s1 <= mult; m_s2 <= m_s1; end
    reg  [1:0] dc = 2'd0;
    reg        ce = 1'b0;
    always @(posedge clk_aud) begin
        dc <= dc + 2'd1;
        ce <= (m_s2 == 2'd2) ? 1'b1 : (m_s2 == 2'd1) ? dc[0] : (dc == 2'd3);
    end
    wire        req, bck, lrck, din;
    wire [31:0] l1, r1, l2, r2, l4, r4;     // one generator per rate (the pitch stays 440 Hz in the 44.1 kHz family)
    tone_gen #(.FS(44100))  u_t1 (.clk(clk_aud), .rst_n(arst_n), .sample_req(req && m_s2 == 2'd0), .mode(3'd4), .left(l1), .right(r1));
    tone_gen #(.FS(88200))  u_t2 (.clk(clk_aud), .rst_n(arst_n), .sample_req(req && m_s2 == 2'd1), .mode(3'd4), .left(l2), .right(r2));
    tone_gen #(.FS(176400)) u_t4 (.clk(clk_aud), .rst_n(arst_n), .sample_req(req && m_s2 == 2'd2), .mode(3'd4), .left(l4), .right(r4));
    wire [31:0] tl = (m_s2 == 2'd2) ? l4 : (m_s2 == 2'd1) ? l2 : l1;
    wire [31:0] tr = (m_s2 == 2'd2) ? r4 : (m_s2 == 2'd1) ? r2 : r1;
    i2s_tx_ce u_i2s (.clk(clk_aud), .rst_n(arst_n), .ce(ce), .left(tl), .right(tr), .sample_req(req), .bck(bck), .lrck(lrck), .sdata(din));
    reg mclk_q = 1'b0;
    always @(posedge clk_aud) mclk_q <= ~mclk_q;
    (* ASYNC_REG = "TRUE" *) reg [1:0] on_s = 2'b11;
    always @(posedge clk_aud) on_s <= {on_s[0], dac_on};
    reg o_m = 1'b0, o_l = 1'b0, o_b = 1'b0, o_d = 1'b0;     // registered outputs, all 0 when off
    always @(posedge clk_aud) begin o_m <= mclk_q & on_s[1]; o_l <= lrck & on_s[1]; o_b <= bck & on_s[1]; o_d <= din & on_s[1]; end
    assign i2s_mclk = o_m;  assign i2s_lrck = o_l;  assign i2s_bck = o_b;  assign i2s_din = o_d;
    assign i2s1_mclk = o_m; assign i2s1_lrck = o_l; assign i2s1_bck = o_b; assign i2s1_din = o_d;
    wire [47:0] lr;
    wire        lr_tgl;
    i2s_rx u_rx (.clk(clk_aud), .bck(bck), .lrck(lrck), .din(din), .lr(lr), .tgl(lr_tgl));

    // ---------------- the screen and HDMI (pixel clock) ----------------
    reg [7:0] vr = 8'd0;
    always @(posedge clk_pix or negedge lock_v) if (!lock_v) vr <= 8'd0; else if (!vr[7]) vr <= vr + 8'd1;
    wire [9:0] x, y;
    wire       de, hs, vs;
    dvi_timing u_tim (.clk(clk_pix), .x(x), .y(y), .de(de), .hs(hs), .vs(vs));
    wire [2:0]  m_rate;
    wire [19:0] m_cts;
    wire [15:0] m_ovf;
    wire        trow, tpix;
    reg  [2:0]  rate_d = 3'd0;
    reg  [7:0]  n_rate = 8'd0;              // rate changes hdmi_tx measured
    always @(posedge clk_pix) begin rate_d <= m_rate; if (rate_d != m_rate) n_rate <= n_rate + 8'd1; end
    ha_screen u_scr (.clk_pix(clk_pix), .x(x), .y(y), .fam(fam), .mult(mult), .m_rate(m_rate), .m_cts(m_cts), .m_ovf(m_ovf),
                     .diag({n45, n49, nv, 2'd0, hmode}), .n_rate(n_rate), .dac_on(dac_on), .txt_row(trow), .txt_pix(tpix));
    // ha_screen's pixel is 3 clocks after x / y: delay the rest to match
    reg [9:0] x1 = 0, x2 = 0, x3 = 0, y1 = 0, y2 = 0, y3 = 0;
    reg [2:0] de_d = 0, hs_d = 3'b111, vs_d = 3'b111;
    always @(posedge clk_pix) begin
        x1 <= x; x2 <= x1; x3 <= x2; y1 <= y; y2 <= y1; y3 <= y2;
        de_d <= {de_d[1:0], de}; hs_d <= {hs_d[1:0], hs}; vs_d <= {vs_d[1:0], vs};
    end
    wire [7:0] cr = tpix ? 8'hF0 : 8'h10, cg = tpix ? 8'hF0 : 8'h10, cb = tpix ? 8'hF0 : 8'hA0;   // white on blue
    wire [9:0] q0, q1, q2;
    (* ASYNC_REG = "TRUE" *) reg [1:0] hm1 = 2'd0, hm2 = 2'd0;
    reg [1:0] hm = 2'd0;                    // changed in vertical blanking only
    always @(posedge clk_pix) begin hm1 <= hmode; hm2 <= hm1; if (y == 10'd500) hm <= hm2; end
    hdmi_tx u_hdmi (.clk(clk_pix), .hdmi_en(hm != 2'd2), .aud_en(hm == 2'd0), .x(x3), .y(y3), .de(de_d[2]), .hs(hs_d[2]), .vs(vs_d[2]),
                    .r(trow ? cr : 8'h10), .g(trow ? cg : 8'h10), .b(trow ? cb : 8'h60), .aud(lr), .aud_tgl(lr_tgl),
                    .q0(q0), .q1(q1), .q2(q2), .rate(m_rate), .cts(m_cts), .n_ovf(m_ovf));
    tmds_serial u_ser (.clk_pix(clk_pix), .clk_5x(clk_5x), .rst(!vr[7]), .q0(q0), .q1(q1), .q2(q2),
                       .tmds_clk_p(tmds_clk_p), .tmds_clk_n(tmds_clk_n), .tmds_d_p(tmds_d_p), .tmds_d_n(tmds_d_n));
endmodule
