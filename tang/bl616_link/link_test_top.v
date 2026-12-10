// SPDX-License-Identifier: BSD-3-Clause
// link_test_top.v -- Tang Console 138K: FPGA side of the BL616 link test (standalone player investigation, test 2), with an
// HDMI text screen (test 1's display: the BL616 runs our firmware only when no PC is attached, so its output comes here).
// BSD, like common/.
//
// The BL616's UART1 (its GPIO28 TX -> FPGA V14, FPGA U15 -> its GPIO27 RX: the same pair Sipeed's debugger uses for COM8)
// at 2 Mbit/s carries text, shown on the screen as it arrives, and test commands:
//   0x11, code ('0'..'4' = 2 / 4 / 5 / 8 / 10 Mbit/s): both sides switch to that rate. Then
//     1. the BL616 sends 1,048,576 pattern bytes; the FPGA checks every byte (16-bit LFSR, 8 steps per byte, seed
//        0xACE1 ^ code << 8) and times them; its result line goes on the screen;
//     2. 2 ms later the FPGA sends 262,144 pattern bytes back (seed 0x1D2B ^ code), which the BL616 checks;
//     3. 2 ms after that the FPGA returns to 2 Mbit/s (the BL616 waits longer), and the BL616 prints its own results.
//   0x12: the FPGA's SPI probe of the microSD card from its side of the card's switch (sd_probe.v; test 3). The top two
//   screen lines show the card lines' levels as the FPGA sees them, and the last probe's answers.
//   If nothing arrives within 2 s of the switch (or a gap over 50 ms once bytes flow), the FPGA reports it and returns
//   to 2 Mbit/s without step 2.
// UART clock 120 MHz (bit times 60 / 30 / 24 / 15 / 12 clocks, exact); screen 640 x 480 at 60 Hz (25 MHz pixel clock).
module link_test_top #(
    parameter [31:0] N_FWD = 32'd1048576,  // pattern bytes BL616 -> FPGA (the BL616 firmware sends the same number)
    parameter [31:0] N_REV = 32'd262144    // pattern bytes FPGA -> BL616
) (
    input  wire       sys_clk,              // 50 MHz (V22)
    input  wire       uart_rx,              // from the BL616 (V14)
    output wire       uart_tx,              // to the BL616 (U15)
    output wire       tmds_clk_p, output wire tmds_clk_n,
    output wire [2:0] tmds_d_p,   output wire [2:0] tmds_d_n,
    inout  wire       sd_clk,               // the microSD card through its switch (sd_probe.v; test 3)
    inout  wire       sd_cmd,
    input  wire       sd_d0,
    input  wire       sd_d1,
    input  wire       sd_d2,
    inout  wire       sd_d3,
    input  wire       sd_det
);
    // ---------------- clocks ----------------
    wire clk, lock_u, clk_5x, clk_pix, lock_v;
    pll_link #(.MDIV(24), .ODIV0(10)) u_pll_u (.clkin(sys_clk), .clkout0(clk), .clkout1(), .lock(lock_u));       // 120 MHz
    pll_link #(.MDIV(20), .ODIV0(8), .ODIV1(40), .EN1("TRUE")) u_pll_v (.clkin(sys_clk), .clkout0(clk_5x), .clkout1(clk_pix),
                                                                  .lock(lock_v));                           // 125 / 25 MHz
    reg [3:0] rs = 4'd0;
    always @(posedge clk or negedge lock_u) if (!lock_u) rs <= 4'd0; else if (!rs[3]) rs <= rs + 4'd1;
    wire rst = !rs[3];

    // ---------------- screen ----------------
    wire [9:0] x, y;
    wire       de, hs, vs, pix;
    dvi_timing u_tim (.clk(clk_pix), .x(x), .y(y), .de(de), .hs(hs), .vs(vs));
    reg  [2:0] de_d = 3'd0, hs_d = 3'b111, vs_d = 3'b111;
    always @(posedge clk_pix) begin de_d <= {de_d[1:0], de}; hs_d <= {hs_d[1:0], hs}; vs_d <= {vs_d[1:0], vs}; end
    wire [7:0] tc;
    wire       tv, tr;
    text_term u_term (.clk_w(clk), .ch(tc), .ch_valid(tv), .ch_ready(tr), .clk_pix(clk_pix), .x(x), .y(y), .pix(pix));
    wire       st_row, st_pix;            // sd_probe's two status lines at the top: yellow on dark red
    wire [7:0] r = st_row ? (st_pix ? 8'hFF : 8'h60) : (pix ? 8'hF0 : 8'h00);
    wire [7:0] g = st_row ? (st_pix ? 8'hE0 : 8'h00) : (pix ? 8'hF0 : 8'h18);
    wire [7:0] b = st_row ? (st_pix ? 8'h40 : 8'h00) : (pix ? 8'hF0 : 8'h50);   // text: light grey on dark blue
    dvi_out u_dvi (.clk_pix(clk_pix), .clk_5x(clk_5x), .rst(!lock_v), .r(r), .g(g), .b(b), .de(de_d[2]), .hs(hs_d[2]),
                   .vs(vs_d[2]), .tmds_clk_p(tmds_clk_p), .tmds_clk_n(tmds_clk_n), .tmds_d_p(tmds_d_p), .tmds_d_n(tmds_d_n));

    // ---------------- UART at a run-time rate ----------------
    reg  [2:0] rc = 3'd0;                   // rate code 0..4
    reg  [7:0] div;
    reg  [3:0] mbps;
    always @(*) begin
        case (rc)
            3'd1: begin div = 8'd30; mbps = 4'd4; end
            3'd2: begin div = 8'd24; mbps = 4'd5; end
            3'd3: begin div = 8'd15; mbps = 4'd8; end
            3'd4: begin div = 8'd12; mbps = 4'd10; end
            default: begin div = 8'd60; mbps = 4'd2; end
        endcase
    end
    wire [7:0] rxd;
    wire       rxv, rxf;
    uart_rx_rt u_rx (.clk(clk), .rst(rst), .div(div), .rxd(uart_rx), .data(rxd), .valid(rxv), .ferr(rxf));
    reg  [7:0] txb = 8'd0;
    reg        txs = 1'b0;
    wire       txbusy;
    uart_tx_rt u_tx (.clk(clk), .rst(rst), .div(div), .data(txb), .send(txs), .busy(txbusy), .txd(uart_tx));

    function [15:0] lfsr8(input [15:0] s0);
        integer k; reg [15:0] s;
        begin s = s0; for (k = 0; k < 8; k = k + 1) s = s[0] ? ((s >> 1) ^ 16'hB400) : (s >> 1); lfsr8 = s; end
    endfunction

    // ---------------- text from the BL616 -> a small FIFO -> the screen ----------------
    reg [7:0] tf [0:15];
    reg [4:0] tf_w = 5'd0, tf_r = 5'd0;
    wire      tf_empty = (tf_w == tf_r);
    reg       text_in;                      // set below: a text byte this clock
    always @(posedge clk) if (text_in && (tf_w - tf_r) != 5'd16) begin tf[tf_w[3:0]] <= rxd; tf_w <= tf_w + 5'd1; end

    // ---------------- the FPGA's own lines (msg_rom.v) ----------------
    localparam [8:0] M_BANNER = 9'd0, M_FWD = 9'd74, M_NODATA = 9'd131, M_REV = 9'd174;   // tools/make_msgs.py
    reg  [8:0]  ma = 9'd0;
    wire [7:0]  md;
    msg_rom u_msg (.clk(clk), .addr(ma), .data(md));
    reg  [31:0] fv [0:4];                    // the fields
    reg         m_go = 1'b0;                 // start a message at m_start
    reg  [8:0]  m_start = 9'd0;
    localparam [2:0] MS_IDLE = 3'd0, MS_RD = 3'd1, MS_CH = 3'd2, MS_CONV = 3'd3, MS_DIG = 3'd4, MS_WAIT = 3'd5;
    reg  [2:0]  ms = MS_IDLE;
    reg  [7:0]  mch = 8'd0;
    reg         mval = 1'b0;
    reg  [31:0] bin;
    reg  [39:0] bcd;
    reg  [5:0]  bi;
    reg  [3:0]  dn;                          // digit being emitted (9 .. 0)
    reg         lead;
    wire        m_busy = (ms != MS_IDLE) || m_go;
    reg         tf_sel = 1'b0;               // 1: the screen is offered the BL616's text (FIFO), 0: the FPGA's own line
    function [3:0] digit(input [39:0] v, input [3:0] i);
        integer j; begin digit = 4'd0; for (j = 0; j < 10; j = j + 1) if (i == j) digit = v[4*j +: 4]; end
    endfunction
    always @(posedge clk) begin
        if (rst) begin ms <= MS_IDLE; mval <= 1'b0; end
        else case (ms)
            MS_IDLE: if (m_go) begin ma <= m_start; ms <= MS_WAIT; end
            MS_WAIT: ms <= MS_RD;                                    // ROM latency
            MS_RD: begin
                if (md == 8'h00) ms <= MS_IDLE;
                else if (md[7]) begin bin <= fv[md[2:0]]; bcd <= 40'd0; bi <= 6'd0; ms <= MS_CONV; end
                else begin mch <= md; mval <= 1'b1; ms <= MS_CH; end
            end
            MS_CH: if (tr && mval && !tf_sel) begin mval <= 1'b0; ma <= ma + 9'd1; ms <= MS_WAIT; end
            MS_CONV: begin                                           // double dabble, 32 steps
                if (bi == 6'd32) begin dn <= 4'd9; lead <= 1'b1; ms <= MS_DIG; end
                else begin
                    begin : dd
                        integer j; reg [39:0] t;
                        t = bcd;
                        for (j = 0; j < 10; j = j + 1) if (t[4*j +: 4] >= 4'd5) t[4*j +: 4] = t[4*j +: 4] + 4'd3;
                        bcd <= {t[38:0], bin[31]};
                    end
                    bin <= {bin[30:0], 1'b0}; bi <= bi + 6'd1;
                end
            end
            MS_DIG: begin
                if (!mval) begin
                    if (digit(bcd, dn) != 4'd0 || !lead || dn == 4'd0) begin
                        mch <= 8'h30 + digit(bcd, dn); mval <= 1'b1; lead <= 1'b0;
                    end else if (dn != 4'd0) dn <= dn - 4'd1;
                end else if (tr && !tf_sel) begin
                    mval <= 1'b0;
                    if (dn == 4'd0) begin ma <= ma + 9'd1; ms <= MS_WAIT; end else dn <= dn - 4'd1;
                end
            end
            default: ms <= MS_IDLE;
        endcase
    end
    // the screen's source: the FPGA's own line while one is being written, else the BL616's text
    always @(posedge clk) if (!tv || tr) tf_sel <= (ms == MS_IDLE && !m_go) && !tf_empty;
    assign tc = tf_sel ? tf[tf_r[3:0]] : mch;
    assign tv = tf_sel ? !tf_empty : mval;
    always @(posedge clk) if (tf_sel && tv && tr) tf_r <= tf_r + 5'd1;

    // ---------------- the test ----------------
    localparam [31:0] T_FIRST = 32'd240_000_000, T_GAP = 32'd6_000_000, T_2MS = 32'd240_000;   // 2 s, 50 ms, 2 ms
    localparam [2:0] T_TEXT = 3'd0, T_CODE = 3'd1, T_FWD = 3'd2, T_DIVIDE = 3'd3, T_PAUSE = 3'd4, T_REV = 3'd5, T_BACK = 3'd6;
    reg  [2:0]  ts = T_TEXT;
    reg  [31:0] now = 32'd0;
    always @(posedge clk) now <= now + 32'd1;
    reg  [31:0] cnt, errs, ferrs, t_first, t_last, t_wait, sent;
    reg  [15:0] lf;
    wire [15:0] lfn = lfsr8(lf);
    reg         banner_done = 1'b0;
    // kB/s = (cnt - 1) bytes over (t_last - t_first) clocks of 1/120 us: (cnt - 1) * 120000 / clocks, by restoring division
    reg  [47:0] dnum;
    reg  [31:0] dden, dq;
    reg  [48:0] drem;
    reg  [5:0]  dstep;
    always @(*) text_in = (ts == T_TEXT) && rxv && rxd != 8'h11 && rxd != 8'h12;
    wire sd_start = (ts == T_TEXT) && rxv && rxd == 8'h12;     // 0x12: the SD switch's SPI probe from the FPGA side
    sd_probe u_sd (.clk(clk), .rst(rst), .start(sd_start), .sd_clk(sd_clk), .sd_cmd(sd_cmd), .sd_d0(sd_d0), .sd_d1(sd_d1),
                   .sd_d2(sd_d2), .sd_d3(sd_d3), .sd_det(sd_det), .clk_pix(clk_pix), .x(x), .y(y), .st_row(st_row),
                   .st_pix(st_pix));
    always @(posedge clk) begin
        m_go <= 1'b0; txs <= 1'b0;
        if (rst) begin ts <= T_TEXT; rc <= 3'd0; banner_done <= 1'b0; end
        else begin
            if (!banner_done && !m_busy) begin m_start <= M_BANNER; m_go <= 1'b1; banner_done <= 1'b1; end
            case (ts)
                T_TEXT: if (rxv && rxd == 8'h11) ts <= T_CODE;
                T_CODE: if (rxv) begin
                    if (rxd >= 8'h30 && rxd <= 8'h34) begin
                        rc <= rxd[2:0]; ts <= T_FWD; cnt <= 32'd0; errs <= 32'd0; ferrs <= 32'd0; t_wait <= now;
                        lf <= 16'hACE1 ^ {5'd0, rxd[2:0], 8'd0};
                    end else ts <= T_TEXT;
                end
                T_FWD: begin
                    if (rxv) begin
                        if (rxd != lfn[7:0]) errs <= errs + 32'd1;
                        if (rxf) ferrs <= ferrs + 32'd1;
                        lf <= lfn; cnt <= cnt + 32'd1; t_last <= now; t_wait <= now;
                        if (cnt == 32'd0) t_first <= now;
                        if (cnt == N_FWD - 32'd1) begin ts <= T_DIVIDE; dstep <= 6'd0; end
                    end else if ((cnt == 32'd0 && now - t_wait > T_FIRST) || (cnt != 32'd0 && now - t_wait > T_GAP)) begin
                        ts <= T_DIVIDE; dstep <= 6'd0;
                    end
                    dnum <= (cnt + (rxv ? 32'd1 : 32'd0) - 32'd1) * 48'd120000;
                end
                T_DIVIDE: begin
                    if (dstep == 6'd0) begin
                        dden <= (t_last - t_first == 32'd0) ? 32'd1 : t_last - t_first; drem <= 49'd0; dq <= 32'd0;
                        dstep <= 6'd1;
                    end else if (dstep <= 6'd48) begin
                        begin : dv
                            reg [48:0] t;
                            t = {drem[47:0], dnum[47]};
                            if (t >= {17'd0, dden}) begin drem <= t - {17'd0, dden}; dq <= {dq[30:0], 1'b1}; end
                            else begin drem <= t; dq <= {dq[30:0], 1'b0}; end
                        end
                        dnum <= {dnum[46:0], 1'b0}; dstep <= dstep + 6'd1;
                    end else if (!m_busy) begin
                        fv[0] <= {28'd0, mbps}; fv[1] <= cnt; fv[2] <= errs; fv[3] <= ferrs; fv[4] <= dq;
                        m_start <= (cnt == 32'd0) ? M_NODATA : M_FWD; m_go <= 1'b1;
                        t_wait <= now;
                        ts <= (cnt == 32'd0) ? T_BACK : T_PAUSE;
                        lf <= 16'h1D2B ^ {13'd0, rc};
                        sent <= 32'd0;
                    end
                end
                T_PAUSE: if (now - t_wait > T_2MS) ts <= T_REV;
                T_REV: if (!txbusy && !txs) begin
                    if (sent == N_REV) begin
                        if (!m_busy) begin m_start <= M_REV; m_go <= 1'b1; t_wait <= now; ts <= T_BACK; end
                    end else begin txb <= lfn[7:0]; lf <= lfn; txs <= 1'b1; sent <= sent + 32'd1; end
                end
                T_BACK: if (now - t_wait > T_2MS) begin rc <= 3'd0; ts <= T_TEXT; end
                default: ts <= T_TEXT;
            endcase
        end
    end
endmodule
