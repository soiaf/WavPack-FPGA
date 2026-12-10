// SPDX-License-Identifier: BSD-3-Clause
// sd_link_top.v -- Tang Console 138K: the microSD card read by the FPGA and served to the BL616 (standalone player, test 3b).
// BSD, like common/.
//
// Test 3 showed that on this board the card stays on the FPGA's side of its switch whatever the BL616 does, so the FPGA
// reads it (sd_spi.v, SPI mode) and the BL616 asks for sectors over UART1 (BL616 GPIO28 -> FPGA V14, FPGA U15 -> GPIO27),
// here at 10 Mbit/s both ways (bit time 12 clocks at 120 MHz). The HDMI text screen shows the BL616's text, as in the link test.
//
// BL616 -> FPGA: printable text and '\n' go to the screen. 0x13 starts a 10-byte command: 0x13, op, lba (4 bytes, little
// endian), count (4 bytes, little endian):
//   'I'  initialise the card.                Answer: A5 'I' status ocr[4] hc r1                         (9 bytes)
//   'R'  read count sectors from lba, to the BL616.
//        Answer: A5 'R', count * 512 data bytes (zeros after an error), status, crc[4]                   (count * 512 + 7)
//   'T'  read count sectors from lba inside the FPGA only (speed): CRC-32 and time.  't' = the same, CRC continued.
//        Answer: A5 'T' status crc[4] clocks[4] bytes[4]                                                 (15 bytes)
// crc: CRC-32 (zlib / binascii.crc32 value) of the data bytes; clocks: 120 MHz clocks from the command to the last byte.
// status: sd_spi.v's (0 ok). Multi-byte fields little endian.
module sd_link_top (
    input  wire       sys_clk,              // 50 MHz (V22)
    input  wire       uart_rx,              // from the BL616 (V14)
    output wire       uart_tx,              // to the BL616 (U15)
    output wire       tmds_clk_p, output wire tmds_clk_n,
    output wire [2:0] tmds_d_p,   output wire [2:0] tmds_d_n,
    output wire       sd_clk,               // SPI SCK
    output wire       sd_cmd,               // SPI MOSI
    input  wire       sd_d0,                // SPI MISO
    output wire       sd_d3                 // SPI CS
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
    wire [7:0] r = pix ? 8'hF0 : 8'h00, g = pix ? 8'hF0 : 8'h30, b = pix ? 8'hF0 : 8'h20;   // light grey on dark green
    dvi_out u_dvi (.clk_pix(clk_pix), .clk_5x(clk_5x), .rst(!lock_v), .r(r), .g(g), .b(b), .de(de_d[2]), .hs(hs_d[2]),
                   .vs(vs_d[2]), .tmds_clk_p(tmds_clk_p), .tmds_clk_n(tmds_clk_n), .tmds_d_p(tmds_d_p), .tmds_d_n(tmds_d_n));

    // ---------------- UART, 10 Mbit/s ----------------
    wire [7:0] rxd;
    wire       rxv, rxf;
    uart_rx_rt u_rx (.clk(clk), .rst(rst), .div(8'd12), .rxd(uart_rx), .data(rxd), .valid(rxv), .ferr(rxf));
    reg  [7:0] txb = 8'd0;
    reg        txs = 1'b0;
    wire       txbusy;
    uart_tx_rt u_tx (.clk(clk), .rst(rst), .div(8'd12), .data(txb), .send(txs), .busy(txbusy), .txd(uart_tx));
    wire       tx_free = !txbusy && !txs;

    // ---------------- text: a banner, then the BL616's text, to the screen ----------------
    localparam integer BN = 65;
    localparam [8*BN-1:0] BANNER = "FPGA: SD card reader (SPI) for the BL616, UART 10 Mbit/s. Ready.\n";
    reg  [6:0] bi = 7'd0;
    wire       banner_on = (bi != BN[6:0]);
    reg  [7:0] tf [0:31];
    reg  [5:0] tf_w = 6'd0, tf_r = 6'd0;
    wire       tf_empty = (tf_w == tf_r);
    reg  [3:0] cn = 4'd0;                   // command bytes still to come (0: text)
    wire       text_in = rxv && cn == 4'd0 && rxd != 8'h13 && ((rxd >= 8'h20 && rxd < 8'h7F) || rxd == 8'h0A);
    always @(posedge clk) if (text_in && (tf_w - tf_r) != 6'd32) begin tf[tf_w[4:0]] <= rxd; tf_w <= tf_w + 6'd1; end
    assign tc = banner_on ? BANNER[8 * (BN - 1 - bi) +: 8] : tf[tf_r[4:0]];
    assign tv = rst ? 1'b0 : banner_on ? 1'b1 : !tf_empty;
    always @(posedge clk) begin
        if (rst) bi <= 7'd0;
        else if (tv && tr) begin if (banner_on) bi <= bi + 7'd1; else tf_r <= tf_r + 6'd1; end
    end

    // ---------------- commands ----------------
    reg  [71:0] cbuf = 72'd0;               // op, lba, count as received (the first byte at the top)
    reg         cmd_ok = 1'b0;              // one clock: a whole command is in
    always @(posedge clk) begin
        cmd_ok <= 1'b0;
        if (rst) cn <= 4'd0;
        else if (rxv) begin
            if (cn == 4'd0) begin if (rxd == 8'h13) cn <= 4'd9; end
            else begin cbuf <= {cbuf[63:0], rxd}; cn <= cn - 4'd1; if (cn == 4'd1) cmd_ok <= 1'b1; end
        end
    end
    wire [7:0]  c_op  = cbuf[71:64];
    wire [31:0] c_lba = {cbuf[39:32], cbuf[47:40], cbuf[55:48], cbuf[63:56]};
    wire [31:0] c_cnt = {cbuf[7:0], cbuf[15:8], cbuf[23:16], cbuf[31:24]};

    // ---------------- the card ----------------
    reg         sd_go = 1'b0, sd_op = 1'b0;
    reg  [31:0] sd_lba = 32'd0, sd_n = 32'd0;
    wire        sd_busy, sd_done, sd_ready, sd_hc, sd_v2, sd_dv;
    wire [3:0]  sd_st;
    wire [7:0]  sd_r1, sd_dout;
    wire [31:0] sd_ocr;
    reg         sd_dready;
    wire        sck, mosi, cs;
    sd_spi u_sd (.clk(clk), .rst(rst), .go(sd_go), .op(sd_op), .lba(sd_lba), .count(sd_n), .busy(sd_busy), .done(sd_done),
                 .status(sd_st), .r1(sd_r1), .ocr(sd_ocr), .ready(sd_ready), .hc(sd_hc), .v2(sd_v2), .dout(sd_dout),
                 .dvalid(sd_dv), .dready(sd_dready), .sd_sck(sck), .sd_mosi(mosi), .sd_cs(cs), .sd_miso(sd_d0));
    assign sd_clk = sck; assign sd_cmd = mosi; assign sd_d3 = cs;

    function [31:0] crc8b(input [31:0] c0, input [7:0] d);
        integer k; reg [31:0] c;
        begin c = c0 ^ {24'd0, d}; for (k = 0; k < 8; k = k + 1) c = c[0] ? ((c >> 1) ^ 32'hEDB88320) : (c >> 1); crc8b = c; end
    endfunction

    // ---------------- answers ----------------
    localparam [2:0] A_IDLE = 3'd0, A_WAIT = 3'd1, A_HEAD = 3'd2, A_DATA = 3'd3, A_PAD = 3'd4, A_TAIL = 3'd5;
    reg  [2:0]   as = A_IDLE;
    reg  [7:0]   aop = 8'd0;
    reg  [119:0] tail = 120'd0;             // bytes to send, the first at the bottom
    reg  [4:0]   tn = 5'd0;                 // tail bytes left
    reg  [31:0]  crc = 32'hFFFFFFFF;
    reg  [31:0]  clocks = 32'd0, nbytes = 32'd0, want = 32'd0;
    reg  [1:0]   hn = 2'd0;
    wire         is_r = (aop == 8'h52);     // 'R'
    reg          sd_fin = 1'b0;             // the card's operation has ended (sd_done may come before the 'R' header is out)
    always @(posedge clk) if (sd_go) sd_fin <= 1'b0; else if (sd_done) sd_fin <= 1'b1;
    always @(*) sd_dready = (as == A_DATA) && (is_r ? tx_free : 1'b1);
    always @(posedge clk) begin
        sd_go <= 1'b0; txs <= 1'b0;
        if (rst) as <= A_IDLE;
        else case (as)
            A_IDLE: if (cmd_ok && (c_op == 8'h49 || c_op == 8'h52 || c_op == 8'h54 || c_op == 8'h74)) begin
                aop <= c_op; clocks <= 32'd0; nbytes <= 32'd0; want <= {c_cnt[22:0], 9'd0};
                if (c_op != 8'h74) crc <= 32'hFFFFFFFF;
                sd_op <= (c_op != 8'h49); sd_lba <= c_lba; sd_n <= (c_cnt == 32'd0) ? 32'd1 : c_cnt; sd_go <= 1'b1;
                hn <= 2'd0;
                as <= (c_op == 8'h52) ? A_HEAD : (c_op == 8'h49) ? A_WAIT : A_DATA;
            end
            A_HEAD: if (tx_free) begin                                   // 'R': A5 'R' first, then the data as it comes
                txb <= (hn == 2'd0) ? 8'hA5 : 8'h52; txs <= 1'b1; hn <= hn + 2'd1;
                if (hn == 2'd1) as <= A_DATA;
            end
            A_WAIT: if (sd_fin && !sd_go) begin                                   // 'I'
                tail <= {48'd0, sd_r1, 7'd0, sd_hc, sd_ocr[31:24], sd_ocr[23:16], sd_ocr[15:8], sd_ocr[7:0], 4'd0, sd_st,
                         8'h49, 8'hA5};
                tn <= 5'd9; as <= A_TAIL;
            end
            A_DATA: begin
                clocks <= clocks + 32'd1;
                if (sd_dv && sd_dready) begin
                    crc <= crc8b(crc, sd_dout); nbytes <= nbytes + 32'd1;
                    if (is_r) begin txb <= sd_dout; txs <= 1'b1; end
                end
                if (sd_fin && !sd_go && !(sd_dv && sd_dready)) begin
                    if (is_r) begin
                        if (nbytes != want) as <= A_PAD;
                        else begin tail <= {80'd0, ~crc[31:24], ~crc[23:16], ~crc[15:8], ~crc[7:0], 4'd0, sd_st}; tn <= 5'd5; as <= A_TAIL; end
                    end else begin
                        tail <= {nbytes[31:24], nbytes[23:16], nbytes[15:8], nbytes[7:0], clocks[31:24], clocks[23:16],
                                 clocks[15:8], clocks[7:0], ~crc[31:24], ~crc[23:16], ~crc[15:8], ~crc[7:0], 4'd0, sd_st, 8'h54, 8'hA5};
                        tn <= 5'd15; as <= A_TAIL;
                    end
                end
            end
            A_PAD: begin                                                 // 'R' after an error: zeros for the missing bytes
                if (nbytes == want) begin tail <= {80'd0, ~crc[31:24], ~crc[23:16], ~crc[15:8], ~crc[7:0], 4'd0, sd_st}; tn <= 5'd5; as <= A_TAIL; end
                else if (tx_free) begin txb <= 8'h00; txs <= 1'b1; nbytes <= nbytes + 32'd1; end
            end
            A_TAIL: if (tn == 5'd0) as <= A_IDLE;
                    else if (tx_free) begin txb <= tail[7:0]; txs <= 1'b1; tail <= {8'd0, tail[119:8]}; tn <= tn - 5'd1; end
            default: as <= A_IDLE;
        endcase
    end
endmodule
