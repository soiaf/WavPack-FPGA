// SPDX-License-Identifier: BSD-3-Clause
// dvi_tx.v -- 640 x 480 at 60 Hz DVI output (accepted by HDMI screens) for the Tang Console 138K: video timing, TMDS 8b/10b
// encoding (DVI 1.0, section 3.2), Gowin OSER10 serialisers and emulated-LVDS output buffers (ELVDS_OBUF, IO_TYPE LVCMOS33D
// in the CST, as the board's HDMI pins on bank 3 need). BSD, like common/. Pixel clock 25.0 MHz (25.175 nominal: screens
// accept it), serial clock 5 x = 125 MHz, both from one PLL so they are in phase.
// The pixel source sees (x, y, de) and must give r / g / b PIPE clocks later (the outputs are delayed to match).
module dvi_timing (
    input  wire       clk,
    output wire [9:0] x,             // 0..799
    output wire [9:0] y,             // 0..524
    output wire       de,            // x < 640 && y < 480
    output wire       hs,            // active low
    output wire       vs             // active low
);
    reg [9:0] xr = 10'd0, yr = 10'd0;    // (GowinSynthesis ignores initial values on output ports)
    assign x = xr; assign y = yr;
    always @(posedge clk) begin
        if (x == 10'd799) begin xr <= 10'd0; yr <= (y == 10'd524) ? 10'd0 : y + 10'd1; end
        else xr <= x + 10'd1;
    end
    assign de = (x < 10'd640) && (y < 10'd480);
    assign hs = !((x >= 10'd656) && (x < 10'd752));
    assign vs = !((y >= 10'd490) && (y < 10'd492));
endmodule

module tmds_enc (
    input  wire       clk,
    input  wire [7:0] d,
    input  wire       c0,
    input  wire       c1,
    input  wire       de,
    output wire [9:0] q
);
    reg [9:0] qr = 10'd0;
    assign q = qr;
    function [3:0] ones8(input [7:0] v); integer k; begin ones8 = 4'd0; for (k = 0; k < 8; k = k + 1) ones8 = ones8 + v[k]; end endfunction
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
    reg signed [5:0] cnt = 6'sd0;     // running disparity
    always @(posedge clk) begin
        if (!de) begin
            cnt <= 6'sd0;
            case ({c1, c0})
                2'b00: qr <= 10'b1101010100;
                2'b01: qr <= 10'b0010101011;
                2'b10: qr <= 10'b0101010100;
                default: qr <= 10'b1010101011;
            endcase
        end else if (cnt == 0 || n1 == n0) begin
            qr <= {!qm[8], qm[8], qm[8] ? qm[7:0] : ~qm[7:0]};
            cnt <= qm[8] ? cnt + $signed({2'b00, n1}) - $signed({2'b00, n0}) : cnt + $signed({2'b00, n0}) - $signed({2'b00, n1});
        end else if ((cnt > 0 && n1 > n0) || (cnt < 0 && n0 > n1)) begin
            qr <= {1'b1, qm[8], ~qm[7:0]};
            cnt <= cnt + $signed({4'b0000, qm[8], 1'b0}) + $signed({2'b00, n0}) - $signed({2'b00, n1});
        end else begin
            qr <= {1'b0, qm[8], qm[7:0]};
            cnt <= cnt - $signed({4'b0000, !qm[8], 1'b0}) + $signed({2'b00, n1}) - $signed({2'b00, n0});
        end
    end
endmodule

module dvi_out (
    input  wire       clk_pix,
    input  wire       clk_5x,
    input  wire       rst,
    input  wire [7:0] r,
    input  wire [7:0] g,
    input  wire [7:0] b,
    input  wire       de,
    input  wire       hs,
    input  wire       vs,
    output wire       tmds_clk_p, output wire tmds_clk_n,
    output wire [2:0] tmds_d_p,   output wire [2:0] tmds_d_n
);
    wire [9:0] q0, q1, q2;
    tmds_enc e0 (.clk(clk_pix), .d(b), .c0(hs), .c1(vs), .de(de), .q(q0));
    tmds_enc e1 (.clk(clk_pix), .d(g), .c0(1'b0), .c1(1'b0), .de(de), .q(q1));
    tmds_enc e2 (.clk(clk_pix), .d(r), .c0(1'b0), .c1(1'b0), .de(de), .q(q2));
    wire [9:0] qc = 10'b0000011111;       // the clock channel: one pixel clock period per 10 bits
`ifdef SIM_DVI
    // simulation: the 10-bit words straight out (the testbench decodes them); no Gowin primitives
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
