// SPDX-License-Identifier: BSD-3-Clause
// sd_probe.v -- the FPGA's side of the Tang Console's microSD switch, for the BL616 SD test (test 3). BSD, like common/.
// The card's lines go through two CH445P switches (TF_SDIO_SEL, driven by BL616 GPIO16 with a 10K pull-down): one side to
// the FPGA (CLK V15, CMD Y16, D0 AA15, D1 AB15, D2 W14, D3 W15; card detect Y13 without the switch), the other to the BL616.
//  * Live levels: the FPGA reads the lines with its pull-downs (detect: pull-up). The card side has 10K pull-ups, so a line
//    reads 1 while the switch connects the card to the FPGA and 0 while it connects the card to the BL616.
//  * SPI probe (on `start`): the FPGA drives CLK / CMD / D3 (SPI SCK / MOSI / CS, 250 kHz) and reads D0 (MISO): 80 clocks
//    with CS high, CMD0, then CMD8; the first answer byte of each (and CMD8's 4 more) are kept. FF = no answer. The pins are
//    released (inputs again) when it ends.
// Three status lines at the top of the screen (over the terminal's first three): the live levels, and the last odd- and
// even-numbered probes with the levels just before each.
module sd_probe (
    input  wire       clk,                 // 120 MHz
    input  wire       rst,
    input  wire       start,               // one clock: run the SPI probe
    inout  wire       sd_clk,
    inout  wire       sd_cmd,
    input  wire       sd_d0,
    input  wire       sd_d1,
    input  wire       sd_d2,
    inout  wire       sd_d3,
    input  wire       sd_det,
    input  wire       clk_pix,
    input  wire [9:0] x,
    input  wire [9:0] y,
    output wire       st_row,              // 3 clocks after x / y: this pixel is on a status line
    output wire       st_pix               // 3 clocks after x / y: a text pixel of the status line
);
    // ---------------- pins ----------------
    reg oe = 1'b0, o_clk = 1'b0, o_mosi = 1'b1, o_cs = 1'b1;
    assign sd_clk = oe ? o_clk  : 1'bz;
    assign sd_cmd = oe ? o_mosi : 1'bz;
    assign sd_d3  = oe ? o_cs   : 1'bz;
    (* ASYNC_REG = "TRUE" *) reg [6:0] lv1 = 7'd0, lv2 = 7'd0;     // DET, D3, D2, D1, D0, CMD, CLK
    always @(posedge clk) begin lv1 <= {sd_det, sd_d3, sd_d2, sd_d1, sd_d0, sd_cmd, sd_clk}; lv2 <= lv1; end
    wire miso = lv2[2];

    // ---------------- SPI probe ----------------
    localparam [7:0] HALF = 8'd240;       // 120 MHz / 480 = 250 kHz
    reg  [7:0]  hc = 8'd0;
    reg  [3:0]  bn = 4'd0;                // bits left in the byte (0: idle)
    reg  [7:0]  tx = 8'hFF, rx = 8'hFF;
    reg         ph = 1'b0;                // 0: clock low half, 1: clock high half
    wire        bdone = (bn == 4'd0);
    reg         bgo = 1'b0;
    reg  [7:0]  bval = 8'hFF;
    always @(posedge clk) begin
        if (rst) begin bn <= 4'd0; o_clk <= 1'b0; end
        else if (bgo) begin tx <= bval; bn <= 4'd8; ph <= 1'b0; hc <= HALF; o_clk <= 1'b0; o_mosi <= bval[7]; end
        else if (bn != 4'd0) begin
            if (hc != 8'd0) hc <= hc - 8'd1;
            else begin
                hc <= HALF;
                if (!ph) begin o_clk <= 1'b1; rx <= {rx[6:0], miso}; ph <= 1'b1; end          // rising edge: sample
                else begin
                    o_clk <= 1'b0; ph <= 1'b0; bn <= bn - 4'd1;
                    tx <= {tx[6:0], 1'b1}; o_mosi <= tx[6];                                // falling edge: next bit
                end
            end
        end
    end
    function [7:0] cmdbyte(input [3:0] i);   // CMD0 (0..5), CMD8 with 0x1AA (6..11)
        case (i)
            4'd0: cmdbyte = 8'h40; 4'd1, 4'd2, 4'd3, 4'd4: cmdbyte = 8'h00; 4'd5: cmdbyte = 8'h95;
            4'd6: cmdbyte = 8'h48; 4'd7, 4'd8: cmdbyte = 8'h00; 4'd9: cmdbyte = 8'h01; 4'd10: cmdbyte = 8'hAA;
            default: cmdbyte = 8'h87;
        endcase
    endfunction
    localparam [3:0] P_IDLE = 4'd0, P_WAKE = 4'd1, P_C0 = 4'd2, P_R0 = 4'd3, P_GAP = 4'd4, P_C8 = 4'd5, P_R8 = 4'd6,
                     P_R8B = 4'd7, P_END = 4'd8, P_WAIT = 4'd9;
    reg  [3:0]  ps = P_IDLE, pnext = P_IDLE;
    reg  [3:0]  pi = 4'd0;                // byte counter
    reg  [3:0]  ci = 4'd0;                // command byte index
    reg  [47:0] res = {48{1'b1}};         // CMD0 r1, CMD8 r1, CMD8 r7 bytes 1-4
    reg  [7:0]  pcount = 8'd0;
    reg  [6:0]  lv_at = 7'd0;             // the levels just before the probe
    reg  [62:0] keep_a = 63'd0, keep_b = 63'd0;   // {levels, count, res} of the last odd- / even-numbered probe
    always @(posedge clk) begin
        bgo <= 1'b0;
        if (rst) begin ps <= P_IDLE; oe <= 1'b0; end
        else case (ps)
            P_IDLE: if (start) begin
                oe <= 1'b1; o_cs <= 1'b1; pi <= 4'd0; res <= {48{1'b1}}; lv_at <= lv2;
                bval <= 8'hFF; bgo <= 1'b1; ps <= P_WAIT; pnext <= P_WAKE;
            end
            P_WAIT: if (!bgo && bdone) ps <= pnext;                  // a byte has gone
            P_WAKE: if (pi == 4'd9) begin o_cs <= 1'b0; ci <= 4'd0; pi <= 4'd0; bval <= cmdbyte(4'd0); bgo <= 1'b1; ps <= P_WAIT; pnext <= P_C0; end
                    else begin pi <= pi + 4'd1; bval <= 8'hFF; bgo <= 1'b1; ps <= P_WAIT; pnext <= P_WAKE; end
            P_C0: if (ci == 4'd5) begin pi <= 4'd0; bval <= 8'hFF; bgo <= 1'b1; ps <= P_WAIT; pnext <= P_R0; end
                  else begin ci <= ci + 4'd1; bval <= cmdbyte(ci + 4'd1); bgo <= 1'b1; ps <= P_WAIT; pnext <= P_C0; end
            P_R0: if (rx != 8'hFF || pi == 4'd9) begin
                      res[47:40] <= rx; o_cs <= 1'b1; bval <= 8'hFF; bgo <= 1'b1; ps <= P_WAIT; pnext <= P_GAP;
                  end else begin pi <= pi + 4'd1; bval <= 8'hFF; bgo <= 1'b1; ps <= P_WAIT; pnext <= P_R0; end
            P_GAP: begin o_cs <= 1'b0; ci <= 4'd6; bval <= cmdbyte(4'd6); bgo <= 1'b1; ps <= P_WAIT; pnext <= P_C8; end
            P_C8: if (ci == 4'd11) begin pi <= 4'd0; bval <= 8'hFF; bgo <= 1'b1; ps <= P_WAIT; pnext <= P_R8; end
                  else begin ci <= ci + 4'd1; bval <= cmdbyte(ci + 4'd1); bgo <= 1'b1; ps <= P_WAIT; pnext <= P_C8; end
            P_R8: if (rx != 8'hFF || pi == 4'd9) begin
                      res[39:32] <= rx; pi <= 4'd0;
                      if (rx == 8'hFF) begin o_cs <= 1'b1; bval <= 8'hFF; bgo <= 1'b1; ps <= P_WAIT; pnext <= P_END; end
                      else begin bval <= 8'hFF; bgo <= 1'b1; ps <= P_WAIT; pnext <= P_R8B; end
                  end else begin pi <= pi + 4'd1; bval <= 8'hFF; bgo <= 1'b1; ps <= P_WAIT; pnext <= P_R8; end
            P_R8B: begin
                res[31:0] <= {res[23:0], rx};
                if (pi == 4'd3) begin o_cs <= 1'b1; bval <= 8'hFF; bgo <= 1'b1; ps <= P_WAIT; pnext <= P_END; end
                else begin pi <= pi + 4'd1; bval <= 8'hFF; bgo <= 1'b1; ps <= P_WAIT; pnext <= P_R8B; end
            end
            P_END: begin
                oe <= 1'b0; pcount <= pcount + 8'd1; ps <= P_IDLE;
                if (!pcount[0]) keep_a <= {lv_at, pcount + 8'd1, res}; else keep_b <= {lv_at, pcount + 8'd1, res};
            end
            default: ps <= P_IDLE;
        endcase
    end

    // ---------------- the status lines ----------------
    // Row 0: the live levels. Rows 1 / 2: the last odd- / even-numbered probe, with the levels just before it (the BL616
    // firmware asks for probe 1 with TF_SDIO_SEL = 0, probe 2 with 1, and so on). Template codes: 1..7 = levels (CLK CMD D0
    // D1 D2 D3 DET), 8 / 9 = the probe number (hex), 16..27 = the answers' 12 hex digits.
    localparam [8*80-1:0] T0 = {"SD switch, FPGA side: CLK=", 8'd1, " CMD=", 8'd2, " D0=", 8'd3, " D1=", 8'd4, " D2=", 8'd5,
                                " D3=", 8'd6, " DET=", 8'd7, "  (FPGA pull-downs)  "};
    localparam [8*80-1:0] T1 = {"FPGA probe ", 8'd8, 8'd9, ": CMD D0 D1 D2 D3 = ", 8'd2, " ", 8'd3, " ", 8'd4, " ", 8'd5, " ",
                                8'd6, ", CMD0 -> ", 8'd16, 8'd17, ", CMD8 -> ", 8'd18, 8'd19, " ", 8'd20, 8'd21, 8'd22, 8'd23,
                                8'd24, 8'd25, 8'd26, 8'd27, "     "};
    reg [7:0] trom [0:511];
    integer k;
    initial begin
        for (k = 0; k < 512; k = k + 1) trom[k] = 8'h20;
        for (k = 0; k < 80; k = k + 1) begin
            trom[k] = T0[8 * (79 - k) +: 8]; trom[128 + k] = T1[8 * (79 - k) +: 8]; trom[256 + k] = T1[8 * (79 - k) +: 8];
        end
    end
    (* ASYNC_REG = "TRUE" *) reg [6:0]  plv1 = 7'd0, plv2 = 7'd0;      // quasi-static in the pixel domain
    (* ASYNC_REG = "TRUE" *) reg [62:0] pa1 = 63'd0, pa2 = 63'd0, pb1 = 63'd0, pb2 = 63'd0;
    always @(posedge clk_pix) begin plv1 <= lv2; plv2 <= plv1; pa1 <= keep_a; pa2 <= pa1; pb1 <= keep_b; pb2 <= pb1; end
    function [7:0] hexc(input [3:0] v); hexc = (v < 4'd10) ? 8'h30 + {4'd0, v} : 8'h37 + {4'd0, v}; endfunction
    function [3:0] nib(input [55:0] v, input [3:0] i);      // i = 0: the top nibble
        integer j; begin nib = 4'd0; for (j = 0; j < 14; j = j + 1) if (i == j) nib = v[55 - 4 * j -: 4]; end
    endfunction
    wire        row_on = (y < 10'd48) && (x < 10'd640);
    reg  [7:0]  tc;                                  // clock 1: template code
    reg  [1:0]  rs1 = 2'd0;
    reg  [7:0]  ch;                                  // clock 2: character
    reg  [3:0]  fy0 = 4'd0, fy1 = 4'd0;
    reg  [2:0]  fx0 = 3'd0, fx1 = 3'd0, fx2 = 3'd0;
    reg  [2:0]  on = 3'd0;
    wire [62:0] sel = (rs1 == 2'd2) ? pb2 : pa2;
    wire [6:0]  lvs = (rs1 == 2'd0) ? plv2 : sel[62:56];
    always @(posedge clk_pix) begin
        tc  <= trom[{y[5:4], x[9:3]}];
        rs1 <= y[5:4];
        fy0 <= y[3:0]; fy1 <= fy0;
        fx0 <= x[2:0]; fx1 <= fx0; fx2 <= fx1;
        on  <= {on[1:0], row_on};
        if (tc >= 8'd1 && tc <= 8'd7) ch <= lvs[tc[2:0] - 3'd1] ? 8'h31 : 8'h30;
        else if (tc == 8'd8 || tc == 8'd9) ch <= hexc(nib(sel[55:0], tc[3:0] - 4'd8));
        else if (tc >= 8'd16 && tc <= 8'd27) ch <= hexc(nib(sel[55:0], tc[3:0] + 4'd2));
        else ch <= tc;
    end
    wire [7:0] frow;
    font8x16 u_font (.clk(clk_pix), .addr({1'b0, ch[6:0], fy1}), .data(frow));
    assign st_row = on[2];
    assign st_pix = frow[3'd7 - fx2];
endmodule
