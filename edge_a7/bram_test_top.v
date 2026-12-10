// SPDX-License-Identifier: BSD-3-Clause
// bram_test_top.v   Edge Artix-7: block RAM self-test for the open-source (openXC7) flow.
//
// The player's memories are mapped by yosys onto RAMB36E1 / RAMB18E1 in several aspect ratios. This design builds one memory of
// each shape the player uses, with the same coding style (write in its own always block, registered read), runs through the same
// build_oss_a7.py flow, then writes every address and reads it back:
//   M0  65536 x 8   (stream_desc_q, 32 slots x 2 KB)
//   M1  16384 x 8   (front FIFO of stream_byte_fifo_sd)
//   M2   8192 x 8   (stage FIFO)
//   M3   4096 x 32  (sample buffer / final_stage_buf / sample FIFO)
//   M4    512 x 32  (small per-stage state arrays)
//   M5   8192 x 96  (audio ring)
//   M6   4096 x 8   (x9 mode, 8 data bits per RAM: parity bit unused)
//   M7   2048 x 18  (x18 mode with both parity bits used)
//   M8   2048 x 16  (x18 mode, parity bits unused)
// UART (115200 8N1, the board's COM port): "#B\r\n", then one line per memory
//   "Mn EEEEEE BBBBBBBBBBBBBBBBBBBBBBBB AAAA\r\n": error count, OR of (read XOR expected) over all reads (96 bits: which data
//   bits ever failed), first failing address (hex); then "#E\r\n".
// Runs at power-up and again on each press of btn[0]; each run uses a different data pattern. LEDs: 0 running, 1 done,
// 2 all memories passed, 7..15 per-memory failure flags (M0 on LED 7).
// Build: python edge_a7/build_oss_a7.py bramtest     (or edge_a7\build_edge_a7.bat bramtest with Vivado)
module bram_test_top #(
    parameter integer BAUD           = 115200,
    parameter integer BTN_POLARITY   = 2,
    parameter integer BTN_LEARN_LOG2 = 17,
    parameter integer SEG_AN_OFF     = 1
) (
    input  wire        clk_50mhz,
    input  wire [4:0]  btn,
    output wire [15:0] led,
    output wire [3:0]  seg_an,
    input  wire        uart_rx,
    output wire        uart_tx
);
    wire clk;
    BUFG u_bg (.I(clk_50mhz), .O(clk));

    wire [4:0] bp;
    wire       btn_ready;
    btn_polarity #(.N(5), .POLARITY(BTN_POLARITY), .LEARN_LOG2(BTN_LEARN_LOG2)) u_btn (.clk(clk), .btn(btn), .pressed(bp), .ready(btn_ready));
    reg [2:0] rst_m = 3'b000;
    always @(posedge clk) rst_m <= {rst_m[1:0], ~bp[0] & btn_ready};
    wire rst_n = rst_m[2];

    // ---------------- the memories ----------------
    reg         we = 1'b0;
    reg  [15:0] wa = 16'd0, ra = 16'd0;
    reg  [95:0] wd = 96'd0;
    reg  [7:0]  m0 [0:65535];  reg [7:0]  q0;
    reg  [7:0]  m1 [0:16383];  reg [7:0]  q1;
    reg  [7:0]  m2 [0:8191];   reg [7:0]  q2;
    reg  [31:0] m3 [0:4095];   reg [31:0] q3;
    reg  [31:0] m4 [0:511];    reg [31:0] q4;
    reg  [95:0] m5 [0:8191];   reg [95:0] q5;
    reg  [7:0]  m6 [0:4095];   reg [7:0]  q6;
    reg  [17:0] m7 [0:2047];   reg [17:0] q7;
    reg  [15:0] m8 [0:2047];   reg [15:0] q8;
    always @(posedge clk) if (we && wa < 4096)     m6[wa[11:0]]  <= wd[95:88];
    always @(posedge clk) if (we && wa < 2048)     m7[wa[10:0]]  <= wd[17:0];
    always @(posedge clk) if (we && wa < 2048)     m8[wa[10:0]]  <= wd[47:32];
    always @(posedge clk) q6 <= m6[ra[11:0]];
    always @(posedge clk) q7 <= m7[ra[10:0]];
    always @(posedge clk) q8 <= m8[ra[10:0]];
    always @(posedge clk) if (we)                  m0[wa]        <= wd[7:0];
    always @(posedge clk) if (we && wa < 16384)    m1[wa[13:0]]  <= wd[15:8];
    always @(posedge clk) if (we && wa < 8192)     m2[wa[12:0]]  <= wd[23:16];
    always @(posedge clk) if (we && wa < 4096)     m3[wa[11:0]]  <= wd[55:24];
    always @(posedge clk) if (we && wa < 512)      m4[wa[8:0]]   <= wd[87:56];
    always @(posedge clk) if (we && wa < 8192)     m5[wa[12:0]]  <= wd;
    always @(posedge clk) q0 <= m0[ra];
    always @(posedge clk) q1 <= m1[ra[13:0]];
    always @(posedge clk) q2 <= m2[ra[12:0]];
    always @(posedge clk) q3 <= m3[ra[11:0]];
    always @(posedge clk) q4 <= m4[ra[8:0]];
    always @(posedge clk) q5 <= m5[ra[12:0]];

    // data for address a in run s: 96 pseudo-random bits from three multiplicative hashes
    reg [7:0] seed = 8'd0;
    function [95:0] pat; input [15:0] a; input [7:0] s;
        reg [31:0] x;
        begin
            x = {s, 8'h5A, a} * 32'h9E3779B1;
            pat[31:0]  = x ^ {a, ~a};
            pat[63:32] = ({a, s, ~s} * 32'h85EBCA6B) ^ {16'h1234, a};
            pat[95:64] = ({~a, s, s} * 32'hC2B2AE35) ^ {a[7:0], a, a[15:8]};
        end
    endfunction

    // ---------------- test sequence ----------------
    localparam T_IDLE = 0, T_WR = 1, T_RD = 2, T_LINE = 3, T_TX = 4, T_TXW = 5, T_DONE = 6;
    reg [2:0]  st = T_IDLE, after_tx = T_IDLE;
    reg [23:0] e [0:8];
    reg [95:0] bm [0:8];                     // failing-bit masks
    reg [15:0] fa [0:8];                     // first failing address
    reg        rv = 1'b0, rv2 = 1'b0;          // read pipeline: address issued, data registered
    reg [15:0] ra1 = 16'd0, ra2 = 16'd0;
    reg [3:0]  mi = 4'd0;
    reg [7:0]  line [0:47];
    reg [5:0]  llen = 6'd0, lpos = 6'd0;
    reg [1:0]  txph = 2'd0;
    reg        hdr_done = 1'b0;
    reg [7:0]  tx_byte = 8'd0;
    reg        tx_send = 1'b0;
    wire       tx_busy;
    uart_tx #(.CLK_FREQ(50_000_000), .BAUD_RATE(BAUD)) u_tx (.clk(clk), .rst_n(rst_n), .data(tx_byte), .send(tx_send), .busy(tx_busy), .txd(uart_tx));
    function [7:0] hexc; input [3:0] v; begin hexc = (v < 4'd10) ? (8'h30 + v) : (8'h41 + v - 4'd10); end endfunction
    integer k;
    wire [95:0] exp2 = pat(ra1, seed);
    function [23:0] inc; input [23:0] v; begin inc = (v == 24'hFFFFFF) ? v : v + 24'd1; end endfunction
    reg [8:0] fail = 9'd0;
    task chk; input integer i; input en; input [95:0] got; input [95:0] want;
        begin
            if (en && got != want) begin
                e[i] <= inc(e[i]); bm[i] <= bm[i] | (got ^ want);
                if (e[i] == 24'd0) fa[i] <= ra1;
            end
        end
    endtask

    always @(posedge clk) begin
        if (!rst_n) begin
            st <= T_IDLE; we <= 1'b0; rv <= 1'b0; rv2 <= 1'b0; tx_send <= 1'b0; hdr_done <= 1'b0;
        end else begin
            tx_send <= 1'b0;
            // read pipeline (active in T_RD): at an edge, q* <= mem[ra] and ra1 <= ra together; one clock later both are
            // current, so q* is compared with the pattern of ra1 (rv2 marks that cycle)
            rv2 <= rv;
            if (rv2) begin
                chk(0, 1'b1,          {88'd0, q0},           {88'd0, exp2[7:0]});
                chk(1, ra1 < 16384,   {88'd0, q1},           {88'd0, exp2[15:8]});
                chk(2, ra1 < 8192,    {88'd0, q2},           {88'd0, exp2[23:16]});
                chk(3, ra1 < 4096,    {64'd0, q3},           {64'd0, exp2[55:24]});
                chk(4, ra1 < 512,     {64'd0, q4},           {64'd0, exp2[87:56]});
                chk(5, ra1 < 8192,    q5,                    exp2);
                chk(6, ra1 < 4096,    {88'd0, q6},           {88'd0, exp2[95:88]});
                chk(7, ra1 < 2048,    {78'd0, q7},           {78'd0, exp2[17:0]});
                chk(8, ra1 < 2048,    {80'd0, q8},           {80'd0, exp2[47:32]});
            end
            case (st)
                T_IDLE: begin
                    for (k = 0; k < 9; k = k + 1) begin e[k] <= 24'd0; bm[k] <= 96'd0; fa[k] <= 16'd0; end
                    wa <= 16'd0; we <= 1'b1; wd <= pat(16'd0, seed); st <= T_WR;
                end
                T_WR: begin
                    if (wa == 16'hFFFF) begin we <= 1'b0; ra <= 16'd0; rv <= 1'b1; ra1 <= 16'd0; st <= T_RD; end
                    else begin wa <= wa + 16'd1; wd <= pat(wa + 16'd1, seed); end
                end
                T_RD: begin
                    if (rv) begin
                        ra1 <= ra;
                        if (ra == 16'hFFFF) rv <= 1'b0; else ra <= ra + 16'd1;
                    end else if (!rv2) begin   // last compare done
                        mi <= 4'd0; st <= T_LINE;
                    end
                end
                T_LINE: begin
                    if (!hdr_done) begin
                        line[0] <= "#"; line[1] <= "B"; line[2] <= 8'h0D; line[3] <= 8'h0A; llen <= 6'd4; lpos <= 6'd0;
                        hdr_done <= 1'b1; after_tx <= T_LINE; st <= T_TX;
                    end else if (mi == 4'd9) begin
                        line[0] <= "#"; line[1] <= "E"; line[2] <= 8'h0D; line[3] <= 8'h0A; llen <= 6'd4; lpos <= 6'd0;
                        seed <= seed + 8'd37;      // a new pattern for the next run
                        after_tx <= T_DONE; st <= T_TX;
                    end else begin          // "Mn EEEEEE BBBB...(24) AAAA\r\n" = 41 characters
                        line[0] <= "M"; line[1] <= hexc(mi); line[2] <= " ";
                        for (k = 0; k < 6; k = k + 1)  line[3 + k]  <= hexc(e[mi][23 - 4*k -: 4]);
                        line[9] <= " ";
                        for (k = 0; k < 24; k = k + 1) line[10 + k] <= hexc(bm[mi][95 - 4*k -: 4]);
                        line[34] <= " ";
                        for (k = 0; k < 4; k = k + 1)  line[35 + k] <= hexc(fa[mi][15 - 4*k -: 4]);
                        line[39] <= 8'h0D; line[40] <= 8'h0A; llen <= 6'd41; lpos <= 6'd0;
                        fail[mi] <= (e[mi] != 24'd0);
                        mi <= mi + 4'd1; after_tx <= T_LINE; st <= T_TX;
                    end
                end
                T_TX: begin tx_byte <= line[lpos]; tx_send <= 1'b1; txph <= 2'd0; st <= T_TXW; end
                T_TXW: begin
                    if (txph == 2'd0) txph <= 2'd1;
                    else if (txph == 2'd1) begin if (tx_busy) txph <= 2'd2; end
                    else if (!tx_busy) begin
                        if (lpos == llen - 6'd1) st <= after_tx;
                        else begin lpos <= lpos + 6'd1; st <= T_TX; end
                    end
                end
                T_DONE: ;                 // stays here until btn[0] restarts the test
                default: st <= T_IDLE;
            endcase
        end
    end

    assign led[0]     = (st != T_DONE);
    assign led[1]     = (st == T_DONE);
    assign led[2]     = (st == T_DONE) && (fail == 9'd0);
    assign led[6:3]   = 4'd0;
    assign led[15:7]  = fail;
    assign seg_an     = {4{SEG_AN_OFF[0]}};
endmodule
