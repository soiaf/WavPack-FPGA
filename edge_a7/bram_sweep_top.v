// SPDX-License-Identifier: BSD-3-Clause
// bram_sweep_top.v   Edge Artix-7: block-RAM SITE sweep for the open-source (openXC7) flow.
//
// bram_test_top.v tests one memory of each shape wherever the placer puts it. This design fills EVERY block-RAM site of the
// XC7A100T with one primitive in a single mode, so a fault that depends on the site (as the RAMB18_Y0 READ_WIDTH_A bug did) shows
// up as the instances that fail. One mode per bitstream (MODE parameter, build_oss_a7.py bramsweep:N):
//   MODE 0: 135 x RAMB36E1 TDP, port A writes x18 (16 data + 2 parity bits used as data), port B reads x18, READ_FIRST
//           (how yosys builds the PCM decoder's 4096 x 32 / x18 buffers)
//   MODE 1: 270 x RAMB18E1 SDP x36 (write port B, read port A, 32 data + 4 parity bits), both halves of every tile
//           (the decoder's stage_samples_A/B buffers)
//   MODE 2: 135 x RAMB36E1 TDP x2 (16384 x 2), write A, read B (how the byte FIFOs are built)
//   MODE 3: 135 x RAMB36E1 TDP x18 single port (A reads and writes; the decoder's sample memory)
//   MODE 4: 135 x RAMB36E1 TDP x4 (8192 x 4), write A, read B (stage byte FIFO)
//   MODE 5: 135 x RAMB36E1 TDP x1 (32768 x 1), write A, read B (descriptor queue)
//   MODE 6 / 7: 135 x RAMB36E1 TDP x36 (1024 x 36), A reads and writes, B reads; MODE 6 checks B, MODE 7 checks A (DSD history)
//   MODE 8: 135 x RAMB36E1 TDP x9 (4096 x 9, the 9th bit in the parity bit), write A, read B: the shape whose parity bit read
//           back wrong with an older openXC7 (bram_test_top.v)
// Each instance i stores pat(address) ^ hash(i), so instances differ. Every address is written, then read back and compared.
// UART (115200 8N1): "#S m n\r\n" (mode, instances), then "F iii eeee aaaa mmmmmmmmm\r\n" per FAILING instance (index, error count
// saturating at FFFF, first failing address, OR of the bits that differed: always 0 in mode 1, see MASKS), then "#E fff\r\n" (number of failing instances). The instance -> site map is in the
// routed json of the build (cell u_r[i]...). Re-runs with a new pattern on btn[0]. LEDs: 0 running, 1 done, 2 all passed.
module bram_sweep_top #(
    parameter integer MODE           = 0,
    parameter integer BAUD           = 115200,
    parameter integer BTN_POLARITY   = 2,
    parameter integer BTN_LEARN_LOG2 = 17,
    parameter integer SEG_AN_OFF     = 1,
    parameter integer HALF           = -1,   // mode 1 only: -1 = all 270 RAMB18 (slow to place), 0 / 1 = the 135 lower / upper
                                             // halves, each instance pinned to its site by build_oss_a7.py bramsweep:1:0 / 1:1
    parameter integer MASKS          = -1    // per-instance OR of the differing bits: -1 = all modes but 1 (270 x 36 flip-flops
                                             // made mode 1 too big to place and route in 2 hours); 0 / 1 force it
) (
    input  wire        clk_50mhz,
    input  wire [4:0]  btn,
    output wire [15:0] led,
    output wire [3:0]  seg_an,
    input  wire        uart_rx,
    output wire        uart_tx
);
    localparam integer N     = (MODE == 1 && HALF < 0) ? 270 : 135;
    localparam integer DEPTH = (MODE == 0 || MODE == 3) ? 2048 : (MODE == 1) ? 512 : (MODE == 2) ? 16384 : (MODE == 4) ? 8192 :
                               (MODE == 5) ? 32768 : (MODE == 8) ? 4096 : 1024;
    localparam integer W     = (MODE == 0 || MODE == 3) ? 18 : (MODE == 8) ? 9 : (MODE == 1 || MODE >= 6) ? 36 : (MODE == 2) ? 2 : (MODE == 4) ? 4 : 1;
    localparam integer AWD   = (MODE == 0 || MODE == 3) ? 11 : (MODE == 1) ? 9 : (MODE == 2) ? 14 : (MODE == 4) ? 13 : (MODE == 5) ? 15 :
                               (MODE == 8) ? 12 : 10;

    wire clk;
    BUFG u_bg (.I(clk_50mhz), .O(clk));
    wire [4:0] bp; wire btn_ready;
    btn_polarity #(.N(5), .POLARITY(BTN_POLARITY), .LEARN_LOG2(BTN_LEARN_LOG2)) u_btn (.clk(clk), .btn(btn), .pressed(bp), .ready(btn_ready));
    reg [2:0] rst_m = 3'b000;
    always @(posedge clk) rst_m <= {rst_m[1:0], ~bp[0] & btn_ready};
    wire rst_n = rst_m[2];

    reg  [7:0]  seed = 8'd0;
    function [35:0] pat; input [15:0] a; input [7:0] s;
        reg [31:0] x;
        // every bit varies with the address (the low bits too: before bits 3:0 were constant per instance)
        begin x = {s, 8'hA5, a} * 32'h9E3779B1; x = x ^ (x >> 15) ^ (x >> 7); pat = {x[31:28] ^ a[3:0], x ^ {a, ~a}}; end
    endfunction
    function [35:0] ih; input integer i; reg [31:0] x; begin x = (i + 1) * 32'h85EBCA6B; ih = {x[7:4], x ^ (x >> 13)}; end endfunction

    reg              we = 1'b0;
    reg  [AWD-1:0]   wa = 0, ra = 0, ra1 = 0;
    reg  [35:0]      wd = 36'd0;
    reg              rv = 1'b0, rv2 = 1'b0;
    wire [35:0]      exp = pat({{(16-AWD){1'b0}}, ra1}, seed);

    localparam T_CLR = 0, T_WR = 1, T_RD = 2, T_HDR = 3, T_SCAN = 4, T_TX = 5, T_TXW = 6, T_END = 7, T_DONE = 8;
    reg  [3:0]  st = T_CLR, after_tx = T_CLR;
    wire        st_clear = (st == T_CLR);
    reg  [N-1:0]     fail = 0;
    reg  [15:0]      ecnt [0:N-1];
    reg  [AWD-1:0]   ffa  [0:N-1];
    reg  [35:0]      bmask [0:N-1];
    reg              rv3 = 1'b0;
    reg  [AWD-1:0]   ra2 = 0;

    genvar g;
    generate for (g = 0; g < N; g = g + 1) begin : u_r
        wire [35:0] din = wd ^ ih(g);
        wire [35:0] q;
        if (MODE == 0) begin : m
            wire [31:0] dob; wire [3:0] dopb;
            RAMB36E1 #(.RAM_MODE("TDP"), .READ_WIDTH_A(0), .WRITE_WIDTH_A(18), .READ_WIDTH_B(18), .WRITE_WIDTH_B(0),
                       .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST"), .DOA_REG(0), .DOB_REG(0)) ram (
                .CLKARDCLK(clk), .CLKBWRCLK(clk), .ENARDEN(1'b1), .ENBWREN(1'b1), .REGCEAREGCE(1'b0), .REGCEB(1'b0),
                .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
                .ADDRARDADDR({1'b1, wa, 4'd0}), .ADDRBWRADDR({1'b1, ra, 4'd0}),
                .DIADI({16'd0, din[15:0]}), .DIPADIP({2'd0, din[17:16]}), .DIBDI(32'd0), .DIPBDIP(4'd0),
                .WEA({4{we}}), .WEBWE(8'd0), .CASCADEINA(1'b0), .CASCADEINB(1'b0), .INJECTDBITERR(1'b0), .INJECTSBITERR(1'b0),
                .DOADO(), .DOPADOP(), .DOBDO(dob), .DOPBDOP(dopb),
                .CASCADEOUTA(), .CASCADEOUTB(), .DBITERR(), .SBITERR(), .ECCPARITY(), .RDADDRECC());
            assign q = {18'd0, dopb[1:0], dob[15:0]};
        end else if (MODE == 1) begin : m
            wire [15:0] doa, dob; wire [1:0] dopa, dopb;
            RAMB18E1 #(.RAM_MODE("SDP"), .READ_WIDTH_A(36), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(36),
                       .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST"), .DOA_REG(0), .DOB_REG(0)) ram (
                .CLKARDCLK(clk), .CLKBWRCLK(clk), .ENARDEN(1'b1), .ENBWREN(1'b1), .REGCEAREGCE(1'b0), .REGCEB(1'b0),
                .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
                .ADDRARDADDR({ra, 5'd0}), .ADDRBWRADDR({wa, 5'd0}),
                .DIADI(din[15:0]), .DIBDI(din[31:16]), .DIPADIP(din[33:32]), .DIPBDIP(din[35:34]),
                .WEA(2'b00), .WEBWE({4{we}}),
                .DOADO(doa), .DOBDO(dob), .DOPADOP(dopa), .DOPBDOP(dopb));
            assign q = {dopb, dopa, dob, doa};
        end else if (MODE == 3) begin : m        // single port: A reads and writes (the decoder's sample memory)
            wire [31:0] doa; wire [3:0] dopa;
            RAMB36E1 #(.RAM_MODE("TDP"), .READ_WIDTH_A(18), .WRITE_WIDTH_A(18), .READ_WIDTH_B(0), .WRITE_WIDTH_B(0),
                       .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST"), .DOA_REG(0), .DOB_REG(0)) ram (
                .CLKARDCLK(clk), .CLKBWRCLK(clk), .ENARDEN(1'b1), .ENBWREN(1'b1), .REGCEAREGCE(1'b0), .REGCEB(1'b0),
                .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
                .ADDRARDADDR({1'b1, (we ? wa : ra), 4'd0}), .ADDRBWRADDR(16'hFFFF),
                .DIADI({16'd0, din[15:0]}), .DIPADIP({2'd0, din[17:16]}), .DIBDI(32'd0), .DIPBDIP(4'd0),
                .WEA({4{we}}), .WEBWE(8'd0), .CASCADEINA(1'b0), .CASCADEINB(1'b0), .INJECTDBITERR(1'b0), .INJECTSBITERR(1'b0),
                .DOADO(doa), .DOPADOP(dopa), .DOBDO(), .DOPBDOP(),
                .CASCADEOUTA(), .CASCADEOUTB(), .DBITERR(), .SBITERR(), .ECCPARITY(), .RDADDRECC());
            assign q = {18'd0, dopa[1:0], doa[15:0]};
        end else if (MODE == 8) begin : m        // x9 with its parity bit: write A, read B
            wire [31:0] dob; wire [3:0] dopb;
            RAMB36E1 #(.RAM_MODE("TDP"), .READ_WIDTH_A(0), .WRITE_WIDTH_A(9), .READ_WIDTH_B(9), .WRITE_WIDTH_B(0),
                       .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST"), .DOA_REG(0), .DOB_REG(0)) ram (
                .CLKARDCLK(clk), .CLKBWRCLK(clk), .ENARDEN(1'b1), .ENBWREN(1'b1), .REGCEAREGCE(1'b0), .REGCEB(1'b0),
                .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
                .ADDRARDADDR({1'b1, wa[11:0], 3'd0}), .ADDRBWRADDR({1'b1, ra[11:0], 3'd0}),
                .DIADI({24'd0, din[7:0]}), .DIPADIP({3'd0, din[8]}), .DIBDI(32'd0), .DIPBDIP(4'd0),
                .WEA({4{we}}), .WEBWE(8'd0), .CASCADEINA(1'b0), .CASCADEINB(1'b0), .INJECTDBITERR(1'b0), .INJECTSBITERR(1'b0),
                .DOADO(), .DOPADOP(), .DOBDO(dob), .DOPBDOP(dopb),
                .CASCADEOUTA(), .CASCADEOUTB(), .DBITERR(), .SBITERR(), .ECCPARITY(), .RDADDRECC());
            assign q = {27'd0, dopb[0], dob[7:0]};
        end else if (MODE == 4 || MODE == 5) begin : m   // x4 (stage byte FIFO) / x1 (descriptor queue): write A, read B
            localparam integer WW = (MODE == 4) ? 4 : 1;
            wire [31:0] dob;
            wire [15:0] aa = (MODE == 4) ? {1'b1, wa[12:0], 2'd0} : {1'b1, wa[14:0]};
            wire [15:0] ab = (MODE == 4) ? {1'b1, ra[12:0], 2'd0} : {1'b1, ra[14:0]};
            RAMB36E1 #(.RAM_MODE("TDP"), .READ_WIDTH_A(0), .WRITE_WIDTH_A(WW), .READ_WIDTH_B(WW), .WRITE_WIDTH_B(0),
                       .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST"), .DOA_REG(0), .DOB_REG(0)) ram (
                .CLKARDCLK(clk), .CLKBWRCLK(clk), .ENARDEN(1'b1), .ENBWREN(1'b1), .REGCEAREGCE(1'b0), .REGCEB(1'b0),
                .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
                .ADDRARDADDR(aa), .ADDRBWRADDR(ab),
                .DIADI({28'd0, din[3:0]}), .DIPADIP(4'd0), .DIBDI(32'd0), .DIPBDIP(4'd0),
                .WEA({4{we}}), .WEBWE(8'd0), .CASCADEINA(1'b0), .CASCADEINB(1'b0), .INJECTDBITERR(1'b0), .INJECTSBITERR(1'b0),
                .DOADO(), .DOPADOP(), .DOBDO(dob), .DOPBDOP(),
                .CASCADEOUTA(), .CASCADEOUTB(), .DBITERR(), .SBITERR(), .ECCPARITY(), .RDADDRECC());
            assign q = (MODE == 4) ? {32'd0, dob[3:0]} : {35'd0, dob[0]};
        end else if (MODE == 6 || MODE == 7) begin : m   // x36, port A read/write + port B read (DSD decimator history)
            wire [31:0] doa, dob; wire [3:0] dopa, dopb;
            RAMB36E1 #(.RAM_MODE("TDP"), .READ_WIDTH_A(36), .WRITE_WIDTH_A(36), .READ_WIDTH_B(36), .WRITE_WIDTH_B(0),
                       .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST"), .DOA_REG(0), .DOB_REG(0)) ram (
                .CLKARDCLK(clk), .CLKBWRCLK(clk), .ENARDEN(1'b1), .ENBWREN(1'b1), .REGCEAREGCE(1'b0), .REGCEB(1'b0),
                .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
                .ADDRARDADDR({1'b1, (we ? wa : ra), 5'd0}), .ADDRBWRADDR({1'b1, ra, 5'd0}),
                .DIADI(din[31:0]), .DIPADIP(din[35:32]), .DIBDI(32'd0), .DIPBDIP(4'd0),
                .WEA({4{we}}), .WEBWE(8'd0), .CASCADEINA(1'b0), .CASCADEINB(1'b0), .INJECTDBITERR(1'b0), .INJECTSBITERR(1'b0),
                .DOADO(doa), .DOPADOP(dopa), .DOBDO(dob), .DOPBDOP(dopb),
                .CASCADEOUTA(), .CASCADEOUTB(), .DBITERR(), .SBITERR(), .ECCPARITY(), .RDADDRECC());
            assign q = (MODE == 6) ? {dopb, dob} : {dopa, doa};
        end else begin : m
            wire [31:0] dob;
            RAMB36E1 #(.RAM_MODE("TDP"), .READ_WIDTH_A(0), .WRITE_WIDTH_A(2), .READ_WIDTH_B(2), .WRITE_WIDTH_B(0),
                       .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST"), .DOA_REG(0), .DOB_REG(0)) ram (
                .CLKARDCLK(clk), .CLKBWRCLK(clk), .ENARDEN(1'b1), .ENBWREN(1'b1), .REGCEAREGCE(1'b0), .REGCEB(1'b0),
                .RSTRAMARSTRAM(1'b0), .RSTRAMB(1'b0), .RSTREGARSTREG(1'b0), .RSTREGB(1'b0),
                .ADDRARDADDR({1'b1, wa, 1'b0}), .ADDRBWRADDR({1'b1, ra, 1'b0}),
                .DIADI({30'd0, din[1:0]}), .DIPADIP(4'd0), .DIBDI(32'd0), .DIPBDIP(4'd0),
                .WEA({4{we}}), .WEBWE(8'd0), .CASCADEINA(1'b0), .CASCADEINB(1'b0), .INJECTDBITERR(1'b0), .INJECTSBITERR(1'b0),
                .DOADO(), .DOPADOP(), .DOBDO(dob), .DOPBDOP(),
                .CASCADEOUTA(), .CASCADEOUTB(), .DBITERR(), .SBITERR(), .ECCPARITY(), .RDADDRECC());
            assign q = {34'd0, dob[1:0]};
        end
        // compare one clock after the read data arrive (registered RAM output and expected value: timing slack)
        reg  [35:0] qr = 36'd0, wr_ = 36'd0;
        always @(posedge clk) begin qr <= q; wr_ <= (exp ^ ih(g)) & ((36'd1 << W) - 36'd1); end
        always @(posedge clk) begin
            if (!rst_n || st_clear) begin fail[g] <= 1'b0; ecnt[g] <= 16'd0; ffa[g] <= 0; bmask[g] <= 36'd0; end
            else if (rv3 && qr != wr_) begin
                if (!fail[g]) ffa[g] <= ra2;
                fail[g] <= 1'b1;
                if (MASKS > 0 || (MASKS < 0 && MODE != 1)) bmask[g] <= bmask[g] | (qr ^ wr_);
                if (ecnt[g] != 16'hFFFF) ecnt[g] <= ecnt[g] + 16'd1;
            end
        end
    end endgenerate

    // ---------------- sequence and report ----------------
    reg  [8:0]  ii = 9'd0, nf = 9'd0;
    reg  [7:0]  line [0:31];
    reg  [4:0]  llen = 5'd0, lpos = 5'd0;
    reg  [1:0]  txph = 2'd0;
    reg  [7:0]  tx_byte = 8'd0;
    reg         tx_send = 1'b0;
    wire        tx_busy;
    uart_tx #(.CLK_FREQ(50_000_000), .BAUD_RATE(BAUD)) u_tx (.clk(clk), .rst_n(rst_n), .data(tx_byte), .send(tx_send), .busy(tx_busy), .txd(uart_tx));
    function [7:0] hexc; input [3:0] v; begin hexc = (v < 4'd10) ? (8'h30 + v) : (8'h41 + v - 4'd10); end endfunction
    wire [15:0] ffa16 = {{(16-AWD){1'b0}}, ffa[ii]};
    integer k;

    always @(posedge clk) begin
        if (!rst_n) begin st <= T_CLR; we <= 1'b0; rv <= 1'b0; rv2 <= 1'b0; tx_send <= 1'b0; end
        else begin
            tx_send <= 1'b0;
            rv2 <= rv; rv3 <= rv2; ra2 <= ra1;
            case (st)
                T_CLR: begin wa <= 0; we <= 1'b1; wd <= pat(16'd0, seed); nf <= 9'd0; st <= T_WR; end
                T_WR: begin
                    if (wa == DEPTH - 1) begin we <= 1'b0; ra <= 0; rv <= 1'b1; st <= T_RD; end
                    else begin wa <= wa + 1'b1; wd <= pat({{(16-AWD){1'b0}}, wa} + 16'd1, seed); end
                end
                T_RD: begin
                    if (rv) begin ra1 <= ra; if (ra == DEPTH - 1) rv <= 1'b0; else ra <= ra + 1'b1; end
                    else if (!rv2 && !rv3) begin ii <= 9'd0; st <= T_HDR; end
                end
                T_HDR: begin   // "#S m nnn\r\n"
                    line[0] <= "#"; line[1] <= "S"; line[2] <= " "; line[3] <= hexc(MODE); line[4] <= " ";
                    line[5] <= hexc(N[11:8]); line[6] <= hexc(N[7:4]); line[7] <= hexc(N[3:0]); line[8] <= 8'h0D; line[9] <= 8'h0A;
                    llen <= 5'd10; lpos <= 5'd0; after_tx <= T_SCAN; st <= T_TX;
                end
                T_SCAN: begin
                    if (ii == N) begin
                        line[0] <= "#"; line[1] <= "E"; line[2] <= " ";
                        line[3] <= hexc({3'd0, nf[8]}); line[4] <= hexc(nf[7:4]); line[5] <= hexc(nf[3:0]); line[6] <= 8'h0D; line[7] <= 8'h0A;
                        llen <= 5'd8; lpos <= 5'd0; seed <= seed + 8'd37; after_tx <= T_DONE; st <= T_TX;
                    end else if (fail[ii]) begin   // "F iii eeee aaaa\r\n"
                        line[0] <= "F"; line[1] <= " ";
                        line[2] <= hexc({3'd0, ii[8]}); line[3] <= hexc(ii[7:4]); line[4] <= hexc(ii[3:0]); line[5] <= " ";
                        for (k = 0; k < 4; k = k + 1) line[6 + k]  <= hexc(ecnt[ii][15 - 4*k -: 4]);
                        line[10] <= " ";
                        for (k = 0; k < 4; k = k + 1) line[11 + k] <= hexc(ffa16[15 - 4*k -: 4]);
                        line[15] <= " ";
                        for (k = 0; k < 9; k = k + 1) line[16 + k] <= hexc(bmask[ii][35 - 4*k -: 4]);
                        line[25] <= 8'h0D; line[26] <= 8'h0A; llen <= 5'd27; lpos <= 5'd0;
                        nf <= nf + 9'd1; ii <= ii + 9'd1; after_tx <= T_SCAN; st <= T_TX;
                    end else ii <= ii + 9'd1;
                end
                T_TX: begin tx_byte <= line[lpos]; tx_send <= 1'b1; txph <= 2'd0; st <= T_TXW; end
                T_TXW: begin
                    if (txph == 2'd0) txph <= 2'd1;
                    else if (txph == 2'd1) begin if (tx_busy) txph <= 2'd2; end
                    else if (!tx_busy) begin
                        if (lpos == llen - 5'd1) st <= after_tx;
                        else begin lpos <= lpos + 5'd1; st <= T_TX; end
                    end
                end
                T_DONE: ;
                default: st <= T_CLR;
            endcase
        end
    end

    assign led[0]    = (st != T_DONE);
    assign led[1]    = (st == T_DONE);
    assign led[2]    = (st == T_DONE) && (nf == 9'd0);
    assign led[15:3] = 13'd0;
    assign seg_an    = {4{SEG_AN_OFF[0]}};
endmodule
