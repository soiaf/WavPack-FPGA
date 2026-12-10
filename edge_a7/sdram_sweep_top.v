// SPDX-License-Identifier: BSD-3-Clause
// sdram_sweep_top.v   Edge Artix-7: SDRAM chip-clock phase sweep in ONE bitstream (the ULX3S needed one bitstream per phase point,
// reference 15.2). Finds the passing window of the board's SDRAM so SD_PHASE of edge_a7_top.v can be set to its centre.
//
// The SDRAM chip clock is CLKOUT2 of an MMCM configured exactly like MMCM 0 of clocks_a7.v (VCO 600 MHz, CLKOUT0 = 37.5 MHz main
// clock, CLKOUT2 = 37.5 MHz chip clock), driven to the pin through the same ODDR, with the same controller (sdram_ctrl.v,
// CAS_WAIT_TOTAL = 2). For each of the 128 points the phase of CLKOUT2 is rewritten through the MMCM's dynamic reconfiguration
// port (DRP) while the MMCM is held in reset: the same two settings a static CLKOUT2_PHASE produces (DELAY_TIME in VCO cycles and
// PHASE_MUX in 1/8 VCO cycles; XAPP888 ClkReg1 0x0C [15:13] and ClkReg2 0x0D [5:0]). Point p = p x 0.2083 ns = p x 2.8125 degrees,
// i.e. exactly the steps SD_PHASE can take, so a measured point maps 1:1 onto SD_PHASE.
// (DRP reconfiguration, not the MMCM's dynamic fine phase shift: the open-source bitstream database has no bits for that.)
//
// Per point: hold the MMCM in reset, read-modify-write the two CLKOUT2 registers, release, wait for lock, then the test engine
// (main clock) re-runs the controller's whole JEDEC init (a bad phase may have mis-loaded the mode register), writes 2^WORDS_LOG2
// words at addresses spread over all bank / row / column bits, reads them all back and counts mismatches.
// The sequencer, DRP and UART run on the 50 MHz input clock, because the MMCM clocks stop while it is in reset.
//
// UART (uart_tx pin, the FT2232H): BAUD (115200 default, 8N1), plain text:
//   "#S 080 01 10\r\n"        header: steps per period (128), stride (1), WORDS_LOG2 (hex)
//   "000 000000 0\r\n"         per point: phase step p (hex), error count (hex, saturates), flags (bit0 saturated)
//   "#E\r\n"                   end
// sweep_report.py reads the port, prints the table, finds the widest passing run and suggests SD_PHASE.
// LEDs: 0 MMCM locked, 1 sweeping, 2 done, 3 any point passed, 15:8 point index. btn[0] (reset) restarts the sweep.
module sdram_sweep_top #(
    parameter integer WORDS_LOG2     = 16,       // words tested per point (16: 65,536 words, about 45 ms per point)
    parameter integer BAUD           = 115200,
    parameter integer BTN_POLARITY   = 2,        // 2 = learn at power-up (btn_polarity.v), 0 = active high, 1 = active low
    parameter integer BTN_LEARN_LOG2 = 17,       // 2^17 clocks of 50 MHz = 2.6 ms
    parameter integer INIT_WAIT      = 7500,     // controller power-up wait (200 us at 37.5 MHz); smaller only in simulation
    parameter integer LOCK_WAIT      = 50000,    // 1 ms at 50 MHz after LOCKED before testing; smaller only in simulation
    parameter integer SEG_AN_OFF     = 1,        // 7-segment digit-off level (segments share pins with SDRAM A5..A12)
    parameter integer MAIN75         = 0,        // 1: 75 MHz main / SDRAM clock (/8 outputs, 64 points per period, 75 MHz controller timing)
    parameter integer CAS_WAIT       = 2         // the controller's CAS_WAIT_TOTAL (read capture, clocks after the READ command)
) (
    input  wire        clk_50mhz,
    input  wire [4:0]  btn,
    output wire [15:0] led,
    output wire [3:0]  seg_an,
    input  wire        uart_rx,
    output wire        uart_tx,
    inout  wire [15:0] sdram_d,
    output wire [12:0] sdram_a,
    output wire [1:0]  sdram_dqm,
    output wire [1:0]  sdram_ba,
    output wire        sdram_csn,
    output wire        sdram_wen,
    output wire        sdram_rasn,
    output wire        sdram_casn,
    output wire        sdram_cke,
    output wire        sdram_clk
);
    localparam integer NPTS = MAIN75 ? 64 : 128;           // VCO cycles per period x 8 phase-mux steps: one 37.5 (or 75) MHz period

    // ================= 50 MHz domain: sequencer, DRP, UART =================
    wire clk50;
    BUFG u_bg_50 (.I(clk_50mhz), .O(clk50));

    // ---------------- MMCM: as MMCM 0 of clocks_a7.v, CLKOUT2 phase set through the DRP ----------------
    wire        fb, c_main, c_24_unused, c_sd, c_25_unused, locked, drdy;
    wire [15:0] drp_do;
    reg         mmcm_rst = 1'b1, den = 1'b0, dwe = 1'b0;
    reg  [6:0]  daddr = 7'd0;
    reg  [15:0] di = 16'd0;
    wire        clk, clk_sd;
    MMCME2_ADV #(
        .BANDWIDTH("OPTIMIZED"), .CLKIN1_PERIOD(20.000), .DIVCLK_DIVIDE(1), .CLKFBOUT_MULT_F(12.000), .CLKFBOUT_PHASE(0.0),
        .CLKOUT0_DIVIDE_F(MAIN75 ? 8.000 : 16.000), .CLKOUT0_PHASE(0.0),
        .CLKOUT1_DIVIDE(25), .CLKOUT1_PHASE(0.0),
        .CLKOUT2_DIVIDE(MAIN75 ? 8 : 16), .CLKOUT2_PHASE(0.0),
        .CLKOUT3_DIVIDE(24), .CLKOUT3_PHASE(0.0),
        .STARTUP_WAIT("FALSE")
    ) u_mmcm (
        .CLKIN1(clk50), .CLKIN2(1'b0), .CLKINSEL(1'b1), .CLKFBIN(fb), .CLKFBOUT(fb), .CLKFBOUTB(),
        .CLKOUT0(c_main), .CLKOUT0B(), .CLKOUT1(c_24_unused), .CLKOUT1B(), .CLKOUT2(c_sd), .CLKOUT2B(), .CLKOUT3(c_25_unused), .CLKOUT3B(),
        .CLKOUT4(), .CLKOUT5(), .CLKOUT6(),
        .PSCLK(1'b0), .PSEN(1'b0), .PSINCDEC(1'b0), .PSDONE(),
        .DADDR(daddr), .DCLK(clk50), .DEN(den), .DI(di), .DWE(dwe), .DO(drp_do), .DRDY(drdy),
        .LOCKED(locked), .CLKINSTOPPED(), .CLKFBSTOPPED(), .PWRDWN(1'b0), .RST(mmcm_rst)
    );
    BUFG u_bg_main (.I(c_main), .O(clk));
    BUFG u_bg_sd   (.I(c_sd),   .O(clk_sd));
    ODDR #(.DDR_CLK_EDGE("OPPOSITE_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) u_sdclk (
        .Q(sdram_clk), .C(clk_sd), .CE(1'b1), .D1(1'b1), .D2(1'b0), .R(1'b0), .S(1'b0)
    );

    // ---------------- reset (50 MHz domain) ----------------
    wire [4:0] bp;
    wire       btn_ready;
    btn_polarity #(.N(5), .POLARITY(BTN_POLARITY), .LEARN_LOG2(BTN_LEARN_LOG2)) u_btn (.clk(clk50), .btn(btn), .pressed(bp), .ready(btn_ready));
    reg [2:0] rst50_m = 3'b000;
    always @(posedge clk50) rst50_m <= {rst50_m[1:0], ~bp[0] & btn_ready};
    wire rst50_n = rst50_m[2];

    (* ASYNC_REG = "TRUE" *) reg [1:0] lock_s = 2'b00;
    always @(posedge clk50) lock_s <= {lock_s[0], locked};
    wire locked50 = lock_s[1];

    // ---------------- UART text output (50 MHz) ----------------
    reg  [7:0] tx_byte = 8'd0;
    reg        tx_send = 1'b0;
    wire       tx_busy;
    uart_tx #(.CLK_FREQ(50_000_000), .BAUD_RATE(BAUD)) u_tx (.clk(clk50), .rst_n(rst50_n), .data(tx_byte), .send(tx_send), .busy(tx_busy), .txd(uart_tx));
    function [7:0] hexc; input [3:0] v; begin hexc = (v < 4'd10) ? (8'h30 + v) : (8'h41 + v - 4'd10); end endfunction

    // ---------------- handshake with the test engine (main clock) ----------------
    reg         start_tgl = 1'b0;                          // 50 MHz -> main: toggle = run one point
    wire        done_tgl;                                  // main -> 50 MHz: toggle = point finished, errs stable
    wire [23:0] eng_errs;
    (* ASYNC_REG = "TRUE" *) reg [2:0] done_s = 3'b000;
    always @(posedge clk50) done_s <= {done_s[1:0], done_tgl};
    wire done_ev = done_s[2] ^ done_s[1];

    // ---------------- sequencer ----------------
    localparam C_HDR = 0, C_RST = 1, C_RD1 = 2, C_RD1W = 3, C_WR1 = 4, C_WR1W = 5, C_RD2 = 6, C_RD2W = 7, C_WR2 = 8, C_WR2W = 9,
               C_LOCK = 10, C_RUN = 11, C_LINE = 12, C_TX = 13, C_TXW = 14, C_END = 15, C_DONE = 16, C_PW = 17, C_PWW = 18;
    reg [4:0]  st = C_HDR, after_tx = C_RST;
    reg [6:0]  pt = 7'd0;
    reg [16:0] wcnt = 17'd0;
    reg [23:0] errs = 24'd0;
    reg        any_pass = 1'b0;
    reg [7:0]  line [0:13];
    reg [3:0]  llen = 4'd0, lpos = 4'd0;
    reg [1:0]  txph = 2'd0;
    integer k;

    always @(posedge clk50) begin
        if (!rst50_n) begin
            st <= C_HDR; pt <= 7'd0; mmcm_rst <= 1'b1; den <= 1'b0; dwe <= 1'b0; tx_send <= 1'b0; any_pass <= 1'b0; wcnt <= 17'd0;
        end else begin
            den <= 1'b0; dwe <= 1'b0; tx_send <= 1'b0;
            case (st)
                C_HDR: begin      // "#S 080 01 10\r\n"
                    line[0] <= "#"; line[1] <= "S"; line[2] <= " "; line[3] <= "0"; line[4] <= MAIN75 ? "4" : "8"; line[5] <= "0"; line[6] <= " ";
                    line[7] <= "0"; line[8] <= "1"; line[9] <= " ";
                    line[10] <= hexc(WORDS_LOG2 / 16); line[11] <= hexc(WORDS_LOG2 % 16); line[12] <= 8'h0D; line[13] <= 8'h0A;
                    llen <= 4'd14; lpos <= 4'd0; after_tx <= C_RST; st <= C_TX;
                end
                C_RST: begin      // MMCM (and with it the test engine) in reset for a few clocks
                    mmcm_rst <= 1'b1; wcnt <= wcnt + 17'd1;
                    if (wcnt == 17'd63) begin wcnt <= 17'd0; st <= C_PW; end
                end
                // Power register (0x28) = all ones, as XAPP888 requires: some openXC7 releases leave POWER_REG clear in
                // the bitstream, and then only PHASE_MUX 0 and 4 gave a working clock (board sweep).
                C_PW:   begin daddr <= 7'h28; di <= 16'hFFFF; den <= 1'b1; dwe <= 1'b1; st <= C_PWW; end
                C_PWW:  if (drdy) st <= C_RD1;
                // ClkReg1 of CLKOUT2 (0x0C): [15:13] PHASE_MUX, [12] reserved, [11:6] HIGH_TIME, [5:0] LOW_TIME: everything but PHASE_MUX
                // is kept as read (the first 75 MHz version wrote 8 + 8, i.e. /16, and so ran the chip clock at 37.5 MHz).
                C_RD1:  begin daddr <= 7'h0C; den <= 1'b1; st <= C_RD1W; end
                C_RD1W: if (drdy) begin di <= (drp_do & 16'h1FFF) | {pt[2:0], 13'd0}; st <= C_WR1; end
                C_WR1:  begin den <= 1'b1; dwe <= 1'b1; st <= C_WR1W; end
                C_WR1W: if (drdy) st <= C_RD2;
                // ClkReg2 of CLKOUT2 (0x0D): [15:10] reserved (kept), [9:8] MX = 0, [7] EDGE = 0, [6] NO_COUNT = 0, [5:0] DELAY_TIME
                C_RD2:  begin daddr <= 7'h0D; den <= 1'b1; st <= C_RD2W; end
                C_RD2W: if (drdy) begin di <= (drp_do & 16'hFC00) | {6'd0, 2'b00, 1'b0, 1'b0, 2'b00, pt[6:3]}; st <= C_WR2; end
                C_WR2:  begin den <= 1'b1; dwe <= 1'b1; st <= C_WR2W; end
                C_WR2W: if (drdy) begin mmcm_rst <= 1'b0; wcnt <= 17'd0; st <= C_LOCK; end
                C_LOCK: begin      // wait for lock, then LOCK_WAIT more
                    if (!locked50) wcnt <= 17'd0;
                    else if (wcnt == LOCK_WAIT) begin wcnt <= 17'd0; start_tgl <= ~start_tgl; st <= C_RUN; end
                    else wcnt <= wcnt + 17'd1;
                end
                C_RUN: if (done_ev) begin errs <= eng_errs; st <= C_LINE; end
                C_LINE: begin     // "PPP EEEEEE F\r\n"
                    line[0] <= "0"; line[1] <= hexc({1'b0, pt[6:4]}); line[2] <= hexc(pt[3:0]); line[3] <= " ";
                    for (k = 0; k < 6; k = k + 1) line[4 + k] <= hexc(errs[23 - 4*k -: 4]);
                    line[10] <= " "; line[11] <= hexc({3'b000, errs == 24'hFFFFFF}); line[12] <= 8'h0D; line[13] <= 8'h0A;
                    if (errs == 24'd0) any_pass <= 1'b1;
                    llen <= 4'd14; lpos <= 4'd0;
                    after_tx <= (pt == NPTS - 1) ? C_END : C_RST;
                    pt <= pt + 7'd1;
                    st <= C_TX;
                end
                C_TX: begin tx_byte <= line[lpos]; tx_send <= 1'b1; txph <= 2'd0; st <= C_TXW; end
                C_TXW: begin      // wait for busy to rise, then fall (uart_tx raises busy one clock after send)
                    if (txph == 2'd0) txph <= 2'd1;
                    else if (txph == 2'd1) begin if (tx_busy) txph <= 2'd2; end
                    else if (!tx_busy) begin
                        if (lpos == llen - 4'd1) st <= after_tx;
                        else begin lpos <= lpos + 4'd1; st <= C_TX; end
                    end
                end
                C_END: begin
                    line[0] <= "#"; line[1] <= "E"; line[2] <= 8'h0D; line[3] <= 8'h0A;
                    llen <= 4'd4; lpos <= 4'd0; after_tx <= C_DONE; st <= C_TX;
                end
                C_DONE: ;
                default: st <= C_HDR;
            endcase
        end
    end

    // ================= main-clock domain: SDRAM test engine =================
    // Held in reset while the MMCM is unlocked (its clock stops while the MMCM is in reset).
    wire eng_rst_async_n = locked & rst50_n;
    reg [2:0] eng_rm = 3'b000;
    always @(posedge clk or negedge eng_rst_async_n) begin
        if (!eng_rst_async_n) eng_rm <= 3'b000; else eng_rm <= {eng_rm[1:0], 1'b1};
    end
    wire eng_rst_n = eng_rm[2];

    (* ASYNC_REG = "TRUE" *) reg [2:0] start_s = 3'b000;
    always @(posedge clk) start_s <= {start_s[1:0], start_tgl};
    wire start_ev = start_s[2] ^ start_s[1];

    reg         ctl_rst_n = 1'b0;
    reg         req = 1'b0, wr_en = 1'b0;
    reg  [22:0] addr = 23'd0;
    reg  [15:0] wdata = 16'd0;
    wire        ready, rd_valid;
    wire [15:0] rd_data;
    wire        ctl_sd_clk_unused;
    sdram_ctrl #(.CLK_FREQ_HZ(MAIN75 ? 75_000_000 : 37_500_000), .CAS_WAIT_TOTAL(CAS_WAIT), .INIT_WAIT_CYCLES(MAIN75 ? 2 * INIT_WAIT : INIT_WAIT),
                 .REFRESH_CYCLES(MAIN75 ? 6 : 3), .WORKAROUND_DQ0_INVERT_ON_READ(0)) u_sdram (
        .clk(clk), .rst_n(ctl_rst_n),
        .sd_data(sdram_d), .sd_addr(sdram_a), .sd_dqm(sdram_dqm), .sd_ba(sdram_ba),
        .sd_cs(sdram_csn), .sd_we(sdram_wen), .sd_ras(sdram_rasn), .sd_cas(sdram_casn), .sd_cke(sdram_cke), .sd_clk(ctl_sd_clk_unused),
        .ch0_req(1'b0), .ch0_wr_en(1'b0), .ch0_addr(23'd0), .ch0_wr_data(16'd0), .ch0_wr_mask(2'b00),
        .ch0_ready(), .ch0_rd_valid(), .ch0_rd_data(),
        .ch1_req(req), .ch1_wr_en(wr_en), .ch1_addr(addr), .ch1_wr_data(wdata), .ch1_wr_mask(2'b00),
        .ch1_ready(ready), .ch1_rd_valid(rd_valid), .ch1_rd_data(rd_data)
    );

    // address i -> spread over all 23 bits (odd multiplier: a bijection mod 2^23, so no address is written twice)
    localparam [22:0] AMUL = 23'h2A3D35;
    reg  [WORDS_LOG2-1:0] idx = 0;
    wire [45:0] aprod = {23'd0, {(23-WORDS_LOG2){1'b0}}, idx} * {23'd0, AMUL};
    wire [22:0] a_of_i = aprod[22:0];
    reg  [6:0]  ept = 7'd0;                                 // engine's own point count (mixed into the data)
    function [15:0] dat_of; input [22:0] a; input [6:0] p;
        begin dat_of = a[15:0] ^ {a[22:16], 9'd0} ^ {1'b0, p, 1'b1, ~p} ^ {a[3:0], a[22:19], a[11:4]}; end
    endfunction

    localparam E_IDLE = 0, E_RST = 1, E_WR = 2, E_RDG = 3, E_RD = 4, E_FIN = 5;
    reg [2:0]  est = E_IDLE;
    reg [7:0]  ecnt = 8'd0;
    reg        gap = 1'b0;
    reg [23:0] e_errs = 24'd0;
    reg        e_done_tgl = 1'b0;
    assign done_tgl = e_done_tgl;
    assign eng_errs = e_errs;

    always @(posedge clk) begin
        if (!eng_rst_n) begin
            est <= E_IDLE; ctl_rst_n <= 1'b0; req <= 1'b0; gap <= 1'b0; ecnt <= 8'd0;
        end else begin
            case (est)
                E_IDLE: if (start_ev) begin e_errs <= 24'd0; idx <= 0; ecnt <= 8'd0; ctl_rst_n <= 1'b0; est <= E_RST; end
                E_RST: begin       // controller in reset for 256 clocks, then it runs its own JEDEC init before serving requests
                    ecnt <= ecnt + 8'd1;
                    if (ecnt == 8'd255) begin
                        ctl_rst_n <= 1'b1; req <= 1'b1; wr_en <= 1'b1; addr <= a_of_i; wdata <= dat_of(a_of_i, ept); est <= E_WR;
                    end
                end
                // one transaction at a time: on ready drop req, step idx, present the next address a clock later, raise req again
                E_WR: begin
                    if (gap) begin
                        gap <= 1'b0; req <= 1'b1;
                    end else if (ready) begin
                        req <= 1'b0; idx <= idx + 1'b1; gap <= 1'b1;
                        if (&idx) begin wr_en <= 1'b0; gap <= 1'b0; est <= E_RDG; end
                    end
                    if (!req) begin addr <= a_of_i; wdata <= dat_of(a_of_i, ept); end
                end
                E_RDG: begin addr <= a_of_i; req <= 1'b1; est <= E_RD; end
                E_RD: begin
                    if (gap) begin
                        gap <= 1'b0; req <= 1'b1;
                    end else if (ready) begin
                        if (rd_valid && rd_data != dat_of(addr, ept) && e_errs != 24'hFFFFFF) e_errs <= e_errs + 24'd1;
                        req <= 1'b0; idx <= idx + 1'b1; gap <= 1'b1;
                        if (&idx) begin gap <= 1'b0; est <= E_FIN; end
                    end
                    if (!req) addr <= a_of_i;
                end
                E_FIN: begin ctl_rst_n <= 1'b0; ept <= ept + 7'd1; e_done_tgl <= ~e_done_tgl; est <= E_IDLE; end
                default: est <= E_IDLE;
            endcase
        end
    end

    assign led[0]    = locked50;
    assign led[1]    = (st != C_DONE);
    assign led[2]    = (st == C_DONE);
    assign led[3]    = any_pass;
    assign led[7:4]  = 4'd0;
    assign led[15:8] = {1'b0, pt};
    assign seg_an    = {4{SEG_AN_OFF[0]}};
endmodule
