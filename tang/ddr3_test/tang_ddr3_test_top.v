// SPDX-License-Identifier: BSD-3-Clause
// tang_ddr3_test_top.v -- Tang Console 138K: DDR3 self-test (for the player's DDR3 stream buffer).
//
// Gowin's DDR3 Memory Interface IP on both of the board's 16-bit DDR3 chips (32-bit bus, 1 GB), configured as Sipeed's
// official example (TangMega-138K-example, ddr_memory/ddr_memory_test_uart, Apache-2.0; tested on the Console 138K, both device
// versions): 50 MHz -> pll_ddr3_400 (Sipeed's Gowin_PLL settings: 400 MHz memory clock on clkout2, gated by the IP's pll_stop on enclk2, PLL_INIT helper) ->
// DDR3_Memory_Interface_Top (1:4, user clock clk_out = 100 MHz, 256-bit = one BL8 burst per command, refresh by the
// controller itself: ref_req = 0 as in Sipeed's example and NextTang). The DDR3 IP is generated locally by your own Gowin IDE from
// the configuration in ip/ (README), for device version B; Gowin's generated files are not in this repo.
//
// (The DDR3 IP of nand2mario's ddr3_framebuffer_gowin does not fit this board: it is generated for the Tang Primer 25K's
// 2 Gb chip, and loses data here without refresh.)
//
// The test, on the user clock: wait for init_calib_complete, then 42 ms; then forever: write 2^25 bursts (1 GB; addresses step
// 8 x 32-bit), leave it untouched for HOLD_S seconds (default 10: checks that the controller refreshes), read it all back and
// compare. The pattern changes with the pass number, so stale data from the previous pass is caught.
//
// Status at 115200 baud on the BL616 UART (uart_tx U15, COM "USB Serial Converter B"; tang\m5\uart_listen.py), every 0.1 s,
// generated on the user clock (no line at all = the DDR3 clocks do not run):
//   "DDR3 C<calibrated> S<phase: 0 wait, 1 write, 2 read, 3 hold> P<passes done, hex> E<wrong bursts, hex> A<first wrong burst, hex>
//    B<bursts in the last 0.1 s, hex: x 32 bytes x 10 = bytes/s> L<wrong bursts in the last complete pass, hex>
//    R<ref_ack pulses in the last 0.1 s, hex> T<user refresh timeouts> M<most user refreshes pending>" CR LF
module tang_ddr3_test_top #(
`ifdef HOLD_S_VAL
    parameter integer HOLD_S = `HOLD_S_VAL,   // seconds between writing and reading back (refresh check); build.tcl: set HOLD_S=n
`else
    parameter integer HOLD_S = 10,
`endif
    parameter integer NB_LOG2 = 25            // bursts tested: 2^25 x 32 bytes = 1 GB
) (
    input  wire        sys_clk,               // 50 MHz (V22)
    output wire        uart_tx,               // to the BL616 (115200 status line)
    output wire        led,                   // V13 (dock LED, active low): on = passes without errors, blinking = errors
    // DDR3 (pins from Sipeed's ddr3_1v4_hs.cst)
    output wire [14:0] ddr_addr,
    output wire [2:0]  ddr_bank,
    output wire        ddr_cs,
    output wire        ddr_ras,
    output wire        ddr_cas,
    output wire        ddr_we,
    output wire        ddr_ck,
    output wire        ddr_ck_n,
    output wire        ddr_cke,
    output wire        ddr_odt,
    output wire        ddr_reset_n,
    output wire [3:0]  ddr_dm,
    inout  wire [31:0] ddr_dq,
    inout  wire [3:0]  ddr_dqs,
    inout  wire [3:0]  ddr_dqs_n
);
    // ---------------- clocks: as Sipeed's example ----------------
    wire memory_clk, lock_ddr, pll_stop;
    pll_ddr3_400 u_pll (.clkin(sys_clk), .init_clk(sys_clk), .reset(1'b0), .enclk0(1'b1), .enclk1(1'b1), .enclk2(pll_stop),
                     .clkout0(), .clkout1(), .clkout2(memory_clk), .lock(lock_ddr));

    // ---------------- the DDR3 controller ----------------
    wire         clk;                         // user clock, 100 MHz
    wire         ddr_rst;                     // reset for the user clock domain (active high)
    wire         calib;
    wire         cmd_ready, wr_rdy, rd_valid, rd_end;
    reg          cmd_en = 1'b0, wr_en = 1'b0;
    reg  [2:0]   cmd = 3'd0;
    reg  [28:0]  addr = 29'd0;
    reg  [255:0] wr_data = 256'd0;
    wire [255:0] rd_data;
    reg          ref_req = 1'b0;              // user refresh requests (below; off by default)
    wire         ref_ack;
    DDR3_Memory_Interface_Top u_ddr3 (
        .memory_clk(memory_clk), .pll_stop(pll_stop), .clk(sys_clk), .rst_n(1'b1),
        .cmd_ready(cmd_ready), .cmd(cmd), .cmd_en(cmd_en), .addr(addr),
        .wr_data_rdy(wr_rdy), .wr_data(wr_data), .wr_data_en(wr_en), .wr_data_end(wr_en), .wr_data_mask(32'd0),
        .rd_data(rd_data), .rd_data_valid(rd_valid), .rd_data_end(rd_end),
        .sr_req(1'b0), .ref_req(ref_req), .sr_ack(), .ref_ack(ref_ack),
        .init_calib_complete(calib), .clk_out(clk), .pll_lock(lock_ddr), .burst(1'b0),
        .ddr_rst(ddr_rst),
        .O_ddr_addr(ddr_addr), .O_ddr_ba(ddr_bank), .O_ddr_cs_n(ddr_cs), .O_ddr_ras_n(ddr_ras), .O_ddr_cas_n(ddr_cas),
        .O_ddr_we_n(ddr_we), .O_ddr_clk(ddr_ck), .O_ddr_clk_n(ddr_ck_n), .O_ddr_cke(ddr_cke), .O_ddr_odt(ddr_odt),
        .O_ddr_reset_n(ddr_reset_n), .O_ddr_dqm(ddr_dm), .IO_ddr_dq(ddr_dq), .IO_ddr_dqs(ddr_dqs), .IO_ddr_dqs_n(ddr_dqs_n)
    );

    // ---------------- the test (user clock) ----------------
    localparam [1:0] S_WAIT = 2'd0, S_WRITE = 2'd1, S_READ = 2'd2, S_HOLD = 2'd3;
    localparam [31:0] HOLD_CLKS = HOLD_S * 32'd100_000_000;   // HOLD_S = 0: no hold (simulation)
    reg  [31:0] hold_n = 32'd0;
    reg  [1:0]  st = S_WAIT;
    reg  [22:0] wait_n = 23'd0;               // 2^22 clocks = 42 ms after calibration
    reg  [NB_LOG2:0] wi = 0, ri = 0, ci = 0;  // bursts written / read commands issued / read data checked
    reg  [15:0] pass = 16'd0;
    reg  [31:0] errs = 32'd0;
    reg  [31:0] errs_pass = 32'd0, errs_last = 32'd0;   // wrong bursts in the pass being read / in the last complete pass
    reg  [31:0] first_bad = 32'hFFFFFFFF;
    reg  [31:0] bursts = 32'd0;               // commands accepted (for the bandwidth figure)

    function [255:0] pat(input [31:0] b, input [15:0] p);
        reg [31:0] x, y;
        begin
            x = b ^ {p, p};
            y = {x[15:0], x[31:16]} ^ 32'h5A5A_C33C;
            pat = {x, ~x, {b[15:0], p}, {x[7:0], x[31:8]}, y, ~y, {p, b[31:16]}, {y[23:0], y[31:24]}};
        end
    endfunction

    wire rf_hold;                             // a refresh is due or running: no new commands (below)
    wire wr_go = (st == S_WRITE) && !wi[NB_LOG2] && cmd_ready && wr_rdy && !rf_hold;
    wire rd_go = (st == S_READ)  && !ri[NB_LOG2] && cmd_ready && !rf_hold;
    always @(posedge clk) begin
        if (ddr_rst) begin
            st <= S_WAIT; wait_n <= 23'd0; wi <= 0; ri <= 0; ci <= 0; pass <= 16'd0; errs <= 32'd0; errs_pass <= 32'd0; errs_last <= 32'd0;
            first_bad <= 32'hFFFFFFFF; cmd_en <= 1'b0; wr_en <= 1'b0; bursts <= 32'd0;
        end else begin
            cmd_en <= 1'b0; wr_en <= 1'b0;
            case (st)
                S_WAIT: if (calib) begin
                    wait_n <= wait_n + 23'd1;
                    if (wait_n[22]) begin st <= S_WRITE; wi <= 0; end
                end
                S_WRITE: begin
                    if (wr_go) begin
                        cmd_en <= 1'b1; cmd <= 3'b000; addr <= {{(26-NB_LOG2){1'b0}}, wi[NB_LOG2-1:0], 3'b000};
                        wr_en <= 1'b1; wr_data <= pat(wi[NB_LOG2-1:0], pass); wi <= wi + 1'b1; bursts <= bursts + 1;
                    end
                    if (wi[NB_LOG2] && !cmd_en) begin st <= S_HOLD; hold_n <= 32'd0; end
                end
                S_HOLD: begin
                    hold_n <= hold_n + 32'd1;
                    if (hold_n >= HOLD_CLKS) begin st <= S_READ; ri <= 0; ci <= 0; end
                end
                S_READ: begin
                    if (rd_go) begin
                        cmd_en <= 1'b1; cmd <= 3'b001; addr <= {{(26-NB_LOG2){1'b0}}, ri[NB_LOG2-1:0], 3'b000}; ri <= ri + 1'b1; bursts <= bursts + 1;
                    end
                    if (ci[NB_LOG2]) begin st <= S_WRITE; wi <= 0; pass <= pass + 16'd1; errs_last <= errs_pass; errs_pass <= 32'd0; end
                end
            endcase
            if (rd_valid && st == S_READ) begin
                if (rd_data != pat(ci[NB_LOG2-1:0], pass)) begin
                    if (errs != 32'hFFFFFFFF) errs <= errs + 1;
                    if (errs_pass != 32'hFFFFFFFF) errs_pass <= errs_pass + 1;
                    if (first_bad == 32'hFFFFFFFF) first_bad <= ci[NB_LOG2-1:0];
                end
                ci <= ci + 1'b1;
            end
        end
    end

    // ---------------- user refresh requests (build switch REFRESH, default 0: the controller refreshes by itself) ----------------
    // Kept from the runs with nand2mario's IP build (README, runs 2-4): ref_req every 780 user clocks (7.8 us), raised only with
    // no command and no read in flight, held until ref_ack (or a 65536-clock timeout, counted). Off unless built with REFRESH=1.
`ifdef REFRESH_VAL
    localparam USER_REFRESH = `REFRESH_VAL;
`else
    localparam USER_REFRESH = 0;
`endif
    reg [9:0]  rf_t = 10'd0;
    reg [3:0]  rf_pend = 4'd0;
    reg [15:0] rf_w = 16'd0;
    reg [31:0] rf_tmo = 32'd0;
    reg [3:0]  rf_maxp = 4'd0;                // most refreshes ever pending at once (status: M)
    assign rf_hold = (rf_pend != 4'd0) || ref_req;
    reg        ack_d = 1'b0;
    reg [31:0] ack_n = 32'd0;                 // ref_ack rising edges (status: R): shows whether the controller reports its own refreshes
    always @(posedge clk) begin ack_d <= ref_ack; if (ref_ack && !ack_d) ack_n <= ack_n + 32'd1; end
    wire rf_idle = !cmd_en && (st != S_READ || ri == ci);
    always @(posedge clk) begin
        if (ddr_rst || !calib || USER_REFRESH == 0) begin
            ref_req <= 1'b0; rf_t <= 10'd0; rf_pend <= 4'd0;
        end else begin
            rf_t <= (rf_t == 10'd779) ? 10'd0 : rf_t + 10'd1;
            if (!ref_req) begin
                if (rf_pend != 4'd0 && rf_idle) begin ref_req <= 1'b1; rf_w <= 16'd0; end
                if (rf_t == 10'd779) rf_pend <= (rf_pend == 4'd15) ? rf_pend : rf_pend + 4'd1;
            end else begin
                rf_w <= rf_w + 16'd1;
                if (ref_ack || rf_w == 16'hFFFF) begin
                    ref_req <= 1'b0;
                    if (!ref_ack) rf_tmo <= rf_tmo + 32'd1;
                    rf_pend <= (rf_t == 10'd779) ? rf_pend : rf_pend - 4'd1;   // one done; a new one due this clock cancels out
                end else if (rf_t == 10'd779) rf_pend <= (rf_pend == 4'd15) ? rf_pend : rf_pend + 4'd1;
            end
            if (rf_pend > rf_maxp) rf_maxp <= rf_pend;
        end
    end

    // ---------------- status line, 115200 baud on the user clock ----------------
    reg [9:0]  h_div = 10'd0;                 // 100 MHz / 868 = 115207 baud (+0.01 %)
    reg        h_tick = 1'b0;
    always @(posedge clk) begin h_tick <= (h_div == 10'd867); h_div <= (h_div == 10'd867) ? 10'd0 : h_div + 10'd1; end
    reg [23:0] h_gap = 24'd0;                 // 10,000,000 clocks = 0.1 s
    reg [6:0]  h_ch = 7'd127;
    reg [3:0]  h_bit = 4'd0;
    reg [9:0]  h_sh = 10'h3FF;
    reg        h_tx = 1'b1;
    reg [31:0] b_prev = 32'd0, r_bw = 32'd0;
    reg [15:0] r_pass = 16'd0;
    reg [31:0] r_errs = 32'd0, r_first = 32'd0, r_last = 32'd0, r_rf = 32'd0, rf_prev = 32'd0;
    reg [3:0]  r_rt = 4'd0, r_mp = 4'd0;
    reg [1:0]  r_st = 2'd0;
    reg        r_cal = 1'b0;
    reg [7:0]  h_c;
    function [7:0] hexc(input [3:0] v); hexc = (v < 4'd10) ? (8'h30 + v) : (8'h37 + v); endfunction
    always @(*) begin
        case (h_ch)
            6'd0: h_c = "D"; 6'd1: h_c = "D"; 6'd2: h_c = "R"; 6'd3: h_c = "3"; 6'd4: h_c = " ";
            6'd5: h_c = "C"; 6'd6: h_c = 8'h30 + r_cal; 6'd7: h_c = " ";
            6'd8: h_c = "S"; 6'd9: h_c = 8'h30 + r_st; 6'd10: h_c = " ";
            6'd11: h_c = "P"; 6'd12: h_c = hexc(r_pass[15:12]); 6'd13: h_c = hexc(r_pass[11:8]); 6'd14: h_c = hexc(r_pass[7:4]);
            6'd15: h_c = hexc(r_pass[3:0]); 6'd16: h_c = " ";
            6'd17: h_c = "E"; 6'd18: h_c = hexc(r_errs[31:28]); 6'd19: h_c = hexc(r_errs[27:24]); 6'd20: h_c = hexc(r_errs[23:20]);
            6'd21: h_c = hexc(r_errs[19:16]); 6'd22: h_c = hexc(r_errs[15:12]); 6'd23: h_c = hexc(r_errs[11:8]);
            6'd24: h_c = hexc(r_errs[7:4]); 6'd25: h_c = hexc(r_errs[3:0]); 6'd26: h_c = " ";
            6'd27: h_c = "A"; 6'd28: h_c = hexc(r_first[31:28]); 6'd29: h_c = hexc(r_first[27:24]); 6'd30: h_c = hexc(r_first[23:20]);
            6'd31: h_c = hexc(r_first[19:16]); 6'd32: h_c = hexc(r_first[15:12]); 6'd33: h_c = hexc(r_first[11:8]);
            6'd34: h_c = hexc(r_first[7:4]); 6'd35: h_c = hexc(r_first[3:0]); 6'd36: h_c = " ";
            6'd37: h_c = "B"; 6'd38: h_c = hexc(r_bw[23:20]); 6'd39: h_c = hexc(r_bw[19:16]); 6'd40: h_c = hexc(r_bw[15:12]);
            6'd41: h_c = hexc(r_bw[11:8]); 6'd42: h_c = hexc(r_bw[7:4]); 6'd43: h_c = hexc(r_bw[3:0]);
            6'd44: h_c = " "; 6'd45: h_c = "L";
            6'd46: h_c = hexc(r_last[31:28]); 6'd47: h_c = hexc(r_last[27:24]); 6'd48: h_c = hexc(r_last[23:20]);
            6'd49: h_c = hexc(r_last[19:16]); 6'd50: h_c = hexc(r_last[15:12]); 6'd51: h_c = hexc(r_last[11:8]);
            6'd52: h_c = hexc(r_last[7:4]); 6'd53: h_c = hexc(r_last[3:0]);
            6'd54: h_c = " "; 6'd55: h_c = "R";
            6'd56: h_c = hexc(r_rf[15:12]); 6'd57: h_c = hexc(r_rf[11:8]); 6'd58: h_c = hexc(r_rf[7:4]); 6'd59: h_c = hexc(r_rf[3:0]);
            6'd60: h_c = "T"; 6'd61: h_c = hexc(r_rt[3:0]); 6'd62: h_c = "M"; 6'd63: h_c = hexc(r_mp);
            7'd64: h_c = 8'h0D; default: h_c = 8'h0A;
        endcase
    end
    always @(posedge clk) begin
        if (h_ch == 7'd127) begin
            h_gap <= h_gap + 24'd1;
            if (h_gap == 24'd10_000_000) begin
                h_gap <= 24'd0; h_ch <= 6'd0;
                r_cal <= calib; r_st <= st; r_pass <= pass; r_errs <= errs; r_first <= first_bad;
                r_bw <= bursts - b_prev; b_prev <= bursts; r_last <= errs_last;
                r_rf <= ack_n - rf_prev; rf_prev <= ack_n; r_rt <= rf_tmo[3:0]; r_mp <= rf_maxp;
            end
        end else if (h_tick) begin
            if (h_bit == 4'd0) begin h_sh <= {1'b1, h_c, 1'b0}; h_bit <= 4'd10; end
            else begin
                h_tx <= h_sh[0]; h_sh <= {1'b1, h_sh[9:1]}; h_bit <= h_bit - 4'd1;
                if (h_bit == 4'd1) h_ch <= (h_ch == 7'd65) ? 7'd127 : h_ch + 7'd1;
            end
        end
    end
    assign uart_tx = h_tx;

    // ---------------- LED (V13, active low): on = at least one pass and no errors; blinking (~3 Hz) = errors ----------------
    reg [24:0] blink = 25'd0;
    always @(posedge clk) blink <= blink + 25'd1;
    assign led = ~((errs == 32'd0) ? (pass != 16'd0) : blink[24]);
endmodule
