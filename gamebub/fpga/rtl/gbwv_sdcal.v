// SPDX-License-Identifier: CERN-OHL-S-2.0
// gbwv_sdcal.v   Game Bub WavPack player: the SDRAM controller (common/rtl/sdram_ctrl.v, unchanged) with a power-up calibration
// of the chip-clock phase, so no separate sweep bitstream is needed on this board.
//
// The chip clock is an MMCM output with dynamic fine phase shift (gbwv_core.v: CLKOUT1, USE_FINE_PS). One PSEN step moves it by
// 1/56 of a VCO period; STEP steps per point and NPTS points make exactly one clock period (75 MHz from a 900 MHz VCO: 12 x 56 =
// 672 steps = 32 points x 21). For each point the controller is reset (it re-runs its JEDEC init, since a bad phase may have
// mis-loaded the mode register) and a test writes 2^WORDS_LOG2 words spread over all address bits and reads them back, exactly
// like the Edge board's sweep bitstream (edge_a7/sdram_sweep_top.v). The point passes with no mismatch. After the last point the
// phase is back where it started; the centre of the longest run of passing points (circular) is chosen, the clock is shifted
// there, the controller is reset once more and handed to the player (m5_core's two channels).
//   cal_mask: bit p = point p passed;  cal_pt: chosen point;  cal_ok: some point passed;  cal_done: the player owns the SDRAM.
// CAL_EN = 0 skips all this (static phase from the MMCM parameters).
module gbwv_sdcal #(
    parameter integer CAL_EN      = 1,
    parameter integer WORDS_LOG2  = 10,
    parameter integer NPTS        = 32,
    parameter integer STEP        = 21,
    parameter integer CLK_FREQ_HZ = 75_000_000,
    parameter integer CAS_WAIT    = 3,
    parameter integer INIT_WAIT   = 15000,
    parameter integer REFRESH_CYC = 6
) (
    input  wire        clk,
    input  wire        rst_n,
    // MMCM dynamic phase shift (PSCLK = clk)
    output reg         psen,
    output wire        psincdec,
    input  wire        psdone,
    // SDRAM pins (the platform owns the data tristate)
    output wire [12:0] sd_a,
    output wire [1:0]  sd_dqm,
    output wire [1:0]  sd_ba,
    output wire        sd_cs, sd_we, sd_ras, sd_cas, sd_cke,
    output wire [15:0] sd_dq_o,
    output wire        sd_dq_oe,
    input  wire [15:0] sd_dq_i,
    // the player's two channels (m5_core sd_* = channel 1, sd2_* = channel 0, as on the Edge board)
    input  wire        p1_req, p1_wr_en, input wire [22:0] p1_addr, input wire [15:0] p1_wr_data, input wire [1:0] p1_wr_mask,
    output wire        p1_ready, p1_rd_valid, output wire [15:0] p1_rd_data,
    input  wire        p0_req, p0_wr_en, input wire [22:0] p0_addr, input wire [15:0] p0_wr_data, input wire [1:0] p0_wr_mask,
    output wire        p0_ready, p0_rd_valid, output wire [15:0] p0_rd_data,
    // result
    output reg         cal_done,
    output reg         cal_ok,
    output reg  [31:0] cal_mask,
    output reg  [4:0]  cal_pt
);
    assign psincdec = 1'b1;

    // ---------------- controller ----------------
    reg         ctl_rst_n;
    reg         t_req, t_wr_en;
    reg  [22:0] t_addr;
    reg  [15:0] t_wdata;
    wire        c1_ready, c1_rd_valid, c0_ready, c0_rd_valid;
    wire [15:0] c1_rd_data, c0_rd_data;
    wire        own = cal_done;                                  // the player owns the controller
    wire        unused_sd_clk;
    wire [15:0] unused_dq;
    sdram_ctrl #(.CLK_FREQ_HZ(CLK_FREQ_HZ), .CAS_WAIT_TOTAL(CAS_WAIT), .INIT_WAIT_CYCLES(INIT_WAIT), .REFRESH_CYCLES(REFRESH_CYC),
                 .WORKAROUND_DQ0_INVERT_ON_READ(0), .SPLIT_DQ(1)) u_sdram (
        .clk(clk), .rst_n(ctl_rst_n),
        .sd_data(unused_dq), .sd_data_o(sd_dq_o), .sd_data_oe(sd_dq_oe), .sd_data_i(sd_dq_i),
        .sd_addr(sd_a), .sd_dqm(sd_dqm), .sd_ba(sd_ba),
        .sd_cs(sd_cs), .sd_we(sd_we), .sd_ras(sd_ras), .sd_cas(sd_cas), .sd_cke(sd_cke), .sd_clk(unused_sd_clk),
        .ch0_req(own & p0_req), .ch0_wr_en(p0_wr_en), .ch0_addr(p0_addr), .ch0_wr_data(p0_wr_data), .ch0_wr_mask(p0_wr_mask),
        .ch0_ready(c0_ready), .ch0_rd_valid(c0_rd_valid), .ch0_rd_data(c0_rd_data),
        .ch1_req(own ? p1_req : t_req), .ch1_wr_en(own ? p1_wr_en : t_wr_en), .ch1_addr(own ? p1_addr : t_addr),
        .ch1_wr_data(own ? p1_wr_data : t_wdata), .ch1_wr_mask(own ? p1_wr_mask : 2'b00),
        .ch1_ready(c1_ready), .ch1_rd_valid(c1_rd_valid), .ch1_rd_data(c1_rd_data)
    );
    assign p0_ready = own & c0_ready;  assign p0_rd_valid = own & c0_rd_valid;  assign p0_rd_data = c0_rd_data;
    assign p1_ready = own & c1_ready;  assign p1_rd_valid = own & c1_rd_valid;  assign p1_rd_data = c1_rd_data;

    // ---------------- test pattern (as sdram_sweep_top.v) ----------------
    localparam [22:0] AMUL = 23'h2A3D35;                          // odd: i -> address is a bijection mod 2^23
    reg  [WORDS_LOG2-1:0] idx;
    wire [45:0] aprod = {23'd0, {(23-WORDS_LOG2){1'b0}}, idx} * {23'd0, AMUL};
    wire [22:0] a_of_i = aprod[22:0];
    reg  [6:0]  ept;                                             // test count, mixed into the data
    function [15:0] dat_of; input [22:0] a; input [6:0] p;
        begin dat_of = a[15:0] ^ {a[22:16], 9'd0} ^ {1'b0, p, 1'b1, ~p} ^ {a[3:0], a[22:19], a[11:4]}; end
    endfunction

    // ---------------- sequencer ----------------
    localparam S_START = 0, S_RST = 1, S_WR = 2, S_RDG = 3, S_RD = 4, S_REC = 5, S_SHIFT = 6, S_SHW = 7, S_EVAL = 8, S_MOVE = 9,
               S_MOVEW = 10, S_HAND = 11, S_DONE = 12;
    reg [3:0]  st;
    reg [7:0]  rcnt;
    reg        gap, bad;
    reg [5:0]  pt;                                               // point index 0 .. NPTS
    reg [9:0]  shn;                                              // phase steps still to make
    reg [6:0]  ej;                                               // evaluation index 0 .. 2*NPTS-1
    reg [5:0]  run_len, best_len;
    reg [5:0]  run_st, best_st;
    wire       ebit = cal_mask[ej[4:0]];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_START; ctl_rst_n <= 1'b0; t_req <= 1'b0; t_wr_en <= 1'b0; t_addr <= 23'd0; t_wdata <= 16'd0; psen <= 1'b0;
            idx <= 0; ept <= 7'd0; rcnt <= 8'd0; gap <= 1'b0; bad <= 1'b0; pt <= 6'd0; shn <= 10'd0; ej <= 7'd0;
            run_len <= 6'd0; best_len <= 6'd0; run_st <= 6'd0; best_st <= 6'd0;
            cal_done <= 1'b0; cal_ok <= 1'b0; cal_mask <= 32'd0; cal_pt <= 5'd0;
        end else begin
            psen <= 1'b0;
            case (st)
                S_START: begin
                    rcnt <= 8'd0; ctl_rst_n <= 1'b0;
                    st <= (CAL_EN != 0) ? S_RST : S_HAND;
                end
                // controller in reset for 256 clocks, then its JEDEC init runs before it serves requests
                S_RST: begin
                    rcnt <= rcnt + 8'd1;
                    if (rcnt == 8'd255) begin
                        ctl_rst_n <= 1'b1; idx <= 0; bad <= 1'b0; gap <= 1'b0;
                        t_req <= 1'b1; t_wr_en <= 1'b1; t_addr <= a_of_i; t_wdata <= dat_of(a_of_i, ept); st <= S_WR;
                    end
                end
                // one transaction at a time: on ready drop req, step idx, present the next address a clock later, raise req again
                S_WR: begin
                    if (gap) begin
                        gap <= 1'b0; t_req <= 1'b1;
                    end else if (c1_ready) begin
                        t_req <= 1'b0; idx <= idx + 1'b1; gap <= 1'b1;
                        if (&idx) begin t_wr_en <= 1'b0; gap <= 1'b0; st <= S_RDG; end
                    end
                    if (!t_req) begin t_addr <= a_of_i; t_wdata <= dat_of(a_of_i, ept); end
                end
                S_RDG: begin t_addr <= a_of_i; t_req <= 1'b1; st <= S_RD; end
                S_RD: begin
                    if (gap) begin
                        gap <= 1'b0; t_req <= 1'b1;
                    end else if (c1_ready) begin
                        if (!c1_rd_valid || c1_rd_data != dat_of(t_addr, ept)) bad <= 1'b1;
                        t_req <= 1'b0; idx <= idx + 1'b1; gap <= 1'b1;
                        if (&idx) begin gap <= 1'b0; st <= S_REC; end
                    end
                    if (!t_req) t_addr <= a_of_i;
                end
                S_REC: begin
                    ctl_rst_n <= 1'b0; ept <= ept + 7'd1;
                    cal_mask[pt[4:0]] <= !bad;
                    if (!bad) cal_ok <= 1'b1;
                    shn <= STEP; st <= S_SHIFT;
                end
                // advance the chip clock by STEP fine steps (one PSEN at a time, each acknowledged by PSDONE)
                S_SHIFT: begin
                    if (shn == 10'd0) begin
                        rcnt <= 8'd0;
                        if (pt == NPTS - 1) begin pt <= 6'd0; ej <= 7'd0; run_len <= 6'd0; best_len <= 6'd0; st <= S_EVAL; end
                        else begin pt <= pt + 6'd1; st <= S_RST; end
                    end else begin
                        psen <= 1'b1; shn <= shn - 10'd1; st <= S_SHW;
                    end
                end
                S_SHW: if (psdone) st <= S_SHIFT;
                // longest circular run of passing points: scan the mask twice
                S_EVAL: begin
                    if (ebit) begin
                        if (run_len == 6'd0) run_st <= {1'b0, ej[4:0]};
                        if (run_len != NPTS) begin
                            run_len <= run_len + 6'd1;
                            if (run_len + 6'd1 > best_len) begin best_len <= run_len + 6'd1; best_st <= (run_len == 6'd0) ? {1'b0, ej[4:0]} : run_st; end
                        end
                    end else run_len <= 6'd0;
                    ej <= ej + 7'd1;
                    if (ej == 2 * NPTS - 1) st <= S_MOVE;
                end
                S_MOVE: begin
                    // centre of the best run; with no passing point stay at point 0 (the player will then report CRC errors)
                    cal_pt <= (best_len == 6'd0) ? 5'd0 : best_st[4:0] + ((best_len - 6'd1) >> 1);
                    shn    <= (best_len == 6'd0) ? 10'd0 : ((best_st[4:0] + ((best_len - 6'd1) >> 1)) & 5'h1F) * STEP;
                    st     <= S_MOVEW;
                end
                S_MOVEW: begin
                    if (shn == 10'd0) begin rcnt <= 8'd0; st <= S_HAND; end
                    else if (!psen && st == S_MOVEW && rcnt == 8'd0) begin psen <= 1'b1; shn <= shn - 10'd1; rcnt <= 8'd1; end
                    else if (psdone) rcnt <= 8'd0;
                end
                // hand the controller to the player: one more reset, then its init and the player's requests
                S_HAND: begin
                    rcnt <= rcnt + 8'd1; ctl_rst_n <= 1'b0;
                    if (rcnt == 8'd255) begin ctl_rst_n <= 1'b1; cal_done <= 1'b1; st <= S_DONE; end
                end
                S_DONE: ;
                default: st <= S_START;
            endcase
        end
    end
endmodule
