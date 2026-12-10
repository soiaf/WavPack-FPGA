// SPDX-License-Identifier: BSD-3-Clause
// edge_a7_top.v   Edge Artix-7 (XC7A100T-FTG256) top level: the M5 player of m5_top.v on this board
//
// Everything below m5_core is the ULX3S design unchanged; this file only replaces the board layer (reference 17.1):
//   clocks      clocks_a7.v: two MMCMs from the 50 MHz oscillator, same frequencies as on the ULX3S
//   SDRAM clock ODDR (was ODDRX1F); phase SD_PHASE, to be measured with sdram_sweep_top.v
//   UART        the board's FT2232H at UART_BAUD (12 Mbaud by default; 8, 6, 3 also exact on it); the UART runs from 120 MHz (clocks_a7.v)
//   jack        one RC-filtered pin per channel: audio_jack runs its 1-bit modulator (JACK_BITS = 1)
//   I2S         i2s_bck / i2s_lrck / i2s_din on the expansion header, for an external DAC (as gp[24]/gn[24]/gp[25] on the ULX3S)
//   buttons     5 push buttons; polarity learned at power-up by btn_polarity.v (BTN_POLARITY: the vendor's manual and board file
//               disagree). btn[0] reset (BTNC), btn[1] 1 kHz test tone, btn[3] volume up (louder), btn[4] volume down; btn[2] unused.
//   7-segment   not used; its segment lines are SDRAM A5..A12 on this board, so the digit enables (seg_an) are held off
//   LEDs        led[7:0] exactly as on the ULX3S (reference 9.7); led[12:8] volume attenuation (binary, 0 = loudest),
//               led[13] test tone on, led[14] audio-clock heartbeat (about 1.5 Hz), led[15] design held in reset.
// Internal names (clk, clk_aud, rst_n, rst_aud_n, vol, tone_en, vol_set_ev, u_core) match m5_top.v, so the testbench checks carry over.
// Default SDRAM phase; the open-source build passes it as a define (-DEDGE_SD_PHASE=...) because yosys's chparam cannot set a
// real-valued parameter. Vivado sets the SD_PHASE parameter itself (-generic).
`ifndef EDGE_SD_PHASE
`define EDGE_SD_PHASE 157.5
`endif
module edge_a7_top #(
    parameter FIFO_AW        = 16,
    parameter NS_LOG2        = 5,
    parameter SF_AW          = 12,
    parameter RX_TIMEOUT     = 250000,
    parameter STATUS_PERIOD  = 250000,
    parameter FAMILY         = 192,
    parameter MAIN37         = 1,
    parameter SD_CAS         = 2,   // SDRAM read capture (sdram_ctrl CAS_WAIT_TOTAL): 2 measured at 37.5 MHz; 75 MHz needs its own sweep
    parameter RING_AW        = 13,
    parameter START_FILL     = 4096,
    parameter SD_FIFO        = 1,
    parameter SD_RING_AW     = 22,
    parameter real SD_PHASE  = `EDGE_SD_PHASE,  // SDRAM chip clock phase in degrees (MAIN37=1); measure with sdram_sweep_top.v
    parameter BTN_POLARITY   = 2,       // 2 = learn each button's idle level at power-up, 0 = active high, 1 = active low
    parameter BTN_LEARN_LOG2 = 16,      // learning time 2^N clocks of the 24 MHz clock (simulation uses less)
    parameter SEG_AN_OFF     = 0,       // digit-enable level that turns a 7-segment digit OFF: 0 on the test board (1, from the vendor manual, leaves them lit)
    parameter I2S_EXACT      = 0,       // 1: exact clock division at f_aud / (256 x {1,2,4,8}) for an MCLK-clocked DAC on i2s_mclk (Pmod I2S2)       // level that turns a 7-segment digit off (the segment lines are shared with SDRAM A5..A12)
    parameter UART_BAUD      = 12_000_000  // PC link: 12 (default), 8, 6 or 3 Mbaud (the FT2232H's exact rates; the UART runs from 120 MHz). The host must
                                           // use the same rate (m5_host --baud)
) (
    input  wire        clk_50mhz,
    input  wire [4:0]  btn,
    output wire [15:0] led,
    output wire [3:0]  seg_an,        // 7-segment digit enables, held off
    input  wire        uart_rx,       // from the FT2232H (its TXD)
    output wire        uart_tx,       // to the FT2232H (its RXD)
    output wire        i2s_bck,
    output wire        i2s_lrck,
    output wire        i2s_din,
    output wire        i2s_mclk,      // half the audio master clock (FAMILY 44: 11.29 MHz = 256 x 44.1 kHz), for DACs without clock recovery
    output wire        audio_l,
    output wire        audio_r,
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

    localparam UART_CLK_FREQ = 120_000_000;
    generate
        if (UART_CLK_FREQ % UART_BAUD != 0 || UART_CLK_FREQ / UART_BAUD < 8) begin : g_bad_baud
            // deliberate elaboration error: the UART needs an exact divider of at least 8 clocks per bit
            UART_BAUD_must_divide_120MHz_by_8_or_more u_error ();
        end
    endgenerate

    wire clk, clk_24, clk_uart, clk_sd, clk_aud, clk_dsd, pll_locked;
    clocks_a7 #(.FAMILY(FAMILY), .MAIN37(MAIN37), .SD_PHASE(MAIN37 ? SD_PHASE : 180.0)) u_clocks (
        .clk_50(clk_50mhz), .clk_main(clk), .clk_24(clk_24), .clk_uart(clk_uart), .clk_sd(clk_sd), .clk_aud(clk_aud), .clk_dsd(clk_dsd), .locked(pll_locked)
    );

    // pressed = 1 from here on
    wire [4:0] bp;
    wire       btn_ready;
    btn_polarity #(.N(5), .POLARITY(BTN_POLARITY), .LEARN_LOG2(BTN_LEARN_LOG2)) u_btn (.clk(clk_24), .btn(btn), .pressed(bp), .ready(btn_ready));

    // The asynchronous reset of every domain's reset synchroniser comes from ONE flip-flop (clk_24): button 0, the button idle
    // levels known, and the MMCM lock (synchronised) combined there. Before it was a LUT of those signals driving the
    // CLR / PRE pins directly (Vivado LUTAR-1 / report_cdc CDC-7, CDC-10: a LUT may glitch and reset the design). The flip-flop
    // starts at 0 (in reset) at configuration, and clk_24 runs only once its MMCM does.
    (* ASYNC_REG = "TRUE" *) reg [1:0] lk24 = 2'b00;
    reg rst_async_q = 1'b0;
    always @(posedge clk_24) begin
        lk24 <= {lk24[0], pll_locked};
        rst_async_q <= ~bp[0] & lk24[1] & btn_ready;
    end
    wire rst_async_n = rst_async_q;
    (* ASYNC_REG = "TRUE" *) reg [2:0] rst_m = 3'b000;
    always @(posedge clk or negedge rst_async_n) begin
        if (!rst_async_n) rst_m <= 3'b000; else rst_m <= {rst_m[1:0], 1'b1};
    end
    // Main reset (about 3,900 clear pins): with RST_BUFG (Edge builds) an active-high copy of rst_m[2] drives a BUFG and
    // rst_n = ~BUFG, so the clears hang on the global net; on general routing the release missed 75 MHz (Vivado).
    (* ASYNC_REG = "TRUE" *) reg rst_mh = 1'b1;       // = ~rst_m[2] (the synchroniser's last stage, inverted)
    always @(posedge clk or negedge rst_async_n) begin
        if (!rst_async_n) rst_mh <= 1'b1; else rst_mh <= ~rst_m[1];
    end
    wire rst_mg;
`ifdef RST_BUFG
    BUFG u_rst_bufg (.I(rst_mh), .O(rst_mg));
`else
    assign rst_mg = rst_mh;
`endif
    wire rst_n = ~rst_mg;
    (* ASYNC_REG = "TRUE" *) reg [2:0] rst_u = 3'b000;
    always @(posedge clk_uart or negedge rst_async_n) begin
        if (!rst_async_n) rst_u <= 3'b000; else rst_u <= {rst_u[1:0], 1'b1};
    end
    wire rst_n_uart = rst_u[2];
    (* ASYNC_REG = "TRUE" *) reg [2:0] rst_a = 3'b000;
    always @(posedge clk_aud or negedge rst_async_n) begin
        if (!rst_async_n) rst_a <= 3'b000; else rst_a <= {rst_a[1:0], 1'b1};
    end
    wire rst_aud_n = rst_a[2];
    (* ASYNC_REG = "TRUE" *) reg [2:0] rst_d = 3'b000;
    always @(posedge clk_dsd or negedge rst_async_n) begin
        if (!rst_async_n) rst_d <= 3'b000; else rst_d <= {rst_d[1:0], 1'b1};
    end
    wire rst_dsd_n = rst_d[2];

    wire [7:0] br_rx_data, br_tx_data;
    wire       br_rx_valid, br_tx_send, br_tx_busy;
    wire       st_rx_ovf, st_tx_ovf, st_ferr, st_txfull;
    uart_cdc_bridge #(.UART_CLK_FREQ(UART_CLK_FREQ), .BAUD_RATE(UART_BAUD), .SAMPLE_ADJ(1)) u_bridge (
        .clk_uart(clk_uart), .rst_n_uart(rst_n_uart), .clk(clk), .rst_n(rst_n),
        .rxd(uart_rx), .txd(uart_tx),
        .rx_data(br_rx_data), .rx_valid(br_rx_valid),
        .tx_data(br_tx_data), .tx_send(br_tx_send), .tx_busy(br_tx_busy),
        .st_rx_ovf(st_rx_ovf), .st_tx_ovf(st_tx_ovf), .st_ferr(st_ferr), .st_txfull(st_txfull)
    );

    wire [31:0] consumed_bytes, descs_consumed, data_crc, desc_crc, frames_ok, frames_bad, drop_seq, drop_ovf;
    wire [1:0]  state;
    wire [FIFO_AW:0] fifo_fill, fifo_free;
    wire [15:0] expected_seq;
    wire        drop_ev, bd_valid, out_valid, dec_busy, bd_ovf, sf_ovf;
    wire [7:0]  bd_flags;
    wire [31:0] bd_index, bd_crc, bd_frames, max_chunk_clks, work_clks;
    wire        chunk_ev, dq_space;
    wire [12:0] chunk_bytes;
    wire [SF_AW:0] sf_count;

    // ---------------- jack volume: CONTROL cmd 6, btn[3] louder, btn[4] quieter; btn[1] = 1 kHz test tone (as m5_top.v) ----------------
    localparam [4:0] VOL_DEFAULT = 5'd5;
    localparam [4:0] VOL_MAX_ATT = 5'd23;
    reg [4:0] vol = VOL_DEFAULT;
    wire       vol_set_ev;
    wire [4:0] vol_set_val;
    (* ASYNC_REG = "TRUE" *) reg [1:0] bs3, bs4, bs1;   // 2-flop synchronisers of the buttons (clk_24 -> main)
    reg [15:0] bc3, bc4, bc1;
    reg        bd3, bd4, tone_en;
    always @(posedge clk) begin
        if (!rst_n) begin
            vol <= VOL_DEFAULT; bs3 <= 2'b00; bs4 <= 2'b00; bs1 <= 2'b00; bc3 <= 16'd0; bc4 <= 16'd0; bc1 <= 16'd0; bd3 <= 1'b0; bd4 <= 1'b0; tone_en <= 1'b0;
        end else begin
            bs3 <= {bs3[0], bp[3]}; bs4 <= {bs4[0], bp[4]}; bs1 <= {bs1[0], bp[1]};
            bc3 <= (bs3[1] == bd3) ? 16'd0 : bc3 + 16'd1;  if (bc3 == 16'hFFFF) bd3 <= bs3[1];
            bc4 <= (bs4[1] == bd4) ? 16'd0 : bc4 + 16'd1;  if (bc4 == 16'hFFFF) bd4 <= bs4[1];
            bc1 <= (bs1[1] == tone_en) ? 16'd0 : bc1 + 16'd1;  if (bc1 == 16'hFFFF) tone_en <= bs1[1];
            if (vol_set_ev) vol <= vol_set_val;
            if (bc3 == 16'hFFFF && !bd3 && bs3[1] && vol != 5'd0)          vol <= vol - 5'd1;
            if (bc4 == 16'hFFFF && !bd4 && bs4[1] && vol != VOL_MAX_ATT)   vol <= vol + 5'd1;
        end
    end

    // ---------------- SDRAM ----------------
    wire        sd_req, sd_wr_en, sd_ready, sd_rd_valid;
    wire [22:0] sd_addr;
    wire [15:0] sd_wr_data, sd_rd_data;
    wire [1:0]  sd_wr_mask;
    wire        sd2_req, sd2_wr_en, sd2_ready, sd2_rd_valid;     // FIFO 2 (correction files) on channel 0
    wire [22:0] sd2_addr;
    wire [15:0] sd2_wr_data, sd2_rd_data;
    wire [1:0]  sd2_wr_mask;
    generate
        if (SD_FIFO != 0) begin : g_sdram
            wire ctl_sd_clk_unused;
            sdram_ctrl #(
                .CLK_FREQ_HZ(MAIN37 == 2 ? 75_000_000 : MAIN37 ? 37_500_000 : 25_000_000),
                .CAS_WAIT_TOTAL(SD_CAS),
                .INIT_WAIT_CYCLES(MAIN37 == 2 ? 15000 : MAIN37 ? 7500 : 2500),
                // 75 MHz: 3 clocks = 40 ns is below a typical tRFC (60-70 ns), so 6 (80 ns); the other counts stay >= 40 ns
                .REFRESH_CYCLES(MAIN37 == 2 ? 6 : 3),
                .WORKAROUND_DQ0_INVERT_ON_READ(0)
            ) u_sdram (
                .clk(clk), .rst_n(rst_n),
                .sd_data(sdram_d), .sd_addr(sdram_a), .sd_dqm(sdram_dqm), .sd_ba(sdram_ba),
                .sd_cs(sdram_csn), .sd_we(sdram_wen), .sd_ras(sdram_rasn), .sd_cas(sdram_casn),
                .sd_cke(sdram_cke), .sd_clk(ctl_sd_clk_unused),
                .ch0_req(sd2_req), .ch0_wr_en(sd2_wr_en), .ch0_addr(sd2_addr), .ch0_wr_data(sd2_wr_data), .ch0_wr_mask(sd2_wr_mask),
                .ch0_ready(sd2_ready), .ch0_rd_valid(sd2_rd_valid), .ch0_rd_data(sd2_rd_data),
                .ch1_req(sd_req), .ch1_wr_en(sd_wr_en), .ch1_addr(sd_addr), .ch1_wr_data(sd_wr_data), .ch1_wr_mask(sd_wr_mask),
                .ch1_ready(sd_ready), .ch1_rd_valid(sd_rd_valid), .ch1_rd_data(sd_rd_data)
            );
            // chip clock: MMCM output with a fixed phase through the I/O DDR register (deterministic, as ODDRX1F on the ULX3S).
            // Both builds use it: at 25 MHz clk_sd is the 180-degree copy, i.e. the inverted clock the ULX3S drives from fabric.
            ODDR #(.DDR_CLK_EDGE("OPPOSITE_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) u_sdclk (
                .Q(sdram_clk), .C(clk_sd), .CE(1'b1), .D1(1'b1), .D2(1'b0), .R(1'b0), .S(1'b0)
            );
        end else begin : g_park
            assign sdram_d = 16'bz; assign sdram_a = 13'd0; assign sdram_dqm = 2'b11; assign sdram_ba = 2'b00;
            assign sdram_csn = 1'b1; assign sdram_wen = 1'b1; assign sdram_rasn = 1'b1; assign sdram_casn = 1'b1;
            assign sdram_cke = 1'b0; assign sdram_clk = 1'b0;
            assign sd_ready = 1'b0; assign sd_rd_valid = 1'b0; assign sd_rd_data = 16'd0;
            assign sd2_ready = 1'b0; assign sd2_rd_valid = 1'b0; assign sd2_rd_data = 16'd0;
        end
    endgenerate

    wire play_en, play_done, under_seen, play_mode, cfg_refused;
    // MCLK for an external DAC: half the audio master clock (FAMILY 44: 11.29 MHz = 256 x 44.1 kHz / 128 x 88.2 kHz, both valid
    // CS4344 ratios), from a toggle register in the audio clock domain through an I/O register. Half the frequency of the first try
    // (22.58 MHz), which crackled on long jumper wires. A sample frame is 256 x N audio clocks, so always a whole number of MCLK periods.
    reg mclk_q = 1'b0;
    always @(posedge clk_aud) mclk_q <= ~mclk_q;
    ODDR #(.DDR_CLK_EDGE("OPPOSITE_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) u_mclk (
        .Q(i2s_mclk), .C(clk_aud), .CE(1'b1), .D1(mclk_q), .D2(mclk_q), .R(1'b0), .S(1'b0)
    );
    wire [3:0] jack_l, jack_r;      // JACK_BITS = 1: the modulator bit is [0]
`ifdef SD_REF_SIM
    wire sdc_sck_s, sdc_mosi_s, sdc_cs_s, sdc_miso_s;     // the testbench forces sdc_miso_s from its card model
`endif
    // RX_TIMEOUT / STATUS_PERIOD are in main clocks: doubled at 75 MHz so the times stay those of the 37.5 MHz build
    m5_core #(.FIFO_AW(FIFO_AW), .NS_LOG2(NS_LOG2), .RX_TIMEOUT(MAIN37 == 2 ? 2 * RX_TIMEOUT : RX_TIMEOUT),
              .STATUS_PERIOD(MAIN37 == 2 ? 2 * STATUS_PERIOD : STATUS_PERIOD), .SF_AW(SF_AW),
              .FAMILY(FAMILY), .RING_AW(RING_AW), .START_FILL(START_FILL), .SD_FIFO(SD_FIFO), .SD_RING_AW(SD_RING_AW),
              .JACK_BITS(1), .NATIVE(1), .I2S_EXACT(I2S_EXACT), .DSD256(MAIN37 == 2)
`ifdef SD_REF_SIM
              // simulation only (common/sim/sim_ref_tests.py): the microSD card reader of the Tang standalone player, with the
              // testbench's card model on these wires (the Edge board has no card on these pins)
              , .REF(1), .SDC_SLOW_HALF(8'd47), .SDC_FAST_HALF(8'd2), .SDC_RETRY(32'd3750)
`endif
              ) u_core (
        .clk(clk), .rst_n(rst_n),
        .rx_valid(br_rx_valid), .rx_data(br_rx_data),
        .tx_data(br_tx_data), .tx_send(br_tx_send), .tx_busy(br_tx_busy),
        .flags_ext5({st_txfull, pll_locked, st_ferr, st_tx_ovf, st_rx_ovf}),
        .consumed_bytes(consumed_bytes), .descs_consumed(descs_consumed),
        .data_crc(data_crc), .desc_crc(desc_crc), .state(state), .fifo_fill(fifo_fill),
        .expected_seq(expected_seq), .frames_ok(frames_ok), .frames_bad(frames_bad),
        .drop_seq(drop_seq), .drop_ovf(drop_ovf), .drop_ev_o(drop_ev),
        .bd_valid(bd_valid), .out_valid(out_valid), .bd_index(bd_index), .bd_flags(bd_flags), .bd_crc(bd_crc), .bd_frames(bd_frames),
        .chunk_ev(chunk_ev), .chunk_bytes(chunk_bytes), .max_chunk_clks(max_chunk_clks), .work_clks(work_clks),
        .dec_busy(dec_busy), .fifo_free_o(fifo_free), .dq_has_space_o(dq_space),
        .sf_count(sf_count), .bd_ovf(bd_ovf), .sf_ovf(sf_ovf),
        .clk_aud(clk_aud), .rst_aud_n(rst_aud_n), .clk_dsd(clk_dsd), .rst_dsd_n(rst_dsd_n), .i2s_bck(i2s_bck), .i2s_lrck(i2s_lrck), .i2s_sdata(i2s_din),
        .vol(vol), .tone_en(tone_en), .dac_l(jack_l), .dac_r(jack_r), .vol_set_ev(vol_set_ev), .vol_set_val(vol_set_val),
        .play_en_o(play_en), .play_done_o(play_done), .under_seen_o(under_seen), .play_mode_o(play_mode), .cfg_refused_o(cfg_refused),
        .sd_req(sd_req), .sd_wr_en(sd_wr_en), .sd_addr(sd_addr), .sd_wr_data(sd_wr_data), .sd_wr_mask(sd_wr_mask),
        .sd_ready(sd_ready), .sd_rd_valid(sd_rd_valid), .sd_rd_data(sd_rd_data),
        .sd2_req(sd2_req), .sd2_wr_en(sd2_wr_en), .sd2_addr(sd2_addr), .sd2_wr_data(sd2_wr_data), .sd2_wr_mask(sd2_wr_mask),
        .sd2_ready(sd2_ready), .sd2_rd_valid(sd2_rd_valid), .sd2_rd_data(sd2_rd_data),
        .rate_req_tgl(), .rate_req_code(), .rate_ack_tgl(1'b0), .fam_sel()
`ifdef SD_REF_SIM
        , .sdc_sck(sdc_sck_s), .sdc_mosi(sdc_mosi_s), .sdc_cs(sdc_cs_s), .sdc_miso(sdc_miso_s)
`endif
    );
    assign audio_l = jack_l[0];
    assign audio_r = jack_r[0];

    reg dropped_seen, bd_bad_seen, ovf_seen;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin dropped_seen <= 1'b0; bd_bad_seen <= 1'b0; ovf_seen <= 1'b0; end
        else begin
            if (drop_ev) dropped_seen <= 1'b1;
            if (bd_valid && bd_flags != 8'd0) bd_bad_seen <= 1'b1;
            if (bd_ovf | sf_ovf | st_tx_ovf) ovf_seen <= 1'b1;
        end
    end
    // audio-clock heartbeat: bit 24 of a free-running counter (49.17 MHz / 2^25 = 1.5 Hz)
    reg [24:0] hb = 25'd0;
    always @(posedge clk_aud) hb <= hb + 25'd1;

    assign led[0]     = pll_locked;
    assign led[1]     = (state == 2'd1) || (state == 2'd3);
    assign led[2]     = play_mode ? (play_en & ~play_done) : dec_busy;
    assign led[3]     = dropped_seen;
    assign led[4]     = st_rx_ovf | st_ferr;
    assign led[5]     = bd_bad_seen | cfg_refused;
    assign led[6]     = ovf_seen | under_seen;
    assign led[7]     = play_mode ? play_done : ((state == 2'd3) && !dec_busy && (fifo_fill == 0));
    assign led[12:8]  = vol;
    assign led[13]    = tone_en;
    assign led[14]    = hb[24];
    assign led[15]    = ~rst_n;
    assign seg_an     = {4{SEG_AN_OFF[0]}};
endmodule
