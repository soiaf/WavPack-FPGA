// SPDX-License-Identifier: BSD-3-Clause
// m5_top.v   ULX3S top level: PLLs, UART bridge, m5_core, jack and I2S pins
//
// Verify mode (rate 0 in CONFIG) returns the decoded words as SAMPLES frames; PLAY mode plays them (see m5_play.v). Run m5_host on the PC (README_M5.md).
// btn[0] = reset (active low). LEDs: 0 PLL locked; 1 running (START seen); 2 playing (PLAY) / decoder busy (verify); 3 a frame was dropped;
// 4 UART error (rx overflow / framing); 5 BLOCK_DONE with flags != 0 or a CONFIG refused; 6 overflow seen or the consumer underran;
// 7 playback finished (PLAY) / end of stream, all blocks done and FIFO empty (verify).
module m5_top #(
    parameter FIFO_AW        = 16,
    parameter NS_LOG2        = 5,
    parameter SF_AW          = 12,
    parameter RX_TIMEOUT     = 250000,
    parameter STATUS_PERIOD  = 250000,
    parameter FAMILY         = 192,
    parameter MAIN37         = 1,
    parameter RING_AW        = 13,
    parameter START_FILL     = 4096,
    parameter SD_FIFO        = 1,
    parameter SD_RING_AW     = 22,
    parameter SD_CPHASE_ADD  = 6,       // SDRAM chip clock phase at 37.5 MHz (centre of the measured window)
    parameter SD_FPHASE      = 4
) (
    input  wire       clk_25mhz,
    input  wire [6:0] btn,
    output wire [7:0] led,
    input  wire       ftdi_txd,
    output wire       ftdi_rxd,
    output wire [25:24] gp,
    output wire [24:24] gn,
    output wire [3:0] audio_l,
    output wire [3:0] audio_r,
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

    localparam UART_CLK_FREQ = 24_000_000;
    localparam UART_BAUD     = 3_000_000;

    wire pll_clk_25_unused, clk_24, clk_37p5, clk_sd, pll_locked_a;
    pll_25_24_37p5_sd #(.SD_CPHASE_ADD(SD_CPHASE_ADD), .SD_FPHASE(SD_FPHASE)) u_pll (
        .clki(clk_25mhz), .clk_25(pll_clk_25_unused), .clk_24(clk_24),
        .clk_37p5(clk_37p5), .clk_sd(clk_sd), .locked(pll_locked_a)
    );
    wire clk_aud, pll_clk_aud_fb_unused, pll_locked_b;
    pll_audio_fam #(.FAMILY(FAMILY)) u_pll_aud (
        .clki(clk_25mhz), .clk_25(pll_clk_aud_fb_unused), .clk_aud(clk_aud), .locked(pll_locked_b)
    );
    wire pll_locked = pll_locked_a & pll_locked_b;
    wire clk = MAIN37 ? clk_37p5 : clk_25mhz;
    wire rst_async_n = btn[0] & pll_locked;
    reg [2:0] rst_m = 3'b000;
    always @(posedge clk or negedge rst_async_n) begin
        if (!rst_async_n) rst_m <= 3'b000; else rst_m <= {rst_m[1:0], 1'b1};
    end
    wire rst_n = rst_m[2];
    reg [2:0] rst_24 = 3'b000;
    always @(posedge clk_24 or negedge rst_async_n) begin
        if (!rst_async_n) rst_24 <= 3'b000; else rst_24 <= {rst_24[1:0], 1'b1};
    end
    wire rst_n_24 = rst_24[2];
    reg [2:0] rst_a = 3'b000;
    always @(posedge clk_aud or negedge rst_async_n) begin
        if (!rst_async_n) rst_a <= 3'b000; else rst_a <= {rst_a[1:0], 1'b1};
    end
    wire rst_aud_n = rst_a[2];

    wire [7:0] br_rx_data, br_tx_data;
    wire       br_rx_valid, br_tx_send, br_tx_busy;
    wire       st_rx_ovf, st_tx_ovf, st_ferr, st_txfull;
    uart_cdc_bridge #(.UART_CLK_FREQ(UART_CLK_FREQ), .BAUD_RATE(UART_BAUD), .SAMPLE_ADJ(1)) u_bridge (
        .clk_uart(clk_24), .rst_n_uart(rst_n_24), .clk(clk), .rst_n(rst_n),
        .rxd(ftdi_txd), .txd(ftdi_rxd),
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

    // ---------------- jack volume: CONTROL cmd 6, btn[3] louder, btn[4] quieter; btn[1] = 1 kHz test tone ----------------
    localparam [4:0] VOL_DEFAULT = 5'd5;
    localparam [4:0] VOL_MAX_ATT = 5'd23;
    reg [4:0] vol = VOL_DEFAULT;
    wire       vol_set_ev;
    wire [4:0] vol_set_val;
    reg [1:0]  bs3, bs4, bs1;
    reg [15:0] bc3, bc4, bc1;
    reg        bd3, bd4, tone_en;
    always @(posedge clk) begin
        if (!rst_n) begin
            vol <= VOL_DEFAULT; bs3 <= 2'b00; bs4 <= 2'b00; bs1 <= 2'b00; bc3 <= 16'd0; bc4 <= 16'd0; bc1 <= 16'd0; bd3 <= 1'b0; bd4 <= 1'b0; tone_en <= 1'b0;
        end else begin
            bs3 <= {bs3[0], btn[3]}; bs4 <= {bs4[0], btn[4]}; bs1 <= {bs1[0], btn[1]};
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
            wire ctl_sd_clk;
            sdram_ctrl #(
                .CLK_FREQ_HZ(MAIN37 ? 37_500_000 : 25_000_000),
                .CAS_WAIT_TOTAL(2),
                .INIT_WAIT_CYCLES(MAIN37 ? 7500 : 2500),
                .WORKAROUND_DQ0_INVERT_ON_READ(0)
            ) u_sdram (
                .clk(clk), .rst_n(rst_n),
                .sd_data(sdram_d), .sd_addr(sdram_a), .sd_dqm(sdram_dqm), .sd_ba(sdram_ba),
                .sd_cs(sdram_csn), .sd_we(sdram_wen), .sd_ras(sdram_rasn), .sd_cas(sdram_casn),
                .sd_cke(sdram_cke), .sd_clk(ctl_sd_clk),
                .ch0_req(sd2_req), .ch0_wr_en(sd2_wr_en), .ch0_addr(sd2_addr), .ch0_wr_data(sd2_wr_data), .ch0_wr_mask(sd2_wr_mask),
                .ch0_ready(sd2_ready), .ch0_rd_valid(sd2_rd_valid), .ch0_rd_data(sd2_rd_data),
                .ch1_req(sd_req), .ch1_wr_en(sd_wr_en), .ch1_addr(sd_addr), .ch1_wr_data(sd_wr_data), .ch1_wr_mask(sd_wr_mask),
                .ch1_ready(sd_ready), .ch1_rd_valid(sd_rd_valid), .ch1_rd_data(sd_rd_data)
            );
            if (MAIN37) begin : g_oddr
                // chip clock: PLL output with a fixed phase, through an I/O register (deterministic, measured window centre)
                ODDRX1F u_sdclk (.D0(1'b1), .D1(1'b0), .SCLK(clk_sd), .RST(1'b0), .Q(sdram_clk));
            end else begin : g_inv
                assign sdram_clk = ctl_sd_clk;
            end
        end else begin : g_park
            assign sdram_d = 16'bz; assign sdram_a = 13'd0; assign sdram_dqm = 2'b11; assign sdram_ba = 2'b00;
            assign sdram_csn = 1'b1; assign sdram_wen = 1'b1; assign sdram_rasn = 1'b1; assign sdram_casn = 1'b1;
            assign sdram_cke = 1'b0; assign sdram_clk = 1'b0;
            assign sd_ready = 1'b0; assign sd_rd_valid = 1'b0; assign sd_rd_data = 16'd0;
            assign sd2_ready = 1'b0; assign sd2_rd_valid = 1'b0; assign sd2_rd_data = 16'd0;
        end
    endgenerate

    wire play_en, play_done, under_seen, play_mode, cfg_refused;
    m5_core #(.FIFO_AW(FIFO_AW), .NS_LOG2(NS_LOG2), .RX_TIMEOUT(RX_TIMEOUT), .STATUS_PERIOD(STATUS_PERIOD), .SF_AW(SF_AW),
              .FAMILY(FAMILY), .RING_AW(RING_AW), .START_FILL(START_FILL), .SD_FIFO(SD_FIFO), .SD_RING_AW(SD_RING_AW)) u_core (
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
        .clk_aud(clk_aud), .rst_aud_n(rst_aud_n), .clk_dsd(1'b0), .rst_dsd_n(1'b0), .i2s_bck(gp[24]), .i2s_lrck(gn[24]), .i2s_sdata(gp[25]),
        .vol(vol), .tone_en(tone_en), .dac_l(audio_l), .dac_r(audio_r), .vol_set_ev(vol_set_ev), .vol_set_val(vol_set_val),
        .play_en_o(play_en), .play_done_o(play_done), .under_seen_o(under_seen), .play_mode_o(play_mode), .cfg_refused_o(cfg_refused),
        .sd_req(sd_req), .sd_wr_en(sd_wr_en), .sd_addr(sd_addr), .sd_wr_data(sd_wr_data), .sd_wr_mask(sd_wr_mask),
        .sd_ready(sd_ready), .sd_rd_valid(sd_rd_valid), .sd_rd_data(sd_rd_data),
        .sd2_req(sd2_req), .sd2_wr_en(sd2_wr_en), .sd2_addr(sd2_addr), .sd2_wr_data(sd2_wr_data), .sd2_wr_mask(sd2_wr_mask),
        .sd2_ready(sd2_ready), .sd2_rd_valid(sd2_rd_valid), .sd2_rd_data(sd2_rd_data),
        .rate_req_tgl(), .rate_req_code(), .rate_ack_tgl(1'b0), .fam_sel()
    );

    reg dropped_seen, bd_bad_seen, ovf_seen;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin dropped_seen <= 1'b0; bd_bad_seen <= 1'b0; ovf_seen <= 1'b0; end
        else begin
            if (drop_ev) dropped_seen <= 1'b1;
            if (bd_valid && bd_flags != 8'd0) bd_bad_seen <= 1'b1;
            if (bd_ovf | sf_ovf | st_tx_ovf) ovf_seen <= 1'b1;
        end
    end
    assign led[0] = pll_locked;
    assign led[1] = (state == 2'd1) || (state == 2'd3);
    assign led[2] = play_mode ? (play_en & ~play_done) : dec_busy;
    assign led[3] = dropped_seen;
    assign led[4] = st_rx_ovf | st_ferr;
    assign led[5] = bd_bad_seen | cfg_refused;
    assign led[6] = ovf_seen | under_seen;
    assign led[7] = play_mode ? play_done : ((state == 2'd3) && !dec_busy && (fifo_fill == 0));
endmodule
