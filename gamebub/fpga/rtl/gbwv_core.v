// SPDX-License-Identifier: CERN-OHL-S-2.0
// gbwv_core.v   Game Bub WavPack player: the Verilog body of the Game Bub core
// (the Chisel wrapper gamebub/fpga/chisel/WavPlayerCore.scala binds it as a black box). It turns the Game Bub into an m5_host
// board: the MCU (ESP32-S3) moves the PC's USB serial bytes in and out through the host bus, and the player is m5_core
// (common/rtl, BSD, unchanged in function) with the Game Bub's own DAC.
//
// Clocks (all from the 50 MHz input):
//   MMCM P  exactly the boot core's (HandheldBoot): VCO 50 / 3 x 56.375 = 939.583 MHz; system /56 = 16.78 MHz (the platform's
//           interfaces and this file's host bridge), display /DISP_DIV, QSPI oversampling /5 = 187.9 MHz.
//   MMCM D  the player: VCO 50 x 18 = 900 MHz; CLKOUT0 /12 = 75.000 MHz main clock (as the Edge board's 75 MHz build), CLKOUT1 /12
//           SDRAM chip clock with dynamic fine phase shift (calibrated at power-up by gbwv_sdcal.v).
//   MMCM A44 50 / 3 x 60.625 / 22.375 = 45.158 MHz (-2 ppm), MMCM A48 50 x 14.5 / 14.75 = 49.153 MHz (+10 ppm): the two audio clock
//           families, chosen by a glitch-free BUFGMUX_CTRL from m5_play's fam_sel (DUAL mode). A sample frame is 256 x N audio
//           clocks; MCLK = audio clock / 2, so MCLK / fs = 128 x N (N = 1 at 176.4 / 192 kHz ... 32 at 6 kHz).
//
// Host bus (the platform's HostV0.mem, system clock; an access is held `enable`, acknowledged by `done` one clock later; the core
// sees every address below 0xF100_0000 except what the framework reserves):
//   0x0000_0000 W  RX_PORT    link bytes to the player (8-bit writes): exactly the bytes the Edge board's UART delivered. The port
//                             is the whole window 0x0000_0000 .. 0x0000_7FFF, so bursts work with or without auto-increment.
//   0x0000_8000 R  RX_FREE    free bytes in the 4 KB RX FIFO (write at most this many)
//   0x0001_0000 R  TX_PORT    uplink bytes (8-bit reads; window 0x0001_0000 .. 0x0001_7FFF), at most TX_READ_LIMIT of them
//   0x0001_8000 R  TX_COUNT   uplink bytes waiting (4 KB FIFO)
//   0x0001_8004 W  TX_READ_LIMIT  bytes the next TX_PORT reads may take (the QSPI receiver prefetches reads; as the boot core)
//   0x0002_0000 R  DAC_REQ    [31] request toggle, [30] family (1 = 48 kHz family), [29] pending (request not acknowledged),
//                             [4:0] N - 1: fs = (family ? 49.152 : 45.1584) MHz / (256 x N); MCLK / fs = 128 x N
//   0x0002_0004 W  DAC_ACK    [31] = the request toggle the DAC has been programmed for (playback holds until then)
//   0x0002_0008 R  ID         0x5750_0002 ('WP', interface version 2: the cover; version 1 had none)
//   0x0002_000C R  STATUS     [0] player clocks locked, [1] audio clocks locked, [2] SDRAM calibrated, [3] calibration found a window,
//                             [12:8] chosen phase point, [16] RX FIFO overflowed (sticky), [17] player in reset
//   0x0002_0010 R  CAL_MASK   SDRAM phase points that passed (bit p = p x 1/32 of a 75 MHz period)
//   0x0002_0014 R  LINK       one read per firmware pass: [31] DAC request pending, [28:16] RX_FREE, [12:0] TX_COUNT
//   0x0003_0000 W  COVER      the cover's pixels (gbwv_video.v): 16-bit writes, RGB555, pixel i at 0x0003_0000 + 2 x i
//                             (window 0x0003_0000 .. 0x0003_7FFF, 120 x 120 pixels row by row)
//   0x0003_8000 RW COVER_CTRL [0] show the cover (clear it while writing a new one)
//   0x0003_8004 RW COVER_BG   [14:0] the picture's background colour (RGB555), also where the cover is hidden
//   0xF000_0000/4 RW command registers of the framework's core lifecycle (GET_STATUS, SETUP_COMPLETE, CORE_RUN / HALT, ...), as the
//                 Game Boy core answers them; the player itself runs regardless.
module gbwv_core #(
    parameter integer DISP_DIV       = 36,       // display clock divider (from the platform's display driver, see the wrapper)
    parameter integer VID_W          = 180,      // the picture (gbwv_video.v): 180 x 120, scaled by 4 on the panel
    parameter integer VID_H          = 120,
    parameter integer COV            = 120,      // the cover's side
    parameter integer FRAME_CLKS     = 279687,   // system clocks per video frame (60 Hz)
    parameter integer SD_FIFO        = 1,        // 1: SDRAM rings (default), 0: block RAM only
    parameter integer CAL_EN         = 1,
    parameter integer CAL_WORDS_LOG2 = 10,
    parameter integer SD_INIT_WAIT   = 15000,    // SDRAM power-up wait: 200 us at 75 MHz (simulation uses less)
    parameter integer FIFO_AW        = 16,
    parameter integer NS_LOG2        = 5,
    parameter integer SF_AW          = 12,
    parameter integer RING_AW        = 13,
    parameter integer START_FILL     = 4096,
    parameter integer SD_RING_AW     = 22,
    // RX_TIMEOUT (main clocks): a frame whose bytes stop arriving for this long is dropped. The Edge board's UART never pauses
    // inside a frame, so 6.7 ms was enough there; the Game Bub's firmware moves USB bytes in bursts and can pause for longer (the
    // UI redraws over the same bus), which dropped frames mid-way (board, 37 bad frames, 223 sequence drops and 21
    // rewinds on luckynight, still PASS). Over USB nothing is lost in transit, so 0.5 s.
    parameter integer RX_TIMEOUT     = 37_500_000,
    // STATUS_PERIOD: the Edge 75 MHz build's value
    parameter integer STATUS_PERIOD  = 500000,
    parameter integer HOST_AW        = 12        // RX / TX FIFOs: 4 KB each
) (
    input  wire        clock,          // system clock (clk_out_sys, returned by the platform)
    input  wire        reset,          // platform reset, active high, synchronous to `clock`
    input  wire        clk_in_50,
    output wire        clk_out_sys,
    output wire        clk_out_disp,
    output wire        clk_out_spi,
    output wire        clocks_locked,
    // host memory interface
    input  wire        mem_enable,
    input  wire        mem_write,
    input  wire [31:0] mem_address,
    input  wire [31:0] mem_dataWrite,
    output wire        mem_done,
    output reg  [31:0] mem_dataRead,
    // host -> core command channel; core -> host (unused)
    input  wire        cmdh_request,
    output wire        cmdh_busy,
    output wire        cmdh_done,
    output wire        cmdh_error,
    output wire        cmdc_request,
    // video (system clock)
    output wire [4:0]  vid_r,
    output wire [4:0]  vid_g,
    output wire [4:0]  vid_b,
    output wire        vid_de,
    output wire        vid_hblank,
    output wire        vid_vblank,
    // SDRAM (chip 0)
    output wire        sdram_clk,
    output wire        sdram_cke,
    output wire        sdram_cs,
    output wire        sdram_ras,
    output wire        sdram_cas,
    output wire        sdram_we,
    output wire [1:0]  sdram_dqm,
    output wire [1:0]  sdram_ba,
    output wire [12:0] sdram_a,
    input  wire [15:0] sdram_dq_i,
    output wire [15:0] sdram_dq_o,
    output wire        sdram_dq_oe,
    // DAC (TLV320DAC3101, I2S slave: standard I2S, 32-bit slots)
    output wire        dac_mclk,
    output wire        dac_bclk,
    output wire        dac_wclk,
    output wire        dac_din
);
    // =====================================================================================================================
    // Clocks
    // =====================================================================================================================
    wire fbp, p_sys, p_disp, p_spi, lk_p;
    MMCME2_BASE #(
        .BANDWIDTH("OPTIMIZED"), .CLKIN1_PERIOD(20.000), .DIVCLK_DIVIDE(3), .CLKFBOUT_MULT_F(56.375), .CLKFBOUT_PHASE(0.0),
        .CLKOUT0_DIVIDE_F(56.0), .CLKOUT0_PHASE(0.0), .CLKOUT1_DIVIDE(DISP_DIV), .CLKOUT1_PHASE(0.0), .CLKOUT2_DIVIDE(5), .CLKOUT2_PHASE(0.0),
        .STARTUP_WAIT("FALSE")
    ) u_mmcm_p (
        .CLKIN1(clk_in_50), .CLKFBIN(fbp), .CLKFBOUT(fbp), .CLKFBOUTB(),
        .CLKOUT0(p_sys), .CLKOUT0B(), .CLKOUT1(p_disp), .CLKOUT1B(), .CLKOUT2(p_spi), .CLKOUT2B(),
        .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6(),
        .LOCKED(lk_p), .PWRDWN(1'b0), .RST(1'b0)
    );
    // straight from the MMCM, as the boot core's (Vivado adds the global buffers): the generated clocks then take the platform's
    // net names (clk_sys, clk_dpi, ...), which upstream's common.xdc refers to
    assign clk_out_sys  = p_sys;
    assign clk_out_disp = p_disp;
    assign clk_out_spi  = p_spi;
    assign clocks_locked = lk_p;

    wire fbd, d_main, d_sd, lk_d, clk, clk_sd;
    wire psen, psincdec, psdone;
    MMCME2_ADV #(
        .BANDWIDTH("OPTIMIZED"), .CLKIN1_PERIOD(20.000), .DIVCLK_DIVIDE(1), .CLKFBOUT_MULT_F(18.000), .CLKFBOUT_PHASE(0.0),
        .CLKOUT0_DIVIDE_F(12.000), .CLKOUT0_PHASE(0.0),
        .CLKOUT1_DIVIDE(12), .CLKOUT1_PHASE(0.0), .CLKOUT1_USE_FINE_PS("TRUE"),
        .STARTUP_WAIT("FALSE")
    ) u_mmcm_d (
        .CLKIN1(clk_in_50), .CLKIN2(1'b0), .CLKINSEL(1'b1), .CLKFBIN(fbd), .CLKFBOUT(fbd), .CLKFBOUTB(),
        .CLKOUT0(d_main), .CLKOUT0B(), .CLKOUT1(d_sd), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(), .CLKOUT3(), .CLKOUT3B(),
        .CLKOUT4(), .CLKOUT5(), .CLKOUT6(),
        .PSCLK(clk), .PSEN(psen), .PSINCDEC(psincdec), .PSDONE(psdone),
        .DADDR(7'd0), .DCLK(1'b0), .DEN(1'b0), .DI(16'd0), .DWE(1'b0), .DO(), .DRDY(),
        .LOCKED(lk_d), .CLKINSTOPPED(), .CLKFBSTOPPED(), .PWRDWN(1'b0), .RST(1'b0)
    );
    BUFG u_bg_main (.I(d_main), .O(clk));
    BUFG u_bg_sd   (.I(d_sd),   .O(clk_sd));

    wire fb44, a44, lk44, fb48, a48, lk48, clk_aud, fam_sel;
    MMCME2_BASE #(
        .BANDWIDTH("OPTIMIZED"), .CLKIN1_PERIOD(20.000), .DIVCLK_DIVIDE(3), .CLKFBOUT_MULT_F(60.625), .CLKFBOUT_PHASE(0.0),
        .CLKOUT0_DIVIDE_F(22.375), .CLKOUT0_PHASE(0.0), .STARTUP_WAIT("FALSE")
    ) u_mmcm_a44 (
        .CLKIN1(clk_in_50), .CLKFBIN(fb44), .CLKFBOUT(fb44), .CLKFBOUTB(),
        .CLKOUT0(a44), .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(), .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6(),
        .LOCKED(lk44), .PWRDWN(1'b0), .RST(1'b0)
    );
    MMCME2_BASE #(
        .BANDWIDTH("OPTIMIZED"), .CLKIN1_PERIOD(20.000), .DIVCLK_DIVIDE(1), .CLKFBOUT_MULT_F(14.500), .CLKFBOUT_PHASE(0.0),
        .CLKOUT0_DIVIDE_F(14.750), .CLKOUT0_PHASE(0.0), .STARTUP_WAIT("FALSE")
    ) u_mmcm_a48 (
        .CLKIN1(clk_in_50), .CLKFBIN(fb48), .CLKFBOUT(fb48), .CLKFBOUTB(),
        .CLKOUT0(a48), .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(), .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6(),
        .LOCKED(lk48), .PWRDWN(1'b0), .RST(1'b0)
    );
    // both inputs run all the time, so the switch is glitch-free in both directions (UG472, BUFGMUX_CTRL)
    BUFGMUX_CTRL u_bgm_aud (.I0(a44), .I1(a48), .S(fam_sel), .O(clk_aud));

    // =====================================================================================================================
    // Resets. The system side comes from the platform. The player's domains are held while their MMCMs are unlocked or the
    // platform is in reset; m5_core and the audio domain also wait for the SDRAM calibration (cal_done).
    // =====================================================================================================================
    wire rst_sys_n = ~reset;
    // other MMCMs' lock, seen in the system domain: two stages (CDC review rs_lock[0] also releases the host async
    // FIFOs' system-side reset, x_wrst_n, so a metastable first stage must not reach it)
    (* ASYNC_REG = "TRUE" *) reg [1:0] rs_lock0;
    reg  [1:0] rs_lock;
    always @(posedge clock) begin rs_lock0 <= {lk44 & lk48, lk_d}; rs_lock <= rs_lock0; end

    wire main_async_n = lk_d & lk_p & ~reset;
    (* ASYNC_REG = "TRUE" *) reg [2:0] rm;
    always @(posedge clk or negedge main_async_n) if (!main_async_n) rm <= 3'b000; else rm <= {rm[1:0], 1'b1};
    wire rst_main_n = rm[2];                                    // calibration and host-bridge crossings

    wire cal_done, cal_ok;
    wire [31:0] cal_mask;
    wire [4:0]  cal_pt;
    reg  core_rst_n;                                            // m5_core: after the calibration
    always @(posedge clk or negedge rst_main_n) if (!rst_main_n) core_rst_n <= 1'b0; else core_rst_n <= cal_done;

    wire aud_async_n = lk44 & lk48 & core_rst_n;
    (* ASYNC_REG = "TRUE" *) reg [2:0] ra;
    always @(posedge clk_aud or negedge aud_async_n) if (!aud_async_n) ra <= 3'b000; else ra <= {ra[1:0], 1'b1};
    wire rst_aud_n = ra[2];

    // =====================================================================================================================
    // Host bridge: system clock FIFOs (block RAM, counts for the MCU) <-> small async FIFOs <-> m5_core's byte stream
    // =====================================================================================================================
    reg  busy;
    assign mem_done = busy;
    wire acc     = busy;                                        // the access happens in the `done` clock
    wire [3:0]  a_hi  = mem_address[31:28];
    wire [1:0]  a_blk = mem_address[17:16];
    wire [4:0]  a_reg = mem_address[6:2];
    wire        a_win = !mem_address[15];                       // blocks 0 / 1: the port window
    wire is_cmd  = (a_hi == 4'hF);
    wire wr_rx   = acc &  mem_write & !is_cmd && a_blk == 2'd0 && a_win;
    wire rd_tx   = acc & !mem_write & !is_cmd && a_blk == 2'd1 && a_win;
    wire wr_lim  = acc &  mem_write & !is_cmd && a_blk == 2'd1 && !a_win && a_reg == 5'd1;
    wire wr_ack  = acc &  mem_write & !is_cmd && a_blk == 2'd2 && a_reg == 5'd1;
    wire wr_cmd  = acc &  mem_write &  is_cmd;
    wire wr_cov  = acc &  mem_write & !is_cmd && a_blk == 2'd3 && a_win;
    wire wr_cctl = acc &  mem_write & !is_cmd && a_blk == 2'd3 && !a_win && a_reg == 5'd0;
    wire wr_cbg  = acc &  mem_write & !is_cmd && a_blk == 2'd3 && !a_win && a_reg == 5'd1;
    reg         cov_show;
    reg  [14:0] cov_bg;

    // ---------------- RX: host -> player ----------------
    wire          rxf_full;
    wire [7:0]    rxf_rd;
    wire [HOST_AW:0] rxf_count, rxf_avail;
    reg           rx_pop_bub;
    wire          x_wfull, x_rempty;
    wire [7:0]    x_rdata;
    wire          rx_pump = (rxf_avail != 0) && !x_wfull && !rx_pop_bub;
    reg           rx_ovf_sys;
    gbwv_fifo #(.AW(HOST_AW)) u_rxf (
        .clk(clock), .rst_n(rst_sys_n), .we(wr_rx), .wd(mem_dataWrite[7:0]), .full(rxf_full),
        .re(rx_pump), .rd(rxf_rd), .count(rxf_count), .avail(rxf_avail)
    );
    // the async FIFO's two sides are reset together: the system side from the platform reset, the main side from its own
    // synchroniser of the same reset (and the MMCM locks)
    wire          x_wrst_n = rst_sys_n & rs_lock[0];
    async_fifo #(.DATA_W(8), .ADDR_W(4)) u_rx_x (
        .wclk(clock), .wrst_n(x_wrst_n), .winc(rx_pump), .wdata(rxf_rd), .wfull(x_wfull),
        .rclk(clk), .rrst_n(rst_main_n), .rinc(~x_rempty), .rdata(x_rdata), .rempty(x_rempty)
    );
    wire       br_rx_valid = ~x_rempty;
    wire [7:0] br_rx_data  = x_rdata;

    // ---------------- TX: player -> host ----------------
    wire       br_tx_send;
    wire [7:0] br_tx_data;
    wire       y_wfull, y_rempty;
    wire [7:0] y_rdata;
    wire       txf_full;
    wire [7:0] txf_rd;
    wire [HOST_AW:0] txf_count, txf_avail;
    async_fifo #(.DATA_W(8), .ADDR_W(4)) u_tx_y (
        .wclk(clk), .wrst_n(rst_main_n), .winc(br_tx_send), .wdata(br_tx_data), .wfull(y_wfull),
        .rclk(clock), .rrst_n(x_wrst_n), .rinc(~y_rempty & ~txf_full), .rdata(y_rdata), .rempty(y_rempty)
    );
    reg  [15:0] tx_limit;
    wire        tx_take = rd_tx && tx_limit != 16'd0 && txf_avail != 0;
    gbwv_fifo #(.AW(HOST_AW)) u_txf (
        .clk(clock), .rst_n(rst_sys_n), .we(~y_rempty & ~txf_full), .wd(y_rdata), .full(txf_full),
        .re(tx_take), .rd(txf_rd), .count(txf_count), .avail(txf_avail)
    );
    reg tx_ovf_m, txfull_m;
    always @(posedge clk or negedge rst_main_n) begin
        if (!rst_main_n) begin tx_ovf_m <= 1'b0; txfull_m <= 1'b0; end
        else begin
            if (br_tx_send && y_wfull) tx_ovf_m <= 1'b1;
            if (y_wfull) txfull_m <= 1'b1;
        end
    end
    (* ASYNC_REG = "TRUE" *) reg [1:0] rx_ovf_ms;
    always @(posedge clk) rx_ovf_ms <= {rx_ovf_ms[0], rx_ovf_sys};

    // ---------------- DAC rate handshake (m5_play DUAL) ----------------
    wire        rate_req_tgl;
    wire [31:0] rate_req_code;
    reg         dac_ack;
    (* ASYNC_REG = "TRUE" *) reg [2:0] rq_s;
    reg  [31:0] req_code_sys;
    always @(posedge clock) begin
        if (!rst_sys_n) begin rq_s <= 3'b000; req_code_sys <= {1'b1, 1'b1, 25'd0, 5'd3}; end   // the sink's idle rate: 48 kHz
        else begin
            rq_s <= {rq_s[1:0], rate_req_tgl};
            if (rq_s[2] != rq_s[1]) req_code_sys <= rate_req_code;     // stable since the toggle (latched with it)
        end
    end
    wire [31:0] dac_req = {rq_s[2], req_code_sys[30], rq_s[2] != dac_ack, 24'd0, req_code_sys[4:0]};

    // ---------------- command channel (framework core lifecycle) ----------------
    reg  [1:0]  cst;                                            // 0 idle, 1 done, 2 error
    reg  [31:0] creg0, creg1;
    reg         c_setup, c_halt;
    assign cmdh_busy = 1'b0;
    assign cmdh_done = (cst == 2'd1);
    assign cmdh_error = (cst == 2'd2);
    assign cmdc_request = 1'b0;

    // ---------------- STATUS bits from the other domains ----------------
    (* ASYNC_REG = "TRUE" *) reg [1:0] cd_s, rr_s;
    always @(posedge clock) begin cd_s <= {cd_s[0], cal_done}; rr_s <= {rr_s[0], core_rst_n}; end
    wire [31:0] status = {14'd0, ~rr_s[1], rx_ovf_sys, 3'd0, cal_pt, 4'd0, cal_ok & cd_s[1], cd_s[1], rs_lock[1], rs_lock[0]};

    // ---------------- bus: done one clock after enable; reads are combinational in the done clock ----------------
    always @(posedge clock) begin
        if (!rst_sys_n) begin
            busy <= 1'b0; tx_limit <= 16'd0; dac_ack <= 1'b0; rx_pop_bub <= 1'b0; rx_ovf_sys <= 1'b0;
            cst <= 2'd0; creg0 <= 32'd0; creg1 <= 32'd0; c_setup <= 1'b0; c_halt <= 1'b1;
            cov_show <= 1'b0; cov_bg <= 15'd0;
        end else begin
            if (wr_cctl) cov_show <= mem_dataWrite[0];
            if (wr_cbg) cov_bg <= mem_dataWrite[14:0];
            busy <= busy ? 1'b0 : mem_enable;
            rx_pop_bub <= rx_pump;
            if (wr_rx && rxf_full) rx_ovf_sys <= 1'b1;
            if (wr_lim) tx_limit <= mem_dataWrite[15:0];
            else if (tx_take) tx_limit <= tx_limit - 16'd1;
            if (wr_ack) dac_ack <= mem_dataWrite[31];
            if (wr_cmd && mem_address[2] == 1'b0) creg0 <= mem_dataWrite;
            if (wr_cmd && mem_address[2] == 1'b1) creg1 <= mem_dataWrite;
            // host -> core commands (codes of HostV0 / the firmware's core::command)
            if (cmdh_request) begin
                if (cst == 2'd0) begin
                    cst <= 2'd1; creg0 <= 32'd0; creg1 <= 32'd0;
                    case (creg0[15:0])
                        16'h0000: creg0 <= c_setup ? (c_halt ? 32'd3 : 32'd4) : 32'd2;   // GET_STATUS: SETUP / CORE_HALT / CORE_RUN
                        16'h0100: c_halt <= 1'b0;                                      // CORE_RUN
                        16'h0101: c_halt <= 1'b1;                                      // CORE_HALT
                        16'h0102: c_setup <= 1'b1;                                     // SETUP_COMPLETE
                        16'h0200: ;                                                    // NOTIFY_FOCUS
                        default: if (creg0[15:8] != 8'h03) cst <= 2'd2;                // file commands accepted, others unknown
                    endcase
                end
            end else cst <= 2'd0;
        end
    end
    wire [12:0] rx_free13 = (1 << HOST_AW) - rxf_count;
    always @(*) begin
        mem_dataRead = 32'd0;
        if (is_cmd) mem_dataRead = mem_address[2] ? creg1 : creg0;
        else if (a_blk == 2'd1 && a_win) mem_dataRead = {24'd0, txf_rd};
        else case ({a_blk, a_win, a_reg})
            {2'd0, 1'b0, 5'd0}: mem_dataRead = (1 << HOST_AW) - rxf_count;
            {2'd1, 1'b0, 5'd0}: mem_dataRead = txf_avail;
            {2'd2, 1'b1, 5'd0}: mem_dataRead = dac_req;
            {2'd2, 1'b1, 5'd2}: mem_dataRead = 32'h5750_0002;
            {2'd2, 1'b1, 5'd3}: mem_dataRead = status;
            {2'd2, 1'b1, 5'd4}: mem_dataRead = cal_mask;
            {2'd2, 1'b1, 5'd5}: mem_dataRead = {rq_s[2] != dac_ack, 2'd0, rx_free13, 3'd0, txf_avail[12:0]};
            {2'd3, 1'b0, 5'd0}: mem_dataRead = {31'd0, cov_show};
            {2'd3, 1'b0, 5'd1}: mem_dataRead = {17'd0, cov_bg};
            default: ;
        endcase
    end

    // =====================================================================================================================
    // Video: the cover and a background (gbwv_video.v; the MCU's UI overlay covers what it does not leave transparent)
    // =====================================================================================================================
    gbwv_video #(.VID_W(VID_W), .VID_H(VID_H), .COV(COV), .FRAME_CLKS(FRAME_CLKS)) u_video (
        .clock(clock), .rst_n(rst_sys_n),
        .wr_pix(wr_cov), .pix_idx(mem_address[14:1]), .pix_data(mem_dataWrite[14:0]), .show(cov_show), .bg(cov_bg),
        .vid_r(vid_r), .vid_g(vid_g), .vid_b(vid_b), .vid_de(vid_de), .vid_hblank(vid_hblank), .vid_vblank(vid_vblank)
    );

    // =====================================================================================================================
    // Player
    // =====================================================================================================================
    wire        sd_req, sd_wr_en, sd_ready, sd_rd_valid, sd2_req, sd2_wr_en, sd2_ready, sd2_rd_valid;
    wire [22:0] sd_addr, sd2_addr;
    wire [15:0] sd_wr_data, sd_rd_data, sd2_wr_data, sd2_rd_data;
    wire [1:0]  sd_wr_mask, sd2_wr_mask;
    generate
        if (SD_FIFO != 0) begin : g_sdram
            gbwv_sdcal #(.CAL_EN(CAL_EN), .WORDS_LOG2(CAL_WORDS_LOG2), .NPTS(32), .STEP(21), .CLK_FREQ_HZ(75_000_000), .CAS_WAIT(3),
                         .INIT_WAIT(SD_INIT_WAIT), .REFRESH_CYC(6)) u_sdcal (
                .clk(clk), .rst_n(rst_main_n), .psen(psen), .psincdec(psincdec), .psdone(psdone),
                .sd_a(sdram_a), .sd_dqm(sdram_dqm), .sd_ba(sdram_ba), .sd_cs(sdram_cs), .sd_we(sdram_we), .sd_ras(sdram_ras),
                .sd_cas(sdram_cas), .sd_cke(sdram_cke), .sd_dq_o(sdram_dq_o), .sd_dq_oe(sdram_dq_oe), .sd_dq_i(sdram_dq_i),
                .p1_req(sd_req), .p1_wr_en(sd_wr_en), .p1_addr(sd_addr), .p1_wr_data(sd_wr_data), .p1_wr_mask(sd_wr_mask),
                .p1_ready(sd_ready), .p1_rd_valid(sd_rd_valid), .p1_rd_data(sd_rd_data),
                .p0_req(sd2_req), .p0_wr_en(sd2_wr_en), .p0_addr(sd2_addr), .p0_wr_data(sd2_wr_data), .p0_wr_mask(sd2_wr_mask),
                .p0_ready(sd2_ready), .p0_rd_valid(sd2_rd_valid), .p0_rd_data(sd2_rd_data),
                .cal_done(cal_done), .cal_ok(cal_ok), .cal_mask(cal_mask), .cal_pt(cal_pt)
            );
            // chip clock through the I/O DDR register (as on the Edge board)
            ODDR #(.DDR_CLK_EDGE("OPPOSITE_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) u_sdclk (
                .Q(sdram_clk), .C(clk_sd), .CE(1'b1), .D1(1'b1), .D2(1'b0), .R(1'b0), .S(1'b0)
            );
        end else begin : g_park
            assign sdram_a = 13'd0; assign sdram_dqm = 2'b11; assign sdram_ba = 2'b00; assign sdram_cs = 1'b1; assign sdram_we = 1'b1;
            assign sdram_ras = 1'b1; assign sdram_cas = 1'b1; assign sdram_cke = 1'b0; assign sdram_clk = 1'b0;
            assign sdram_dq_o = 16'd0; assign sdram_dq_oe = 1'b0; assign psen = 1'b0; assign psincdec = 1'b0;
            assign sd_ready = 1'b0; assign sd_rd_valid = 1'b0; assign sd_rd_data = 16'd0;
            assign sd2_ready = 1'b0; assign sd2_rd_valid = 1'b0; assign sd2_rd_data = 16'd0;
            assign cal_done = 1'b1; assign cal_ok = 1'b0; assign cal_mask = 32'd0; assign cal_pt = 5'd0;
        end
    endgenerate

    wire [31:0] consumed_bytes, descs_consumed, data_crc, desc_crc, frames_ok, frames_bad, drop_seq, drop_ovf;
    wire [1:0]  state;
    wire [FIFO_AW:0] fifo_fill, fifo_free;
    wire [15:0] expected_seq;
    wire        drop_ev, bd_valid, out_valid, dec_busy, bd_ovf, sf_ovf, dq_space, chunk_ev;
    wire [7:0]  bd_flags;
    wire [31:0] bd_index, bd_crc, bd_frames, max_chunk_clks, work_clks;
    wire [12:0] chunk_bytes;
    wire [SF_AW:0] sf_count;
    wire [3:0]  jack_l, jack_r;
    wire        vol_set_ev, play_en, play_done, under_seen, play_mode, cfg_refused;
    wire [4:0]  vol_set_val;
    m5_core #(.FIFO_AW(FIFO_AW), .NS_LOG2(NS_LOG2), .RX_TIMEOUT(RX_TIMEOUT), .STATUS_PERIOD(STATUS_PERIOD), .SF_AW(SF_AW),
              .FAMILY(192), .RING_AW(RING_AW), .START_FILL(START_FILL), .SD_FIFO(SD_FIFO), .SD_RING_AW(SD_RING_AW),
              .JACK_BITS(1), .NATIVE(0), .I2S_EXACT(0), .WVC(1), .DUAL(1), .DSD256(1), .LINK_USB(1)) u_core (
        .clk(clk), .rst_n(core_rst_n),
        .rx_valid(br_rx_valid), .rx_data(br_rx_data),
        .tx_data(br_tx_data), .tx_send(br_tx_send), .tx_busy(y_wfull),
        .flags_ext5({txfull_m, lk_d, 1'b0, tx_ovf_m, rx_ovf_ms[1]}),
        .consumed_bytes(consumed_bytes), .descs_consumed(descs_consumed),
        .data_crc(data_crc), .desc_crc(desc_crc), .state(state), .fifo_fill(fifo_fill),
        .expected_seq(expected_seq), .frames_ok(frames_ok), .frames_bad(frames_bad),
        .drop_seq(drop_seq), .drop_ovf(drop_ovf), .drop_ev_o(drop_ev),
        .bd_valid(bd_valid), .out_valid(out_valid), .bd_index(bd_index), .bd_flags(bd_flags), .bd_crc(bd_crc), .bd_frames(bd_frames),
        .chunk_ev(chunk_ev), .chunk_bytes(chunk_bytes), .max_chunk_clks(max_chunk_clks), .work_clks(work_clks),
        .dec_busy(dec_busy), .fifo_free_o(fifo_free), .dq_has_space_o(dq_space),
        .sf_count(sf_count), .bd_ovf(bd_ovf), .sf_ovf(sf_ovf),
        .clk_aud(clk_aud), .rst_aud_n(rst_aud_n), .clk_dsd(1'b0), .rst_dsd_n(1'b0),
        .i2s_bck(dac_bclk), .i2s_lrck(dac_wclk), .i2s_sdata(dac_din),
        .vol(5'd0), .tone_en(1'b0), .dac_l(jack_l), .dac_r(jack_r), .vol_set_ev(vol_set_ev), .vol_set_val(vol_set_val),
        .play_en_o(play_en), .play_done_o(play_done), .under_seen_o(under_seen), .play_mode_o(play_mode), .cfg_refused_o(cfg_refused),
        .sd_req(sd_req), .sd_wr_en(sd_wr_en), .sd_addr(sd_addr), .sd_wr_data(sd_wr_data), .sd_wr_mask(sd_wr_mask),
        .sd_ready(sd_ready), .sd_rd_valid(sd_rd_valid), .sd_rd_data(sd_rd_data),
        .sd2_req(sd2_req), .sd2_wr_en(sd2_wr_en), .sd2_addr(sd2_addr), .sd2_wr_data(sd2_wr_data), .sd2_wr_mask(sd2_wr_mask),
        .sd2_ready(sd2_ready), .sd2_rd_valid(sd2_rd_valid), .sd2_rd_data(sd2_rd_data),
        .rate_req_tgl(rate_req_tgl), .rate_req_code(rate_req_code), .rate_ack_tgl(dac_ack), .fam_sel(fam_sel)
    );

    // MCLK = audio clock / 2 from a toggle register through the I/O DDR register (as the Edge board's i2s_mclk)
    reg mclk_q = 1'b0;
    always @(posedge clk_aud) mclk_q <= ~mclk_q;
    ODDR #(.DDR_CLK_EDGE("OPPOSITE_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) u_mclk (
        .Q(dac_mclk), .C(clk_aud), .CE(1'b1), .D1(mclk_q), .D2(mclk_q), .R(1'b0), .S(1'b0)
    );
endmodule
