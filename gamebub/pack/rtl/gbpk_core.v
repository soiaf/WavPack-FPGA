// SPDX-License-Identifier: BSD-3-Clause
// gbpk_core.v   Game Bub pack core: the WavPack player as a drop-in Game Bub 1.1 core,
// playing a pack file (gamebub/pack/wvpak.h) that the firmware reads from the card for it. BSD (as common/rtl).
//
// gamebub/fpga/rtl/gbwv_core.v (the patched-firmware player) with its host bridge replaced: instead of the ESP32 firmware pushing
// link bytes, the pack reader (gbpk_reader.v) asks the firmware for pieces of the pack (FileRead) and the frame gate (gbpk_gate.v)
// passes the frames to m5_core when it has room. The clocks, resets, SDRAM and player are gbwv_core's.
//
// Host bus (the platform's HostV0.mem, system clock; done one clock after enable, as gbwv_core):
//   0x0000_0000 W  RX         the pack's stream bytes (FileRead target): 32-bit writes, little-endian, window 0x0000..0x3FFF
//   0x0002_0008 R  ID         0x5750_1001 ('WP', the pack core, interface 1)
//   0x0002_000C R  STATUS     gbwv_core's bits: [0] player clocks locked, [1] audio clocks locked, [2] SDRAM calibrated, [3] found a
//                             window, [12:8] phase point, [16] RX FIFO overflowed, [17] player in reset
//   0x0002_0010 R  CAL_MASK
//   0x0002_0018 R  READER     [4:0] reader state, [11:8] error (1 FileRead failed, 2 not a pack, 3 short read, 5 bad offsets),
//                             [16] paused, [31:24] FileReads (low bits)
//   0x0002_001C R  TRACKS     [15:0] the track being read, [31:16] tracks in the pack
//   0x0002_0020 W  PLAY       [15:0] play this track (a jump)
//   0x0002_0024 RW PAUSE      [0] paused
//   0x0003_0000 W  COVER      the cover's pixels (gbpk_video.v): 32-bit writes, two RGB555 pixels each (FileRead of a cover)
//   0x0003_8000 RW COVER_CTRL, 0x0003_8004 RW COVER_BG: as gbwv_core
//   0x0004_0000 W  META       FileRead target for the pack's header and track entries (1 KB)
//   0x0005_0000 W  MENU       the menu processor's RAM (12 KB; FileRead target for the menu's tables)
//   0xF000_0000/4 RW the host -> core command registers (lifecycle), as gbwv_core
//   0xF000_1000..14 RW the core -> host command registers (FileRead's command, parameters, results)
module gbpk_core #(
    parameter integer DISP_DIV       = 36,
    parameter integer VID_W          = 240,            // the menu's picture, scaled by 3 to the 720 x 480 panel
    parameter integer VID_H          = 160,
    parameter integer COV            = 120,
    parameter integer FRAME_CLKS     = 279687,
    parameter integer SD_FIFO        = 1,
    parameter integer CAL_EN         = 1,
    parameter integer CAL_WORDS_LOG2 = 10,
    parameter integer SD_INIT_WAIT   = 15000,
    parameter integer FIFO_AW        = 16,
    parameter integer NS_LOG2        = 4,              // 16 descriptor slots (the 240 x 160 picture needs the block RAM of 32)
    parameter integer SF_AW          = 12,
    parameter integer RING_AW        = 13,
    parameter integer START_FILL     = 4096,
    parameter integer SD_RING_AW     = 22,
    // no receive timeout: the gate passes whole frames (a flush completes the one in progress), and a frame's bytes may pause for
    // a FileRead (a slow card) for any time
    parameter integer RX_TIMEOUT     = 0,
    parameter integer STATUS_PERIOD  = 500000,
    parameter integer RX_AW          = 12,       // the RX FIFO: 2^RX_AW words (16 KB)
    parameter integer AUTOPLAY       = 0,        // 1: play from track 1 at once (the simulation's play-through tests); 0: the menu chooses
    parameter [15:0]  FILE_ID        = 16'd0
) (
    input  wire        clock,
    input  wire        reset,
    input  wire        clk_in_50,
    output wire        clk_out_sys,
    output wire        clk_out_disp,
    output wire        clk_out_spi,
    output wire        clocks_locked,
    input  wire        mem_enable,
    input  wire        mem_write,
    input  wire [31:0] mem_address,
    input  wire [31:0] mem_dataWrite,
    output wire        mem_done,
    output reg  [31:0] mem_dataRead,
    input  wire        cmdh_request,
    output wire        cmdh_busy,
    output wire        cmdh_done,
    output wire        cmdh_error,
    output wire        cmdc_request,
    input  wire        cmdc_busy,
    input  wire        cmdc_done,
    input  wire        cmdc_error,
    // buttons (InputBasicV0; 1 = down): [0] A [1] B [2] X [3] Y [4] up [5] down [6] left [7] right [8] L [9] R [10] start [11] select
    input  wire [11:0] buttons,
    output wire [4:0]  vid_r,
    output wire [4:0]  vid_g,
    output wire [4:0]  vid_b,
    output wire        vid_de,
    output wire        vid_hblank,
    output wire        vid_vblank,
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
    // the 48 kHz audio for the framework (AudioV0: system clock domain, signed 16-bit)
    output reg  [15:0] audio_l,
    output reg  [15:0] audio_r,
    // the player's own I2S at the file's rate (not used by the framework; the testbench listens to it)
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
    // Host bus, the pack reader, and the crossings to the player's clock
    // =====================================================================================================================
    reg  busy;
    assign mem_done = busy;
    wire acc     = busy;
    wire [3:0]  a_hi  = mem_address[31:28];
    wire [2:0]  a_blk = mem_address[18:16];
    wire [4:0]  a_reg = mem_address[6:2];
    wire        a_win = !mem_address[15];
    wire is_cmd  = (a_hi == 4'hF);
    wire is_cmdc = is_cmd && mem_address[12];
    wire wr_rx   = acc &  mem_write & !is_cmd && a_blk == 3'd0 && mem_address[15:14] == 2'b00;
    wire wr_cmd  = acc &  mem_write &  is_cmd && !is_cmdc;
    wire wr_cmdc = acc &  mem_write &  is_cmdc;
    wire wr_cov  = acc &  mem_write & !is_cmd && a_blk == 3'd3 && a_win;          // 32-bit writes (FileRead of a cover)
    wire wr_menu = acc &  mem_write & !is_cmd && a_blk == 3'd5 && mem_address[15:14] == 2'b00;   // the menu processor's RAM
    wire wr_cctl = acc &  mem_write & !is_cmd && a_blk == 3'd3 && !a_win && a_reg == 5'd0;
    wire wr_cbg  = acc &  mem_write & !is_cmd && a_blk == 3'd3 && !a_win && a_reg == 5'd1;
    wire wr_meta = acc &  mem_write & !is_cmd && a_blk == 3'd4 && mem_address[15:10] == 6'd0;
    wire wr_play = acc &  mem_write & !is_cmd && a_blk == 3'd2 && a_win && a_reg == 5'd8;
    wire wr_pause= acc &  mem_write & !is_cmd && a_blk == 3'd2 && a_win && a_reg == 5'd9;
    reg         cov_show, paused;
    reg  [14:0] cov_bg;
    reg         play_pulse;
    reg  [15:0] play_trk;

    // ---------------- command channel (framework core lifecycle), as gbwv_core ----------------
    reg  [1:0]  cst;
    reg  [31:0] creg0, creg1;
    reg         c_setup, c_halt;
    assign cmdh_busy = 1'b0;
    assign cmdh_done = (cst == 2'd1);
    assign cmdh_error = (cst == 2'd2);

    // ---------------- player signals seen here ----------------
    wire        play_done_m, cfg_refused_m, rst_tgl_m, flush_ack_m;
    (* ASYNC_REG = "TRUE" *) reg [1:0] pd_s, cr_s, rt_s, fa_s;
    always @(posedge clock) begin pd_s <= {pd_s[0], play_done_m}; cr_s <= {cr_s[0], cfg_refused_m}; rt_s <= {rt_s[0], rst_tgl_m}; fa_s <= {fa_s[0], flush_ack_m}; end

    // ---------------- the pack reader ----------------
    wire        rd_valid, x_wfull, flush_tgl_s;
    wire [7:0]  rd_data;
    wire [31:0] creg_c_rd, n_reads, ent_seg_frame, ent_frames;
    wire [4:0]  r_state;
    wire [3:0]  r_err;
    wire [15:0] r_track, r_ntracks;
    wire        rx_ovf;
    gbpk_reader #(.FILE_ID(FILE_ID), .AW(RX_AW), .AUTOPLAY(AUTOPLAY)) u_reader (
        .clk(clock), .rst_n(rst_sys_n), .go(c_setup && !c_halt),
        .rx_we(wr_rx), .rx_wd(mem_dataWrite), .meta_we(wr_meta), .meta_wa(mem_address[9:2]), .meta_wd(mem_dataWrite),
        .creg_we(wr_cmdc), .creg_wa(mem_address[4:2]), .creg_wd(mem_dataWrite), .creg_ra(mem_address[4:2]), .creg_rd(creg_c_rd),
        .cmdc_request(cmdc_request), .cmdc_done(cmdc_done), .cmdc_error(cmdc_error),
        .ctl_play(play_pulse | m_play), .ctl_track(m_play ? m_play_trk : play_trk),
        .aux_req(aux_req), .aux_addr(aux_addr), .aux_off(aux_off), .aux_len(aux_len), .aux_busy(aux_busy), .aux_err(aux_err),
        .aux_got(aux_got), .runs(r_runs),
        .play_done(pd_s[1]), .cfg_refused(cr_s[1]), .rst_seen(rt_s[1]),
        .out_valid(rd_valid), .out_data(rd_data), .out_full(x_wfull), .flush_tgl(flush_tgl_s), .flush_ack(fa_s[1]),
        .state_o(r_state), .err(r_err), .track(r_track), .ntracks(r_ntracks), .rx_ovf(rx_ovf), .n_reads(n_reads),
        .ent_seg_frame(ent_seg_frame), .ent_frames(ent_frames)
    );
    wire unused_cb = cmdc_busy;

    // =====================================================================================================================
    // The menu (gbpk_menu.v: a PicoRV32 running gamebub/pack/menu/menu.c) and the picture (gbpk_video.v: text and the cover)
    // =====================================================================================================================
    wire        m_play, m_paused, m_cover, aux_req, aux_busy, aux_err, txt_we;
    wire [15:0] m_play_trk, r_runs;
    wire [31:0] aux_addr, aux_off, aux_len, aux_got;
    wire [9:0]  txt_wa, txt_wd;
    (* ASYNC_REG = "TRUE" *) reg [11:0] btn_a, btn_b;
    always @(posedge clock) begin btn_a <= buttons; btn_b <= btn_a; end
    // the frames played (main clock: a snapshot every 4096 clocks, taken over with a toggle)
    reg  [31:0] pf_hold = 32'd0;
    reg  [11:0] pf_cnt = 12'd0;
    reg         pf_tgl = 1'b0;
    always @(posedge clk) begin
        pf_cnt <= pf_cnt + 12'd1;
        if (pf_cnt == 12'd0) begin pf_hold <= play_frames_m; pf_tgl <= ~pf_tgl; end
    end
    (* ASYNC_REG = "TRUE" *) reg [2:0] pf_s = 3'd0;
    (* ASYNC_REG = "TRUE" *) reg [1:0] pe_s = 2'd0;
    reg  [31:0] played_s = 32'd0;
    always @(posedge clock) begin
        pf_s <= {pf_s[1:0], pf_tgl}; pe_s <= {pe_s[0], play_en};
        if (pf_s[2] != pf_s[1]) played_s <= pf_hold;
    end
    gbpk_menu u_menu (
        .clk(clock), .rst_n(rst_sys_n), .buttons(btn_b),
        .hb_we(wr_menu), .hb_wa(mem_address[13:2]), .hb_wd(mem_dataWrite),
        .cover_show(m_cover), .txt_we(txt_we), .txt_wa(txt_wa), .txt_wd(txt_wd),
        .play(m_play), .play_trk(m_play_trk), .paused(m_paused),
        .rd_status({r_ntracks, 3'd0, r_ntracks != 16'd0, r_err, 3'd0, r_state}), .rd_run({r_runs, r_track}),
        .played(played_s), .pl_flags({pe_s[1], cr_s[1], pd_s[1]}),
        .aux_req(aux_req), .aux_addr(aux_addr), .aux_off(aux_off), .aux_len(aux_len), .aux_busy(aux_busy), .aux_err(aux_err), .aux_got(aux_got)
    );

    // the byte stream into the player's clock (as gbwv_core: both sides reset together)
    wire          x_wrst_n = rst_sys_n & rs_lock[0];
    wire          x_rempty, x_take;
    wire [7:0]    x_rdata;
    async_fifo #(.DATA_W(8), .ADDR_W(4)) u_rx_x (
        .wclk(clock), .wrst_n(x_wrst_n), .winc(rd_valid), .wdata(rd_data), .wfull(x_wfull),
        .rclk(clk), .rrst_n(rst_main_n), .rinc(x_take), .rdata(x_rdata), .rempty(x_rempty)
    );
    // pause from the host bus or the menu: one register in the system clock, then synchronised (no logic before a synchroniser)
    reg pause_any = 1'b0;
    always @(posedge clock) pause_any <= paused | m_paused;
    (* ASYNC_REG = "TRUE" *) reg [1:0] ft_m, pa_m;
    always @(posedge clk) begin ft_m <= {ft_m[0], flush_tgl_s}; pa_m <= {pa_m[0], pause_any}; end

    // ---------------- STATUS ----------------
    (* ASYNC_REG = "TRUE" *) reg [1:0] cd_s, rr_s;
    always @(posedge clock) begin cd_s <= {cd_s[0], cal_done}; rr_s <= {rr_s[0], core_rst_n}; end
    wire [31:0] status = {14'd0, ~rr_s[1], rx_ovf, 3'd0, cal_pt, 4'd0, cal_ok & cd_s[1], cd_s[1], rs_lock[1], rs_lock[0]};

    // ---------------- the player's rate requests: acknowledged here (there is no DAC to program; the converter follows) ----------------
    wire        rate_req_tgl;
    wire [31:0] rate_req_code;
    (* ASYNC_REG = "TRUE" *) reg [2:0] rq_s;
    always @(posedge clock) rq_s <= {rq_s[1:0], rate_req_tgl};
    wire        dac_ack = rq_s[2];

    // ---------------- bus ----------------
    always @(posedge clock) begin
        if (!rst_sys_n) begin
            busy <= 1'b0; cst <= 2'd0; creg0 <= 32'd0; creg1 <= 32'd0; c_setup <= 1'b0; c_halt <= 1'b1;
            cov_show <= 1'b0; cov_bg <= 15'd0; paused <= 1'b0; play_pulse <= 1'b0; play_trk <= 16'd0;
        end else begin
            play_pulse <= 1'b0;
            if (wr_cctl) cov_show <= mem_dataWrite[0];
            if (wr_cbg) cov_bg <= mem_dataWrite[14:0];
            if (wr_play) begin play_pulse <= 1'b1; play_trk <= mem_dataWrite[15:0]; end
            if (wr_pause) paused <= mem_dataWrite[0];
            busy <= busy ? 1'b0 : mem_enable;
            if (wr_cmd && mem_address[2] == 1'b0) creg0 <= mem_dataWrite;
            if (wr_cmd && mem_address[2] == 1'b1) creg1 <= mem_dataWrite;
            if (cmdh_request) begin
                if (cst == 2'd0) begin
                    cst <= 2'd1; creg0 <= 32'd0; creg1 <= 32'd0;
                    case (creg0[15:0])
                        16'h0000: creg0 <= c_setup ? (c_halt ? 32'd3 : 32'd4) : 32'd2;
                        16'h0100: c_halt <= 1'b0;
                        16'h0101: c_halt <= 1'b1;
                        16'h0102: c_setup <= 1'b1;
                        16'h0200: ;
                        default: if (creg0[15:8] != 8'h03) cst <= 2'd2;
                    endcase
                end
            end else cst <= 2'd0;
        end
    end
    always @(*) begin
        mem_dataRead = 32'd0;
        if (is_cmdc) mem_dataRead = creg_c_rd;
        else if (is_cmd) mem_dataRead = mem_address[2] ? creg1 : creg0;
        else case ({a_blk, a_win, a_reg})
            {3'd2, 1'b1, 5'd2}: mem_dataRead = 32'h5750_1001;
            {3'd2, 1'b1, 5'd3}: mem_dataRead = status;
            {3'd2, 1'b1, 5'd4}: mem_dataRead = cal_mask;
            {3'd2, 1'b1, 5'd6}: mem_dataRead = {n_reads[7:0], 7'd0, paused, 4'd0, r_err, 3'd0, r_state};
            {3'd2, 1'b1, 5'd7}: mem_dataRead = {r_ntracks, r_track};
            {3'd2, 1'b1, 5'd9}: mem_dataRead = {31'd0, paused};
            {3'd3, 1'b0, 5'd0}: mem_dataRead = {31'd0, cov_show};
            {3'd3, 1'b0, 5'd1}: mem_dataRead = {17'd0, cov_bg};
            default: ;
        endcase
    end

    gbpk_video #(.VID_W(VID_W), .VID_H(VID_H), .COV(COV), .FRAME_CLKS(FRAME_CLKS)) u_video (
        .clock(clock), .rst_n(rst_sys_n),
        .cov_we(wr_cov), .cov_wa(mem_address[14:2]), .cov_wd(mem_dataWrite), .show(cov_show | m_cover),
        .txt_we(txt_we), .txt_wa(txt_wa), .txt_wd(txt_wd),
        .vid_r(vid_r), .vid_g(vid_g), .vid_b(vid_b), .vid_de(vid_de), .vid_hblank(vid_hblank), .vid_vblank(vid_vblank)
    );

    // =====================================================================================================================
    // The frame gate (player clock)
    // =====================================================================================================================
    wire [FIFO_AW:0] fifo_free, fifo2_free;
    wire        dq_space, g_rx_valid;
    wire [7:0]  g_rx_data;
    wire [31:0] g_frames, g_wait;
    gbpk_gate #(.FIFO_AW(FIFO_AW)) u_gate (
        .clk(clk), .rst_n(core_rst_n),
        .in_valid(~x_rempty), .in_data(x_rdata), .in_take(x_take),
        .rx_valid(g_rx_valid), .rx_data(g_rx_data), .fifo_free(fifo_free), .fifo2_free(fifo2_free), .dq_space(dq_space),
        .pause(pa_m[1]), .flush_tgl(ft_m[1]), .flush_ack(flush_ack_m), .rst_tgl(rst_tgl_m), .n_frames(g_frames), .n_wait(g_wait)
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
    wire [FIFO_AW:0] fifo_fill;
    wire [15:0] expected_seq;
    wire        drop_ev, bd_valid, out_valid, dec_busy, bd_ovf, sf_ovf, chunk_ev;
    wire [7:0]  bd_flags;
    wire [31:0] bd_index, bd_crc, bd_frames, max_chunk_clks, work_clks;
    wire [12:0] chunk_bytes;
    wire [SF_AW:0] sf_count;
    wire [3:0]  jack_l, jack_r;
    wire        vol_set_ev, play_en, under_seen, play_mode;
    wire [31:0] play_frames_m;
    wire [4:0]  vol_set_val;
    m5_core #(.FIFO_AW(FIFO_AW), .NS_LOG2(NS_LOG2), .RX_TIMEOUT(RX_TIMEOUT), .STATUS_PERIOD(STATUS_PERIOD), .SF_AW(SF_AW),
              .FAMILY(192), .RING_AW(RING_AW), .START_FILL(START_FILL), .SD_FIFO(SD_FIFO), .SD_RING_AW(SD_RING_AW),
              .JACK_BITS(1), .NATIVE(0), .I2S_EXACT(0), .WVC(1), .DUAL(1), .DSD256(1), .LINK_USB(1)) u_core (
        .clk(clk), .rst_n(core_rst_n),
        .rx_valid(g_rx_valid), .rx_data(g_rx_data),
        .tx_data(), .tx_send(), .tx_busy(1'b0),
        .flags_ext5({1'b0, lk_d, 3'd0}),
        .consumed_bytes(consumed_bytes), .descs_consumed(descs_consumed),
        .data_crc(data_crc), .desc_crc(desc_crc), .state(state), .fifo_fill(fifo_fill),
        .expected_seq(expected_seq), .frames_ok(frames_ok), .frames_bad(frames_bad),
        .drop_seq(drop_seq), .drop_ovf(drop_ovf), .drop_ev_o(drop_ev),
        .bd_valid(bd_valid), .out_valid(out_valid), .bd_index(bd_index), .bd_flags(bd_flags), .bd_crc(bd_crc), .bd_frames(bd_frames),
        .chunk_ev(chunk_ev), .chunk_bytes(chunk_bytes), .max_chunk_clks(max_chunk_clks), .work_clks(work_clks),
        .dec_busy(dec_busy), .fifo_free_o(fifo_free), .dq_has_space_o(dq_space), .fifo2_free_o(fifo2_free),
        .sf_count(sf_count), .bd_ovf(bd_ovf), .sf_ovf(sf_ovf),
        .clk_aud(clk_aud), .rst_aud_n(rst_aud_n), .clk_dsd(1'b0), .rst_dsd_n(1'b0),
        .i2s_bck(dac_bclk), .i2s_lrck(dac_wclk), .i2s_sdata(dac_din),
        .vol(5'd0), .tone_en(1'b0), .dac_l(jack_l), .dac_r(jack_r), .vol_set_ev(vol_set_ev), .vol_set_val(vol_set_val),
        .play_frames_o(play_frames_m), .play_en_o(play_en), .play_done_o(play_done_m), .under_seen_o(under_seen), .play_mode_o(play_mode), .cfg_refused_o(cfg_refused_m),
        .sd_req(sd_req), .sd_wr_en(sd_wr_en), .sd_addr(sd_addr), .sd_wr_data(sd_wr_data), .sd_wr_mask(sd_wr_mask),
        .sd_ready(sd_ready), .sd_rd_valid(sd_rd_valid), .sd_rd_data(sd_rd_data),
        .sd2_req(sd2_req), .sd2_wr_en(sd2_wr_en), .sd2_addr(sd2_addr), .sd2_wr_data(sd2_wr_data), .sd2_wr_mask(sd2_wr_mask),
        .sd2_ready(sd2_ready), .sd2_rd_valid(sd2_rd_valid), .sd2_rd_data(sd2_rd_data),
        .rate_req_tgl(rate_req_tgl), .rate_req_code(rate_req_code), .rate_ack_tgl(dac_ack), .fam_sel(fam_sel)
    );

    // =====================================================================================================================
    // 48 kHz for the framework: the player's I2S taken apart (audio clock), the frames into the main clock, the converter
    // (gbpk_src48.v), a 48 kHz tick from the main clock (75 MHz = 50 MHz x 3 / 2, so exactly the framework's 48 kHz on average:
    // 1562.5 clocks), and each output frame into the system clock for AudioV0
    // =====================================================================================================================
    wire        ir_valid;
    wire [23:0] ir_l, ir_r;
    gbpk_i2s_rx u_i2s_rx (.clk(clk_aud), .rst_n(rst_aud_n), .bck(dac_bclk), .lrck(dac_wclk), .sdata(dac_din),
                          .valid(ir_valid), .left(ir_l), .right(ir_r));
    wire        af_empty, af_full;
    wire [47:0] af_q;
    async_fifo #(.DATA_W(48), .ADDR_W(3)) u_aud_x (
        .wclk(clk_aud), .wrst_n(rst_aud_n), .winc(ir_valid), .wdata({ir_l, ir_r}), .wfull(af_full),
        .rclk(clk), .rrst_n(core_rst_n), .rinc(~af_empty), .rdata(af_q), .rempty(af_empty)
    );
    // the player's rate (its requests, from the audio clock domain: the code is steady while the toggle is seen)
    (* ASYNC_REG = "TRUE" *) reg [2:0] rr_m;
    reg         src_rate_set;
    reg         src_fam;
    reg  [4:0]  src_nm1;
    always @(posedge clk) begin
        rr_m <= {rr_m[1:0], rate_req_tgl};
        src_rate_set <= (rr_m[2] != rr_m[1]);
        if (rr_m[2] != rr_m[1]) begin src_fam <= rate_req_code[30]; src_nm1 <= rate_req_code[4:0]; end
    end
    reg  [10:0] tk_cnt;
    reg         tk_half, src_tick;
    always @(posedge clk or negedge core_rst_n) begin
        if (!core_rst_n) begin tk_cnt <= 11'd0; tk_half <= 1'b0; src_tick <= 1'b0; end
        else begin
            src_tick <= 1'b0;
            if (tk_cnt == (tk_half ? 11'd1562 : 11'd1561)) begin tk_cnt <= 11'd0; tk_half <= ~tk_half; src_tick <= 1'b1; end
            else tk_cnt <= tk_cnt + 11'd1;
        end
    end
    wire        so_valid, so_busy, so_run;
    wire [15:0] so_l, so_r, so_restarts;
    gbpk_src48 u_src (
        .clk(clk), .rst_n(core_rst_n), .rate_set(src_rate_set), .fam48(src_fam), .nm1(src_nm1),
        .in_valid(~af_empty), .in_l(af_q[47:24]), .in_r(af_q[23:0]), .tick(src_tick),
        .out_valid(so_valid), .out_l(so_l), .out_r(so_r), .busy(so_busy), .running(so_run), .restarts(so_restarts)
    );
    reg         so_tgl;
    reg  [31:0] so_hold;
    always @(posedge clk or negedge core_rst_n) begin
        if (!core_rst_n) begin so_tgl <= 1'b0; so_hold <= 32'd0; end
        else if (so_valid) begin so_hold <= {so_l, so_r}; so_tgl <= ~so_tgl; end
    end
    (* ASYNC_REG = "TRUE" *) reg [2:0] so_s;
    always @(posedge clock) begin
        so_s <= {so_s[1:0], so_tgl};
        if (!rst_sys_n) begin audio_l <= 16'd0; audio_r <= 16'd0; end
        else if (so_s[2] != so_s[1]) begin audio_l <= so_hold[31:16]; audio_r <= so_hold[15:0]; end
    end

    // MCLK = audio clock / 2 from a toggle register through the I/O DDR register (as the Edge board's i2s_mclk)
    reg mclk_q = 1'b0;
    always @(posedge clk_aud) mclk_q <= ~mclk_q;
    ODDR #(.DDR_CLK_EDGE("OPPOSITE_EDGE"), .INIT(1'b0), .SRTYPE("SYNC")) u_mclk (
        .Q(dac_mclk), .C(clk_aud), .CE(1'b1), .D1(mclk_q), .D2(mclk_q), .R(1'b0), .S(1'b0)
    );
endmodule
