// SPDX-License-Identifier: GPL-2.0-or-later
//============================================================================
//  WavPack player for MiSTer (DE10-Nano).
//
//  This file is the glue between the MiSTer framework (sys/, Template_MiSTer) and the WavPack player of this repository. Like the
//  framework it is under the GNU General Public License version 2 or later (see LICENSE in Template_MiSTer). The player modules it
//  instantiates (common/rtl, tang/m5, tang/bl616_link, mister/rtl) are BSD-licensed; the core built from them all is GPL-2.0.
//
//  This program is free software; you can redistribute it and/or modify it under the terms of the GNU General Public License as
//  published by the Free Software Foundation; either version 2 of the License, or (at your option) any later version.
//  This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of
//  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
//============================================================================
//
//  What it is:
//  - the player core (m5_core: the WavPack and DSD decoders, the stream buffers, playback), as on the other boards;
//  - its link to a Linux program on the ARM (mister/rtl/ddr_link.v: two byte rings in the HPS DDR3), in place of a UART: the
//    Linux program is the Tang standalone player's firmware (menu, tags, covers, folders, gapless), reading the SD card's files;
//  - the picture: the Tang's 80 x 30 text terminal and 120 x 120 cover (TEXT / IMAGE frames from the Linux program), 640 x 480;
//  - the sound: the player's I2S taken back into samples, the top 16 bits to the framework (HDMI, analog, S/PDIF at the
//    framework's 48 / 96 kHz);
//  - the controls: MiSTer's joystick 0 in the STATUS gamepad word (the Tang's USB gamepad format, capability bit 11).

module emu
(
	`include "sys/emu_ports.vh"
);

///////// Default values for ports not used in this core /////////
assign ADC_BUS  = 'Z;
assign USER_OUT = '1;
assign {UART_RTS, UART_TXD, UART_DTR} = 0;
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
assign {SDRAM_DQ, SDRAM_A, SDRAM_BA, SDRAM_CLK, SDRAM_CKE, SDRAM_DQML, SDRAM_DQMH, SDRAM_nWE, SDRAM_nCAS, SDRAM_nRAS, SDRAM_nCS} = 'Z;
assign VGA_SL = 0;
assign VGA_F1 = 0;
assign VGA_SCALER  = 0;
assign VGA_DISABLE = 0;
assign HDMI_FREEZE = 0;
assign HDMI_BLACKOUT = 0;
assign HDMI_BOB_DEINT = 0;
assign LED_DISK = 0;
assign LED_POWER = 0;
assign BUTTONS = 0;

// (declared before use, for simulators that need it)
wire         clk_sys, clk_aud, clk_vid, locked;
wire         forced_scandoubler;
wire   [1:0] buttons;
wire [127:0] status;
wire  [31:0] joy0;
wire  [10:0] ps2_key;

wire [1:0] ar = status[122:121];
assign VIDEO_ARX = (!ar) ? 12'd4 : (ar - 1'd1);
assign VIDEO_ARY = (!ar) ? 12'd3 : 12'd0;

`include "build_id.v"
localparam CONF_STR = {
	"WavPack;;",
	"-;",
	"O[122:121],Aspect ratio,Original,Full Screen,[ARC1],[ARC2];",
	"-;",
	"J1,A,B,X,Y,Select,Start;",
	"jn,A,B,X,Y,Select,Start;",
	"-;",
	"R[0],Reset;",
	"V,v",`BUILD_DATE
};

hps_io #(.CONF_STR(CONF_STR)) hps_io
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(),
	.gamma_bus(),
	.forced_scandoubler(forced_scandoubler),
	.buttons(buttons),
	.status(status),
	.status_menumask(16'd0),
	.joystick_0(joy0),
	.ps2_key(ps2_key)
);

///////////////////////   CLOCKS   ///////////////////////////////
pll pll
(
	.refclk(CLK_50M),
	.rst(1'b0),
	.outclk_0(clk_sys),       // 36.875 MHz
	.outclk_1(clk_aud),       // 49.1667 MHz
	.outclk_2(clk_vid),       // 24.583 MHz
	.locked(locked)
);

// resets: the PLL's lock, MiSTer's reset (core load, OSD "Reset", the USER button)
wire reset_req = RESET | status[0] | buttons[1] | !locked;
reg [2:0] rst_m = 3'd0, rst_a = 3'd0;
always @(posedge clk_sys or posedge reset_req) if (reset_req) rst_m <= 3'd0; else rst_m <= {rst_m[1:0], 1'b1};
always @(posedge clk_aud or posedge reset_req) if (reset_req) rst_a <= 3'd0; else rst_a <= {rst_a[1:0], 1'b1};
wire rst_n = rst_m[2];
wire rst_aud_n = rst_a[2];

/////////////////////// the link: byte rings in the HPS DDR3 ///////////////////////
wire       ln_rx_valid;
wire [7:0] ln_rx_data;
wire [7:0] ln_tx_data;
wire       ln_tx_send, ln_tx_busy, ln_active;
assign DDRAM_CLK = clk_sys;
// the DDRAM port, shared by the link and the cover reader (rtl/ddr_arb.v)
wire        l_busy, l_dout_ready, l_rd, l_we, c_busy, c_dout_ready, c_rd;
wire [7:0]  l_burstcnt, l_be, c_burstcnt;
wire [28:0] l_addr, c_addr;
wire [63:0] l_dout, l_din, c_dout;
ddr_arb u_arb (
	.clk(clk_sys), .rst_n(rst_n),
	.m0_busy(l_busy), .m0_burstcnt(l_burstcnt), .m0_addr(l_addr), .m0_dout(l_dout), .m0_dout_ready(l_dout_ready),
	.m0_rd(l_rd), .m0_din(l_din), .m0_be(l_be), .m0_we(l_we),
	.m1_busy(c_busy), .m1_burstcnt(c_burstcnt), .m1_addr(c_addr), .m1_dout(c_dout), .m1_dout_ready(c_dout_ready), .m1_rd(c_rd),
	.s_busy(DDRAM_BUSY), .s_burstcnt(DDRAM_BURSTCNT), .s_addr(DDRAM_ADDR), .s_dout(DDRAM_DOUT), .s_dout_ready(DDRAM_DOUT_READY),
	.s_rd(DDRAM_RD), .s_din(DDRAM_DIN), .s_be(DDRAM_BE), .s_we(DDRAM_WE)
);
ddr_link #(.BASE(32'h3800_0000)) u_link (
	.clk(clk_sys), .rst_n(rst_n),
	.ddr_busy(l_busy), .ddr_burstcnt(l_burstcnt), .ddr_addr(l_addr), .ddr_dout(l_dout),
	.ddr_dout_ready(l_dout_ready), .ddr_rd(l_rd), .ddr_din(l_din), .ddr_be(l_be), .ddr_we(l_we),
	.rx_valid(ln_rx_valid), .rx_data(ln_rx_data), .tx_data(ln_tx_data), .tx_send(ln_tx_send), .tx_busy(ln_tx_busy),
	.active(ln_active), .session()
);

/////////////////////// the gamepad: joystick 0 and the keyboard, in the Tang's pad format ///////////////////////
// joy0 (CONF_STR "J1"): [0] right [1] left [2] down [3] up [4] A [5] B [6] X [7] Y [8] Select [9] Start.
// The firmware's bits (common/c/m2_proto.h M5_PAD_*): [0] up [1] down [2] left [3] right [4] A [5] B [6] X [7] Y [8] select
// [9] start [10] a pad is present (always: MiSTer always has a joystick 0, the keyboard included).
// The keyboard (rtl/kbd_pad.v): arrows, Enter / A, Backspace / B, X, Y, Tab (select), Space (start).
wire [9:0] kb;
kbd_pad u_kbd (.clk(clk_sys), .ps2_key(ps2_key), .btn(kb));
(* ASYNC_REG = "TRUE" *) reg [9:0] j1 = 10'd0, j2 = 10'd0;
always @(posedge clk_sys) begin j1 <= joy0[9:0]; j2 <= j1; end
wire [10:0] pad = {1'b1, j2[9], j2[8], j2[7], j2[6], j2[5], j2[4], j2[0], j2[1], j2[2], j2[3]} | {1'b0, kb};
reg  [10:0] pad_d = 11'd0;
reg         pads_ev = 1'b0;
always @(posedge clk_sys) begin pads_ev <= (pad != pad_d); pad_d <= pad; end
wire [31:0] aux_word = {16'd0, 5'd0, pad_d};

/////////////////////// the player ///////////////////////
wire       core_bck, core_lrck, core_din;
reg  [4:0] vol = 5'd31;
wire       vol_set_ev;
wire [4:0] vol_set_val;
always @(posedge clk_sys) if (vol_set_ev) vol <= vol_set_val;

m5_core #(.FIFO_AW(16), .NS_LOG2(2), .RX_TIMEOUT(250000), .STATUS_PERIOD(250000), .SF_AW(12),
          .FAMILY(192), .RING_AW(13), .START_FILL(4096), .SD_FIFO(0),
          .JACK_BITS(1), .NATIVE(0), .I2S_EXACT(0), .DUAL(0), .DSD256(0), .LINK_USB(0),
          .AUX(1),                    // the gamepad in STATUS [96:99] (capability bit 11)
          .TEXT_L1(1)                 // the text terminal takes Latin-1 and 0x02 / 0x03 (capability bit 12)
         ) u_core (
	.clk(clk_sys), .rst_n(rst_n),
	.rx_valid(ln_rx_valid), .rx_data(ln_rx_data),
	.tx_data(ln_tx_data), .tx_send(ln_tx_send), .tx_busy(ln_tx_busy),
	.flags_ext5({4'd0, !ln_active}),
	.consumed_bytes(), .descs_consumed(), .data_crc(), .desc_crc(), .state(), .fifo_fill(),
	.expected_seq(), .frames_ok(), .frames_bad(), .drop_seq(), .drop_ovf(), .drop_ev_o(),
	.bd_valid(), .out_valid(), .bd_index(), .bd_flags(), .bd_crc(), .bd_frames(),
	.chunk_ev(), .chunk_bytes(), .max_chunk_clks(), .work_clks(),
	.dec_busy(), .fifo_free_o(), .dq_has_space_o(), .sf_count(), .bd_ovf(), .sf_ovf(),
	.clk_aud(clk_aud), .rst_aud_n(rst_aud_n), .clk_dsd(1'b0), .rst_dsd_n(1'b0),
	.i2s_bck(core_bck), .i2s_lrck(core_lrck), .i2s_sdata(core_din),
	.vol(vol), .tone_en(1'b0), .dac_l(), .dac_r(), .vol_set_ev(vol_set_ev), .vol_set_val(vol_set_val),
	.play_en_o(), .play_done_o(), .under_seen_o(), .play_mode_o(), .cfg_refused_o(),
	.sd_req(), .sd_wr_en(), .sd_addr(), .sd_wr_data(), .sd_wr_mask(), .sd_ready(1'b0), .sd_rd_valid(1'b0), .sd_rd_data(16'd0),
	.sd2_req(), .sd2_wr_en(), .sd2_addr(), .sd2_wr_data(), .sd2_wr_mask(), .sd2_ready(1'b0), .sd2_rd_valid(1'b0), .sd2_rd_data(16'd0),
	.rate_req_tgl(), .rate_req_code(), .rate_ack_tgl(1'b0), .fam_sel(),
	.sdc_sck(), .sdc_mosi(), .sdc_cs(), .sdc_miso(1'b1),
	.aux(aux_word), .aux_ev(pads_ev), .aux2(32'd0)
);

/////////////////////// the sound: the I2S back into samples, 16 bits to the framework ///////////////////////
wire [47:0] a_lr;
wire        a_tgl;
i2s_rx u_arx (.clk(clk_aud), .bck(core_bck), .lrck(core_lrck), .din(core_din), .lr(a_lr), .tgl(a_tgl));
reg  [15:0] aud_l = 16'd0, aud_r = 16'd0;
reg         a_tgl_d = 1'b0;
always @(posedge clk_aud) begin
	a_tgl_d <= a_tgl;
	if (a_tgl != a_tgl_d) begin aud_l <= a_lr[47:32]; aud_r <= a_lr[23:8]; end
end
assign AUDIO_L = aud_l;
assign AUDIO_R = aud_r;
assign AUDIO_S = 1'b1;
assign AUDIO_MIX = 2'd0;

/////////////////////// the picture: text and cover, 640 x 480 ///////////////////////
wire [9:0] vx, vy;
wire       vde, vhb, vvb, vhs, vvs, vpix;
video_640 u_tim (.clk(clk_vid), .x(vx), .y(vy), .de(vde), .hblank(vhb), .vblank(vvb), .hs(vhs), .vs(vvs));
reg  [2:0] vhb_d = 3'd0, vvb_d = 3'd0, vhs_d = 3'd0, vvs_d = 3'd0;      // with the pixel (3 clocks)
always @(posedge clk_vid) begin
	vhb_d <= {vhb_d[1:0], vhb}; vvb_d <= {vvb_d[1:0], vvb}; vhs_d <= {vhs_d[1:0], vhs}; vvs_d <= {vvs_d[1:0], vvs};
end
wire [7:0] tch;
wire       tch_v, tch_r;
text_frames u_txt (.clk(clk_sys), .rst_n(rst_n), .in_valid(ln_rx_valid), .in_data(ln_rx_data), .ch(tch), .ch_valid(tch_v), .ch_ready(tch_r));
text_term u_term (.clk_w(clk_sys), .ch(tch), .ch_valid(tch_v), .ch_ready(tch_r), .clk_pix(clk_vid), .x(vx), .y(vy), .pix(vpix));
wire        cov_on;
wire [15:0] cov;
// the cover, 240 x 240, read from the DDR3 at 0x38200000 where the Linux program writes it (rtl/cover_ddr.v; it was
// tang/m5/cover_frames.v's 120 x 120 in block RAM, shown doubled)
cover_ddr #(.BASE(32'h3820_0000), .N(240), .X0(384), .Y0(48)) u_cov (.clk(clk_sys), .rst_n(rst_n), .in_valid(ln_rx_valid), .in_data(ln_rx_data),
	.ddr_busy(c_busy), .ddr_burstcnt(c_burstcnt), .ddr_addr(c_addr), .ddr_dout(c_dout), .ddr_dout_ready(c_dout_ready), .ddr_rd(c_rd),
	.clk_pix(clk_vid), .x(vx), .y(vy), .on(cov_on), .rgb(cov));
assign CLK_VIDEO = clk_vid;
assign CE_PIXEL  = 1'b1;
assign VGA_DE = !(vhb_d[2] | vvb_d[2]);
assign VGA_HS = vhs_d[2];
assign VGA_VS = vvs_d[2];
assign VGA_R  = cov_on ? {cov[15:11], cov[15:13]} : vpix ? 8'hF0 : 8'h10;   // light grey on dark blue, as on the Tang
assign VGA_G  = cov_on ? {cov[10:5], cov[10:9]}   : vpix ? 8'hF0 : 8'h10;
assign VGA_B  = cov_on ? {cov[4:0], cov[4:2]}     : vpix ? 8'hF0 : 8'h40;

// LED: on while a Linux program is connected
assign LED_USER = ln_active;

endmodule
