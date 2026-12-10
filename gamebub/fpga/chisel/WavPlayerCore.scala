// SPDX-License-Identifier: CERN-OHL-S-2.0
// WavPlayerCore: the WavPack player (an m5_host board over USB) as a Game Bub core. All of its logic is the Verilog
// module gbwv_core (gamebub/fpga/rtl/gbwv_core.v, around the BSD player in common/rtl); this wrapper only binds it to the
// framework's interfaces. gamebub/build_player.sh copies this file into the upstream tree (net/gamebub/core/wavplayer/) and
// passes the Verilog files to the build (GAMEBUB_EXTRA_FILES, see gamebub/patches/).
package net.gamebub.core.wavplayer

import chisel3._
import net.gamebub.framework.Core
import net.gamebub.framework.interface._
import platform.handheld.HandheldTop

class gbwv_core(params: Map[String, Param]) extends ExtModule(params) {
  val io = FlatIO(new Bundle {
    val clock = Input(Clock())
    val reset = Input(Bool())
    val clk_in_50 = Input(Clock())
    val clk_out_sys = Output(Clock())
    val clk_out_disp = Output(Clock())
    val clk_out_spi = Output(Clock())
    val clocks_locked = Output(Bool())
    val mem_enable = Input(Bool())
    val mem_write = Input(Bool())
    val mem_address = Input(UInt(32.W))
    val mem_dataWrite = Input(UInt(32.W))
    val mem_done = Output(Bool())
    val mem_dataRead = Output(UInt(32.W))
    val cmdh_request = Input(Bool())
    val cmdh_busy = Output(Bool())
    val cmdh_done = Output(Bool())
    val cmdh_error = Output(Bool())
    val cmdc_request = Output(Bool())
    val vid_r = Output(UInt(5.W))
    val vid_g = Output(UInt(5.W))
    val vid_b = Output(UInt(5.W))
    val vid_de = Output(Bool())
    val vid_hblank = Output(Bool())
    val vid_vblank = Output(Bool())
    val sdram_clk = Output(Clock())
    val sdram_cke = Output(Bool())
    val sdram_cs = Output(Bool())
    val sdram_ras = Output(Bool())
    val sdram_cas = Output(Bool())
    val sdram_we = Output(Bool())
    val sdram_dqm = Output(UInt(2.W))
    val sdram_ba = Output(UInt(2.W))
    val sdram_a = Output(UInt(13.W))
    val sdram_dq_i = Input(UInt(16.W))
    val sdram_dq_o = Output(UInt(16.W))
    val sdram_dq_oe = Output(Bool())
    val dac_mclk = Output(Bool())
    val dac_bclk = Output(Bool())
    val dac_wclk = Output(Bool())
    val dac_din = Output(Bool())
  })
}

class WavPlayerCore extends Module with Core {
  // The platform-side clocks exactly as the boot core makes them (HandheldBoot): system, display, QSPI from one MMCM.
  val mmcmVcoHz = 50_000_000.toDouble / 3 * 56.375
  val displayDivider = (mmcmVcoHz / ClocksV0.getClockDisplayHz(1.0 / 60.0)._1).floor.toInt
  val systemHz = (mmcmVcoHz / 56).toInt

  val io = IO(new Bundle {
    val clocks = new ClocksV0(
      clockSystemHz = systemHz,
      clockDisplayHz = (mmcmVcoHz / displayDivider).toInt,
      clockSpiHz = (mmcmVcoHz / 5).toInt,
    )
    // the cover and a background (gbwv_video.v): 180 x 120, scaled by 4 to 720 x 480, the same area as the UI overlay (200 wide
    // would run past the rev 4 panel's left edge: displayOffsetX = -28)
    val video = new VideoV0(
      videoWidth = 180,
      videoHeight = 120,
      colorDepthR = 5,
      colorDepthG = 5,
      colorDepthB = 5,
      framePeriod = 1.0 / 60.0,
    )
    val host = new HostV0()
    val sdram = new SdramV0()
    val audioI2s = new AudioI2sV0()
  })
  // The MCU's UI at 2 bits per pixel (transparent / black / grey / white): frees ~33 block RAM tiles for the picture (
  // a black / grey / white UI while the player runs). Was full depth (as the boot
  // core) before.
  HandheldTop.overlayFullDepth = false

  val p = Module(new gbwv_core(Map(
    "DISP_DIV" -> IntParam(displayDivider),
    "FRAME_CLKS" -> IntParam(systemHz / 60),
    "VID_W" -> IntParam(180),
    "VID_H" -> IntParam(120),
    "COV" -> IntParam(120),
  )))
  p.io.clock := clock
  p.io.reset := reset.asBool
  p.io.clk_in_50 := io.clocks.clockIn50M
  io.clocks.clockOutSystem := p.io.clk_out_sys
  io.clocks.clockOutDisplay := p.io.clk_out_disp
  io.clocks.clockOutSpi := p.io.clk_out_spi
  io.clocks.locked := p.io.clocks_locked

  p.io.mem_enable := io.host.mem.enable
  p.io.mem_write := io.host.mem.write
  p.io.mem_address := io.host.mem.address
  p.io.mem_dataWrite := io.host.mem.dataWrite
  io.host.mem.done := p.io.mem_done
  io.host.mem.dataRead := p.io.mem_dataRead
  p.io.cmdh_request := io.host.commandHost.request
  io.host.commandHost.busy := p.io.cmdh_busy
  io.host.commandHost.done := p.io.cmdh_done
  io.host.commandHost.error := p.io.cmdh_error
  io.host.commandCore.request := p.io.cmdc_request

  io.video.data.r := p.io.vid_r
  io.video.data.g := p.io.vid_g
  io.video.data.b := p.io.vid_b
  io.video.dataEnable := p.io.vid_de
  io.video.hblank := p.io.vid_hblank
  io.video.vblank := p.io.vid_vblank

  io.sdram.clock := p.io.sdram_clk
  io.sdram.cke := p.io.sdram_cke
  io.sdram.cs := p.io.sdram_cs
  io.sdram.ras := p.io.sdram_ras
  io.sdram.cas := p.io.sdram_cas
  io.sdram.we := p.io.sdram_we
  io.sdram.dqm := p.io.sdram_dqm
  io.sdram.bank := p.io.sdram_ba
  io.sdram.address := p.io.sdram_a
  p.io.sdram_dq_i := io.sdram.dataIn
  io.sdram.dataOut := p.io.sdram_dq_o
  io.sdram.dataDir := p.io.sdram_dq_oe

  io.audioI2s.mclk := p.io.dac_mclk
  io.audioI2s.bclk := p.io.dac_bclk
  io.audioI2s.wclk := p.io.dac_wclk
  io.audioI2s.data := p.io.dac_din
}
