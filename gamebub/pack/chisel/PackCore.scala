// SPDX-License-Identifier: BSD-3-Clause
// PackCore: the WavPack pack player (gamebub/pack) as a drop-in Game Bub 1.1 core, built against the unmodified framework.
// All of its logic is the Verilog module gbpk_core (gamebub/pack/rtl/gbpk_core.v, around the BSD player in common/rtl); this
// wrapper only binds it to the framework's documented interfaces (net.gamebub.framework.interface: ClocksV0, VideoV0, AudioV0,
// HostV0, InputBasicV0, SdramV0) and nothing else of the platform, so the built core may use the framework under
// CERN-OHL-W-2.0 (the framework's LICENSE, option 1). gamebub/build_pack_core.sh copies this file into the upstream tree
// (net/gamebub/core/wavpack/) next to upstream's own cores; nothing of upstream's is changed.
package net.gamebub.core.wavpack

import chisel3._
import net.gamebub.framework.Core
import net.gamebub.framework.interface._

class gbpk_core(params: Map[String, Param]) extends ExtModule(params) {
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
    val cmdc_busy = Input(Bool())
    val cmdc_done = Input(Bool())
    val cmdc_error = Input(Bool())
    val buttons = Input(UInt(12.W))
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
    val audio_l = Output(UInt(16.W))
    val audio_r = Output(UInt(16.W))
    // the player's own I2S at the file's rate: no pins in a drop-in core (the framework drives the DAC from AudioV0)
    val dac_mclk = Output(Bool())
    val dac_bclk = Output(Bool())
    val dac_wclk = Output(Bool())
    val dac_din = Output(Bool())
  })
}

class PackCore extends Module with Core {
  // The platform-side clocks as the boot core and the Game Boy core make them: system, display, QSPI from one MMCM (inside
  // gbpk_core, u_mmcm_p). System 16.78 MHz (VCO / 56), as the patched-firmware player (gamebub/fpga/chisel/WavPlayerCore.scala).
  val mmcmVcoHz = 50_000_000.toDouble / 3 * 56.375
  val displayDivider = (mmcmVcoHz / ClocksV0.getClockDisplayHz(1.0 / 60.0)._1).floor.toInt
  val systemHz = (mmcmVcoHz / 56).toInt

  val io = IO(new Bundle {
    val clocks = new ClocksV0(
      clockSystemHz = systemHz,
      clockDisplayHz = (mmcmVcoHz / displayDivider).toInt,
      clockSpiHz = (mmcmVcoHz / 5).toInt,
    )
    // the menu and the cover (gbpk_video.v): 240 x 160, scaled by 3 to 720 x 480
    val video = new VideoV0(
      videoWidth = 240,
      videoHeight = 160,
      colorDepthR = 5,
      colorDepthG = 5,
      colorDepthB = 5,
      framePeriod = 1.0 / 60.0,
    )
    val audio = new AudioV0()
    val host = new HostV0()
    val input = new InputBasicV0()
    val sdram = new SdramV0()
  })

  val p = Module(new gbpk_core(Map(
    "DISP_DIV" -> IntParam(displayDivider),
    "FRAME_CLKS" -> IntParam(systemHz / 60),
    "VID_W" -> IntParam(240),
    "VID_H" -> IntParam(160),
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
  p.io.cmdc_busy := io.host.commandCore.busy
  p.io.cmdc_done := io.host.commandCore.done
  p.io.cmdc_error := io.host.commandCore.error

  // gbpk_core's order: [0] A [1] B [2] X [3] Y [4] up [5] down [6] left [7] right [8] L [9] R [10] start [11] select
  val b = io.input.buttons
  p.io.buttons := VecInit(Seq(b.a, b.b, b.x, b.y, b.up, b.down, b.left, b.right, b.l, b.r, b.start, b.select)).asUInt

  io.video.data.r := p.io.vid_r
  io.video.data.g := p.io.vid_g
  io.video.data.b := p.io.vid_b
  io.video.dataEnable := p.io.vid_de
  io.video.hblank := p.io.vid_hblank
  io.video.vblank := p.io.vid_vblank

  io.audio.left := p.io.audio_l.asSInt
  io.audio.right := p.io.audio_r.asSInt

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
}
