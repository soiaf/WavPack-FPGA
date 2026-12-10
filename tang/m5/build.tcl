# SPDX-License-Identifier: BSD-3-Clause
# build.tcl -- Tang Console 138K: the M5 player (term pipeline), Gowin gw_sh build (Education edition is fine).
# Run from this folder:   C:\Gowin\Gowin_V1.9.11.03_Education_x64\IDE\bin\gw_sh.exe build.tcl
# Output: impl\pnr\tang_m5.fs (STANDALONE=1: tang_player.fs) and the reports in impl\pnr\ (tang_m5.rpt.txt resources, tang_m5.tr.html timing)
set_device GW5AST-LV138PG484AC1/I0 -device_version B
# DEFINES (environment, space separated, e.g. set DEFINES=RST_BUFG NO_DSD): extra Verilog defines for build experiments,
# written to impl/extra_defines.v, which is read right after gowin_defines.v.
proc envopt0 {name def} { global env; if {[info exists env($name)] && $env($name) ne ""} { return $env($name) }; return $def }
file mkdir impl
# BUF (environment): the stream buffer. ddr3 = the board's DDR3 (4 MB rings; host: no --bram), needs the DDR3 IP generated
# once in tang\ddr3_test\ip (tang/ddr3_test/README.md, step 1); bram = 64 KB of block RAM (host --bram). Default: ddr3 when
# that IP is there, else bram.
set ddr3ip ""
foreach d {../ddr3_test/ip/ddr3_memory_interface ../ddr3_test/ip} {
    if {$ddr3ip eq "" && [file exists "$d/ddr3_memory_interface.v"]} { set ddr3ip $d }
}
set buf [envopt0 BUF [expr {$ddr3ip ne "" ? "ddr3" : "bram"}]]
if {$buf eq "ddr3"} {
    if {$ddr3ip eq ""} { puts "ERROR: BUF=ddr3 but no DDR3 IP in ..\\ddr3_test\\ip (tang/ddr3_test/README.md, step 1)"; exit 1 }
    # PLL_INIT (environment): 1 = Gowin's PLL_INIT helper for the DDR3 PLL (pll_init.v, next to the DDR3 IP, else from a clone of
    # ddr3_framebuffer_gowin / DDR3FB or Sipeed's TangMega-138K-example / SIPEED138K); default 0 = static loop settings, no file
    set pllinit ""
    if {[envopt0 PLL_INIT 0] eq "1"} {
        foreach f [list "$ddr3ip/pll_init.v" "[envopt0 DDR3FB ../../../ddr3_framebuffer_gowin]/src/pll_init.v" \
                        "[envopt0 SIPEED138K ../../../TangMega-138K-example]/ddr_memory/ddr_memory_test_uart/src/pll_init.v"] {
            if {$pllinit eq "" && [file exists $f]} { set pllinit $f }
        }
        if {$pllinit eq ""} { puts "ERROR: PLL_INIT=1 but pll_init.v not found next to the DDR3 IP, in DDR3FB or SIPEED138K"; exit 1 }
    }
    puts "stream buffer: DDR3 (IP from $ddr3ip, DDR3 PLL [expr {$pllinit eq {} ? {static loop settings} : "PLL_INIT from $pllinit"}]); run the host WITHOUT --bram"
} elseif {$buf eq "bram"} {
    puts "stream buffer: block RAM (64 KB); run the host with --bram"
} else { puts "ERROR: BUF must be ddr3 or bram"; exit 1 }
# a failed build must not leave the previous bitstream to be programmed by mistake
file delete -force impl/pnr/tang_m5.fs impl/pnr/tang_player.fs
set fh [open impl/extra_defines.v w]
puts $fh "// written by build.tcl from DEFINES"
foreach d [envopt0 DEFINES ""] { puts $fh "`define $d" }
if {$buf eq "ddr3"} { puts $fh "`define BUF_DDR3"; if {$pllinit ne ""} { puts $fh "`define DDR_PLL_INIT" } }
# STANDALONE (environment, 1 = the standalone player): the BL616's UART at 10 Mbit/s (our firmware, tang/player_fw),
# the microSD card reader and the HDMI text screen (tang_m5_top.v header); needs BUF=ddr3
set standalone [envopt0 STANDALONE 0]
if {$standalone eq "1"} {
    if {$buf ne "ddr3"} { puts "ERROR: STANDALONE=1 needs the DDR3 stream buffer (the DDR3 IP)"; exit 1 }
    puts $fh "`define STANDALONE"
    puts "STANDALONE: the player for the BL616 firmware (UART 10 Mbit/s, card reader, HDMI text)"
}
close $fh
puts "extra defines: [envopt0 DEFINES {(none)}]"
add_file -type verilog "gowin_defines.v"
add_file -type verilog "impl/extra_defines.v"
add_file -type verilog "../../common/rtl/sdram_ctrl.v"
add_file -type verilog "../../common/rtl/uart.v"
add_file -type verilog "../../common/rtl/usb_cdc_bridge.v"
foreach f {usb_cdc.v sie.v phy_rx.v phy_tx.v ctrl_endp.v bulk_endp.v in_fifo.v out_fifo.v} {
    add_file -type verilog "../../ulx3s/us2_test/usb_cdc/$f"
}
add_file -type verilog "../../common/rtl/m5_core.v"
add_file -type verilog "../../common/rtl/m5_play.v"
add_file -type verilog "../../common/rtl/audio_sink5.v"
add_file -type verilog "../../common/rtl/audio_jack.v"
add_file -type verilog "../../common/rtl/audio_ring.v"
add_file -type verilog "../../common/rtl/crc32_frame.v"
add_file -type verilog "../../common/rtl/i2s_tx_ce.v"
add_file -type verilog "../../common/rtl/stream_decoder.v"
add_file -type verilog "../../common/rtl/dsd/stream_dsd.v"
add_file -type verilog "../../common/rtl/dsd/dsd_core.v"
add_file -type verilog "../../common/rtl/dsd/dsd_hfilt.v"
add_file -type verilog "../../common/rtl/dsd/dsd_pcm.v"
add_file -type verilog "../../common/rtl/dsd/dsd_pcm_rom.v"
add_file -type verilog "../../common/rtl/dsd/dsd_sink.v"
add_file -type verilog "../../common/rtl/stream_frame_rx.v"
add_file -type verilog "../../common/rtl/sd_ref.v"          ;# m5_core REF (the microSD card reader; not used by this build yet)
add_file -type verilog "../../common/rtl/sd_spi.v"
add_file -type verilog "../../common/rtl/stream_byte_fifo3.v"
add_file -type verilog "../../common/rtl/stream_byte_fifo_sd.v"
add_file -type verilog "../../common/rtl/sdram_byte_port.v"
add_file -type verilog "../../common/rtl/stream_desc_q.v"
add_file -type verilog "../../common/rtl/cfg_queue.v"
add_file -type verilog "../../common/rtl/stream_status_tx.v"
add_file -type verilog "../../common/rtl/stream_sample_fifo.v"
add_file -type verilog "../../common/rtl/stream_samples_tx.v"
add_file -type verilog "../../common/rtl/stream_bd_tx.v"
add_file -type verilog "../../common/rtl/async_fifo.v"
add_file -type verilog "../../common/rtl/uart_cdc_bridge.v"
add_file -type verilog "../../common/rtl/core/decorr_stage.v"
add_file -type verilog "../../common/rtl/core/gw_bitreader.v"
add_file -type verilog "../../common/rtl/core/gw_decoder_common.v"
add_file -type verilog "../../common/rtl/core/gw_decorr_pipe.v"
add_file -type verilog "../../common/rtl/core/gw_postproc.v"
add_file -type verilog "../../common/rtl/core/gw_postproc_stream.v"
add_file -type verilog "../../tang/m5/tang_m5_top.v"
add_file -type verilog "../../tang/m5/pll_main.v"
add_file -type verilog "../../tang/m5/pll_aud45.v"
add_file -type verilog "../../tang/m5/pll_aud49.v"
add_file -type verilog "../../tang/m5/clk_mux_gf.v"
add_file -type verilog "../../tang/tone_test/tone_gen.v"
if {$standalone eq "1"} {
    foreach f {../../tang/m5/text_frames.v ../../tang/m5/cover_frames.v ../../tang/m5/ddc_edid.v ../../tang/bl616_link/text_term.v ../../tang/bl616_link/font8x16.v ../../tang/bl616_link/dvi_tx.v ../../tang/bl616_link/hdmi_tx.v ../../tang/bl616_link/hdmi_dec.v ../../tang/bl616_link/pll_link.v
               ../../common/rtl/usb_hid_host/usb_pads.v ../../common/rtl/usb_hid_host/usb_hid_host.v ../../common/rtl/usb_hid_host/usb_hid_host_rom.v} {
        add_file -type verilog $f
    }
}
if {$buf eq "ddr3"} {
    # (variables, not quoted paths: sim/run_usb_sim.py reads the quoted ones from this file)
    foreach f [concat [list ../../common/rtl/ddr_phys_bridge.v ../ddr3_test/pll_ddr3_400.v $ddr3ip/ddr3_memory_interface.v] [expr {$pllinit eq "" ? {} : [list $pllinit]}]] {
        add_file -type verilog $f
    }
}
# CSTX (environment, space separated names from cst_exp/, e.g. set CSTX=lw_local): experiment constraints appended to a copy
# of tang_m5.cst (impl/tang_m5_build.cst), which is the one used.
set fi [open tang_m5.cst r]; set cst [read $fi]; close $fi
if {$buf eq "ddr3"} { set fx [open tang_m5_ddr3.cst r]; append cst "\n// ---- tang_m5_ddr3.cst\n" [read $fx]; close $fx }
if {$standalone eq "1"} { set fx [open tang_m5_standalone.cst r]; append cst "\n// ---- tang_m5_standalone.cst\n" [read $fx]; close $fx }
foreach x [envopt0 CSTX ""] { set fx [open cst_exp/$x.cst r]; append cst "\n// ---- cst_exp/$x.cst\n" [read $fx]; close $fx }
set fo [open impl/tang_m5_build.cst w]; puts -nonewline $fo $cst; close $fo
puts "extra constraints: [envopt0 CSTX {(none)}]"
add_file -type cst "impl/tang_m5_build.cst"
# NO_MAINPLL (bring-up experiment) has no main PLL clocks to name
# (one timing constraint file: tang_m5.sdc, or tang_m5_nopll.sdc, plus tang_m5_ddr3.sdc for BUF=ddr3, as impl/tang_m5_build.sdc)
set sdcin [expr {[lsearch -exact [envopt0 DEFINES ""] NO_MAINPLL] >= 0 ? "tang_m5_nopll.sdc" : "tang_m5.sdc"}]
set fi [open $sdcin r]; set sdc [read $fi]; close $fi
if {$buf eq "ddr3"} { set fx [open tang_m5_ddr3.sdc r]; append sdc "\n" [read $fx]; close $fx }
if {$standalone eq "1"} { set fx [open tang_m5_standalone.sdc r]; append sdc "\n" [read $fx]; close $fx }
set fo [open impl/tang_m5_build.sdc w]; puts -nonewline $fo $sdc; close $fo
add_file -type sdc "impl/tang_m5_build.sdc"
set_option -top_module tang_m5_top
set_option -output_base_name [expr {$standalone eq "1" ? "tang_player" : "tang_m5"}]
set_option -synthesis_tool gowinsynthesis
set_option -verilog_std sysv2017
set_option -use_sspi_as_gpio 1
set_option -use_mspi_as_gpio 1
# IOREG (environment, default 1): 0 leaves the I/O registers in the fabric (the tone test, which routes, sets only oreg_in_iob)
proc envopt1 {name def} { global env; if {[info exists env($name)] && $env($name) ne ""} { return $env($name) }; return $def }
set_option -ireg_in_iob  [envopt1 IOREG 1]
set_option -oreg_in_iob  [envopt1 IOREG 1]
set_option -ioreg_in_iob [envopt1 IOREG 1]
# Place and route experiments without editing this file (set before running gw_sh, e.g. in cmd: set ROUTE_OPT=1):
#   PLACE_OPT  place_option (default 3) and ROUTE_OPT route_option (default 2): Gowin's defaults for the GW5A(S)(T)-138 (SUG100);
#   the USB build routes with them and meets timing with margin (place 0 / route 0 leave some builds unrouted;
#   place 1 and 2 do not route).
#   SHOW_WARN  show_all_warn (default 1)
#   RUN        all (default) or pnr (gw_sh 1.9.11 still re-runs synthesis first, so this saves nothing)
proc envopt {name def} { global env; if {[info exists env($name)] && $env($name) ne ""} { return $env($name) }; return $def }
set_option -place_option [envopt PLACE_OPT 3]
set_option -route_option [envopt ROUTE_OPT 2]
# Report every warning (default 1), in the hope that place and route names the nets it could not route.
set_option -show_all_warn [envopt SHOW_WARN 1]
#   REPLICATE  1: let place and route duplicate high-fanout drivers (Gowin "Replicate Resources"); only set when given
if {[envopt REPLICATE ""] ne ""} { set_option -replicate_resources [envopt REPLICATE ""] }
puts "place_option [envopt PLACE_OPT 3]  route_option [envopt ROUTE_OPT 2]  run [envopt RUN all]"
run [envopt RUN all]
