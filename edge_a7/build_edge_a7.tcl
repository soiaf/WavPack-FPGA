# SPDX-License-Identifier: BSD-3-Clause
# build_edge_a7.tcl   Vivado non-project build for the Edge Artix-7 board (run from the repository root; build_edge_a7.sh (Linux) or
# build_edge_a7.bat (Windows) does that). Tested target: Vivado 2025.2, free Standard edition (covers the XC7A100T).
#
#   vivado -mode batch -source edge_a7/build_edge_a7.tcl -tclargs top=edge_a7_top family=192 main=75 buffer=sdram part=xc7a100tftg256-1
#
# Arguments (key=value, all optional):
#   top     edge_a7_top (the player, default) | sdram_sweep_top (SDRAM phase sweep) | uart_soak_top (PC-link soak test)
#   family  192 (default, any rate 6..192 kHz) | 44 | 48            (player only)
#   main    37 (default, 37.5 MHz decoder) | 25 (fallback) | 75 (75 MHz main and SDRAM clock, MAIN37 = 2; player and sweep)
#   buffer  sdram (default: 4 MB ring, 32 descriptor slots) | bram (64 KB on chip, 4 slots; run the host with -- --bram)
#   baud    PC link rate in Mbaud: 12 (default) | 8 | 6 | 3   (player only; m5_host finds 12 and 3 by itself)
#   phase   SDRAM chip clock phase in degrees (default 157.5 at 37.5 MHz, 292.5 at 75 MHz: measured on the Edge board with the sweep)
#   cas     SDRAM read capture, clocks after READ (sdram_ctrl CAS_WAIT_TOTAL; sweep CAS_WAIT): default 2 at 37.5 MHz, 3 at 75 MHz
#   strategy default | explore (Explore directives for place / phys_opt / route, plus a post-route phys_opt; slower, better timing)
#   bitonfail 0 (default: stop without a bitstream when timing fails) | 1 (write <out>_TIMINGFAIL.bit anyway, for experiments only)
#   part    xc7a100tftg256-1 (default) | xc7a35tftg256-1
#   out     output name (default derived from the options), written to build_a7/
#   NAME=V  any key in upper case is passed to synthesis as a top-level parameter, e.g. SEG_AN_OFF=0 or BTN_POLARITY=1
#
# Results in build_a7/: <out>.bit, <out>.mcs (SPI flash image), <out>_util.rpt, <out>_timing.rpt, <out>_io.rpt, and the analysis
# reports in build_a7/<out>_rpt/ (also packed as build_a7/<out>_rpt.tar.gz, the file to send for review; see the report section).
# The script stops with an error if timing fails, and warns loudly if the SDRAM registers did not land in the I/O blocks.

array set opt {top edge_a7_top family 192 main 37 buffer sdram phase "" cas "" baud 12 part xc7a100tftg256-1 out "" strategy default bitonfail 0}
set extra_generics [list]
foreach a $argv {
    set kv [split $a =]
    if {[llength $kv] == 2 && [regexp {^[A-Z][A-Z0-9_]*$} [lindex $kv 0]]} { lappend extra_generics $a; continue }
    if {[llength $kv] != 2 || ![info exists opt([lindex $kv 0])]} { error "bad argument '$a' (expected key=value, keys: [array names opt])" }
    set opt([lindex $kv 0]) [lindex $kv 1]
}
if {$opt(family) eq "any"} { set opt(family) 192 }
if {[lsearch {3 6 8 12} $opt(baud)] < 0} { error "baud must be 3, 6, 8 or 12 (Mbaud)" }
if {[lsearch {192 44 48} $opt(family)] < 0} { error "family must be 192 (any), 44 or 48 on the Artix-7 (see clocks_a7.v)" }

if {[lsearch {37 25 75} $opt(main)] < 0} { error "main must be 37, 25 or 75 (MHz)" }
if {[lsearch {default explore} $opt(strategy)] < 0} { error "strategy must be default or explore" }
set main37 [expr {$opt(main) eq "25" ? 0 : ($opt(main) eq "75" ? 2 : 1)}]
if {$opt(phase) eq ""} { set opt(phase) [expr {$main37 == 2 ? 292.5 : 157.5}] }
if {$opt(cas) eq ""}   { set opt(cas)   [expr {$main37 == 2 ? 3 : 2}] }
set sd     [expr {$opt(buffer) eq "bram" ? 0 : 1}]
set ns     [expr {$sd ? 5 : 2}]
if {$opt(out) eq ""} {
    if {$opt(top) eq "sdram_sweep_top"} {
        set opt(out) "sweep_a7[expr {$main37 == 2 ? {_75} : {}}][expr {$opt(cas) == ($main37 == 2 ? 3 : 2) ? {} : "_c$opt(cas)"}]"
    } elseif {$opt(top) eq "uart_soak_top"} {
        set opt(out) "soak_a7"
    } else {
        set opt(out) "m5_a7_$opt(family)[expr {$main37 == 2 ? {_75} : ($main37 ? {} : {_25})}][expr {$sd ? {} : {_bram}}][expr {$opt(baud) eq {12} ? {} : "_$opt(baud)M"}][expr {$opt(cas) == ($main37 == 2 ? 3 : 2) ? {} : "_c$opt(cas)"}][expr {$opt(strategy) eq {explore} ? {_x} : {}}][expr {[lsearch $extra_generics I2S_EXACT=1] >= 0 ? {_exact} : {}}]"
    }
}
file mkdir build_a7
set out build_a7/$opt(out)

# ---------------- sources ----------------
set core [glob common/rtl/core/*.v]
set common {common/rtl/sdram_ctrl.v common/rtl/uart.v edge_a7/btn_polarity.v}
set player {common/rtl/m5_core.v common/rtl/m5_play.v common/rtl/audio_sink5.v common/rtl/audio_jack.v common/rtl/audio_ring.v common/rtl/crc32_frame.v common/rtl/i2s_tx_ce.v common/rtl/stream_decoder.v common/rtl/dsd/stream_dsd.v common/rtl/dsd/dsd_core.v common/rtl/dsd/dsd_hfilt.v common/rtl/dsd/dsd_pcm.v common/rtl/dsd/dsd_pcm_rom.v common/rtl/dsd/dsd_sink.v common/rtl/stream_frame_rx.v
            common/rtl/stream_byte_fifo3.v common/rtl/stream_byte_fifo_sd.v common/rtl/sdram_byte_port.v common/rtl/stream_desc_q.v common/rtl/cfg_queue.v common/rtl/stream_status_tx.v
            common/rtl/stream_sample_fifo.v common/rtl/stream_samples_tx.v common/rtl/stream_bd_tx.v common/rtl/async_fifo.v common/rtl/uart_cdc_bridge.v
            edge_a7/clocks_a7.v edge_a7/edge_a7_top.v}
if {$opt(top) eq "sdram_sweep_top"} {
    read_verilog [concat $common edge_a7/sdram_sweep_top.v]
    set generics [concat [expr {$main37 == 2 ? {MAIN75=1} : {}}] CAS_WAIT=$opt(cas) $extra_generics]
} elseif {$opt(top) eq "uart_soak_top"} {
    read_verilog {common/rtl/uart.v common/rtl/async_fifo.v common/rtl/uart_cdc_bridge.v edge_a7/btn_polarity.v edge_a7/clocks_a7.v edge_a7/uart_soak_top.v}
    set generics $extra_generics
} else {
    read_verilog [concat $common $player $core]
    set generics [list FAMILY=$opt(family) MAIN37=$main37 SD_FIFO=$sd NS_LOG2=$ns SD_PHASE=$opt(phase) SD_CAS=$opt(cas) UART_BAUD=[expr {$opt(baud) * 1000000}]]
    set generics [concat $generics $extra_generics]
}
read_xdc edge_a7/edge_a7.xdc

puts "=== $opt(top) on $opt(part): [join $generics { }] -> $out"
set gargs [list]
foreach g $generics { lappend gargs -generic $g }
# RST_BUFG: the decoder core's reset on a global buffer, as in the open-source Edge build (common/rtl/stream_decoder.v)
synth_design -top $opt(top) -part $opt(part) {*}$gargs -verilog_define RST_BUFG

# ---------------- clock groups (see the timing section of edge_a7.xdc) ----------------
if {$opt(top) eq "edge_a7_top" || $opt(top) eq "uart_soak_top"} {
    set g_main [get_clocks -of_objects [get_pins -hierarchical -filter {NAME =~ *u_mmcm0/CLKOUT0 || NAME =~ *u_mmcm0/CLKOUT2 || NAME =~ *u_mmcm0/CLKOUT3}]]
    set g_24   [get_clocks -of_objects [get_pins -hierarchical -filter {NAME =~ *u_mmcm0/CLKOUT1}]]
    set g_uart [get_clocks -of_objects [get_pins -hierarchical -filter {NAME =~ *u_mmcm0/CLKOUT4}]]
    set g_aud  [get_clocks -of_objects [get_pins -hierarchical -filter {NAME =~ *u_mmcm1/CLKOUT0}]]
    # native DSD clock (MMCM 2, player only): every crossing to it is an async FIFO or a synchroniser, like the others
    set g_dsd  [get_clocks -quiet -of_objects [get_pins -quiet -hierarchical -filter {NAME =~ *u_mmcm2/CLKOUT0}]]
    puts "clock groups: main {$g_main}  buttons {$g_24}  uart {$g_uart}  audio {$g_aud}  dsd {$g_dsd}"
    # CDC review (common/tools/cdc_check.py): the groups are unrelated, but set_clock_groups -asynchronous would leave
    # every crossing untimed. Each crossing is a Gray-code async FIFO, a synchroniser, a value held stable by a handshake, or a
    # quasi-static value; all of them need a BOUNDED delay (a Gray pointer's bits must arrive within one clock of each other; a
    # held value must arrive before the signal that qualifies it). So: every path between two groups gets -datapath_only max delay
    # = the destination clock's period (UG949), and the Gray pointers a bus skew limit.
    set groups [list $g_main $g_24 $g_uart $g_aud]
    if {[llength $g_dsd]} { lappend groups $g_dsd }
    foreach ga $groups {
        foreach gb $groups {
            if {$ga eq $gb} continue
            foreach ca $ga {
                foreach cb $gb {
                    set_max_delay -datapath_only -from $ca -to $cb [get_property PERIOD $cb]
                }
            }
        }
    }
    # Gray pointer bus skew, one constraint per async FIFO and direction (one wildcard constraint over all the FIFOs
    # gave TIMING-34 / TIMING-38), limit = the faster of the two clocks' periods (as Xilinx's XPM_CDC FIFOs). The pointer's MSB is
    # the binary counter's MSB (Gray MSB = binary MSB), which synthesis merges into wbin / rbin: those count as sources too.
    foreach inst [lsort -unique [lmap c [get_cells -quiet -hierarchical -filter {NAME =~ */rq1_wgray_reg*}] {regsub {/rq1_wgray_reg.*$} $c {}}]] {
        foreach {src dst} {w r r w} {
            set f [get_cells -quiet -hierarchical -filter "NAME =~ $inst/${src}gray_reg* || NAME =~ $inst/${src}bin_reg*"]
            set t [get_cells -quiet -hierarchical -filter "NAME =~ $inst/${dst}q1_${src}gray_reg*"]
            if {![llength $f] || ![llength $t]} continue
            set cf [get_clocks -quiet -of_objects [get_pins -quiet -of_objects [lindex $f 0] -filter {IS_CLOCK}]]
            set ct [get_clocks -quiet -of_objects [get_pins -quiet -of_objects [lindex $t 0] -filter {IS_CLOCK}]]
            set lim 6.0
            if {[llength $cf] && [llength $ct]} { set lim [expr {min([get_property PERIOD [lindex $cf 0]], [get_property PERIOD [lindex $ct 0]])}] }
            puts "bus skew $inst ${src}gray -> ${dst}q1: $lim ns"
            set_bus_skew -from $f -to $t $lim
        }
    }
} else {
    # sweep: sequencer / DRP / UART on the 50 MHz input clock, test engine on the MMCM's main clock (crossings are synchronised)
    set g_50   [get_clocks clk_50mhz]
    set g_main [get_clocks -of_objects [get_pins -hierarchical -filter {NAME =~ *u_mmcm/CLKOUT0 || NAME =~ *u_mmcm/CLKOUT2}]]
    puts "clock groups: 50 MHz {$g_50}  main {$g_main}"
    set_clock_groups -asynchronous -group $g_50 -group $g_main
}

# ---------------- analysis reports (build_a7/<out>_rpt/) ----------------
# Text reports for reviewing timing and structure, mainly for the for 75 MHz timing. Each one runs inside catch, so a report that an
# older or newer Vivado does not know only leaves a note in its file. Vivado's timing models include DSP48E1 and RAMB36E1
# internals (openXC7 2026-10-11 does not time those paths), so the from_/to_/through_ reports are the ones to look at for them.
set rpt ${out}_rpt
file delete -force $rpt
file mkdir $rpt
proc rep {name cmd} {
    global rpt
    if {[catch {uplevel #0 "$cmd -file $rpt/$name.rpt"} err]} {
        set f [open $rpt/$name.rpt w]; puts $f "report failed: $cmd\n$err"; close $f
        puts "    report $name failed: $err"
    }
}
proc rep_cells {name filter args} {
    # timing paths that start at, end at, or pass through the cells matching filter (none: an empty note)
    set cells [get_cells -quiet -hierarchical -filter $filter]
    if {![llength $cells]} { global rpt; set f [open $rpt/$name.rpt w]; puts $f "no cells match $filter"; close $f; return }
    set ::rep_cells_args $args
    rep $name "report_timing {*}\$::rep_cells_args -max_paths 100 -nworst 1 -sort_by slack -input_pins -significant_digits 3"
}
proc rep_paths {stage} {
    global rpt
    set dsp  {REF_NAME =~ DSP48*}
    set ram  {REF_NAME =~ RAMB*}
    rep ${stage}_timing_summary  "report_timing_summary -max_paths 50 -report_unconstrained -warn_on_violation -significant_digits 3"
    rep ${stage}_worst200        "report_timing -delay_type max -max_paths 200 -nworst 1 -sort_by slack -input_pins -significant_digits 3"
    set d [get_cells -quiet -hierarchical -filter $dsp]
    set r [get_cells -quiet -hierarchical -filter $ram]
    rep_cells ${stage}_from_dsp    $dsp -from $d
    rep_cells ${stage}_to_dsp      $dsp -to $d
    rep_cells ${stage}_from_bram   $ram -from $r
    rep_cells ${stage}_to_bram     $ram -to $r
    rep ${stage}_cdc             "report_cdc -details"
    rep ${stage}_bus_skew        "report_bus_skew"
    rep ${stage}_design_analysis "report_design_analysis -timing -logic_level_distribution -logic_level_dist_paths 1000 -max_paths 100"
}

puts "=== post-synthesis reports"
rep synth_util       "report_utilization -hierarchical -hierarchical_depth 4"
rep synth_dsp_cells  "report_utilization -cells \[get_cells -quiet -hierarchical -filter {REF_NAME =~ DSP48*}\]"
rep_paths synth
write_checkpoint -force ${out}_synth.dcp

# ---------------- implementation ----------------
if {$opt(strategy) eq "explore"} {
    opt_design -directive Explore
    place_design -directive Explore
    phys_opt_design -directive AggressiveExplore
    route_design -directive Explore
    phys_opt_design -directive AggressiveExplore
} else {
    opt_design
    place_design
    phys_opt_design
    route_design
}

report_utilization    -file ${out}_util.rpt
report_timing_summary -file ${out}_timing.rpt -max_paths 20
report_io             -file ${out}_io.rpt
report_clocks         -file ${out}_clocks.rpt

# ---------------- checks ----------------
set wns [get_property SLACK [get_timing_paths -delay_type max -max_paths 1]]
set whs [get_property SLACK [get_timing_paths -delay_type min -max_paths 1]]
puts "=== timing: WNS $wns ns, WHS $whs ns"
foreach c [get_clocks] { puts [format "    clock %-28s %8.3f ns  (%.4f MHz)" $c [get_property PERIOD $c] [expr {1000.0 / [get_property PERIOD $c]}]] }

# SDRAM registers must sit in the I/O blocks (ILOGIC / OLOGIC sites), otherwise the pin timing depends on placement
set io_regs [get_cells -quiet -hierarchical -filter {IS_SEQUENTIAL && (NAME =~ *u_sdram/sd_addr_reg* || NAME =~ *u_sdram/sd_ba_reg* || NAME =~ *u_sdram/sd_dqm_reg* || NAME =~ *u_sdram/sd_cmd_reg* || NAME =~ *u_sdram/sd_data_out_reg* || NAME =~ *u_sdram/captured_data_reg*)}]
set n_io 0; set not_io {}
foreach c $io_regs {
    set site [get_property LOC $c]
    if {[string match ILOGIC* $site] || [string match OLOGIC* $site]} { incr n_io } else { lappend not_io "$c ($site)" }
}
puts "=== SDRAM registers in IOBs: $n_io of [llength $io_regs]"
if {[llength $not_io]} { puts "    not packed: [join $not_io {, }]" }

puts "=== utilisation: see ${out}_util.rpt and ${out}_util_hier.rpt"
report_utilization -hierarchical -hierarchical_depth 1 -file ${out}_util_hier.rpt

puts "=== routed reports in $rpt/"
rep_paths routed
rep routed_methodology       "report_methodology"
rep routed_qor_suggestions   "report_qor_suggestions -max_paths 100"
rep routed_high_fanout       "report_high_fanout_nets -timing -load_types -max_nets 50"
rep routed_control_sets      "report_control_sets -verbose -sort_by clock_enable"
rep routed_ram_utilization   "report_ram_utilization -include_lutram"
rep routed_congestion        "report_design_analysis -congestion -complexity"
rep routed_clock_interaction "report_clock_interaction -significant_digits 3"
rep routed_cdc               "report_cdc -details"
rep routed_util_hier         "report_utilization -hierarchical -hierarchical_depth 4"
rep routed_drc               "report_drc"
write_checkpoint -force ${out}_routed.dcp
set f [open $rpt/summary.txt w]
puts $f "out $out  top $opt(top)  main $opt(main) MHz  cas $opt(cas)  phase $opt(phase)  buffer $opt(buffer)  strategy $opt(strategy)"
puts $f "vivado [version -short]  part $opt(part)  generics [join $generics { }]"
# the source version: VERSION holds the commit a snapshot was made from (host\snapshot.bat, git archive); in the git
# working copy itself it is the unexpanded template, and "git working copy" is reported instead
set ver "unknown (no VERSION file)"
if {[file exists VERSION]} { set vf [open VERSION r]; set ver [string trim [read $vf]]; close $vf
    if {[string match {$Format*} $ver]} { set ver "git working copy (not a snapshot)" } }
puts $f "source $ver  ([pwd])"
puts $f "WNS $wns ns  WHS $whs ns"
foreach c [get_clocks] { puts $f [format "clock %-28s %8.3f ns  (%.4f MHz)" $c [get_property PERIOD $c] [expr {1000.0 / [get_property PERIOD $c]}]] }
puts $f "SDRAM registers in IOBs: $n_io of [llength $io_regs]"
close $f
foreach l {vivado_last.log} { if {[file exists build_a7/$l]} { file copy -force build_a7/$l $rpt/$l } }
if {[catch {exec tar -czf ${rpt}.tar.gz -C build_a7 [file tail $rpt]} err]} { puts "    (could not pack ${rpt}.tar.gz: $err)" } else { puts "=== reports packed: ${rpt}.tar.gz" }

if {[llength $not_io]} { puts "WARNING: SDRAM registers not in IOBs (listed above): the read window can move between builds; re-run the sweep with this build" }
set bit $out
if {$wns < 0 || $whs < 0} {
    if {!$opt(bitonfail)} { error "TIMING FAILED (WNS $wns, WHS $whs): see ${out}_timing.rpt and $rpt/ (bitonfail=1 writes a bitstream anyway)" }
    set bit ${out}_TIMINGFAIL
    puts "WARNING: TIMING FAILED (WNS $wns, WHS $whs); writing ${bit}.bit for experiments only"
}
write_bitstream -force ${bit}.bit
write_cfgmem -force -format mcs -size 8 -interface SPIx4 -loadbit "up 0x0 ${bit}.bit" -file ${bit}.mcs
puts "=== built ${bit}.bit and ${bit}.mcs"
