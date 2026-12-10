#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Open-source build for the Edge Artix-7 (XC7A100T-FTG256): yosys + nextpnr-xilinx (openXC7) + prjxray, no Vivado.
Runs on Windows and Linux. Run from the repository root (the folder with common/rtl/m5_core.v and common/rtl/core/):

  python edge_a7/build_oss_a7.py [any|44|48] [25] [bram] [sweep] [phase:157.5 (292.5 with main75)] [gen:NAME:VALUE ...] [prog]

  any (default)  FAMILY 192: any rate 6..192 kHz          44 / 48   slower audio clock builds
  25             25 MHz decoder fallback                    bram      64 KB on-chip buffer (host: -- --bram)
  exact          exact I2S clock division (rates f_aud / (256 x 1, 2, 4, 8)) for an MCLK-clocked DAC on i2s_mclk (Pmod I2S2); use with 44
  main75         75 MHz main clock (name _75x; phase 292.5, cas 3). NOT trusted from this flow: openXC7 2026-10-11 does not time
                 DSP48E1 or RAMB36 outputs; build 75 MHz with Vivado (build_edge_a7.sh / .bat 75)
  diag           add nextpnr's detailed timing report and router congestion heatmaps (<name>_heat/); summary:
                 python edge_a7/timing_report.py <out>/<name>_pnr.log
  sweep          the SDRAM phase-sweep bitstream            phase:N   SDRAM chip clock phase in degrees (sweep_report.py)
  bramsweep:M    block-RAM site sweep (bram_sweep_top.v): every RAMB site in one mode; M = 0..8 (shapes listed in bram_sweep_top.v)
  bramtest       block RAM self-test bitstream (bram_test_top.v; results on the UART at 115200)
  soak           PC-link soak test (uart_soak_top.v: echo at 12 / 8 / 6 / 3 Mbaud, right button = next rate; PC side uart_soak.c)
  baud:N         player's PC link rate in Mbaud: 12 (default), 8, 6 or 3 (m5_host finds 12 and 3 by itself)
  gen:NAME:V     extra top-level parameter (e.g. gen:SEG_AN_OFF:0)
  seed:N         nextpnr placement seed (try another if a build fails timing by a hair)
  nomerge        skip the post-synthesis opt_merge (identical-LUT merging, see below); the name gets _nomerge
  synth:OPT      extra synth_xilinx option (e.g. synth:-abc9 timing-driven LUT mapping, synth:-retime); the name gets _syn
  pnr:ARG        extra nextpnr-xilinx argument, e.g. pnr:--placer-heap-congestion-spread pnr:--placer-heap-beta=0.75
  def:NAME       Verilog define for synthesis (e.g. def:DEC_DEBUG, the decoder input-hash debug build)
  prog           load the bitstream over JTAG with openFPGALoader afterwards (volatile)

Tools needed on PATH (see README_EDGE_A7.md, "Open-source toolchain"):
  yosys            from the YosysHQ oss-cad-suite release the openXC7 release names (its BUILD-INFO.json: yosys-release-tag)
  nextpnr-xilinx, fasm2frames, xc7frames2bit   from the openXC7 toolchain release (github.com/cavearr/toolchain-openxc7-releases)
  openFPGALoader   (only for 'prog'; it is in the oss-cad-suite)
The prjxray database is found next to nextpnr-xilinx (<openxc7>/share/nextpnr/external/prjxray-db) or via PRJXRAY_DB.

Outputs in build_oss/ (or $OSS_OUT/): <name>.bit, the reports (<name>_report.json: Fmax and utilisation), logs.
Differences from the Vivado flow:
  * nextpnr-xilinx does not honour the IOB attribute, so the SDRAM registers sit in the fabric next to the pins (as they do in
    the ULX3S build); measure the SDRAM phase with a sweep bitstream built by THIS flow, not the Vivado one.
  * Block RAM cascading is switched off in synthesis: nextpnr-xilinx does not keep a cascaded RAMB36 pair in adjacent sites and
    the cascade net then cannot be routed. Without cascades the memories use the same number of RAMB36.
  * Use the openXC7 release or later. Older nextpnr-xilinx (c68c135) routes nets through unplaced
    BUFGCTRLs without configuring them, so those nets read as constants on the board (openXC7/nextpnr PR #81). Every build runs
    edge_a7/check_bufg_passthrough.py on the routed design and stops if any net is hit.
  * Block RAM uses yosys's stock mapping: x9 with its parity bit passes on every RAMB36 site with openXC7
    (bram_sweep_top.v MODE 8). Apparent BRAM faults with older toolchains were the BUFGCTRL routing bug above.
  * nextpnr times each clock domain on its own and does not time crossings between the MMCM outputs, which is what this design
    needs (every crossing is an async FIFO or a synchroniser), so no clock-group constraints are required.
"""
import json, os, shutil, subprocess, sys, time

PART = "xc7a100tftg256-1"
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.join(ROOT, os.environ.get("OSS_OUT", "build_oss"))   # OSS_OUT=build_oss_new keeps builds from another toolchain apart

CORE = sorted(os.path.join("common/rtl/core", f) for f in os.listdir(os.path.join(ROOT, "common/rtl/core")) if f.endswith(".v"))
# the old core (common/rtl/core_old), only with def:OLD_DECORR
CORE_OLD = sorted(os.path.join("common/rtl/core_old", f) for f in os.listdir(os.path.join(ROOT, "common/rtl/core_old")) if f.endswith(".v"))
COMMON = ["common/rtl/sdram_ctrl.v", "common/rtl/uart.v", "edge_a7/btn_polarity.v"]
PLAYER = ["common/rtl/m5_core.v", "common/rtl/m5_play.v", "common/rtl/audio_sink5.v", "common/rtl/audio_jack.v", "common/rtl/audio_ring.v", "common/rtl/crc32_frame.v", "common/rtl/i2s_tx_ce.v",
          "common/rtl/stream_decoder.v", "common/rtl/dsd/stream_dsd.v", "common/rtl/dsd/dsd_core.v", "common/rtl/dsd/dsd_hfilt.v", "common/rtl/dsd/dsd_pcm.v", "common/rtl/dsd/dsd_pcm_rom.v", "common/rtl/dsd/dsd_sink.v", "common/rtl/stream_frame_rx.v", "common/rtl/stream_byte_fifo3.v", "common/rtl/stream_byte_fifo_sd.v", "common/rtl/sdram_byte_port.v",
          "common/rtl/stream_desc_q.v", "common/rtl/cfg_queue.v", "common/rtl/stream_status_tx.v", "common/rtl/stream_sample_fifo.v", "common/rtl/stream_samples_tx.v", "common/rtl/stream_bd_tx.v",
          "common/rtl/async_fifo.v", "common/rtl/uart_cdc_bridge.v", "edge_a7/clocks_a7.v", "edge_a7/edge_a7_top.v"]


def die(msg):
    print("BUILD FAILED: " + msg)
    sys.exit(1)


def run(cmd, log):
    t0 = time.time()
    print("  $ " + " ".join(cmd[:3]) + (" ..." if len(cmd) > 3 else ""), flush=True)
    with open(log, "w") as f:
        r = subprocess.run(cmd, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT)
    print(f"    {time.time() - t0:.0f} s, log {os.path.relpath(log, ROOT)}", flush=True)
    if r.returncode:
        tail = open(log, errors="replace").read().splitlines()[-15:]
        die(f"{cmd[0]} returned {r.returncode}; last lines of the log:\n    " + "\n    ".join(tail))


def tool(name):
    p = shutil.which(name)
    if not p:
        die(f"'{name}' not found on PATH (see the header of this script)")
    return p


def prjxray_db():
    if os.environ.get("PRJXRAY_DB"):
        return os.environ["PRJXRAY_DB"]
    npr = os.path.realpath(tool("nextpnr-xilinx"))
    for up in (os.path.dirname(os.path.dirname(npr)), os.path.dirname(os.path.dirname(os.path.dirname(npr)))):
        d = os.path.join(up, "share", "nextpnr", "external", "prjxray-db")
        if os.path.isdir(d):
            return d
    die("prjxray database not found next to nextpnr-xilinx; set PRJXRAY_DB to <openxc7>/share/nextpnr/external/prjxray-db")


def main():
    args = [a.lower() if not a.lower().startswith("gen:") else a for a in sys.argv[1:]]
    fam, main25, bram, sweep, prog, phase, extra, seed, baud = 192, False, False, False, False, None, [], None, 12
    defines, pnr_extra, half, synth_extra = [], [], -1, []
    merge = True
    bram18 = False
    cas = None
    main75 = diag = False
    exact = False
    for a in args:
        if a in ("any", "192"): fam = 192
        elif a in ("44", "48"): fam = int(a)
        elif a == "25": main25 = True
        elif a == "main75": main75 = True       # 75 MHz main clock
        elif a == "diag": diag = True           # detailed timing report + router congestion heatmap (edge_a7/timing_report.py)
        elif a == "bram": bram = True
        elif a == "exact": exact = True         # exact I2S clock division + MCLK for an MCLK-clocked DAC (Pmod I2S2); name _exact
        elif a == "sweep": sweep = True
        elif a == "bramtest": sweep = "bram"
        elif a.startswith("bramsweep:"):
            sweep = "bsw" + a.split(":")[1]
            half = int(a.split(":")[2]) if a.count(":") == 2 else -1    # bramsweep:1:0 / 1:1 = mode 1, lower / upper RAMB18 halves
        elif a == "soak": sweep = "soak"
        elif a.startswith("baud:") or a.startswith("baud="):
            baud = int(a[5:])
            if baud not in (3, 6, 8, 12): die("baud must be 3, 6, 8 or 12 (Mbaud)")
        elif a == "prog": prog = True
        elif a.startswith("def:"): defines.append(a[4:].upper())
        elif a.startswith("pnr:"): pnr_extra.append(a[4:])
        elif a == "nomerge": merge = False
        elif a == "bram18": bram18 = True    # block RAM as RAMB18 only (nextpnr-xilinx times RAMB18 outputs, not RAMB36); name _b18
        elif a.startswith("cas:"): cas = int(a[4:])       # SDRAM read capture (CAS_WAIT_TOTAL) for the player / the sweep; name _cN
        elif a.startswith("synth:"): synth_extra.append(a[6:])    # extra synth_xilinx option, e.g. synth:-abc9 or synth:-retime
        elif a.startswith("phase:") or a.startswith("phase="): phase = a[6:]
        elif a.startswith("seed:") or a.startswith("seed="): seed = a[5:]
        elif a.lower().startswith("gen:"):
            k, _, v = a[4:].replace("=", ":").partition(":")
            extra.append((k, v))
        else:
            die(f"unknown argument '{a}' (see the header of this script)")
    # SDRAM defaults measured with the sweep on the Edge board (sdram_sweep_top.v):
    #   37.5 MHz: phase 157.5 (centre of the 3.75 .. 19.6 ns window), read capture CAS_WAIT_TOTAL 2.
    #   75 MHz: capture 3 (capture 2 left only a 2.7 ns window); window 7.3 ns .. 0.4 ns into the next period, centre
    #   about 284 deg. 292.5 deg (10.83 ns, about 3 ns margin each side) is used instead of the centre because openXC7 leaves
    #   the MMCM power register (DRP 0x28) clear, and then only static phases on a PHASE_MUX of 0 or 4 (multiples of 4 x 1/8 VCO =
    #   0.833 ns) give a working clock. With a toolchain that sets POWER_REG, the centre could be used.
    if phase is None: phase = "292.5" if main75 else "157.5"
    if cas is None and main75 and not sweep: cas = 3
    for t in ("yosys", "nextpnr-xilinx", "fasm2frames", "xc7frames2bit"):
        tool(t)
    os.makedirs(OUT, exist_ok=True)

    if sweep == "soak":
        top, name, files, params = "uart_soak_top", "soak_oss", ["common/rtl/uart.v", "common/rtl/async_fifo.v", "common/rtl/uart_cdc_bridge.v", "edge_a7/btn_polarity.v",
                                                                "edge_a7/clocks_a7.v", "edge_a7/uart_soak_top.v"], extra
    elif isinstance(sweep, str) and sweep.startswith("bsw"):
        top, name, files, params = "bram_sweep_top", f"bramsweep{sweep[3:]}{'' if half < 0 else 'y%d' % half}_oss", ["common/rtl/uart.v", "edge_a7/btn_polarity.v", "edge_a7/bram_sweep_top.v"], [("MODE", sweep[3:])] + ([("HALF", str(half))] if half >= 0 else []) + extra
    elif sweep == "bram":
        top, name, files, params = "bram_test_top", "bramtest_oss", ["common/rtl/uart.v", "edge_a7/btn_polarity.v", "edge_a7/bram_test_top.v"], extra
    elif sweep:
        top, name, files, params = "sdram_sweep_top", "sweep_oss" + ("_75" if main75 else "") + (f"_c{cas}" if cas else ""), COMMON + ["edge_a7/sdram_sweep_top.v"], extra + ([("MAIN75", "1")] if main75 else []) + ([("CAS_WAIT", str(cas))] if cas else [])
    else:
        top = "edge_a7_top"
        name = f"m5_oss_{fam}{'_25' if main25 else ''}{'_75x' if main75 else ''}{'_bram' if bram else ''}{'' if baud == 12 else f'_{baud}M'}"
        name += "".join("_" + d.lower() for d in defines) + ("_syn" if synth_extra else "") + ("" if merge else "_nomerge") + (f"_c{cas}" if cas and cas != (3 if main75 else 2) else "") + ("_b18" if bram18 else "") + ("_exact" if exact else "")
        files = COMMON + PLAYER + CORE + (CORE_OLD if "OLD_DECORR" in defines else [])
        params = [("FAMILY", str(fam)), ("MAIN37", "0" if main25 else ("2" if main75 else "1")), ("SD_FIFO", "0" if bram else "1"),
                  ("NS_LOG2", "2" if bram else "5"), ("UART_BAUD", str(baud * 1000000))] + ([("SD_CAS", str(cas))] if cas else []) + ([("I2S_EXACT", "1")] if exact else []) + extra
        float(phase)    # a number, checked here
    if top == "edge_a7_top" and not pnr_extra:
        # the player does not route with the default placement on nextpnr-xilinx (overuse stalls at ~550-1200);
        # congestion-driven spreading converged in one run (46 min). Any pnr: argument replaces these.
        pnr_extra = ["--placer-heap-congestion-spread", "--placer-heap-beta=0.75"]
    p = lambda n: os.path.join(OUT, name + n)
    if diag or main75:
        os.makedirs(p("_heat"), exist_ok=True)
        pnr_extra = pnr_extra + ["--detailed-timing-report", "--router2-heatmap", os.path.join(p("_heat"), "heat")]
    print(f"=== {top} on {PART}: {' '.join(k + '=' + v for k, v in params)}{'' if sweep else ' SD_PHASE=' + phase} -> {os.path.relpath(p('.bit'), ROOT)}")

    # constraints: the Vivado XDC converted to the subset nextpnr-xilinx reads
    xdc = os.path.join(OUT, "edge_a7_oss.xdc")
    subprocess.run([sys.executable, os.path.join(HERE, "xdc_to_oss.py"), os.path.join(HERE, "edge_a7.xdc"), xdc], check=True,
                   cwd=ROOT, stdout=subprocess.DEVNULL)

    # synthesis (-flatten: the SDRAM tristate driver sits inside sdram_ctrl and must reach the top-level IOBUF).
    # The memory step is synth_xilinx's own for xc7 minus -D HAS_CASCADE (see the header).
    chp = "".join(f" -set {k} {v}" for k, v in params)
    sx = f"synth_xilinx -arch xc7 -flatten -top {top}" + "".join(" " + o for o in synth_extra)
    defs = "" if sweep else f"-DEDGE_SD_PHASE={phase} -DRST_BUFG "     # real-valued: chparam cannot set it; RST_BUFG: decoder core reset on a BUFG
    defs += "".join(f"-D{d} " for d in defines)
    ys = "read_verilog " + defs + " ".join(files) + "; " + (f"chparam{chp} {top}; " if chp else "") + \
         f"{sx} -run :map_memory; " \
         "memory_libmap -logic-cost-rom 0.015625 -lib +/xilinx/lutrams_xc5v.txt " \
         + ("-lib " + os.path.join(HERE, "brams_xc7_r18.txt").replace("\\", "/") + " " if bram18 else "-lib +/xilinx/brams_xc4v.txt ") \
         + "-D HAS_SIZE_36 -D HAS_MIXWIDTH_SDP -no-auto-huge; " \
         "techmap -map +/xilinx/lutrams_xc5v_map.v; " \
         "techmap -map +/xilinx/brams_xc6v_map.v; " \
         f"{sx} -run map_ffram:; simplemap t:$buf; " + \
         ("opt_merge -share_all t:* t:MUXF7 t:MUXF8 %u %ci2:+[I0,I1,O] t:CARRY4 %ci2:+[S,DI,O] %u %d; opt_clean; " if merge else "") + f"write_json {p('.json')}"
    run([tool("yosys"), "-q", "-l", p("_yosys.log"), "-p", ys], p("_yosys.out"))

    # Post-synthesis opt_merge -share_all: synth_xilinx leaves many identical LUTs (one copy per flip-flop of the same
    # enable / reset function), and every copy is a separate control set to nextpnr: 7842 sets, and the heap legaliser could not fit the
    # flip-flops with the streaming decorrelation logic. Merging them gives 852 sets and 7k fewer LUTs. LUTs that feed MUXF7 /
    # MUXF8 data inputs or a CARRY4 must stay private to their slice, so those (and the muxes and carries) are left out of the merge.
    # BRAM sweep mode 1 by halves: pin instance i to the i-th RAMB36 tile's lower (Y even) or upper (Y odd) RAMB18
    if half >= 0:
        tg = json.load(open(os.path.join(prjxray_db(), "artix7", "xc7a100t", "tilegrid.json")))
        r36 = sorted((int(m.group(1)), int(m.group(2))) for v in tg.values() for st in v.get("sites", {})
                     for m in [__import__("re").match(r"RAMB36_X(\d+)Y(\d+)$", st)] if m)
        xdc_h = p("_loc.xdc")
        shutil.copyfile(xdc, xdc_h)
        with open(xdc_h, "a") as f:
            for i, (x, y) in enumerate(r36):
                f.write(f"set_property LOC RAMB18_X{x}Y{2 * y + half} [get_cells {{u_r[{i}].genblk1.m.ram}}]\n")
        xdc = xdc_h
        print(f"  {len(r36)} RAMB18 instances pinned to the {'lower' if half == 0 else 'upper'} halves ({os.path.relpath(xdc_h, ROOT)})")

    # place and route
    # The heap placer sometimes fails to legalise one flip-flop ("Unable to find legal placement"); that is luck, not a design
    # problem, so retry with the next seeds (at most 4 runs).
    seeds = [seed] if seed else [None]
    seeds += [str(int(seed or 1) + k) for k in range(1, 4)]
    for i, sd in enumerate(seeds):
        cmd = [tool("nextpnr-xilinx"), "--device", PART, "-o", "xdc=" + xdc, "-o", "fasm=" + p(".fasm"), "--json", p(".json"),
               "--report", p("_report.json"), "--write", p("_routed.json"), "--placer-heap-cell-placement-timeout", "40000"] + (["--seed", sd] if sd else []) + pnr_extra
        t0 = time.time()
        print(f"  $ nextpnr-xilinx{' --seed ' + sd if sd else ''} ...", flush=True)
        with open(p("_pnr.log"), "w") as f:
            r = subprocess.run(cmd, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT)
        print(f"    {time.time() - t0:.0f} s, log {os.path.relpath(p('_pnr.log'), ROOT)}", flush=True)
        if r.returncode == 0:
            break
        txt = open(p("_pnr.log"), errors="replace").read()
        if "Unable to find legal placement" in txt and i + 1 < len(seeds):
            print("    placement legalisation failed (placer luck); retrying with another seed", flush=True)
            continue
        die(f"nextpnr-xilinx returned {r.returncode}; last lines of the log:\n    " + "\n    ".join(txt.splitlines()[-15:]))
    log = open(p("_pnr.log"), errors="replace").read().splitlines()
    # nextpnr prints the table after placement and again after routing: keep the last line per clock (post-route)
    last = {}
    for l in log:
        if "Max frequency for clock" in l:
            last[l.split("'")[1]] = " ".join(l.replace("Info: ", "").split())
    print("  timing (post-route):")
    for l in last.values():
        print("    " + l)
    if any("FAIL" in l for l in last.values()):
        die("timing failed (see " + os.path.relpath(p("_pnr.log"), ROOT) + ")")
    # nets carried through an unplaced BUFGCTRL read as constants on the board (old nextpnr-xilinx; see the header)
    r = subprocess.run([sys.executable, os.path.join(HERE, "check_bufg_passthrough.py"), p("_routed.json")], cwd=ROOT,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    print("  " + r.stdout.strip().replace("\n", "\n  "))
    if r.returncode:
        die("the router used unplaced BUFGCTRLs as routing; this nextpnr-xilinx is too old (use the 2026-10-11 openXC7 release)")
    util = [l.replace("Info: ", "").strip() for l in log if any(k in l for k in ("SLICE_LUTX:", "SLICE_FFX:", "RAMB36E1:", "RAMB18E1:", "DSP48E1:", "MMCME2_ADV:"))]
    print("  utilisation: " + "; ".join(" ".join(u.split()) for u in util))

    # bitstream. (nextpnr leaves READ_WIDTH_A_18 out for a RAMB18_Y0 in SDP x36; the board does not need it: BRAM sweep mode 1
    # passed on all 135 lower-half sites with and without it.)
    db = os.path.join(prjxray_db(), "artix7")
    with open(p(".frames"), "w") as f:
        r = subprocess.run([tool("fasm2frames"), "--part", PART, "--db-root", db, p(".fasm")], cwd=ROOT, stdout=f, stderr=subprocess.PIPE, text=True)
    if r.returncode:
        die("fasm2frames: " + r.stderr[-2000:])
    run([tool("xc7frames2bit"), "--part_file", os.path.join(db, PART, "part.yaml"), "--part_name", PART,
         "--frm_file", p(".frames"), "--output_file", p(".bit")], p("_bit.log"))
    print(f"=== built {os.path.relpath(p('.bit'), ROOT)}")

    if prog:
        run([tool("openFPGALoader"), "-c", "ft2232", p(".bit")], p("_prog.log"))
        print("=== loaded into the FPGA (volatile)")


if __name__ == "__main__":
    main()
