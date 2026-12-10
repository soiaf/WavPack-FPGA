#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Edge Artix-7 pin-level PLAY simulation: every case of sim_m5_tests.py through edge_a7_top.v (MMCM models, ODDR, 1-bit jack,
active-low buttons). One bitstream plays every rate (FAMILY 192, as the default board build). Checks are those of ulx3s/m5_top_tb.v,
plus: the consumer CRC must equal the ULX3S simulation's (p/<case>.m5sim.log, written by sim_m5_tests.py) when that log exists.
  python edge_a7/sim_edge_tests.py [--t DIR] [--jobs N] [--family 192|44|48] [--bram] [--main25 | --main75] [--define X] [--ddr] [case ...]   (from the repository root)"""
import argparse, glob, os, re, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "common", "sim"))
from cases import CASES as _C0, DSD_CASES as _D, RETRY_CASES as _R, DSD256_CASES as _D256, COVER_CASES as _CV, FUZZ_CASES as _FZ, WVC_CASES as _W
_C = _C0 + _D + _R + _D256 + _CV + _FZ + _W
RTL = ["edge_a7/edge_a7_top_tb.v", "edge_a7/edge_a7_top.v", "edge_a7/clocks_a7.v", "edge_a7/btn_polarity.v", "edge_a7/sim_prims_a7.v",
       "common/rtl/m5_core.v", "common/rtl/m5_play.v", "common/rtl/audio_sink5.v", "common/rtl/audio_jack.v", "common/rtl/audio_ring.v", "common/rtl/crc32_frame.v", "common/rtl/i2s_tx_ce.v",
       "common/rtl/stream_decoder.v", "common/rtl/dsd/stream_dsd.v", "common/rtl/dsd/dsd_core.v", "common/rtl/dsd/dsd_hfilt.v", "common/rtl/dsd/dsd_pcm.v", "common/rtl/dsd/dsd_pcm_rom.v", "common/rtl/dsd/dsd_sink.v", "common/rtl/stream_frame_rx.v", "common/rtl/stream_byte_fifo3.v", "common/rtl/stream_byte_fifo_sd.v", "common/rtl/sdram_ctrl.v", "common/rtl/sdram_byte_port.v", "common/sim/sdram_model.v",
       "common/rtl/stream_desc_q.v", "common/rtl/cfg_queue.v", "common/rtl/stream_status_tx.v", "common/rtl/stream_sample_fifo.v", "common/rtl/stream_samples_tx.v", "common/rtl/stream_bd_tx.v",
       "common/rtl/uart.v", "common/rtl/async_fifo.v", "common/rtl/uart_cdc_bridge.v"]

def run(cmd):
    r = subprocess.run(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    return r.returncode, r.stdout

def crc_of(text):
    m = [l for l in text.splitlines() if "consumer:" in l]
    return re.search(r"crc=([0-9a-f]+)", m[-1]).group(1) if m else None

def one(name):
    infof = os.path.join(a.t, name + ".info")
    if not os.path.exists(infof):
        return f"{name}: NOT GENERATED (run gen_m5_cases.py first)"
    info = dict(l.strip().split("=") for l in open(infof) if "=" in l)
    if info.get("native") != "1" and int(info["rate"]) > {192: 192000, 44: 88200, 48: 48000}[a.family] or (a.family == 44 and int(info["rate"]) % 11025) \
            or (a.family == 48 and int(info["rate"]) not in (8000, 12000, 16000, 24000, 48000)):
        return f"{name}: SKIPPED (rate {info['rate']} not in family {a.family})"
    pre = os.path.join(a.t, name).replace("\\", "/")
    args = ["vvp", "-n", VVP, "+pre=" + pre, f"+len={info['len']}", f"+nout={info['nout']}", f"+nblk={info['nblk']}",
            f"+bits={info['bits']}", f"+wpf={info['wpf']}", f"+frames={info['frames']}"] + (["+voltest=1"] if name == "st16" else []) + (["+native=1", "+rate=" + info["rate"]] if info.get("native") == "1" else []) + (["+pcm=1"] if "gapless" in info else [])
    _, out = run(args)
    open(os.path.join(a.t, name + ".a7sim.log"), "w").write(out)
    if "ALL M5 CHECKS PASSED" not in out:
        bad = [l for l in out.splitlines() if "ERROR" in l][:3]
        return f"{name}: FAIL  (see {name}.a7sim.log)\n    " + "\n    ".join(bad)
    ref = os.path.join(a.t, name + ".m5sim.log")
    same = ""
    if os.path.exists(ref) and crc_of(open(ref).read()):
        same = "  = ULX3S CRC" if crc_of(open(ref).read()) == crc_of(out) else "  CRC DIFFERS FROM ULX3S"
    i2s = [l.strip() for l in out.splitlines() if l.strip().startswith("I2S:") or l.strip().startswith("MCLK:")]
    r = [l.strip() for l in out.splitlines() if "consumer:" in l]
    return f"{name}: PASS{same}  {r[-1] if r else ''}  | {' / '.join(i2s[-2:])}"

ap = argparse.ArgumentParser()
ap.add_argument("cases", nargs="*"); ap.add_argument("--t", default=os.path.join(ROOT, "p"))
ap.add_argument("--jobs", type=int, default=2); ap.add_argument("--family", type=int, default=192, choices=(192, 44, 48))
ap.add_argument("--main25", action="store_true"); ap.add_argument("--main75", action="store_true"); ap.add_argument("--bram", action="store_true"); ap.add_argument("--exact", action="store_true", help="I2S_EXACT=1 (MCLK-clocked DAC)")
ap.add_argument("--baud", type=int, default=12000000, help="PC link rate (3000000, 6000000, 8000000, 12000000)")
ap.add_argument("--ppm", type=int, default=0, help="simulated PC baud error in ppm, e.g. 20000 = +2 %%")
ap.add_argument("--ddr", action="store_true", help="the stream buffers through ddr_phys_bridge + ddr3_ui_model (the Tang's DDR3 buffer) instead of sdram_ctrl")
ap.add_argument("--define", action="append", default=[], help="extra Verilog define, e.g. PIPE (the decorrelation term pipeline)")
a = ap.parse_args()
for t in ("iverilog", "vvp"):
    if not shutil.which(t): sys.exit(f"'{t}' not found on PATH (OSS CAD Suite shell)")
VVP = f"a7_tb_{a.family}{'_25' if a.main25 else ''}{'_75' if a.main75 else ''}{'_bram' if a.bram else ''}{'_exact' if a.exact else ''}_{a.baud // 1000}k{a.ppm:+d}{''.join('_' + d for d in a.define)}{'_ddr' if a.ddr else ''}.vvp"
if a.ddr:   # sdram_ctrl replaced by the DDR3 bridge and the DDR user-interface model (common/sim/sdram_ctrl_ddr_sim.v)
    RTL = [f for f in RTL if f != "common/rtl/sdram_ctrl.v"] + ["common/sim/sdram_ctrl_ddr_sim.v", "common/rtl/ddr_phys_bridge.v", "common/sim/ddr3_ui_model.v"]
rc, out = run(["iverilog", "-g2005", "-Wno-timescale", "-DRST_BUFG"] + (["-DDDR_SIM"] if a.ddr else []) + ["-D" + d for d in a.define] + ["-s", "edge_a7_top_tb", "-o", VVP, f"-Pedge_a7_top_tb.FAMILY={a.family}",
               f"-Pedge_a7_top_tb.MAIN37={0 if a.main25 else 2 if a.main75 else 1}", f"-Pedge_a7_top_tb.UART_BAUD={a.baud}", f"-Pedge_a7_top_tb.BAUD_PPM={a.ppm}", f"-Pedge_a7_top_tb.I2S_EXACT={1 if a.exact else 0}"] + (["-Pedge_a7_top_tb.SD_FIFO=0", "-Pedge_a7_top_tb.NS_LOG2=2"] if a.bram else [])
              + RTL + sorted(glob.glob(os.path.join(ROOT, "common/rtl/core", "*.v")))
              + (sorted(glob.glob(os.path.join(ROOT, "common/rtl/core_old", "*.v"))) if "OLD_DECORR" in a.define else []))
if rc: print(out); sys.exit("iverilog build failed")
sel = [c[0] for c in _C if not a.cases or c[0] in a.cases]
# cases named on the command line that are not in common/sim/cases.py (gapless chains from mk_gapless.py, s12k, ...) run if generated
sel += [c for c in a.cases if c not in sel and os.path.exists(os.path.join(a.t, c + ".info"))]
missing = [c for c in a.cases if c not in sel]
if missing: sys.exit(f"unknown / not generated case(s): {' '.join(missing)}")
fails = notgen = 0
with ThreadPoolExecutor(a.jobs) as ex:
    for line in ex.map(one, sel):
        print(line, flush=True)
        if "NOT GENERATED" in line: notgen += 1                 # a case that did not run is not a pass
        else: fails += not (": PASS" in line or "SKIPPED" in line) or "DIFFERS" in line
if fails or notgen:
    print(", ".join(([f"{fails} case(s) failing"] if fails else []) + ([f"{notgen} case(s) not generated (gen_m5_cases.py)"] if notgen else [])))
else:
    print("ALL PASS")
sys.exit(1 if fails or notgen else 0)
