#!/usr/bin/env python3
# SPDX-License-Identifier: CERN-OHL-S-2.0
"""Game Bub WavPack player core: the PLAY cases of common/sim/cases.py through gamebub/fpga/rtl/gbwv_core.v (gbwv_tb.v: host-bus
link, DAC rate handshake, I2S to the DAC, SDRAM calibration). Rates the Game Bub's two audio clocks cannot make exactly, and the
native-DSD cases (the DAC has no DSD input), are skipped. The consumer CRC must equal the ULX3S simulation's (p/<case>.m5sim.log).
  python gamebub/fpga/sim/sim_gbwv.py [--t DIR] [--jobs N] [--fast] [--bram] [case ...]   (from the repository root)"""
import argparse, glob, os, re, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.join(ROOT, "common", "sim"))
from cases import CASES as _C0, DSD_CASES as _D, RETRY_CASES as _R, DSD256_CASES as _D256, COVER_CASES as _CV, FUZZ_CASES as _FZ, WVC_CASES as _W
_C = _C0 + _D + _R + _D256 + _CV + _FZ + _W
RTL = ["gamebub/fpga/sim/gbwv_tb.v", "gamebub/fpga/sim/sim_prims_gb.v", "gamebub/fpga/rtl/gbwv_core.v", "gamebub/fpga/rtl/gbwv_video.v", "gamebub/fpga/rtl/gbwv_fifo.v",
       "gamebub/fpga/rtl/gbwv_sdcal.v",
       "common/rtl/m5_core.v", "common/rtl/m5_play.v", "common/rtl/audio_sink5.v", "common/rtl/audio_jack.v", "common/rtl/audio_ring.v", "common/rtl/crc32_frame.v", "common/rtl/i2s_tx_ce.v",
       "common/rtl/stream_decoder.v", "common/rtl/dsd/stream_dsd.v", "common/rtl/dsd/dsd_core.v", "common/rtl/dsd/dsd_hfilt.v", "common/rtl/dsd/dsd_pcm.v", "common/rtl/dsd/dsd_pcm_rom.v", "common/rtl/dsd/dsd_sink.v", "common/rtl/stream_frame_rx.v", "common/rtl/stream_byte_fifo3.v", "common/rtl/stream_byte_fifo_sd.v", "common/rtl/sdram_ctrl.v", "common/rtl/sdram_byte_port.v", "common/sim/sdram_model.v",
       "common/rtl/stream_desc_q.v", "common/rtl/cfg_queue.v", "common/rtl/stream_status_tx.v", "common/rtl/stream_sample_fifo.v", "common/rtl/stream_samples_tx.v", "common/rtl/stream_bd_tx.v",
       "common/rtl/async_fifo.v"]
# the DUAL table of m5_play.v: exact rates of 45.1584 / 49.152 MHz / (256 x N)
RATES = {176400, 88200, 44100, 22050, 11025, 192000, 96000, 64000, 48000, 32000, 24000, 16000, 12000, 8000, 6000}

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
    if info.get("native") == "1":
        return f"{name}: SKIPPED (native DSD: the Game Bub's DAC has no DSD input)"
    if int(info["rate"]) not in RATES:
        return f"{name}: SKIPPED (rate {info['rate']} is not an exact rate of the two audio clocks)"
    pre = os.path.join(a.t, name).replace("\\", "/")
    args = ["vvp", "-n", VVP, "+pre=" + pre, f"+len={info['len']}", f"+nout={info['nout']}", f"+nblk={info['nblk']}",
            f"+bits={info['bits']}", f"+wpf={info['wpf']}", f"+frames={info['frames']}", f"+rate={info['rate']}"] + (["+fast"] if a.fast else [])
    _, out = run(args)
    open(os.path.join(a.t, name + ".gbsim.log"), "w").write(out)
    if "ALL M5 CHECKS PASSED" not in out:
        bad = [l for l in out.splitlines() if "ERROR" in l][:3]
        return f"{name}: FAIL  (see {name}.gbsim.log)\n    " + "\n    ".join(bad)
    ref = os.path.join(a.t, name + ".m5sim.log")
    same = ""
    if os.path.exists(ref) and crc_of(open(ref).read()):
        same = "  = ULX3S CRC" if crc_of(open(ref).read()) == crc_of(out) else "  CRC DIFFERS FROM ULX3S"
    i2s = [l.strip() for l in out.splitlines() if l.strip().startswith("I2S:") or l.strip().startswith("MCLK:")]
    cal = [l.strip() for l in out.splitlines() if "SDRAM calibration" in l]
    r = [l.strip() for l in out.splitlines() if "consumer:" in l]
    return f"{name}: PASS{same}  {r[-1] if r else ''}  | {' / '.join(i2s[-2:])} | {cal[0] if cal else ''}"

ap = argparse.ArgumentParser()
ap.add_argument("cases", nargs="*"); ap.add_argument("--t", default=os.path.join(ROOT, "p"))
ap.add_argument("--jobs", type=int, default=2); ap.add_argument("--fast", action="store_true", help="host link as fast as the bus goes")
ap.add_argument("--bram", action="store_true", help="SD_FIFO=0 (block RAM buffers, no SDRAM)")
a = ap.parse_args()
for t in ("iverilog", "vvp"):
    if not shutil.which(t): sys.exit(f"'{t}' not found on PATH (OSS CAD Suite shell)")
VVP = f"gb_tb{'_bram' if a.bram else ''}.vvp"
rc, out = run(["iverilog", "-g2005", "-Wno-timescale", "-DRST_BUFG", "-s", "gbwv_tb", "-o", VVP]
              + (["-Pgbwv_tb.SD_FIFO=0", "-Pgbwv_tb.NS_LOG2=2"] if a.bram else [])
              + RTL + sorted(glob.glob(os.path.join(ROOT, "common/rtl/core", "*.v"))))
if rc: print(out); sys.exit("iverilog build failed")
sel = [c[0] for c in _C if not a.cases or c[0] in a.cases]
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
