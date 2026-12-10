#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""The microSD card reader (DATA_REF / SECTOR_READ, common/rtl/sd_ref.v; the Tang standalone player) at the pins:
edge_a7_top built with SD_REF_SIM (m5_core REF = 1) and a card model (common/sim/sd_card_model.v) in edge_a7_top_tb.v.

For each case: the checking generator (wv_stream_gen --play) writes the expected output (out.hex, blk.hex) for the whole file;
common/tools/ref_check.c builds the stream twice with the device's builder (wvs.c), normally and with references into a disk
image where the file lies in fragments, checks the two carry the same bytes, and writes the image and the reference stream
(with SECTOR_READ frames inserted). The normal stream must equal the generator's byte for byte (so its expected output is the
reference stream's too). The testbench then plays the reference stream: the FPGA copies the bitstream bytes from the card
model into its buffers itself, and the usual checks apply (I2S pins, consumer CRC, BLOCK_DONE records, buffer CRCs against the
bytes the references name), plus the SECTOR frames (their bytes against the image).
  python common/sim/sim_ref_tests.py [--jobs N] [case ...]        (from the repository root; needs cc, iverilog, vvp)"""
import argparse, os, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OUT = os.path.join(ROOT, "p_ref")
C = "common/c"
GEN = [f"{C}/{n}" for n in ("wv_stream_gen.c", "dsd_ref.c", "unpack_cap.c", "wputils_cap.c", "bits.c", "metadata.c", "words.c", "float.c")]
REFCHK = ["common/tools/ref_check.c", f"{C}/wvs.c"] + [f"{C}/{n}" for n in ("unpack_cap.c", "wputils_cap.c", "bits.c", "metadata.c", "words.c", "float.c", "cap_none.c")]
RTL = ["edge_a7/edge_a7_top_tb.v", "edge_a7/edge_a7_top.v", "edge_a7/clocks_a7.v", "edge_a7/btn_polarity.v", "edge_a7/sim_prims_a7.v",
       "common/rtl/m5_core.v", "common/rtl/m5_play.v", "common/rtl/audio_sink5.v", "common/rtl/audio_jack.v", "common/rtl/audio_ring.v", "common/rtl/crc32_frame.v", "common/rtl/i2s_tx_ce.v",
       "common/rtl/stream_decoder.v", "common/rtl/dsd/stream_dsd.v", "common/rtl/dsd/dsd_core.v", "common/rtl/dsd/dsd_hfilt.v", "common/rtl/dsd/dsd_pcm.v", "common/rtl/dsd/dsd_pcm_rom.v", "common/rtl/dsd/dsd_sink.v", "common/rtl/stream_frame_rx.v", "common/rtl/stream_byte_fifo3.v", "common/rtl/stream_byte_fifo_sd.v", "common/rtl/sdram_ctrl.v", "common/rtl/sdram_byte_port.v", "common/sim/sdram_model.v",
       "common/rtl/stream_desc_q.v", "common/rtl/cfg_queue.v", "common/rtl/stream_status_tx.v", "common/rtl/stream_sample_fifo.v", "common/rtl/stream_samples_tx.v", "common/rtl/stream_bd_tx.v",
       "common/rtl/uart.v", "common/rtl/async_fifo.v", "common/rtl/uart_cdc_bridge.v",
       "common/rtl/sd_ref.v", "common/rtl/sd_spi.v", "common/sim/sd_card_model.v"]
# name, file, options (both tools), play window (file units: frames, DSD bytes per channel) and file units per second (the
# simulation plays only that much: real-time audio is slow to simulate; the blocks are still read whole), ref_check layout
# options, extra plusargs
CASES = [
    ("r_mono",  "testfiles/pcm/mono16.wv",        "",             2000,  44100,  "--frag 7 --gap 3 --sread",  ""),
    ("r_fst",   "testfiles/pcm/fstereo16.wv",     "",             2000,  44100,  "--frag 2 --gap 1",          ""),
    ("r_hyb",   "testfiles/pcm/hyb__b128.wv",     "",             2000,  44100,  "--frag 7 --gap 3 --sread",  ""),
    ("r_wvc",   "testfiles/pcm/hyb__b160__c.wv",  "--wvc",        2000,  44100,  "--frag 32 --gap 2 --sread", ""),
    ("r_d64",   "testfiles/dsd64_tones_h.wv",     "",             20000, 352800, "--frag 7 --gap 3",          ""),
    ("r_d64n",  "testfiles/dsd64_tones_h.wv",     "--dsd-native", 20000, 352800, "--frag 9 --gap 1",          ""),
    ("r_fail",  "testfiles/pcm/mono16.wv",        "",             2000,  44100,  "--frag 7 --gap 3 --sread",  "+sd_fail=4"),
]

def run(cmd):
    r = subprocess.run(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    return r.returncode, r.stdout

def build(exe, srcs, defs=()):
    path = os.path.join(ROOT, "build_gen", exe)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    rc, out = run(["cc", "-O2", "-I" + C] + list(defs) + ["-o", path] + srcs + ["-lm"])
    if rc: print(out); sys.exit(f"{exe}: build failed")
    return path

def one(case):
    name, wv, opts, end, units, layout, extra = case
    pre = os.path.join(OUT, name)
    rc, out = run([GENEXE, wv, pre, "--chunk", "512", "--play", "--end-frame", str(end)] + opts.split())
    if rc or "ERROR" in out: return f"{name}: GENERATOR FAILED\n{out[-800:]}"
    info = dict(l.strip().split("=") for l in open(pre + ".info") if "=" in l)
    rc, out = run([REFEXE, wv, "--out", pre, "--len-s", repr(end / units)] + opts.split() + layout.split())
    open(pre + ".ref.log", "w").write(out)
    if rc: return f"{name}: ref_check FAILED\n{out}"
    kv = dict(t.split("=") for t in out.split() if "=" in t and t.split("=")[0] in ("reflen", "normlen", "sectors"))
    if open(pre + ".stream.hex").read() != open(pre + ".norm.stream.hex").read():
        return f"{name}: FAIL: the device builder's normal stream differs from the generator's"
    shutil.copy(pre + ".ref.stream.hex", pre + ".stream.hex")       # the testbench plays PREFIX.stream.hex
    args = ["vvp", "-n", VVP, "+pre=" + pre, f"+len={kv['reflen']}", f"+nout={info['nout']}", f"+nblk={info['nblk']}",
            f"+bits={info['bits']}", f"+wpf={info['wpf']}", f"+frames={info['frames']}", "+norm=" + pre + ".norm.stream.hex",
            f"+normlen={kv['normlen']}", "+disk=" + pre + ".disk.hex", f"+exp_sectors={kv['sectors']}"] + \
           (["+native=1", "+rate=" + info["rate"]] if info.get("native") == "1" else []) + extra.split()
    _, out = run(args)
    open(pre + ".refsim.log", "w").write(out)
    summary = out.splitlines()[0] if out else ""
    rl = [l.strip() for l in out.splitlines() if "card reader:" in l or "consumer:" in l]
    if "ALL M5 CHECKS PASSED" not in out:
        bad = [l for l in out.splitlines() if "ERROR" in l][:4]
        return f"{name}: FAIL  (see p_ref/{name}.refsim.log)\n    " + "\n    ".join(bad)
    return f"{name}: PASS  ({out.count('SECTOR frame')} SECTOR frames)\n    " + "\n    ".join(rl)

ap = argparse.ArgumentParser(); ap.add_argument("cases", nargs="*"); ap.add_argument("--jobs", type=int, default=3)
a = ap.parse_args()
for t in ("cc", "iverilog", "vvp"):
    if not shutil.which(t): sys.exit(f"'{t}' not found on PATH")
os.makedirs(OUT, exist_ok=True)
GENEXE = build("wv_stream_gen_ref", GEN, ["-DWVGEN_MAIN"])
REFEXE = build("ref_check", REFCHK)
VVP = os.path.join(ROOT, "build_gen", "a7_tb_ref.vvp")
rc, out = run(["iverilog", "-g2005", "-Wno-timescale", "-DRST_BUFG", "-DSD_REF_SIM", "-s", "edge_a7_top_tb", "-o", VVP,
               "-Pedge_a7_top_tb.FAMILY=192", "-Pedge_a7_top_tb.MAIN37=1"] + RTL +
              sorted(os.path.join("common/rtl/core", f) for f in os.listdir(os.path.join(ROOT, "common/rtl/core")) if f.endswith(".v")))
if rc: print(out); sys.exit("iverilog build failed")
sel = [c for c in CASES if not a.cases or c[0] in a.cases]
fails = 0
with ThreadPoolExecutor(a.jobs) as ex:
    for line in ex.map(one, sel):
        print(line, flush=True)
        fails += ": PASS" not in line
print(f"{fails} case(s) failing" if fails else "ALL PASS")
sys.exit(1 if fails else 0)
