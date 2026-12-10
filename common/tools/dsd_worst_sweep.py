#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""dsd_worst_sweep.py [--mult 256] [--bytes 12000] -- the DSD decoder's cost on the hardest material WavPack writes.

Encodes synthetic stereo DSD (sigma-delta noise at 0.3 to 0.7 of full scale, random bits, loud and high-frequency tones, idle)
with WavPack 5.9.0 at -f / default / -h / -hh and block sizes 300 to 4096 bytes per channel (plus the default), then prices
every file with the hardware model (dsd_hwcheck --clock 75: clocks per output byte, setup included, per mode). Prints one line
per file and the worst ones. Multiply the model's fast / high figures by 1.06 / 1.09 for the RTL; the budget is 26.6 clocks per
output byte for DSD256 stereo at 75 MHz (DSD128 at 37.5 MHz). Pin-level confirmation: wv_stream_gen5 FILE p/NAME --first 0
--play, then verify.run_case('e', NAME) and read "work_clks" in build_cov/cov_e_NAME.log (clocks per 44.1 kHz frame / 64).
Run from the repository root after host/build_host.sh (dsd_hwcheck); files go to build_dfz/worst/."""
import argparse, math, os, random, re, subprocess, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim"))
import dsdfuzz, difffuzz

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
W = os.path.join(ROOT, "build_dfz", "worst")


def material(kind, nbits, fs, r):
    if kind == "random": return [r.getrandbits(1) for _ in range(nbits)]
    if kind == "idle": return [(0x69 >> (7 - (i & 7))) & 1 for i in range(nbits)]
    if kind.startswith("noise"):
        a = float(kind[5:]); return dsdfuzz.sdm(r, [a * (r.random() * 2 - 1) for _ in range(nbits)])
    f, a = (19000 + r.uniform(0, 500), 0.7) if kind == "tone_loud" else (90000 + r.uniform(0, 500), 0.6)
    w, ph = 2 * math.pi * f / fs, r.uniform(0, 6.28)
    return dsdfuzz.sdm(r, [a * math.sin(w * i + ph) for i in range(nbits)])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mult", type=int, default=256); ap.add_argument("--bytes", type=int, default=12000)
    a = ap.parse_args()
    os.makedirs(W, exist_ok=True)
    hw = os.path.join(ROOT, "dsd_hwcheck")
    res = []
    kinds = ["noise0.3", "noise0.4", "noise0.45", "noise0.5", "noise0.6", "noise0.7", "random", "tone_loud", "tone_hf", "idle"]
    for kind in kinds:
        chans = [material(kind, a.bytes * 8, 44100 * a.mult, random.Random(c + 1)) for c in range(2)]   # independent channels
        dsf = os.path.join(W, kind + ".dsf"); dsdfuzz.write_dsf(dsf, chans, a.mult)
        for mode in ("-f", "", "-h", "-hh"):
            for bs in (None, 4096, 2048, 1024, 700, 512, 450, 384, 300):
                out = os.path.join(W, f"{kind}{mode or '-d'}_{bs or 'def'}.wv")
                subprocess.run([difffuzz.tool("wavpack"), "-q", "-y"] + ([mode] if mode else []) + ([f"--blocksize={bs}"] if bs else []) +
                               [dsf, "-o", out], capture_output=True)
                if not os.path.exists(out): continue
                h = subprocess.run([hw, "--clock", "75", out], capture_output=True, text=True).stdout
                for m, avg, worst, n in re.findall(r"(fast|high|raw)\s*:\s+([\d.]+) clocks per output byte on average, worst block\s+([\d.]+)\s+\((\d+) blocks\)", h):
                    f = {"fast": 1.06, "high": 1.09, "raw": 1.0}[m]
                    res.append((float(worst) * f, m, os.path.basename(out), float(avg) * f, int(n)))
                    print(f"{os.path.basename(out):28s} {m:4s} {n:>3s} blocks  model {avg:>6s} (worst {worst:>6s})  ~RTL {float(worst) * f:5.1f}"
                          f"  = {100 * float(worst) * f / 26.6:4.0f} % of DSD256 stereo at 75 MHz", flush=True)
    print("\nworst ten (estimated RTL clocks per output byte, worst block):")
    for r in sorted(res, reverse=True)[:10]:
        print(f"  {r[0]:5.1f}  {100 * r[0] / 26.6:4.0f} %  {r[1]:4s} {r[2]}  ({r[4]} blocks, average {r[3]:.1f})")


if __name__ == "__main__":
    main()
