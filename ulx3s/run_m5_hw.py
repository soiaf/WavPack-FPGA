#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""M5: PLAY on the board.  Needs m5_host.exe (build_host.bat) and an m5 bitstream programmed.
  python run_m5_hw.py COM4                 all short cases in p\\
  python run_m5_hw.py COM4 --full          WHOLE files in pfull\\  (each plays for as long as the audio lasts)
  python run_m5_hw.py COM4 --family any     only the cases this bitstream can play (any/192 = every rate to 192 kHz; 96, 48, 44 = the limited builds)
  python run_m5_hw.py COM4 s12 mono        selected cases   (extra m5_host options after --, e.g. -- --under-ok)
  python run_m5_hw.py COM4 C:\\music\\a.wv  any .wv file directly (no gen_m5_cases.py step; prepared in memory by m5_host)
  python run_m5_hw.py COM4 C:\\wv --recursive   every .wv file in a folder (and its subfolders), with a PASS / FAIL / SKIP summary
  ... -- --baud 3                          force the link rate (normally found automatically: 12 Mbaud Edge, 3 Mbaud ULX3S)
Cases above the programmed bitstream's maximum rate are refused by the FPGA (reported as FAIL); --family skips them."""
import os, subprocess, sys
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # the repository root (this script is in ulx3s/)
args = sys.argv[1:]
extra = []
if "--" in args:
    i = args.index("--"); extra = args[i + 1:]; args = args[:i]
if not args:
    sys.exit(__doc__)
port = args[0]; full = "--full" in args
rec = [a for a in args if a in ("--recursive", "-r")]; args = [a for a in args if a not in ("--recursive", "-r")]
fam = None
if "--family" in args:
    _f = args[args.index("--family") + 1]; fam = 192 if _f == "any" else int(_f)
names = [a for i, a in enumerate(args[1:], 1) if a not in ("--full", "--family") and not (fam is not None and args[i - 1] == "--family")]
RATE_MAX = {44: 88200, 48: 48000, 96: 96000, 192: 192000, 0: 192000}     # any rate from 6 kHz up to f_aud/256 plays on a build; --family any = 192
RATES = {f: range(6000, m + 1) for f, m in RATE_MAX.items()}
d = "pfull" if full else "p"
if not names:
    names = sorted(f[:-len(".info")] for f in os.listdir(os.path.join(HERE, d)) if f.endswith(".info"))
wvs = [n for n in names if n.lower().endswith(".wv") or os.path.isdir(n)]     # .wv files and folders go to m5_host as they are
names = [n for n in names if n not in wvs]
if fam and names:
    def rate(n):
        for l in open(os.path.join(HERE, d, n + ".info")):
            if l.startswith("rate="): return int(l.split("=")[1])
    keep = [n for n in names if rate(n) in RATES[fam]]
    print("family", fam, "bitstream: playing", " ".join(keep), "| skipped (other family):", " ".join(n for n in names if n not in keep) or "-")
    names = keep
    if not names and not wvs:
        sys.exit("no cases for the family-%d bitstream among these files (their sample rates belong to another family)" % fam)
exe = os.path.join(HERE, "m5_host.exe" if os.name == "nt" else "m5_host")
if not os.path.exists(exe):
    sys.exit("m5_host not built (see the top of this file)")
sys.exit(subprocess.call([exe, port] + [os.path.join(d, n) for n in names] + [os.path.abspath(w) for w in wvs] + rec + extra, cwd=HERE))
