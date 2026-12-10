#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""M4 verification, README_M4.md section 4: run the cases on the board.  Needs m4_host.exe (built with: cl /O2 /D_CRT_SECURE_NO_WARNINGS m4_host.c)
and the bitstream for m4_top programmed.
  python run_m4_hw.py COM4                 all short cases in t\\
  python run_m4_hw.py COM4 --full          all whole-file cases in full\\
  python run_m4_hw.py COM4 s12 c12         selected cases   (extra options after -- go to m4_host, e.g. -- --flip 1e-5 --rto-ms 15)"""
import os, subprocess, sys
HERE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # the repository root (this script is in ulx3s/m4/)
args = sys.argv[1:]
extra = []
if "--" in args:
    i = args.index("--"); extra = args[i + 1:]; args = args[:i]
if not args:
    sys.exit(__doc__)
port = args[0]; full = "--full" in args; names = [a for a in args[1:] if a != "--full"]
d = "full" if full else "t"
if not names:
    names = sorted(f[:-len(".info")] for f in os.listdir(os.path.join(HERE, d)) if f.endswith(".info"))
exe = os.path.join(HERE, "m4_host.exe" if os.name == "nt" else "m4_host")
if not os.path.exists(exe):
    sys.exit("m4_host not built (see the top of this file)")
sys.exit(subprocess.call([exe, port] + [os.path.join(d, n) for n in names] + extra, cwd=HERE))
