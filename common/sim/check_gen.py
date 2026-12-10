#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Checks that m5_host's in-memory generator (any .wv file played directly) produces exactly the files gen_m5_cases.py wrote.
  python common/sim/check_gen.py --wv C:\\wv          every whole-file case in pfull\\ (from gen_m5_cases.py --full)
Needs m5_host.exe in the repository root (host\\build_host.bat). No board needed."""
import argparse, os, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cases import HERE, FULL
ap = argparse.ArgumentParser(); ap.add_argument("--wv", default=os.path.join(HERE, "wv")); a = ap.parse_args()
exe = os.path.join(HERE, "m5_host.exe" if os.name == "nt" else "m5_host")
if not os.path.exists(exe): sys.exit("m5_host not built (host/build_host.bat)")
bad = 0; n = 0
for name, wv in FULL:
    pre = os.path.join(HERE, "pfull", name); f = os.path.join(a.wv, wv)
    if not os.path.exists(pre + ".info") or not os.path.exists(f):
        print(f"{name}: skipped ({'no pfull files' if not os.path.exists(pre + '.info') else 'missing ' + f})"); continue
    r = subprocess.run([exe, "--check-gen", f, pre], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    line = [l for l in r.stdout.splitlines() if l.startswith(("IDENTICAL", "DIFFERENT"))]
    print(f"{name}: {line[-1] if line else r.stdout.strip()}"); n += 1; bad += r.returncode != 0
print(f"{n - bad} of {n} identical" if n else "nothing compared")
sys.exit(1 if bad else 0)
