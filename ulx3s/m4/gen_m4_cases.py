#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""M4 verification, README_M4.md section 1 (Visual Studio Developer Command Prompt; needs cl + python).  Builds the C generator and writes the
test cases that m4_host.exe streams to the board and that sim_m4_tests.py plays in simulation.
  python gen_m4_cases.py --wv C:\\wv                 short cases (t\\*)   - the same 15 cases as the RTL simulation
  python gen_m4_cases.py --wv C:\\wv --full          WHOLE files (full\\*) - every block of every test file
  options: --maxblocks N (full: only the first N blocks of each file)   --cc cl|gcc   [case ...]"""
import argparse, glob, os, shutil, subprocess, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "common", "sim"))
from cases import *

def run(cmd, cwd=HERE):
    r = subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    return r.returncode, r.stdout

def build_gen(cc):
    gen = GEN_DIR; exe = os.path.join(gen, "wv_stream_gen" + EXE)
    if os.path.exists(exe):
        return exe
    if cc == "cl":
        cmd = ["cl", "/nologo", "/O2", "/D_CRT_SECURE_NO_WARNINGS", "/DWVGEN_MAIN", "/Fe:wv_stream_gen.exe"] + GEN_SRC
    else:
        cmd = ["gcc", "-O2", "-DWVGEN_MAIN", "-o", "wv_stream_gen" + EXE] + GEN_SRC
    rc, out = run(cmd, cwd=gen)
    if rc != 0:
        print(out); sys.exit("generator build failed")
    for o in glob.glob(os.path.join(gen, "*.obj")):
        os.remove(o)
    return exe

def find_wv(wvdir, name):
    for d in wv_dirs(wvdir):
        p = os.path.join(d, name)
        if os.path.isfile(p):
            return p

ap = argparse.ArgumentParser()
ap.add_argument("cases", nargs="*")
ap.add_argument("--wv", default=os.path.join(HERE, "wv"))
ap.add_argument("--full", action="store_true")
ap.add_argument("--maxblocks", type=int, default=0)
ap.add_argument("--cc", default="cl" if shutil.which("cl") else "gcc")
a = ap.parse_args()
if not shutil.which(a.cc):
    sys.exit(f"'{a.cc}' not found on PATH (run this from the Developer Command Prompt)")
outdir = os.path.join(HERE, "full" if a.full else "t"); os.makedirs(outdir, exist_ok=True)
exe = build_gen(a.cc)
jobs = [(n, w, None) for n, w in FULL] if a.full else [(n, w, g) for n, w, g, _ in CASES]
bad = 0
for name, wv, gargs in jobs:
    if a.cases and name not in a.cases:
        continue
    f = find_wv(a.wv, wv)
    if not f:
        print(f"{name}: MISSING {wv}"); bad += 1; continue
    pre = os.path.join(os.path.basename(outdir), name)
    tries = [gargs.split()] if gargs else [["--chunk", str(c)] + (["--count", str(a.maxblocks)] if a.maxblocks else []) for c in FULL_CHUNKS]
    done = False
    for targs in tries:
        rc, out = run([exe, f, pre] + targs)
        open(os.path.join(HERE, pre + ".gen.log"), "w").write(out)
        if rc == 0 and "ERROR" not in out:
            done = True
            info = dict(l.strip().split("=") for l in open(os.path.join(HERE, pre + ".info")) if "=" in l)
            print(f"{name}: generated ({' '.join(targs)}): {info['nblk']} blocks, {info['nout']} output words, {info['len']} stream bytes")
            break
    if not done:
        print(f"{name}: GENERATOR FAILED (see {pre}.gen.log)"); bad += 1
sys.exit(1 if bad else 0)
