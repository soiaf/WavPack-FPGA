#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""wavpack_sneg_repro.py [FOLDER_WITH_WAVPACK_AND_WVUNPACK] -- reproducer for a WavPack 5.9.0 encoder problem found by
common/sim/difffuzz.py: hybrid lossy at about 2 bits per sample with -s-1 (negative noise shaping) on full-scale
random samples writes a block that its own decoder rejects ("missing data or crc errors detected in 1 block(s)").

wavpack and wvunpack (wavpack.exe / wvunpack.exe on Windows) are taken from the folder given, else from PATH, else from the
current folder. Writes sneg.raw (16-bit mono little-endian, 200 samples, each one of 32767 / -32768 / 32760 / -32760, from
Python's random.Random(3)), encodes it with several settings and verifies each file with wvunpack -v."""
import os, random, shutil, subprocess, sys


def find(name):
    exe = name + (".exe" if os.name == "nt" else "")
    if len(sys.argv) > 1:
        p = os.path.join(sys.argv[1], exe)
        if os.path.isfile(p): return p
        sys.exit(f"{exe} not found in {sys.argv[1]}")
    p = shutil.which(name)
    if p: return p
    if os.path.isfile(exe): return os.path.abspath(exe)
    sys.exit(f"{exe} not found on PATH or in this folder: run  python {os.path.basename(__file__)} FOLDER  (the folder holding "
             f"wavpack and wvunpack)")


wavpack, wvunpack = find("wavpack"), find("wvunpack")
print(subprocess.run([wavpack, "--version"], capture_output=True, text=True).stdout.strip().splitlines()[0])
r = random.Random(3)
samples = [r.choice([32767, -32768, 32760, -32760]) for _ in range(200)]
open("sneg.raw", "wb").write(b"".join(v.to_bytes(2, "little", signed=True) for v in samples))
print("sneg.raw: 200 samples, first 8:", samples[:8])
for opts in (["-b2", "-s-1"], ["-b2.2", "-s-1"], ["-b2.5", "-s-1"], ["-b2", "-s-1", "-f"], ["-b2", "-s-1", "-x0"],
             ["-b2", "-s-0.9"], ["-b2", "-s0"], ["-b2", "-s1"], ["-b3", "-s-1"], ["-b2", "-s-1", "-hh"],
             ["-b2", "-s-1", "--blocksize=128"], ["-b2", "-s-1", "-c"]):
    for f in ("sneg.wv", "sneg.wvc"):
        if os.path.exists(f): os.remove(f)
    e = subprocess.run([wavpack, "-q", "-y", "--raw-pcm=44100,16,1"] + opts + ["sneg.raw", "-o", "sneg.wv"], capture_output=True, text=True)
    if e.returncode:
        print(f"{' '.join(opts):28s} -> encoder refused: {(e.stdout + e.stderr).strip().splitlines()[0]}"); continue
    if os.path.exists("sneg.wvc"): os.replace("sneg.wvc", "sneg_c.wvc")      # verify the lossy part alone
    v = subprocess.run([wvunpack, "-v", "sneg.wv"], capture_output=True, text=True)
    out = v.stdout + v.stderr
    print(f"{' '.join(opts):28s} ->", "verified" if "verified" in out else "CRC ERROR (wvunpack -v)")
