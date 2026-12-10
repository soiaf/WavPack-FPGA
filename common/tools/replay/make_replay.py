#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""make_replay.py OUT_DIR -- the board replay set: the fuzz-generated files, for the Edge board.

Collects the files of difffuzz.py, dsdfuzz.py and dsddmg.py (build_dfz/) into OUT_DIR, one folder per m5_host option set:
  pcm/         the random valid PCM files (with their .wvc) that passed on the simulation models
  pcm_large/   the random PCM files too large for the blind-sending testbench (they need m5_host's flow control)
  dsd_44100/, dsd_88200/, dsd_176400/, dsd_native/
               the random valid and damaged DSD files that passed on the simulation models, by the output they were checked at
plus replay_edge.bat and README.txt, and zips it as OUT_DIR.zip. m5_host makes its own expected results from each file (the same
generator as the simulations), so the set needs nothing else. Files the generator refused (damaged first blocks) are left out."""
import glob, json, os, shutil, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
B = os.path.join(ROOT, "build_cov")


def results(name):
    f = os.path.join(B, name)
    return {l.split(":")[0]: l for l in open(f) if ": " in l} if os.path.exists(f) else {}


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "build_dfz", "replay")
    if os.path.exists(out): shutil.rmtree(out)
    for d in ("pcm", "pcm_large", "dsd_44100", "dsd_88200", "dsd_176400", "dsd_native"): os.makedirs(os.path.join(out, d))
    res = {**results("results_dfz.txt"), **results("results_dsz.txt"), **results("results_dsm.txt")}
    n = {}
    def put(src, d):
        shutil.copy(src, os.path.join(out, d)); n[d] = n.get(d, 0) + 1
        if os.path.exists(src + "c"): shutil.copy(src + "c", os.path.join(out, d))
    for w in sorted(glob.glob(os.path.join(ROOT, "build_dfz", "dfz_*.wv"))):
        c = os.path.basename(w)[:-3]
        if ": PASS" in res.get(c, ""): put(w, "pcm")
        elif c not in res: put(w, "pcm_large")          # not run: too large for the testbench (or not generated)
    for j in sorted(glob.glob(os.path.join(ROOT, "p", "dsz_*.dsz.json")) + glob.glob(os.path.join(ROOT, "p", "dsm_*.dsm.json"))):
        m = json.load(open(j)); c = m["name"]
        if ": PASS" not in res.get(c, ""): continue
        src = os.path.join(ROOT, "build_dfz", c + ".wv") if c.startswith("dsz") else os.path.join(ROOT, "build_dfz", "dmg", c + ".wv")
        put(src, "dsd_" + m["out"])
    for f in ("replay_edge.bat", "README.txt"): shutil.copy(os.path.join(HERE, f), out)
    shutil.make_archive(out, "zip", os.path.dirname(out), os.path.basename(out))
    print(f"{out}(.zip): " + ", ".join(f"{d} {k}" for d, k in n.items()))


if __name__ == "__main__":
    main()
