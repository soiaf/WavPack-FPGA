#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""test_wvdec.py -- checks wvdec (the one-file decoder) against the checking generator, i.e. against the FPGA's output.

  python3 common/wvdec/test_wvdec.py [--jobs N] [--modes pcm,44100,88200,176400,native] DIR_OR_FILE ...

Builds wvdec and the generator (common/c/wv_stream_gen.c with -DWVGEN_MAIN, the model the RTL is checked against) into
build_wvdec/, then for every .wv file: the generator's expected FPGA output words (PREFIX.out.hex, --play; --wvc when NAME.wvc
exists; for DSD files --dsd-rate R or --dsd-native) against wvdec --words. PCM files are run once; DSD files once per DSD mode
asked for. A file the generator refuses (or stops on) is reported as such and compared only up to where the generator stopped. The
generator's policy on damaged files is not the player's in two places (it plays on after a block whose index goes backwards,
and it skips non-audio blocks with bad metadata at the start): where wvdec stops as the player (common/c/wvs.c) does, its
output must be the start of the generator's (STOPPED-EARLY).
"""
import argparse, os, struct, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
C = os.path.join(ROOT, "common", "c")
BUILD = os.path.join(ROOT, "build_wvdec")
GEN_SRC = ["wv_stream_gen.c", "dsd_ref.c", "unpack_cap.c", "wputils_cap.c", "bits.c", "metadata.c", "words.c", "float.c"]


def build():
    os.makedirs(BUILD, exist_ok=True)
    gen, dec = os.path.join(BUILD, "wv_stream_gen"), os.path.join(BUILD, "wvdec")
    subprocess.run(["gcc", "-O2", "-w", "-DWVGEN_MAIN", "-o", gen] + GEN_SRC + ["-lm"], cwd=C, check=True)
    subprocess.run(["gcc", "-O2", "-Wall", "-Wextra", "-o", dec, os.path.join(HERE, "wvdec.c"), "-lm"], check=True)
    return gen, dec


def is_dsd(path):
    d = open(path, "rb").read(1 << 20)
    i = d.find(b"wvpk")
    while i >= 0 and i + 32 <= len(d):
        if struct.unpack_from("<I", d, i + 20)[0]:          # an audio block
            return bool(struct.unpack_from("<I", d, i + 24)[0] & 0x80000000)
        i = d.find(b"wvpk", i + 4)
    return False


def words(path):
    b = open(path, "rb").read() if os.path.exists(path) else b""
    return list(struct.unpack("<%dI" % (len(b) // 4), b))


def run_one(gen, dec, wv, mode, tmp):
    base = os.path.join(tmp, os.path.basename(wv) + "." + mode)
    g = [gen, wv, base, "--play", "--fixed-chunk", "512"]
    d = [dec, "--words", base + ".w"]
    if mode == "native":
        g += ["--dsd-native"]; d += ["--dsf", wv, base + ".dsf"]
    elif mode != "pcm":
        g += ["--dsd-rate", mode]; d += ["--dsd-pcm", mode, wv, base + ".wav"]
    else:
        d += [wv, base + ".wav"]
        if os.path.exists(wv + "c"): g += ["--wvc"]
        else: d.insert(1, "--no-wvc")
    gr = subprocess.run(g, capture_output=True, text=True)
    dr = subprocess.run(d, capture_output=True, text=True)
    exp = [int(l, 16) for l in open(base + ".out.hex")] if os.path.exists(base + ".out.hex") else None
    got = words(base + ".w")
    tag = f"{os.path.basename(wv)} [{mode}]"
    for ext in (".w", ".wav", ".dsf", ".out.hex", ".stream.hex", ".blk.hex", ".chunk.hex", ".info", ".chunk2.hex"):
        try: os.remove(base + ext)
        except OSError: pass
    if exp is None:
        return ("REFUSED" if dr.returncode == 2 else "GEN-ONLY-REFUSED"), f"{tag}: generator refused ({gr.stderr.strip().splitlines()[-1:]}); wvdec rc {dr.returncode}"
    if got == exp:
        return "SAME", f"{tag}: same, {len(exp)} words (wvdec rc {dr.returncode}, generator rc {gr.returncode})"
    n = min(len(got), len(exp)); i = next((k for k in range(n) if got[k] != exp[k]), n)
    if i == n and len(got) < len(exp) and "stopped early" in dr.stderr:
        return "STOPPED-EARLY", (f"{tag}: same for the {len(got)} words wvdec made; it stopped where the player stops "
                                 f"({dr.stderr.split('stopped early: ')[-1].split(' ->')[0]}), the generator goes on ({len(exp)} words)")
    if i == n and gr.returncode != 0 and len(got) > len(exp):
        return "SAME-PREFIX", f"{tag}: same for the {len(exp)} words the generator made (it stopped: rc {gr.returncode}); wvdec made {len(got)}"
    return "DIFF", (f"{tag}: DIFFERENT: wvdec {len(got)} words, generator {len(exp)}, first difference at word {i}: "
                    f"{[hex(x) for x in got[i:i + 3]]} vs {[hex(x) for x in exp[i:i + 3]]} | wvdec: {dr.stderr.strip()[-200:]} | gen rc {gr.returncode}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="+")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 4)
    ap.add_argument("--modes", default="pcm,44100,88200,176400,native")
    ap.add_argument("-v", action="store_true")
    a = ap.parse_args()
    gen, dec = build()
    files = []
    for p in a.paths:
        if os.path.isdir(p): files += sorted(os.path.join(p, n) for n in os.listdir(p) if n.endswith(".wv"))
        else: files.append(p)
    modes = a.modes.split(",")
    jobs = []
    for f in files:
        if is_dsd(f): jobs += [(f, m) for m in modes if m != "pcm"]
        elif "pcm" in modes: jobs.append((f, "pcm"))
    counts = {}
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(a.jobs) as ex:
        for kind, line in ex.map(lambda j: run_one(gen, dec, j[0], j[1], tmp), jobs):
            counts[kind] = counts.get(kind, 0) + 1
            if a.v or kind not in ("SAME",): print(line, flush=True)
    print("summary:", ", ".join(f"{k} {v}" for k, v in sorted(counts.items())), f"(of {len(jobs)})")
    return 1 if counts.get("DIFF") else 0


if __name__ == "__main__":
    sys.exit(main())
