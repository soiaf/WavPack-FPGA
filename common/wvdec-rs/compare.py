#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""compare.py -- checks the Rust wvdec against the C one (common/wvdec/wvdec.c), which test_wvdec.py checks against the FPGA.

  python3 common/wvdec-rs/compare.py [--jobs N] [--modes pcm,44100,88200,176400,native] [--debug] DIR_OR_FILE ...

Builds both (the C one with gcc -O2, the Rust one with cargo --release, or the debug build with --debug: integer overflow
then panics, so any arithmetic that is not explicitly wrapping shows up), then for every .wv file and mode runs both with
--words and compares, byte for byte: the output file (WAV or DSF), the FPGA word stream, the exit code and the report line.
"""
import argparse, os, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
BUILD = os.path.join(ROOT, "build_wvdec")


def build(debug):
    os.makedirs(BUILD, exist_ok=True)
    c = os.path.join(BUILD, "wvdec")
    subprocess.run(["gcc", "-O2", "-o", c, os.path.join(ROOT, "common", "wvdec", "wvdec.c"), "-lm"], check=True)
    subprocess.run(["cargo", "build", "--offline", "-q"] + ([] if debug else ["--release"]), cwd=HERE, check=True)
    return c, os.path.join(HERE, "target", "debug" if debug else "release", "wvdec")


def is_dsd(path):
    import struct
    d = open(path, "rb").read(1 << 20)
    i = d.find(b"wvpk")
    while i >= 0 and i + 32 <= len(d):
        if struct.unpack_from("<I", d, i + 20)[0]:
            return bool(struct.unpack_from("<I", d, i + 24)[0] & 0x80000000)
        i = d.find(b"wvpk", i + 4)
    return False


def read(p):
    try: return open(p, "rb").read()
    except OSError: return None


def run_one(cbin, rbin, wv, mode, tmp):
    res = {}
    for name, exe in (("c", cbin), ("rust", rbin)):
        base = os.path.join(tmp, f"{os.path.basename(wv)}.{mode}.{name}")
        args = [exe, "--words", base + ".w"]
        if mode == "native": args += ["--dsf"]
        elif mode != "pcm": args += ["--dsd-pcm", mode]
        out = base + (".dsf" if mode == "native" else ".wav")
        p = subprocess.run(args + [wv, out], capture_output=True, text=True)
        res[name] = (p.returncode, p.stderr.replace(out, "OUT").strip(), read(out), read(base + ".w"))
        for f in (out, base + ".w"):
            try: os.remove(f)
            except OSError: pass
    tag = f"{os.path.basename(wv)} [{mode}]"
    c, r = res["c"], res["rust"]
    if r[0] == 101 or "panicked" in r[1]:
        return "PANIC", f"{tag}: Rust panicked: {r[1][-300:]}"
    diffs = [n for n, k in (("exit code", 0), ("report", 1), ("output file", 2), ("words", 3)) if c[k] != r[k]]
    if diffs:
        return "DIFF", f"{tag}: different {', '.join(diffs)} | C: {c[1][-160:]} | Rust: {r[1][-160:]}"
    return "SAME", f"{tag}: same (rc {c[0]})"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="+")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 4)
    ap.add_argument("--modes", default="pcm,44100,88200,176400,native")
    ap.add_argument("--debug", action="store_true")
    ap.add_argument("-v", action="store_true")
    a = ap.parse_args()
    cbin, rbin = build(a.debug)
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
        for kind, line in ex.map(lambda j: run_one(cbin, rbin, j[0], j[1], tmp), jobs):
            counts[kind] = counts.get(kind, 0) + 1
            if a.v or kind != "SAME": print(line, flush=True)
    print("summary:", ", ".join(f"{k} {v}" for k, v in sorted(counts.items())), f"(of {len(jobs)})")
    return 1 if counts.get("DIFF") or counts.get("PANIC") else 0


if __name__ == "__main__":
    sys.exit(main())
