#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""sd_tests.py -- stream_decoder alone at full speed (common/sim/sd_tb.v): bit-exact check against the checking generator and a
clock profile per part, for the decorrelation pipeline work.

  python3 common/sim/sd_tests.py [--jobs N] [--count K] [--old] [--vl] [--define X] [-v] FILE.wv|DIR ...

For each PCM .wv file: the generator (common/c/wv_stream_gen.c, --play --fixed-chunk 512, --wvc when NAME.wvc exists, --count K
blocks when given) makes the expected words and block records; the stream is split into descriptors / DATA / DATA2 and played
through stream_decoder. Prints PASS / FAIL and clocks per frame (-v: the profile buckets). --old builds the old core (define
OLD_DECORR) instead of the decorrelation pipeline. --vl simulates with Verilator (oss-cad-suite's, about 30x faster than iverilog) instead of
iverilog. DSD files are skipped (stream_dsd is not in this bench).
"""
import argparse, os, struct, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
C = os.path.join(ROOT, "common", "c")
BUILD = os.path.join(ROOT, "build_sd")
GEN_SRC = ["wv_stream_gen.c", "dsd_ref.c", "unpack_cap.c", "wputils_cap.c", "bits.c", "metadata.c", "words.c", "float.c"]
RTL = ["common/sim/sd_tb.v", "common/rtl/stream_decoder.v"] + sorted(
    os.path.join("common/rtl/core", f) for f in os.listdir(os.path.join(ROOT, "common/rtl/core")) if f.endswith(".v"))
# the old core: only with --old (OLD_DECORR)
CORE_OLD = sorted(os.path.join("common/rtl/core_old", f) for f in os.listdir(os.path.join(ROOT, "common/rtl/core_old")) if f.endswith(".v"))


def build(a):
    os.makedirs(BUILD, exist_ok=True)
    gen = os.path.join(BUILD, "wv_stream_gen")
    subprocess.run(["gcc", "-O2", "-w", "-DWVGEN_MAIN", "-o", gen] + GEN_SRC + ["-lm"], cwd=C, check=True)
    defs = (["-DOLD_DECORR"] if a.old else []) + ["-D" + d for d in a.define]
    if a.vl:
        vl = "/opt/oss/oss-cad-suite/bin/verilator"
        md = os.path.join(BUILD, "vl" + ("_old" if a.old else "") + "".join("_" + d for d in a.define))
        r = subprocess.run([vl, "--binary", "--timing", "-O3", "-Wno-fatal", "-Wno-lint", "-Wno-style", "--top-module", "sd_tb",
                            "-Mdir", md, "-o", "sd_tb", "-j", str(os.cpu_count() or 2)] + defs + RTL + (CORE_OLD if "-DOLD_DECORR" in defs else []), cwd=ROOT,
                           capture_output=True, text=True)
        if r.returncode:
            sys.exit("verilator failed:\n" + r.stdout[-3000:] + r.stderr[-3000:])
        return gen, [os.path.join(md, "sd_tb")]
    vvp = os.path.join(BUILD, "sd_tb" + ("_old" if a.old else "") + ".vvp")
    r = subprocess.run(["iverilog", "-g2005", "-Wno-timescale", "-s", "sd_tb", "-o", vvp] + defs + RTL + (CORE_OLD if "-DOLD_DECORR" in defs else []), cwd=ROOT,
                       capture_output=True, text=True)
    if r.returncode:
        sys.exit("iverilog failed:\n" + r.stdout + r.stderr)
    return gen, ["vvp", "-n", vvp]


def is_dsd(path):
    d = open(path, "rb").read(1 << 20)
    i = d.find(b"wvpk")
    while i >= 0 and i + 32 <= len(d):
        if struct.unpack_from("<I", d, i + 20)[0]:
            return bool(struct.unpack_from("<I", d, i + 24)[0] & 0x80000000)
        i = d.find(b"wvpk", i + 4)
    return False


def split(pre):
    """PREFIX.stream.hex (link frames) -> descriptors (with their lengths), DATA bytes, DATA2 bytes"""
    b = bytes(int(l, 16) for l in open(pre + ".stream.hex") if l.strip())
    i, descs, data, data2 = 0, [], bytearray(), bytearray()
    while i < len(b):
        assert b[i] == 0xA5, i
        t, n = b[i + 1], b[i + 4] | b[i + 5] << 8
        pl = b[i + 6:i + 6 + n]
        i += 8 + n
        if t == 2: descs.append(pl)
        elif t == 3: data += pl
        elif t == 7: data2 += pl
    def w(name, items, fmt): open(pre + name, "w").write("\n".join(fmt % x for x in items) + "\n")
    w(".sd_desc.hex", b"".join(descs) or b"\0", "%02x")
    w(".sd_dlen.hex", [len(d) for d in descs] or [0], "%x")
    w(".sd_data.hex", data or b"\0", "%02x")
    w(".sd_data2.hex", data2 or b"\0", "%02x")
    return len(descs), len(data), len(data2)


def one(gen, vvp, wv, a, tmp):
    name = os.path.basename(wv)
    pre = os.path.join(tmp, name)
    g = [gen, wv, pre, "--play", "--fixed-chunk", str(a.chunk)] + (["--wvc"] if os.path.exists(wv + "c") else []) + \
        (["--count", str(a.count)] if a.count else [])
    r = subprocess.run(g, capture_output=True, text=True)
    if not os.path.exists(pre + ".info"):
        return "SKIP", f"{name}: the generator refused it ({(r.stderr.strip().splitlines() or [''])[-1][-120:]})"
    info = dict(l.strip().split("=", 1) for l in open(pre + ".info") if "=" in l)
    if info.get("dsd"):
        return "SKIP", f"{name}: DSD"
    nd, n1, n2 = split(pre)
    nblk = sum(1 for l in open(pre + ".blk.hex") if l.strip()) // 4
    p = subprocess.run(vvp + [f"+pre={pre}", f"+ndesc={nd}", f"+ndata={n1}", f"+ndata2={n2}",
                        f"+nout={info['nout']}", f"+nblk={nblk}"], capture_output=True, text=True, cwd=ROOT)
    for f in os.listdir(tmp):
        if f.startswith(name + "."): os.remove(os.path.join(tmp, f))
    out = p.stdout
    head = next((l for l in out.splitlines() if l.startswith("SD:")), "SD: (no result)")
    prof = "\n".join("    " + l.strip() for l in out.splitlines() if l.startswith("  "))
    if "SD PASS" in out:
        return "PASS", f"{name}: PASS  {head[4:]}" + ("\n" + prof if a.v else "")
    errs = "\n".join(["    " + l for l in out.splitlines() if "ERROR" in l][:6])
    return "FAIL", f"{name}: FAIL  {head[4:]}\n{errs}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="+")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--count", type=int, default=0, help="only the first K blocks of each file")
    ap.add_argument("--old", action="store_true", help="the old core (OLD_DECORR)")
    ap.add_argument("--pipe", action="store_true", help="(the default now; accepted for old command lines)")
    ap.add_argument("--vl", action="store_true")
    ap.add_argument("--chunk", type=int, default=512, help="chunk size in frames (2048: many window retries)")
    ap.add_argument("--define", action="append", default=[])
    ap.add_argument("-v", action="store_true")
    a = ap.parse_args()
    gen, vvp = build(a)
    files = []
    for p in a.paths:
        if os.path.isdir(p): files += sorted(os.path.join(p, n) for n in os.listdir(p) if n.endswith(".wv"))
        else: files.append(p)
    files = [f for f in files if not is_dsd(f)]
    counts = {}
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(a.jobs) as ex:
        for kind, line in ex.map(lambda f: one(gen, vvp, f, a, tmp), files):
            counts[kind] = counts.get(kind, 0) + 1
            print(line, flush=True)
    print("summary:", ", ".join(f"{k} {v}" for k, v in sorted(counts.items())), f"(of {len(files)})")
    return 1 if counts.get("FAIL") else 0


if __name__ == "__main__":
    sys.exit(main())
