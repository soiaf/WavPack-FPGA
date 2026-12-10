#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""dsdfuzz.py -- differential fuzzing of the DSD path (the DSD counterpart of difffuzz.py).

Each case is a random DSD file encoded by the real WavPack encoder (5.9.0) from a synthetic DSF: DSD64 / 128 / 256, mono or
stereo, 2 to 4 segments of different material per channel (2nd-order sigma-delta of sines, multi-tones, noise, near-silence
or loud signals near the modulator's limit; the 0x69 idle pattern; random bits, which WavPack can only store raw; constant or
alternating bytes), the channels independent, identical or inverted; encoder -f / default / -h / -hh, random block sizes; and
sometimes chosen blocks rewritten in raw mode (common/tools/dsd_mkraw.c), which the encoder rarely writes itself.
Three checks per case:
  1. common/c/dsd_ref.c (the reference the testbenches use) against libwavpack (wvunpack): the decoded DSD bytes, every one;
  2. the same for the fs/8 PCM (WavPack's own decimator; its first 6 frames are extrapolated by WavPack, not compared);
  3. the RTL against dsd_ref: every output word and block record, at a random output (44.1 / 88.2 / 176.4 kHz PCM through our
     half-band stages, or native DSD), on the ULX3S model for DSD64 / 128 at 44.1 / 88.2 kHz and on the Edge model (75 MHz)
     otherwise.
  python3 common/sim/dsdfuzz.py gen N [--seed S]    cases p/dsz_S_K (build_dfz/ holds the .dsf / .wv files)
  python3 common/sim/dsdfuzz.py run [--jobs 2]      the RTL (resumable: build_cov/results_dsz.txt)
  python3 common/sim/dsdfuzz.py report
Needs wavpack / wvunpack (PATH or $WAVPACK_BIN), the generator (build_gen/wv_stream_gen5) and verify.py cov build."""
import shutil, argparse, json, math, os, random, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import verify
import difffuzz

ROOT = verify.ROOT
P = os.path.join(ROOT, "p")
WORK = os.path.join(ROOT, "build_dfz")
RESULTS = os.path.join(verify.BUILD, "results_dsz.txt")
MAX_STREAM, MAX_BLOCKS = 30000, 28


def tools():
    """dsd_check and dsd_mkraw, built into build_dfz/ from common/"""
    os.makedirs(WORK, exist_ok=True)
    out = {}
    for name, src in (("dsd_check", "common/tools/dsd_check.c"), ("dsd_mkraw", "common/tools/dsd_mkraw.c")):
        exe = os.path.join(WORK, name)
        srcs = [os.path.join(ROOT, src), os.path.join(ROOT, "common/c/dsd_ref.c")]
        if not os.path.exists(exe) or os.path.getmtime(exe) < max(os.path.getmtime(s) for s in srcs + [os.path.join(ROOT, "common/c/dsd_ref.h")]):
            subprocess.run(["gcc", "-O2", "-I" + os.path.join(ROOT, "common/c"), "-o", exe] + srcs + ["-lm"], check=True)
        out[name] = exe
    return out


# ---------------------------------------------------------------------------------------------------------------------------
# DSD material
def sdm(r, xs):
    """2nd-order sigma-delta modulator (as common/tools/mkdsf.c): a list of values in about [-0.7, 0.7] -> bits"""
    i1 = i2 = 0.0
    out = []
    for x in xs:
        y = 1.0 if i2 >= 0 else -1.0
        out.append(1 if y > 0 else 0)
        i1 += x - y
        i2 += i1 - y
    return out


def segment(r, nbits, fs):
    kind = r.choice(["sine", "sine", "tones", "noise", "quiet", "loud", "idle", "random", "const", "alt", "silence_sdm"])
    if kind == "idle": return [(0x69 >> (7 - (i & 7))) & 1 for i in range(nbits)], kind       # MSB-first bit order below
    if kind == "random": return [r.getrandbits(1) for _ in range(nbits)], kind
    if kind == "const": v = r.getrandbits(1); return [v] * nbits, kind
    if kind == "alt": return [i & 1 for i in range(nbits)], kind
    f1, f2 = r.uniform(20, 20000), r.uniform(20, 40000)
    a = {"sine": r.uniform(0.05, 0.5), "tones": 0.25, "noise": r.uniform(0.05, 0.5), "quiet": 10 ** r.uniform(-5, -2),
         "loud": r.uniform(0.6, 0.72), "silence_sdm": 0.0}[kind]
    w1, w2 = 2 * math.pi * f1 / fs, 2 * math.pi * f2 / fs
    if kind in ("sine", "quiet", "loud"): xs = [a * math.sin(w1 * i) for i in range(nbits)]
    elif kind == "tones": xs = [a * (math.sin(w1 * i) + 0.5 * math.sin(w2 * i)) for i in range(nbits)]
    elif kind == "noise": xs = [a * (r.random() * 2 - 1) for i in range(nbits)]
    else: xs = [0.0] * nbits
    return sdm(r, xs), kind


def write_dsf(path, chans, mult):
    """chans: list of bit lists (same length, a multiple of 8). DSF: 4096-byte blocks per channel, LSB first."""
    ch = len(chans); nbits = len(chans[0]); nbytes = nbits // 8
    nblk = (nbytes + 4095) // 4096
    data = bytearray(nblk * 4096 * ch)
    for c, bits in enumerate(chans):
        for byte in range(nbytes):
            v = 0
            for k in range(8):
                v |= bits[byte * 8 + k] << k
            blk, off = divmod(byte, 4096)
            data[(blk * ch + c) * 4096 + off] = v
    le = lambda v, n: v.to_bytes(n, "little")
    hdr = b"DSD " + le(28, 8) + le(28 + 52 + 12 + len(data), 8) + le(0, 8)
    fmt = b"fmt " + le(52, 8) + le(1, 4) + le(0, 4) + le(1 if ch == 1 else 2, 4) + le(ch, 4) + le(44100 * mult, 4) + le(1, 4) + \
        le(nbits, 8) + le(4096, 4) + le(0, 4)
    open(path, "wb").write(hdr + fmt + b"data" + le(12 + len(data), 8) + bytes(data))


# ---------------------------------------------------------------------------------------------------------------------------
def make_case(seed, k, t):
    r = random.Random(seed * 1000003 + k)
    name = f"dsz_{seed}_{k}"
    mult = r.choice([64, 64, 128, 128, 256])
    ch = r.choice([1, 2, 2])
    nbytes = r.choice([2000, 4000, 8000, 16000]) * (mult // 64 if mult < 256 else 2)
    nbytes = min(nbytes, 26000 // ch)               # random / noise material barely compresses: stay inside MAX_STREAM
    fs = 44100 * mult
    nseg = r.randint(1, 4)
    cuts = sorted(r.sample(range(1, nbytes), nseg - 1)) if nseg > 1 else []
    bounds = [0] + cuts + [nbytes]
    chans, kinds = [], []
    rel = r.choice(["indep", "indep", "same", "inverted"]) if ch == 2 else "mono"
    for c in range(ch):
        if c == 1 and rel in ("same", "inverted"):
            chans.append(list(chans[0]) if rel == "same" else [1 - b for b in chans[0]]); continue
        bits = []
        for s in range(nseg):
            b, kind = segment(r, (bounds[s + 1] - bounds[s]) * 8, fs)
            bits += b; kinds.append(kind)
        chans.append(bits)
    mode = r.choice(["-f", "", "-h", "-hh"])
    opts = ([mode] if mode else []) + ([f"--blocksize={r.choice([2048, 4096, 8192, 16384, 32768])}"] if r.random() < 0.6 else [])
    out = r.choice(["44100", "88200", "native"] + (["176400"] if mult >= 128 else []))
    rawify = r.random() < 0.25
    meta = dict(name=name, mult=mult, ch=ch, bytes=nbytes, kinds=kinds, rel=rel, opts=opts, out=out, rawify=rawify)
    base = os.path.join(WORK, name)
    write_dsf(base + ".dsf", chans, mult)
    if os.path.exists(base + ".wv"): os.remove(base + ".wv")
    e = subprocess.run([difffuzz.tool("wavpack"), "-q", "-y"] + opts + [base + ".dsf", "-o", base + ".wv"], capture_output=True, text=True)
    os.remove(base + ".dsf")
    if e.returncode or not os.path.exists(base + ".wv"):
        return meta, "ENCODER FAILED " + (e.stdout + e.stderr).strip()[-200:]
    if rawify:                                     # some blocks rewritten raw (same DSD bytes, same CRC)
        info = subprocess.run([t["dsd_check"], base + ".wv"], capture_output=True, text=True).stdout
        nb = int((info.split(" blocks")[0].split()[-1]) if " blocks" in info else 1)
        pick = sorted(r.sample(range(nb), max(1, nb // 2)))
        meta["raw_blocks"] = pick
        subprocess.run([t["dsd_mkraw"], base + ".wv", base + "_r.wv", ",".join(map(str, pick))], check=True, capture_output=True)
        os.replace(base + "_r.wv", base + ".wv")
    # checks 1 and 2: dsd_ref against libwavpack
    ref_n, ref_p = base + ".ref.dsd", base + ".ref.pcm"
    v = subprocess.run([difffuzz.tool("wvunpack"), "-q", "-v", base + ".wv"], capture_output=True, text=True)
    if v.returncode:                               # libwavpack must accept the file (block checksums, CRCs) before comparing
        return meta, "WVUNPACK -v REJECTS THE FILE " + (v.stdout + v.stderr).strip()[-200:]
    for f in (ref_n, ref_p):
        if os.path.exists(f): os.remove(f)
    subprocess.run([difffuzz.tool("wvunpack"), "-q", "-y", "-r", base + ".wv", "-o", ref_n], capture_output=True)
    subprocess.run([difffuzz.tool("wvunpack"), "-q", "-y", "--raw-pcm", base + ".wv", "-o", ref_p], capture_output=True)
    if not (os.path.exists(ref_n) and os.path.exists(ref_p)):
        return meta, "WVUNPACK FAILED to unpack the file"
    chk = subprocess.run([t["dsd_check"], base + ".wv", "--native", base + ".my.dsd", "--pcm8", base + ".my.pcm"], capture_output=True, text=True)
    if chk.returncode or not (os.path.exists(base + ".my.dsd") and os.path.exists(base + ".my.pcm")):
        return meta, "DSD_REF FAILED " + (chk.stdout + chk.stderr).strip()[-200:]
    meta["dsd_check"] = chk.stdout.strip().splitlines()[-1] if chk.stdout.strip() else chk.stderr.strip()[-200:]
    a, b = open(base + ".my.dsd", "rb").read(), open(ref_n, "rb").read()
    pa, pb = open(base + ".my.pcm", "rb").read(), open(ref_p, "rb").read()
    dup = 0
    if ch == 1:                                    # dsd_ref always writes two channels: a mono file must give L == R
        dup = sum(1 for i in range(0, len(a) - 1, 2) if a[i] != a[i + 1])
        dup += sum(1 for i in range(0, len(pa) - 5, 6) if pa[i:i + 3] != pa[i + 3:i + 6])
        a = a[0::2]
        pa = b"".join(pa[i:i + 3] for i in range(0, len(pa), 6))
    bad = sum(1 for x, y in zip(a, b) if x != y) + abs(len(a) - len(b)) + dup
    fb = 3 * ch
    pbad = sum(1 for i in range(6, min(len(pa), len(pb)) // fb) if pa[i * fb:(i + 1) * fb] != pb[i * fb:(i + 1) * fb]) + abs(len(pa) - len(pb)) // fb
    meta["ref"] = f"DSD bytes {'=' if not bad else f'MISMATCH ({bad} of {len(b)})'} wvunpack, fs/8 PCM {'=' if not pbad else f'MISMATCH ({pbad} frames)'}"
    for f in (ref_n, ref_p, base + ".my.dsd", base + ".my.pcm"): os.remove(f)
    # the RTL case
    pre = os.path.join("p", name)
    gargs = ["--first", "0", "--play"] + (["--dsd-native"] if out == "native" else ["--dsd-rate", out])
    g = subprocess.run([difffuzz.GEN, base + ".wv", pre] + gargs, cwd=ROOT, capture_output=True, text=True)
    open(os.path.join(ROOT, pre + ".gen.log"), "w").write(g.stdout + g.stderr)
    if g.returncode or "ERROR" in g.stdout:
        return meta, "GENERATOR REFUSED " + ((g.stdout + g.stderr).strip().splitlines() or ["?"])[-1][:200]
    info = verify.info_of(name)
    if int(info["len"]) > MAX_STREAM or int(info["nblk"]) > MAX_BLOCKS:
        return meta, f"TOO BIG FOR THE TESTBENCH ({info['len']} bytes, {info['nblk']} blocks)"
    meta["board"] = "u" if (mult <= 128 and out in ("44100", "88200")) else "e"
    json.dump(meta, open(os.path.join(ROOT, pre + ".dsz.json"), "w"))
    return meta, "GENERATED " + meta["ref"]


def cases():
    return sorted(n[:-9] for n in os.listdir(P) if n.startswith("dsz_") and n.endswith(".dsz.json"))


def cmd_gen(a):
    t = tools()
    for k in range(a.first, a.first + a.n):
        meta, msg = make_case(a.seed, k, t)
        print(f"{meta['name']}: {msg}  [DSD{meta['mult']} {'stereo' if meta['ch'] == 2 else 'mono'} {meta['rel']}, {meta['bytes']} B/ch, "
              f"{'/'.join(meta['kinds'])}, {' '.join(meta['opts']) or 'default'}{', raw ' + str(meta.get('raw_blocks')) if meta['rawify'] else ''}"
              f", out {meta['out']}{', ' + meta['board'] if 'board' in meta else ''}]", flush=True)


def cmd_run(a):
    if not shutil.which("verilator_coverage"):
        sys.exit("verilator_coverage not on PATH (OSS CAD Suite: export PATH=/opt/oss26/oss-cad-suite/bin:$PATH)")
    done = set()
    if os.path.exists(RESULTS): done = {l.split(":")[0] for l in open(RESULTS) if ": " in l}
    todo = [c for c in cases() if c not in done]
    # the quick ULX3S cases first
    todo.sort(key=lambda c: json.load(open(os.path.join(P, c + ".dsz.json")))["board"] != "u")
    print(f"{len(todo)} cases to run", flush=True)
    from concurrent.futures import ThreadPoolExecutor
    pending = []
    def one(c):
        b = json.load(open(os.path.join(P, c + ".dsz.json")))["board"]
        return f"{verify.run_case(b, c)} [{b}]"
    with ThreadPoolExecutor(a.jobs) as ex, open(RESULTS, "a") as rf:
        for c, line in zip(todo, ex.map(one, todo)):
            print(line, flush=True); rf.write(line + "\n"); rf.flush()
            pending.append(c)
            if len(pending) >= 10: fold(pending); pending = []
    fold(pending)


def fold(names):
    for b in ("u", "e"):
        dats = [p for p in (os.path.join(verify.BUILD, f"cov_{b}_{n}.dat") for n in names) if os.path.exists(p)]
        if not dats: continue
        allf = os.path.join(verify.BUILD, f"cov_{b}_dszall.dat"); tmp = allf + ".tmp"
        r = subprocess.run(["verilator_coverage", "--write", tmp] + ([allf] if os.path.exists(allf) else []) + dats, capture_output=True, text=True)
        if r.returncode == 0:
            os.replace(tmp, allf)
            for p in dats: os.remove(p)


def cmd_report(a):
    res = {l.split(":")[0]: l.strip() for l in open(RESULTS)} if os.path.exists(RESULTS) else {}
    n = {"PASS": 0, "FAIL": 0, "other": 0}; refbad = 0
    for c in cases():
        meta = json.load(open(os.path.join(P, c + ".dsz.json")))
        if "MISMATCH" in meta["ref"]: refbad += 1; print(f"{c}: reference: {meta['ref']}  {meta}")
        r = res.get(c)
        if r is None: continue
        k = "PASS" if ": PASS" in r else "FAIL" if ": FAIL" in r else "other"
        n[k] += 1
        if k != "PASS": print(f"{r}\n    {meta}")
    print(f"{len(cases())} cases; RTL: {n['PASS']} pass, {n['FAIL']} fail, {n['other']} other; dsd_ref vs libwavpack: {refbad} mismatching")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    g = sp.add_parser("gen"); g.add_argument("n", type=int); g.add_argument("--seed", type=int, default=1); g.add_argument("--first", type=int, default=0)
    r = sp.add_parser("run"); r.add_argument("--jobs", type=int, default=2)
    sp.add_parser("report")
    a = ap.parse_args()
    {"gen": cmd_gen, "run": cmd_run, "report": cmd_report}[a.cmd](a)


if __name__ == "__main__":
    main()
