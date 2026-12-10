#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""difffuzz.py -- differential fuzzing of the decoder.

Each case is a random, valid WavPack file: random audio (tones, noise, silence, clipping, DC, identical / inverted / silent
channels), a random format (8 to 32 bits, float, 1 to 6 channels, a rate the ULX3S models play) and random encoder options
(-f / -h / -hh, -x0..6, hybrid bitrates with or without a .wvc, -s noise shaping, -j0/-j1, --cross-decorr, odd block sizes,
--pre-quantize), made with the real WavPack encoder. Two checks per case:
  1. the C model (the generator's prediction, common/c, the tiny decoder) against the real decoder (wvunpack -r);
  2. the RTL (the ULX3S pin-level testbench, Verilator coverage models of verify.py) against the C model, every output sample
     and every block record: verify.py's run_case.
So the RTL is checked, through the C model, against the reference decoder, on files nobody wrote by hand; the runs also add to
the coverage data (build_cov/cov_u_dfz_*.dat, merged by verify.py cov report).

  python3 common/sim/difffuzz.py gen  N [--seed S]       make N cases (p/dfz_S_K.*; the .wv files in build_dfz/)
  python3 common/sim/difffuzz.py run  [--jobs 2]         RTL for the cases not yet run (resumable: build_cov/results_dfz.txt)
  python3 common/sim/difffuzz.py report                  totals, and the failing cases with their encoder options
The encoder and decoder are found on PATH, else in $WAVPACK_BIN (wavpack, wvunpack). Needs verify.py cov build first.
"""
import argparse, json, math, os, random, shutil, struct, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import verify

ROOT = verify.ROOT
P = os.path.join(ROOT, "p")
WORK = os.path.join(ROOT, "build_dfz")
RESULTS = os.path.join(verify.BUILD, "results_dfz.txt")
GEN = os.path.join(ROOT, "build_gen", "wv_stream_gen5")
RATES = [44100, 48000, 96000, 22050, 88200, 24000, 32000, 16000]
MAX_STREAM = 30000       # the testbench sends blind (no flow control): stay well inside the FPGA's data credit
MAX_BLOCKS = 28          # ... and the descriptor queue (32)


def tool(name):
    p = shutil.which(name)
    if p: return p
    d = os.environ.get("WAVPACK_BIN", ".")
    p = os.path.join(d, name)
    if os.path.exists(p): return p
    sys.exit(f"{name} not found (PATH or $WAVPACK_BIN)")


# ---------------------------------------------------------------------------------------------------------------------------
# audio
def audio(r, n, ch, bits, flt):
    """n frames x ch channels: floats in about [-1, 1] (some cases beyond), as a list of frames"""
    def sig():
        kind = r.choice(["sine", "sine", "noise", "square", "walk", "silence", "chirp", "full", "dc", "tiny"])
        a = r.choice([1.0, 0.9, 0.5, 0.1, 0.01, 1e-4]) if kind != "full" else 1.0
        f = r.uniform(0.0005, 0.4)
        s, v = [], 0.0
        for i in range(n):
            if kind == "sine": x = math.sin(i * f * 2 * math.pi)
            elif kind == "noise": x = r.uniform(-1, 1)
            elif kind == "square": x = 1.0 if (i * f) % 1 < 0.5 else -1.0
            elif kind == "walk": v = max(-1.0, min(1.0, v + r.uniform(-0.05, 0.05))); x = v
            elif kind == "silence": x = 0.0
            elif kind == "chirp": x = math.sin(i * i * f * 1e-4)
            elif kind == "full": x = r.choice([-1.0, 1.0, 0.999, -0.999])
            elif kind == "dc": x = 0.7
            else: x = r.choice([0.0, 1.0, -1.0]) * 2.0 ** -(bits - 2)
            s.append(a * x)
        # a silent stretch now and then
        if r.random() < 0.3:
            b0 = r.randrange(n); b1 = min(n, b0 + r.randrange(n // 2 + 1))
            for i in range(b0, b1): s[i] = 0.0
        return s
    first = sig()
    chans = [first]
    for c in range(1, ch):
        k = r.random()
        if k < 0.2: chans.append(list(first))                      # identical (false stereo)
        elif k < 0.3: chans.append([-x for x in first])             # inverted
        elif k < 0.4: chans.append([0.0] * n)                       # silent
        elif k < 0.6: chans.append([0.7 * x + 0.3 * y for x, y in zip(first, sig())])   # correlated
        else: chans.append(sig())
    frames = list(zip(*chans))
    if flt and r.random() < 0.3:                                    # floats beyond full scale, tiny values, exact zeros
        fr = [list(f) for f in frames]
        for _ in range(r.randrange(1, 20)):
            i = r.randrange(n); c = r.randrange(ch)
            fr[i][c] = r.choice([1.5, -2.0, 3.0e-30, -1.0e-38, 0.0, 1.0, -1.0, 100.0])
        frames = fr
    return frames


def pcm_bytes(frames, bits, flt):
    out = bytearray()
    if flt:
        for f in frames:
            for x in f: out += struct.pack("<f", x)
        return bytes(out)
    cb = (bits + 7) // 8
    m = (1 << (bits - 1)) - 1
    for f in frames:
        for x in f:
            v = max(-m - 1, min(m, int(round(x * m))))
            if bits <= 8: out.append((v + 128) & 255)                  # 8-bit raw PCM is unsigned
            else: out += (v << (cb * 8 - bits)).to_bytes(cb, "little", signed=True)   # left-justified in its container
    return bytes(out)


# ---------------------------------------------------------------------------------------------------------------------------
# one case
def options(r, ch, flt):
    o = []
    mode = r.choice(["", "", "-f", "-h", "-hh"])
    if mode: o.append(mode)
    if r.random() < 0.5: o.append(f"-x{r.randrange(0, 7)}")
    hybrid = r.random() < 0.45
    wvc = False
    if hybrid:
        o.append("-b" + r.choice(["2.2", "2.5", "3", "3.5", "4", "5", "6", "8", "128", "256", "384"]))
        if r.random() < 0.5: o.append("-c"); wvc = True
        if r.random() < 0.3: o.append("-s" + r.choice(["0", "0.5", "1", "-0.5", "-1"]))
        elif r.random() < 0.2: o.append("--use-dns")            # (not with -s: the encoder refuses the pair)
    if ch >= 2 and r.random() < 0.3: o.append(r.choice(["-j0", "-j1"]))
    if r.random() < 0.15: o.append("--cross-decorr")
    if r.random() < 0.5: o.append(f"--blocksize={r.choice([128, 300, 512, 1000, 2048, 4096, 8000, 22050])}")
    if not flt and r.random() < 0.1: o.append(f"--pre-quantize={r.choice([8, 12, 16, 20])}")
    return o, wvc


def make_case(seed, k, gen):
    r = random.Random(seed * 100003 + k)
    name = f"dfz_{seed}_{k}"
    flt = r.random() < 0.12
    bits = 32 if flt else r.choice([8, 12, 16, 16, 16, 20, 24, 24, 32])
    ch = r.choice([1, 2, 2, 2, 2, 3, 4, 6]) if r.random() < 0.9 else 2
    rate = r.choice(RATES)
    n = r.choice([300, 1000, 2000, 4000, 8000])
    opts, wvc = options(r, ch, flt)
    os.makedirs(WORK, exist_ok=True)
    base = os.path.join(WORK, name)
    open(base + ".raw", "wb").write(pcm_bytes(audio(r, n, ch, bits, flt), bits, flt))
    spec = f"--raw-pcm={rate},{bits}{'f' if flt else ''},{ch}"
    for ext in (".wv", ".wvc"):
        if os.path.exists(base + ext): os.remove(base + ext)
    e = subprocess.run([tool("wavpack"), "-q", "-y", spec] + opts + [base + ".raw", "-o", base + ".wv"], capture_output=True, text=True)
    os.remove(base + ".raw")
    meta = dict(name=name, bits=bits, flt=flt, ch=ch, rate=rate, frames=n, opts=opts, wvc=wvc)
    if e.returncode or not os.path.exists(base + ".wv"):
        return meta, f"ENCODER FAILED {e.stderr.strip()[-200:]}"
    d = subprocess.run([tool("wvunpack"), "-q", "-y", "-r", base + ".wv", "-o", base + ".ref"], capture_output=True, text=True)
    ref_err = d.returncode != 0
    if ref_err:         # the encoder wrote a block its own decoder rejects (seen with -b2 -s-1 on full-scale noise):
        meta["reference"] = d.stderr.strip()[-200:]       # the RTL is still checked against the model, which must flag it too
    pre = os.path.join("p", name)
    g = subprocess.run([gen, base + ".wv", pre, "--first", "0", "--play"] + (["--wvc"] if wvc else []), cwd=ROOT, capture_output=True, text=True)
    open(os.path.join(ROOT, pre + ".gen.log"), "w").write(g.stdout + g.stderr)
    if g.returncode or "ERROR" in g.stdout:
        return meta, "GENERATOR REFUSED " + (g.stdout + g.stderr).strip().splitlines()[-1][:200] if (g.stdout + g.stderr).strip() else "GENERATOR FAILED"
    info = verify.info_of(name)
    if int(info["len"]) > MAX_STREAM or int(info["nblk"]) > MAX_BLOCKS:
        return meta, f"TOO BIG FOR THE TESTBENCH ({info['len']} bytes, {info['nblk']} blocks)"
    # check 1: the C model's output words against the reference decoder
    if ref_err:
        blk = [int(x, 16) for x in open(os.path.join(ROOT, pre + ".blk.hex")).read().split()]
        flagged = sum(1 for i in range(1, len(blk), 4) if blk[i] & 0x06)
        msg = f"REFERENCE REPORTS DAMAGE ({meta['reference'][-60:]}); the model flags {flagged} block(s)"
    else:
        msg = check_model(base + ".ref", os.path.join(ROOT, pre), info, bits, flt, ch, wvc or not ("-b" in " ".join(opts)))
    meta["model"] = msg
    json.dump(meta, open(os.path.join(ROOT, pre + ".dfz.json"), "w"))
    return meta, "GENERATED " + msg


def check_model(ref_path, pre, info, bits, flt, ch, lossless):
    """the generator's expected output words (what the testbench checks the RTL against) vs wvunpack -r of the same file.
    32-bit integer and float files play as 24-bit by design (the extended-bits stream, ID_WVX_BITSTREAM, is not decoded): a word
    that differs from the reference only by low bits the model leaves out counts as "24-bit limited", not as a mismatch."""
    out = [int(x, 16) for x in open(pre + ".out.hex").read().split()][: int(info["nout"])]
    raw = open(ref_path, "rb").read()
    wpf = int(info["wpf"])
    cb = 4 if flt else (bits + 7) // 8
    nfr = len(raw) // (cb * ch)
    exp = []                        # (exact reference word, the words a 24-bit-limited decode may give)
    for i in range(nfr):
        for c in (range(min(ch, wpf)) if wpf <= ch else [0] * wpf):
            p = (i * ch + c) * cb
            if flt:
                x = struct.unpack("<f", raw[p:p + 4])[0]
                if math.isnan(x) or math.isinf(x):
                    exp.append((None, set())); continue
                m = math.floor(min(abs(x), 2.0 ** 9) * (1 << 23))
                ok = set()
                fl = math.floor(max(-2.0 ** 9, min(2.0 ** 9, x)) * (1 << 23))     # the model shifts right arithmetically (floor)
                for k in range(0, 24):
                    for v in ((m >> k) << k if x >= 0 else -((m >> k) << k), (fl >> k) << k):
                        ok.add(max(-(1 << 23), min((1 << 23) - 1, v)) & 0xFFFFFFFF)
                v = -m if x < 0 else m
                exp.append((max(-(1 << 23), min((1 << 23) - 1, v)) & 0xFFFFFFFF, ok))
            elif cb == 1:
                exp.append(((raw[p] - 128) & 0xFFFFFFFF, set()))
            else:
                v = int.from_bytes(raw[p:p + cb], "little", signed=True)
                ok = {(v & ~((1 << k) - 1)) & 0xFFFFFFFF for k in range(1, 9)} if cb == 4 else set()
                exp.append((v & 0xFFFFFFFF, ok))
    if len(exp) != len(out):
        return f"MODEL MISMATCH: model {len(out)} words, reference {len(exp)}"
    bad, limited = [], 0
    for i, (a, (b, ok)) in enumerate(zip(out, exp)):
        if b is None or a == b: continue
        if a in ok: limited += 1
        else: bad.append(i)
    if bad:
        i = bad[0]
        return f"MODEL MISMATCH: {len(bad)} of {len(out)} words, first at {i}: model {out[i]:08x} reference {exp[i][0]:08x}"
    return "model = reference" + (f" ({limited} words 24-bit limited)" if limited else "")


# ---------------------------------------------------------------------------------------------------------------------------
def cmd_gen(a):
    gen = GEN if os.path.exists(GEN) else sys.exit("build the generator first (python3 common/sim/gen_m5_cases.py --cc gcc s12)")
    for k in range(a.first, a.first + a.n):
        meta, msg = make_case(a.seed, k, gen)
        print(f"{meta['name']}: {msg}  [{meta['bits']}{'f' if meta['flt'] else ''} bit, {meta['ch']} ch, {meta['rate']} Hz, "
              f"{meta['frames']} frames, {' '.join(meta['opts'])}]", flush=True)


def cases():
    return sorted(n[:-9] for n in os.listdir(P) if n.startswith("dfz_") and n.endswith(".dfz.json"))


def cmd_run(a):
    done = set()
    if os.path.exists(RESULTS):
        done = {l.split(":")[0] for l in open(RESULTS) if ": " in l}
    todo = [c for c in cases() if c not in done]
    print(f"{len(todo)} cases to run", flush=True)
    from concurrent.futures import ThreadPoolExecutor
    pending = []
    with ThreadPoolExecutor(a.jobs) as ex, open(RESULTS, "a") as rf:
        for c, line in zip(todo, ex.map(lambda c: verify.run_case("u", c), todo)):
            print(line, flush=True); rf.write(line + "\n"); rf.flush()
            pending.append(c)
            if len(pending) >= 20:
                fold(pending); pending = []
    fold(pending)


def fold(names):
    """each run's coverage file is ~18 MB: fold them into one (build_cov/cov_u_dfzall.dat; verify.py cov report reads it like
    the others), or a few hundred cases fill the disk"""
    dats = [p for p in (os.path.join(verify.BUILD, f"cov_u_{n}.dat") for n in names) if os.path.exists(p)]
    if not dats: return
    allf = os.path.join(verify.BUILD, "cov_u_dfzall.dat"); tmp = allf + ".tmp"
    r = subprocess.run(["verilator_coverage", "--write", tmp] + ([allf] if os.path.exists(allf) else []) + dats, capture_output=True, text=True)
    if r.returncode == 0:
        os.replace(tmp, allf)
        for p in dats: os.remove(p)
    else:
        print("coverage fold failed:", r.stderr[-300:], flush=True)


def cmd_report(a):
    res = {l.split(":")[0]: l.strip() for l in open(RESULTS)} if os.path.exists(RESULTS) else {}
    n = {"PASS": 0, "FAIL": 0, "other": 0}; model_bad = 0
    for c in cases():
        meta = json.load(open(os.path.join(P, c + ".dfz.json")))
        if "MISMATCH" in meta.get("model", ""):
            model_bad += 1; print(f"{c}: {meta['model']}  {meta}")
        r = res.get(c)
        if r is None: continue
        k = "PASS" if ": PASS" in r else "FAIL" if ": FAIL" in r else "other"
        n[k] += 1
        if k != "PASS": print(f"{r}\n    {meta}")
    print(f"{len(cases())} cases; RTL: {n['PASS']} pass, {n['FAIL']} fail, {n['other']} other; C model vs reference: {model_bad} mismatching")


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
