#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""wvc_matrix.py -- checks the C model's hybrid lossless (.wv + .wvc) decoding against WavPack itself over a matrix of
generated files. For each source x encoder setting: encode with `wavpack`, decode with `wvunpack --raw`
(the reference), decode with `wvc_check` (the model, in 512-frame or random-size chunks) and compare every sample of the
first two channels; for 32-bit integer and float sources (the model, like the FPGA, gives 24-bit values) only the block
CRCs are compared (the .wvc CRC covers the lossless integer values). Damaged-.wvc cases check that the model falls back to
lossy for exactly the blocks the library does (the outputs must still be identical).

  python3 common/tools/wvc_matrix.py --wavpack PATH/wavpack --wvunpack PATH/wvunpack --check PATH/wvc_check --out DIR
         [--music A.wav B.wav ...] [--quick]

Sources are synthetic (numpy) unless --music adds WAV files (16- or 24-bit PCM). Exit status 1 if any case fails.
"""
import argparse, os, subprocess, sys, wave, random
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--wavpack", required=True); ap.add_argument("--wvunpack", required=True); ap.add_argument("--check", required=True)
ap.add_argument("--out", required=True); ap.add_argument("--music", nargs="*", default=[]); ap.add_argument("--quick", action="store_true")
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)
rng = np.random.default_rng(2026)

# ---------------------------------------------------------------- sources: (name, int array [n, ch] or float, rate, bits, kind)
def musicish(n, rate, ch=2, seed=1):
    r = np.random.default_rng(seed); t = np.arange(n) / rate; x = np.zeros((n, ch))
    for k in range(12):
        f = r.uniform(60, min(8000, rate / 2.5)); env = 0.5 + 0.5 * np.sin(2 * np.pi * r.uniform(0.2, 2) * t + r.uniform(0, 6))
        for c in range(ch):
            x[:, c] += env * np.sin(2 * np.pi * f * (1 + 0.002 * c) * t + r.uniform(0, 6)) / (k + 1)
    x += 0.02 * r.standard_normal((n, ch))
    return x / np.max(np.abs(x))

def q(x, bits, scale=0.9):
    m = (1 << (bits - 1)) - 1
    return np.clip(np.round(x * scale * m), -m - 1, m).astype(np.int64)

SEC = 2.0 if a.quick else 4.0
src = []
def add(name, data, rate, bits, kind="int"):
    src.append((name, data, rate, bits, kind))
n44 = int(SEC * 44100)
m = musicish(n44, 44100)
add("m16", q(m, 16), 44100, 16)
add("m8_22k", q(musicish(int(SEC * 22050), 22050), 8), 22050, 8)
add("m12", q(m, 12), 44100, 12)
add("m20_48k", q(musicish(int(SEC * 48000), 48000, seed=2), 20), 48000, 20)
add("m24_96k", q(musicish(int(SEC * 96000), 96000, seed=3), 24), 96000, 24)
add("m24_192k", q(musicish(int(SEC * 192000), 192000, seed=4), 24), 192000, 24)
add("mono16_11k", q(musicish(int(SEC * 11025), 11025, ch=1, seed=5), 16), 11025, 16)
add("mono24", q(musicish(n44, 44100, ch=1, seed=6), 24), 44100, 24)
add("fstereo16", np.repeat(q(m[:, :1], 16), 2, axis=1), 44100, 16)
add("loud16", np.clip(np.round(m * 1.6 * 32767), -32768, 32767).astype(np.int64), 44100, 16)        # hard clipping
add("noise24", q(rng.uniform(-1, 1, (n44, 2)), 24, 0.99), 44100, 24)
burst = np.zeros((n44, 2)); seg = n44 // 8
for k in range(0, 8, 2): burst[k * seg:(k + 1) * seg] = m[k * seg:(k + 1) * seg]
add("bursts16", q(burst, 16), 44100, 16)                                                            # zero runs
add("f32", (m * 0.8).astype(np.float32), 44100, 32, "float")
add("i32", (q(m, 24) << 8) + rng.integers(0, 256, (n44, 2)), 44100, 32, "int32")
add("ch6_16", q(musicish(n44, 44100, ch=6, seed=7), 16), 44100, 16)
for f in a.music:
    w = wave.open(f); nb = w.getsampwidth(); ch = w.getnchannels(); rate = w.getframerate()
    raw = w.readframes(min(w.getnframes(), int(SEC * rate))); w.close()
    if nb == 2: d = np.frombuffer(raw, "<i2").astype(np.int64)
    elif nb == 3: b = np.frombuffer(raw, np.uint8).reshape(-1, 3); d = (b[:, 0].astype(np.int64) | (b[:, 1].astype(np.int64) << 8) | (b[:, 2].astype(np.int64) << 16)); d = np.where(d >= 1 << 23, d - (1 << 24), d)
    else: continue
    add("music_" + os.path.splitext(os.path.basename(f))[0], d.reshape(-1, ch), rate, nb * 8)

def container(bits): return 1 if bits <= 8 else 2 if bits <= 16 else 3 if bits <= 24 else 4

def write_raw(path, data, bits, kind):
    if kind == "float": open(path, "wb").write(data.astype("<f4").tobytes()); return
    cb = container(bits); d = data.astype(np.int64)
    if cb == 1: open(path, "wb").write((d + 128).astype(np.uint8).tobytes()); return
    if bits not in (8, 16, 24, 32): d = d << (cb * 8 - bits)        # left-justified in the container, as WAV
    b = np.zeros(d.shape + (cb,), np.uint8)
    for i in range(cb): b[..., i] = (d >> (8 * i)) & 0xff
    open(path, "wb").write(b.tobytes())

# ---------------------------------------------------------------- encoder settings
SETS = ["-b24", "-b128", "-b3", "-b2.5 -x4", "-b256 -hh -x6", "-b512 -f", "-b1024", "-b320 -s0", "-b320 -s0.5", "-b320 -s-0.5",
        "-b320 -s1", "-b320 --use-dns", "-b320 -j0", "-b320 -j1", "-b320 --blocksize=333", "-b320 -h -x3", "-b200 -hh --cross-decorr"]
if a.quick: SETS = ["-b128", "-b3", "-b256 -hh -x6", "-b320 -s-0.5", "-b320 -j0", "-b200 -hh --cross-decorr"]

def run(cmd):
    r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True); return r.returncode, r.stdout

fails = []; ncase = 0; rows = []; lossy_rows = []
for name, data, rate, bits, kind in src:
    ch = data.shape[1]; raw = os.path.join(a.out, name + ".pcm")
    write_raw(raw, data, bits, kind)
    fmt = "%d,%d%s,%d,le" % (rate, bits, "f" if kind == "float" else "s" if bits > 8 else "u", ch)
    for s in SETS:
        for corr in (["-c"] if ch == 1 else ["-c", "-cc"]):
            tag = "%s %s %s" % (name, s, corr); base = os.path.join(a.out, "%s_%s%s" % (name, s.replace(" ", "").replace("=", "").replace("-", "_"), corr.replace("-", "_")))
            rc, out = run([a.wavpack, "-q", "-y", "--raw-pcm=" + fmt] + s.split() + [corr, raw, "-o", base + ".wv"])
            if rc != 0: rows.append((tag, "ENCODE FAILED " + out.strip().splitlines()[-1][:60])); continue
            ncase += 1
            rc, out = run([a.wvunpack, "-q", "-y", "--raw", base + ".wv", "-o", base + ".ref"])
            chunk = random.Random(tag).choice(["512", "rand", "4096", "64"])
            cmd = [a.check, base + ".wv", "--chunk", chunk]
            if kind == "int": cmd += ["--ref", base + ".ref", "--ref-bytes", str(container(bits)), "--ref-chans", str(ch)]
            if kind == "int32": cmd += ["--ref", base + ".ref", "--ref-bytes", "4", "--ref-chans", str(ch), "--ref-shift", "8"]
            if kind == "float": cmd += ["--dump", base + ".mdl"]
            rc, out = run(cmd)
            ok = rc == 0 and "CRC errors 0" in out and "no .wvc block 0, damaged .wvc block 0" in out
            if kind == "float":         # the model's float output must equal its decode of a lossless file in the same mode
                modes = [o for o in s.split() if o in ("-f", "-h", "-hh") or o.startswith("-x") or o.startswith("--blocksize")]   # float coding is chosen per block
                lb = os.path.join(a.out, "%s_lossless%s" % (name, "".join(modes).replace("-", "_")))
                if not os.path.exists(lb + ".mdl"):
                    run([a.wavpack, "-q", "-y", "--raw-pcm=" + fmt] + modes + [raw, "-o", lb + ".wv"])
                    run([a.check, lb + ".wv", "--no-wvc", "--dump", lb + ".mdl"])
                same = open(lb + ".mdl", "rb").read() == open(base + ".mdl", "rb").read()
                ok = ok and same; out = out.strip() + ("; = lossless decode" if same else "; DIFFERS from the lossless decode")
            rows.append((tag, ("ok   " if ok else "FAIL ") + "chunk %-4s " % chunk + out.strip().split(": ", 1)[-1]))
            if not ok: fails.append(tag)
            # the lossy decode (the .wv alone) against WavPack's own lossy decode: information (the model's existing path)
            lossy_dir = os.path.join(a.out, "lossy"); os.makedirs(lossy_dir, exist_ok=True); lw = os.path.join(lossy_dir, os.path.basename(base) + ".wv")
            if not os.path.exists(lw): os.link(base + ".wv", lw)
            run([a.wvunpack, "-q", "-y", "--raw", lw, "-o", lw + ".ref"])
            lc = [a.check, base + ".wv", "--no-wvc"]
            if kind == "int": lc += ["--ref", lw + ".ref", "--ref-bytes", str(container(bits)), "--ref-chans", str(ch)]
            if kind == "int32": lc += ["--ref", lw + ".ref", "--ref-bytes", "4", "--ref-chans", str(ch), "--ref-shift", "8"]
            if kind != "float":
                rc2, out2 = run(lc); lossy_rows.append((tag, out2.strip().split("; vs reference: ")[-1]))
            for f in (base + ".ref", lw + ".ref", base + ".mdl"):
                if os.path.exists(f): os.remove(f)

# ---------------------------------------------------------------- damaged / missing correction data: the fallback
def blocks(d):
    pos = 0
    while pos + 32 <= len(d):
        if d[pos:pos + 4] != b"wvpk": pos += 1; continue
        ck = int.from_bytes(d[pos + 4:pos + 8], "little"); yield pos, ck + 8; pos += ck + 8
for name in ("m16", "m24_96k"):
    s = "-b256 -hh -x6"; base = os.path.join(a.out, "%s_damaged" % name); raw = os.path.join(a.out, name + ".pcm")
    bits = 16 if name == "m16" else 24; rate = 44100 if name == "m16" else 96000
    run([a.wavpack, "-q", "-y", "--raw-pcm=%d,%ds,2,le" % (rate, bits), "--blocksize=4410", "-b256", "-hh", "-x6", "-c", raw, "-o", base + ".wv"])
    wvc = bytearray(open(base + ".wvc", "rb").read()); bl = list(blocks(wvc))
    variants = {
        "flipped byte in .wvc block 3": lambda w: (w.__setitem__(bl[3][0] + bl[3][1] // 2, w[bl[3][0] + bl[3][1] // 2] ^ 0x5a), w)[1],
        ".wvc block 5 removed": lambda w: w[:bl[5][0]] + w[bl[5][0] + bl[5][1]:],
        ".wvc cut after block 10": lambda w: w[:bl[10][0] + 40],
    }
    for vname, fn in variants.items():
        ncase += 1; vb = base + "_" + vname.split()[0].replace(".", "") + vname.split()[-1]
        os.link(base + ".wv", vb + ".wv") if not os.path.exists(vb + ".wv") else None
        open(vb + ".wvc", "wb").write(bytes(fn(bytearray(wvc))))
        run([a.wvunpack, "-q", "-y", "--raw", vb + ".wv", "-o", vb + ".ref"])
        rc, out = run([a.check, vb + ".wv", "--ref", vb + ".ref", "--ref-bytes", str(container(bits)), "--ref-chans", "2"])
        lossy_used = "no .wvc block 0, damaged .wvc block 0" not in out
        ok = "vs reference: identical" in out and lossy_used     # identical to the library's own fallback, and a fallback happened
        rows.append(("%s %s" % (name, vname), ("ok   " if ok else "FAIL ") + out.strip().split(": ", 1)[-1]))
        if not ok: fails.append(name + " " + vname)
        if os.path.exists(vb + ".ref"): os.remove(vb + ".ref")

for t, r in rows: print("%-42s %s" % (t, r))
nl = sum(1 for _, r in lossy_rows if not r.startswith("identical"))
print("\nlossy decode (the .wv alone) vs WavPack: %d of %d identical" % (len(lossy_rows) - nl, len(lossy_rows)))
for t, r in lossy_rows:
    if not r.startswith("identical"): print("  lossy differs: %-42s %s" % (t, r))
print("\n%d cases, %d failed%s" % (ncase, len(fails), (": " + ", ".join(fails)) if fails else ""))
sys.exit(1 if fails else 0)
