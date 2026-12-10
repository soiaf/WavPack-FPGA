#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""mk_wvc_testfiles.py -- the short hybrid + correction test pairs in testfiles/wvc/.
Synthetic music-like signals (seeded, so the files are reproducible with the same WavPack version), each pair chosen to reach
one part of the lossless decoder: noise shaping (dynamic, none, negative = the IIR variant), CROSS_DECORR (-cc: terms -1 / -2),
mono, false stereo, joint / independent stereo, float, 24-bit 96 kHz.

  python3 common/tools/mk_wvc_testfiles.py --wavpack PATH/wavpack [--out testfiles/wvc]
"""
import argparse, os, subprocess
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--wavpack", required=True); ap.add_argument("--out", default=os.path.join("testfiles", "wvc"))
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)

def musicish(n, rate, ch=2, seed=1):
    r = np.random.default_rng(seed); t = np.arange(n) / rate; x = np.zeros((n, ch))
    for k in range(12):
        f = r.uniform(60, min(8000, rate / 2.5)); env = 0.5 + 0.5 * np.sin(2 * np.pi * r.uniform(0.2, 2) * t + r.uniform(0, 6))
        for c in range(ch):
            x[:, c] += env * np.sin(2 * np.pi * f * (1 + 0.002 * c) * t + r.uniform(0, 6)) / (k + 1)
    x += 0.02 * r.standard_normal((n, ch))
    return x / np.max(np.abs(x))

def pcm(x, bits):
    m = (1 << (bits - 1)) - 1
    d = np.clip(np.round(x * 0.9 * m), -m - 1, m).astype(np.int64)
    cb = (bits + 7) // 8; b = np.zeros(d.shape + (cb,), np.uint8)
    for i in range(cb): b[..., i] = (d >> (8 * i)) & 0xff
    return b.tobytes()

SEC = 0.6
files = [   # name, rate, bits, channels, kind, encoder options
    ("st16_dns",    44100, 16, 2, "int", "-b256 -c"),                       # dynamic noise shaping (the default), joint stereo
    ("st16_cc_hh",  44100, 16, 2, "int", "-b200 -hh -x4 -cc"),              # CROSS_DECORR: terms -1 / -2 in most blocks
    ("st16_s0_j0",  44100, 16, 2, "int", "-b320 -s0 -j0 -c"),               # no noise shaping, independent stereo
    ("st16_sneg",   44100, 16, 2, "int", "-b320 -s-0.5 -c"),                # negative shaping: the NEW_SHAPING (IIR) variant
    ("mono16",      44100, 16, 1, "int", "-b128 -hh -c"),                   # mono, term 18
    ("fstereo16",   44100, 16, 2, "fst", "-b256 -c"),                       # false stereo (identical channels)
    ("st24_96k_cc", 96000, 24, 2, "int", "-b1024 -hh -cc"),                 # 24-bit 96 kHz, cross decorrelation with terms -1 / -2
    ("f32",         44100, 32, 2, "flt", "-b256 -c"),                       # float (played as 24-bit)
]
for name, rate, bits, ch, kind, opts in files:
    n = int(SEC * rate); x = musicish(n, rate, ch=1 if kind == "fst" else ch, seed=sum(map(ord, name)))
    if kind == "fst": x = np.repeat(x, 2, axis=1)
    raw = os.path.join(a.out, name + ".pcm")
    if kind == "flt": open(raw, "wb").write((x * 0.8).astype("<f4").tobytes()); fmt = "%d,32f,%d,le" % (rate, ch)
    else: open(raw, "wb").write(pcm(x, bits)); fmt = "%d,%ds,%d,le" % (rate, bits, ch)
    out = os.path.join(a.out, name + ".wv")
    subprocess.run([a.wavpack, "-q", "-y", "--raw-pcm=" + fmt, "--blocksize=4410"] + opts.split() + [raw, "-o", out], check=True)
    os.remove(raw)
    print("%-12s %-22s %7d + %7d bytes" % (name, opts, os.path.getsize(out), os.path.getsize(out + "c")))

# st16_dmg2: st16_dns with one byte of the third .wvc block flipped (its block checksum fails): that block plays lossy
# between lossless ones (case wvc_dmg: a block without the correction extension must not touch FIFO 2)
import shutil, struct
d = bytearray(open(os.path.join(a.out, "st16_dns.wvc"), "rb").read()); offs = []; i = 0
while i < len(d) - 32:
    if d[i:i + 4] == b"wvpk": n = struct.unpack("<I", d[i + 4:i + 8])[0] + 8; offs.append((i, n)); i += n
    else: i += 1
o, n = offs[2]; d[o + n // 2] ^= 0x10
open(os.path.join(a.out, "st16_dmg2.wvc"), "wb").write(d); shutil.copy(os.path.join(a.out, "st16_dns.wv"), os.path.join(a.out, "st16_dmg2.wv"))
print("st16_dmg2    (st16_dns, third .wvc block damaged)")
