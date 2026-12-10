#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""check_hdmi_dec.py -- checks hdmi_dec_out.txt (tb_hdmi_dec.v): the divider expected for the rate and the screen's mask, the
output samples bit-exact against a model of the two half-band stages (same coefficients, rounding, saturation, 64 silent outputs
per started stage), and the levels: the in-band tone kept within 0.01 dB, a tone above the new Nyquist rate attenuated by at least
80 dB.  python3 check_hdmi_dec.py [file] [--expect-div D]"""
import sys, math
args = [a for a in sys.argv[1:] if not a.startswith("--")]
fn = args[0] if args else "hdmi_dec_out.txt"
exp_div = int(sys.argv[sys.argv.index("--expect-div") + 1]) if "--expect-div" in sys.argv else None
CO = [41672, -13758, 8098, -5620, 4206, -3279, 2617, -2118, 1727, -1413, 1156, -944, 767, -620, 498, -396, 312, -243, 187, -142,
      106, -77, 55, -39, 26, -17, 11, -7, 4, -2, 1, 0]
def sat(a):
    r = (a + 65536) >> 17
    return max(-8388608, min(8388607, r))
def stage(x):
    y = []
    for m in range(len(x) // 2):
        nw = 2 * m + 1
        if nw < 126: acc = None
        out = []
        for ch in range(2):
            a = 0
            for k in range(32):
                i1, i2 = nw - (62 - 2 * k), nw - (64 + 2 * k)
                v1 = x[i1][ch] if i1 >= 0 else 0
                v2 = x[i2][ch] if i2 >= 0 else 0
                a += (v1 + v2) * CO[k]
            a += (x[nw - 63][ch] if nw >= 63 else 0) << 16
            out.append(sat(a))
        y.append(tuple(out) if m >= 64 else (0, 0))
    return y
ins, outs, hdr, div = [], [], {}, None
for ln in open(fn):
    w = ln.split()
    if w[0] == "#":
        if w[1] == "p": hdr = dict(zip(w[1::2], w[2::2]))
        if w[1] == "div": div = int(w[2])
    elif w[0] == "i": ins.append((int(w[1]), int(w[2])))
    elif w[0] == "o": outs.append((int(w[1]), int(w[2]), int(w[3])))
errors = 0
p, fam, mask = int(hdr["p"]), int(hdr["fam"]), int(hdr["mask"])
code = (1 if fam else 0) if p > 1300 else (3 if fam else 2) if p > 768 else (5 if fam else 4) if p > 384 else (7 if fam else 6) if p > 192 else 0
inm = lambda c: c != 0 and (mask >> (c - 1)) & 1
want = 0 if (code == 0 or inm(code)) else 1 if (code >= 4 and inm(code - 2)) else 2 if (code >= 6 and inm(code - 4)) else 0
if exp_div is not None and exp_div != want: print("ERROR: the test expects", exp_div, "the rule gives", want); errors += 1
if div != want: print(f"ERROR: divider {div}, want {want}"); errors += 1
# the outputs once the divider settled: the filter's 64 silent outputs mark the start; the model is aligned to the inputs by
# searching the offset (the divider changed at an input the testbench does not mark)
settled = [o for o in outs if o[2] == div]
got = [(o[0], o[1]) for o in settled]
if div:
    z = next(i for i, g in enumerate(got) if g == (0, 0)); got = got[z:]
best = None
for off in range(0, len(ins) - 1):
    x = ins[off:]
    if div:
        need = (len(got) << div) + 300
        x = x[:need]
    model = x
    for _ in range(div): model = stage(model)
    nm = min(len(model), len(got))
    bad = sum(1 for i in range(nm) if model[i] != got[i])
    if best is None or bad < best[0]: best = (bad, off, nm, model)
    if bad == 0: break
    if off > 400: break
bad, off, nm, model = best
if bad or nm < len(got) - 2: print(f"ERROR: {bad} of {nm} outputs differ from the model (offset {off})"); errors += 1
# levels over the last outputs
fs_out = float(hdr["fs"]) / (1 << div)
tail = got[-2048:] if len(got) > 2200 else got[len(got) // 2:]
import numpy as np
def level(ch, f):
    y = np.array([v[ch] for v in tail], float) / 8388607.0; t = np.arange(len(y)) / fs_out
    A = np.stack([np.cos(2 * np.pi * f * t), np.sin(2 * np.pi * f * t), np.ones_like(t)], 1)
    c = np.linalg.lstsq(A, y, rcond=None)[0]; return math.hypot(c[0], c[1])
fa, fb = int(hdr["fa"]), int(hdr["fb"])
la = 20 * math.log10(level(0, fa) / 0.891)
print(f"rate code {code}, mask {mask:07b}: divider {div} (/{1 << div}), {len(got)} outputs at {fs_out:.0f} Hz, bit-exact {nm - bad}/{nm}; "
      f"left {fa} Hz {la:+.4f} dB", end="")
if div:
    rb = level(1, fb) if fb < fs_out / 2 else max(level(1, abs(fb - k * fs_out)) for k in range(1, 9) if abs(fb - k * fs_out) < fs_out / 2)
    lb = 20 * math.log10(rb / 0.5 + 1e-12)
    print(f", right {fb} Hz (above the new Nyquist): {lb:.1f} dB")
    if lb > -80: print("ERROR: alias not attenuated enough"); errors += 1
else: print()
if abs(la) > 0.01: print("ERROR: in-band level"); errors += 1
print("ALL PASS" if errors == 0 else f"FAILED ({errors})")
sys.exit(1 if errors else 0)
