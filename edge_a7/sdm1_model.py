#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Bit-exact model of the 1-bit 2nd-order sigma-delta (MOD2) of audio_jack.v JACK_BITS=1.
Integer arithmetic exactly as the RTL will do it. Checks stability and in-band SNR."""
import numpy as np, sys

FS = 32768          # +-FS are the two output levels (pin low / high)
SAT = (1 << 21) - 1 # integrator saturation (22-bit signed registers)

def sat(v):
    return max(-SAT - 1, min(SAT, v))

def mod2(x):
    """x: integer input per tick. MOD2: v = sgn(i2); i1 <- i1 + x - v; i2 <- i2 + i1_new - 2v (CIFB, NTF=(1-z^-1)^2)."""
    i1 = i2 = 0
    out = np.empty(len(x), dtype=np.int8)
    maxi1 = maxi2 = 0
    for n, xv in enumerate(x):
        b = 1 if i2 >= 0 else 0
        v = FS if b else -FS
        i1 = sat(i1 + int(xv) - v)
        i2 = sat(i2 + i1 - 2 * v)
        out[n] = b
        maxi1 = max(maxi1, abs(i1)); maxi2 = max(maxi2, abs(i2))
    return out, maxi1, maxi2

def snr(bits, f_tick, f0, bw=20000):
    y = bits.astype(float) * 2 - 1
    y -= y.mean()
    w = np.blackman(len(y))
    S = np.abs(np.fft.rfft(y * w)) ** 2
    f = np.fft.rfftfreq(len(y), 1 / f_tick)
    band = (f > 20) & (f < bw)
    k0 = np.argmin(abs(f - f0))
    sig = S[k0 - 6:k0 + 7].sum()
    noise = S[band].sum() - sig
    return 10 * np.log10(sig / noise)

f_aud = 49166667; tick_div = int(sys.argv[1]) if len(sys.argv) > 1 else 4
f_tick = f_aud / tick_div; fs = 48000
N = 1 << 19
t = np.arange(N)
# zero-order hold of 48 kHz samples, as the RTL does (sample captured on sample_req, held between)
samp_idx = np.floor(t * fs / f_tick).astype(int)
for amp_db in (-0.5, -6, -20, -60):
    a = 10 ** (amp_db / 20) * 30720          # audio scaled by 15/16 in 1-bit mode
    s = np.round(a * np.sin(2 * np.pi * 1000 * samp_idx / fs)).astype(int)
    b, m1, m2 = mod2(s)
    print(f"tick {f_tick/1e6:.2f} MHz  1 kHz at {amp_db:6.1f} dB(0.9375FS): SNR {snr(b, f_tick, 1000):6.1f} dB  max|i1| {m1} max|i2| {m2}")
# DC ramp from -FS (idle, pin low) up to 0 (mid-supply): must start with all zeros and never go unstable
for dc in (-32768, -32767, -32700, -30000, 0, 30720):
    b, m1, m2 = mod2(np.full(200000, dc))
    print(f"DC {dc:7d}: density {b.mean():.5f} (ideal {(dc+FS)/(2*FS):.5f}) max|i1| {m1} max|i2| {m2}")
