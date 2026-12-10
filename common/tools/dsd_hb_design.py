# SPDX-License-Identifier: BSD-3-Clause
import numpy as np
from scipy import signal
def halfband(fin, fp, atten_db, qbits=24):
    fs_ = fin/2 - fp
    for N in range(7, 300, 4):           # 4k+3 taps: halfband with nonzero end taps
        best = None
        for beta in np.arange(6, 15, 0.25):
            h = signal.firwin(N, fin/4, window=("kaiser", beta), fs=fin)
            c = N//2
            for k in range(N):
                if (k - c) % 2 == 0 and k != c: h[k] = 0
            h[c] = 0.5
            q = np.round(h * 2**(qbits-1)).astype(np.int64)
            q[c] += (1 << (qbits-1)) - q.sum()          # exact unity DC gain
            w, H = signal.freqz(q / 2**(qbits-1), worN=1<<15, fs=fin)
            stop = 20*np.log10(np.max(np.abs(H[w >= fs_])) + 1e-30)
            rip = np.max(np.abs(20*np.log10(np.abs(H[w <= fp]))))
            if stop <= -atten_db and rip < 0.01:
                return N, beta, q, stop, rip
    return None
out = {}
for name, fin in (("s1411", 1411200), ("s705", 705600), ("s352", 352800), ("s176", 176400), ("s88", 88200)):   # s1411: DSD256
    N, beta, q, stop, rip = halfband(fin, 20000, 100)
    print(f"{name} ({fin/1000:.1f}k -> {fin/2000:.1f}k): {N} taps ({np.count_nonzero(q)} nonzero), beta {beta}, stopband {stop:.1f} dB, ripple {rip:.4f} dB, max |coef| {np.max(np.abs(q))}")
    out[name] = q
np.savez("hb.npz", **out)
