#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Make the damaged .wv files used by the M3 mute / CRC-error test cases.
usage: make_corrupt.py WVDIR      (reads 12bit.wv, stereo-2.wv, 160kbps.wv from WVDIR,
                                    writes wv_corrupt/*.wv)
Each file has a few bit flips in the middle of one block's bitstream, so the reference
decoder mutes the rest of that block (or reports a CRC error)."""
import struct, random, os, sys

def corrupt(src, dst, block_ord, rel_off, nflip, seed):
    d = bytearray(open(src, 'rb').read())
    p = 0; n = 0
    while p < len(d):
        ck = struct.unpack('<I', d[p+4:p+8])[0]; bs = struct.unpack('<I', d[p+20:p+24])[0]
        end = p + 8 + ck
        if bs > 0:
            if n == block_ord:
                q = p + 32
                while q + 2 <= end:
                    i = d[q]
                    if i & 0x80: l = (d[q+1] | d[q+2] << 8 | d[q+3] << 16) * 2; hs = 4
                    else: l = d[q+1] * 2; hs = 2
                    if (i & 0x3f) == 0x0a:
                        r = random.Random(seed)
                        for k in range(nflip):
                            o = q + hs + rel_off + r.randrange(0, 40)
                            d[o] ^= 1 << r.randrange(8)
                        break
                    q += hs + l
            n += 1
        p = end
    open(dst, 'wb').write(d)

wvdir = sys.argv[1] if len(sys.argv) > 1 else '.'
out = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'wv_corrupt')   # the repository root's wv_corrupt/
os.makedirs(out, exist_ok=True)
corrupt(os.path.join(wvdir, '12bit.wv'), out + '/c12a.wv', 0, 3000, 3, 1)
corrupt(os.path.join(wvdir, 'stereo-2.wv'), out + '/cst_a.wv', 0, 2500, 1, 2)
corrupt(os.path.join(wvdir, 'stereo-2.wv'), out + '/cst_b.wv', 0, 6000, 4, 3)
corrupt(os.path.join(wvdir, '160kbps.wv'), out + '/chyb.wv', 1, 200, 2, 4)
print('wrote wv_corrupt/*.wv')
