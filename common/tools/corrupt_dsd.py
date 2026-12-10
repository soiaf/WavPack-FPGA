# SPDX-License-Identifier: BSD-3-Clause
import sys, random, struct
src, dst, seed, nhits = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
d = bytearray(open(src,'rb').read()); random.seed(seed)
blobs = []; pos = 0
while pos + 32 <= len(d):
    if d[pos:pos+4] != b'wvpk': pos += 1; continue
    ck = struct.unpack_from('<I', d, pos+4)[0]; end = min(pos+8+ck, len(d)); q = pos+32
    while q + 2 <= end:
        i = d[q]
        if i & 0x80: ln = (d[q+1] | d[q+2]<<8 | d[q+3]<<16)*2; q += 4
        else: ln = d[q+1]*2; q += 2
        if (i & 0x3f) == 0x0e: blobs.append((q, ln - (1 if i & 0x40 else 0)))
        q += ln
    pos = end
for h in range(nhits):
    q, ln = random.choice(blobs); k = random.randrange(6)
    if k == 0: off = random.randrange(ln); d[q+off] ^= 1 << random.randrange(8)              # one bit anywhere
    elif k == 1: off = ln - 1 - random.randrange(min(ln, 8)); d[q+off] ^= 1 << random.randrange(8)   # near the end
    elif k == 2:                                                                            # tail wiped (looks truncated)
        t = random.randrange(1, min(ln, 64)+1); d[q+ln-t:q+ln] = bytes([random.choice([0,255])])*t
    elif k == 3: off = 2 + random.randrange(min(ln-2, 300)); d[q+off] = random.randrange(256)   # tables / header bytes
    elif k == 4: d[q+1] = random.choice([0,1,2,3,4])                                          # mode byte
    else:
        off = random.randrange(ln); 
        for j in range(off, min(ln, off+random.randrange(1,40))): d[q+j] = random.randrange(256)  # burst
open(dst,'wb').write(d)
print(dst, len(blobs), 'blocks', nhits, 'hits')
