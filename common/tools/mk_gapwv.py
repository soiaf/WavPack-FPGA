#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""mk_gapwv.py IN.wv OUT.wv (--shift K:N | --drop K | --keep N)
Test files with missing audio for the silence tests: --shift K:N adds N to the block_index of block K and every later block
(a gap of N samples before block K, no data lost); --drop K removes block K (all its wvpk blocks: the same block_index);
--keep N keeps only the first N blocks (a short test file from a long one; total_samples is set to match, trailing tags dropped)."""
import struct, sys
inp, out, mode, arg = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
d = bytearray(open(inp, "rb").read()); blocks = []; p = 0
while p + 32 <= len(d):
    if d[p:p + 4] != b"wvpk": break           # a trailing tag (APEv2 / ID3) ends the blocks
    ck = struct.unpack_from("<I", d, p + 4)[0]; blocks.append((p, ck + 8)); p += ck + 8
starts = []                                     # first wvpk block of each distinct block_index
for i, (p, n) in enumerate(blocks):
    idx = struct.unpack_from("<I", d, p + 16)[0]
    if not starts or starts[-1][1] != idx: starts.append((i, idx))
o = bytearray()
if mode == "--shift":
    k, n = (int(v) for v in arg.split(":")); first = starts[k][0]
    for i, (p, ln) in enumerate(blocks):
        b = bytearray(d[p:p + ln])
        if i >= first: struct.pack_into("<I", b, 16, struct.unpack_from("<I", b, 16)[0] + n)
        o += b
elif mode == "--keep":
    n = int(arg); z = starts[n][0] if n < len(starts) else len(blocks)
    tot = sum(struct.unpack_from("<I", d, blocks[i][0] + 20)[0] for i, _ in starts[:n])
    for i, (p, ln) in enumerate(blocks[:z]):
        b = bytearray(d[p:p + ln]); b[11] = (tot >> 32) & 255; struct.pack_into("<I", b, 12, tot & 0xFFFFFFFF); o += b
else:
    k = int(arg); a = starts[k][0]; z = starts[k + 1][0] if k + 1 < len(starts) else len(blocks)
    for i, (p, ln) in enumerate(blocks):
        if not (a <= i < z): o += d[p:p + ln]
open(out, "wb").write(o)
print("%s: %d blocks (%d indices) -> %s" % (inp, len(blocks), len(starts), out))
