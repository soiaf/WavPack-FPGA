#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""rebase_stream.py IN.stream.hex OUT.stream.hex : rewrite a generator stream the way m4_host sends it
(sequence numbers start at 0x1234, RESET carries consumed=0x10000 and descs=0x40 preloads)."""
import sys
def crc16(d):
    c = 0xFFFF
    for b in d:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c
b = bytes(int(x, 16) for x in open(sys.argv[1]).read().split())
out = bytearray(); p = 0; first = True
while p < len(b):
    assert b[p] == 0xA5
    t = b[p + 1]; ln = b[p + 4] | b[p + 5] << 8; pl = b[p + 6:p + 6 + ln]
    seq = 0x1234 + (0 if first else int.from_bytes(b[p+2:p+4], 'little'))
    if t == 6:
        pl = (0x10000).to_bytes(4, 'little') + (0x40).to_bytes(4, 'little')
    hdr = bytes([t]) + (seq & 0xFFFF).to_bytes(2, 'little') + len(pl).to_bytes(2, 'little')
    out += b'\xA5' + hdr + pl + crc16(hdr + pl).to_bytes(2, 'little')
    p += 8 + ln; first = False
open(sys.argv[2], 'w').write(''.join('%02x\n' % x for x in out))
