#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""mk_gapless.py OUT CASE1 CASE2 [CASE3 ...] [--dir p]
Chain several generated cases into ONE stream with no RESET between tracks (gapless):
  RESET, CONFIG1, START, BLOCK/DATA of track 1, CONFIG2, BLOCK/DATA of track 2, ..., END
Writes OUT.{stream,out,blk}.hex, OUT.pcm.hex (the expected left-justified L/R words of every track) and OUT.info
(for the RTL testbench: +pcm=1; the host chains cases itself with --gapless)."""
import os, sys
HERE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # the repository root (this script is in common/tools/)
args = [a for a in sys.argv[1:] if a != "--dir"]
d = "p"
if "--dir" in sys.argv: d = sys.argv[sys.argv.index("--dir") + 1]; args = [a for a in args if a != d]
out, names = args[0], args[1:]
def crc16(x):
    c = 0xFFFF
    for b in x:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c
def hexb(p): return bytes(int(x, 16) for x in open(p).read().split())
def hexw(p): return [int(x, 16) for x in open(p).read().split()]
def info(p): return dict(l.strip().split("=") for l in open(p) if "=" in l)
frames_out = []; seq = None; pcm = []; outw = []; blk = []; total_frames = 0; nblk = 0; total_len = 0
for k, n in enumerate(names):
    pre = os.path.join(HERE, d, n); inf = info(pre + ".info")
    b = hexb(pre + ".stream.hex"); p = 0
    while p < len(b):
        t = b[p + 1]; ln = b[p + 4] | b[p + 5] << 8; pl = b[p + 6:p + 6 + ln]; s0 = b[p + 2] | b[p + 3] << 8
        p += 8 + ln
        if t == 6:
            if k == 0: seq = s0
            else: continue
        if t == 4 and pl[0] == 1 and k > 0: continue          # START only once
        if t == 4 and pl[0] == 5 and k < len(names) - 1: continue   # END only at the very end
        frames_out.append((t, pl))
    bits = int(inf["bits"]); wpf = int(inf["wpf"]); fr = int(inf["frames"]); w = hexw(pre + ".out.hex")
    for i in range(fr):
        if wpf == 2: l, r = w[2 * i], w[2 * i + 1]
        else: l = r = w[i]
        pcm += [(l << (32 - bits)) & 0xFFFFFFFF, (r << (32 - bits)) & 0xFFFFFFFF]
    outw += w[:int(inf["nout"])]; blk += hexw(pre + ".blk.hex")[:4 * int(inf["nblk"])]
    total_frames += fr; nblk += int(inf["nblk"])
st = bytearray()
for i, (t, pl) in enumerate(frames_out):
    hdr = bytes([t]) + ((seq + (i - 1 if i > 0 else 0)) & 0xFFFF).to_bytes(2, "little") + len(pl).to_bytes(2, "little")
    st += b"\xA5" + hdr + pl + crc16(hdr + pl).to_bytes(2, "little")
o = os.path.join(HERE, d, out)
open(o + ".stream.hex", "w").write("".join("%02x\n" % x for x in st))
open(o + ".out.hex", "w").write("".join("%08x\n" % x for x in outw))
open(o + ".blk.hex", "w").write("".join("%08x\n" % x for x in blk))
open(o + ".pcm.hex", "w").write("".join("%08x\n" % x for x in pcm))
first = info(os.path.join(HERE, d, names[0] + ".info"))
open(o + ".info", "w").write("len=%d\nnout=%d\nnblk=%d\nnchunk=0\nrate=%s\nbits=%s\nwpf=%s\nframes=%d\nplay=1\ngapless=%d\n" % (len(st), len(outw), nblk, first["rate"], first["bits"], first["wpf"], total_frames, len(names)))
print(out, ": %d tracks, %d frames, %d bytes, %d blocks" % (len(names), total_frames, len(st), nblk))
