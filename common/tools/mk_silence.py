#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""mk_silence.py OUT CASE POS:N [POS:N ...] [--dir p] [--bad POS]
Insert silence descriptors (stream_decoder.v header: 24-byte BLOCK frame, marker 0x51) into a generated case, for the RTL
testbench (edge_a7/sim_edge_tests.py OUT) and m5_top_tb.
  POS  block number the silence goes before (0 = before the first block, nblk = after the last one)
  N    PCM case: frames of silence (zero samples); native DSD case: DSD bytes per channel of the idle pattern 0x69
  --bad POS   also insert a malformed 24-byte descriptor (marker wrong) before block POS: expected BLOCK_DONE flags 0x08, no output
Writes OUT.{stream,out,blk}.hex (+ OUT.pcm.hex if CASE has one) and OUT.info. DSD-to-PCM cases are not supported here (the expected
output needs the C decimator)."""
import os, sys
HERE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # the repository root (this script is in common/tools/)
argv = sys.argv[1:]
d = "p"
if "--dir" in argv: i = argv.index("--dir"); d = argv[i + 1]; del argv[i:i + 2]
bad = []
while "--bad" in argv: i = argv.index("--bad"); bad.append(int(argv[i + 1])); del argv[i:i + 2]
out, name, specs = argv[0], argv[1], [tuple(int(v) for v in a.split(":")) for a in argv[2:]]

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
def le32(v): return (v & 0xFFFFFFFF).to_bytes(4, "little")
def sil_desc(index, n, mono, marker=0x51):
    b = bytearray(24); b[0:4] = le32(index); b[4:8] = le32(n); b[20] = marker; b[21] = 1 if mono else 0
    return bytes(b)

pre = os.path.join(HERE, d, name); inf = info(pre + ".info")
native = inf.get("native") == "1"; dsd = "dsd" in inf
if dsd and not native: sys.exit("DSD-to-PCM cases are not supported (the expected output needs the C decimator)")
nblk = int(inf["nblk"]); wpf = int(inf["wpf"]); bits = int(inf["bits"])
blk = hexw(pre + ".blk.hex")[:4 * nblk]; outw = hexw(pre + ".out.hex")[:int(inf["nout"])]
recs = [blk[4 * k:4 * k + 4] for k in range(nblk)]
pcm = hexw(pre + ".pcm.hex") if os.path.exists(pre + ".pcm.hex") else None
if pcm is not None and dsd: sys.exit("gapless DSD cases are not supported")
mono = (wpf == 1)

# ---- the stream: frames, with the BLOCK frames numbered
b = hexb(pre + ".stream.hex"); p = 0; frames = []
while p < len(b):
    t = b[p + 1]; s0 = b[p + 2] | b[p + 3] << 8; ln = b[p + 4] | b[p + 5] << 8
    frames.append((t, s0, bytes(b[p + 6:p + 6 + ln]))); p += 8 + ln
blk_pos = [i for i, f in enumerate(frames) if f[0] == 2]
end_pos = [i for i, f in enumerate(frames) if f[0] == 4 and f[2][:1] == b"\x05"]
assert len(blk_pos) == nblk, (len(blk_pos), nblk)
ins = {}                                     # frame position -> list of payloads inserted before it
def where(pos):
    if pos < nblk: return blk_pos[pos]
    return end_pos[-1] if end_pos else len(frames)

# ---- expected output and block records
if not native:
    # PCM: frames * wpf words per block (checked against the case's total)
    per = [r[3] * wpf for r in recs]
    assert sum(per) == len(outw), ("words per block do not add up", sum(per), len(outw))
    starts = [sum(per[:k]) for k in range(nblk + 1)]
    fstart = [sum(r[3] for r in recs[:k]) for k in range(nblk + 1)]
    evs = sorted([(pos, 0, n) for pos, n in specs] + [(pos, 1, 0) for pos in bad], key=lambda e: (e[0], e[1]))
    new_out, new_recs, new_pcm, k_out = [], [], [], 0
    for k in range(nblk + 1):
        for pos, kind, n in [e for e in evs if e[0] == k]:
            if kind == 0:
                ins.setdefault(where(pos), []).append(sil_desc(fstart[k], n, mono))
                new_out += [0] * (n * wpf); new_recs.append([fstart[k], 0x20, 0, n])
                if pcm is not None: new_pcm += [0, 0] * n
            else:
                ins.setdefault(where(pos), []).append(sil_desc(fstart[k], 1, mono, marker=0x52))
                new_recs.append([fstart[k], 0x08, 0, 0])
        if k < nblk:
            new_out += outw[starts[k]:starts[k + 1]]; new_recs.append(recs[k])
            if pcm is not None: new_pcm += pcm[2 * fstart[k]:2 * fstart[k + 1]]
    total_frames = int(inf["frames"]) + sum(n for _, n in specs)
else:
    # native DSD: unpack the L/R words into per-channel byte streams, insert 0x69 bytes, pad the end to whole words, repack
    real = sum(r[3] for r in recs)
    chans = [[], []]
    for i in range(0, len(outw), 2):
        for c in range(2):
            w = outw[i + c]; chans[c] += [(w >> 24) & 255, (w >> 16) & 255, (w >> 8) & 255, w & 255]
    assert len(chans[0]) >= real and all(x == 0x69 for x in chans[0][real:]), "unexpected native tail"
    chans = [ch[:real] for ch in chans]
    bstart = [sum(r[3] for r in recs[:k]) for k in range(nblk + 1)]
    evs = sorted([(pos, 0, n) for pos, n in specs] + [(pos, 1, 0) for pos in bad], key=lambda e: (e[0], e[1]))
    nch = [[], []]; new_recs = []
    for k in range(nblk + 1):
        for pos, kind, n in [e for e in evs if e[0] == k]:
            if kind == 0:
                ins.setdefault(where(pos), []).append(sil_desc(bstart[k], n, False))
                for c in range(2): nch[c] += [0x69] * n
                new_recs.append([bstart[k], 0x20, 0, n])
            else:
                ins.setdefault(where(pos), []).append(sil_desc(bstart[k], 1, False, marker=0x52))
                new_recs.append([bstart[k], 0x08, 0, 0])
        if k < nblk:
            for c in range(2): nch[c] += chans[c][bstart[k]:bstart[k + 1]]
            new_recs.append(recs[k])
    for c in range(2): nch[c] += [0x69] * ((-len(nch[c])) % 4)
    new_out = []
    for i in range(0, len(nch[0]), 4):
        for c in range(2):
            x = nch[c][i:i + 4]; new_out.append((x[0] << 24) | (x[1] << 16) | (x[2] << 8) | x[3])
    total_frames = len(new_out) // 2
    new_pcm = None

# ---- rebuild the stream (seq renumbered as mk_gapless.py does: the RESET and the first frame after it share a number)
fl = []
for i, f in enumerate(frames):
    for pl in ins.get(i, []): fl.append((2, pl))
    fl.append((f[0], f[2]))
for pl in ins.get(len(frames), []): fl.append((2, pl))
seq = frames[0][1]
st = bytearray()
for i, (t, pl) in enumerate(fl):
    hdr = bytes([t]) + ((seq + (i - 1 if i > 0 else 0)) & 0xFFFF).to_bytes(2, "little") + len(pl).to_bytes(2, "little")
    st += b"\xA5" + hdr + pl + crc16(hdr + pl).to_bytes(2, "little")
o = os.path.join(HERE, d, out)
open(o + ".stream.hex", "w").write("".join("%02x\n" % x for x in st))
open(o + ".out.hex", "w").write("".join("%08x\n" % x for x in new_out))
open(o + ".blk.hex", "w").write("".join("%08x\n" % x for r in new_recs for x in r))
if new_pcm is not None and pcm is not None: open(o + ".pcm.hex", "w").write("".join("%08x\n" % x for x in new_pcm))
keys = dict(inf); keys.update(len=str(len(st)), nout=str(len(new_out)), nblk=str(len(new_recs)), frames=str(total_frames), nchunk="0")
open(o + ".info", "w").write("".join("%s=%s\n" % (k, v) for k, v in keys.items()))
print(out, ": %d silence descriptor(s), %d bad, %d blocks, %d frames, %d words, %d bytes" % (len(specs), len(bad), len(new_recs), total_frames, len(new_out), len(st)))
