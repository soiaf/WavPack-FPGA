#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""mk_faults.py OUT CASE [KIND@POS ...] [--dir p] [--set KEY=VALUE ...]
Fault cases for the RTL testbenches ("an abnormal event, then a good block"): a generated case with
faults inserted in its frame stream before block POS (0 = before the first block). The audio must still come out exactly as in
CASE: every fault is rejected or reported on its own, and the blocks after it decode normally.

Descriptor faults (each is reported as one BLOCK_DONE with flags 0x08 and no output, then the real block follows):
  short       a BLOCK frame of 50 bytes (shorter than any descriptor)                  index: any (none is carried)
  nterms      block POS's descriptor with 20 decorrelation terms (the most is 16)       index: block POS's
  wvcext      block POS's descriptor claiming a correction extension it does not carry  index: block POS's
  silzero     a silence descriptor of 0 frames                                          index: the frame position
  silmark     a 24-byte descriptor with a wrong silence marker                          index: the frame position
  zeroframes  block POS's descriptor with 0 frames and no payload: a block that is skipped (BLOCK_DONE flags as the FPGA
              reports them for an empty block; see mk_faults' EMPTY_FLAGS)
Decoder fault (simulation-only hook in stream_decoder.v, +fault_hang=N):
  hang        the core seems never to start on block POS's first chunk: the start watchdog resets it; block POS is reported
              hung (flags 0x10) and in error (0x02) and plays as silence of its length; the next blocks decode exactly
Link faults (the frame receiver drops them; STATUS counts them; nothing else changes):
  badcrc      a copy of the next frame with a wrong CRC                                 frames_bad + 1
  dupseq      the frame before block POS's BLOCK frame sent again (its old sequence)    drop_seq + 1
  biglen      a frame header with a length over 2048, then the real frame at once       frames_bad + 1
  noise       16 stray bytes (no 0xA5) between two frames                               none
--set KEY=VALUE: a testbench plusarg carried in OUT.info (e.g. replay=1 skip_at=200: a RESET while the first run is still
playing, then the whole stream again).
Writes OUT.{stream,out,blk}.hex (+ OUT.pcm.hex) and OUT.info; the info carries exp_bad / exp_dseq (/ fault_hang) for the
testbench (+exp_bad=N +exp_dseq=N +fault_hang=N); common/sim/verify.py faults makes and runs the standard set.
"""
import os, random, sys

HERE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
EMPTY_FLAGS = 0x01          # a 0-frame block: decoded as nothing, its CRC (FFFFFFFF) is not the descriptor's: flag 0x01

def crc16(x):
    c = 0xFFFF
    for b in x:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c
def hexb(p): return bytes(int(x, 16) for x in open(p).read().split())
def hexw(p): return [int(x, 16) for x in open(p).read().split()]
def le32(v): return (v & 0xFFFFFFFF).to_bytes(4, "little")
def frame(t, seq, pl, bad_crc=False):
    hdr = bytes([t]) + (seq & 0xFFFF).to_bytes(2, "little") + len(pl).to_bytes(2, "little")
    c = crc16(hdr + pl) ^ (0x5A5A if bad_crc else 0)
    return b"\xA5" + hdr + pl + c.to_bytes(2, "little")

def main():
    argv = sys.argv[1:]
    d = "p"
    if "--dir" in argv: i = argv.index("--dir"); d = argv[i + 1]; del argv[i:i + 2]
    sets = {}
    while "--set" in argv: i = argv.index("--set"); k, v = argv[i + 1].split("=", 1); sets[k] = v; del argv[i:i + 2]
    if len(argv) < 2: sys.exit(__doc__)
    out, name, specs = argv[0], argv[1], []
    for a in argv[2:]:
        k, pos = a.split("@"); specs.append((k, int(pos)))
    pre = os.path.join(HERE, d, name)
    inf = dict(l.strip().split("=", 1) for l in open(pre + ".info") if "=" in l)
    nblk = int(inf["nblk"])
    recs = [hexw(pre + ".blk.hex")[4 * k:4 * k + 4] for k in range(nblk)]
    fstart = [sum(r[3] for r in recs[:k]) for k in range(nblk + 1)]
    b = hexb(pre + ".stream.hex"); p = 0; frames = []
    while p < len(b):
        t = b[p + 1]; ln = b[p + 4] | b[p + 5] << 8
        frames.append((t, bytes(b[p + 6:p + 6 + ln]))); p += 8 + ln
    blk_pos = [i for i, f in enumerate(frames) if f[0] == 2]
    assert len(blk_pos) == nblk, (len(blk_pos), nblk)
    rng = random.Random(1)
    hang = None
    ins = {}                # frame index -> items before it: ("f", type, payload, rec) numbered frames, ("raw", kind, info)
    exp_bad = exp_dseq = 0
    extra_recs = {}         # block position -> records inserted before that block's record
    for kind, pos in specs:
        if not 0 <= pos < nblk: sys.exit(f"{kind}@{pos}: POS must be a block number 0..{nblk - 1}")
        at = blk_pos[pos]
        desc = frames[at][1]; nt = desc[88] & 31 if len(desc) >= 120 else 0
        rec = None
        if kind == "short":
            pl = bytes(rng.randrange(256) for _ in range(50)); rec = [0xFFFFFFFF, 0x08, 0, 0]
        elif kind == "nterms":
            pl = bytearray(desc); pl[88] = (pl[88] & 0xE0) | 20; rec = [recs[pos][0], 0x08, 0, 0]
        elif kind == "wvcext":
            if len(desc) != 120 + 80 * nt: sys.exit(f"wvcext@{pos}: block {pos} already carries an extension")
            pl = bytearray(desc); pl[91] |= 0x40; rec = [recs[pos][0], 0x08, 0, 0]
        elif kind in ("silzero", "silmark"):
            pl = bytearray(24); pl[0:4] = le32(fstart[pos]); pl[4:8] = le32(0 if kind == "silzero" else 100)
            pl[20] = 0x51 if kind == "silzero" else 0x52; rec = [fstart[pos], 0x08, 0, 0]
        elif kind == "zeroframes":
            pl = bytearray(desc); pl[4:8] = le32(0); pl[12:16] = le32(0)
            if len(pl) > 120 + 80 * nt: pl = pl[:120 + 80 * nt]; pl[91] &= ~0x40 & 0xFF
            rec = [recs[pos][0], EMPTY_FLAGS, 0xFFFFFFFF, 0]
        if rec is not None:
            ins.setdefault(at, []).append(("f", 2, bytes(pl)))
            extra_recs.setdefault(pos, []).append(rec)
            continue
        if kind == "hang":
            if hang is not None: sys.exit("one hang per case")
            hang = pos; continue
        if kind == "badcrc":
            ins.setdefault(at, []).append(("raw", "badcrc", None)); exp_bad += 1
        elif kind == "dupseq":
            if at == 0: sys.exit("dupseq@0 needs a frame before the first BLOCK")
            ins.setdefault(at, []).append(("raw", "dup", None)); exp_dseq += 1
        elif kind == "biglen":
            ins.setdefault(at, []).append(("raw", "biglen", None)); exp_bad += 1
        elif kind == "noise":
            ins.setdefault(at, []).append(("raw", "noise", bytes(rng.choice([x for x in range(256) if x != 0xA5]) for _ in range(16))))
        else:
            sys.exit(f"unknown fault kind {kind}")
    # rebuild: numbered frames get consecutive sequence numbers (the RESET and the frame after it share one, as the generator
    # numbers them); raw items take none
    seq0 = b[2] | b[3] << 8
    st = bytearray(); n = 0; last_enc = None
    def seq_of(n): return seq0 + (n - 1 if n > 0 else 0)
    for i, (t, pl) in enumerate(frames):
        for it in ins.get(i, []):
            if it[0] == "f":
                last_enc = frame(it[1], seq_of(n), it[2]); st += last_enc; n += 1
            elif it[1] == "badcrc":
                st += frame(t, seq_of(n), pl, bad_crc=True)
            elif it[1] == "dup":
                st += last_enc
            elif it[1] == "biglen":
                st += b"\xA5" + bytes([3]) + (seq_of(n) & 0xFFFF).to_bytes(2, "little") + (3000).to_bytes(2, "little")
            elif it[1] == "noise":
                st += it[2]
        last_enc = frame(t, seq_of(n), pl); st += last_enc; n += 1
    new_recs = []; ndesc = 0; flt_hang = None
    for k in range(nblk):
        new_recs += extra_recs.get(k, []); ndesc += len(extra_recs.get(k, []))
        r = list(recs[k])
        if k == hang:
            if r[1] & 0x20: sys.exit("hang@POS: block POS is a silence block (no core run)")
            r[1] = (r[1] & 0x80) | 0x12; flt_hang = ndesc
        new_recs.append(r); ndesc += 1
    outw = hexw(pre + ".out.hex")[:int(inf["nout"])]
    if hang is not None:
        if os.path.exists(pre + ".pcm.hex") or inf.get("native") == "1" or "dsd" in inf: sys.exit("hang: PCM cases only")
        wpf = int(inf["wpf"]); a0 = fstart[hang] * wpf; a1 = fstart[hang + 1] * wpf
        outw[a0:a1] = [0] * (a1 - a0)
    o = os.path.join(HERE, d, out)
    open(o + ".stream.hex", "w").write("".join("%02x\n" % x for x in st))
    open(o + ".blk.hex", "w").write("".join("%08x\n" % x for r in new_recs for x in r))
    open(o + ".out.hex", "w").write("".join("%08x\n" % x for x in outw))
    if os.path.exists(pre + ".pcm.hex"): open(o + ".pcm.hex", "w").write(open(pre + ".pcm.hex").read())
    keys = dict(inf); keys.update(len=str(len(st)), nblk=str(len(new_recs)), nchunk="0", exp_bad=str(exp_bad), exp_dseq=str(exp_dseq))
    if flt_hang is not None: keys["fault_hang"] = str(flt_hang)
    keys.update(sets)
    open(o + ".info", "w").write("".join("%s=%s\n" % (k, v) for k, v in keys.items()))
    print(f"{out}: {len(specs)} fault(s) on {name}: {len(new_recs)} BLOCK_DONE, frames_bad {exp_bad}, drop_seq {exp_dseq}, {len(st)} bytes")

if __name__ == "__main__":
    main()
