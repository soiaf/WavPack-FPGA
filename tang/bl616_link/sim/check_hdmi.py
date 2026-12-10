#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""check_hdmi.py -- checks the TMDS characters tb_hdmi_tx.v wrote (hdmi_chars.txt) against the HDMI rules hdmi_tx.v follows:
every character class in its place (video, control with the right CTL bits, preambles, guard bands, TERC4 islands), the
picture (the testbench's pattern), HSYNC / VSYNC in control periods and islands, channel 0 bit 3 (0 only in an island's first
pixel), every packet's BCH ECC (as division by g(x) = x^8 + x^7 + x^6 + 1, independent of the transmitter's shift register),
the packets themselves (null, audio clock regeneration, audio samples, AVI and Audio InfoFrames with their checksums), the
samples in sequence with the B bits every 192 frames, the IEC 60958 channel status (rate, word length) and the CTS against the
real clocks.  python3 check_hdmi.py [hdmi_chars.txt] [--dvi] [--switch] [--tone]"""
import sys

args = [a for a in sys.argv[1:] if not a.startswith("--")]
DVI = "--dvi" in sys.argv
SWITCH = "--switch" in sys.argv
TONE = "--tone" in sys.argv          # the test build's tone: no picture pattern, no counting samples
fn = args[0] if args else "hdmi_chars.txt"

CTRL = {0b1101010100: 0, 0b0010101011: 1, 0b0101010100: 2, 0b1010101011: 3}
TERC4 = [0b1010011100, 0b1001100011, 0b1011100100, 0b1011100010, 0b0101110001, 0b0100011110, 0b0110001110, 0b0100111100,
         0b1011001100, 0b0100111001, 0b0110011100, 0b1011000110, 0b1010001110, 0b1001110001, 0b0101100011, 0b1011000011]
T4 = {v: i for i, v in enumerate(TERC4)}
VGB = (0b1011001100, 0b0100110011, 0b1011001100)
DGB12 = 0b0100110011
G = (1 << 8) | (1 << 7) | (1 << 6) | 1
RATES = {1: 32000, 2: 44100, 3: 48000, 4: 88200, 5: 96000, 6: 176400, 7: 192000}
NTAB = {32000: 4096, 44100: 6272, 48000: 6144, 88200: 12544, 96000: 12288, 176400: 25088, 192000: 24576}
CSF = {44100: 0b0000, 48000: 0b0010, 32000: 0b0011, 88200: 0b1000, 96000: 0b1010, 176400: 0b1100, 192000: 0b1110}

errors = []
def err(m):
    if len(errors) < 40: print("ERROR:", m)
    errors.append(m)

def tmds_dec(q):
    d = q & 0xFF
    if q & 0x200: d ^= 0xFF
    o = d & 1
    for i in range(1, 8):
        b = ((d >> i) & 1) ^ ((d >> (i - 1)) & 1)
        if not (q & 0x100): b ^= 1
        o |= b << i
    return o

def bch_ok(bits):                      # first transmitted bit = highest power
    v = 0
    for b in bits: v = (v << 1) | b
    while v.bit_length() > 8: v ^= G << (v.bit_length() - 9)
    return v == 0

ha = div = None
lines = {}
frames = 0
cur = []
for ln in open(fn):
    if ln.startswith("#"):
        w = ln.split()
        if w[1] == "ha": ha, div = int(w[2]), int(w[4])
        if w[1] == "frame": frames += 1
        continue
    x, y, hs, vs, a, b, c = ln.split()
    cur.append((int(x), int(y), int(hs), int(vs), int(a, 16), int(b, 16), int(c, 16)))

f_aud = 1e12 / (2 * ha)                 # the testbench's audio clock
packets = []                            # (frame, y, x0, header bits, 4 subpacket bit lists)
fr = 0
i = 0
N = len(cur)
while i < N:
    x, y, hs, vs, q0, q1, q2 = cur[i]
    if x == 0 and y == 0 and i > 0: fr += 1
    nl = y < 479 or y == 524
    act = x < 640 and y < 480
    where = f"frame {fr} y {y} x {x}"
    if act:
        if TONE: i += 1; continue
        exp = (x & 255, y & 255, (x ^ y) & 255)       # r, g, b
        got = (tmds_dec(q2), tmds_dec(q1), tmds_dec(q0))
        if got != exp: err(f"{where}: pixel {got} != {exp}")
        i += 1; continue
    if DVI:
        if q0 not in CTRL or CTRL[q0] != (vs << 1 | hs) or CTRL.get(q1) != 0 or CTRL.get(q2) != 0:
            err(f"{where}: DVI blanking is not plain control");
        i += 1; continue
    if 654 <= x < 782:                   # a packet: 32 pixels
        if x != 654 + 32 * ((x - 654) // 32): err(f"{where}: packet misaligned"); i += 1; continue
        hb, sb = [], [[], [], [], []]
        for k in range(32):
            xx, yy, hs_, vs_, a, b, c = cur[i + k]
            if a not in T4 or b not in T4 or c not in T4: err(f"frame {fr} y {yy} x {xx}: not TERC4"); break
            d0, d1, d2 = T4[a], T4[b], T4[c]
            if (d0 & 3) != (vs_ << 1 | hs_): err(f"frame {fr} y {yy} x {xx}: island HSYNC / VSYNC")
            if ((d0 >> 3) & 1) != (0 if xx == 654 else 1): err(f"frame {fr} y {yy} x {xx}: channel 0 bit 3")
            hb.append((d0 >> 2) & 1)
            for s in range(4):
                sb[s].append((d1 >> s) & 1); sb[s].append((d2 >> s) & 1)
        packets.append((fr, y, x, hb, sb))
        i += 32; continue
    if 652 <= x < 654 or 782 <= x < 784:
        if q0 not in T4 or T4[q0] != (0xC | vs << 1 | hs) or q1 != DGB12 or q2 != DGB12: err(f"{where}: island guard band")
        i += 1; continue
    if nl and 798 <= x:
        if (q0, q1, q2) != VGB: err(f"{where}: video guard band")
        i += 1; continue
    # control periods
    pre_i = 644 <= x < 652
    pre_v = nl and 790 <= x < 798
    want1 = 1 if (pre_i or pre_v) else 0
    want2 = 1 if pre_i else 0
    if q0 not in CTRL or CTRL[q0] != (vs << 1 | hs): err(f"{where}: control ch0 (HSYNC / VSYNC)")
    if CTRL.get(q1) != want1 or CTRL.get(q2) != want2: err(f"{where}: control ch1 / ch2 (preamble) {CTRL.get(q1)} {CTRL.get(q2)}")
    i += 1

def by(bits, n):                        # bits LSB first -> bytes
    return [sum(bits[8 * k + j] << j for j in range(8)) for k in range(n)]

if DVI:
    print(f"{N} characters, {frames} frames: DVI blanking plain control")
else:
    counts = {}
    nsamp = 0; peak = 0; expect = None; seq_bad = 0; fidx = None; cs = {0: {}, 1: {}}
    acr = []
    per_frame = {}
    avi_seen = set()
    for (fr, y, x, hb, sb) in packets:
        if not bch_ok(hb): err(f"frame {fr} y {y} x {x}: header ECC")
        for s in range(4):
            if not bch_ok(sb[s]): err(f"frame {fr} y {y} x {x}: subpacket {s} ECC")
        h = by(hb, 3); sp = [by(sb[s], 7) for s in range(4)]
        t = h[0]; counts[t] = counts.get(t, 0) + 1
        per_frame.setdefault(fr, set()).add(t)
        if t == 0:
            if any(h) or any(any(v) for v in sp): err(f"frame {fr} y {y} x {x}: null packet not zero")
        elif t == 1:
            if not (sp[0] == sp[1] == sp[2] == sp[3]): err("ACR subpackets differ")
            v = sp[0]
            cts = (v[1] & 15) << 16 | v[2] << 8 | v[3]; n = (v[4] & 15) << 16 | v[5] << 8 | v[6]
            acr.append((fr, y, n, cts))
        elif t == 2:
            if h[1] & 0xF0: err("audio: layout / reserved bits")
            present = h[1] & 15
            if present not in (1, 3, 7, 15): err(f"audio: sample-present bits {present:04b} not packed")
            if h[2] & 15: err("audio: flat bits")
            for s in range(4):
                if not (present >> s) & 1: continue
                v = sp[s]
                L = v[0] | v[1] << 8 | v[2] << 16; R = v[3] | v[4] << 8 | v[5] << 16; f = v[6]
                Vl, Ul, Cl, Pl, Vr, Ur, Cr, Pr = [(f >> k) & 1 for k in range(8)]
                if Vl or Ul or Vr or Ur: err("audio: V / U bits")
                if (bin(L).count("1") + Vl + Ul + Cl + Pl) & 1 or (bin(R).count("1") + Vr + Ur + Cr + Pr) & 1: err("audio: parity")
                if not TONE and R != (~L) & 0xFFFFFF: err(f"audio: right {R:06x} is not ~left {L:06x}")
                if not TONE and expect is not None and L != expect:
                    seq_bad += 1
                    if seq_bad < 5: err(f"frame {fr} y {y}: sample {L} after {expect - 1}")
                expect = (L + 1) & 0xFFFFFF
                B = (h[2] >> (4 + s)) & 1
                if B:
                    if fidx is not None and fidx != 0: err(f"B bit at frame index {fidx}")
                    fidx = 0
                if fidx is not None:
                    cs[0][fidx] = Cl; cs[1][fidx] = Cr
                    fidx = (fidx + 1) % 192
                nsamp += 1
                peak = max(peak, abs(L - (1 << 24) if L & 0x800000 else L), abs(R - (1 << 24) if R & 0x800000 else R))
        elif t in (0x82, 0x84):
            pb = [b for s in range(4) for b in sp[s]]
            ln = h[2]
            if (sum(h) + sum(pb[:ln + 1])) & 0xFF: err(f"InfoFrame {t:02x}: checksum")
            if t == 0x82 and (h[1], ln, pb[4] & 0x7F, (pb[1] >> 5) & 3) != (2, 13, 1, 0): err("AVI: version / length / VIC / RGB")
            if t == 0x82 and (pb[1] & 3, pb[3] >> 7, (pb[3] >> 2) & 3, (pb[5] >> 4) & 3) != (2, 1, 2, 0): err("AVI: underscan / IT content / full range / graphics")
            if t == 0x82: avi_seen.add(tuple(pb[:6]))
            if t == 0x84 and (h[1], ln, pb[1]) != (1, 10, 1): err("Audio InfoFrame: version / length / channels")
        else:
            err(f"unexpected packet type {t:02x}")
    if avi_seen: print('AVI InfoFrame PB0..PB5:', ' '.join('%02X' % b for b in sorted(avi_seen)[0]))
    for fr in sorted(per_frame):
        if 0x82 not in per_frame[fr] or 0x84 not in per_frame[fr]: err(f"frame {fr}: no AVI or no Audio InfoFrame")
    # channel status: the rate, the word length, channel numbers
    fs_true = f_aud / (256 * div if not SWITCH else 256 * 2)
    fs_nom = min(RATES.values(), key=lambda r: abs(r - fs_true))
    if len(cs[0]) == 192:
        def field(ch, a, n): return sum(cs[ch][a + k] << k for k in range(n))
        if field(0, 24, 4) != CSF[fs_nom] or field(1, 24, 4) != CSF[fs_nom]: err(f"channel status rate {field(0, 24, 4):04b} for {fs_nom}")
        if field(0, 32, 4) != 0b1011: err("channel status word length")
        if field(0, 20, 4) != 1 or field(1, 20, 4) != 2: err("channel status channel numbers")
        if field(0, 0, 3) != 0b100: err("channel status: consumer, PCM, copyright not asserted")
    else:
        err(f"channel status: only {len(cs[0])} of 192 frames seen")
    # ACR: N for the rate, CTS against the clocks
    last = [a for a in acr if a[0] == frames - 1] or acr
    if not last: err("no ACR packets")
    else:
        n = last[-1][2]; ctss = [a[3] for a in last]
        cts_exp = 25e6 * n / (128 * fs_true)
        if n != NTAB[fs_nom]: err(f"ACR N {n} for {fs_nom} Hz")
        if min(ctss) < cts_exp - 2 or max(ctss) > cts_exp + 2: err(f"ACR CTS {min(ctss)}..{max(ctss)}, expected {cts_exp:.1f}")
        print(f"ACR: N {n}, CTS {min(ctss)}..{max(ctss)} (clocks give {cts_exp:.1f}), {len(acr)} packets in {frames} frames")
    secs = frames * 800 * 525 / 25e6
    print(f"{N} characters, {frames} frames, {len(packets)} packets: " + ", ".join(f"{t:02x}: {c}" for t, c in sorted(counts.items())))
    print(f"samples {nsamp} ({nsamp / secs:.0f} per second; the source gives {fs_true:.0f}), sequence breaks {seq_bad}, peak {peak / 8388608:.3f} of full scale")
    if not SWITCH and abs(nsamp / secs - fs_true) > 0.02 * fs_true + 300: err("sample count does not match the rate")
print("ALL PASS" if not errors else f"FAILED ({len(errors)} errors)")
sys.exit(1 if errors else 0)
