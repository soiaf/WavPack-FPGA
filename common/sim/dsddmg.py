#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""dsddmg.py -- damaged DSD files through the whole player.

Each case starts from a fresh random multi-block DSD file (dsdfuzz.py's material, WavPack 5.9.0, block sizes of 1000 to 3000
bytes so that there are 3 to 20 blocks) and damages it with 1 to 3 hits of one or more kinds:
  data       inside a block's DSD data: one bit, a bit near the end, the tail wiped (looks truncated), a byte of the mode's
             header or tables, a burst of random bytes, the mode byte (0 to 7), the rate multiplier byte
  header     a block header field: block_samples (0, -1, +1, x2, /2), flags (mono, false stereo, the rate bits), the header CRC,
             ckSize (a little shorter or longer), block_index; or the DSD sub-block's size field
  structure  a block dropped, duplicated or two swapped; garbage between blocks; the file cut inside a block
The damaged file is NOT re-checksummed (ID_BLOCK_CHECKSUM): our decoders ignore that sub-block, as a streaming player must
(libwavpack would reject the file before decoding).
Four checks per case:
  1. the hardware C model against the reference on every DSD block (common/tools/dsd_hwcheck.c: bytes, result, mode, CRC);
  2. the device's frame builder against the checking generator (m5_host --check-device: the stream the Game Bub / device would
     send must be byte-identical; only the expected block outcomes may differ, which the device leaves to the FPGA);
  3. the checking generator (wv_stream_gen5) accepts or refuses the file; an accepted one becomes a testbench case p/dsm_S_K;
  4. the RTL (the ULX3S model for DSD64 / 128 at 44.1 / 88.2 kHz, else the Edge model) against the model: every output word
     (muted frames included), every BLOCK_DONE record (0x02 "error" or 0x04 "mute" both accepted for a damaged block), no
     underrun; i.e. the decoder recovers on the next block and the player keeps playing.
  python3 common/sim/dsddmg.py gen N [--seed S]
  PATH=/opt/oss26/oss-cad-suite/bin:$PATH python3 common/sim/dsddmg.py run [--jobs 3]     resumable: build_cov/results_dsm.txt
  python3 common/sim/dsddmg.py report"""
import argparse, json, os, random, shutil, struct, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import verify
import difffuzz
import dsdfuzz

ROOT = verify.ROOT
P = os.path.join(ROOT, "p")
WORK = os.path.join(ROOT, "build_dfz", "dmg")
RESULTS = os.path.join(verify.BUILD, "results_dsm.txt")
MAX_STREAM, MAX_BLOCKS = 30000, 28


def tools():
    t = dsdfuzz.tools()
    c, h = os.path.join(ROOT, "common/c"), os.path.join(ROOT, "host")
    gen = [os.path.join(c, f) for f in ("wv_stream_gen.c", "dsd_ref.c", "unpack_cap.c", "wputils_cap.c", "bits.c", "metadata.c", "words.c", "float.c")]
    for name, srcs in (("dsd_hwcheck", [os.path.join(ROOT, "common/tools/dsd_hwcheck.c"), os.path.join(c, "dsd_hw.c"), os.path.join(c, "dsd_ref.c")]),
                       ("m5_host", [os.path.join(h, "m5_host.c"), os.path.join(c, "wv_desc.c"), os.path.join(c, "wvs.c")] + gen)):
        exe = os.path.join(dsdfuzz.WORK, name)
        deps = srcs + [os.path.join(c, f) for f in os.listdir(c) if f.endswith(".h")] + [os.path.join(h, f) for f in os.listdir(h) if f.endswith(".h")]
        if not os.path.exists(exe) or os.path.getmtime(exe) < max(os.path.getmtime(s) for s in deps):
            subprocess.run(["gcc", "-O2", "-I" + c, "-I" + h, "-o", exe] + srcs + ["-lm"], check=True)
        t[name] = exe
    return t


# ---------------------------------------------------------------------------------------------------------------------------
def blocks(d):
    """[(pos, end, dsd_q, dsd_len, dsd_hdr)]: each block, its ID_DSD_BLOCK data and the position of that sub-block's header"""
    out, pos = [], 0
    while pos + 32 <= len(d):
        if d[pos:pos + 4] != b"wvpk": pos += 1; continue
        ck = struct.unpack_from("<I", d, pos + 4)[0]; end = min(pos + 8 + ck, len(d)); q = pos + 32; dq = dl = dh = None
        while q + 2 <= end:
            i, h = d[q], q
            if i & 0x80: ln = (d[q + 1] | d[q + 2] << 8 | d[q + 3] << 16) * 2; q += 4
            else: ln = d[q + 1] * 2; q += 2
            if (i & 0x3f) == 0x0e: dq, dl, dh = q, ln - (1 if i & 0x40 else 0), h
            q += ln
        out.append((pos, end, dq, dl, dh))
        pos = max(end, pos + 1)
    return out


def damage(r, d, kinds):
    """apply one hit of one of the kinds to bytearray d (a new bytearray may be returned); returns (d, description)"""
    bl = [b for b in blocks(d) if b[2] is not None and b[3] > 4]
    if not bl: return d, "no DSD blocks left"
    k = r.randrange(len(bl))
    if r.random() < 0.7 and len(bl) > 2: k = r.randrange(len(bl) - 1)       # mostly not the last block: recovery must show
    pos, end, q, ln, dh = bl[k]
    kind = r.choice(kinds)
    if kind == "data":
        w = r.choice(["bit", "bit", "near_end", "tail", "tables", "burst", "mode", "mult"])
        if w == "bit": o = r.randrange(2, ln); d[q + o] ^= 1 << r.randrange(8); return d, f"blk{k} bit@{o}"
        if w == "near_end": o = ln - 1 - r.randrange(min(ln - 2, 8)); d[q + o] ^= 1 << r.randrange(8); return d, f"blk{k} bit near end@{o}"
        if w == "tail": t = r.randrange(1, min(ln - 2, 64) + 1); d[q + ln - t:q + ln] = bytes([r.choice([0, 255])]) * t; return d, f"blk{k} tail {t} wiped"
        if w == "tables": o = 2 + r.randrange(min(ln - 2, 300)); d[q + o] = r.randrange(256); return d, f"blk{k} byte@{o}"
        if w == "burst":
            o = r.randrange(2, ln); n = r.randrange(1, 40)
            for j in range(o, min(ln, o + n)): d[q + j] = r.randrange(256)
            return d, f"blk{k} burst@{o}+{n}"
        if w == "mode": v = r.randrange(8); old = d[q + 1]; d[q + 1] = v; return d, f"blk{k} mode {old}->{v}"
        v = r.choice([0, 1, 2, 3, 5, 31, 32, 255]); old = d[q]; d[q] = v; return d, f"blk{k} mult {old}->{v}"
    if kind == "header":
        w = r.choice(["samples", "samples", "flags", "crc", "cksize", "index", "sublen"])
        if w == "samples":
            n = struct.unpack_from("<I", d, pos + 20)[0]; v = r.choice([0, n - 1, n + 1, 2 * n, n // 2, 0xFFFFFFFF])
            struct.pack_into("<I", d, pos + 20, v & 0xFFFFFFFF); return d, f"blk{k} block_samples {n}->{v & 0xFFFFFFFF}"
        if w == "flags":
            bit = r.choice([2, 30, 23, 24, 25, 26, 31, 3]); f = struct.unpack_from("<I", d, pos + 24)[0]
            struct.pack_into("<I", d, pos + 24, f ^ (1 << bit)); return d, f"blk{k} flags bit {bit}"
        if w == "crc": c = struct.unpack_from("<I", d, pos + 28)[0]; struct.pack_into("<I", d, pos + 28, c ^ (1 << r.randrange(32))); return d, f"blk{k} header CRC"
        if w == "cksize":
            c = struct.unpack_from("<I", d, pos + 4)[0]; v = c + r.choice([-64, -8, -2, 2, 8, 64])
            struct.pack_into("<I", d, pos + 4, v); return d, f"blk{k} ckSize {c}->{v}"
        if w == "index": i = struct.unpack_from("<I", d, pos + 16)[0]; v = r.choice([0, i + 1, i + 4096, 0x7FFFFFFF]); struct.pack_into("<I", d, pos + 16, v); return d, f"blk{k} block_index {i}->{v}"
        if d[dh] & 0x80: d[dh + 1] = (d[dh + 1] + r.choice([-3, -1, 1, 3])) & 0xFF
        else: d[dh + 1] = (d[dh + 1] + r.choice([-3, -1, 1, 3])) & 0xFF
        return d, f"blk{k} DSD sub-block size"
    w = r.choice(["drop", "dup", "swap", "garbage", "cut"])
    if w == "drop": return d[:pos] + d[end:], f"blk{k} dropped"
    if w == "dup": return d[:end] + d[pos:end] + d[end:], f"blk{k} duplicated"
    if w == "swap" and k + 1 < len(bl):
        p2, e2 = bl[k + 1][0], bl[k + 1][1]
        return d[:pos] + d[p2:e2] + d[end:p2] + d[pos:end] + d[e2:], f"blk{k} and blk{k + 1} swapped"
    if w == "garbage":
        g = bytes(r.randrange(256) for _ in range(r.randrange(1, 200)))
        if r.random() < 0.3: g = g[:4] + b"wvpk" + g[4:]          # a false sync
        return d[:end] + g + d[end:], f"{len(g)} garbage bytes after blk{k}"
    c = r.randrange(q + 2, q + ln)
    return d[:c], f"file cut inside blk{k} (at {c - q} of {ln})"


def make_case(seed, k, t):
    r = random.Random(seed * 7919 + k + 500000)
    name = f"dsm_{seed}_{k}"
    mult = r.choice([64, 64, 128, 128, 256]); ch = r.choice([1, 2, 2])
    nbytes = r.choice([6000, 9000, 12000])         # per channel: 2 to 12 blocks
    fs = 44100 * mult
    nseg = r.randint(1, 3); cuts = sorted(r.sample(range(1, nbytes), nseg - 1)) if nseg > 1 else []
    bounds = [0] + cuts + [nbytes]; chans, kinds = [], []
    rel = r.choice(["indep", "indep", "same", "inverted"]) if ch == 2 else "mono"
    for c in range(ch):
        if c == 1 and rel in ("same", "inverted"): chans.append(list(chans[0]) if rel == "same" else [1 - b for b in chans[0]]); continue
        bits = []
        for s in range(nseg):
            b, kd = dsdfuzz.segment(r, (bounds[s + 1] - bounds[s]) * 8, fs); bits += b; kinds.append(kd)
        chans.append(bits)
    mode = r.choice(["-f", "", "-h", "-hh"])
    opts = ([mode] if mode else []) + [f"--blocksize={r.choice([1000, 1500, 2048, 3000])}"]
    out = r.choice(["44100", "88200", "native"] + (["176400"] if mult >= 128 else []))
    dk = r.choice([["data"], ["data"], ["header"], ["structure"], ["data", "header", "structure"]])
    nhit = r.choice([1, 1, 2, 3])
    meta = dict(name=name, mult=mult, ch=ch, bytes=nbytes, kinds=kinds, rel=rel, opts=opts, out=out, damage_kinds=dk)
    base = os.path.join(WORK, name)
    dsdfuzz.write_dsf(base + ".dsf", chans, mult)
    if os.path.exists(base + ".ok.wv"): os.remove(base + ".ok.wv")
    e = subprocess.run([difffuzz.tool("wavpack"), "-q", "-y"] + opts + [base + ".dsf", "-o", base + ".ok.wv"], capture_output=True, text=True)
    os.remove(base + ".dsf")
    if e.returncode or not os.path.exists(base + ".ok.wv"): return meta, "ENCODER FAILED"
    d = bytearray(open(base + ".ok.wv", "rb").read()); hits = []
    for _ in range(nhit):
        d, h = damage(r, d, dk); hits.append(h)
    meta["hits"] = hits
    open(base + ".wv", "wb").write(d)
    # 1. the hardware C model against the reference, block by block
    hw = subprocess.run([t["dsd_hwcheck"], base + ".wv"], capture_output=True, text=True)
    meta["hwcheck"] = "identical" if hw.returncode == 0 else "DIFFERENT: " + (hw.stdout + hw.stderr).strip()[-300:]
    # 2. the device's frame builder against the checking generator
    rate = ["--dsd-native"] if out == "native" else ["--dsd-rate", out]
    cd = subprocess.run([t["m5_host"], "--check-device", base + ".wv"] + rate, capture_output=True, text=True)
    txt = cd.stdout + cd.stderr
    sdiff = "first difference" in txt or "end differently" in txt
    meta["device"] = ("BOTH REFUSE" if "BOTH REFUSE" in txt else "DIFFERENT OUTCOME" if "DIFFERENT OUTCOME" in txt else
                      "STREAM DIFFERS" if sdiff else "identical stream" + (", outcomes left to the FPGA" if "differ as expected" in txt or "damaged block" in txt else ""))
    meta["device_log"] = "\n".join(l for l in txt.splitlines() if l.startswith("    "))[:600]
    # 3. + 4. the checking generator and the RTL case
    pre = os.path.join("p", name)
    g = subprocess.run([difffuzz.GEN, base + ".wv", pre, "--first", "0", "--play"] + rate, cwd=ROOT, capture_output=True, text=True)
    open(os.path.join(ROOT, pre + ".gen.log"), "w").write(g.stdout + g.stderr)
    meta["gen"] = ((g.stdout + g.stderr).strip().splitlines() or ["?"])[-1][:200]
    if g.returncode or "ERROR" in g.stdout or not verify.info_of(name):
        meta["status"] = "refused"
    else:
        info = verify.info_of(name)
        if int(info["len"]) > MAX_STREAM or int(info["nblk"]) > MAX_BLOCKS: meta["status"] = "too big"
        else:
            meta["status"] = "case"
            meta["board"] = "u" if (mult <= 128 and out in ("44100", "88200")) else "e"
    json.dump(meta, open(os.path.join(WORK, name + ".json"), "w"))
    if meta["status"] == "case": json.dump(meta, open(os.path.join(ROOT, pre + ".dsm.json"), "w"))
    return meta, meta["status"]


def cases():
    return sorted(n[:-9] for n in os.listdir(P) if n.startswith("dsm_") and n.endswith(".dsm.json"))


def cmd_gen(a):
    os.makedirs(WORK, exist_ok=True)
    t = tools()
    for k in range(a.first, a.first + a.n):
        m, st = make_case(a.seed, k, t)
        print(f"{m['name']}: {st:8s} hw {m.get('hwcheck', '?')[:40]}; device {m.get('device', '?')}; {'; '.join(m.get('hits', []))}  "
              f"[DSD{m['mult']} {'stereo ' + m['rel'] if m['ch'] == 2 else 'mono'}, {' '.join(m['opts'])}, out {m['out']}]  gen: {m.get('gen', '')[-110:]}", flush=True)


def cmd_run(a):
    if not shutil.which("verilator_coverage"):
        sys.exit("verilator_coverage not on PATH (OSS CAD Suite: export PATH=/opt/oss26/oss-cad-suite/bin:$PATH)")
    done = {l.split(":")[0] for l in open(RESULTS) if ": " in l} if os.path.exists(RESULTS) else set()
    todo = [c for c in cases() if c not in done]
    todo.sort(key=lambda c: json.load(open(os.path.join(P, c + ".dsm.json")))["board"] != "u")
    print(f"{len(todo)} cases to run", flush=True)
    from concurrent.futures import ThreadPoolExecutor
    pending = []
    def one(c):
        b = json.load(open(os.path.join(P, c + ".dsm.json")))["board"]
        return f"{verify.run_case(b, c)} [{b}]"
    with ThreadPoolExecutor(a.jobs) as ex, open(RESULTS, "a") as rf:
        for c, line in zip(todo, ex.map(one, todo)):
            print(line, flush=True); rf.write(line + "\n"); rf.flush(); pending.append(c)
            if len(pending) >= 10: fold(pending); pending = []
    fold(pending)


def fold(names):
    for b in ("u", "e"):
        dats = [p for p in (os.path.join(verify.BUILD, f"cov_{b}_{n}.dat") for n in names) if os.path.exists(p)]
        if not dats: continue
        allf = os.path.join(verify.BUILD, f"cov_{b}_dsmall.dat"); tmp = allf + ".tmp"
        r = subprocess.run(["verilator_coverage", "--write", tmp] + ([allf] if os.path.exists(allf) else []) + dats, capture_output=True, text=True)
        if r.returncode == 0:
            os.replace(tmp, allf)
            for p in dats: os.remove(p)


def cmd_report(a):
    res = {l.split(":")[0]: l.strip() for l in open(RESULTS)} if os.path.exists(RESULTS) else {}
    allm = [json.load(open(os.path.join(WORK, f))) for f in sorted(os.listdir(WORK)) if f.endswith(".json")]
    st = {}
    for m in allm: st[m["status"]] = st.get(m["status"], 0) + 1
    hwbad = [m for m in allm if m["hwcheck"] != "identical"]
    devbad = [m for m in allm if m["device"] in ("STREAM DIFFERS", "DIFFERENT OUTCOME")]
    n = {"PASS": 0, "FAIL": 0, "other": 0}
    for m in allm:
        r = res.get(m["name"])
        if r is None: continue
        k = "PASS" if ": PASS" in r else "FAIL" if ": FAIL" in r else "other"
        n[k] += 1
        if k != "PASS": print(f"{r}\n    {m['hits']}  {m['gen']}")
    for m in hwbad: print(f"{m['name']}: hardware model: {m['hwcheck']}  {m['hits']}")
    for m in devbad: print(f"{m['name']}: device: {m['device']}  {m['hits']}\n{m['device_log']}")
    print(f"{len(allm)} damaged files: {st}; hardware model = reference on {len(allm) - len(hwbad)}; device stream = checking "
          f"stream on {len(allm) - len(devbad)}; RTL: {n['PASS']} pass, {n['FAIL']} fail, {n['other']} other")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    g = sp.add_parser("gen"); g.add_argument("n", type=int); g.add_argument("--seed", type=int, default=1); g.add_argument("--first", type=int, default=0)
    r = sp.add_parser("run"); r.add_argument("--jobs", type=int, default=2)
    sp.add_parser("report")
    a = ap.parse_args()
    {"gen": cmd_gen, "run": cmd_run, "report": cmd_report}[a.cmd](a)


if __name__ == "__main__":
    main()
