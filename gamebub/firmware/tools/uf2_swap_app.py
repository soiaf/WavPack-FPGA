#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# uf2_swap_app.py: make a Game Bub firmware .uf2 from an official release .uf2 and a newly built app image.
#
#   python3 uf2_swap_app.py info OFFICIAL.uf2
#   python3 uf2_swap_app.py swap OFFICIAL.uf2 APP.bin OUT.uf2 [--commit HASH]
#   python3 uf2_swap_app.py extract F.uf2 APP.bin SYSDATA.bin       (the app partition and the system data FAT image)
#   python3 uf2_swap_app.py check F.uf2      (would the Game Bub's updater take every block? The updater says nothing when it
#                                             skips a block; it just never reboots. Run this on the copy you are about to install.)
#
# The official file carries the firmware ("factory" app partition, 1 MB .. 6 MB) and the system data (the FAT partition at
# 6 MB with the boot / GB / GBA bitstreams and BIOS files) plus the device-type tag the updater checks. "swap" keeps the system
# data and the tags and replaces only the app partition with APP.bin (from `espflash save-image --chip esp32s3 ELF APP.bin`),
# so a custom firmware build needs neither the GB / GBA bitstreams nor a rebuilt system data partition.
# UF2 layout as written by upstream firmware/handheld/generate_firmware_uf2.py: 512-byte blocks, 256 payload bytes each,
# family ESP32-S3, the same extension tags after every payload.
import struct, sys

MAGIC0, MAGIC1, MAGIC_END = 0x0A324655, 0x9E5D5157, 0x0AB16F30
APP_START, APP_END = 0x100000, 0x600000          # partitions.csv: factory, 1M + 5M
PAGE = 256
TAG_NAMES = {0xC8A729: "device type", 0x9FC7BC: "firmware version", 0x8A4E54: "commit"}

def read_uf2(path):
    d = open(path, "rb").read()
    if len(d) % 512: sys.exit(f"{path}: size {len(d)} is not a multiple of 512")
    blocks = []
    for i in range(0, len(d), 512):
        m0, m1, flags, addr, size, bno, nblk, fam = struct.unpack_from("<8I", d, i)
        payload = d[i + 32:i + 32 + 476]
        (mend,) = struct.unpack_from("<I", d, i + 508)
        if (m0, m1, mend) != (MAGIC0, MAGIC1, MAGIC_END): sys.exit(f"{path}: bad magic in block {i // 512}")
        if size != PAGE: sys.exit(f"{path}: block {i // 512} has {size} payload bytes (expected {PAGE})")
        blocks.append((flags, addr, fam, payload))
    return blocks

def parse_tags(ext):
    tags, k = [], 0
    while k + 4 <= len(ext):
        (h,) = struct.unpack_from("<I", ext, k)
        if h == 0: break
        tag, ln = h >> 8, h & 0xFF
        if ln < 4: break
        tags.append((tag, ext[k + 4:k + ln]))
        k += (ln + 3) & ~3
    return tags

def pack_tags(tags):
    out = bytearray()
    for tag, data in tags:
        out += struct.pack("<I", (tag << 8) | (4 + len(data))) + data + b"\0" * ((-len(data)) % 4)
    return bytes(out)

def info(path):
    b = read_uf2(path)
    flags, _, fam, payload = b[0]
    print(f"{path}: {len(b)} blocks, flags {flags:08X}, family {fam:08X}")
    for tag, data in parse_tags(payload[PAGE:]):
        v = data.hex() if tag != 0xC8A729 else f"{data[:4]!r} rev {data[6]} product {data[7]}"
        print(f"  tag {tag:06X} ({TAG_NAMES.get(tag, '?')}): {v}")
    seg, start, prev = [], None, None
    for _, a, _, _ in b:
        if start is None: start = a
        elif a != prev + PAGE: seg.append((start, prev + PAGE)); start = a
        prev = a
    seg.append((start, prev + PAGE))
    for s, e in seg:
        part = "app (factory)" if APP_START <= s < APP_END else "system data" if s >= APP_END else "?"
        print(f"  {s:08X} .. {e:08X}  {(e - s) // 1024} KB  {part}")
    return b

def swap(official, app_path, out_path, commit=None):
    b = read_uf2(official)
    flags, _, fam, payload = b[0]
    tags = parse_tags(payload[PAGE:])
    if not any(t == 0xC8A729 for t, _ in tags): sys.exit("the official file has no device-type tag: not a Game Bub firmware .uf2?")
    if commit: tags = [(t, (d if t != 0x8A4E54 else commit.encode())) for t, d in tags]
    ext = pack_tags(tags)
    app = open(app_path, "rb").read()
    if len(app) > APP_END - APP_START: sys.exit(f"app image {len(app)} bytes does not fit the 5 MB app partition")
    app += b"\0" * ((-len(app)) % 4096)
    pages = [(APP_START + k, app[k:k + PAGE]) for k in range(0, len(app), PAGE)]
    pages += [(a, p[:PAGE]) for _, a, _, p in b if not (APP_START <= a < APP_END)]     # system data etc., unchanged
    out = bytearray()
    for i, (a, data) in enumerate(pages):
        body = (data + ext).ljust(476, b"\0")
        out += struct.pack("<8I", MAGIC0, MAGIC1, flags, a, PAGE, i, len(pages), fam) + body + struct.pack("<I", MAGIC_END)
    open(out_path, "wb").write(out)
    print(f"wrote {out_path}: {len(pages)} blocks (app {len(app) // 1024} KB + {len(pages) - len(app) // PAGE} kept)")

def extract(path, app_out, sys_out):
    b = read_uf2(path)
    app = bytearray(); sysd = bytearray()
    for _, a, _, p in b:
        if APP_START <= a < APP_END:
            off = a - APP_START; app[len(app):off + PAGE] = b"\0" * max(0, off + PAGE - len(app)); app[off:off + PAGE] = p[:PAGE]
        elif a >= APP_END:
            off = a - APP_END; sysd[len(sysd):off + PAGE] = b"\0" * max(0, off + PAGE - len(sysd)); sysd[off:off + PAGE] = p[:PAGE]
    open(app_out, "wb").write(app); open(sys_out, "wb").write(sysd)
    print(f"{app_out}: {len(app)} bytes; {sys_out}: {len(sysd)} bytes")

def check(path):
    """The block checks of the Game Bub's updater (firmware/handheld-dfu/src/virtual_disk.rs): it reboots only when every block
    number 0 .. total-1 has been written, and a block whose total differs from the previous one restarts the count."""
    d = open(path, "rb").read()
    problems, total, seen, first_bad = {}, None, set(), None
    if len(d) % 512: problems["size not a multiple of 512"] = 1
    for i in range(0, len(d) - len(d) % 512, 512):
        m0, m1, flags, addr, size, bno, nblk, fam = struct.unpack_from("<8I", d, i)
        (mend,) = struct.unpack_from("<I", d, i + 508)
        why = None
        if (m0, m1, mend) != (MAGIC0, MAGIC1, MAGIC_END): why = "bad magic"
        elif fam != 0xC47E5767: why = "not ESP32-S3"
        elif size != PAGE: why = "payload not 256 bytes"
        elif addr % PAGE or addr >= 16 << 20 or addr < 0x80000: why = "bad address"
        elif total is not None and nblk != total: why = f"total blocks changes from {total} to {nblk}"
        elif bno >= nblk: why = "block number past the total"
        if why:
            problems[why] = problems.get(why, 0) + 1
            if first_bad is None: first_bad = (i // 512, why)
            if why.startswith("total"): total, seen = nblk, set()
            continue
        total = nblk; seen.add(bno)
    missing = (total or 0) - len(seen)
    print(f"{path}: {len(d)} bytes, {len(d) // 512} blocks; header total {total}; blocks the updater would write {len(seen)}")
    for k, v in problems.items(): print(f"  PROBLEM: {k} ({v} blocks)")
    if first_bad: print(f"  first problem at block {first_bad[0]}: {first_bad[1]}")
    if missing or problems:
        print("  BAD: the updater would not finish (no reboot). A file mixing two builds or cut short usually means the copy "
              "kept the old file's length: delete the old file at the destination first, then copy again.")
        return 1
    print("  OK: every block would be written")
    return 0

if __name__ == "__main__":
    a = sys.argv[1:]
    if len(a) >= 2 and a[0] == "info": info(a[1])
    elif len(a) >= 2 and a[0] == "check": sys.exit(check(a[1]))
    elif len(a) >= 4 and a[0] == "extract": extract(a[1], a[2], a[3])
    elif len(a) >= 4 and a[0] == "swap":
        c = a[a.index("--commit") + 1] if "--commit" in a else None
        swap(a[1], a[2], a[3], c)
    else: sys.exit(__doc__ if __doc__ else "usage: uf2_swap_app.py info F.uf2 | swap OFFICIAL.uf2 APP.bin OUT.uf2 [--commit HASH]")
