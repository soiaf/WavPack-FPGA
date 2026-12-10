#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""cover_check.py -- run_test.sh's cover. make JPG: a 600 x 600 test picture (baseline JPEG).
check JPG MEM: the 240 x 240 RGB565 cover wvplayer wrote at +0x200000 (512 bytes per row; mister/rtl/cover_ddr.v) against the
picture reduced with PIL (box filter); passes when the mean difference is small (wvplayer's reduction also sharpens a little).
Writes MEM.cover.png beside the memory file to look at."""
import struct, sys
from PIL import Image
if sys.argv[1] == "make":
    im = Image.new("RGB", (600, 600))
    px = im.load()
    for y in range(600):
        for x in range(600):
            px[x, y] = (x * 255 // 599, y * 255 // 599, 255 if (x // 75 + y // 75) % 2 else 40)
    im.save(sys.argv[2], "JPEG", quality=92, progressive=False)
    sys.exit(0)
ref = Image.open(sys.argv[2]).convert("RGB").resize((240, 240), Image.BOX).load()
m = open(sys.argv[3], "rb").read()
out = Image.new("RGB", (240, 240)); o = out.load()
tot = 0; nz = 0
for y in range(240):
    row = m[0x200000 + 512 * y: 0x200000 + 512 * y + 480]
    for x in range(240):
        v = struct.unpack_from("<H", row, 2 * x)[0]; nz |= v
        r, g, b = (v >> 11) << 3, ((v >> 5) & 63) << 2, (v & 31) << 3
        o[x, y] = (r, g, b)
        rr, gg, bb = ref[x, y]
        tot += abs(r - rr) + abs(g - gg) + abs(b - bb)
out.save(sys.argv[3] + ".cover.png")
mean = tot / (240 * 240 * 3)
print("cover in the memory: mean difference %.1f per channel" % mean)
sys.exit(0 if nz and mean < 12 else 1)
