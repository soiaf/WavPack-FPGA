# SPDX-License-Identifier: GPL-3.0-only
# make_cover_placeholder.py: the "no cover" picture (gamebub/firmware/src/wavart_note.bin): two beamed eighth notes on a stave,
# 120 x 120, 16 levels, two pixels a byte (first in the low nibble); and a preview as the panel shows it (x4).
#   python3 make_cover_placeholder.py wavart_note.bin preview.png
# the "no cover" picture: two beamed eighth notes on a stave, 120 x 120, 16 levels (0 background .. 15 note colour)
from PIL import Image, ImageDraw
import math, sys
S = 8                     # supersampling
N = 120 * S
im = Image.new('L', (N, N), 0); d = ImageDraw.Draw(im)
# stave: five lines, faint (level ~5 of 15)
top, gap = 42 * S, 13 * S
for k in range(5):
    y = top + k * gap
    d.rectangle((8 * S, y - S // 2, N - 8 * S, y + S // 2 - 1), fill=90)
def head(cx, cy):
    # a note head: a filled ellipse tilted by -20 degrees
    a, b, t = 8.5 * S, 6.0 * S, math.radians(-22)
    pts = [(cx + a * math.cos(u) * math.cos(t) - b * math.sin(u) * math.sin(t),
            cy + a * math.cos(u) * math.sin(t) + b * math.sin(u) * math.cos(t)) for u in [i * 2 * math.pi / 64 for i in range(64)]]
    d.polygon(pts, fill=255)
# two notes: heads on the 2nd space from the bottom and on the top line-ish, stems up on the right, one thick beam
h1 = (42 * S, top + 3.5 * gap)
h2 = (78 * S, top + 2.0 * gap)
stem_w = 2.2 * S
x1 = h1[0] + 7.6 * S; x2 = h2[0] + 7.6 * S
y_beam1 = 26 * S; y_beam2 = 20 * S
head(*h1); head(*h2)
d.rectangle((x1 - stem_w, y_beam1, x1, h1[1] - 1 * S), fill=255)
d.rectangle((x2 - stem_w, y_beam2, x2, h2[1] - 1 * S), fill=255)
bw = 5.5 * S   # beam thickness
d.polygon([(x1 - stem_w, y_beam1), (x2, y_beam2), (x2, y_beam2 + bw), (x1 - stem_w, y_beam1 + bw)], fill=255)
small = im.resize((120, 120), Image.BOX)
lv = [min(15, (p * 15 + 127) // 255) for p in small.get_flattened_data()]
# pack two pixels per byte, first pixel in the low nibble
out = bytes((lv[i] | (lv[i + 1] << 4)) for i in range(0, len(lv), 2))
open(sys.argv[1], 'wb').write(out)
# preview: the panel's view (x4), colours as the firmware blends them
BG = (0x26, 0x28, 0x2C); FG = (0xE6, 0xE6, 0xE6)
pv = Image.new('RGB', (120, 120))
pv.putdata([tuple(((BG[c] * (15 - v) + FG[c] * v) // 15) >> 3 << 3 for c in range(3)) for v in lv])
pv.resize((480, 480), Image.NEAREST).save(sys.argv[2])
