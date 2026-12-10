# SPDX-License-Identifier: BSD-3-Clause
# mkcovers.py -- test pictures for pc_ui (album covers): a 500 x 400 baseline JPEG (cropped to its centre square and reduced),
# a 60 x 60 one (enlarged), a progressive one (refused), and a copy of a .wv with an APEv2 tag holding a cover and text tags
# (and one with an ID3v1 tag). Then, given the
# pictures pc_ui captured from the FPGA stand-in, compares them with PIL's box reduction of the same square (PSNR).
#   python3 mkcovers.py make OUTDIR WV        python3 mkcovers.py check OUTDIR CAPTURED1.ppm CAPTURED2.ppm
import sys, struct, math
from PIL import Image, ImageDraw
def picture(w, h, seed):
    im = Image.new("RGB", (w, h)); d = ImageDraw.Draw(im)
    for y in range(h):
        for x in range(0, w, 4): d.rectangle([x, y, x + 3, y], fill=((x * 255 // w + seed) % 256, (y * 255 // h) % 256, (seed * 3 + (x ^ y)) % 256))
    d.ellipse([w // 4, h // 4, 3 * w // 4, 3 * h // 4], outline=(255, 255, 255), width=max(1, w // 60))
    d.line([0, 0, w, h], fill=(0, 0, 0), width=max(1, w // 80))
    return im
def ape_tag(items):
    body = b""
    for k, v in items: body += struct.pack("<II", len(v), 2 if k.startswith("Cover") else 0) + k.encode() + b"\0" + v
    foot = lambda flags: b"APETAGEX" + struct.pack("<IIII", 2000, len(body) + 32, len(items), flags) + b"\0" * 8
    return foot(0xA0000000) + body + foot(0x80000000)
def psnr(a, b):
    pa, pb = a.load(), b.load(); se = 0
    for y in range(a.size[1]):
        for x in range(a.size[0]):
            se += sum((pa[x, y][i] - pb[x, y][i]) ** 2 for i in range(3))
    mse = se / (a.size[0] * a.size[1] * 3); return 99 if mse == 0 else 10 * math.log10(255 * 255 / mse)
def ref(path):
    im = Image.open(path).convert("RGB"); w, h = im.size; s = min(w, h)
    r = im.crop(((w - s) // 2, (h - s) // 2, (w - s) // 2 + s, (h - s) // 2 + s)).resize((120, 120), Image.BOX)
    return sharpen(r) if s > 120 else r
def sharpen(im):
    """cover.c's mild unsharp mask on a reduced cover: 1.5 c - (n + s + e + w) / 8, edges repeated"""
    p = im.load(); o = Image.new("RGB", im.size); q = o.load(); W, H = im.size
    for y in range(H):
        for x in range(W):
            c, u, d = p[x, y], p[x, max(y - 1, 0)], p[x, min(y + 1, H - 1)]
            l, r = p[max(x - 1, 0), y], p[min(x + 1, W - 1), y]
            q[x, y] = tuple(min(255, max(0, (12 * c[k] - u[k] - d[k] - l[k] - r[k] + 4) >> 3)) for k in range(3))
    return o
if sys.argv[1] == "make":
    out, wv = sys.argv[2], sys.argv[3]
    picture(500, 400, 10).save(out + "/cover_a.jpg", quality=90)
    picture(60, 60, 99).save(out + "/cover_t.jpg", quality=90)
    picture(300, 300, 50).save(out + "/cover_p.jpg", quality=90, progressive=True)
    jpg = open(out + "/cover_t.jpg", "rb").read()
    # text tags in UTF-8 with letters in and outside Latin-1, a typographic dash, and a second value after a NUL
    title = "Café Ölberg – Łódź Tagged".encode()
    open(out + "/tagged.wv", "wb").write(open(wv, "rb").read() + ape_tag([("TITLE", title), ("Cover Art (Front)", b"cover.jpg\0" + jpg),
                                                                           ("Artist", "  Björk\0Other".encode()), ("Album", b"X")]))
    # an ID3v1 tag only (Latin-1): title and artist
    id3 = b"TAG" + b"Gar\xe7on".ljust(30, b"\0") + b"Zo\xeb".ljust(30, b" ") + b"".ljust(30, b"\0")
    open(out + "/id3.wv", "wb").write(open(wv, "rb").read() + id3.ljust(128, b"\0"))
else:
    out = sys.argv[2]; bad = 0
    for cap, src in ((sys.argv[3], "cover_a.jpg"), (sys.argv[4], "cover_t.jpg")):
        p = psnr(Image.open(cap).convert("RGB"), ref(out + "/" + src))
        print("cover %s: %.1f dB against PIL's box reduction" % (src, p)); bad += p < 24
    print("covers: " + ("ALL PASS" if not bad else "FAILED")); sys.exit(1 if bad else 0)
