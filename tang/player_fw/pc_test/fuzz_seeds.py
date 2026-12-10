# SPDX-License-Identifier: BSD-3-Clause
# fuzz_seeds.py -- seed files for fuzz_tags_cover.c: pictures of several sizes / subsamplings (and a progressive one,
# which the player refuses), and .wv files with APEv2 tags (text, a cover), an APEv2 header, ID3v1, APEv1. BSD.
# Usage: python3 fuzz_seeds.py SOME.wv OUTDIR
import struct, random, io, sys, os
from PIL import Image
random.seed(1)
wv = open(sys.argv[1], 'rb').read()[:20000]
out = sys.argv[2]; os.makedirs(out, exist_ok=True)       # the start of a real .wv (the tag code only looks at the end)
def img(w, h, mode='RGB'):
    im = Image.new('RGB', (w, h)); px = im.load()
    for y in range(h):
        for x in range(w):
            px[x, y] = ((x * 7) & 255, (y * 5) & 255, ((x ^ y) * 3) & 255)
    return im if mode == 'RGB' else im.convert(mode)
def jpg(im, **kw):
    b = io.BytesIO(); im.save(b, 'JPEG', **kw); return b.getvalue()
jpgs = {
 'j420_1425': jpg(img(1425, 1425), quality=85),
 'j444_300x200': jpg(img(300, 200), quality=90, subsampling=0),
 'j422_200x300': jpg(img(200, 300), quality=90, subsampling=1),
 'jgray_500': jpg(img(500, 500, 'L'), quality=80),
 'jsmall_60': jpg(img(60, 60), quality=90),
 'jtiny_1': jpg(img(1, 1), quality=90),
 'jprog_400': jpg(img(400, 400), quality=80, progressive=True),
 'jrst_640x480': jpg(img(640, 480), quality=80, restart_marker_blocks=4) if True else b'',
}
for k, v in jpgs.items(): open(f'{out}/{k}.jpg', 'wb').write(v)
def ape(items, header=False):
    body = b''
    for key, val, flags in items:
        body += struct.pack('<II', len(val), flags) + key + b'\0' + val
    foot = b'APETAGEX' + struct.pack('<IIII', 2000, len(body) + 32, len(items), 0x80000000 if header else 0) + b'\0' * 8
    head = (b'APETAGEX' + struct.pack('<IIII', 2000, len(body) + 32, len(items), 0xA0000000) + b'\0' * 8) if header else b''
    return head + body + foot
def id3(t, a, al):
    f = lambda s: s[:30].ljust(30, b'\0')
    return b'TAG' + f(t) + f(a) + f(al) + b'2026' + b'\0' * 30 + b'\x00'
txt = [(b'Title', 'Ŝtrange “Quotes” – and… Ωmega € ™ ǅ'.encode(), 0), (b'Artist', 'Łódź Øresund Œuvre'.encode(), 0),
       (b'Album', 'Peace by Proxy'.encode(), 0), (b'Year', b'2026', 0)]
cov = (b'Cover Art (Front)', b'cover.jpg\0' + jpgs['j444_300x200'], 2)
open(out + '/a_ape.wv', 'wb').write(wv + ape(txt + [cov]))
open(out + '/b_ape_hdr_id3.wv', 'wb').write(wv + ape([cov] + txt, header=True) + id3(b'T\xe9st', b'\xc6ther', b'Alb'))
open(out + '/c_id3.wv', 'wb').write(wv + id3(b'Only ID3 title \xff\xfe', b'A', b'B'))
open(out + '/d_ape1.wv', 'wb').write(wv + ape([(b'TITLE', b'v1 title', 0)]).replace(struct.pack('<I', 2000), struct.pack('<I', 1000)))
open(out + '/e_bigcover.wv', 'wb').write(wv + ape(txt + [(b'Cover Art (Front)', b'x.jpg\0' + jpgs['j420_1425'], 2)]))
print('seeds:', sorted(os.listdir(out)))
