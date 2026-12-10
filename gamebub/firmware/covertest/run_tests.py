# SPDX-License-Identifier: GPL-3.0-only
# run_tests.py COVER.jpg [COVER2.jpg]: the cover decoder's tests; COVER.jpg (a square baseline JPEG, e.g. 700 x 700) is the
# source of the generated cases; both are also decoded as they are.
import subprocess, io, math, os, random, sys
from PIL import Image
if len(sys.argv) < 2: sys.exit('usage: run_tests.py COVER.jpg [COVER2.jpg]')
C1 = sys.argv[1]; C2 = sys.argv[2] if len(sys.argv) > 2 else sys.argv[1]
def psnr(a, b):
    a = a.convert('RGB').tobytes(); b = b.convert('RGB').tobytes()
    mse = sum((x - y) ** 2 for x, y in zip(a, b)) / len(a)
    return 99 if mse == 0 else 10 * math.log10(255 * 255 / mse)
def ref(src):
    im = Image.open(src).convert('RGB'); w, h = im.size; s = min(w, h)
    im = im.crop(((w - s) // 2, (h - s) // 2, (w - s) // 2 + s, (h - s) // 2 + s))
    return im.resize((120, 120), Image.LANCZOS)
def run(f, *a):
    r = subprocess.run(['./covertest', f, *a, 'out.ppm'], capture_output=True, text=True)
    return r.returncode, r.stdout.strip() + r.stderr.strip()[:300]
src = Image.open(C1).convert('RGB')
cases = []
def save(name, im, **kw): im.save(name, **kw); return name
cases.append(('cover 1 as given', C1, 0))
cases.append(('cover 2 as given', C2, 0))
cases.append(('1500 baseline 4:2:0', save('c1500.jpg', src.resize((1500, 1500)), quality=90), 0))
cases.append(('500 baseline 4:4:4', save('c500.jpg', src.resize((500, 500)), quality=90, subsampling=0), 0))
cases.append(('640x480 (crop)', save('c640.jpg', src.resize((640, 480)), quality=85), 0))
cases.append(('60x60 (upscale)', save('c60.jpg', src.resize((60, 60)), quality=90), 0))
cases.append(('121x121', save('c121.jpg', src.resize((121, 121)), quality=90), 0))
cases.append(('grey 400', save('cg.jpg', src.resize((400, 400)).convert('L'), quality=90), 0))
cases.append(('progressive (refused)', save('cp.jpg', src.resize((500, 500)), quality=90, progressive=True), 2))
cases.append(('png (refused)', save('c.png', src.resize((200, 200))), 2))
data = open('c500.jpg', 'rb').read()
open('trunc.jpg', 'wb').write(data[:len(data) // 2])
cases.append(('truncated', 'trunc.jpg', 3))
blob = os.urandom(5000) + data + os.urandom(3000)
open('embed.bin', 'wb').write(blob)
fails = 0
for name, f, want in cases:
    rc, out = run(f)
    line = f'{name:24} rc {rc}  {out}'
    if rc == 0:
        p = psnr(Image.open('out.ppm'), ref(f)); line += f'  PSNR vs Lanczos {p:.1f} dB'
        if p < 20: fails += 1; line += '  LOW'
    if rc != want: fails += 1; line += f'  WANT {want}'
    print(line)
rc, out = run('embed.bin', '5000', str(len(data)))
p = psnr(Image.open('out.ppm'), ref('c500.jpg')) if rc == 0 else 0
print(f"{'embedded at 5000':24} rc {rc}  {out}  PSNR {p:.1f}"); fails += rc != 0
for i in range(300):     # damaged JPEGs: never crash (ASan / UBSan), any result
    d = bytearray(data); 
    for _ in range(random.randint(1, 20)): d[random.randrange(2, len(d))] = random.randrange(256)
    if random.random() < 0.3: d = d[:random.randrange(2, len(d))]
    open('dmg.jpg', 'wb').write(d)
    r = subprocess.run(['./covertest', 'dmg.jpg', 'out.ppm'], capture_output=True, text=True)
    ub = [l for l in r.stderr.splitlines() if 'runtime error' in l and 'tjpgd.c' not in l]
    if 'ERROR: AddressSanitizer' in r.stderr or ub or r.returncode > 10 or r.returncode < 0:
        fails += 1; print('DAMAGED CRASH', r.returncode, r.stderr[:300]); break
    if 'order-errors 0' not in r.stdout: fails += 1; print('DAMAGED ORDER', r.stdout); break
print('300 damaged JPEGs done')
print('FAILS', fails)
