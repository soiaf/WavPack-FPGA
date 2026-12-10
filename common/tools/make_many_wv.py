#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""make_many_wv.py -- a folder of many small .wv files, for testing the Game Bub player's file browser (memory headroom with
long listings and long names, sorting, filtering).

    python make_many_wv.py SOURCE.wv OUTDIR [--count 300] [--max-name 200] [--subdirs 20] [--extras]

Every file is a copy of SOURCE.wv (a short, valid WavPack file, e.g. testfiles/pcm/fstereo16.wv: 1 s), so each one plays; with
a SOURCE.wvc next to it, every copy gets its .wvc too. The names mix short, medium and long (up to --max-name characters,
FAT's limit is 255), some with upper-case .WV, some with accented letters. The player shows a folder 50 entries a page, so a
--count above 50 also tests paging.

--subdirs N: also N sub-folders (listed first), each holding 3 copies.
--extras: also files the browser must hide or skip: hidden files (".name.wv", "._name.wv" as macOS leaves them), .wvc files
          without their .wv, and other file types (.txt, .flac, .jpg).
"""
import argparse, os, random, shutil, sys

WORDS = ("allegro adagio andante largo presto scherzo minuet rondo sonata nocturne prelude etude fugue toccata overture "
         "symphony concerto variations live remastered deluxe edition bonus track demo session take mono stereo "
         "part movement act scene suite medley interlude reprise extended version radio edit acoustic").split()
ACCENTED = ["Café", "Señor", "Über", "Déjà vu", "Ångström", "Noël", "Mañana", "Größe"]

def make_name(i, rng, max_len):
    kind = rng.random()
    target = 12 if kind < 0.4 else 45 if kind < 0.8 else rng.randint(100, max_len)
    parts = [f"{i:03d} -"]
    if rng.random() < 0.15:
        parts.append(rng.choice(ACCENTED))
    while len(" ".join(parts)) < target:
        parts.append(rng.choice(WORDS))
    stem = " ".join(parts)
    ext = ".WV" if rng.random() < 0.1 else ".wv"
    return stem[: max(8, min(max_len, 250) - len(ext))].rstrip() + ext

def copy_pair(src, wvc, dst):
    shutil.copyfile(src, dst)
    if wvc:
        shutil.copyfile(wvc, dst[:-3] + (".WVC" if dst.endswith(".WV") else ".wvc"))

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("source"); ap.add_argument("outdir")
    ap.add_argument("--count", type=int, default=300)
    ap.add_argument("--max-name", type=int, default=200)
    ap.add_argument("--subdirs", type=int, default=0)
    ap.add_argument("--extras", action="store_true")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    if not a.source.lower().endswith(".wv") or not os.path.isfile(a.source):
        sys.exit(f"{a.source}: not a .wv file")
    wvc = a.source[:-3] + ".wvc"
    wvc = wvc if os.path.isfile(wvc) else None
    rng = random.Random(a.seed)
    os.makedirs(a.outdir, exist_ok=True)
    names = set()
    for i in range(a.count):
        n = make_name(i, rng, a.max_name)
        while n.lower() in names:
            n = n[:-3] + "x" + n[-3:]
        names.add(n.lower())
        copy_pair(a.source, wvc, os.path.join(a.outdir, n))
    for d in range(a.subdirs):
        sub = os.path.join(a.outdir, f"Folder {d:02d} - " + " ".join(rng.choice(WORDS) for _ in range(rng.randint(1, 8))))
        os.makedirs(sub, exist_ok=True)
        for k in range(3):
            copy_pair(a.source, wvc, os.path.join(sub, f"{k + 1:02d} - track {k + 1}.wv"))
    if a.extras:
        for n in (".hidden.wv", "._000 - macos metadata.wv"):
            shutil.copyfile(a.source, os.path.join(a.outdir, n))
        shutil.copyfile(a.source, os.path.join(a.outdir, "orphan correction file.wvc"))
        for n in ("notes.txt", "cover.jpg", "track.flac"):
            with open(os.path.join(a.outdir, n), "wb") as f:
                f.write(b"not a WavPack file\n")
    total = a.count + 3 * a.subdirs
    print(f"{a.outdir}: {a.count} .wv files" + (f" + {a.subdirs} folders of 3" if a.subdirs else "")
          + (" (+ .wvc each)" if wvc else "") + (", plus files to hide" if a.extras else "")
          + f"; {total} playable files, {a.count + a.subdirs} entries in the top folder"
          + (f" ({(a.count + a.subdirs + 49) // 50} pages of 50 in the player)" if a.count + a.subdirs > 50 else ""))

if __name__ == "__main__":
    main()
