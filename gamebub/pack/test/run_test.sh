#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# run_test.sh -- mkwvpak and wvpak_check on the repository's test files. Prints ALL PASS.
#  1. The MiSTer test's folder (mister/linux/test/run_test.sh): the FIFO bytes of each segment must be those the MiSTer's
#     wvplayer sends to its core for the same files (the same engine, so the same stream), DSD256 included here (the Game Bub
#     core plays it; the MiSTer core refuses it).
#  2. Each file of the gapless pair on its own: its pack's FIFO bytes must be that track's bytes in the joined segment.
#  3. Nested folders (albums), every PCM test file: a pack builds, checks, and leaves out what the core cannot play.
set -e
H=$(cd "$(dirname "$0")" && pwd); P=$H/..; R=$P/../..; T=$R/testfiles
B=$R/build_gen/wvpak_test; rm -rf $B; mkdir -p $B
make -s -C $P
fail=0
M=$B/music; mkdir -p $M
cp $T/pcm/mono16.wv $T/pcm/hyb__b160__c.wv $T/pcm/hyb__b160__c.wvc $T/dsd64_tones_h.wv $T/pcm/fstereo16.wv $T/dsd256_tones.wv $M/
python3 $R/mister/linux/test/cover_check.py make $M/cover.jpg
$P/mkwvpak -q $M $B/a.wvpak
$P/wvpak_check -l $B/a.wvpak > $B/a.txt || { cat $B/a.txt; echo "FAILED: check of a.wvpak"; fail=1; }
cat $B/a.txt
grep -q "segment 1: tracks 2..2, FIFO 1 109018 bytes 7a878be1, FIFO 2 0 bytes" $B/a.txt || { echo "MISMATCH: dsd64_tones_h"; fail=1; }
grep -q "segment 2: tracks 3..4, FIFO 1 105024 bytes .*, FIFO 2 201630 bytes 06780372" $B/a.txt || { echo "MISMATCH: fstereo16 + hyb__b160__c"; fail=1; }
grep -q "segment 3: tracks 5..5, FIFO 1 55574 bytes 9c2ae374, FIFO 2 0 bytes" $B/a.txt || { echo "MISMATCH: mono16"; fail=1; }
grep -q "segment 0: tracks 1..1, FIFO 1 615214 bytes" $B/a.txt || { echo "MISMATCH: dsd256_tones"; fail=1; }
grep -q "1 covers" $B/a.txt || { echo "MISSING: the cover"; fail=1; }
# 2.
for f in fstereo16 hyb__b160__c; do
    mkdir -p $B/one_$f; cp $T/pcm/$f.wv* $B/one_$f/
    $P/mkwvpak -q $B/one_$f $B/one_$f.wvpak
    $P/wvpak_check $B/one_$f.wvpak > $B/one_$f.txt || { cat $B/one_$f.txt; echo "FAILED: check of one_$f"; fail=1; }
    want=$(grep "^segment 0:" $B/one_$f.txt | sed 's/.*FIFO 1/FIFO 1/')
    n=3; [ $f = hyb__b160__c ] && n=4
    grep -q "track $n: $want" $B/a.txt || { echo "MISMATCH: $f alone ($want) and in the joined segment"; fail=1; }
done
# 3.
N=$B/nested; mkdir -p "$N/Artist A/Album 1" "$N/artist b/Album 2" "$N/artist b/Album 2/Disc 2"
cp $T/pcm/*.wv "$N/Artist A/Album 1/"
cp $T/pcm/hyb__b160__c.wv* $T/pcm/mono16.wv "$N/artist b/Album 2/"
cp $T/dsd128_chirp_h.wv $T/dsd64_mono_chirp.wv "$N/artist b/Album 2/Disc 2/"
cp $T/pcm/fstereo16.wv "$N/"
$P/mkwvpak --name "Test collection" $N $B/n.wvpak > $B/n_build.txt
$P/wvpak_check -l $B/n.wvpak > $B/n.txt || { cat $B/n_build.txt $B/n.txt; echo "FAILED: check of n.wvpak"; fail=1; }
grep -q '"Test collection", .* 4 albums' $B/n.txt || { cat $B/n.txt; echo "MISMATCH: the nested folders' albums"; fail=1; }
grep -q "left out" $B/n_build.txt || { echo "MISSING: files the core cannot play left out"; fail=1; }
grep -c "left out" $B/n_build.txt | sed 's/^/files left out: /'
grep "^segment" $B/n.txt | wc -l | sed 's/^/segments: /'
# 4. a long gapless run (12 files of one format: more than the engine's ring of 8 tracks) is one segment
L=$B/long; mkdir -p $L
for i in 01 02 03 04 05 06 07 08 09 10 11 12; do cp $T/pcm/mono16.wv $L/t$i.wv; done
$P/mkwvpak -q $L $B/l.wvpak
$P/wvpak_check $B/l.wvpak > $B/l.txt || { cat $B/l.txt; echo "FAILED: check of l.wvpak"; fail=1; }
grep -q "^segment 0: tracks 1..12, FIFO 1 666888 bytes" $B/l.txt || { cat $B/l.txt; echo "MISMATCH: 12 files in one gapless segment"; fail=1; }
[ $(grep -c "track .*: FIFO 1 55574 bytes 9c2ae374" $B/l.txt) = 12 ] || { echo "MISMATCH: the long run's tracks"; fail=1; }
[ $fail = 0 ] && echo "ALL PASS" || { echo "FAILED"; exit 1; }
