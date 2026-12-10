#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# fuzz.sh -- tags.c / cover.c / TJpgDec on mutated tags and pictures under ASan / UBSan, as the Tang (COVER_N 120) and the MiSTer
# player (COVER_N 240, COVER_ACC 240) build them. Usage: sh fuzz.sh [ITERATIONS per run, default 20000]
# TJpgDec is built with -fwrapv: its IDCT overflows int on damaged coefficients (garbage pixels, clipped; wraps on every target).
set -e
H=$(cd "$(dirname "$0")" && pwd); R=$H/../../..; P=$R/tang/player_fw; L=$R/mister/linux
B=$R/build_gen/player_fuzz; mkdir -p $B; cd $B
python3 $H/fuzz_seeds.py $R/testfiles/pcm/mono16.wv $B/seeds > /dev/null
F="-O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer"
for N in 120 240; do
    A=""; [ $N = 240 ] && A="-DCOVER_ACC=240"
    cc $F -fwrapv -DCOVER_N=$N -I$P -c -o tj$N.o $P/tjpgd/tjpgd.c
    cc $F -DCOVER_N=$N $A -I$L -I$P -o fz$N $H/fuzz_tags_cover.c $P/tags.c $P/cover.c tj$N.o $L/ff_posix.c $L/posix_dir.c
done
export ASAN_OPTIONS=detect_leaks=0:abort_on_error=1 UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
fail=0
for N in 120 240; do
    for j in $B/seeds/*.jpg; do r=0; ./fz$N decode $j > /dev/null || r=$?; [ $r = 0 ] || [ $r = 2 ] || [ $r = 3 ] || { echo "decode $j (COVER_N $N) failed"; fail=1; }; done
    ./fz$N fuzz $B/seeds ${1:-20000} $N > fuzz$N.log 2>&1 || { echo "COVER_N $N:"; tail -30 fuzz$N.log; fail=1; }
    tail -1 fuzz$N.log
done
[ $fail = 0 ] && echo "ALL PASS" || echo "FAILED"
