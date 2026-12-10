#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# run_test.sh -- wvplayer (the MiSTer player's Linux side) on this PC against core_emu (the core's part in software), through
# a memory file in place of the DDR3. A music folder with the player firmware's test files; the "gamepad" presses
# A at 2 s (play the folder from its first file). Each stream's FIFO bytes are compared with tang/player_fw/pc_test (the same
# files through the Tang firmware's card path). Prints ALL PASS.
set -e
H=$(cd "$(dirname "$0")" && pwd); L=$H/..; R=$L/../..; C=$R/common/c; T=$R/testfiles
B=$R/build_gen/mister_linux_test; mkdir -p $B
make -s -C $L CC=cc STATIC= OUT=$B/wvplayer
cc -O2 -I$C -o $B/core_emu $H/core_emu.c
M=$B/music; rm -rf $M; mkdir -p $M
cp $T/pcm/mono16.wv $T/pcm/hyb__b160__c.wv $T/pcm/hyb__b160__c.wvc $T/dsd64_tones_h.wv $T/pcm/fstereo16.wv $T/dsd256_tones.wv $M/
# a cover for the folder (240 x 240, written by wvplayer straight into the memory, checked after the run)
python3 $H/cover_check.py make $M/cover.jpg
rm -f $B/mem; truncate -s 2228224 $B/mem
$B/core_emu $B/mem ${DUR:-30000} 2000:10 > $B/core_emu.txt &
E=$!
sleep 0.3
WVM_MEM=$B/mem WVM_ANYCORE=1 $B/wvplayer $M > $B/wvplayer.txt 2>&1 &
P=$!
wait $E || true
kill $P 2>/dev/null || true
cat $B/core_emu.txt
echo "---- wvplayer's log:"; cat $B/wvplayer.txt
# expected (tang/player_fw/pc_test, the same files): DSD256 refused (bit 7 off, as the MiSTer core; its first block, 2048 bytes,
# is stream 1), then dsd64_tones_h alone,
# fstereo16 + hyb__b160__c joined (55554 + 49470 bytes; FIFO 2 the .wvc), mono16 alone
fail=0
grep -q "stream 2: FIFO 1 109018 bytes 7a878be1, FIFO 2 0 bytes" $B/core_emu.txt || { echo "MISMATCH: dsd64_tones_h"; fail=1; }
grep -q "stream 3: FIFO 1 105024 bytes .*, FIFO 2 201630 bytes 06780372" $B/core_emu.txt || { echo "MISMATCH: fstereo16 + hyb__b160__c"; fail=1; }
grep -q "stream 4: FIFO 1 55574 bytes 9c2ae374, FIFO 2 0 bytes" $B/core_emu.txt || { echo "MISMATCH: mono16"; fail=1; }
grep -qi "dsd256" $B/wvplayer.txt || { echo "MISSING: the DSD256 refusal in the log"; fail=1; }
grep -q "end of the folder" $B/wvplayer.txt || { echo "MISSING: end of the folder"; fail=1; }
python3 $H/cover_check.py check $M/cover.jpg $B/mem || { echo "MISMATCH: the cover in the memory"; fail=1; }
[ $fail = 0 ] && echo "ALL PASS" || echo "FAILED"
# the core reloaded (another core, then the WavPack core again): wvplayer notices (no STATUS for 3 s), waits, connects again,
# draws the whole screen anew and plays again
rm -f $B/mem; truncate -s 2228224 $B/mem
$B/core_emu $B/mem 6000 > $B/emu_a.txt &
E=$!; sleep 0.3
WVM_MEM=$B/mem WVM_ANYCORE=1 $B/wvplayer $M > $B/wvplayer2.txt 2>&1 &
P=$!
wait $E || true
sleep 5                                                  # (no core for 5 s)
$B/core_emu $B/mem 12000 2000:10 > $B/emu_b.txt
kill $P 2>/dev/null || true
f2=0
grep -q "WavPack player" $B/emu_b.txt || { echo "MISSING: the screen after the core came back"; f2=1; }
grep -q "stream 2: FIFO 1 109018 bytes 7a878be1" $B/emu_b.txt || { echo "MISSING: playing after the core came back"; f2=1; }
grep -q "the core stopped answering" $B/wvplayer2.txt || { echo "MISSING: the core going away noticed"; f2=1; }
[ $f2 = 0 ] && echo "reconnect: ALL PASS" || { echo "reconnect: FAILED"; cat $B/wvplayer2.txt; }
# another core loaded while playing: wvplayer stops writing to the shared memory at once (MiSTer's
# /tmp/CORENAME, checked every 100 ms), says so, and connects again when the WavPack core is back
rm -f $B/mem; truncate -s 2228224 $B/mem; echo WavPack > $B/corename
$B/core_emu $B/mem 12000 2000:10 > $B/emu_c.txt &
E=$!; sleep 0.3
WVM_MEM=$B/mem WVM_CORENAME=$B/corename $B/wvplayer $M > $B/wvplayer3.txt 2>&1 &
P=$!
sleep 4; echo MENU > $B/corename; sleep 0.5
h1=$(od -An -tx4 -j8 -N4 $B/mem; od -An -tx4 -j32 -N4 $B/mem); c1=$(od -An -tx4 -j$((0x200000)) -N64 $B/mem | md5sum); sleep 2
h2=$(od -An -tx4 -j8 -N4 $B/mem; od -An -tx4 -j32 -N4 $B/mem); c2=$(od -An -tx4 -j$((0x200000)) -N64 $B/mem | md5sum)
echo WavPack > $B/corename
wait $E || true
kill $P 2>/dev/null || true
f3=0
[ "$h1" = "$h2" ] && [ "$c1" = "$c2" ] || { echo "WRITTEN: the ring header ($h1 -> $h2) or the cover after another core was loaded"; f3=1; }
grep -q "MiSTer loaded another core (MENU)" $B/wvplayer3.txt || { echo "MISSING: the other core noticed"; f3=1; }
[ $(grep -c "core connected" $B/wvplayer3.txt) -ge 2 ] || { echo "MISSING: connected again after the WavPack core came back"; f3=1; }
[ $f3 = 0 ] && echo "another core: ALL PASS" || { echo "another core: FAILED"; cat $B/wvplayer3.txt; }
