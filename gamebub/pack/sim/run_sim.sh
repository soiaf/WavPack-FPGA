#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# run_sim.sh -- the Game Bub pack core (gamebub/pack/rtl) in simulation with a model of the MCU (gbpk_tb.v).
# Needs Verilator 5 (--timing; the OSS CAD Suite's) and a C compiler. From the repository root:
#   sh gamebub/pack/sim/run_sim.sh [scenario ...]      scenarios: play jump jump2 pause slow menu (default: all); also, only
#                                                       when named: ns5 (playing through with NS_LOG2 5: 32 descriptor slots)
# Needs iverilog too (the converter's unit test).
# Each scenario builds a pack of short pieces of the test files (mkwvpak --trim), the expected output of every run from the C
# reference decoder (pack_expect.c), and plays it in the core. Prints ALL PASS.
set -e
R=$(pwd); P=$R/gamebub/pack; S=$P/sim; C=$R/common/c; B=$R/build_gen/wvpak_sim; mkdir -p $B
make -s -C $P
cc -O2 -w -I$C -o $B/pack_expect $S/pack_expect.c $C/wv_stream_gen.c $C/dsd_ref.c $C/unpack_cap.c $C/wputils_cap.c $C/bits.c \
   $C/metadata.c $C/words.c $C/float.c -lm
# the 48 kHz converter: its model's checks, its tables (generated from the model), and the RTL against the model's vectors
cc -O2 -w -o $B/src48_test $P/src48/src48_test.c $P/src48/src48.c -lm
cc -O2 -w -o $B/src48_gen $P/src48/src48_gen.c $P/src48/src48.c -lm
$B/src48_gen $B/gbpk_src48_tab.v
cmp -s $B/gbpk_src48_tab.v $P/rtl/gbpk_src48_tab.v || { echo "gamebub/pack/rtl/gbpk_src48_tab.v is not what src48_gen makes (run it)"; exit 1; }
$B/src48_test --vec $B/s48.vec > $B/src48_test.txt || { cat $B/src48_test.txt; exit 1; }
tail -1 $B/src48_test.txt | sed 's/^/src48 model: /'
iverilog -g2005 -o $B/s48tb.vvp $S/gbpk_src48_tb.v $P/rtl/gbpk_src48.v $P/rtl/gbpk_src48_tab.v
vvp -n $B/s48tb.vvp +vec=$B/s48.vec | grep -E "SRC48|ERROR" | head -5
vvp -n $B/s48tb.vvp +vec=$B/s48.vec | grep -q "SRC48 BIT-EXACT: PASS" || exit 1
build () {   # binary, extra Verilator options
    if [ ! -x $B/$1/gbpk_vl ] || [ -n "$(find $P/rtl $S/gbpk_tb.v $R/common/rtl -newer $B/$1/gbpk_vl -name '*.v' 2>/dev/null | head -1)" ]; then
        verilator --binary --timing -Wno-fatal -Wno-lint -Wno-style -Wno-WIDTH -Wno-MULTIDRIVEN --top-module gbpk_tb -DRST_BUFG $2 \
            -Mdir $B/$1 -j 2 -O2 $(cat $S/files.txt) $R/common/rtl/core/*.v -o gbpk_vl > $B/$1_build.log 2>&1 || { tail -30 $B/$1_build.log; exit 1; }
    fi
}
build vl ""
build vl_r10 "-GRING_AW=10 -GSTART_FILL=512"
build vl_menu "-GAUTOPLAY=0"
echo " $* " | grep -q " ns5 " && build vl_ns5 "-GNS_LOG2=5"
T=$R/testfiles; M=$B/music
if [ ! -d $M ]; then
    mkdir -p $M/a $M/b
    cp $T/dsd256_tones.wv $T/dsd64_tones_h.wv $M/a/
    cp $T/pcm/fstereo16.wv $T/pcm/hyb__b160__c.wv $T/pcm/hyb__b160__c.wvc $T/pcm/fstereo16-x6.wv $T/pcm/mono16.wv $M/b/
fi
cp $S/cover_test.jpg $M/b/cover.jpg
TRIM="--trim 0.1 0.02"
$P/mkwvpak -q $TRIM --manifest $B/s.man $M $B/s.wvpak
$P/wvpak_check $B/s.wvpak > $B/s.check || { cat $B/s.check; exit 1; }
$B/pack_expect $TRIM $B/s.man $B/s.exp.hex > $B/s.exp.txt
NTR=$(wc -l < $B/s.man)
cat $B/s.exp.txt
fail=0
run () {   # name, binary, extra plusargs
    n=$1; v=$2; shift 2
    $B/$v/gbpk_vl +pack=$B/s.wvpak +exp=$B/s.exp.hex +ntr=$NTR +slog=$B/$n.slog "$@" > $B/$n.log 2>&1 || true
    $B/src48_test --check $B/$n.slog > $B/$n.s48 2>&1 || true
    if grep -q "ALL PACK CHECKS PASSED" $B/$n.log && grep -q ": PASS" $B/$n.s48; then
        echo "$n: PASS ($(grep -c '^  run ' $B/$n.log) runs; $(grep -o '48 kHz: [0-9]* frames out' $B/$n.log); converter = model)"
    else echo "$n: FAIL (see $B/$n.log)"; grep ERROR $B/$n.log | head -5; cat $B/$n.s48; fail=1; fi
}
want () { [ -z "$SEL" ] || echo " $SEL " | grep -q " $1 "; }
SEL="$*"
# play: the whole pack, as it comes (autoplay from track 1, playing on through every segment)
want play && run play vl +maxms=400
# ns5: as play, with m5_core's descriptor queue at 32 slots
echo " $SEL " | grep -q " ns5 " && run ns5 vl_ns5 +maxms=400
# jump: into the middle of the gapless segment (track 4, the .wvc file), then playing on
if want jump; then printf '8000 1 3\n' > $B/jump.script; run jump vl +script=$B/jump.script +maxms=400; fi
# jump2: to track 2 while track 1 (DSD256) plays, then playing on through the rest
if want jump2; then printf '20000 1 1\n' > $B/jump2.script; run jump2 vl +script=$B/jump2.script +maxms=400; fi
# pause: a 30 ms pause in the gapless segment, with a short ring (the decoder waits on it, so the output stops and goes on);
# the output's CRC stays the reference's
if want pause; then printf '110000 2 0\n140000 3 0\n' > $B/pause.script; run pause vl_r10 +script=$B/pause.script +maxms=500; fi
# slow: a slow card (2 ms per FileRead, 2 MB/s): frames wait mid-way for their bytes
want slow && run slow vl +lat_us=2000 +mbps=2 +maxms=500
# menu: no autoplay; the menu's own screen and buttons, on a pack of longer pieces (m.wvpak): down to the second album, A (its
# tracks), down three times, A (plays its fourth track, the last: the run checked is from there), START (pause), SELECT (the
# tracks while playing), START (go on); pictures of the screen as $B/menu_shots/shot_N.ppm (1 the albums, 2 an album's tracks,
# 3 now playing, with the cover, 4 paused, 5 the tracks while playing)
if want menu; then
    $P/mkwvpak -q --trim 0.1 0.15 --manifest $B/m.man $M $B/m.wvpak
    $P/wvpak_check $B/m.wvpak > $B/m.check || { cat $B/m.check; exit 1; }
    $B/pack_expect --trim 0.1 0.15 $B/m.man $B/m.exp.hex > $B/m.exp.txt
    mkdir -p $B/menu_shots; rm -f $B/menu_shots/*.ppm
    printf '%s\n' '20000 6 1' '30000 4 32' '60000 4 1' '95000 6 2' '100000 4 32' '125000 4 32' '150000 4 32' '175000 4 1' \
        '240000 6 3' '255000 4 1024' '270000 6 4' '290000 4 2048' '300000 6 5' '320000 4 1024' > $B/menu.script
    $B/vl_menu/gbpk_vl +pack=$B/m.wvpak +exp=$B/m.exp.hex +ntr=$(wc -l < $B/m.man) +slog=$B/menu.slog +script=$B/menu.script \
        +shots=$B/menu_shots +maxms=1000 > $B/menu.log 2>&1 || true
    $B/src48_test --check $B/menu.slog > $B/menu.s48 2>&1 || true
    if grep -q "ALL PACK CHECKS PASSED" $B/menu.log && grep -q ": PASS" $B/menu.s48 && [ -f $B/menu_shots/shot_5.ppm ]; then
        echo "menu: PASS ($(grep -c '^  run ' $B/menu.log) runs; converter = model; screens in $B/menu_shots)"
    else echo "menu: FAIL (see $B/menu.log)"; grep ERROR $B/menu.log | head -5; cat $B/menu.s48; fail=1; fi
fi
[ $fail = 0 ] && echo "ALL PASS" || { echo "FAILED"; exit 1; }
