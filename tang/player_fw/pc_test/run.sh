#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# run.sh -- builds mkimg (FatFs, read-write copy) and pc_test (the firmware's fileio.c + FatFs read-only + wvs + m5_player on
# the PC), makes a FAT32 and an exFAT card image with test files written in interleaved pieces (fragmented), and plays every
# file through the firmware's card path. Run from anywhere (Linux, cc); prints ALL PASS per image.
set -e
H=$(cd "$(dirname "$0")" && pwd); R=$H/../../..; C=$R/common/c; FF=$R/tang/bl616_link/fw_sdlink/fatfs
B=$R/build_gen/player_pc_test; mkdir -p $B/rw
cp $FF/ff.c $FF/ff.h $FF/ffunicode.c $FF/diskio.h $B/rw/
sed -e 's/#define FF_FS_READONLY 1/#define FF_FS_READONLY 0/' -e 's/#define FF_USE_MKFS 0/#define FF_USE_MKFS 1/' $FF/ffconf.h > $B/rw/ffconf.h
cc -O2 -I$B/rw -o $B/mkimg $H/mkimg.c $B/rw/ff.c $B/rw/ffunicode.c
cc -O2 -DWVS_FILE_HOOKS -I$FF -I$C -I$H/.. -o $B/pc_test $H/pc_test.c $H/../fileio.c $FF/ff.c $FF/ffunicode.c $FF/diskio.c \
   $C/wvs.c $C/m5_player.c $C/unpack_cap.c $C/wputils_cap.c $C/bits.c $C/metadata.c $C/words.c $C/float.c $C/cap_none.c -lm
T=$R/testfiles
FILES="$T/pcm/mono16.wv $T/pcm/hyb__b160__c.wv $T/pcm/hyb__b160__c.wvc $T/dsd64_tones_h.wv $T/pcm/fstereo16.wv $T/dsd256_tones.wv"
for fs in fat32 exfat; do
    $B/mkimg $B/card_$fs.img 64 $fs $FILES
    $B/pc_test $B/card_$fs.img
done
# gapless: three files of one format (mono 16-bit) play as one segment, then a stereo one and a DSD one each on their own
G=$B/gapless; mkdir -p $G
cp $T/pcm/mono16.wv $G/a1.wv; cp $T/pcm/mono16-hh.wv $G/a2.wv; cp $T/pcm/mono16-x6.wv $G/a3.wv
cp $T/pcm/fstereo16.wv $G/b1.wv; cp $T/dsd64_tones_h.wv $G/c1.wv
$B/mkimg $B/card_gapless.img 64 exfat $G/a1.wv $G/a2.wv $G/a3.wv $G/b1.wv $G/c1.wv
EXPECT_SEGS=3+1+1 $B/pc_test $B/card_gapless.img
# the screen and the controls (../ui.inc.c): a folder with four files (three join), a file in the root
cc -O2 -DWVS_FILE_HOOKS -I$FF -I$C -I$H/.. -o $B/pc_ui $H/pc_ui.c $H/../fileio.c $H/../cover.c $H/../tags.c $H/../tjpgd/tjpgd.c $FF/ff.c $FF/ffunicode.c $FF/diskio.c \
   $C/wvs.c $C/m5_player.c $C/unpack_cap.c $C/wputils_cap.c $C/bits.c $C/metadata.c $C/words.c $C/float.c $C/cap_none.c -lm
python3 $H/mkcovers.py make $G $T/pcm/mono16.wv
$B/mkimg $B/card_ui.img 64 exfat $G/a1.wv=/Album/a1.wv $G/a2.wv=/Album/a2.wv $G/a3.wv=/Album/a3.wv $G/b1.wv=/Album/b1.wv \
   $G/c1.wv=/z_single.wv $T/dsd256_tones.wv=/z_dsd256.wv $G/cover_a.jpg=/Album/Cover.JPG $G/tagged.wv=/Tagged/t1.wv $G/id3.wv=/Tagged/t2.wv $G/a1.wv=/Prog/p1.wv $G/cover_p.jpg=/Prog/cover.jpg
COVER_OUT1=$B/cap1.ppm COVER_OUT2=$B/cap2.ppm $B/pc_ui $B/card_ui.img
python3 $H/mkcovers.py check $G $B/cap1.ppm $B/cap2.ppm
