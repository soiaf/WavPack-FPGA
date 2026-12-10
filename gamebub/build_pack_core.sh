#!/bin/bash
# SPDX-License-Identifier: BSD-3-Clause
# build_pack_core.sh: build the pack core (gamebub/pack: the WavPack player as a drop-in Game Bub 1.1 core) for the Game Bub rev 4,
# on the UNMODIFIED upstream framework (no patch: unlike build_player.sh).
#   gamebub/build_pack_core.sh [--author NAME] [--ns-log2 N]
#      --ns-log2 5   m5_core's descriptor queue at 32 slots instead of 16 (16: the 240 x 160 picture
#                    needs the block RAM; 5 needs about 8 tiles more, which do not fit: kept for experiments)
# 1. puts the upstream checkout (~/gamebub-upstream, see fetch_upstream.sh) back to the pinned release's FPGA sources and adds our
#    Chisel wrapper (gamebub/pack/chisel/PackCore.scala) as a new core next to upstream's own (net/gamebub/core/wavpack/)
# 2. copies our Verilog and constraints into one folder for build_core.py's --additional-file-dirs (it takes every file in it):
#    gamebub/pack/rtl (without picorv32.v: the framework has the identical file), the BSD player in common/rtl, gbpk.xdc.
#    stream_decoder.v gets `define RST_BUFG in its copy (the decoder's reset on a global buffer, as build_player.sh's define;
#    upstream's build_core.py has no per-core defines)
# 3. builds with Vivado (gamebub/build_core.sh finds it) and puts the installable core folder in ~/gamebub-build:
#      WavPack.Player/  (core.json, files.json, wavpack.bit)  -> copy the folder to the SD card's /cores/ (as /cores/WavPack.Player/)
#      WavPack.Player.zip  the same, zipped
#      wavpack_rpt.tar.gz  timing / utilisation reports (send these back)
set -e
AUTHOR=""; NS=""
while [ $# -gt 0 ]; do
    case "$1" in
        --author) [ $# -ge 2 ] || { echo "--author needs a name"; exit 2; }; AUTHOR="$2"; shift 2 ;;
        --ns-log2) [ $# -ge 2 ] || { echo "--ns-log2 needs a number"; exit 2; }; NS="$2"; shift 2 ;;
        *) echo "usage: $0 [--author NAME] [--ns-log2 N]"; exit 2 ;;
    esac
done
REPO=$(cd "$(dirname "$0")/.." && pwd)
GB="$REPO/gamebub"
PK="$GB/pack"
UP="${GAMEBUB_UPSTREAM:-$HOME/gamebub-upstream}"
OUT="$HOME/gamebub-build"
ID=WavPack.Player
[ -d "$UP/fpga" ] || { echo "no $UP: run  sh gamebub/fetch_upstream.sh  first"; exit 1; }

echo "== 1/3  upstream FPGA sources (unmodified) + the pack core's wrapper"
git -C "$UP" checkout -q -- fpga
git -C "$UP" clean -fdq -- fpga/src fpga/scripts
mkdir -p "$UP/fpga/src/main/scala/net/gamebub/core/wavpack"
cp "$PK/chisel/PackCore.scala" "$UP/fpga/src/main/scala/net/gamebub/core/wavpack/"
if [ -n "$NS" ]; then
    sed -i "s|\"COV\" -> IntParam(120),|\"COV\" -> IntParam(120),\n    \"NS_LOG2\" -> IntParam($NS),|" "$UP/fpga/src/main/scala/net/gamebub/core/wavpack/PackCore.scala"
    grep -q "NS_LOG2\" -> IntParam($NS)" "$UP/fpga/src/main/scala/net/gamebub/core/wavpack/PackCore.scala" || { echo "could not set NS_LOG2"; exit 1; }
    echo "   NS_LOG2 = $NS"
fi
# the framework's PicoRV32 must be the one the menu was simulated with (ours is it plus a two-line header)
tail -n +3 "$PK/rtl/picorv32.v" | cmp -s - "$UP/fpga/verilog/picorv32.v" || { echo "upstream's verilog/picorv32.v differs from gamebub/pack/rtl/picorv32.v"; exit 1; }

echo "== 2/3  our Verilog and constraints"
STAGE="$UP/fpga/build/wavpack_src"
rm -rf "$STAGE"; mkdir -p "$STAGE"
FILES=(
    "$PK"/rtl/gbpk_core.v "$PK"/rtl/gbpk_reader.v "$PK"/rtl/gbpk_gate.v "$PK"/rtl/gbpk_wfifo.v "$PK"/rtl/gbpk_src48.v
    "$PK"/rtl/gbpk_src48_tab.v "$PK"/rtl/gbpk_i2s_rx.v "$PK"/rtl/gbpk_video.v "$PK"/rtl/gbpk_font.v "$PK"/rtl/gbpk_menu.v
    "$PK"/rtl/gbpk_menu_ram.v
    "$GB/fpga/rtl/gbwv_sdcal.v"
    "$REPO/common/rtl/m5_core.v" "$REPO/common/rtl/m5_play.v" "$REPO/common/rtl/audio_sink5.v" "$REPO/common/rtl/audio_jack.v"
    "$REPO/common/rtl/audio_ring.v" "$REPO/common/rtl/crc32_frame.v" "$REPO/common/rtl/i2s_tx_ce.v" "$REPO/common/rtl/stream_decoder.v"
    "$REPO"/common/rtl/dsd/*.v
    "$REPO/common/rtl/stream_frame_rx.v" "$REPO/common/rtl/stream_byte_fifo3.v" "$REPO/common/rtl/stream_byte_fifo_sd.v"
    "$REPO/common/rtl/sdram_ctrl.v" "$REPO/common/rtl/sdram_byte_port.v" "$REPO/common/rtl/stream_desc_q.v" "$REPO/common/rtl/cfg_queue.v"
    "$REPO/common/rtl/stream_status_tx.v" "$REPO/common/rtl/stream_sample_fifo.v" "$REPO/common/rtl/stream_samples_tx.v"
    "$REPO/common/rtl/stream_bd_tx.v" "$REPO/common/rtl/async_fifo.v"
    "$REPO"/common/rtl/core/*.v
    "$PK/gbpk.xdc"
)
for f in "${FILES[@]}"; do
    [ -f "$f" ] || { echo "missing $f"; exit 1; }
    [ -e "$STAGE/$(basename "$f")" ] && { echo "two files named $(basename "$f")"; exit 1; }
    if [ "$(basename "$f")" = stream_decoder.v ]; then
        { echo '`define RST_BUFG'; cat "$f"; } > "$STAGE/stream_decoder.v"
    else
        cp "$f" "$STAGE/"
    fi
done
echo "   ${#FILES[@]} files in $STAGE"

echo "== 3/3  Chisel + Vivado (about as long as the player's build)"
"$GB/build_core.sh" wavpack net.gamebub.core.wavpack.PackCore --additional-file-dirs "$STAGE"
BUILD="$UP/fpga/build/wavpack"
mkdir -p "$OUT"
rm -rf "$OUT/$ID" "$OUT/$ID.zip"
mkdir -p "$OUT/$ID"
cp "$BUILD/wavpack.bit" "$OUT/$ID/wavpack.bit"
cp "$PK/core/files.json" "$OUT/$ID/"
if [ -n "$AUTHOR" ]; then
    python3 -c 'import json,sys; c=json.load(open(sys.argv[1])); c["metadata"]["author"]=sys.argv[2][:32]; json.dump(c,open(sys.argv[3],"w"),indent=2)' \
        "$PK/core/core.json" "$AUTHOR" "$OUT/$ID/core.json"
else
    cp "$PK/core/core.json" "$OUT/$ID/"
fi
( cd "$OUT" && python3 -c 'import shutil,sys; shutil.make_archive(sys.argv[1], "zip", ".", sys.argv[1])' "$ID" )
( cd "$BUILD" && tar czf "$OUT/wavpack_rpt.tar.gz" $(find . -name "*.rpt" -path "*impl_1*" | grep -E "timing_summary|utilization|clock_utilization|drc|methodology|cdc" ) $(find . -maxdepth 3 -name "*.log" | grep -E "runme|vivado" | head -4) 2>/dev/null ) || true
echo
echo "DONE: $OUT/$ID/  (copy the folder to the SD card's /cores/; then pick a .wvpak when starting \"WavPack Player\")"
echo "      $OUT/$ID.zip, $OUT/wavpack_rpt.tar.gz  (reports: send these back)"
grep -h -A6 "Design Timing Summary" "$BUILD"/*.runs/impl_1/*timing_summary_routed.rpt 2>/dev/null | head -10 || true
grep -h -E "Block RAM Tile|RAMB36/FIFO|RAMB18|DSPs" "$BUILD"/*.runs/impl_1/*utilization_placed.rpt 2>/dev/null | head -6 || true
