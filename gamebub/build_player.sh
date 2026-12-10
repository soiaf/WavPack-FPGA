#!/bin/bash
# SPDX-License-Identifier: CERN-OHL-S-2.0
# build_player.sh: build the WavPack player bitstream for the Game Bub rev 4 (the Game Bub as an m5_host board over USB).
#   gamebub/build_player.sh [--define NAME ...]
#      --define OLD_DECORR   the old decoder core instead of the decorrelation pipeline (the default);
#                            output wavplayer_old_decorr.bit
# 1. puts the upstream checkout (~/gamebub-upstream, see fetch_upstream.sh) back to the pinned release's (fetch_upstream.sh) FPGA sources and applies
#    patches/fpga-player.patch (the platform's AudioI2sV0 interface, extra build files) and our Chisel wrapper fpga/chisel/WavPlayerCore.scala
# 2. passes our Verilog (gamebub/fpga/rtl, the BSD player in common/rtl) and gamebub/fpga/gbwv.xdc to upstream's build_core.py
# 3. builds with Vivado (gamebub/build_core.sh finds it) and copies the result and its reports to ~/gamebub-build:
#      wavplayer.bit          -> copy to the Game Bub's SD card as  wavplayer/wavplayer.bit
#      wavplayer_rpt.tar.gz   timing / utilisation reports (send these back)
set -e
DEFS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --define) [ $# -ge 2 ] || { echo "--define needs a name"; exit 2; }; DEFS+=("$2"); shift 2 ;;
        *) echo "usage: $0 [--define NAME ...]"; exit 2 ;;
    esac
done
TAG=""; for d in "${DEFS[@]}"; do TAG="${TAG}_$(echo "$d" | tr 'A-Z' 'a-z')"; done
REPO=$(cd "$(dirname "$0")/.." && pwd)
GB="$REPO/gamebub"
UP="${GAMEBUB_UPSTREAM:-$HOME/gamebub-upstream}"
OUT="$HOME/gamebub-build"
[ -d "$UP/fpga" ] || { echo "no $UP: run  sh gamebub/fetch_upstream.sh  first"; exit 1; }

echo "== 1/3  upstream FPGA sources + the player's patch and wrapper"
git -C "$UP" checkout -q -- fpga
git -C "$UP" clean -fdq -- fpga/src fpga/scripts
git -C "$UP" apply "$GB/patches/fpga-player.patch"
mkdir -p "$UP/fpga/src/main/scala/net/gamebub/core/wavplayer"
cp "$GB/fpga/chisel/WavPlayerCore.scala" "$UP/fpga/src/main/scala/net/gamebub/core/wavplayer/"

echo "== 2/3  our Verilog and constraints"
FILES=(
    "$GB/fpga/rtl/gbwv_core.v" "$GB/fpga/rtl/gbwv_video.v" "$GB/fpga/rtl/gbwv_fifo.v" "$GB/fpga/rtl/gbwv_sdcal.v"
    "$REPO/common/rtl/m5_core.v" "$REPO/common/rtl/m5_play.v" "$REPO/common/rtl/audio_sink5.v" "$REPO/common/rtl/audio_jack.v"
    "$REPO/common/rtl/audio_ring.v" "$REPO/common/rtl/crc32_frame.v" "$REPO/common/rtl/i2s_tx_ce.v" "$REPO/common/rtl/stream_decoder.v"
    "$REPO"/common/rtl/dsd/*.v
    "$REPO/common/rtl/stream_frame_rx.v" "$REPO/common/rtl/stream_byte_fifo3.v" "$REPO/common/rtl/stream_byte_fifo_sd.v"
    "$REPO/common/rtl/sdram_ctrl.v" "$REPO/common/rtl/sdram_byte_port.v" "$REPO/common/rtl/stream_desc_q.v" "$REPO/common/rtl/cfg_queue.v"
    "$REPO/common/rtl/stream_status_tx.v" "$REPO/common/rtl/stream_sample_fifo.v" "$REPO/common/rtl/stream_samples_tx.v"
    "$REPO/common/rtl/stream_bd_tx.v" "$REPO/common/rtl/async_fifo.v"
    "$REPO"/common/rtl/core/*.v
    "$GB/fpga/gbwv.xdc"
)
# the old core (common/rtl/core_old) only with --define OLD_DECORR
for d in "${DEFS[@]}"; do if [ "$d" = OLD_DECORR ]; then FILES+=("$REPO"/common/rtl/core_old/*.v); fi; done
for f in "${FILES[@]}"; do [ -f "$f" ] || { echo "missing $f"; exit 1; }; done
export GAMEBUB_EXTRA_FILES=$(IFS=:; echo "${FILES[*]}")
# RST_BUFG: the decoder core's reset on a global buffer, as in the Edge board's 75 MHz Vivado build (common/rtl/stream_decoder.v)
export GAMEBUB_EXTRA_DEFINES=$(IFS=:; echo "RST_BUFG${DEFS[*]:+:${DEFS[*]}}")
echo "   ${#FILES[@]} files, defines $GAMEBUB_EXTRA_DEFINES"

echo "== 3/3  Chisel + Vivado (about as long as the Edge board's 75 MHz build)"
"$GB/build_core.sh" wavplayer net.gamebub.core.wavplayer.WavPlayerCore
BUILD="$UP/fpga/build/wavplayer"
mkdir -p "$OUT"
cp "$BUILD/wavplayer.bit" "$OUT/wavplayer$TAG.bit"
( cd "$BUILD" && tar czf "$OUT/wavplayer${TAG}_rpt.tar.gz" $(find . -name "*.rpt" -path "*impl_1*" | grep -E "timing_summary|utilization|clock_utilization|drc|methodology" ) $(find . -maxdepth 3 -name "*.log" | grep -E "runme|vivado" | head -4) 2>/dev/null ) || true
echo
echo "DONE: $OUT/wavplayer$TAG.bit  (copy to the SD card as wavplayer/wavplayer.bit)"
echo "      $OUT/wavplayer${TAG}_rpt.tar.gz  (reports)"
grep -h -A6 "Design Timing Summary" "$BUILD"/*.runs/impl_1/*timing_summary_routed.rpt 2>/dev/null | head -10 || true
