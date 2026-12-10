#!/bin/bash
# SPDX-License-Identifier: BSD-3-Clause
# build_firmware.sh: build the Game Bub firmware and make an installable .uf2, in one go.
#   gamebub/build_firmware.sh [--upstream | --diag] OFFICIAL.uf2
# OFFICIAL.uf2 = the official release file (gamebub-rev4_v1.1.0.uf2, the release fetch_upstream.sh pins):
# its system data (the boot, Game Boy and GBA bitstreams) is reused, so it must be the same release.
# Default: upstream v1.0.3 plus the WavPack player additions (patches/firmware-player.patch, firmware/src/wavplayer.rs and the C
# player engine from common/c as the ESP-IDF component components/wavplayer: the Tools entries "WavPack player (USB)" and
# "WavPack player (SD card)"). --upstream: unchanged upstream (the toolchain proof). --diag: the player with the memory
# diagnostics built in (components/wavplayer/heapwatch.c: every allocation seen, task stacks, heap regions; logged while
# /sdcard/wavplayer/memlog.txt exists; ~2.5 KB of RAM). Switching between --diag and not rebuilds ESP-IDF's side.
# Result: ~/gamebub-build/custom.uf2 (outside the snapshot folder) (install: power off, hold Volume-, press Power, copy it to the GAME BUB drive).
set -e
PLAIN=0
DIAG=0
[ "$1" = "--upstream" ] && { PLAIN=1; shift; }
[ "$1" = "--diag" ] && { DIAG=1; shift; }
[ $# -eq 1 ] && [ -f "$1" ] || { echo "usage: $0 [--upstream | --diag] path/to/gamebub-rev4_v1.1.0.uf2"; exit 2; }
OFFICIAL=$(realpath "$1")
GB=$(cd "$(dirname "$0")" && pwd)
UP="${GAMEBUB_UPSTREAM:-$HOME/gamebub-upstream}"     # outside the snapshot folder (see fetch_upstream.sh)
FW="$UP/firmware/handheld"

echo "== 1/4  checking the tools"
[ -d "$FW" ] || { echo "no $FW: run  sh gamebub/fetch_upstream.sh  first"; exit 1; }
[ -f "$HOME/export-esp.sh" ] || { echo "no ~/export-esp.sh: run  cargo install espup ldproxy espflash  then  espup install"; exit 1; }
. "$HOME/export-esp.sh"
for t in cargo ldproxy espflash; do command -v $t >/dev/null || { echo "'$t' not found: run  cargo install espup ldproxy espflash"; exit 1; }; done
unset CARGO_TARGET_DIR

# the firmware sources: back to the pinned upstream state, then (default) the player additions
git -C "$UP" checkout -q -- firmware
rm -f "$FW/src/wavplayer.rs" "$FW/src/wavtags.rs" "$FW/src/wavart_note.bin"
rm -rf "$FW/components/wavplayer"
if [ $PLAIN -eq 0 ]; then
    git -C "$UP" apply "$GB/patches/firmware-player.patch"
    cp "$GB/firmware/src/wavplayer.rs" "$FW/src/wavplayer.rs"
    cp "$GB/firmware/src/wavtags.rs" "$FW/src/wavtags.rs"
    cp "$GB/firmware/src/wavart_note.bin" "$FW/src/wavart_note.bin"
    # the C player engine (BSD, common/c) as an ESP-IDF component
    mkdir -p "$FW/components/wavplayer"
    cp "$GB/firmware/components/wavplayer/CMakeLists.txt" "$GB/firmware/components/wavplayer/heapwatch.c" \
       "$GB/firmware/components/wavplayer/cover.c" "$GB/firmware/components/wavplayer/cover.h" "$FW/components/wavplayer/"
    echo "#define HEAPWATCH $DIAG" > "$FW/components/wavplayer/heapwatch_cfg.h"
    C="$GB/../common/c"
    for f in wvs.c wvs.h m5_player.c m5_player.h m2_proto.h wavpack.h unpack_cap.c wputils_cap.c bits.c metadata.c words.c float.c cap_none.c; do
        cp "$C/$f" "$FW/components/wavplayer/"
    done
    echo "   upstream + WavPack player additions$([ $DIAG -eq 1 ] && echo ' + memory diagnostics (--diag)')"
else
    echo "   unchanged upstream"
fi

echo "== 2/4  building the firmware (the first time this downloads and builds ESP-IDF: 10-30 minutes)"
cd "$FW"
# ESP-IDF's side (sdkconfig.defaults: e.g. the USB buffer sizes; the extra components in Cargo.toml; the C player engine's
# sources) is only rebuilt when esp-idf-sys rebuilds; force that whenever any of it differs from the last build's (another
# 10-30 minutes then)
mkdir -p "$HOME/gamebub-build"
STAMP="$HOME/gamebub-build/esp-idf-inputs.last"
STAMP_NOW="$HOME/gamebub-build/esp-idf-inputs.now"
{ cat sdkconfig.defaults; grep -A3 "extra_components" Cargo.toml; cat components/*/* 2>/dev/null; } | sha256sum > "$STAMP_NOW"
if ! cmp -s "$STAMP_NOW" "$STAMP"; then
    echo "   ESP-IDF configuration or C components changed: rebuilding ESP-IDF"
    cargo clean --release -p esp-idf-sys >/dev/null 2>&1 || true
fi
cargo build --release --features rev4
ELF="$FW/target/xtensa-esp32s3-espidf/release/handheld"
[ -f "$ELF" ] || { echo "the build did not produce $ELF"; exit 1; }
cp "$STAMP_NOW" "$STAMP"
grep -h "CONFIG_TINYUSB_CDC_\(RX\|TX\|EP\)_BUFSIZE" target/xtensa-esp32s3-espidf/release/build/esp-idf-sys-*/out/sdkconfig 2>/dev/null | sort -u | sed 's/^/   built with /' || true

echo "== 3/4  converting it to an app image"
OUT="$HOME/gamebub-build"; mkdir -p "$OUT"
espflash save-image --chip esp32s3 "$ELF" "$OUT/app.bin"

echo "== 4/4  making the .uf2 (official system data + this app)"
python3 "$GB/firmware/tools/uf2_swap_app.py" swap "$OFFICIAL" "$OUT/app.bin" "$OUT/custom.uf2" --commit "$(git -C "$UP" rev-parse HEAD)"
python3 "$GB/firmware/tools/uf2_swap_app.py" check "$OUT/custom.uf2"
echo
echo "DONE: $OUT/custom.uf2  ($(stat -c %s "$OUT/custom.uf2") bytes, sha256 $(sha256sum "$OUT/custom.uf2" | cut -c1-16)...)"
echo "Check the copy on the other machine has the same size (and sha256) before installing it; when copying over an older"
echo "custom.uf2, delete the old one first (a copy that kept the old length mixes two builds and the Game Bub ignores it)."
