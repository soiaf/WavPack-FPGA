# SPDX-License-Identifier: GPL-3.0-only
# The WavPack player engine as an ESP-IDF component of the Game Bub firmware. The C sources are the BSD player code of the WavPack
# FPGA repository (common/c: wvs.c, m5_player.c and the tiny decoder's metadata parsing); gamebub/build_firmware.sh copies them
# here before each build (Cargo.toml extra_components names this folder). Rust declares the few functions it calls itself
# (src/wavplayer.rs, extern "C"), so no bindings are generated.
idf_component_register(
    SRCS "wvs.c" "m5_player.c" "unpack_cap.c" "wputils_cap.c" "bits.c" "metadata.c" "words.c" "float.c" "cap_none.c"
         "heapwatch.c" "cover.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_timer)
# heapwatch.c: memory diagnostics (Game Bub specific, GPL-3.0-only), built in with build_firmware.sh --diag (heapwatch_cfg.h)
# the shared C code is checked with gcc -Wall on the PC; ESP-IDF's stricter defaults must not turn its warnings into errors
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error -Wno-unused-function -Wno-unused-variable -Wno-unused-but-set-variable)
# the read cache (wvs.c), from the heap the UI's renderer also needs (no PSRAM; 78 KB free, largest block 31 KB, at
# the player's ready screen): 8 KB for the .wv, 4 KB for the .wvc, 512 bytes each for the small reads, in one block
target_compile_definitions(${COMPONENT_LIB} PRIVATE WVS_CACHE=8192 WVS_CACHE_WVC=4096 WVS_PEEK=512)
# cover.c: the album cover decoder (Game Bub specific, GPL-3.0-only) on the ESP32-S3 ROM's TJpgDec
target_compile_definitions(${COMPONENT_LIB} PRIVATE COVER_ROM=1)
