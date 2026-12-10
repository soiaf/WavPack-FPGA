# WavPack player on the Game Bub

The player on a Game Bub (rev 4) handheld, in two forms:

| | What it is | Install |
|---|---|---|
| **Pack core** (`pack/`) | an ordinary core for the official 1.1 firmware: the music is prepared on a PC as one pack file, the core has its own menu | copy a folder to the card; no firmware change. See `pack/README.md` |
| **Firmware player** (this folder) | a patched firmware with two Tools entries: "WavPack player (SD card)" plays `.wv` files straight from the card, "WavPack player (USB)" plays files streamed by `m5_host` from a PC | install a custom firmware (`.uf2`) and put the player's bitstream on the card |

Both use the player's decoder from `common/rtl` unchanged, with the Game Bub's two audio clocks (45.1584 / 49.152 MHz) and its
TLV320DAC3101 DAC. These are not official Game Bub releases and are not endorsed by its author.

**Licences.** `gamebub/fpga/` (the core wrapper and the platform patch) is CERN-OHL-S-2.0 and `gamebub/firmware/` (the firmware
patch and its Rust and C files) is GPL-3.0-only, as the upstream Game Bub code they extend. `gamebub/pack/` is BSD and uses the
framework only through its interfaces (see `pack/README.md`). Everything outside `gamebub/` stays BSD and never depends on it.
Upstream (github.com/elipsitz/gamebub, pinned at v1.1.0) is fetched outside the repository and never copied into it; our
changes to it are the patch files in `gamebub/patches/`.

## The firmware player

**SD card mode.** Tools -> "WavPack player (SD card)" shows the card's folders and `.wv` files. A on a file plays its folder from
that file. The now-playing screen shows the album cover (embedded in the file's APEv2 tag, or the folder's `cover.jpg`,
`folder.jpg` or `front.jpg`; baseline JPEG) with the title, artist and album (APEv2 or ID3v1 tags). Files of the same format in a
folder play gapless, and a hybrid file's `.wvc` next to it makes it lossless. The player engine is the same C code as on the
other boards (`common/c/m5_player.c`, `wvs.c`), built into the firmware as the ESP-IDF component `firmware/components/wavplayer`.

| Button | |
|---|---|
| A | open a folder, or play from the file |
| B | up a folder; from now playing, back to the browser |
| X | switch between the browser and now playing |
| START | pause / resume |
| SELECT | stop |
| left / right | previous / next track |
| Home | leave the player |

**USB mode.** Tools -> "WavPack player (USB)" turns the Game Bub into an `m5_host` board: the PC runs `m5_host` on the Game Bub's
**second** USB serial port (the first is the firmware's console log), exactly as for the Edge board. Audio comes out of the Game
Bub's own DAC (headphones or speaker, with its volume buttons).

**Formats.** The two audio clocks give exactly 6, 8, 11.025, 12, 16, 22.05, 24, 32, 44.1, 48, 64, 88.2, 96, 176.4 and 192 kHz;
other rates are refused. DSD64, DSD128 and DSD256 play as PCM (the DAC has no DSD input).

## Building (Linux)

Everything builds on Linux with Vivado (2025.2 tested) and the ESP Rust toolchain. Outputs go to `~/gamebub-build` and the
upstream checkout to `~/gamebub-upstream` (set `GAMEBUB_UPSTREAM` to move it), both outside the repository.

**Rust ESP toolchain 1.93.0.0.** The firmware declares 1.93 as its minimum, and upstream's CI builds it with 1.93. Newer
toolchains (1.97.0.0) crash in the Xtensa code generator on upstream's UI code (`Cannot select ... XtensaISD::PCREL_WRAPPER`).

Once per machine:

    sudo apt install openjdk-21-jdk-headless git python3-venv cmake ninja-build pkg-config libudev-dev
    python3 -m venv ~/gb-venv && . ~/gb-venv/bin/activate && pip install edalize heatshrink2
    curl https://sh.rustup.rs -sSf | sh                # if Rust is not installed yet
    cargo install espup ldproxy espflash && espup install --toolchain-version 1.93.0.0
    sh gamebub/fetch_upstream.sh                       # upstream v1.1.0 into ~/gamebub-upstream

Then, from the repository root:

| Command | Output |
|---|---|
| `gamebub/build_pack_core.sh [--author NAME]` | the pack core: `~/gamebub-build/WavPack.Player/` (and `.zip`); see `pack/README.md` |
| `gamebub/build_player.sh` | the firmware player's bitstream: `~/gamebub-build/wavplayer.bit` (and the Vivado reports in `wavplayer_rpt.tar.gz`) |
| `gamebub/build_firmware.sh path/to/gamebub-rev4_v1.1.0.uf2` | the patched firmware: `~/gamebub-build/custom.uf2` (`--upstream` builds unchanged upstream) |
| `gamebub/build_core.sh gameboy net.gamebub.core.gameboy.HandheldGameboy` | any upstream core, to check the setup |

The Vivado scripts find Vivado as `edge_a7/build_edge_a7.sh` does; mill and firtool download themselves on the first run.
`build_player.sh --define OLD_DECORR` builds the older decoder core instead of the decorrelation pipeline.

`build_firmware.sh` reuses the official release file's system data and replaces only the app: `firmware/tools/uf2_swap_app.py`
(`info`, `extract`, `swap`) does that, and an `extract` then `swap` of the official 1.1.0 file rebuilds it byte for byte. The
player's bitstream does not fit the system data's free space, so the firmware loads it from the SD card.

## Installing the firmware player

1. Install `custom.uf2` like an official update: power off, hold Volume-, press Power, and copy the file to the `GAME BUB`
   drive. Built from unchanged upstream it behaves exactly like the official release, and the official file replaces it the same
   way.
2. Copy `wavplayer.bit` onto the SD card as `wavplayer/wavplayer.bit` (Tools -> Mount SD Card over USB, or the card in a reader).
3. Tools -> "WavPack player (SD card)" or "(USB)". Home goes back to the menu, and the other cores run as before.

## What is in this folder

| Path | What |
|---|---|
| `fpga/rtl/gbwv_core.v` | the firmware player's core: clocks, host bridge (register map in its header), SDRAM calibration (`gbwv_sdcal.v`), and the BSD player `common/rtl/m5_core.v` in its two-clock DAC mode |
| `fpga/chisel/WavPlayerCore.scala` | binds the core to the framework |
| `fpga/gbwv.xdc` | timing constraints (the clock-domain crossings) |
| `fpga/sim/sim_gbwv.py` | simulation of the core: `python3 gamebub/fpga/sim/sim_gbwv.py CASE ...` |
| `patches/fpga-player.patch` | the platform's I2S interface to the DAC, and the extra build files |
| `patches/firmware-player.patch` | the Tools entries, the DAC's sample-rate setting, the SD card browser and now-playing screen |
| `firmware/src/wavplayer.rs`, `wavtags.rs` | the player task (copied into the firmware by the build), and the tag reader |
| `firmware/components/wavplayer/` | the C player engine and the cover decoder as an ESP-IDF component |
| `firmware/tagtest/`, `firmware/covertest/` | PC tests of the tag reader and the cover decoder |
| `firmware/tools/` | `uf2_swap_app.py`, and the cover placeholder generator |
| `pack/` | the pack core and the PC pack tool |
| `fetch_upstream.sh`, `build_*.sh` | the scripts above |
