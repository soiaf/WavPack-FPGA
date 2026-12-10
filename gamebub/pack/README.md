# Game Bub pack core

A WavPack player that installs on the Game Bub as an ordinary 1.1 core (a folder on the card; the official firmware and
framework, unpatched). The music is prepared on a PC as one **pack file** (`.wvpak`); the core reads it through the firmware's
FileRead and decodes the original WavPack data in the FPGA, as every other board here does.

It plays PCM up to 192 kHz, hybrid files lossless with their `.wvc`, and DSD64 to DSD256 (as PCM), gapless within an album,
with its own menu, tags and album covers on the Game Bub's screen. The framework takes 48 kHz audio only, so the core converts
every rate to 48 kHz on the way to the DAC. Tested on the Game Bub with the official 1.1 firmware.

| Path | What |
|---|---|
| `wvpak.h` | the pack format (header, track table, covers, the stream) |
| `mkwvpak.c` | builds a pack from a music folder (Linux, Windows, macOS) |
| `wvpak_check.c` | checks a pack as the core will use it (and lists it) |
| `test/run_test.sh` | the tool's tests (`make test`) |
| `pack_os.h`, `win/`, `build_pack.bat` | Windows: UTF-8 names, long paths, 64-bit files; the Visual Studio build |
| `rtl/gbpk_core.v` | the core's Verilog top (gbwv_core.v's clocks, SDRAM and player; a new host side) |
| `rtl/gbpk_reader.v` | the pack reader: FileRead requests, the 16 KB RX FIFO, segments, jumps |
| `rtl/gbpk_gate.v` | the frame gate: passes a frame to the player only when it has room for all of it; pause / resume |
| `rtl/gbpk_src48.v`, `rtl/gbpk_src48_tab.v` | the sample-rate converter to 48 kHz (the framework's only audio format), and its tables (generated) |
| `rtl/gbpk_i2s_rx.v`, `rtl/gbpk_wfifo.v` | the player's I2S taken apart for the converter; a FIFO |
| `rtl/gbpk_video.v`, `rtl/gbpk_font.v` | the screen: 240 x 160, 40 x 12 text cells (6 x 13 font, Latin-1) and the 120 x 120 cover |
| `rtl/gbpk_menu.v`, `rtl/gbpk_menu_ram.v`, `rtl/picorv32.v` | the menu processor (PicoRV32, RV32I, 12 KB RAM with the program in it: generated) |
| `menu/` | the menu program (`menu.c`; `make` rebuilds `rtl/gbpk_menu_ram.v`, needs a RISC-V GCC) |
| `tools/make_font.py` | makes the font ROM from X11's public-domain 6x13 font ("fixed") |
| `chisel/PackCore.scala` | the core for the framework: binds gbpk_core to ClocksV0, VideoV0, AudioV0, HostV0, InputBasicV0, SdramV0 |
| `core/core.json`, `core/files.json` | the core's description for the 1.1 firmware (one file: the pack, chosen when the core starts) |
| `gbpk.xdc` | timing constraints (the clock-domain crossings, as `gamebub/fpga/gbwv.xdc`) |
| `src48/` | the converter's integer model (`src48.c`), its quality and drift tests and the RTL's vectors (`src48_test.c`), the table generator (`src48_gen.c`) |
| `sim/` | the core with a model of the MCU (`gbpk_tb.v`), the expected output from the C reference decoder (`pack_expect.c`), the converter's bit-exact test (`gbpk_src48_tb.v`), `run_sim.sh` |

All of `gamebub/pack/` is BSD-licensed, like `common/` (it uses the framework only through its interfaces), except
`rtl/picorv32.v` (ISC, its own notice; the framework ships the identical file, which the build uses) and the font (X11
misc-fixed 6x13, public domain). The built core combines it with the unmodified Game Bub framework, which the core may then use
under CERN-OHL-W-2.0 (the framework's LICENSE, option 1: an unmodified framework, only its documented interfaces).

## Making a pack

```
cd gamebub/pack && make
./mkwvpak ~/Music/Albums albums.wvpak        # every folder holding .wv files is an album
./wvpak_check -l albums.wvpak                # check it, list the tracks
```

Each folder with `.wv` files becomes an album (albums in path order, files in name order, letter case ignored: as the Tang
player sorts). Files of the same format in an album are joined without gaps, exactly as on the other boards (the stream is
recorded by the boards' own player engine, `common/c/m5_player.c`). Correction files (`.wvc`) next to hybrid files are used.
Tags (APEv2, else ID3v1) and covers (embedded, else `cover.jpg` / `folder.jpg` / `front.jpg`) are found as the Tang player finds
them and stored ready for the screen. Left out, with a note: floating-point files, and sample rates the player cannot be set to
(it plays 44.1 / 88.2 / 176.4 kHz, 48 / 96 / 192 kHz and their divisions; DSD as PCM at 44.1 kHz, `--dsd-rate` for 88.2 / 176.4).

### On Windows

Ready-made: `mkwvpak.exe` and `wvpak_check.exe` on the [Releases](../../../../releases) page (64-bit, nothing to install; built
with MinGW-w64 from this folder's sources, with their checksums). In a Command Prompt or PowerShell:

```
mkwvpak.exe "D:\Music\Albums" "D:\albums.wvpak"
wvpak_check.exe -l "D:\albums.wvpak"
```

Or build them: `gamebub\pack\build_pack.bat` in a Visual Studio "x64 Native Tools Command Prompt" (as `host\build_host.bat`),
or `make` in this folder under MSYS2 / MinGW-w64, or `make win` on Linux with the MinGW-w64 cross compiler. File and folder
names may use any characters (accents, other scripts) and paths may be longer than 260 characters; the Windows file layer is
`win/` (`win_os.c`, `ff_win.c`; Linux uses the MiSTer player's `mister/linux/ff_posix.c`). One limit there: a single `.wv`
file over 2 GB is left out (the stream builder counts file positions in a `long`, 32 bits on Windows), as it would be on the
players' own 32-bit processors.

Windows and Linux packs of the same folder, and packs from the Visual Studio and MinGW builds, are byte-for-byte identical.

Packs of format version 1 (without the album table) must be made again: `wvpak_check` says "not a version 2 pack", and the core
shows "an old pack".

A pack must stay under 4 GB (the Game Bub's card is FAT32); make several packs for a larger collection (one per artist, say).

## Building and installing the core

On the Linux machine set up as in `gamebub/README.md` (Vivado, `~/gb-venv`, the upstream checkout from `fetch_upstream.sh`):

```
gamebub/build_pack_core.sh [--author NAME]      # -> ~/gamebub-build/WavPack.Player/ (+ .zip, + wavpack_rpt.tar.gz)
```

It uses upstream's framework and `build_core.py` unchanged (no patch, unlike the firmware player): the wrapper is added as a
new core in the upstream tree, and our Verilog goes in through `--additional-file-dirs`. Copy the `WavPack.Player` folder to the
SD card's `/cores/` folder (the 1.1 firmware, unmodified). The packs go anywhere else on the card (e.g. `/Music/`; not in
the core's folder). On the Game Bub: Cores, WavPack Player, pick a `.wvpak` file: the picker starts at the card's root the
first time and remembers the last pack after that.
`--author` sets the name shown for the core (`core.json`, at most 32 characters).

The core uses 129 of the FPGA's 135 block RAM tiles. To make room for the 240 x 160 screen, m5_core's descriptor queue has 16
slots: the player reads up to 16 WavPack blocks ahead, many seconds for PCM but about 0.25 s for DSD256 (0.5 s for DSD128), its
margin against SD card stalls. DSD256 plays without gaps on the test card. `--ns-log2 5` (32 slots) is kept for experiments and
does not fit with this screen.

The pack is read at up to 10 MB/s (`files.json` `max_transfer_speed` 10000: the firmware's 20 MHz QSPI rate; the default 5000
would leave too little room for DSD256 once the card's own read time is added).

## The menu

The core draws its own screen (240 x 160, shown 3 times larger by the framework) and reads the buttons:

| Screen | Shows | Buttons |
|---|---|---|
| Albums | the pack's name, its albums (artist) | up / down (held: repeats), L / R a page, A its tracks |
| Tracks | the album's tracks (`>` the one playing) | A plays from it, B back to the albums |
| Now playing | cover, title, artist, album, format, time, track n / of m | B back to the tracks |

Anywhere: START pauses / goes on, SELECT switches between now playing and the lists, left / right previous / next track
(left restarts the track after its first 3 seconds). The bottom line shows the track playing and its time. Playing continues
through the album and the pack, gaplessly where the files were joined; the screen follows.

It runs on a small processor in the core (PicoRV32, ISC licence, `rtl/picorv32.v` unchanged from YosysHQ's
repository) with its program in its own block RAM; it reads the pack's tables and covers itself through a second FileRead path
of the pack reader, between the stream's reads. To change it: edit `menu/menu.c`, then `make -C gamebub/pack/menu` (any RISC-V
GCC that compiles for rv32i: Ubuntu / Debian `apt install gcc-riscv64-unknown-elf`; no C library is used) and commit the new
`rtl/gbpk_menu_ram.v`.

## Simulation

```
sh gamebub/pack/sim/run_sim.sh            # from the repository root; Verilator 5, iverilog and a C compiler
```

The converter's model is checked for quality (88-91 dB SNR at every input rate, the limit of 16-bit output; nothing above 24 kHz
folds back: below -85 dB) and clock drift (+-25 ppm for 60 s without a restart), and the RTL against the model bit for bit.
Then the whole core plays a pack of short pieces of the test files (DSD256, DSD64, a gapless segment of three files one of them
lossless with its `.wvc`, a mono file), the MCU model serving FileRead as the 1.1 firmware does; every run's output (frames and
CRC) must be the C reference decoder's, no frame may be refused, and every 48 kHz output frame must be what the converter's
model makes from the same input. Scenarios: playing through, jumps (into a gapless segment; during DSD256), a pause, a slow card;
and the menu (no autoplay: buttons pressed, the track it picks played and checked, the screens saved as pictures in
`build_gen/wvpak_sim/menu_shots/`).
