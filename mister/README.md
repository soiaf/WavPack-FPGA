# WavPack player as a MiSTer core (DE10-Nano)

## What it is

The core is the WavPack player of this repository, the same as on the other boards:
- the WavPack and DSD decoders;
- the stream buffers;
- playback.

It has three parts:
- **The core** (`WavPack.sv`, the `emu` module MiSTer's framework expects):
  - the player core (`common/rtl/m5_core.v`);
  - the picture: a 640 x 480 text screen (80 x 30 characters) that shows the menu, drawn by the same text-screen modules as the
    Tang Console player (`tang/m5/text_frames.v`, `tang/bl616_link/text_term.v` and its font), with the album cover at
    240 x 240 read from the DDR3;
  - the player's samples, top 16 bits, to MiSTer's audio (HDMI, analog, S/PDIF);
  - MiSTer's joystick 0 as the gamepad.
- **The link** (`rtl/ddr_link.v`): two byte rings in the board's DDR3, shared with Linux on the ARM, in place of the other boards'
  UART. The same frames as everywhere else go through them.
- **The Linux program** (`linux/`, `linux/README.md`): the Tang standalone player's firmware (menu, tags, covers, folders,
  gapless) built for MiSTer's Linux, reading the music from the SD card.

## Using it (for people new to MiSTer)

Tested on a bare DE10-Nano (no I/O board, no SDRAM board, no network), with HDMI and a USB keyboard / gamepad:
CD-quality and 24-bit / 192 kHz WavPack, DSD64 and DSD128, hybrid files with their .wvc correction files, gapless albums and
album covers all play.

### What it does and doesn't do

- You choose albums and tracks from a menu on the TV, with a keyboard or a gamepad. Folders play gapless.
- The sound goes through MiSTer's own audio: HDMI (and the I/O board's analog / optical outputs, if you have one). MiSTer
  outputs everything as **16-bit at 48 kHz** (96 kHz if set in MiSTer.ini), so hi-res and DSD are decoded exactly but
  converted for output.
- **DSD256 is not supported** on this board (the FPGA can't run fast enough); such files are refused with a message.
- The album cover is shown at 240 x 240, at full detail (decoded at that size; a large cover.jpg takes a second or two).

### What you need

- A DE10-Nano with MiSTer installed on its micro-SD card. If you are starting from scratch, MiSTer's own instructions
  use "Mr. Fusion": write its image to the card, boot the board once with a network cable connected, and it installs MiSTer.
  (See the MiSTer FPGA documentation for the details.)
- An HDMI TV or monitor.
- A USB keyboard or gamepad, plugged into the DE10-Nano's micro-USB port through an **OTG adapter or a USB hub**. Some
  newer keyboards with special function-key modes don't work with MiSTer; a plain, basic keyboard does.
- A Linux PC (Ubuntu here) to build the program and to put files on the card. The network is not needed: everything goes
  through the SD card.

### 1. Build the two pieces (on the Linux PC)

1. **The core** (the FPGA part), in this folder: see "Building" below. The result is `output_files/WavPack.rbf`.
2. **The player program** (it runs on MiSTer's own Linux and reads your music):

       sudo apt install gcc-arm-linux-gnueabihf
       cd linux
       make

   The result is `linux/wvplayer`.

### 2. Put them on the card

Take the micro-SD card out of the DE10-Nano and put it in the PC. On Ubuntu it appears as `/run/media/$USER/MiSTer_Data`
(check with `lsblk -f` if not). Then, from the `linux` folder:

    sh install_to_card.sh /run/media/$USER/MiSTer_Data ../output_files/WavPack.rbf

This:
- copies the core to `_Utility/WavPack_<date>.rbf` (and removes older `WavPack_*.rbf` there, only once the new one is
  copied);
- copies the program to `wavpack/wvplayer`;
- makes a `music` folder if there is none;
- adds the program to `linux/user-startup.sh`, which MiSTer runs at every boot.

When only the player program changed, leave out the second argument: the core on the card is then left alone.

### 3. Add your music

Copy your albums into `music/` on the card, one folder per album (folders inside folders are fine). A `cover.jpg` (or
`folder.jpg`) in an album's folder, or a cover embedded in the files, is shown while it plays. Put a hybrid file's `.wvc` next
to its `.wv`.

**Before taking the card out, always run `sync`** in a terminal and wait for it to finish, then eject the card in the file
manager. Linux can still be writing to the card after a copy looks finished; a card pulled too early leaves files with the
right names but missing contents (the player then says "no WavPack blocks found").

### 4. Start the core automatically (optional)

To boot straight into the player, put these lines in `MiSTer.ini` at the top of the card (a fresh MiSTer install may have no
`MiSTer.ini`; then make one with just these lines):

    [MiSTer]
    bootcore=WavPack
    bootcore_timeout=10

MiSTer then shows its menu for 10 seconds and loads the WavPack core. Without this, load it by hand: press **F12** for
MiSTer's menu and choose `Utility`, then `WavPack`.

### 5. Play

Put the card back in the DE10-Nano and power it on. Once the core is loaded, the player connects within a few seconds and
shows the folders of `music/`. The bottom line of the screen always lists the buttons.

| Keyboard | Gamepad | |
|---|---|---|
| arrows | D-pad | move (left / right: a page in the folders; next / back in now playing) |
| Enter or A | A | open / play; pause in now playing |
| Backspace or B | B | up a folder; to the folders from now playing |
| Space | Start | pause |
| Y | Y | stop |
| Tab | Select | now playing |
| X | X | the log |

**F12** is MiSTer's own menu (aspect ratio, reset, loading other cores); press it again to go back to the player.

### If something goes wrong

- The program writes a log to `wavpack/wvplayer.log` on the card (written again at every boot). Look at it on the PC, or
  press X on the player for the same log on screen.
- **"waiting for the WavPack core: MiSTer's core is …"**: the program is running but the WavPack core isn't loaded. Load it
  from F12 → Utility.
- **Nothing in the folder list:** check that the music is in `music/` at the top of the card.
- **"no WavPack blocks found":** the file on the card is damaged or incomplete; copy it again and `sync` before ejecting.
- **The keyboard does nothing (not even F12):** try a plainer keyboard.

## Licence

MiSTer's framework (`sys/`, from Template_MiSTer) is GPL-2.0, and so is `WavPack.sv` (the framework's glue, based on its
template). The player's own modules stay BSD. A core built from them all is distributed under GPL-2.0. `sys/` is not kept in this
repository: `setup_sys.py` fetches it at the version this core was written against.

## Building

You need:
- **Quartus Prime Lite 17.0**, with Cyclone V device support (MiSTer's required version; 17.0.2 recommended, but 17.0.0
  without the update also builds it);
- Python 3;
- git.

Steps, in this folder:

1. `python3 setup_sys.py`, once: puts the framework in `sys/`.
2. `build.bat` on Windows, or `./build.sh` on Linux. The output is `output_files/WavPack.rbf`. Set `QUARTUS` if Quartus is not in
   `C:\intelFPGA_lite\17.0\quartus\bin64` (Windows) or `~/intelFPGA_lite/17.0/quartus/bin` (Linux).
3. Put it on the card with `linux/install_to_card.sh` ("Using it", step 2).

## Simulation

- `sim/tb_ddr_link.v`: 40,000 bytes each way through 1 KB / 512 B rings (DDR model with random wait states and read
  latency), then a second session with stale bytes in flight. ALL PASS.
- `sim/run_emu_sim.py`: the whole core playing the ULX3S test streams through the link. Checked:
  - the consumer and I2S CRC against the expected samples, BLOCK_DONE, no underruns;
  - AUDIO_L / R equal the top 16 bits;
  - the gamepad word;
  - 640 x 480 timing.

  | Case | Frames | Decoder | Result |
  |---|---|---|---|
  | lucky (PCM 44.1 kHz / 16-bit) | 3,072 | 61 clocks per frame | ALL PASS |
  | d64 (DSD64 to 44.1 kHz PCM) | 5,512 | 385 clocks per frame | ALL PASS |

- `sim/tb_ddr_arb.v`: the link's and the cover reader's traffic through `rtl/ddr_arb.v` (random wait states and read
  latency, 40 resets in the middle of bursts, which must not lose the count of outstanding reads): every word checked, both
  keep going. ALL PASS.

## Files

| File | What |
|---|---|
| `WavPack.sv` | the core (`emu`): clocks, the link, the player, picture, sound, joystick |
| `rtl/ddr_link.v` | the DDR3 byte rings (layout in its header) |
| `rtl/pll.v`, `rtl/pll.qip` | the core's PLL, VCO 737.5 MHz: main 36.875 MHz, audio 49.1667 MHz, picture 24.583 MHz |
| `rtl/cover_ddr.v` | the album cover: 240 x 240 RGB565 that wvplayer writes into the DDR3 at 0x38200000, read a line at a time |
| `rtl/ddr_arb.v` | the DDRAM port shared by the link and the cover reader |
| `rtl/kbd_pad.v` | the keyboard as the player's buttons (arrows, Enter, Backspace, Space, Tab, X, Y); `sim/tb_kbd_pad.v` |
| `linux/` | wvplayer, the Linux side: `make`, `install_to_card.sh`, tests |
| `rtl/i2s_rx.v`, `rtl/video_640.v`, `rtl/wv_defines.v` | the samples back from the player's I2S; 640 x 480 timing; `SYNTHESIS` for Quartus |
| `files.qip` | the player's files from `common/`, and the text-screen modules from `tang/` (`text_frames.v`, `text_term.v`, `font8x16.v`) |
| `WavPack.qpf`, `.qsf`, `.srf` | Quartus project, from Template_MiSTer |
| `WavPack.sdc` | the core's three clocks made asynchronous to each other |
| `sim/tb_ddr_link.v` | the link against a DDR3 model and a Linux model, rings wrapping, a second session |
| `sim/tb_emu.v`, `sim/run_emu_sim.py` | the whole core playing the ULX3S test streams through the link |
| `sim/tb_ddr_arb.v` | the DDRAM port's arbiter under random traffic from both masters, with resets in the middle of bursts |
