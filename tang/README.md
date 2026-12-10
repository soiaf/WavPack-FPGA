# WavPack player on the Sipeed Tang Console 138K

A standalone WavPack player: put `.wv` files on a microSD card, plug in an HDMI screen and a USB gamepad, and browse and
play with no PC. The sound goes over HDMI to the screen's speakers (or its audio output), and to an optional Pmod DAC. The FPGA decodes WavPack in hardware (`common/`); the board's BL616 microcontroller runs a small
firmware for the file system, the menu and the album covers.

- **Formats:** PCM up to 192 kHz / 32-bit (integer and float), lossy and hybrid files (lossless with the `.wvc` correction file
  next to the `.wv`), DSD64 and DSD128 (played as 44.1 kHz PCM). Every WavPack mode (fast, normal, high, very high, extra).
- **Playback:** a folder plays in order; files of the same format follow each other **gapless**. Pause, next, previous, stop.
- **Screen (HDMI, 640 x 480):** a folder browser, a now-playing view with title / artist / album (APEv2 or ID3v1 tags, accented
  letters shown), time, format and the **album cover**, and a log.
- **Sound:** **HDMI audio**, and the Pmod DAC if one is fitted, both at the same time. The player reads the screen's EDID: it
  sends HDMI audio only to screens that take it, and halves / quarters 88.2-192 kHz for screens limited to 48 kHz (the DAC
  keeps the file's own rate).

There is also a **PC-streamed** version (the PC sends the file over USB, no card or screen needed): see the end of this file.

## What you need

| | |
|---|---|
| Board | Sipeed **Tang Console 138K**. The builds target FPGA **version B** (GW5AST-LV138PG484AC1/I0, `-device_version B` in the `build.tcl` files). A version C board needs that line changed and the DDR3 IP generated for C (not tried) |
| DAC (optional) | not needed when the HDMI screen plays sound (speakers or an audio output). Needed for sound with a screen that has none (a DVI monitor, or an HDMI screen without audio), and for the full rate of 88.2-192 kHz files on a screen limited to 48 kHz. Tested: Digilent **Pmod I2S2** (CS4344) on **PMOD1** (the PMOD connector on top as you face the board), top row of pins; the builds drive the same signals on both PMOD connectors |
| Screen | any HDMI monitor or TV (DVI-only monitors work too, without sound). HDMI audio needs a screen with speakers or an audio output |
| Gamepad | a USB HID gamepad in either of the two bottom USB-A ports (tested: a generic SNES-style pad) |
| Card | microSD, FAT32 or exFAT |
| Cables | USB-C to the PC on the port marked **MCU** (programming); for playing, any USB power on the same port, or none if the screen powers the board (see "Things to know") |
| FPGA tools (Windows) | Gowin EDA **Education** 1.9.11.03 (free; the builds run from the command line with `gw_sh`; the IDE window is needed once, to generate the DDR3 IP). The standalone **Gowin Programmer 1.9.12 SP1** (the IDE's own programmer lacks the GW5AST-138) |
| BL616 tool (Windows) | BouffaloLab **BLDevCube** 1.9.0 (in a folder whose path has no spaces) |
| BL616 build (Linux / WSL), only to change the firmware | Bouffalo SDK (github.com/bouffalolab/bouffalo_sdk, tested at commit eba87ed, SDK version 2.3.38) and its toolchain gcc-riscv 14.3.0 (release "prebuild-toolchain" of github.com/bouffalolab/toolchain) |

## Setting it up (once)

**1. The BL616 debugger.** The BL616 normally runs Sipeed's debugger (the programmer's USB interface); our firmware runs
next to it, from flash address 0x40000 (Sipeed's "secondary boot", debugger version 2025030317 or later). If Windows shows
no "USB Converter A / B" devices when the MCU port is plugged in, flash Sipeed's debugger first:
`bl616_fpga_partner_Console.bin` (2025041420, from api.dl.sipeed.com/TANG/Debugger/onboard/BL616/2025041420/) with BLDevCube:
hold **BOOT** while plugging in the MCU USB-C, chip BL616/618, **IOT** tab, Single Download **Enable**, address **0x0**.

**2. The DDR3 controller.** The player buffers the compressed stream in the board's DDR3 through Gowin's DDR3 Memory Interface
IP. Gowin's generated files may not be redistributed, so you generate them once with your own IDE from the configuration in
this repository (`ddr3_test/ip/ddr3_memory_interface.ipc`, Sipeed's settings for this board: both chips, 1 GB, 400 MHz). It
takes a minute: `ddr3_test/README.md`, "1. Generating the DDR3 IP core". Optional but recommended: run the DDR3 self-test in
`ddr3_test/` once to check the memory and the generated IP on your board.

**3. Build the FPGA player.** In a Windows command prompt, in `tang\m5`:

    set STANDALONE=1
    C:\Gowin\Gowin_V1.9.11.03_Education_x64\IDE\bin\gw_sh.exe build.tcl > build_log.txt 2>&1

This takes a while (tens of minutes). The output is `impl\pnr\tang_player.fs`. The log's first lines say "STANDALONE" and
"stream buffer: DDR3"; if the DDR3 IP is missing, the build stops and says so.

**4. Program the FPGA's flash.** In the Gowin Programmer (MCU USB-C connected): device GW5AST-138, Access Mode **External
Flash Mode**, operation **exFlash Erase, Program**, file `tang_player.fs`. The FPGA then loads the player by itself at every
power-up. (SRAM mode works too, for a quick try, but is lost at power-off.)

**5. Flash the BL616 firmware.** Use the ready-made `tang_player_bl616.bin` from the [Releases](../../../releases) page (with its
checksum), or
build it (below). In BLDevCube: hold **BOOT** while plugging in the MCU USB-C (one COM port appears), chip BL616/618,
**IOT** tab, Single Download **Enable**, address **0x40000** (not 0x0: that is Sipeed's debugger), the `.bin`, Create &
Download.

**6. Prepare the card.** Copy your music in any folder layout. Optional: a `cover.jpg`, `folder.jpg` or `front.jpg` in an
album's folder, or a cover embedded in the files' APEv2 tags (baseline JPEG; progressive JPEG and PNG are not shown). Keep the
`.wvc` files next to their `.wv` files.

**7. Play.** Card in, HDMI and gamepad connected (and the DAC, if you use one), then power. The screen shows the folders after about 2 s.

To update later: a new `tang_player.fs` (step 4) and a new firmware (step 5) are independent of each other unless the release
notes say otherwise; the firmware checks the bitstream's capabilities and leaves out what it lacks.

### Building the BL616 firmware

On Linux or WSL, in `tang/player_fw`:

    make CROSS_COMPILE=<toolchain>/bin/riscv64-unknown-elf- BL_SDK_BASE=<bouffalo_sdk>

The output is `build/build_out/tang_player_bl616.bin`. The firmware's own tests run on the PC without a board:
`pc_test/run.sh` (the card side, the screen and the controls against a software FPGA; needs gcc, Python 3 with Pillow).

## Using it

The bottom line of the screen always lists the buttons.

| View | Buttons |
|---|---|
| **Folders** | UP / DOWN choose (held: repeats), LEFT / RIGHT a page, **A** open a folder, or play the chosen file and the rest of its folder, **B** up a folder, **SELECT** now playing |
| **Now playing** | **START** or **A** pause / resume, **RIGHT** next file, **LEFT** back to the start (the file before when under 3 s in), **Y** stop, **B** or **SELECT** back to the folders (the music goes on) |
| **Log** (X in any view, X again to go back) | the last 28 messages; **A** chooses the HDMI output: Auto, HDMI with audio, HDMI picture only, DVI |

**HDMI output.** Auto (the default) reads the screen's EDID: DVI for a DVI-only monitor, HDMI without sound for a screen that
lists no audio, otherwise HDMI with sound. The log shows the screen's name and audio rates ("screen: NAME, HDMI, audio PCM 32 /
44.1 / 48 kHz").

To change it: press **X** for the log view. Its bottom line shows the current setting ("A HDMI output: Auto (HDMI with
audio)"); each press of **A** steps to the next one: Auto -> HDMI with audio -> HDMI, picture only -> DVI (no audio) -> Auto.
Then X again to go back.

The choice is **remembered for the screen connected at the time**, about 3 s after the last press (or when playback stops, if
a file is playing), in a 4 KB sector of the BL616's flash. It comes back whenever that screen is plugged in again ("screen:
NAME: HDMI output ... (saved for this screen)"). This is for screens that claim audio they cannot play: some portable monitors
have no speakers but say they do; choose "HDMI, picture only" for those. To undo it, step with A until the line shows **Auto**
again: the screen is then forgotten and Auto applies.

## Things to know

- **The HDMI screen powers the board.** With HDMI plugged in, the board stays on when you unplug USB, so the BL616 does not
  restart. To get the PC's view of the board back (programming, BLDevCube), unplug HDMI too, wait for the LEDs to go out, then
  plug in the MCU USB-C first. Hold BOOT only while plugging in, with nothing else connected.
- **Overscan:** some TVs cut the edges of the 640 x 480 picture (the player asks them not to, but not every TV listens): set
  the TV's picture size to "Just Scan", "Original" or "Screen Fit".
- **DSD256** is refused (the log says so and the folder goes on): it needs the decoder at 75 MHz, and this build runs it at
  37.5 MHz. DSD64 and DSD128 play.
- **Covers** are read through the BL616's link at up to about 1 MB/s and then decoded by the BL616, so a cover of several MB
  takes a few seconds to appear (smaller files are quicker). The music goes on meanwhile.
- **Card speed:** the FPGA reads the card at about 1 MB/s, enough for everything up to DSD128 in high mode.
- **If something goes wrong** with the BL616: flash Sipeed's debugger again at 0x0 (setup step 1) and ours at 0x40000. The
  FPGA's flash can always be reprogrammed from the Programmer.

## How it works

- The **FPGA** (`m5/tang_m5_top.v` with `STANDALONE`) holds the WavPack decoder and the player (`common/rtl`), the microSD
  reader (SPI), the DDR3 stream buffer, the USB gamepad hosts, the HDMI text screen with the cover picture, HDMI audio
  (`bl616_link/hdmi_tx.v`, `hdmi_dec.v`) and the EDID reader (`m5/ddc_edid.v`).
- The **BL616** (`player_fw/`) runs FatFs, the same stream builder as the PC and Game Bub players (`common/c/wvs.c`), the menu,
  tags and covers. It talks to the FPGA over a 10 Mbit/s UART. The audio data never crosses it: the firmware tells the FPGA
  which card sectors hold each block, and the FPGA reads them itself.
- More detail: `m5/README.md` (the FPGA side), `player_fw/README.md` (the firmware),
  `hdmi_audio_test/README.md` (HDMI audio bring-up), and the whole system in
  `docs/wavpack_fpga_reference.md`.

## The folders

| Folder | What |
|---|---|
| `m5/` | the player's FPGA build (standalone and PC-streamed), constraints, simulations |
| `player_fw/` | the BL616 firmware of the standalone player, and its PC tests |
| `ddr3_test/` | the DDR3 IP configuration, the DDR3 PLL used by the player, and the DDR3 self-test |
| `bl616_link/` | the BL616 bring-up tests (secondary boot, the 10 Mbit/s UART, the card), and the HDMI modules |
| `hdmi_audio_test/` | HDMI audio test build (a tone over HDMI at every rate) |
| `gamepad_test/` | USB gamepad test build |
| `tone_test/`, `usb_test/` | the first bring-up steps: DAC tones, USB on the FPGA port |

## Licences

Our code is BSD (as `common/`). The BL616 firmware also contains the Bouffalo SDK (Apache-2.0), FatFs and TJpgDec (ChaN's
free licences); the USB gamepad host is nand2mario's `usb_hid_host` (Apache-2.0, `common/rtl/usb_hid_host/`). Sipeed's
debugger firmware and Gowin's DDR3 IP are not included: you get them from Sipeed and generate them with your own Gowin IDE.

## The PC-streamed player (`tang_m5.fs`)

The same decoder, fed by `m5_host` on a PC over USB instead of the card (no BL616 firmware, card or screen involved). This
build has no HDMI output: it needs the Pmod DAC.

1. Build in `tang\m5` without `STANDALONE`: `gw_sh build.tcl > build_log.txt 2>&1` -> `impl\pnr\tang_m5.fs` (DDR3 buffer when
   the IP is generated, else a 64 KB block-RAM buffer: then run `m5_host` with `--bram`).
2. Program it (SRAM is enough). The DAC beeps for 1 s; key S1 toggles a 1 kHz test tone; S0 held resets the player.
3. Plug a second USB-C cable into the port marked **FPGA**: Windows shows a COM port ("USB Serial Device", VID 1209 PID 0001).
   `m5_host COMx file.wv` (a file or a folder; `host\build_host.bat` builds `m5_host`, see the top-level README). For the
   densest DSD128 files add `--device`.

Limits: USB full speed (about 0.88 MB/s), enough for every PCM file tested and DSD128; the look-ahead is 32 WavPack blocks
(about 16 s of a typical 44.1 kHz / 16-bit file, about 1 s of DSD128).
