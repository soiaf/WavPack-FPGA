# Tang Console 138K standalone player: BL616 firmware

This firmware runs on the board's BL616 microcontroller, next to Sipeed's debugger, and makes the standalone player: it reads
the microSD card's file system, builds the WavPack stream, runs the menu on the HDMI screen and decodes the album covers. The
FPGA (`tang/m5`, the `tang_player.fs` build) does the decoding and the audio. How to build, flash and use the player is in
`../README.md`.

## How it works

The card stays on the FPGA's side of the board's card switch, so the FPGA reads it and the firmware asks for sectors. The
firmware runs FatFs and the stream builder (`common/c/wvs.c`, the same code as the PC host and the Game Bub player) and talks to
the FPGA over UART1 at 10 Mbit/s with the M2 frames of the reference manual:

- **to the FPGA:** the stream, with the audio bytes as DATA_REF frames ("copy these bytes of the card into the buffer": the
  FPGA does that itself, so the audio never crosses the UART); SECTOR_READ frames for the file system (directories, block
  headers, metadata, `.wvc` files); TEXT frames for the screen and IMAGE frames for the cover;
- **from the FPGA:** STATUS (with the gamepad buttons and the screen's EDID) and BLOCK_DONE, for the player engine
  `common/c/m5_player.c`, and SECTOR frames.

At start-up the firmware waits for the FPGA to answer and sends it a RESET before using the card, so nothing is left over from
an earlier run (with HDMI plugged in, the screen powers the board and the two chips do not always restart together). After an
error it stops the FPGA's player the same way.

| File | What it is |
|---|---|
| `main.c` | the UART (interrupt-fed receive ring, direct writes to the TX FIFO), frame dispatch, the play loop, the 48 KB stack (the SDK's start-up stack is too small for the stream builder) |
| `ui.inc.c` | the screen and controls: folder browser, now playing, log, the HDMI output setting |
| `fileio.c` | sectors through the FPGA, FatFs files for the stream builder, and the cluster maps that turn file offsets into card sectors for DATA_REF |
| `tags.c` | APEv2 and ID3v1 tags (as the Game Bub's `wavtags.rs`) |
| `cover.c`, `tjpgd/` | album covers: TJpgDec (ChaN's free licence) and the reduction to 120 x 120 |

FatFs is `../bl616_link/fw_sdlink/fatfs` (read only, exFAT, long names, fast seek).

## Features

**Folders and playback.** Folders come first, then `.wv` files, in name order. Choosing a file plays it and the rest of its
folder. Files of the same format (rate, bits, channels, DSD or not) play as one stream with no gap between them; a file of
another format starts after a short gap. DSD files play as 44.1 kHz PCM. DSD256 is refused, with a log message, and the folder
goes on: it needs the 75 MHz decoder (STATUS capability bit 7), and this board's player runs at 37.5 MHz.

**Tags.** The now-playing view shows the title (over up to two rows), artist and album from the file's APEv2 tag, else its
ID3v1 tag, with the file name below; "next:" shows the next file's title and artist. Text is shown in ISO 8859-1: letters
outside it become their base letter (c caron -> c, oe ligature -> oe), typographic quotes and dashes become their ASCII forms,
anything else `?`. Folder and file names are shown the same way.

**Covers.** The file's APEv2 item "Cover Art (Front)", else the folder's `cover.jpg`, `folder.jpg` or `front.jpg` (or `.jpeg`,
any case). Baseline JPEG only: progressive JPEG and PNG show none, and the log says why. The centred square of the picture is
decoded at TJpgDec's largest useful scale, reduced to 120 x 120 with a box filter and, when reduced, sharpened slightly (an
unsharp mask, 1.5 c - (n + s + e + w) / 8). A cover is decoded once per picture (an album's files share the folder's) and the
music goes on meanwhile. The picture is read 32 KB at a time, sector-aligned, so whole runs of sectors come in each request.
Reading goes at about 740 kB/s; a very large JPEG (several MB) still takes several seconds, mostly in TJpgDec's decoding, so
covers of about 500 x 500 show quickly.

**HDMI output.** The FPGA reads the screen's EDID and the firmware parses it: the log shows the screen's name and audio rates.
Auto picks DVI for a DVI-only screen, HDMI picture only for an HDMI screen without audio, else HDMI with audio. The screen's
rates go to the FPGA, which halves or quarters the HDMI audio of a file the screen cannot take; the DAC keeps the file's own
rate. A choice made in the log view is saved for the screen connected at the time (its EDID manufacturer, product code and
name) and comes back when it is plugged in again; choosing Auto forgets it. This is for screens whose EDID claims audio they
cannot play.

The choices live in one 4 KB sector of the BL616's flash: 0x200000, or else the first 4 KB of a 64 KB block from 0x1F0000
down to 0xA0000 (this firmware is at 0x40000, about 130 KB). The firmware uses the sector that already holds its records, else
the first that is empty, and never writes a sector that holds anything else; the log says which. Records are 16 bytes,
appended; a full sector is erased and its live records written back. Erasing and writing the flash stops the BL616's
interrupts, so a choice is saved 3 s after the last press, and only while nothing plays.

**Capabilities.** The firmware reads the bitstream's STATUS capability bits and leaves out what an older `tang_player.fs`
lacks: without bit 12 text is folded to ASCII and inverted with bit 7; without bit 13 there is no HDMI audio; without bit 14
there is no EDID.

**Diagnostics.** The log view (X) keeps the last 28 messages. On an error or a bad block the firmware logs the player engine's
state, the FPGA's counters and the last frames sent; 12 s without progress ends a file the same way. A reset of the FPGA's player
(its frame counter going back without a RESET from the firmware) is reported, as are lost receive bytes during a file.

## Tests (no board)

- `pc_test/run.sh`: the card side (`fileio.c`, FatFs, `wvs.c`, `m5_player.c`) on the PC against a software FPGA. FAT32 and exFAT
  card images with the test files written in interleaved pieces (fragmented); each file, played normally and through
  references, must give the same bytes and frames. PCM, hybrid with `.wvc`, DSD64 and DSD256 (refused). It also runs a gapless
  chain test and **`pc_ui`**: the screen and controls (`ui.inc.c`) with gamepad presses: browsing, playing a folder with
  gapless joins, pause, next and previous, stop, the log, tags (APEv2 in UTF-8, ID3v1 in Latin-1, with and without capability
  bit 12), covers (compared with PIL's box reduction by `mkcovers.py`), made-up EDIDs and the saved per-screen settings
  (in a RAM sector: saving, replugging, a full sector compacted, Auto, deferred while playing, sectors holding other data).
  Needs gcc and Python 3 with Pillow.
- `pc_test/fuzz.sh`: `tags.c`, `cover.c` and TJpgDec on mutated tags and pictures (bit flips, cut files, changed sizes and
  counts) under ASan and UBSan, at this firmware's cover size and the MiSTer player's (240 x 240).
- `tang/m5/sim/run_player_sim.py`: the FPGA side at its pins, with a BL616 stand-in and a card model.
- `common/sim/sim_ref_tests.py`, `common/sim/sd_ref_unit_tb.v`, `common/tools/ref_check.c`, `common/tools/player_ref_test.c`:
  the card reader and the reference frames.
