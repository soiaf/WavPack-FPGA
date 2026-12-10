# WavPack-FPGA

A WavPack audio player in hardware. The FPGA decodes [WavPack](https://www.wavpack.com) files in Verilog, in real time and
bit-exactly, and plays them: lossless, lossy and hybrid PCM in every mode, the `.wvc` correction files, and DSD up to DSD256.
The same player runs on five boards, from development boards fed by a PC to standalone players that read a microSD card.

## What it plays

- **PCM, every WavPack mode:** lossless and hybrid (lossy), mono and stereo, 8 to 32-bit integer and 32-bit float, 6 to
  192 kHz, joint stereo, fast / normal / high / very high and `-x`, WavPack 4.0 to 5.x files.
- **Hybrid with correction file:** `NAME.wv` + `NAME.wvc` play lossless, bit-exact with `wvunpack`.
- **DSD** (WavPack 5): DSD64, DSD128 and, on the faster builds, DSD256; played as PCM, or as native DSD on the Edge board.
- **Gapless** playback from one track to the next, including format changes at the boundary.
- **Self-checking:** every block's CRC is checked in the FPGA, and the player can report checksums of everything it decoded
  and played, so a host can prove a whole run bit-exact.

## The boards

| Board | How it plays | Highlights | Folder |
|---|---|---|---|
| **Game Bub** (rev 4) | **Stock 1.1 firmware:** an ordinary core on the card, the music in a "pack" file made on a PC | menu and album covers on the handheld's screen; 48 kHz output; DSD256 | [`gamebub/pack/`](gamebub/pack/README.md) |
| | **Patched firmware:** a player in the Tools menu that reads `.wv` files from the SD card, or a PC over USB | the file's own sample rate on the DAC; covers; gapless folders | [`gamebub/`](gamebub/README.md) |
| **Sipeed Tang Console 138K** | standalone: microSD card, HDMI screen, USB gamepad | HDMI menu with covers, HDMI audio, an optional Pmod DAC | [`tang/`](tang/README.md) |
| **DE10-Nano (MiSTer)** | a MiSTer core; the music from MiSTer's SD card | a menu with covers on HDMI; MiSTer's audio and controllers; up to 192 kHz / 24-bit and DSD128 | [`mister/`](mister/README.md) |
| **Edge Artix-7** (XC7A100T) | streamed from a PC over USB (12 Mbaud) | the development board: native DSD on its jack, DSD256 at 75 MHz, every test | [`edge_a7/`](edge_a7/README_EDGE_A7.md) |
| **ULX3S** (ECP5-85F) | streamed from a PC over USB (3 Mbaud) | the first board; open-source toolchain | [`ulx3s/`](ulx3s/README_M5.md) |

Ready-made bitstreams, firmware and PC tools are on the [Releases](../../releases) page. Each board's README explains how to
build and install it.

## How it works

The FPGA does the decoding and the playback; a host does the file handling. The host (a PC, the Game Bub's microcontroller,
the Tang's BL616, MiSTer's ARM, or the FPGA's own pack reader) reads the `.wv` file, sends the compressed data, and sends one
small descriptor per WavPack block. The FPGA buffers the compressed data (4 MB per stream in SDRAM or DDR3 on most boards,
seconds of audio), decodes each block (an entropy decoder, a pipelined decorrelation stage per term, the DSD decoder and
decimator), and plays the samples at the file's own
rate through the board's audio output. The descriptor is the only interface between the two sides, so the decoder never
parses a WavPack header.

The full description, from the link protocol to the decoders and the verification, is the
[reference manual](docs/wavpack_fpga_reference.md) (also as [PDF](docs/wavpack_fpga_reference.pdf)).

## Repository layout

| Folder | What |
|---|---|
| `common/rtl/` | the player: frame receiver, buffers, descriptor queue, the stream decoder, playback; `core/` the PCM decode core, `dsd/` the DSD decoder, `core_old/` an older decode core for the ULX3S |
| `common/c/` | portable C: the tiny WavPack decoder the RTL is checked against, the stream and descriptor builders, the player engine used by every standalone host |
| `common/wvdec/`, `common/wvdec-rs/` | the player's whole decode path as one C program, and its port to Rust (WAV / DSF output, bit-identical to the FPGA) |
| `common/sim/`, `common/formal/`, `common/tools/` | simulations, formal proofs, test-file generators and checkers |
| `host/` | PC tools for the streamed boards: `m5_host` (the player), `m5_emu` (a software board), `wv_scan` |
| `edge_a7/`, `ulx3s/`, `gamebub/`, `tang/`, `mister/` | one folder per board: top level, pins, clocks, build scripts, board-specific software |
| `testfiles/` | small synthetic test files and WavPack's fuzzing regression files (no music) |
| `docs/` | the reference manual |

## Building and testing

Everything is built from the repository root. In short (details in each board's README):

| Task | Command |
|---|---|
| PC tools (Linux / Windows) | `host/build_host.sh` / `host\build_host.bat` (Visual Studio prompt) |
| play a file on the Edge board | `m5_host COM5 FILE.wv` or a folder (options at the top of `host/m5_host.c`) |
| Edge bitstream | `edge_a7/build_edge_a7.sh 75` (Vivado) or `python edge_a7/build_oss_a7.py` (open-source flow) |
| ULX3S bitstream | `ulx3s\build_m5.bat 192` (OSS CAD Suite shell) |
| Game Bub pack core | `gamebub/build_pack_core.sh` (Vivado; see `gamebub/pack/README.md`) |
| pin-level simulations | `python ulx3s/sim_m5_tests.py`, `python edge_a7/sim_edge_tests.py [--main75]` |
| the repeatable verification run | `python common/sim/verify.py` |

## Licences

The project's own code is BSD 3-Clause ([`LICENSE`](LICENSE)). The parts that extend other projects take their licence: the
Game Bub firmware app is GPL-3.0 and its FPGA platform changes CERN-OHL-S-2.0 (as the Game Bub's own code), and the MiSTer glue
is GPL-2.0 (as MiSTer's framework). Third-party components keep theirs. The details, and what each built bitstream is
licensed under: [`LICENSES.md`](LICENSES.md).

## Credits

- **WavPack** is by David Bryant. The decoder follows WavPack's own algorithms, and its tiny decoder (BSD) is the reference the
  hardware is checked against.
- **Game Bub** is a handheld by Eli Lipsitz. The Game Bub cores and firmware app here are **unofficial**: this project is not
  affiliated with, or endorsed by, the Game Bub project.
- Third-party code: usb_hid_host by nand2mario, usb_cdc by ulixxe, FatFs and TJpgDec by ChaN, PicoRV32 by Claire Xenia Wolf
  (YosysHQ), the Bouffalo SDK's SD driver; see `LICENSES.md`. Board and product names belong to their owners.

## How it was made

WavPack-FPGA was developed by Peter McQuillan with the assistance of Claude, Anthropic's AI model, which wrote much of the
Verilog, C and tooling under his direction. Every part is checked in simulation against reference decoders (the tiny decoder,
libwavpack's `wvunpack`) and was tested on the real boards.
