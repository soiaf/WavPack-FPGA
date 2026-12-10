# WavPack player on the Edge Artix-7 board (XC7A100T-FTG256)

> **Ready-made bitstream:** `m5_a7_192_75.bit` (Vivado, 75 MHz main clock, every feature) on the [Releases](../../../releases)
> page.

This folder runs the M5 WavPack player on the Edge Artix-7 development board. The PC streams compressed `.wv` files over the
board's USB serial link; the FPGA buffers them in its SDRAM, decodes them in real time and plays them on the board's stereo jack
or on an external I2S DAC. Only the board layer lives here: the decoder, transport, buffering and playback logic are the shared
files in `common/rtl/`, and the PC program is `host/m5_host.c`, the same as for the ULX3S.

The board must be the XC7A100T version with the 32 MB SDRAM (the current revision). Older boards have a 512 KB SRAM on the same
pins and need the `bram` build (64 KB on-chip buffer). The XC7A35T version is pin-compatible, but the design does not fit it (see
"Resources").

## What it plays

* **PCM:** 8 to 32-bit integer and 32-bit float (played as 24-bit), mono and stereo (the first two channels of a multichannel
  file), lossless and hybrid (lossy), every WavPack mode, sample rates from 6 to 192 kHz. WavPack 4.0 and later; files from
  WavPack 1 to 3 are reported and skipped.
* **Correction files:** a hybrid `NAME.wv` with `NAME.wvc` next to it plays lossless, bit-exact with `wvunpack`.
* **DSD:** DSD64 and DSD128 on every build, DSD256 on 75 MHz builds. DSD is either converted to PCM on the FPGA (44.1, 88.2 or
  176.4 kHz) or played natively, as the DSD bits themselves, on the jack.
* **Gapless:** consecutive tracks with the same format play as one stream, with no gap.
* **Damaged files:** missing blocks play as silence (as `wvunpack` does); a damaged block is muted from the error on, and the
  next block plays normally.

The limit is the PC link: 12 Mbaud carries about 1.13 MB/s of compressed data. Everything above fits except the densest
material: 192 kHz / 24-bit white noise needs the whole link, and long DSD256 files average 1.15 to 1.55 MB/s, so only the
better-compressed ones (encoded with `-h`) keep up. Short files of any rate play, since they fit the 4 MB buffer.

## What is in this folder

| File | What it is |
|---|---|
| `edge_a7_top.v` | Top level: clocks, reset, UART bridge, SDRAM controller and ODDR chip clock, `m5_core`, buttons, 16 LEDs |
| `clocks_a7.v` | Three MMCMs from the 50 MHz oscillator (clock plan below) |
| `edge_a7.xdc` | Pin and timing constraints, from the vendor's XDC pin list, cross-checked with its Vivado board file |
| `btn_polarity.v` | Learns each button's idle level at power-up, so the design works whichever polarity the buttons have |
| `build_edge_a7.tcl`, `build_edge_a7.sh` (Linux), `build_edge_a7.bat` (Windows) | Vivado non-project build: bitstream, SPI-flash `.mcs`, timing and I/O-block checks, and the reports in `build_a7/<name>_rpt.tar.gz` |
| `program_edge_a7.tcl` | Loads a `.bit` over the on-board USB-JTAG with Vivado |
| `timing_report.py` | Summarises the Vivado timing reports |
| `build_oss_a7.py`, `xdc_to_oss.py` | The same builds with the open-source toolchain (yosys + nextpnr-xilinx), no Vivado |
| `check_bufg_passthrough.py` | Open flow only: stops a build whose router carried nets through unused clock buffers |
| `sdram_sweep_top.v`, `sweep_report.py` | SDRAM chip-clock phase sweep in one bitstream, and the PC script that reads it and suggests `SD_PHASE` |
| `uart_soak_top.v`, `uart_soak.c` | PC-link soak test: the board echoes every byte at 12 / 8 / 6 / 3 Mbaud, the PC tool checks the echo at full speed both ways |
| `bram_test_top.v`, `bram_sweep_top.v`, `brams_xc7_r18.txt` | Block RAM tests for the open toolchain: one memory of each shape the player uses, or every site filled with one shape |
| `sim_prims_a7.v` | Simulation models of the MMCMs (with reset, LOCKED and the DRP), BUFG and ODDR for iverilog |
| `edge_a7_top_tb.v`, `sim_edge_tests.py` | Pin-level simulation of the whole board design over every test case |
| `sdram_sweep_tb.v`, `uart_soak_tb.v` | Simulations of the sweep and soak bitstreams |
| `sdm1_model.py` | Bit-exact Python model of the 1-bit jack modulator (stability and SNR check) |

## Board mapping

| Function | Edge Artix-7 | Notes |
|---|---|---|
| Clock | 50 MHz oscillator, 3 x MMCME2_BASE | same output frequencies as the ULX3S PLLs, so the audio RTL is shared |
| SDRAM | 32 MB (x16, 4 banks, 8192 x 512) | 16 MB addressed; chip clock through an ODDR, phase set by `SD_PHASE` |
| PC link | FT2232H channel B, 12 Mbaud | 8 / 6 / 3 Mbaud also possible (`baud:N`); channel A is the JTAG |
| Jack | stereo jack, one pin + RC filter per channel (G11 left, G15 right) | 1-bit second-order sigma-delta modulator (`JACK_BITS = 1`) |
| I2S | 20-pin expansion connector: pin 5 BCK (M16), 6 LRCK (N16), 7 DIN (P15), 8 MCLK (P16); pin 3 = 3.3 V, 4 = GND | for an external DAC; MCLK only on the `exact` build |
| Buttons | centre M14, top K13, bottom L14, left M12, right L13 | centre = reset, left = test tone, top = louder, bottom = quieter |
| LEDs | 16 | 7:0 player state (reference manual 9.7); 12:8 volume, 13 tone, 14 audio-clock heartbeat, 15 held in reset |
| 7-segment display | not used | its segment lines are SDRAM A5..A12, so its digits are held dark |

The 12-bit SPI DAC (MCP4921, mono) is not used.

### Clock plan

| Clock | Frequency | MMCM settings (50 MHz in) | Use |
|---|---|---|---|
| main | 37.5 or 75 MHz | MMCM 0: x12 / 1 = VCO 600, /16 or /8 | transport, decoder, SDRAM controller |
| SDRAM chip | same as main, phase `SD_PHASE` | MMCM 0: /16 or /8, static phase | `sdram_clk` pin through an ODDR |
| UART | 120 MHz | MMCM 0: /5 | 10 / 15 / 20 / 40 clocks per bit at 12 / 8 / 6 / 3 Mbaud |
| buttons | 24 MHz | MMCM 0: /25 | `btn_polarity` |
| main (fallback) | 25 MHz | MMCM 0: /24 | `25` builds |
| audio, FAMILY 192 | 49.166667 MHz | MMCM 1: x59 / 3 = VCO 983.33, /20 | any rate from 6 to 192 kHz (default) |
| audio, FAMILY 44 | 22.580645 MHz | MMCM 1: x14 / 1 = VCO 700, /31 | up to 88.2 kHz |
| audio, FAMILY 48 | 12.288136 MHz | MMCM 1: x29 / 2 = VCO 725, /59 | up to 48 kHz |
| native DSD | 22.580645 MHz | MMCM 2: x14 / 1 = VCO 700, /31 | DSD64 / 128 / 256 bit clocks at /8, /4, /2 |

There is no FAMILY 96 build: its 24.579832 MHz cannot be made from 50 MHz within the MMCM's limits, and FAMILY 192 plays every
rate.

## Getting started

You need the board, a USB cable to the FT2232H port, and either Vivado (for the JTAG programming and builds) or the open-source
`openFPGALoader`.

1. **Load the bitstream.** With Vivado: `vivado -mode batch -source edge_a7/program_edge_a7.tcl -tclargs m5_a7_192_75.bit`.
   With openFPGALoader: `openFPGALoader -c ft2232 m5_a7_192_75.bit` (add `-f` to write the SPI flash, so the player loads at
   power-up; on Windows give the FT2232H's "Interface 0" the WinUSB driver once with [Zadig](https://zadig.akeo.ie/) and leave
   "Interface 1", the COM port, on the FTDI driver).
2. **Check the jack:** hold the left button. A 1 kHz tone plays after a short ramp, LED 13 lights, and LED 14 blinks at about
   1.5 Hz while the audio clock runs.
3. **Build the PC program:** `host\build_host.bat` in a Visual Studio Developer prompt, or `host/build_host.sh` on Linux. The
   programs land in the repository root.
4. **Windows only:** set the COM port's latency timer to 1 ms (Device Manager -> Ports -> the board's COM port -> Port Settings
   -> Advanced). The default 16 ms slows the link's acknowledgements.
5. **Play:**

       m5_host COM5 C:\music\song.wv
       m5_host COM5 C:\music\album --recursive
       m5_host COM5 C:\music\dsd\track.wv --dsd-native --mhz 75

`m5_host` finds the link rate by itself (12 Mbaud, then 3 Mbaud), so the same program works with the ULX3S.

## Playing with m5_host

`m5_host` prepares each file in memory with the C reference decoder alongside, streams it, and checks the result: every
sample the board plays is covered by a CRC, so each file ends with PASS or FAIL as well as being heard. Playback starts at once;
the rest of the file is prepared while it plays. A folder plays every `.wv` file in name order and ends with a summary, one line
per file: PASS, FAIL, or SKIP for a format the bitstream does not play.

| Option | Effect |
|---|---|
| `--recursive` | include subfolders |
| `--volume 0..23` | start volume (the top / bottom buttons change it while playing) |
| `--gapless` / `--no-gapless` | tracks with the same format in the same folder join by default; `--gapless` joins across folders too, `--no-gapless` plays each track on its own |
| `--start-s S` / `--length-s L` | play only that part of each file, sample-accurate |
| `--position` | print the playing position about once a second, and each track change as it is heard |
| `--skip-after-s S` | skip to the next track after S seconds |
| `--dsd-rate 44100 / 88200 / 176400` | PCM rate for DSD files (default 44100) |
| `--dsd-native` | play DSD natively on the jack (the board's volume does not apply) |
| `--no-wvc` | play hybrid files lossy even when a `.wvc` exists |
| `--gap-skip` | skip missing blocks instead of playing them as silence |
| `--device` | build the stream the way a standalone player does (block headers only, no reference decode); output CRCs are not checked |
| `--check-device FILE/FOLDER` | no board: compare the two stream builders file by file |
| `--chunk N` | frames per decoder chunk, 16 to 2048 (default 512) |
| `--mhz 75` | the main clock, for the decoder-load figures (37.5 by default) |
| `--bram` | for a `bram` build |
| `--baud B` | force the link rate (`3`, `12` or the full figure) |
| `--stall-at S --stall-for S [--stall-every S]` | pause the sender, to test buffering |

The full description is at the top of `host/m5_host.c`. `wv_scan` (built with the host) reports what the player would face with a
set of files without playing them: chunk sizes, decoder work, link share and the buffering needed, for PCM and DSD.

## Building

### Vivado (recommended)

From the repository root:

    edge_a7/build_edge_a7.sh 75             (Linux; build_edge_a7.bat on Windows)

The result is `build_a7/m5_a7_192_75.bit` (and `.mcs` for the SPI flash), with the reports in `build_a7/<name>_rpt.tar.gz`. The
script stops if timing fails and warns if the SDRAM registers were not packed into the I/O blocks.

| Option | Effect |
|---|---|
| `any` (default), `44`, `48` | audio clock family |
| `75`, `25` | main clock 75 MHz or 25 MHz; default 37.5 MHz (no DSD256 at 37.5 or 25 MHz) |
| `bram` | 64 KB on-chip buffer instead of the SDRAM (run the host with `--bram`) |
| `phase:N`, `cas:N` | SDRAM chip-clock phase in degrees (default 157.5 at 37.5 MHz, 292.5 at 75 MHz) and read-capture clocks (2 / 3) |
| `baud:N` | link rate in Mbaud (default 12) |
| `gen:I2S_EXACT:1` (`exact` in the open flow) | MCLK output and exact clock division for an MCLK-clocked DAC |
| `gen:NAME:VALUE` | any top-level parameter |
| `sweep`, `soak` | the SDRAM phase sweep or the link soak test instead of the player |
| `35t` | the XC7A35T part (does not fit) |
| `explore`, `prog` | slower placement for better timing; program the board afterwards |

On Ubuntu newer than 24.04, Vivado 2025.2 needs two library links first; see the header of `build_edge_a7.sh`.

### Open-source toolchain (openXC7)

The open flow (yosys + nextpnr-xilinx) needs about 3.6 GB instead of Vivado's tens of GB and runs on Windows and Linux. It
builds the 37.5 MHz player and every test bitstream. Use Vivado for 75 MHz: openXC7 release 2026-10-11, the one tested
here, does not time the DSP and block-RAM output paths, and its 75 MHz builds fail in placement-dependent ways. A later release
may; check its timing against Vivado's before trusting it at 75 MHz.

    python edge_a7\build_oss_a7.py                   the player, 37.5 MHz  -> build_oss\m5_oss_192.bit
    python edge_a7\build_oss_a7.py sweep             SDRAM phase sweep     -> build_oss\sweep_oss.bit
    python edge_a7\build_oss_a7.py soak              link soak test
    python edge_a7\build_oss_a7.py bramsweep:M       block RAM sweep, M = 0..8

The options are the same as for the Vivado scripts. The player takes a few minutes of synthesis and up to about 45 minutes of
place and route; `seed:N` tries another placement if routing gets stuck.

**Install:**
1. The openXC7 toolchain from [cavearr/toolchain-openxc7-releases](https://github.com/cavearr/toolchain-openxc7-releases/releases).
   Use release 2026-10-11 or later: earlier releases can route an ordinary net through an unused clock buffer, which leaves it
   constant on the board. `check_bufg_passthrough.py` runs after every routed build and stops if that happens. Before trusting a
   newer release, run the block RAM sweeps (every mode must end with `#E 000`) and the player.
2. The YosysHQ [oss-cad-suite](https://github.com/YosysHQ/oss-cad-suite-build/releases) release that the openXC7 release names
   ("Requires yosys: ..."), with its `bin` on `PATH` (on Windows run its `environment.bat`). It provides yosys, the Python that
   `fasm2frames` uses on Windows, openFPGALoader and iverilog.

On Windows, an "Entry Point Not Found ... __cxa_call_terminate" error from `yosys.exe` means an older `libstdc++-6.dll` elsewhere on
the machine is loaded first. Copy `libstdc++-6.dll`, `libgcc_s_seh-1.dll` and `libwinpthread-1.dll` from `oss-cad-suite\lib` into
`oss-cad-suite\bin`.

How the open flow differs from Vivado (all handled by the script):
* The constraints are converted from `edge_a7.xdc` by `xdc_to_oss.py`.
* nextpnr-xilinx ignores the `IOB` attribute, so the SDRAM registers sit in the fabric next to the pins. Their delay can shift a
  little between builds; the SDRAM window is wide enough that this does not matter, but measure it with this flow's sweep.
* Block RAM cascading is off in synthesis (nextpnr-xilinx cannot route the cascade wires).
* `opt_merge -share_all` runs after synthesis; without it nextpnr sees too many control sets to legalise the placement.
* The MMCM's dynamic fine phase shift cannot be used (the bit database lacks it), so the sweep rewrites the phase through the
  DRP. At 75 MHz only phases that are multiples of 4 steps work, because openXC7 leaves the MMCM's power register clear.

### SDRAM clock phase

The default phases were measured on the board and suit it as long as the board and toolchain are the same. To measure again:

    edge_a7\build_edge_a7.bat sweep prog         (or the open-flow sweep)
    python edge_a7\sweep_report.py COM5          then press the centre button to start a sweep

The sweep moves the chip clock across the whole period in 128 steps, re-initialises the SDRAM and writes and reads 65,536 words at
each step, and the script prints the passing window and the `SD_PHASE` at its centre. Measured on the board:

| Main clock | Passing window | Phase used |
|---|---|---|
| 37.5 MHz | 3.75 to 19.79 ns of 26.67 ns (16.0 ns wide) | 157.5 degrees (11.67 ns), about 8 ns margin each side |
| 75 MHz (read capture 3) | 7.3 ns to 0.4 ns into the next period (6.9 ns wide) | 292.5 degrees (10.83 ns), about 3 ns margin each side |

If no phase passes, check the SDRAM pin assignments before anything else.

## How the board layer works

* **Jack:** each channel is one pin with an RC filter, driven by a 1-bit second-order sigma-delta modulator (CIFB, noise transfer
  function (1 - z^-1)^2) from the 16 most significant bits after the digital volume. A half-scale 1 kHz tone measures 83 dB
  in-band SNR with the 44.1 kHz sample-and-hold, about 100 dB for the modulator alone, and the modulator is stable from idle to
  0.94 of full scale. Like any such modulator it has some idle tones on very quiet material; native DSD avoids it.
* **Native DSD:** the FPGA packs 32 DSD bits per channel into each word, which goes through the normal buffer ring, and
  `common/rtl/dsd/dsd_sink.v` shifts the bits out on the jack pins from its own clock. It starts and stops by ramping the pin
  density over 0.37 s, so there is no thump. A 1-bit stream cannot be attenuated, so native DSD plays at the recording's level
  (SACD 0 dB is about 6 dB below PCM full scale). Switching between PCM and native DSD within one gapless stream is not supported.
* **Buttons:** the vendor XDC, the user manual and the board file disagree on the buttons' polarity, so `btn_polarity.v` takes
  each button's level about 3 ms after power-up as "released" (do not hold a button while the bitstream loads). `gen:BTN_POLARITY:0`
  or `:1` forces active high or active low.
* **7-segment display:** its digit enables are held at the "off" level (`SEG_AN_OFF = 0`); a board revision whose digits light up
  during playback needs `gen:SEG_AN_OFF:1`.
* **Integrity checks:** STATUS carries a CRC of every compressed byte as it leaves the buffer memory, and each BLOCK_DONE record
  carries CRCs of the block's descriptor and of the bytes copied into the decoder, plus where and why a block was muted. `m5_host`
  compares them with what it sent, so a fault can be placed in the memory, the copy or the decoder. See the reference manual for
  the frame layouts and the capability bits.

### External DAC

The I2S pins carry 16 to 24-bit audio at the file's sample rate, for a DAC that recovers its own clock (a PCM5102A board, for
example). A DAC that needs MCLK, such as the Pmod I2S2 (CS4344), needs the `exact` build on FAMILY 44 (`python
edge_a7/build_oss_a7.py 44 exact`, or `gen:I2S_EXACT:1 44` with Vivado): it adds MCLK on pin 8 and divides the clocks exactly at
44.1 and 88.2 kHz (and DSD played as PCM at those rates). Wiring for the Pmod I2S2 (top row only, the line-out DAC):

| Pmod I2S2 | Signal | Edge expansion connector | FPGA pin |
|---|---|---|---|
| 1 | MCLK | pin 8 | P16 |
| 2 | LRCK | pin 6 | N16 |
| 3 | SCLK (BCK) | pin 5 | M16 |
| 4 | SDIN | pin 7 | P15 |
| 5 | GND | pin 4 | |
| 6 | VCC | pin 3 (3.3 V, not pin 1, which is 5 V) | |

Keep the wires short: MCLK is 11 to 23 MHz. With long jumper leads the Pmod crackled on this board; the same Pmod plugged
straight into the Tang Console's PMOD connector with the same clocking plays clean (`tang/tone_test/`).

## Testing

### Simulation

    python ulx3s/sim_m5_tests.py                  the ULX3S top level
    python edge_a7/sim_edge_tests.py              the Edge top level, every generated case (--main75 for 75 MHz)
    python edge_a7/sim_edge_tests.py d64n d128n   selected cases (generate them first with common/sim/gen_m5_cases.py)

The pin-level testbench drives the link pins with the generated stream and checks, for every case: the frames and CRC the
consumer played, the I2S pins (or the jack pins at the DSD bit clock for native DSD, including the frame rate), every BLOCK_DONE
record, the buffer CRC and zero underruns. The MMCM models derive every clock from the real `clocks_a7.v` parameters and check
the VCO and phase-detector limits. The behavioural SDRAM model has no setup and hold timing, so the sweep passes at every point in
simulation; the real window only shows on the board. The testbench uses a 256-byte SDRAM ring and no flow control, so a
simulation case must stay small (about 24 KB of buffering).

### On the board

* `python ulx3s/run_m5_hw.py COM5 --full --family any flucky fmix`: the generated full-length cases, with the same PASS criteria
  as the ULX3S.
* `m5_host COM5 FOLDER --recursive`: any folder of `.wv` files. The test suites used during development (PCM of every bit depth,
  mode, hybrid bitrate and rate up to 192 kHz; damaged files; WavPack 4.0 to 5.x; a 56-minute album image; DSD64 / 128 / 256,
  via PCM and native; correction files; gapless albums) pass on the 75 MHz build.
* **Link soak test** (`soak` bitstream, `uart_soak COM5 12000000 60`): the right button steps the board through 12 / 8 / 6 /
  3 Mbaud. Measured: 12 Mbaud at 1,164.8 kB/s each way (97 % of the line), 8 Mbaud at 784.1 kB/s, both with no errors.
* **Block RAM sweep** (open flow, `bramsweep:0` to `8`): every mode must end with `#E 000`. Run it after any toolchain update.

## Resources

Vivado 2025.2, 75 MHz build (`build_edge_a7.sh 75`): about 41,000 LUTs, 31,000 flip-flops, 75 RAMB36 + 11 RAMB18 and 50 DSP48E1
of the XC7A100T's 63,400 / 126,800 / 135 / 240; timing met with about 0.6 ns of slack, every SDRAM register in an I/O block.

The XC7A35T (20,800 LUTs, 50 block RAMs) is too small: the buffers could be cut (`NS_LOG2`, `RING_AW`), but the logic would still
not fit.
