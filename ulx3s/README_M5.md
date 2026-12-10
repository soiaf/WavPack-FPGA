# WavPack player on the ULX3S (ECP5-85F)

> **Ready-made bitstreams:** `m5_ulx3s_any.bit` (the player, any rate from 6 to 192 kHz) and `us2_test.bit` (the US2 link
> test) on the [Releases](../../../releases) page.

The PC streams compressed `.wv` files to the board over the FT231X serial port (US1, 3 Mbaud); the FPGA buffers them in the
SDRAM, decodes them in real time and plays them on the board's 3.5 mm jack and on I2S pins for an external DAC. The decoder,
transport and buffering are the shared files in `common/rtl/`, as on the Edge board; this folder holds the ULX3S board layer.
The open-source toolchain (yosys, nextpnr-ecp5, ecppack) builds it.

## What it plays

PCM from 8 to 32-bit integer and 32-bit float (played as the clipped 24-bit data the decoder produces), mono and stereo (the
first two channels of a multichannel file), lossless and hybrid, every WavPack mode, any sample rate from 6 to 192 kHz on the
default build; hybrid files lossless with their `.wvc`; gapless joins; missing blocks as silence; part of a file. DSD64 plays
as PCM, but needs most of the link; DSD128 is faster than the 3 Mbaud link (about 0.29 MB/s), and there is no native DSD output
or DSD256 on this board.

## Getting started

1. **Load the bitstream** through **US1** (the FT231X; Windows sees `VID_0403&PID_6015`): `fujprog m5_ulx3s_any.bit`. US2 goes
   to the FPGA directly and shows "ULX3S FPGA (DFU)"; with only US2 connected fujprog reports "Cannot find JTAG cable".
2. **Check the jack:** hold FIRE1 (btn[1]) for a 1 kHz test tone on both channels.
3. **Build the PC program:** `host\build_host.bat` (Visual Studio Developer prompt) or `host/build_host.sh` (Linux).
4. **Windows only:** set the COM port's latency timer to 1 ms (Device Manager -> Ports -> the board's COM port -> Port
   Settings -> Advanced).
5. **Play:** `m5_host COM4 C:\music\song.wv`, or a folder (`--recursive` for subfolders). `m5_host` finds the link rate by
   itself (12 Mbaud for the Edge, then 3 Mbaud). Its options are listed in `edge_a7/README_EDGE_A7.md` and at the top of
   `host/m5_host.c`; `--bram` is needed with a `bram` build.

`m5_host` checks every file as it plays: PASS means the frames the board played and their CRC equal the C reference decoder's,
with no underruns, and every block's BLOCK_DONE record matches.

## The jack and the buttons

The jack is driven from FPGA pins through a 4-bit resistor ladder per channel (`common/rtl/audio_jack.v`, `JACK_BITS = 4`): a
second-order sigma-delta modulator switches the 4-bit code at the audio clock / 4 from the 16 most significant bits of each
sample. A half-scale 1 kHz tone measures 88.8 dB in-band SNR in the model. At idle the jack sits at 0 V; when playback starts
the level ramps to mid-scale over about 50 ms before the audio starts (so the first 50 ms of a stream are muted on purpose),
and at the end it ramps back to 0 V.

* **Volume:** starts at -15 dB, in 3 dB steps (0 = loudest, the full 3.3 V swing; 23 = quietest). UP (btn[3]) louder, DOWN
  (btn[4]) quieter; `m5_host ... --volume N` sets it at the start of a stream.
* **FIRE1 (btn[1]), held:** 1 kHz test tone.
* **Power button (btn[0]):** reset.

The I2S pins for an external DAC are gp[24] = BCK, gn[24] = LRCK, gp[25] = DIN.

LEDs: 0 PLL locked, 1 running, 2 playing, 3 a link frame was dropped, 4 UART error, 5 a BLOCK_DONE mismatch or a refused
format, 6 overflow or underrun, 7 play done.

## Building

From the repository root, in an OSS CAD Suite shell:

    ulx3s\build_m5.bat any [prog]          -> build_ulx3s\ (prog: program the board afterwards)

| Option | Effect |
|---|---|
| `any` (= `192`) | audio clock 49.17 MHz: any rate from 6 to 192 kHz (the default bitstream) |
| `44`, `48`, `96` | slower audio clocks: up to 88.2, 48 or 96 kHz (easier timing) |
| `25` | 25 MHz main clock instead of 37.5 MHz (pass `--mhz 25` to the host for the load figures) |
| `bram` | 64 KB on-chip buffer instead of the 4 MB SDRAM ring (run the host with `--bram`) |

The audio side makes each sample rate from the fixed audio clock with a 32-bit phase accumulator, so one bitstream plays every
rate up to the audio clock / 256, also inside a gapless chain.

The SDRAM build buffers the compressed data in a 4 MB ring with 32 block-descriptor slots: link -> 8 KB on-chip stage -> SDRAM
ring -> 16 KB front FIFO -> decoder. The SDRAM chip clock goes through an ODDR at the measured phase (`pll_25_24_37p5_sd.v`):
the passing window on the board was 2.7 to 18.8 ns of the 26.7 ns period.

Resources (yosys and nextpnr-ecp5, `any` build): 55.5k of 83.6k LUT4 (66 %), 29.9k flip-flops, 179 of 208 DP16KD (86 %), 64 of
156 MULT18X18D; main clock 45.1 MHz (37.5 needed), audio clock 64.7 MHz (49.17 needed). Place and route takes about 30 minutes.

## Testing

| Command | What it does |
|---|---|
| `python common/sim/gen_m5_cases.py --wv FOLDER` (`--full` for whole files) | makes the test cases from the `.wv` test files (`p\`, `pfull\`) |
| `python ulx3s/sim_m5_tests.py [CASE ...]` | simulates the board top level over the cases (the SDRAM build with a 256-byte ring so it wraps; `--bram` for the on-chip build) |
| `python ulx3s/run_m5_hw.py COM4 [--full] [--family any] [CASE ...] [-- host options]` | plays the generated cases on the board |
| `... -- --stall-at 20 --stall-for 3 [--stall-every S]` | the PC stops sending for 3 s: with the SDRAM buffer there must be no underrun |
| `... s12 flucky -- --skip-after-s 3` | a RESET in the middle of playback: the next case must still pass exactly |
| `python common/tools/mk_gapless.py g_a s12 mono flt st16` | a gapless chain case (the testbench also fails on any silent frame between tracks) |

## Other folders

* `m4/`: the hardware verification build: the FPGA decodes and sends every sample back to the PC, which compares it word for
  word with the C reference decoder (not real time).
* `us2_test/`: a test of the board's second USB port (US2) as a USB serial port run by the FPGA, about three times the speed of
  the 3 Mbaud link. The player does not use it yet.
