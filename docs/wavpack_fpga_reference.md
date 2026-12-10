---
title: "WavPack Decoder and Player on an FPGA"
subtitle: "Reference manual: Edge Artix-7, ULX3S, Game Bub, Tang Console 138K, DE10-Nano (MiSTer)"
date: "First public release"
---

# 1. Overview

The project is a **WavPack audio player in hardware**. The FPGA decodes WavPack blocks in Verilog, in real time and
bit-exactly, and plays them on the board's audio output. A host sends it the compressed data and one small descriptor per
block. The host is a PC over a serial link, or a processor on the board reading a microSD card: the Game Bub's ESP32-S3, the
Tang Console's BL616, the DE10-Nano's ARM running Linux, or (in the Game Bub pack core) the FPGA itself reading a pack file
through the stock firmware.

This manual is the single place that explains what the system does, how it is organised, how the host and the board talk,
how to build, test and run it, what has been verified, and why it is built the way it is. Section 1.3 and
chapter 11 cover each board; the board READMEs have the details.

## 1.1 What it does

- **PCM WavPack, every mode:** lossless and hybrid (lossy), mono and stereo, 8 to 32-bit integer, float (played as the
  clipped 24-bit integers the decoder produces, as the tiny decoder does), joint stereo, all compression modes including
  "very high" and `-x`, 16 decorrelation terms, WavPack 4.0 to 5.x files. 6-channel files play their first channel pair.
- **Hybrid + correction file (`.wvc`):** lossless, bit-exact with `wvunpack` (section 5.4).
- **DSD (WavPack 5 DSD files):** DSD64, DSD128 and DSD256 (the last on 75 MHz builds), raw, fast and high mode. Played as PCM
  (decimated to 44.1, 88.2 or 176.4 kHz) or, on the Edge board, as native DSD on the jack (section 8).
- **Any sample rate** from 6 to 192 kHz from one bitstream (Edge, ULX3S); the Game Bub plays the exact rates of its DAC's two
  clock families; the Game Bub pack core converts everything to the stock framework's 48 kHz (section 11.6).
- **Gapless** playback of consecutive tracks, including format changes at the boundary (section 10).
- **Buffering:** on most boards the compressed stream is buffered in external memory, 4 MB per stream: SDRAM on the ULX3S,
  Edge and Game Bub, DDR3 on the Tang Console. That is several seconds of PCM, so the host can stall without an audible gap.
  The look-ahead is also limited to 32 WavPack blocks (16 in the Game Bub pack core), which is only about 1 s of DSD128.
  The MiSTer core, and the `bram` builds of the ULX3S and Edge, use 64 KB of block RAM instead: a fraction of a second, which
  suffices on MiSTer, where Linux reads the card on the same board (section 6.5).
- **RESET at any moment** (stop, skip): old audio stops at once and everything buffered is discarded.
- **Missing blocks played as silence**, and **part of a file** played sample-accurately (a frame window per descriptor).
- **Self-checking:** every block's WavPack CRC is checked in the FPGA; STATUS reports CRCs of what was buffered, decoded
  and played, so a host can prove a whole run bit-exact (section 4.3, Appendix A).

## 1.2 What it does not do

- **File parsing on the FPGA.** The host reads the `.wv` file and builds the descriptors; the FPGA never sees a WavPack header.
  This is deliberate: the descriptor is a clean interface that a soft CPU or an HDL parser could replace later.
- **Seeking inside a playing stream** (a new stream with a frame window does it: section 5.3), multichannel downmix,
  ReplayGain, fades, S/PDIF or USB audio out.
- **The heaviest streams over the serial links:** dense 192 kHz / 24-bit and most DSD256 files exceed the Edge board's
  12 Mbaud UART; DSD128 and up exceed the Game Bub's USB link (its SD-card mode plays them). Section 4.12.

## 1.3 The boards

| | ULX3S | Edge Artix-7 | Game Bub (rev 4) | Tang Console 138K | DE10-Nano (MiSTer) |
|---|---|---|---|---|---|
| FPGA | Lattice ECP5 LFE5U-85F | Xilinx XC7A100T (FTG256) | Xilinx XC7A100T (CSG324) | Gowin GW5AST-138 | Intel Cyclone V SE |
| Main clock | 37.5 MHz | 37.5 MHz (open-source flow) or 75 MHz (Vivado) | 75 MHz (Vivado) | 37.5 MHz | 36.875 MHz |
| Decode core | older fusion core (`OLD_DECORR`) | term pipeline | term pipeline | term pipeline | term pipeline |
| Host | PC, UART 3 Mbaud (FT231X) | PC, UART 12 Mbaud (FT2232H) | patched firmware: the ESP32-S3 (SD card) or a PC over USB; stock firmware: the pack core's own reader | the BL616 (microSD card, USB gamepad) | Linux on the ARM (SD card), through two rings in DDR3 |
| Audio out | 4-bit resistor-ladder jack; I2S pins | 1-bit sigma-delta jack (native DSD too); I2S pins | TLV320DAC3101 (headphones, speaker); the pack core through the framework at 48 kHz / 16-bit | HDMI audio and a Pmod I2S2 DAC | MiSTer's audio (HDMI, analog, S/PDIF) |
| Screen | | | the handheld's (firmware's UI, or the pack core's menu) | HDMI 640 x 480, menu with covers | HDMI, menu with covers |
| Stream buffer | SDRAM, 4 MB per stream | SDRAM, 4 MB per stream | SDRAM, 4 MB per stream | DDR3, 4 MB per stream | block RAM, 64 KB per stream |
| Native DSD | no | yes | no (DSD plays as PCM) | no | no |
| DSD256 | no | 75 MHz builds | yes | no (37.5 MHz) | no |
| `.wvc` | yes | yes | yes | yes | yes |
| Board folder | `ulx3s/` | `edge_a7/` | `gamebub/` (`gamebub/pack/`: the pack core) | `tang/` | `mister/` |

All of the boards build the same player from `common/`; only the board layer differs (section 3.3). The Edge board is the
development board: every feature runs there, and every test.

## 1.4 Conventions

All multi-byte fields on the wire are little-endian. "Main clock" is the decoder / transport domain (37.5 or 75 MHz), "audio
clock" the domain of the audio output. "Frame" means a *transport frame* (chapter 4) unless it says "audio frame", which is
one sample for every channel. Capability bits are those of the STATUS capability word (Appendix A). CRC-32 values are the
reflected polynomial 0xEDB88320, initial value 0xFFFFFFFF, **no final inversion** ("raw"), unless stated otherwise.

## 1.5 Test files named in this manual

Measurements and results in this manual name the files they were made with:

| File | What it is | Where to get it |
|---|---|---|
| `luckynight.wv` (`flucky` in the generated full-length cases) | one minute of CD audio, 44.1 kHz / 16-bit stereo, WavPack default mode; the usual reference for decoder speed | the WavPack version of `luckynight.wav` in the FFmpeg samples archive, [A-codecs/lossless](https://samples.ffmpeg.org/A-codecs/lossless/) |
| WavPack test suite: `bit_depths/`, `hybrid_bitrates/` (`1024kbps.wv` and the others, with their `.wvc` files), `num_channels/`, `special_cases/` (`cue_sheet.wv`: a 56-minute album image), `speed_modes/` | WavPack's own coverage of bit depths, hybrid bitrates, channel counts, modes and special cases | [A-codecs/lossless/wavpack/test_suite](https://samples.ffmpeg.org/A-codecs/lossless/wavpack/test_suite/), or as one zip, [test_suite.zip](http://www.rarewares.org/wavpack/test_suite.zip), linked from the [WavPack downloads page](https://www.wavpack.com/downloads.html) |
| `fstereo16.wv` and the other files in `testfiles/` | short synthetic PCM, hybrid, `.wvc` and DSD files | this repository |
| `testfiles/fuzz/` | WavPack's OSS-Fuzz regression files (damaged on purpose) | this repository (BSD, from WavPack) |
| `worst_192k_24.wv` | 30 s of white noise at 192 kHz / 24-bit (35 MB): the densest PCM stream, a stress test for the decoder and the links | not distributed (35 MB); make it with `python common/tools/make_worst_case_wav.py worst_192k_24.wav --seconds 30` (full-scale white noise, a fixed seed), then encode it with WavPack, for example `wavpack -hhx6 worst_192k_24.wav` |
| `1024kbps_vhigh.wv` | 24-bit / 96 kHz hybrid at 1024 kbps in very high mode (16 decorrelation terms): the heaviest decorrelation load | not distributed |
| `aria.wv`, the Goldberg DSD128 files, "Angel Eyes" (DSD256) | DSD recordings used for listening and load tests | not distributed (recordings from a private collection) |

# 2. WavPack in brief

The minimum needed to read the rest. The authoritative description is the WavPack source (the tiny decoder, libwavpack).

## 2.1 File structure

A `.wv` file is a sequence of **blocks**. Each starts with a 32-byte header (`wvpk`, block size, version, block index, total
samples, samples in this block, a 32-bit flags word and a CRC of the decoded samples), followed by **metadata sub-blocks**:
decorrelation terms, weights and sample history, entropy variables, hybrid profile, and the **bitstream** with the
entropy-coded residuals. Blocks are up to 131,072 frames; encoders typically write about half a second.

The flags word carries bytes per sample, mono, hybrid, joint stereo, cross-channel decorrelation, float, int32, the shift,
the sample-rate index and (bit 31) DSD. **A block is self-contained**: decorrelation state, entropy medians and bit position
restart at each block. This is why the host can hand the FPGA one block at a time and why a RESET can drop everything cleanly.

## 2.2 PCM decoding

For each block:

1. **Entropy decode.** An adaptive Golomb-like code driven by three running **medians** per channel (in hybrid mode also
   error limits and slow levels) yields one residual per sample. Large values use an escape code whose run of ones can be long
   (section 16.7).
2. **Decorrelation.** Up to 16 passes ("terms"), applied in reverse order. Each predicts a sample from earlier samples
   (terms 1..8 a delay line, 17 and 18 the two previous samples, -1 / -2 / -3 the other channel) times an adaptive **weight**,
   adds the prediction, and nudges the weight by `delta`.
3. **Post-processing.** Undo joint stereo, expand false stereo, apply shift / fix-ups, accumulate the CRC. A sample beyond the
   **mute limit** marks the block as garbage ("muted").
4. **CRC** against the block header.

**Hybrid** blocks carry a quantised residual; the **correction file** (`.wvc`) has, for the same block index, a second bitstream
that restores the exact residual. Decoding lossless means reading both bitstreams side by side, plus the noise-shaping state.

## 2.3 DSD

A DSD block holds 1-bit audio at 64, 128 or 256 x 44.1 kHz, as bytes (8 bits of one channel). WavPack codes it in one of three
modes: raw (stored), fast (an adaptive probability table, arithmetic-coded) or high (a heavier context model). The decoder
outputs DSD bytes; playing them as PCM needs a decimation filter (WavPack's own 56-tap fs/8 filter, then half-band stages).

## 2.4 What is in hardware

All of 2.2 and 2.3 runs in the FPGA: the PCM decode core (chapter 7), the DSD block decoder and decimator (chapter 8), and the
whole playback path. Parsing the file and its headers and building descriptors are done by the host (chapter 11). The PC host
can also run the C reference decode of every block, to predict and check every CRC the board reports.

# 3. System architecture

## 3.1 Data path

```
 host                                       FPGA, main clock (37.5 / 75 MHz)
 -----------------------------              -------------------------------------------------------------
 .wv (+ .wvc) -> frame builder              link bytes (UART bridge / host-bus FIFO)
 RESET CONFIG BLOCK DATA DATA2 CONTROL ==>     |
 <== STATUS BLOCK_DONE                     stream_frame_rx  (CRC-16, sequence numbers, room checks)
                                              |                      |                         |
                                         BLOCK frames            DATA frames               DATA2 frames
                                              |                      |                         |
                                        stream_desc_q          stream_byte_fifo_sd       stream_byte_fifo_sd
                                        (32 x 2 KB slots)      FIFO 1: SDRAM ring 4 MB   FIFO 2: SDRAM ring 4 MB
                                              |                      |                         |
                                              +----------+-----------+-------------------------+
                                                         | (by the applied CONFIG: PCM or DSD)
                              +--------------------------+---------------------------+
                              v                                                      v
                       stream_decoder (PCM)                                   stream_dsd (DSD)
                       chunks of 512 frames                                   dsd_core -> dsd_pcm (PCM)
                       decode core: gw_decorr_pipe                            or native packing (32 bits / word)
                       (or gw_decorr_fusion_general3)                                |
                              +--------------------------+---------------------------+
                                                         v
                                        m5_play: packer -> audio_ring (8192 x 96 bit) -> mover
                                                         |  async_fifo  (main -> audio clock)
                                                         v
                                        audio_sink5: NCO or exact divider -> I2S, jack, virtual consumer
                                        dsd_sink (Edge): native DSD on the jack
```

Board-independent pieces live in `common/rtl/`; `m5_core.v` wires them together (transport, buffers, decoders, playback) and
is the same on all five boards; only its parameters differ. The diagram shows the SDRAM builds: the Tang Console keeps the same
rings in DDR3, and the MiSTer core and the `bram` builds keep 64 KB of block RAM per FIFO with 4 descriptor slots (section 6).

## 3.2 Two principles

**The decode core is a callable unit.** It was first verified against the C decoder one "call" at a time (up to 4096 bytes in,
up to 4096 samples out, all state carried by the caller). The streaming design keeps that contract: `stream_decoder` plays the
caller, keeps the state between calls, and refills the core's byte window from the FIFO.

**Everything is credit-controlled.** The FPGA never has to drop data it has no room for: the host may only send as many bytes
and descriptors as the FPGA has said it has room for (section 4.6). The decoder only starts a chunk when the output side has
room for all of it (section 9.3). Slowness anywhere makes a stage wait; nothing is lost.

## 3.3 What a board adds

Each board folder provides only: clocks (PLL / MMCM), the link (UART bridge, USB, or the Game Bub's host-bus FIFOs), the stream
buffer's memory (SDRAM chip clock and pins, the Tang's DDR3 through `ddr_phys_bridge.v`, or none), the audio output wiring, buttons and LEDs, and the `m5_core` parameters (`FAMILY`, `MAIN37`, `NS_LOG2`, `NATIVE`,
`DSD256`, `WVC`, `DUAL`, `LINK_USB`, `JACK_BITS`, `I2S_EXACT`, `RX_TIMEOUT`, `STATUS_PERIOD`). Rules (README.md): `common/` never
refers to a board folder; a board builds from `common/` plus its own folder; the Game Bub's differently-licensed code stays in
`gamebub/`.

# 4. The communication layer

Host and board exchange **frames** over a byte stream. The same frames are used on every link: from a PC, the ULX3S's 3 Mbaud UART, the
Edge board's 12 Mbaud UART and USB on the Game Bub and the Tang Console (the Game Bub's firmware copies the bytes to the FPGA's
receive FIFO unchanged); from a processor on the board, the Game Bub's ESP32-S3 writing frames into that FIFO, the Tang's BL616
over a 10 Mbit/s UART and Linux on the DE10-Nano through two rings in DDR3; and the Game Bub pack core's own pack reader. The
protocol does not depend on the link: a reliable link (a bus or a memory ring) simply never triggers the recovery rules.

This chapter first defines the frames, then walks through a **real session** (section 4.4), then explains each mechanism with
the parts of the session that show it.

## 4.1 Frame

```
[0]          0xA5      sync byte
[1]          type
[2:3]        seq       host -> board: the sequence number of this frame
                       board -> host: STATUS: the next sequence number the board expects; BLOCK_DONE: its own count
[4:5]        len       payload length, 0 .. 2048
[6 .. 5+len] payload
[6+len : +1] crc       CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no final XOR) over bytes [1 .. 5+len]
```

8 bytes of overhead per frame. There is no escaping: the receiver hunts for 0xA5, then trusts the length and the CRC. A frame
that fails its CRC is dropped whole and the receiver hunts again from the next byte.

## 4.2 Host to board

| Type | Name | Payload |
|---|---|---|
| 0x06 | RESET | 12 bytes: preload values for `consumed` (FIFO 1 bytes), `descs` (descriptors) and `consumed2` (FIFO 2 bytes). Clears every queue, the decoders, the config queue, the audio path and the counters, then loads the preloads. Its own `seq` becomes `expected_seq`. Accepted whatever `expected_seq` was. |
| 0x01 | CONFIG | 16 bytes, the format of a track (Appendix C): play mode, sample rate, bits, channels (words per frame), flags (float, int32-special, DSD, native DSD), DSD multiplier and decimation plan. |
| 0x04 | CONTROL | 5 bytes: command, u32 argument. 1 START (argument: prefill threshold in bytes), 2 PAUSE, 3 RESUME, 4 FLUSH (no-op), 5 END (end of stream), 6 SET_VOLUME (0..23, jack volume), 0x10 SET_RATE (transport tests only). |
| 0x02 | BLOCK | One block descriptor, up to 2048 bytes (chapter 5). |
| 0x03 | DATA | Compressed bytes of the main bitstream, in stream order; block k's bytes follow block k-1's with no gap. Frame boundaries mean nothing. |
| 0x07 | DATA2 | The same for the correction (`.wvc`) bitstreams, into FIFO 2. |
| 0x05 | PING | Empty. Answered with a STATUS. Does not use a sequence number. |
| 0x08 | DATA_REF | Builds with the microSD card reader only (`m5_core` REF = 1, `common/rtl/sd_ref.v`; capability bit 10; the Tang standalone player). 11 bytes: FIFO (1 or 2), first sector (LBA), bytes to skip in it, length. The FPGA copies those bytes of the card into that FIFO, as DATA / DATA2 frames would carry them. Sequenced like DATA; refused (`drop_ovf`) while its 128-entry queue is full. A stream uses DATA_REF or DATA / DATA2, not both. |
| 0x09 | SECTOR_READ | REF builds: 5 bytes: first sector, count (1..64). Answered with that many SECTOR frames. Not sequenced (like PING): the microcontroller's file system uses it between the stream's frames. |

## 4.3 Board to host

| Type | Name | Payload |
|---|---|---|
| 0x81 | STATUS | 96 bytes (80 without FIFO 2; 100 with the gamepads, capability bit 11), layout in Appendix A: `expected_seq`, a "dropped a frame" flag, cumulative byte and descriptor counters, FIFO fills, receive counters, CRCs, playback state (frames pushed and played, underruns, ring level), capabilities. Sent every 6.7 ms (section 4.9), and at once after a PING, a RESET or a dropped frame. |
| 0x82 | BLOCK_DONE | 32 bytes, one per block when its decode has finished (Appendix B): block index, result flags, the CRC the hardware computed, frames, and diagnostics (header CRC, mute position and value, first-chunk copy CRC). An 8-deep queue; not retransmitted. |
| 0x83 | SAMPLES | Decoded words, only in the VERIFY mode (CONFIG mode bit 1), a test mode in which output goes to the host instead of the audio path. |
| 0x84 | SECTOR | REF builds: 517 bytes: the sector (LBA), its 512 bytes, a status (0 good; otherwise the data is zero and the request's remaining sectors are not sent). One per sector of a SECTOR_READ. |

The uplink sends one whole frame at a time, STATUS first, then BLOCK_DONE, then SECTOR, then SAMPLES. A RESET never cuts an uplink frame in
half: one already started completes.

## 4.4 A session, step by step

The excerpts below are a real run, recorded with the host and the software board (`m5_emu`, chapter 11), which
runs the same receive rules as the RTL (`host/m2_fpga_model.h`). The host is the real `m5_host`; the file is
`testfiles/pcm/fstereo16.wv` (1 s, 16-bit stereo 44.1 kHz, 4 blocks). The link was a pseudo terminal paced by the host at
12 Mbaud; the software board played at real time, and the host was given an 8 KB credit window (`--fifo 8192`, normally 4 MB) so
that the credit mechanism shows within a few frames. Times are in milliseconds from the first frame. Lines starting `->` are
the board's verdict on the frame just received. Some STATUS fields are left out (`...`); Appendix A has them all. Section 4.13
says how to record a trace like this.

```
 host (m5_host)                                           board (m5_core)
   |  PING -------------------------------------------------> |   probe: is anyone there, at which rate?
   | <--------------------------------------------- STATUS    |   capabilities, idle
   |  RESET seq 0x1234 (preload counters) ------------------> |   empty everything
   | <------------------------------------ STATUS (= preload) |   the host's confirmation
   |  CONFIG  CONTROL START  BLOCK  DATA DATA DATA ... -----> |   up to the credit window
   | <------------------------------ STATUS (consumed grows) |   every 6.7 ms
   |  DATA DATA (as much as was freed) ---------------------> |
   | <----------------------------------------- BLOCK_DONE    |   one per block
   |  ...  CONTROL END -------------------------------------> |
   | <--------------------------- STATUS (ended, played all) |   done when all frames have played
```

**1. Probe.** The host does not know whether the board is, for example, an Edge board at 12 Mbaud or a ULX3S at 3 Mbaud, so it PINGs at
12 Mbaud and listens (then tries 3 Mbaud). The board answers at once:

```
    0.000 PC->FPGA PING       seq     0 len    0
                       -> answered with a STATUS (no sequence number used)
    0.000 FPGA->PC STATUS     seq     0 len   96  expected_seq 0, dropped 0, idle, consumed 0, descs 0, ... caps 1ff
    6.947 FPGA->PC STATUS     seq     0 len   96  expected_seq 0, ... state idle ...
```

The capability word (`caps 1ff`: DSD, native DSD, silence, frame window, buffer CRC, block diagnostics, chunk retry, DSD256,
correction files) tells the host what this bitstream can do; it decides from it what to send (section 4.11). The board
keeps sending STATUS every 6.7 ms whether or not anything happens: the host never has to ask.

**2. RESET and its confirmation.** The host now starts a stream:

```
   56.868 PC->FPGA RESET      seq  4660 len   12  preload consumed 65536, descs 64, consumed2 set
                       -> RESET accepted: expected_seq = 4660, counters preloaded, queues emptied
   56.868 FPGA->PC STATUS     seq  4660 len   96  expected_seq 4660, dropped 0, state idle, consumed 65536, descs 64, ...
```

The RESET's own sequence number (4660 = 0x1234) becomes the number the board expects next, so the stream's first real frame
will carry 4660 as well. The counters are not cleared to 0 but **preloaded** with values the host chose (65,536 bytes,
64 descriptors). The host treats the RESET as done only when a STATUS shows exactly its `expected_seq` and its preloads: a
STATUS sent before the RESET (an idle board shows 0) cannot be mistaken for the confirmation. Until it sees one, the host sends
the RESET again every retransmit timeout. (`m5_host --wrap` preloads values just below 2^32 and starts at sequence number
65,530, to test that both ends compare counters modulo 2^32 and 2^16.)

**3. The stream.** CONFIG, START and the first block follow at once:

```
   57.208 PC->FPGA CONFIG     seq  4660 len   16  rate 44100, 16 bits, 2 ch, flags 00, mode 01
                       -> accepted; expected_seq now 4661
   57.208 PC->FPGA CONTROL    seq  4661 len    5  START arg 0
                       -> accepted; expected_seq now 4662
   57.208 PC->FPGA BLOCK      seq  4662 len  520  index 0: 11025 frames, payload 13898 bytes, 512 frames/chunk, 5 terms,
                                                  WavPack CRC 2dc29d9b
                       -> accepted; expected_seq now 4663
   57.208 PC->FPGA DATA       seq  4663 len  164  164 compressed bytes
   57.208 PC->FPGA DATA       seq  4664 len  193  193 compressed bytes
   57.208 PC->FPGA DATA       seq  4665 len  497  497 compressed bytes
      ...
   62.340 PC->FPGA DATA       seq  4700 len   42  42 compressed bytes
```

- **CONFIG** says how to play what follows (Appendix C). **START** lets playback begin once enough is buffered (argument: a
  prefill threshold in bytes; the board also waits for 4096 audio frames in its ring, section 9.3).
- The **BLOCK** descriptor (520 bytes: a 120-byte header plus 5 terms x 80 bytes) is everything the decoder needs to decode
  block 0 except the bitstream itself: its frame count, its payload length, the chunk size, the WavPack CRC it must match, the
  entropy and decorrelation start state (chapter 5).
- **DATA** frames carry the block's 13,898 compressed bytes. Their sizes are random (1 to 512 bytes): the checking generator
  does this on purpose, so every test exercises the receiver with arbitrary frame boundaries; the device's builder uses fixed
  sizes. Every frame carries the next sequence number.

**4. Credit.** After DATA 4700 the host has sent 7,839 bytes and stops:

```
   63.775 FPGA->PC STATUS     seq  4701 len   96  expected_seq 4701, ..., consumed 65944, descs 65, fifo 7431, ok 42, ...
   64.113 PC->FPGA DATA       seq  4701 len  415  415 compressed bytes
   64.113 PC->FPGA DATA       seq  4702 len  239  239 compressed bytes
   70.663 FPGA->PC STATUS     seq  4703 len   96  expected_seq 4703, ..., consumed 66357, descs 65, fifo 7672, ok 44, ...
   71.056 PC->FPGA DATA       seq  4703 len  314  314 compressed bytes
   71.056 PC->FPGA DATA       seq  4704 len  102  102 compressed bytes
```

The STATUS says the decoder has taken 65,944 - 65,536 = 408 bytes, so 7,431 are still buffered. With an 8,192-byte window the
host may have at most 8,192 bytes outstanding: it sends DATA 4701 (7,839 + 415 - 408 = 7,846) and 4702 (8,085), but not the
314 bytes of 4703 (8,399 would exceed 8,192). It waits for the next STATUS, which shows 413 more bytes taken, and sends two
more. This is the whole flow control: the host compares what it has sent with what the board says it has consumed. The
STATUS also acknowledges: `expected_seq 4703` means every frame up to 4702 arrived. `descs 65` (64 + 1) says the decoder has
taken the first descriptor from its queue. With the normal 4 MB window the host fills the board's buffer as fast as the link
allows and then runs at the rate the music needs.

**5. Blocks done.** When the decoder finishes a block it reports it:

```
   67.276 FPGA->PC BLOCK_DONE seq     0 len   32  index 0: flags 00, output CRC 2dc29d9b, 11025 frames
```

Flags 00 means the block decoded cleanly and its CRC matched the descriptor's; the host checks the CRC and frame count against
its own expectation too. (The software board reports a block done when its payload has been taken; the real decoder a little
later, when its last chunk has been decoded.) BLOCK_DONE frames have their own sequence count (0, 1, 2, ...), restarting at
each RESET, so the host can tell if one was lost.

**6. The end.** After the last block's DATA the host sends END, and watches the STATUS playback fields:

```
  849.873 PC->FPGA CONTROL    seq  4880 len    5  END arg 0
 1150.458 FPGA->PC STATUS     seq  4881 len   96  expected_seq 4881, ended, ..., pushed 44100, played 38283, flags ab
 1287.527 FPGA->PC STATUS     seq  4881 len   96  expected_seq 4881, ended, ..., pushed 44100, played 44100, flags bb
```

`pushed` is the audio frames the decoder has put into the playback ring, `played` the frames the output has actually taken
(the consumer, section 9.5). The play flags (Appendix A) go from 0B (play mode, CONFIG accepted, playing) to AB (stream ended,
total known) to BB (consumer done: everything played). The host's verdict:

```
M5 PASS .../fstereo16.wv  1.26 s  44100 frames (1.00 s of audio)  4 blocks  min ring level 4096
  link: rewinds 0, FPGA frames ok=222 bad=0 seq_drop=0, flags=10, final seq 1311
```

PASS means: the consumer's frame count and its CRC over every played sample equal the C reference decoder's, every BLOCK_DONE
matched, no underruns, and the buffer CRC (the bytes as they left the board's buffer memory) equals the CRC of the bytes sent.

## 4.5 Receive rules (board)

`stream_frame_rx.v`, modelled byte for byte by `host/m2_fpga_model.h`:

- Hunt for 0xA5; read type, seq, len. A length above 2048 is a bad frame.
- DATA, DATA2 and BLOCK payloads are written **provisionally** into their FIFO or descriptor slot while the frame arrives, if
  the sequence number is the expected one and there is room for the whole payload. At the CRC they are **committed** or
  **dropped**. A frame is taken whole or not at all, with no staging memory.
- The verdict at the end of a frame, in this order:
  1. bad CRC: dropped, `frames_bad` +1;
  2. PING: answered with a STATUS (`frames_ok` +1, `expected_seq` unchanged);
  3. RESET: accepted whatever `expected_seq` was (section 4.8);
  4. wrong sequence number: dropped, `drop_seq` +1;
  5. DATA / DATA2 / BLOCK without room: dropped, `drop_ovf` +1;
  6. otherwise accepted: `frames_ok` +1, `expected_seq` +1; CONFIG and CONTROL act now.
- Every drop sets the STATUS "dropped" flag and asks for a STATUS at once.
- A frame whose bytes stop arriving for `RX_TIMEOUT` is abandoned and counted bad. The timeout suits each link: 6.7 ms on the
  UART links (ULX3S, Edge, the Tang's BL616 UART) and the MiSTer's DDR3 rings; 0.5 s on the Game Bub firmware player and 1 s on
  the Tang's USB link, where the sender pauses between USB transfers; none in the Game Bub pack core, whose frame gate passes only
  whole frames while a frame's bytes may wait for a slow card read.
- Bytes received after a bad frame are not replayed: the host's go-back-N resends them anyway.

## 4.6 Credits

The host may have at most **`fifo_cap` bytes of DATA** beyond the latest `consumed` it has seen (4,000,000 by default: the
4 MB ring in SDRAM or DDR3 plus the front buffer, sections 6.1 and 6.4), the same for **DATA2** against `consumed2`, and at most **`desc_max`
descriptors** beyond `descs` (by default 32, the descriptor queue's slots; section 6.2 gives each board's). The counters are cumulative and wrap modulo 2^32; both sides
compare them modularly, so a lost STATUS costs nothing: the next one carries the same information, updated.

Credits are why a `drop_ovf` should never happen: the host's window must not be larger than the board's buffer (`m5_host --bram`
selects 65,536 bytes and 4 slots for a block-RAM build, section 6.5; the MiSTer program sets that window itself, and the
Tang firmware's defaults match its DDR3 buffers). The descriptor credit is often the tighter one: the host can only
send the DATA of blocks whose descriptors are queued, so the look-ahead is 32 blocks on most boards (many seconds of PCM, about half a second
of DSD256 high mode). See section 6.2.

## 4.7 Lost frames: go-back-N

The host keeps every frame it has sent but not yet seen acknowledged (`expected_seq` in a STATUS beyond it). Two rules resend:

- **Fast path:** a STATUS with the dropped flag whose `expected_seq` is behind the host's send pointer moves the send pointer
  back to `expected_seq`, once per `expected_seq` value.
- **Timeout:** if frames are outstanding and `expected_seq` has not moved for the retransmit timeout (`--rto-ms`: 40 ms on the
  UART, 500 ms with capability bit 9, the USB link) the host goes back to the oldest unacknowledged frame.

A resend never truncates the frame currently on the wire. The 16-bit `expected_seq` is unwrapped against the last acknowledged
frame, so streams of any length work (section 16.11).

Here is the same session with one downlink frame damaged (`m5_emu --corrupt 12` flips one bit in the 13th frame's payload):

```
   57.782 PC->FPGA DATA       seq  4669 len  233  233 compressed bytes
                       -> accepted; expected_seq now 4670
   57.782 PC->FPGA DATA       seq  4670 len  172  (CRC does not match: damaged on the line)
                       -> rejected: bad CRC (frames_bad 1); a STATUS with the dropped flag follows
   57.782 PC->FPGA DATA       seq  4671 len    2  2 compressed bytes
                       -> dropped: seq 4671 is not the expected 4670 (drop_seq 1)
   57.782 PC->FPGA DATA       seq  4672 len  198  198 compressed bytes
                       -> dropped: seq 4672 is not the expected 4670 (drop_seq 2)
   57.782 PC->FPGA DATA       seq  4673 len   75  75 compressed bytes
                       -> dropped: seq 4673 is not the expected 4670 (drop_seq 3)
   57.782 FPGA->PC STATUS     seq  4670 len   96  expected_seq 4670, dropped 1, ..., ok 11, bad 1, drop_seq 3, ...
   58.229 PC->FPGA DATA       seq  4670 len  172  172 compressed bytes
                       -> accepted; expected_seq now 4671
   58.229 PC->FPGA DATA       seq  4671 len    2  2 compressed bytes
                       -> accepted; expected_seq now 4672
```

Frame 4670 fails its CRC. The board still expects 4670, so the three frames already on their way behind it are dropped for
their sequence numbers (nothing out of order is ever stored). The STATUS with the dropped flag and `expected_seq 4670` sends
the host back to 4670, and the stream continues as if nothing had happened. The host's summary line reads
`rewinds 1, FPGA frames ok=222 bad=1 seq_drop=3`, and the run still PASSes. On the boards' links this is rare (zero errors in
the 12 Mbaud soak tests; section 14), but the mechanism is what makes a damaged byte harmless.

If a STATUS is lost as well, the timeout rule does the same job later. If the RESET itself is lost, the host resends it until
the confirmation arrives (section 4.4, step 2).

## 4.8 RESET

RESET is both "start a new stream" and "stop now". It clears the receive state, both FIFOs (stage, SDRAM ring, front), the
descriptor queue, the decoders, the config queue, the audio ring, the clock-crossing FIFO and the consumer, and preloads the
counters. Old audio stops within about a frame and the jack ramps down and up without a click (section 10.2). The board accepts
a RESET with any sequence number; the host uses the next stream's first number, so the stream follows it directly.

The host discards uplink frames received before the RESET's confirmation (STATUS and BLOCK_DONE of the previous stream).

## 4.9 STATUS and BLOCK_DONE in practice

- **Cadence:** a STATUS about every 6.7 ms on every board. `STATUS_PERIOD` is in main clocks: 250,000 at 37.5 MHz (the ULX3S,
  the Edge's 37.5 MHz builds, the Tang Console), doubled to 500,000 at 75 MHz (the Edge's 75 MHz build and both Game Bub cores),
  and 250,000 at the MiSTer core's 36.875 MHz (6.8 ms). An extra STATUS follows every PING, RESET and dropped
  frame; requests while one is pending are merged. All fields are sampled when the frame starts, so a STATUS is self-consistent.
- **What the host takes from STATUS:** acknowledgement (`expected_seq`), credits (`consumed`, `descs`, `consumed2`), recovery
  (dropped flag), playback progress (`played`, `pushed`, underruns, play flags), the end (play flag "consumer done"), the
  decoder load (`work_clks`, `max_chunk_clks`) and, at the end of a file, the integrity checks (buffer CRCs, decoder output CRC
  over the segment, consumer CRC). `--position` and the gapless "now playing" messages come from `played`.
- **BLOCK_DONE** carries per-block results: the flags (Appendix B) say ok, CRC mismatch, muted, bad descriptor, hang, silence,
  retried chunk, lossless with `.wvc`. The diagnostics let the host locate a fault: a wrong header CRC means the descriptor was
  damaged on its way into the decoder, a wrong copy CRC that the compressed bytes were damaged between the buffer and the core,
  both right and still muted means the decoder itself (section 16.20 is an example).

## 4.10 Gapless at the protocol level

Two tracks of the same format (sample rate, bits, channels, DSD mode) in one folder play as one stream, with no RESET and no
second START: the next track starts with its own CONFIG right after the previous track's last DATA. A two-file run
(`fstereo16.wv`, then `fstereo16-hh.wv`, a 16-term "very high" file; DATA and STATUS lines left out):

```
   60.386 PC->FPGA RESET      seq  4660 len   12  preload consumed 65536, descs 64, consumed2 set
   63.630 PC->FPGA CONFIG     seq  4660 len   16  rate 44100, 16 bits, 2 ch, flags 00, mode 01
   63.630 PC->FPGA CONTROL    seq  4661 len    5  START arg 0
   63.630 PC->FPGA BLOCK      seq  4662 len  520  index 0: 11025 frames, payload 13898 bytes, ... 5 terms ...
      ...  (blocks 11025, 22050, 33075 of the first file)
  110.764 FPGA->PC BLOCK_DONE seq     3 len   32  index 33075: flags 00, output CRC 7a35d357, 11025 frames
  111.036 PC->FPGA CONFIG     seq  4880 len   16  rate 44100, 16 bits, 2 ch, flags 00, mode 01
  111.036 PC->FPGA BLOCK      seq  4881 len 1400  index 0: 22050 frames, payload 27138 bytes, ... 16 terms ...
  135.489 FPGA->PC BLOCK_DONE seq     4 len   32  index 0: flags 00, output CRC 9bf83841, 22050 frames
  135.998 PC->FPGA BLOCK      seq  4991 len 1400  index 22050: 22050 frames, payload 27128 bytes, ... 16 terms ...
  159.889 PC->FPGA CONTROL    seq  5091 len    5  END arg 0
```

The second CONFIG arrives while the first track may still have seconds of audio buffered. The board does not apply it on
arrival: it tags it with the number of blocks received before it and applies it when the decoder has finished exactly that many
(section 10.1). A track of a different format starts a new stream with a RESET (a short break). The second file's descriptors
are 1,400 bytes: 120 + 16 x 80.

## 4.11 Capabilities and compatibility

The STATUS capability word (Appendix A) lists the optional features of the bitstream. The host reads it from the first STATUS
and adapts: no native DSD CONFIG without bit 1 (an older bitstream would take it for 32-bit PCM and play full-scale noise);
missing blocks skipped instead of played as silence without bit 2; `--start-s` / `--length-s` refused without bit 3; the buffer
CRC check skipped without bit 4; no chunks above 512 frames without bit 6; DSD256 skipped without bit 7; `.wvc` files played
lossy without bit 8; a 500 ms retransmit timeout with bit 9; DATA_REF and SECTOR_READ only with bit 10 (the microSD card
reader); the gamepad word only with bit 11. Older hosts ignore STATUS bytes they do not know (STATUS grew from
72 to 76, 80, 96 and 100 bytes, BLOCK_DONE from 16 to 32), and new features never change the meaning of an existing field.

## 4.12 Link capacity

| Link | Payload rate | Enough for |
|---|---|---|
| ULX3S UART, 3 Mbaud | about 0.29 MB/s | PCM up to 96 kHz / 24-bit lossless; DSD64 marginal |
| Edge UART, 12 Mbaud | about 1.13 MB/s (97 % of the line in the soak test) | everything except dense 192 kHz / 24-bit (worst_192k_24 needs 100.4 %) and most DSD256 (1.15-1.55 MB/s) |
| Game Bub firmware player, USB mode | about 0.79 MB/s | PCM up to about 96 kHz / 24-bit, DSD64; DSD128 borderline |
| Game Bub firmware player, SD card mode | card several MB/s; MCU-FPGA bus 5 MB/s | everything tested, DSD256 included |
| Game Bub pack core | the pack read through the stock firmware's FileRead, up to 10 MB/s | everything tested, DSD256 included |
| Tang Console, PC-streamed (USB full speed in the FPGA) | about 0.88 MB/s | every PCM file tested and DSD128 (the densest DSD128 files with `m5_host --device`) |
| Tang Console, standalone | the FPGA reads the card itself (SPI, about 1 MB/s); the BL616's 10 Mbit/s UART carries only control frames | everything up to DSD128 high mode (about 0.79 MB/s) |
| DE10-Nano (MiSTer) | Linux reads the card; frames through rings in DDR3 | everything tested up to DSD128 (the core has no DSD256) |
| ULX3S US2, USB full speed in the FPGA (link test only) | measured 954 kB/s to the board, 1,107 kB/s back; about 0.92 MB/s of stream after framing (estimate) | PCM up to 96 kHz / 24-bit with room, DSD64, DSD128; not dense 192 kHz / 24-bit or most DSD256 |

Frame overhead is 8 bytes per frame (1.6 % at 512-byte DATA frames).

**ULX3S over US2 (tested, not in the player).** The ULX3S's second USB port goes straight to the FPGA, so the FPGA can
be a USB full-speed serial device itself and bypass the FT231X's 3 Mbaud. The link test (`ulx3s/us2_test/`):

- ulixxe's `usb_cdc` core (MIT) with its own soft PHY, 64-byte bulk packets at 48 MHz (a third PLL);
- a board-side checker, generator and echo;
- `us2_soak` on the PC.

On a Windows PC it enumerated with the built-in driver and moved 75 MB with no wrong byte: 954 kB/s PC -> board (78 %
of the 1,216 kB/s bulk ceiling, 3.3x the FT231X link), 1,107 kB/s back, 547 kB/s each way at once. In simulation the core takes
back-to-back packets without a NAK, so the PC's write path is the likely limit on the downlink. Size: 3.5k LUT4, 1.7k FF.
Putting the player on it (the core in place of the UART in `ulx3s/m5_top.v`, behind a build option) is not planned.

## 4.13 Recording a trace

```
host/build_host.sh                                              (Linux; builds m5_host and m5_emu in the repository root)
./m5_emu --speed 1 --rate 60000 --trace t.txt FILE.wv &         (prints the pty path, e.g. /dev/pts/3)
./m5_host /dev/pts/3 FILE.wv --baud 12 --fifo 8192              (the same files and DSD options as m5_emu)
./m5_emu ... --corrupt 12                                        (damage the 13th downlink frame)
```

`--speed` is the playback speed against real time (default 20, for quick tests), `--rate` the software decoder's consumption in
bytes per second (default 3 MB/s). The trace parses the downlink with an independent parser (`m2_rxp_step`) and logs the
receiver model's verdict on every frame; uplink frames are logged as they start to go out. The software board is a model: its
decoder takes bytes at a fixed rate and reports a block done when the block's bytes are taken, not after decoding.

# 5. Block descriptors

A BLOCK frame carries one descriptor; the descriptor queue holds it in a 2048-byte slot until the decoder takes it. There are
three kinds, told apart by length and a marker byte: PCM (120 bytes or more), silence (24 bytes, marker 0x51) and DSD (24 or
32 bytes, marker 0xD5). `stream_decoder` takes PCM and silence descriptors on PCM tracks, `stream_dsd` DSD and silence
descriptors on DSD tracks; anything else is a bad descriptor (BLOCK_DONE flag 0x08, no output).

## 5.1 PCM descriptor

| Offset | Field |
|---|---|
| 0..3 | block_index u32 (the WavPack block index: the file's first frame of this block) |
| 4..7 | total_frames u32 (frames in the block) |
| 8..11 | expected_crc u32 (the block header's CRC; with `.wvc`, the correction block's) |
| 12..15 | payload_bytes u32 (main bitstream bytes, carried in the DATA frames that follow) |
| 16..17 | chunk_frames u16 (frames per decode call: 512 by default, up to 2048) |
| 18..20, 21..23 | skip_frames, keep_frames (24-bit): the frame window (5.3); both 0 = the whole block |
| 24..119 | the decode core's request header: flags, start bit offset and shift-register value, medians, zeros accumulator, hybrid fields, `num_terms` (byte 88), int32 / float / shift fields (byte 91 bit 6: a correction extension follows; bit 5: per-value int32 mode), mute limit (92..95), clamp bounds (96..111), ... |
| 120.. | `num_terms` x 80 bytes of stage configuration: term, delta, weight A / B, sample history A[8] and B[8] |
| 120 + 80 x terms | optional 32-byte correction extension (5.4) |

The largest PCM descriptor is 120 + 16 x 80 + 32 = 1,432 bytes. `num_terms` may be 0 (a block of digital silence has no terms;
section 16.20).

**Chunks.** The decode core decodes at most 4096 compressed bytes and 4096 output words per call, so `stream_decoder` runs a
block in chunks of `chunk_frames` frames. 512 frames keeps every chunk of every encoder-produced file within the window
(WavPack keeps its main bitstream near 24 bits per sample; the worst test file peaks at 3,122 bytes, 76 %). The decoder finds
each chunk's consumed byte count itself; the host only gives the block's start state. A chunk that overruns a 4096-byte window
cut short is decoded again with half the frames (**chunk retry**, capability bit 6, BLOCK_DONE flag 0x40), so a host may ask for
larger chunks (`--chunk N`, up to 2048; 1024 for false stereo).

## 5.2 Silence descriptor

24 bytes, no DATA: `[0:3]` index (reported back), `[4:7]` N, `[12:15]` 0, `[20]` 0x51, `[21]` bit 0 mono, the rest 0. It plays
N frames of zero samples (PCM) or N DSD bytes per channel of the idle pattern 0x69 (DSD, native or decimated) in its place in
the stream. The host uses it for **missing blocks** (a jump in the block index of a damaged file), as `wvunpack` does
(capability bit 2; BLOCK_DONE flag 0x20). It counts as a block for gapless tags.

## 5.3 Frame window

PCM bytes 18..20 / 21..23 (and DSD bytes 24..31 of a 32-byte DSD descriptor, in DSD bytes per channel) say "skip K frames, then
output M" (M = 0: to the end). The block is still decoded in full, so its CRC check covers it all; only the window is output.
`m5_host --start-s S --length-s L` (and the Game Bub's resume) use it to start and stop inside blocks, sample-accurately;
blocks outside the window are not sent. Capability bit 3.

## 5.4 Correction extension (`.wvc`)

With byte 91 bit 6 set, 32 bytes follow the term data: `+0` flags (bit 0 CROSS_DECORR, bit 1 HYBRID_SHAPE, bit 2 NEW_SHAPING),
`+4` the block's correction bytes (sent as DATA2), `+8` / `+12` shaping error per channel, `+16` / `+20` shaping accumulator,
`+24` / `+28` shaping delta. The other fields take their lossless values: the expected CRC is the `.wvc` block's, the mute limit
`(1 << MAG) + 2`, the clip limits the full range. The decoder then takes main bytes from FIFO 1 and correction bytes from FIFO 2,
two windows side by side, each with the same 4096-byte limit and retry rule. BLOCK_DONE flag 0x80 confirms a lossless block. The
host pairs blocks by index, sample count and flags and an intact block checksum; a block without a usable `.wvc` block is sent
lossy and reported.

## 5.5 DSD descriptor

24 bytes (32 with a window): `[0:3]` block index, `[4:7]` DSD bytes per channel, `[8:11]` header CRC, `[12:15]` payload bytes,
`[20]` 0xD5, `[21]` bit 0 mono-coded, `[22]` mode (0 raw, 1 fast, 3 high), `[23]` multiplier log2 (2 DSD64 .. 4 DSD256); `[24:27]`
skip, `[28:31]` keep. The DATA bytes are the block's ID_DSD_BLOCK payload, unchanged. BLOCK_DONE: flags 0 ok, 0x01 CRC mismatch
(final frame muted), 0x04 undecodable (muted from the error on), 0x08 bad descriptor; frames = DSD bytes per channel.

# 6. Compressed-data buffering

## 6.1 The byte FIFOs

```
frame receiver --(provisional write, commit / drop)--> STAGE   block RAM 8 KB
   --> mover (16-bit SDRAM word per transaction when it can) --> RING   SDRAM 4 MB
   --> mover --> FRONT   block RAM 16 KB
   --(peek + advance)--> stream_decoder / stream_dsd
```

`stream_byte_fifo_sd.v` (built on `sdram_byte_port.v` and `sdram_ctrl.v`) has the same write / peek / advance interface as the
on-chip `stream_byte_fifo3.v` (the `bram` builds and the MiSTer core: 64 KB, no external memory). FIFO 2 (DATA2, `.wvc` bytes) is
a second instance on the controller's other port, its ring in a second 4 MB region of the SDRAM (`BASE_W`). On the Tang Console
the same two rings live in DDR3: `common/rtl/ddr_phys_bridge.v` gives them the SDRAM controller's two 16-bit channels on top of
Gowin's DDR3 controller.

- `free` (to the receiver) is the stage's free space; the host's window must not exceed ring + front.
- `fill` (to the decoder) is the front's fill: the decoder waits only for its window.
- `fill_all` = stage + ring + front feeds the START prefill threshold and STATUS `fifo_fill` (the host prints the peak).
- The read side keeps the **buffer CRC** (STATUS 76..79, and 92..95 for FIFO 2): a CRC-32 of every byte as it leaves the buffer
  memory. At the end of a file it must equal the CRC of the bytes sent. A mismatch means the memory returned wrong bytes; a
  match with a bad block clears the memory and points at the decoder (capability bit 4).
- Throughput: 5.1 MB/s writing alone, 4.9 MB/s reading alone, 2.66 + 2.47 MB/s together (37.5 MHz), well above any link. It moves
  a 16-bit word per transaction whenever it can: one byte per transaction is too slow for DSD128 at 12 Mbaud.
- A RESET resets every pointer. A transaction already sent to the external memory (the SDRAM, or the Tang's DDR3 through
  `ddr_phys_bridge.v`) completes and its result is discarded; the DDR3 bridge's handshake is never reset, so the next transaction
  waits for the DDR3 side to answer the last one, and its read caches are cleared. The block-RAM FIFO (`stream_byte_fifo3.v`, the
  `bram` builds and the MiSTer core) has nothing in flight: a RESET simply empties it.

## 6.2 Descriptor queue

`stream_desc_q.v`: `2^NS_LOG2` slots of 2048 bytes. The ULX3S, the Edge, the Game Bub firmware
player and the Tang Console use `NS_LOG2 = 5` (32 slots, 64 KB of block RAM); the Game Bub pack core uses 4 (16 slots: its
240 x 160 screen needs the block RAM); the MiSTer core and the `bram` builds use 2 (4 slots).

**The look-ahead limit.** The host only sends the DATA of blocks whose descriptors are queued, so the buffered audio is at most
32 blocks: for `luckynight` (a test file, section 1.5; half-second blocks) a peak of 1.85 MB, about 17 s; for DSD256 high mode (15.6 ms blocks) about
0.5 s, however large the ring. The queue releases a descriptor when the decoder starts the block, so `descs` runs ahead of
decoding; anything that must wait for decoding (the config queue) counts BLOCK_DONE instead (section 16.12). A deeper buffer for
short-block files would pack descriptors into a byte ring.

## 6.3 SDRAM

- **Chip clock:** a PLL / MMCM output with a measured phase, through an output DDR register (`ODDRX1F` on the ECP5, `ODDR` on
  the Artix-7), so the phase is deterministic. ULX3S at 37.5 MHz: phase 10.83 ns (`SD_CPHASE_ADD = 6`, `SD_FPHASE = 4`), the
  centre of a 16 ns passing window (section 16.2). Edge: measured with the sweep bitstream (`sdram_sweep_top.v`), 292.5 degrees at
  75 MHz. Game Bub: **calibrated at every power-up** (`gbwv_sdcal.v`: 32 phase points over one period, a write / read test at
  each, the centre of the longest passing run; the result is shown on the tool's screen).
- **Read capture:** `CAS_WAIT_TOTAL = 2` at 37.5 MHz, 3 at 75 MHz (section 16.1).
- **Refresh** is scheduled and forced, never starved by continuous traffic (section 16.15).
- Geometry is deliberately conservative (16 MB addressed) and fits every board's 32 MB part. Builds without SDRAM park its pins.
- On the Edge board the 7-segment display's segment lines are SDRAM address lines; its digit enables are held off (`SEG_AN_OFF`).

## 6.4 DDR3 (Tang Console)

The Tang Console has no SDRAM; its two 4 MB rings live in the board's DDR3 instead, with the same FIFO logic
(`stream_byte_fifo_sd.v`) as the SDRAM boards.

- **Controller:** Gowin's DDR3 Memory Interface IP, configured as in Sipeed's example for this board: both 16-bit chips
  (32-bit bus, 1 GB), 400 MHz memory clock (800 MT/s), ratio 1:4, 100 MHz user clock, one 256-bit burst per command, the
  controller refreshing by itself. Gowin's generated files may not be redistributed, so each user generates them once from the
  configuration in `tang/ddr3_test/ip/` (`tang/ddr3_test/README.md`, which also has a 1 GB self-test).
- **Bridge (`common/rtl/ddr_phys_bridge.v`):** gives the FIFOs the SDRAM controller's two 16-bit channels and their port contract
  (section 16.19), so nothing above it changes. A round-robin arbiter takes one transaction at a time across a two-phase
  handshake into the DDR3 user clock. A read that misses fetches the whole 32-byte burst into a one-line cache per channel
  (later reads of that line take 2 clocks); a write goes out as one word under the burst's byte mask and also updates any
  cached line it falls in. Transactions are strictly one at a time and the controller keeps its commands in order, so a read
  always sees every earlier write.
- **Throughput:** about 5.7 MB/s out while 3.6 MB/s come in (`common/sim/ddr_bridge_thr_tb.v`), far above the 0.88 MB/s USB
  link or the 1 MB/s card reader.
- **Start-up and RESET:** until the controller has calibrated, requests wait. A RESET (section 6.1) clears the caches and the
  arbiter; the handshake itself is never reset, so the next transaction waits for the DDR3 side to answer the last one.
- **Tests:** `common/sim/ddr_bridge_rand_tb.v` (both FIFOs through the bridge to a model of the IP's user interface with random
  stalls and read latency, random frames, aborts, clears and resets, with and without the cache) and
  `edge_a7/sim_edge_tests.py --ddr` (full playback cases through the bridge in place of the SDRAM).

## 6.5 Block RAM (MiSTer core, `bram` builds)

The MiSTer core and the `bram` builds of the ULX3S and Edge keep the compressed bytes on chip in `stream_byte_fifo3.v`:
64 KB per FIFO (`FIFO_AW = 16`) and 4 descriptor slots (`NS_LOG2 = 2`).

- **One memory, no stages:** frames are written provisionally and committed or dropped whole, as in the stage of the external
  memory FIFOs, and the decoder peeks its window and advances by what it consumed. There is no separate stage, ring and front.
- **Nothing in flight:** every access is a block RAM read or write, so a RESET simply empties the FIFO.
- **Host window:** the host must match the smaller buffer: `m5_host --bram` (64 KB credit window, 4 slots) for the ULX3S and Edge
  builds; the MiSTer program sets the same window itself. A host that assumes 4 MB sends frames the FIFO has no room for, which
  it drops, and the run crawls through retransmissions.
- **Why it is enough on MiSTer:** 64 KB is a fraction of a second of audio, too little to ride out a stalled PC on a serial
  link. On the MiSTer, Linux reads the card on the same board and keeps the window full through the DDR3 rings between Linux and
  the core (`mister/rtl/ddr_link.v`); every test file played without underruns, 192 kHz / 24-bit and DSD128 included.

# 7. PCM decoder

## 7.1 The decode core

Two versions with the same ports; `stream_decoder.v` selects one at build time:
- **the term pipeline**, `gw_decorr_pipe.v`: the default, used by every board except the ULX3S;
- **the older fusion core**, `gw_decorr_fusion_general3.v`: selected with the define `OLD_DECORR`. The ULX3S builds (the player and the M4 verification build) and their simulations set it, because the ECP5-85F has no room for the 16 stages. The other boards can select it too, for comparison (`def:OLD_DECORR` in `build_oss_a7.py`, `--define OLD_DECORR` in `gamebub/build_player.sh`).

Both decode one call (a chunk of a block):
1. take a byte window and the start state;
2. run the entropy decoder (`gw_decoder_common` with `gw_bitreader`) over the call's frames;
3. decorrelate (every term);
4. post-process.

They produce the same output word for word. They differ only in the order of the work.

**Why the order may change.** Term t's output for frame k depends only on its own state (weights, up to 8 frames of history) and on term t-1's output for frame k. So "all frames through term 1, then all through term 2" and "frame 1 through all terms, then frame 2" are the same computation in a different order. The cross-channel terms (-1 / -2 / -3) need both channels of the same frame, which a frame-by-frame order has. This was checked before the pipeline was built: a frame-major copy of the C model gave identical output on 796 of 796 files.

### 7.1.1 The term pipeline (`gw_decorr_pipe`)

```
entropy decoder --(its output memory, read while decoding)--> feeder --> stage 0 --> ... --> stage 15
   --> post-processing (gw_postproc_stream) --> output memory, read by stream_decoder
```

- **The entropy decoder runs as before.** Its output memory gets a second read port (`RD_STREAM`), so the feeder can take frame k as soon as both of its corrections (hybrid lossless) have been written. Each value's correction is written with or after the value itself.
- **16 universal stages** (`decorr_stage.v`), one term each.
  - Any term can be in any position. Stages beyond `num_terms` pass frames through unchanged.
  - Every stage handles one frame (a stereo pair, or one mono value) per **slot of 4 clocks**, all in lockstep on a shared slot phase.
  - A stage latches its input at phase 0, and its outputs are ready by phase 3.
  - So decorrelation costs about 4 clocks per frame in parallel with entropy decoding, however many terms there are, plus about 70 clocks per chunk to drain.
- **One multiplier per stage**, shared over the slot:

  | Term | ph 0 | ph 1 | ph 2 | ph 3 |
  |---|---|---|---|---|
  | generic (1..8, and others) | p = wA x hA[m] | A; p = wB x hB[m] | B | |
  | 17 / 18 | predict | p = wA x predA | A; p = wB x predB | B |
  | -3 | p = wA x hA0 | A; p = wB x hB0 | B, swap | |
  | -1 (-2 mirrored) | p = wA x hA0 | A; p = wB x dA | dB part; p = wB x A | B, dB |

  The arithmetic is the older cores' to the bit:
  - 16-bit weights;
  - exact 16 x 34-bit products, rounded (p + 512) >>> 10, results kept to 32 bits;
  - the 17 / 18 predictions 34 bits wide;
  - clipped weights (+-1024) for the negative terms.

  CROSS_DECORR's extra product is floor(w x d / 1024) plus the carry of the products' low 10 bits. That is identical to the older cores' (pB + pD + 512) >>> 10 - (pB + 512) >>> 10 modulo 2^32, and needs no second rounding.
- **Stage state.** Each stage has a 16-entry distributed RAM per channel:
  - entries 0..7 are the committed history (the older core's configuration fields 4..11 / 12..19);
  - entries 8..15 are the working circular buffer;
  - the 17 / 18 and negative terms keep s0 / s1 in registers.

  `cfg_wr_*` writes the committed state as before. Each call copies it into the working state (8 clocks, during the entropy decoder's start). After a good chunk, `stream_decoder` pulses `stage_commit` and every stage writes its working state back in parallel (8 clocks). This replaces the older core's read-back loop, up to 864 clocks per chunk with 16 terms. A chunk that is decoded again (window retry) is not committed, so it starts from the same state.
- **Post-processing as a pipeline step** (`gw_postproc_stream.v`): `gw_postproc`'s steps, one clock each. Its loops close within the slot: the shaping error is read at step 2 and written at step 5; the CRC at steps 6 / 8.
  - **After a mute:** nothing more is written or counted into the CRC (the chunk is zeroed anyway). The shaping state reported is a snapshot after the muted frame, where `gw_postproc` stopped.
  - **Results** (CRC, mute, shaping state) are published only when a call ends without an entropy error. After an aborted call they keep their old values, exactly as the older core's did: `stream_decoder` reads `muted` even after an error.
  - **False stereo** writes each value to both words of its pair directly.
  - **`PP_STREAM = 0`** (define `PIPE_PPB`) keeps `gw_postproc` after the pipeline, for comparison.
- **Error and empty calls** behave as in the older core: an entropy error ends the call at once, and `sample_count` 0 does nothing.
- **Resources:**
  - Game Bub firmware player, Vivado (the whole design): 42.4k of 63.4k LUTs, 117.5 of 135 block RAM tiles, 49 DSPs, timing met at 75 MHz (WNS +0.272 ns). Against the older core: about 10k more LUTs, 13 fewer block RAM tiles, 2 fewer DSPs.
  - The 16 stages are most of the extra logic. The block RAM saving comes from the shared sample buffer, `final_stage_buf` and `corr_mem`, which are gone.
  - Yosys `synth_ecp5` puts one stage at about 3.3k LUT4: too much for the ULX3S, which already uses 55k of 83.6k.

### 7.1.2 The older fusion core (`gw_decorr_fusion_general3`, `OLD_DECORR`)

It runs each decorrelation term over the whole chunk in turn (term-major order).
- **One sample buffer:** all terms share one block-RAM port (`bram_sample_port`, 4096 x 32 bit), addressed in place. A small arbiter (`decorr_mem_arbiter`) routes whichever of the nine cores is active, so no copy between stages is needed.
- **Seed and read-out:** the entropy decoder's output is copied into the buffer once, and the last term's output is streamed once into `final_stage_buf`, which `gw_postproc` reads with a plain one-cycle read.
- **The nine cores:** stereo terms 17, 18, -1, -2, -3 and the generic 1..8 core, and mono terms 17, 18 and generic. The cores with cross-channel dependence (-1, -2) and the generic core (a runtime-indexed circular buffer) have extra pipeline registers for timing.

## 7.2 The streaming sequencer

`stream_decoder.v` does, per BLOCK descriptor:

1. Load the header registers (bytes 0..119) and the stage configuration once.
2. For each chunk of `chunk_frames` frames:
   - **wait** until the whole window is available and the output side has room (`out_space`);
   - **peek** the window (up to 4096 bytes) from the FIFO into the core's window. It pads with `0xFF` bytes, up to 256, when the window reaches the end of the block's payload; this mirrors the C decoder, whose refill wraps at the payload end;
   - **start the core**, wait for it, and emit the output words;
   - **after a good chunk, keep the stage state:** the pipeline commits it (`stage_commit`); for the older core the sequencer copies every stage's result state back into the stage configuration (`cfg_rd` / `cfg_wr`);
   - **capture the carried entropy state**, and **advance** the FIFO by the bytes the chunk consumed.

   **Circular windows.** The core's two byte buffers (main and correction) are circular.
   - `gw_bitreader` reads at (`ring_base` + offset) mod 4096, `ring_base` latched at start. Every position the core sees (start offset 0, valid-byte count, bytes consumed) is still relative to the window, so its decoding and its window-overrun errors are unchanged.
   - The sequencer keeps, per buffer, where the window starts (`rbase`) and how many of its bytes are already there (`have`), and copies only the rest.
   - After a good chunk: `rbase` += bytes consumed, `have` = window - consumed. A retried chunk copies nothing. A new block starts empty.
   - On luckynight this cut the copy from 7.7 to 1.8 clocks per frame.
3. At block end: skip any unused payload tail, compare the CRC with the descriptor, queue a BLOCK_DONE record.

**State carried between chunks** (complete): the six medians, holding bits, zeros accumulator, error limits, slow levels, bitrate accumulator, CRC, bit offset, shift-register value, and the per-stage weights and sample history (stage fields 2, 3 and 4..19 for stereo; 2 and 4..11 for mono).

**Error handling.** After a mute or core error the rest of the block outputs zeros and the block is flagged in BLOCK_DONE; playback continues. A watchdog resets a hung core. A RESET frame resets the core and queues. The `busy` output is `st != S_IDLE` and `run_ok` gates starting a new block (paused, not prefilled, a refused CONFIG, a due CONFIG).

## 7.3 Decode cost

Clocks per audio frame for `stream_decoder` on its own at full speed (`common/sim/sd_tests.py`: generator-checked input,
unlimited output space, 512-frame chunks):

| File | Older core | Pipeline | Pipeline + circular windows |
|---|---|---|---|
| luckynight (16-bit 44.1 kHz, default mode, 5 terms) | 99.2 | 67.4 | **61.5** |
| 1024kbps_vhigh (24-bit 96 kHz, very high mode, 16 terms) | 146.8 | 80.0 | **75.6** |
| worst_192k_24 (24-bit 192 kHz noise, about 1.6 terms) | 114.8 | 96.8 | **94.9** |

- **Where the remaining clocks go** (luckynight, about 61.5): the entropy decoder about 57, the window copy 1.8, the output read-out 2.0. Decorrelation and post-processing are hidden behind entropy decoding (0.2 clocks per frame of pipeline drain).
- **Older core:** the decorrelation cost grows with the number of terms (about 3 to 4 clocks per frame per term), plus about 11 for post-processing.
- **Real-time limit** = main clock / clocks per frame:
  - at 75 MHz (Edge, Game Bub) the hardest test file needs about 18 MHz;
  - the ULX3S's older core at 37.5 MHz has about 8x headroom on luckynight;
  - the link, not the decoder, limits the heaviest material (section 15).
- **Hybrid + `.wvc`** (both bitstreams decoded): 135 to 165 clocks per frame for 16-bit 44.1 kHz stereo and 202 for 24-bit
  96 kHz `-cc`, measured with the older core (budget at 96 kHz and 75 MHz: 781).
- **The host's load figure:** the STATUS fields `work_clks` and `max_chunk_clks` let the host print the load as `DECODER LOAD: N clocks per frame -> X%`.

# 8. DSD decoder

A CONFIG with flags bit 2 (DSD) routes the descriptor queue and FIFO 1 to `stream_dsd` instead of `stream_decoder` (`m5_core`).
The switch happens at the track boundary like any CONFIG (section 10.1), so PCM and DSD tracks can follow each other.

## 8.1 Path

```
descriptor queue + FIFO 1 --> stream_dsd --> dsd_core (block decoder) --> 256-byte FIFO --+--> dsd_pcm --> 24-bit words
                                                                                          |    (fs/8 + half-band stages)
                                                                                          +--> native packing: 32 DSD bits
                                                                                               per channel per word
                              --> m5_play ring --> audio_sink5 (PCM)  or  dsd_sink (native DSD, Edge only)
```

- **`dsd_core.v`:** WavPack's DSD block decoder, modes raw, fast and high (`dsd_hfilt.v`: one channel's high-mode prediction
  filter). Fast mode finds each byte with a binary search over the cumulative probability table (WavPack's software uses a 40 KB
  lookup table). Behaviour = `common/c/dsd_hw.c` = `dsd_ref.c` = libwavpack 5.9.0 asked for one frame at a time (8.3).
- **`dsd_pcm.v`:** WavPack's own fs/8 table decimator (7 table ROMs read in parallel, `dsd_pcm_rom.v`, generated by
  `common/tools/dsd_pcm_gen.c` from the reference's tables), then up to five half-band /2 stages (Kaiser-windowed, 24-bit
  coefficients, flat to 20 kHz within 0.0001 dB, at least 100 dB stop band from fs_out - 20 kHz;
  `common/tools/dsd_hb_design.py`). CONFIG byte 10 is the plan: (first stage << 4) | number of stages, bit 6 = run the
  1411.2 kHz stage first (DSD256). Outputs 44.1, 88.2 or 176.4 kHz (`--dsd-rate`), played as 24-bit PCM.
- **Native DSD (Edge, capability bit 1):** `stream_dsd` bypasses the decimator and packs 32 DSD bits per channel into one 32-bit
  word (first bit = bit 31), L then R. Partial words carry over between blocks; the end of a track is padded with 0x69. The words
  travel through the normal ring as 32-bit "samples" at DSD rate / 32, so the consumer CRC checks native playback bit-exact. A
  third MMCM makes 22.58 MHz; `dsd_sink.v` shifts the bits out on the two 1-bit jack pins at /8, /4, /2 (DSD64, 128, 256), paces
  itself, counts frames, underruns and CRC like `audio_sink5`, and ramps the pin density 0 -> 50 % over 0.37 s at start and stop.
  No volume (a 1-bit stream cannot be attenuated without remodulating it). PCM and native DSD do not share a gapless stream.

## 8.2 Speed

| Clocks per DSD byte (per channel pair) | fast | high |
|---|---|---|
| measured, `dsd_core` | 14 (DSD128 test files) to 24.1 (DSD256 material) | 18.7 to 19.2 |
| budget, DSD256 stereo at 75 MHz | 26.6 | 26.6 |
| budget, DSD256 at 37.5 MHz | 13.3 | 13.3 |

So DSD256 needs a 75 MHz build (capability bit 7): fast mode runs at about 90 % decoder load, high mode about 72 %. The
decimator needs 28.5 clocks per DSD frame for DSD256 -> 44.1 kHz (budget 53 at 75 MHz).

## 8.3 Errors

WavPack mutes per call, so the hardware behaves like WavPack called for one frame at a time:
- a bad block header or table: the whole block is 0x55 (DSD silence), BLOCK_DONE flag 0x04;
- an error inside the data: the frame being decoded and the rest of the block are 0x55, earlier frames kept (0x04);
- a CRC mismatch: only the final frame is muted (the RTL holds it back until the CRC is known), flag 0x01.

Running out of data inside a block is an error, as in libwavpack 5.9.0 (5.8.1 kept decoding).

# 9. Playback path

Modules: `m5_play.v` (packer, ring, rate generator, DAC handshake), `audio_ring.v`, `async_fifo.v`, `audio_sink5.v`
(+ `i2s_tx_ce.v`, `audio_jack.v`, `crc32_frame.v`), `dsd_sink.v` (native DSD).

## 9.1 CONFIG and the packer

A play CONFIG is **accepted** if the rate is in the build's range (6 kHz to f_aud / 256; on the Game Bub one of its exact
rates), bits are 8 / 16 / 24 / 32, words per frame 1 or 2, the float and int32-special flags are clear, and a native DSD CONFIG
only on a build with native DSD. Otherwise `cfg_refused` is set, the decoder stays blocked and STATUS play flag 2 shows it. (The
host never sets the float flag: float files play as the decoder's clipped 24-bit integers.)

Decoder words are left-justified (`word << (32 - bits)`), paired into stereo frames (mono duplicated) and written into the
audio ring. Each frame carries the output's rate step (or, for native DSD, a tag), so a track change takes effect exactly at
its first frame.

## 9.2 Audio ring and clock crossing

`audio_ring`: 8192 entries of 96 bits (`{step, L, R}`), about 186 ms at 44.1 kHz. A mover (2 clocks per frame) drains it into
a 16-deep Gray-code `async_fifo` into the audio clock domain (native DSD frames into `dsd_sink`'s own FIFO). Nothing in the
main domain depends on the audio clock.

## 9.3 Back-pressure and start

The decoder starts a chunk only when `out_space` (free ring frames - 8, in words) covers the whole chunk. It therefore runs
ahead of playback by up to the ring's depth and then waits. Playback starts (`play_en`) when START has arrived, the CONFIG is
accepted, the buffered compressed data has reached START's prefill threshold, and the ring holds 4096 frames (`START_FILL`), or
the stream has already ended.

## 9.4 Output clocking

- **NCO (default: ULX3S, Edge and the MiSTer core):** one fixed audio clock per build (FAMILY 192: 49.1667 MHz). `acc += step` every audio clock;
  the carry is the I2S transmitter's enable at 256 x Fs. `step = round(rate x 256 x 2^32 / f_aud)` is computed in `m5_play`
  (a shift-and-add FSM, about 20 clocks) from the PLL's actual frequency, so the average rate is exact. Price: one audio clock of
  jitter (20 ns) on the enable; irrelevant for the jacks, tolerated by a DAC with its own PLL on BCK (PCM5102A). Section 16.14.
- **Exact division (`I2S_EXACT`, Edge `exact` builds):** a rate within 0.2 % of f_aud / (256 x N) gets a plain divide-by-N
  bit clock and an MCLK output, for DACs that need MCLK (for example the Pmod I2S2: section 15).
- **Two clock families (`DUAL`, Game Bub and Tang Console):** on the Game Bub two MMCMs make 45.1583 MHz (-2 ppm) and 49.1525 MHz
  (+10 ppm) and a glitch-free `BUFGMUX_CTRL` selects one per track (the Tang: two PLLs and a fabric glitch-free switch, `clk_mux_gf.v`), MCLK = clock / 2, MCLK / fs = 128 x N. On a rate change `m5_play` raises a DAC request
  (DAC_REQ: rate code, ratio); on the Game Bub the firmware mutes the TLV320DAC3101, sets its dividers and filter, unmutes and acknowledges
  (DAC_ACK); playback waits meanwhile (the ring keeps filling). Rates: 6, 8, 11.025, 12, 16, 22.05, 24, 32, 44.1, 48, 64,
  88.2, 96, 176.4, 192 kHz. The Tang's CS4344 finds the rate from its clocks by itself, so its board layer acknowledges a request
  after a fixed wait. The Game Bub pack core plays this way inside the core and converts the result to the framework's 48 kHz.

## 9.5 Outputs and the virtual consumer

- **I2S pins** (ULX3S `gp[24]` BCK, `gn[24]` LRCK, `gp[25]` DIN; Edge expansion connector pins 5 / 6 / 7; Game Bub: wired to the
  DAC; Tang Console: both PMOD connectors, with MCLK): standard I2S, 32-bit slots, BCK = 64 x Fs. The Tang Console and the MiSTer
  core take the samples back from this I2S for HDMI audio and MiSTer's audio outputs.
- **The virtual consumer** takes one frame per sample tick exactly as a DAC does and counts frames and underruns and computes a
  CRC-32 over each real frame (left word, then right, 4 little-endian bytes each). Silence played on an underrun is not part of
  the CRC. At END the frames pushed become its total; it is done when frames = total. **PASS = the consumer's frames and CRC equal
  the C reference's, and no underruns.** `dsd_sink` does the same for native DSD.
- **ULX3S jack:** four pins per channel into a resistor ladder; a 2nd-order error-feedback sigma-delta modulator switches the
  4-bit code at clk_aud / 4 (88.8 dB SNR in simulation, 1 kHz at half scale).
- **Edge jack** (`JACK_BITS = 1`): one RC-filtered pin per channel, a 1-bit 2nd-order modulator (CIFB MOD2). Clearly the right
  audio, not hi-fi; quiet DSD-derived material shows the modulator's idle noise more.
- Both jacks: volume 0..23 in 3 dB steps (0 loudest, default 5 = -15 dB) from CONTROL 6, the buttons or `--volume`; idle at 0 V
  with a DC ramp to mid-scale at start and back at the end (the first ~50 ms of each playback are muted by design); a 1 kHz test
  tone on a button.
- **Game Bub:** the TLV320DAC3101 (headphones, speaker), its volume from the Game Bub's own buttons; the player's digital volume
  stays at 0 dB. The pack core goes through the framework's audio at 48 kHz / 16-bit.
- **Tang Console:** HDMI audio (2-channel, 24-bit, 32 to 192 kHz, halved or quartered for screens that lack the rate) and the Pmod
  DAC at once. **DE10-Nano:** the top 16 bits to MiSTer's audio (HDMI, analog, S/PDIF), which MiSTer outputs at 48 kHz (96 kHz
  if set).

## 9.6 LEDs and buttons (ULX3S, Edge)

LED 0 PLL locked, 1 running (START), 2 playing, 3 dropped frame, 4 UART error, 5 BLOCK_DONE error or format refused, 6 overflow
or underrun, 7 play done. The Edge board adds 12:8 volume, 13 tone, 14 audio-clock heartbeat, 15 held in reset. Buttons: reset,
test tone, volume up / down (ULX3S btn[0], FIRE1, UP, DOWN; Edge centre, left, top, bottom, polarity learned at power-up).

# 10. Gapless playback and RESET

## 10.1 Gapless

The difficulty: the board buffers seconds of compressed data, so the next track's CONFIG arrives long before the decoder reaches
the end of the current track (section 4.10). Applied on arrival it would decode the rest of the old track in the new format.

`cfg_queue.v` (32 entries) stores each CONFIG with a **tag**: the number of BLOCK frames accepted before it. It is due when the
decoder's `blocks_done` (counted at BLOCK_DONE, bad and silence blocks included) equals the tag. While a CONFIG is due the decoder
does not start the next block; once it has been idle for 6 clocks (the packer has drained) the CONFIG is applied as a first
CONFIG would be (PCM or DSD path, rate step, DAC request on the Game Bub). The first CONFIG after a RESET has tag 0 and applies
at once. A full queue drops a CONFIG and sets a sticky flag; the 32-descriptor look-ahead keeps the host within it.

Rate, depth and channel changes are exact at the boundary: the rate step travels with each frame; depth and mono need nothing
downstream. Counters run across the tracks of a stream (consumer frames and CRC, decoder output CRC, BLOCK_DONE). The hosts join
tracks with the same CONFIG (same folder, by default), prepare each next track while the current one plays, and start a new
stream with a RESET at a format change.

## 10.2 RESET (stop, skip)

RESET clears everything listed in section 4.8. `clr_main` is held for 255 main clocks so the audio-side FIFO drains while frames
are still being refused. Old audio stops within about a frame; the jack ramps down and up without a click. Verified in simulation
(RESET at frame 1030 of 3072 with audio and compressed data buffered: no non-silent I2S frame after 0.3 ms, the next stream
exact) and on the boards (a skip with 557 KB buffered, then the next file played in full, exact, no click).

# 11. Host and device software

The host does what is awkward in hardware: it parses the file, works out each block's start state, and runs the protocol.
Everything here is portable C (BSD) except the Game Bub firmware's Rust app.

## 11.1 Frame builders

| | Checking generator | Device builder |
|---|---|---|
| Files | `common/c/wv_stream_gen.c` (+ the tiny decoder: `unpack_cap.c`, `words.c`, `bits.c`, `metadata.c`, `float.c`, `wputils_cap.c`; `dsd_ref.c`) | `common/c/wvs.c` (streaming, ~11 KB fixed memory, no allocation) and `wv_desc.c` (the PC wrapper) |
| How | runs the reference decoder over every block with capture hooks | reads each block's header and metadata only (`unpack_init`, no samples decoded) |
| Gives | the stream, plus the expected output words and every BLOCK_DONE record, so every CRC the board reports can be predicted; per-block chunk size (the largest of 512 / 256 / 128 / 64 that fits); random DATA sizes | the same descriptors (fixed 512-frame chunks), silence for missing blocks, frame windows, DSD descriptors, `.wvc` pairing, the expected BLOCK_DONE from the headers |
| Speed | the reference decode (DSD256: about real time on the PC) | 4 to 50 x faster; runs on the ESP32-S3 |
| Used by | `m5_host` (default), the simulations (`gen_m5_cases.py`), `wv_scan` | `m5_host --device`, `m5_dev`, the Game Bub firmware |

`m5_host --check-device FILES` builds every file both ways and compares the streams byte for byte (82 test files identical;
78 of them also with four option sets each).

## 11.2 PC programs

Built by `host/build_host.bat` (Windows, x64 Developer Command Prompt) or `host/build_host.sh` (Linux) into the repository root.

- **`m5_host PORT FILE.wv | FOLDER ...`:** plays and checks. Finds the link rate (PING at 12 then 3 Mbaud), reads the
  capabilities, plays a list as gapless segments (same format, same folder) with each next track prepared while one plays, and
  starts at once (preparation runs ahead of the sender, at most 64 MB). At the end of each file or segment: `M5 PASS` / `FAIL`
  with frames, CRCs, underruns, decoder load, peak buffer, link statistics. Options worth knowing (full list at the top of
  `host/m5_host.c`): `--device`, `--dsd-native`, `--dsd-rate N`, `--start-s` / `--length-s`, `--position`, `--no-gapless` /
  `--gapless`, `--skip-after-s S`, `--stall-at/--stall-for/--stall-every`, `--volume N`, `--chunk N`, `--no-wvc`, `--mhz 75`
  (load figures for a 75 MHz bitstream), `--rto-ms`, `--fifo` / `--descs` / `--bram`, `--wrap`, `--baud`, `--v`.
- **`m5_emu [options] FILE.wv ...`** (Linux): the software board on a pseudo terminal, for testing hosts without hardware. It runs
  the board's receive rules (`host/m2_fpga_model.h`), a decoder that takes bytes at `--rate` bytes/s, BLOCK_DONE and STATUS as the
  real board computes them (it runs the checking generator on the same files), gapless segments, `.wvc` and DSD.
  `--caps HEX` emulates an older bitstream; `--bad-hdr K` / `--bad-copy K` corrupt diagnostics (negative tests); `--trace FILE`
  and `--corrupt N` record a protocol trace (section 4.13).
- **`m5_dev PORT FILE.wv ...`:** the Game Bub's player engine (`common/c/m5_player.c`) on a PC, with a serial port in place of
  the MCU-FPGA bus: the same code the firmware runs, checked on the Edge board, the Game Bub's USB mode and `m5_emu`.
- **`wv_scan [--recursive] [--csv out.csv] FOLDER ...`:** what the player would face with a set of files: the largest chunk
  against the 4096-byte window, terms per block, decoder load, link share and buffering needed, damaged blocks, unsupported
  formats; DSD block modes, decoder clock needed, link needs (DSD256 planning).
- **Checkers:** `dsd_check` (DSD reference against the tiny decoder; writes the exact PCM the board plays), `dsd_hwcheck`,
  `wvc_check` (the C model's lossless decoding against a reference), `uart_soak` (Edge link soak test), `us2_soak` (ULX3S US2 link test: `us2_soak COM9`).
- **`wvdec` / `wvdec-rs`** (`common/wvdec/`, `common/wvdec-rs/`): the player's whole decode path as one C file and its Rust port,
  identical to the FPGA's output (PCM, hybrid + `.wvc`, DSD -> PCM or native DSF; the CROSS_DECORR product exact as in the RTL).

The PC must keep up: set the FTDI latency timer to 1 ms on Windows (Device Manager, port settings, advanced); the host raises
its priority and reports serial driver errors.

## 11.3 Game Bub firmware

The player is a pair of Tools entries in the Game Bub firmware (upstream v1.1.0 plus `gamebub/patches/firmware-player.patch` and
`gamebub/firmware/src/wavplayer.rs`, GPL-3.0). Both load the player bitstream from the SD card (`/sdcard/wavplayer/wavplayer.bit`)
and wait for the SDRAM calibration.

- **"WavPack player (USB)":** the Game Bub as an `m5_host` board. The firmware copies USB serial bytes into the core's
  RX FIFO and uplink bytes back, unparsed, and serves the DAC requests. The PC runs `m5_host` on the second USB serial port.
- **"WavPack player (SD card)":** standalone. A folder browser (pages of 15 entries), play from a file through the rest of
  the folder (gapless where the formats match), pause / resume, stop, previous / next, a now-playing screen with the APEv2 / ID3v1
  title, artist and album. The C engine (`wvs.c`, `m5_player.c`, the tiny decoder's parsing files) is an ESP-IDF component; the
  player thread is pinned to core 1. Memory is tight (no PSRAM): the UI's text renderer sets the limits (section 16.23).
- **Host bus** (`gamebub/fpga/rtl/gbwv_core.v`): QSPI windows RX_PORT (into a 4 KB RX FIFO), TX_PORT, a LINK register (DAC
  pending, RX free, TX count), DAC_REQ / DAC_ACK, ID (0x5750_0001), STATUS, CAL_MASK. About 5 MB/s.

Build and install: `gamebub/README.md` (Vivado for the core, the ESP Rust toolchain 1.93.0.0 for the firmware, `custom.uf2`
installed like an official update).

## 11.4 Tang Console: the BL616 firmware

The Tang Console 138K is standalone (`tang/`): the board's BL616 microcontroller runs the player engine (`common/c/m5_player.c`,
`wvs.c`) and a menu (`tang/player_fw/`), and talks to the FPGA over a 10 Mbit/s UART. The microSD card stays on the FPGA's side,
so the BL616 never moves the audio bytes itself:

- **SECTOR_READ / SECTOR** frames: the FPGA's card reader (`common/rtl/sd_ref.v`) fetches sectors for the BL616's file system
  (FatFs), the block headers and the covers;
- **DATA_REF** frames (type 0x08, section 4.2): "copy these bytes of the card into the buffer". Sequenced like DATA, but the
  FPGA reads the bytes from the card itself, so the stream's bulk never crosses the UART.

The screen is the FPGA's own 640 x 480 HDMI output: a text layer the firmware writes (TEXT frames) and a 120 x 120 cover shown
doubled (IMAGE frames, decoded from JPEG with TJpgDec on the BL616). Sound goes to HDMI audio (with the screen's EDID read over
DDC, and 88.2-192 kHz halved or quartered for screens that only take 48 kHz) and to a Pmod I2S2 DAC at the same time. A USB
gamepad is read by the FPGA (`common/rtl/usb_hid_host/`) and reported in STATUS.

## 11.5 DE10-Nano: wvplayer on MiSTer's Linux

On the DE10-Nano (`mister/`) the same firmware runs as a Linux program, `wvplayer` (`mister/linux/`), on the board's ARM. It
reads the music as ordinary files from MiSTer's SD card (`ff_posix.c` gives it the FatFs calls the firmware expects) and sends
ordinary DATA frames. The link is two byte rings in the DDR3 that Linux and the FPGA share (`mister/rtl/ddr_link.v`), in place
of a UART; the cover (240 x 240) is written straight into the DDR3 for the core's video. The core's picture is the Tang's text
screen at 640 x 480 through MiSTer's scaler, its audio goes to MiSTer's audio output (the top 16 bits), and MiSTer's joystick 0
and keyboard are the controls. wvplayer starts at boot and connects whenever the WavPack core is loaded.

## 11.6 Game Bub pack core: the player on the stock firmware

The pack core (`gamebub/pack/`) installs on a Game Bub as an ordinary core for the official 1.1 firmware and framework, with no
patches. That firmware cannot browse folders or stream to a core, so the music is prepared on a PC as one **pack file**
(`.wvpak`, made by `mkwvpak`; `wvpak_check` checks one):

- **The pack** holds the player engine's own stream, recorded on the PC: the CONFIG, BLOCK and DATA frames the engine would send,
  with gapless joins already decided, a table of tracks (title, artist, album in Latin-1 screen cells; jump entries; lengths),
  a table of albums, and 120 x 120 covers. Nothing is converted: the FPGA decodes the original WavPack data.
- **The pack reader** (`gbpk_reader.v`) reads the pack through the firmware's FileRead (the core asks for up to 16 KB at an
  offset; the microcontroller writes it into the core's address space). A **frame gate** (`gbpk_gate.v`) holds each frame until
  the player has room for all of it, which replaces the host's credit window, renumbers the frames after a jump and puts in
  PAUSE / RESUME.
- **48 kHz.** The framework's audio interface takes 16-bit samples at its own 48 kHz. The player still runs at the file's own
  rate; an asynchronous sample-rate converter (`gbpk_src48.v`: a Kaiser-windowed sinc with 16 zero crossings, and a slow servo
  that keeps its input buffer half full, so the two clocks need not be related) turns its output into 48 kHz. Its RTL is
  bit-exact with its C model (`gamebub/pack/src48/`).
- **The menu** is a C program (`gamebub/pack/menu/menu.c`) on a small RISC-V processor in the core (PicoRV32) with 12 KB of
  block RAM: albums, an album's tracks and now playing with the cover, on a 240 x 160 screen of 40 x 12 text cells (shown three
  times larger by the framework), driven by the handheld's buttons.

Build and install: `gamebub/pack/README.md` (`gamebub/build_pack_core.sh`, Vivado).

# 12. Clocks, resources and timing

## 12.1 Clock domains

| Domain | ULX3S | Edge | Game Bub | Contents |
|---|---|---|---|---|
| Main | 37.5 MHz (25 fallback) | 37.5 or 75 MHz (`MAIN37 = 2`) | 75 MHz | transport, buffers, decoders, SDRAM controller |
| Link | UART 24 MHz | UART 120 MHz | host bus: the platform's QSPI clock (187.9 MHz), system 16.78 MHz | UART bridge / host-bus FIFOs |
| SDRAM chip | main, phase-shifted | main, phase-shifted | main, dynamic fine phase (calibrated) | `sdram_clk` pin only |
| Audio | 49.1667 MHz (FAMILY 192) | 49.1667 MHz (FAMILY 192); 22.58 / 12.29 for FAMILY 44 / 48 | 45.1583 and 49.1525 MHz, switched | `audio_sink5`, I2S, jack, consumer |
| DSD | - | 22.58 MHz | - | `dsd_sink` |

The Tang Console runs its main clock at 37.5 MHz, its USB link at 48 MHz or its BL616 UART at 60 MHz, the DDR3 user clock at
100 MHz, two switched audio clocks (45.161 / 49.153 MHz) and the HDMI clocks (25 / 125 MHz); the DE10-Nano's core runs at
36.875 MHz with a 49.1667 MHz audio clock and a 24.583 MHz picture clock. Their READMEs have the details.

No two domains are integer-related, so every crossing is a real clock-domain crossing: Gray-code async FIFOs for data, level /
toggle handshakes for control and counters. The crossings were audited (`common/tools/cdc_check.py`, five RTL fixes, Vivado
max-delay / bus-skew constraints). All PLL / MMCM dividers are integers off one VCO
per clock, so the UART rates are exact.

## 12.2 Resources and timing (last recorded)

| Build | Logic | Block RAM | DSP / MULT | Timing |
|---|---|---|---|---|
| ULX3S, 37.5 MHz, older core (open-source flow) | 55.5k of 83.6k LUT4 (66 %); 29.9k FF | 179 of 208 DP16KD | 64 of 156 MULT18X18D | main 45.1 MHz, audio 64.7 MHz |
| Edge, 37.5 MHz, older core (open-source flow) | 54.3k LUTs | 85 of 135 RAMB36 | 62 DSP48E1 | main 76.8 MHz |
| Edge, 75 MHz, older core (Vivado 2025.2) | 26.9k LUTs | 87 RAMB36 + 13 RAMB18 | 52 | WNS +1.473 ns, WHS +0.012 ns |
| Edge, 75 MHz, term pipeline (Vivado) | 41.2k of 63.4k LUTs, 30.9k FF | 75 RAMB36 + 11 RAMB18 | 50 | WNS +0.591 ns, WHS +0.007 ns |
| Game Bub firmware player, 75 MHz, term pipeline (Vivado, whole design) | 42.4k of 63.4k LUTs | 117.5 of 135 tiles | 49 | WNS +0.272 ns |
| Game Bub pack core, 75 MHz, term pipeline (Vivado, whole design, 240 x 160 screen, 16 block slots) | 70 % of 63.4k LUTs | 129 of 135 tiles | | WNS +0.191 ns |
| Tang Console standalone, 37.5 MHz, term pipeline (Gowin) | about 55 % of 138k logic | 330 of 340 BSRAM | | met on every clock |
| ULX3S US2 link test alone (open-source flow) | 3,491 LUT4 + 179 CCU2C, 1,730 FF | 0 | 0 | 106 MHz (needs 48) |

On both Artix-7 boards the tightest path at 75 MHz is inside a pipeline stage: the slot phase -> the history-RAM read-address
mux -> the distributed RAM -> the multiplier (section 16.19). On the Edge build the term pipeline is 27.9k of the 41.2k LUTs
(about 1.3k per stage). The ULX3S cannot
take the pipeline (one stage is about 3.3k LUT4 in Yosys; the board already uses most of the chip), so it keeps the older core.
Yosys LUT counts for Xilinx are much higher than Vivado's; compare like with like.

# 13. Build, test and run

Commands run from the repository root. `host\snapshot.bat` zips the committed files (`wavpack_fpga_<commit>.zip`) for building
on another machine; the build reports name the commit.

## 13.1 Bitstreams

| Board | Command | Notes |
|---|---|---|
| ULX3S | `ulx3s\build_m5.bat any [prog]` | open-source flow (yosys, nextpnr-ecp5, ecppack, fujprog); `96 / 48 / 44`, `25`, `bram` variants; programs over the US1 connector |
| Edge, 75 MHz | `edge_a7/build_edge_a7.sh 75` (Linux) / `edge_a7\build_edge_a7.bat 75` | Vivado; reports in `build_a7/<name>_rpt.tar.gz` |
| Edge, 37.5 MHz | `python edge_a7/build_oss_a7.py` | open-source flow (openXC7 release 2026-10-11 or later); `seed:N`, `baud:N`, `44 exact`, `soak`, `bramtest` |
| Game Bub core | `gamebub/build_player.sh [--define NAME]` | Vivado (`--define OLD_DECORR`: the older core, which also adds `common/rtl/core_old/`), `~/gamebub-build/wavplayer.bit`; copy to the SD card as `wavplayer/wavplayer.bit` |
| Game Bub firmware | `gamebub/build_firmware.sh gamebub-rev4_v1.1.0.uf2` | `~/gamebub-build/custom.uf2` |
| Game Bub pack core | `gamebub/build_pack_core.sh [--author NAME]` | Vivado, the unmodified framework; `~/gamebub-build/WavPack.Player/`, copied to the card's `/cores/` |
| Tang Console | `set STANDALONE=1` then `gw_sh build.tcl` in `tang\m5` (leave out STANDALONE for the PC-streamed build) | Gowin Education 1.9.11.03; needs the DDR3 IP generated once (`tang/ddr3_test/README.md`) |
| DE10-Nano (MiSTer) | `python3 mister/setup_sys.py` once, then `mister/build.sh` (or `build.bat`); `make` in `mister/linux` | Quartus Prime Lite 17.0; `output_files/WavPack.rbf` and `wvplayer` |
| ULX3S US2 link test | `ulx3s/us2_test/build_us2_test.sh` (or `.bat`) | under a minute; `build_ulx3s/us2_test/us2_test.bit`; program over US1, then run `us2_soak` on the US2 COM port |

Ready-made bitstreams and firmware are on the GitHub Releases page (with `SHA256SUMS`). Edge: `openFPGALoader -c ft2232 FILE.bit`
(`-f` writes the flash) or `program_edge_a7.tcl`.

## 13.2 Run on a board

```
m5_host COM5 luckynight.wv                      Edge (12 Mbaud found by itself); add --mhz 75 for a 75 MHz bitstream
m5_host COM5 E:\wv --recursive                  a folder: gapless segments, a PASS / FAIL / SKIP summary
m5_host COM5 aria.wv --dsd-native               native DSD on the Edge jack
m5_host COM5 song.wv --start-s 30 --length-s 10 --position
m5_host COM6 file.wv --device                   Game Bub USB mode (second serial port): the device's builder, rto 500 ms
python ulx3s/run_m5_hw.py COM4 --full flucky    ULX3S with generated cases; arguments after -- go to m5_host
```

Read the verdict line `M5 PASS`. `UNDERRUNS` means the decoder, the link or the PC was too slow; `BUFFER INTEGRITY`, `HEADER
DAMAGED` and `COMPRESSED DATA DAMAGED` name where data went wrong (section 4.9).

## 13.3 Simulate

```
python common/sim/gen_m5_cases.py --wv C:\wv [case ...]     generate the cases first (p\, pfull\)
python edge_a7/sim_edge_tests.py [--main75] [--define X] [case ...]    Edge top, pin level (iverilog)
python ulx3s/sim_m5_tests.py [case ...]                     ULX3S top, pin level (OLD_DECORR)
python3 gamebub/fpga/sim/sim_gbwv.py [case ...]             Game Bub core (host bus, DAC handshake, MCLK, calibration)
python common/sim/sd_tests.py [--old] [--vl] [--chunk N]    stream_decoder alone over the PCM corpus (--vl: Verilator)
python common/sim/verify.py                                 the repeatable runner (unit benches, fault injection)
python common/formal/run.py                                 the formal proofs (SymbiYosys)
python common/sim/sim_dsd_core.py FILES / sim_dsd_pcm.py FILES --synth     DSD units
python ulx3s/us2_test/sim/run_sim.py                        ULX3S US2 link test (upstream USB host model: enumeration, test commands)
python tang/m5/sim/run_player_sim.py                        Tang standalone build at its pins (BL616 stand-in, card model)
python3 mister/sim/run_emu_sim.py                           MiSTer core playing through the DDR3 link
sh gamebub/pack/sim/run_sim.sh                              Game Bub pack core (MCU model serving FileRead, the menu)
```

A case that was not generated is reported separately and fails the run. The pin-level benches push the stream with
real-time pacing and check every BLOCK_DONE, the consumer CRC, the I2S pin stream, the buffer CRC and the diagnostics. Cases that
take long at pin level (rtlk, the `wvc_*` cases, gp_fs, gp_i32d) are best run overnight.

# 14. Verified results

| Area | Result |
|---|---|
| Term pipeline | `stream_decoder` alone: 399 of 399 PCM corpus files bit-exact, with and without circular windows, against the older core and the C model; stage unit test 18,000 random cases; pin-level Edge cases pass with the reference CRCs (including rtlk, the five `wvc_*` cases, gp_fs and gp_i32d); the board tests pass on the Game Bub and the Edge board |
| PCM decoding, boards | Edge, 12 Mbaud, two test suites (15 and 48 files: 8 to 32-bit, float, every hybrid bitrate, WavPack 4.0 to 5, all modes, damaged files, a 56-minute album image of 149.6 M frames): all PASS except formats outside the design and the link-limited worst_192k_24 |
| Differential fuzzing | 340 random valid files: RTL = C model = `wvunpack` (`common/sim/difffuzz.py`); 60 random DSD files: dsd_ref = libwavpack, RTL = dsd_ref; 100 damaged DSD files |
| Board replay | WavPack's 514 OSS-Fuzz regression files on the Edge (Vivado, 75 MHz): all PASS |
| Formal | `stream_frame_rx`, `stream_desc_q`, `stream_byte_fifo3`, `stream_dsd`, `dsd_sink` proven (k-induction); `stream_byte_fifo_sd` bounded + constrained random; no bugs; mutants caught |
| `.wvc` | three correction-file pairs (32 / 256 / 1024 kbps) lossless on the Edge board and the Game Bub |
| DSD | DSD64 / 128 (PCM and native) on the Edge board; DSD256 "Angel Eyes" native PASS at 75 MHz; DSD64 / 128 / 256 from the Game Bub's SD card |
| Game Bub, SD card | luckynight, hybrid + `.wvc`, DSD256 fast and high, worst_192k_24 (192 kHz / 24-bit) with no underruns, long albums, gapless folders, a 300-file folder |
| Game Bub pack core | on the stock 1.1 firmware: PCM and DSD up to DSD256 with no gaps on the 16-slot buffer, the menu and covers; simulation: every scenario's output equal to the C reference decoder's and to the 48 kHz converter's model |
| Tang Console | standalone: PCM up to 192 kHz, hybrid + `.wvc`, DSD64 / DSD128, gapless, over HDMI and the DAC at once, EDIDs of four screens; PC-streamed: every PCM file tested and DSD128, bit-exact |
| DE10-Nano (MiSTer) | CD-quality and 24-bit / 192 kHz, DSD64 / DSD128, hybrid + `.wvc`, gapless albums and covers on a bare DE10-Nano |
| Protocol | M0 model: 18 scenarios, faults (bit flips, drops, duplicates, insertions, bursts) at 1e-5 to 1e-4 per byte recovered; ULX3S hardware with every fault at 1e-5: 222 rewinds, CRC exact |
| Links | Edge 12 Mbaud soak 69.9 MB each way, 0 errors; Game Bub USB: no lost bytes (bad 0); ULX3S US2 link test 75 MB, 0 errors (954 kB/s to the board, 1,107 back) |
| Gapless | 4 tracks / 4.4 M frames in one stream, exact; mixed rates 32 / 44.1 / 96 kHz in one stream, exact; tone segments play as one unbroken tone |
| RESET | mid-playback, simulation and boards, no click |

Details: the board READMEs and the tests themselves (`common/sim/verify.py`, `common/formal/`).

# 15. Limits and known differences

- **Links:** dense 192 kHz / 24-bit (worst_192k_24: 1.17 MB/s) and most DSD256 need more than the Edge's 12 Mbaud UART; the
  Game Bub's USB mode tops out at about 0.79 MB/s. The Game Bub's SD-card mode has no such limit. The ULX3S's 3 Mbaud
  (0.29 MB/s) is the tightest; US2 would raise it to about 0.95 MB/s (tested on its own, not in the player). The Tang
  Console's PC-streamed USB link carries about 0.88 MB/s.
- **Look-ahead:** 32 descriptors on most boards (section 6.2): about 0.5 s for DSD256 high mode, however much room the ring has;
  16 in the Game Bub pack core (about 0.25 s of DSD256); 4 in the MiSTer core and the `bram` builds.
- **Decoder speed:** at 75 MHz every test file decodes with large margin (the hardest PCM file needs about 18 MHz with the
  pipeline); the ULX3S's older core at 37.5 MHz has about 8 x headroom on luckynight.
- **Formats:** WavPack 1 to 3 files, more than 2 channels (the first pair plays), float and int32 as clipped 24-bit integers.
- **Native DSD** only on the Edge board, not in the same gapless stream as PCM, no volume.
- **Game Bub rates:** only the exact rates of its two clock families (section 9.4); others are refused.
- **Known differences from libwavpack** (damaged files only): a block damaged only in its CRC plays in full with its last frame
  muted (libwavpack 5 silences it); `apply_weight` on out-of-range samples after a mute (section 16.8).
- **External I2S DAC with MCLK (Pmod I2S2) on the Edge board:** it crackles over long jumper wires. The same DAC with the same
  clocking plays clean plugged straight into the Tang Console's PMOD connector (`tang/tone_test/`), so keep the wires short.
- **Not done:** seeking within a stream, multichannel downmix, ReplayGain, fades, cue-sheet tracks.

# 16. Design notes: why it is this way

Each note records a decision or a bug whose cause is not obvious from the code.

## 16.1 SDRAM read capture: `CAS_WAIT_TOTAL = 2`, and the false "DQ0 erratum"

The controller uses burst length 2 on reads. A read of column 0 bursts `[col0, col1]`; a read of column 1 bursts `[col1, col0]`. The correctly addressed beat is on the data bus for only 1 to 2 clocks, starting almost immediately after the CAS command; after that the bus holds the wrapped second beat (the neighbour column). A later capture (`CAS_WAIT_TOTAL = 5`, say) samples the bus after the window and returns the *neighbour's* data, so addresses 0 and 1 appear swapped. `CAS_WAIT_TOTAL = 2` captures the right beat.

A late capture can look like a chip fault, with bit 0 inverted on every read. It is not a DQ0 erratum: `WORKAROUND_DQ0_INVERT_ON_READ` (XOR bit 0 on every read) only hides the late capture and corrupts correct data, so it stays 0. Symptom of a wrong capture: whole decode garbage with a mute, "stage 1..4 near-INT32_MAX" debug values.

Lesson: simulation models that hold read data for many cycles hide this. The behavioural model `sdram_model.v` uses CL = 3, burst length 2 and holds the data for exactly two clocks.

## 16.2 SDRAM chip clock phase at 37.5 MHz

A phase sweep (one bitstream per point, 0.208 ns per step, 128 steps per 26.67 ns) found a passing window of about 16.0 ns (60% of the period): pass from 2.7 ns to 18.8 ns; everything else fails (near the edges 1 to 3 bit errors, far from the window whole words wrong). The centre, 10.83 ns, is `SD_CPHASE_ADD = 6`, `SD_FPHASE = 4`, with about 8 ns margin each side, and a full 2^23-word confirmation passed there. `CAS_WAIT_TOTAL` values 1 and 3 fail because one clock moves capture by 26.7 ns, more than the window. The pin is driven through `ODDRX1F` so the phase is deterministic. At 25 MHz the plain inverted clock works.

## 16.3 The one-cycle "done" state (a recurring race class)

A synchronous consumer can only drop `req` with a registered update, one full clock after it sees `ready`. A provider that goes straight from "complete" back to "idle" and re-checks `req` on the next clock sees the stale request and launches a duplicate transaction at the old address. The pattern occurs in `sdram_sample_port`, `sdram_byte_port`, all nine decorrelation cores' host interface (`S_HOST_DONE`), and the Python test models. Testbenches that drop `req` with a blocking assignment hide it. Every req/ready boundary in the design has a one-cycle done state; a new one must too, and must be tested against a registered consumer.

## 16.4 UART: exact baud rates (3,000,000 baud from 24 MHz; 12 Mbaud from 120 MHz)

The FT231X derives baud rates from a 3 MHz reference in 1/8 steps, so 2,500,000 baud has no exact divisor: the driver accepts it, the chip silently locks to a nearby rate, and the link corrupts about 99.9% of bytes. A 25 MHz FPGA clock only shares 1,000,000 baud exactly with the chip. A PLL-made 24 MHz UART domain makes 1.5, 2 and 3 Mbaud exact on both ends (3,000,000 = 8 clocks per bit). Proven clean: 17.6 MB FPGA-to-PC and 18.0 MB PC-to-FPGA with zero errors, then a 10 MB loopback through the CDC FIFOs. `uart_rx` has a `SAMPLE_ADJ` parameter (1 confirms the start bit a clock earlier, giving a sample point 50 to 62% into the bit; use 1). The build guards against a baud rate that does not divide 24 MHz. The Edge board's FT2232H has exact 12, 8, 6 and 3 Mbaud, so its UART runs from 120 MHz (10 / 15 / 20 / 40 clocks per bit); soak test at 12 Mbaud: 69.9 MB each way in 60 s, 0 errors.

## 16.5 BRAM inference

Yosys maps an array to block RAM only if its write is in its own small `always @(posedge clk)` block with a simple enable, no reset in the sensitivity list, and the read is unconditional and registered. Writing the array inside a large FSM process, or in a process with an asynchronous reset, silently turns it into one flip-flop per bit (a 4096 x 32 array then needs 180 % of the ECP5's flip-flops). Check the nextpnr utilisation after any change to a memory.

## 16.6 nextpnr prints Fmax twice

The first "Max frequency" line is the pre-routing estimate; the second is post-route. Only the second counts. A "FAIL" in the first line followed by a pass in the second is normal.

## 16.7 `ones_med2_product`: a table and a multiplier

`gw_decoder_common.v` computes `(ones_count - 2) * get_med2` with a lookup table for `ones_count <= 17` (no extra cycle on the
common path) and a small shift-add multiplier state (`S_ONES_MED2_MULT_STEP`, at most 32 clocks) for larger counts. The count is
not bounded: the escape2 code legitimately yields larger counts (22, 27 and 67 occur in real files), and a table alone would
corrupt those samples. No other bounded-table assumption exists in the core (audited).

## 16.8 Deferred: `apply_weight` versus `apply_weight_f`

The C reference computes `apply_weight` as `(weight*sample + 512) >> 10` when the sample fits in 16 bits, and a bit-split approximation (`apply_weight_f`) otherwise. The RTL always uses the exact wide product. They are identical whenever the sample fits 16 bits, which is always so for validly encoded files; they differ only for samples outside the 16-bit range, i.e. corrupted input after the block is already muted. The final decoded output of `lossless_corrupt.wv` matched an independent decoder exactly. Not fixed by decision; if full conformance on adversarial input is ever required, implement `apply_weight_f` gated on `|sample| > 32767`. The same cause makes the post-mute internal state differ for a block that genuinely diverges (both sides mute it at the same sample). The host verifier should skip stage-state comparison when `muted_expected && hw_muted` and the positions match.

## 16.9 Mute policy

`gw_postproc` detects the mute-limit condition and reports `muted` / `mute_position` but does not zero the output; the caller applies WavPack's policy (zero the whole output). In the streaming decoder, after a mute the rest of the block outputs zeros. The verification harness compares against zero when the hardware reports muted.

## 16.10 The `S_CWAIT` window check

`stream_decoder` decides "enough bytes for the next window" from `!fifo_adv_en && fill >= window_length`. In the clock after a
chunk's advance, the advance is still in flight: the read pointer has not moved and `fill` is too large by the bytes consumed.
Without the `fifo_adv_en` term, a nearly drained FIFO (high-bitrate files, a link slower than the decoder) lets a 4096-byte window
be copied with only part of it real; the tail is stale ring data, the entropy decoder loses sync and the chunk mutes. Short test
cases never drain the FIFO, so they do not show it.

## 16.11 Uplink byte loss and the 16-bit sequence unwrap

Two host-side points. (1) On Windows, about once per 10 to 20 MB of uplink, bytes can vanish: the driver reports an adapter FIFO
overrun (the USB host did not collect bytes in time). The decoder output is still bit-exact; only the PC's copy is damaged.
Hence the process priority HIGH, the driver error reporting, and VERIFY's `PASS (uplink lost N words; decoder verified by FPGA
CRC)`; `--strict` fails it. PLAY does not use the uplink. (2) The host unwraps the 16-bit sequence number relative to the last
acked index: `(uint16_t)(expected_seq - seq0)` would stop a stream at 65,535 frames, which the 35 MB worst-case file exceeds.

## 16.12 Descriptor release is early

`stream_decoder` releases the descriptor before the block is decoded, so `descs_consumed` is not a measure of decoded blocks. Anything that must wait for decoding (the config queue) uses `blocks_done`, which is counted at BLOCK_DONE.

## 16.13 Gapless: a config queue rather than a marker or a flush

A CONFIG applied on arrival would corrupt the tail of the previous track (section 10.1). A track-boundary marker in the compressed stream would require parsing inside the FIFO. Tagging the CONFIG with the BLOCK count and releasing it when `blocks_done` reaches the tag needs no parsing and changes nothing in the decoder. The audio ring carries the rate step per frame so the rate change is exact at the boundary; waiting 6 idle clocks lets the packer drain first.

## 16.14 NCO sample-rate generator instead of switching PLLs

The considered alternative was two audio PLLs (45.16 and 49.17 MHz) and a glitch-free clock multiplexer. Rejected: clock switching risks glitches and uses a primitive that could not be tested here; a second PLL costs a resource; and divider rates inherit the PLL error (+64 ppm on the 44.1 kHz family, +298 ppm at 49.17 MHz). The NCO uses a fixed clock, no switching, and an exact rate. Price: one clock of enable jitter.

## 16.15 Why the SDRAM controller schedules refresh

A controller that refreshes only when the bus is idle, as CPU-oriented reference controllers often do, does not suit this design: gapless traffic can be continuous, which would starve refresh and corrupt data after about 64 ms. A free-running counter forces a refresh at the next transaction boundary.

## 16.16 Windows host pitfalls

- A test runner that captures the child's `stderr` through `subprocess.PIPE` without draining it deadlocks once the child's diagnostics fill the pipe. Send child output straight to a file.
- Per-file timeouts must allow for the real UART transfer time (a full 30 s music file can take over ten minutes in VERIFY).
- The FTDI latency timer should be 1 ms.
- Blocking serial calls can hang on Windows; the verification tool wraps them in a watchdog thread that cancels the I/O and reopens the port.

## 16.17 Simulation lessons

- Icarus does not re-evaluate array-reading functions in continuous assignments; use a macro.
- When a fusion-level testbench is reused against a newer fusion module, diff the port list: unconnected inputs float to `z`. (`dbg_final_rd_en` / `dbg_final_rd_addr` must be tied to 0.)
- Two DUT instances must not drive the same wires; give each its own channel.
- A "gap" check on audio must start only after the first non-zero sample (tracks can begin with digital silence).
- A realistic memory model (exact data hold time) finds capture-timing errors that a lenient model hides.
- Cross-checking a new RTL block against a cycle-accurate Python model before the first simulator run predicted a first-run pass for each decorrelation core converted after the first; the model's own port had to carry the same one-cycle done state.

## 16.18 Hardware fault sources already excluded

When a hardware run misbehaves, these have been checked and are not the cause: UART pin slew rate, FTDI latency timer (not the sole cause), host serial timeouts, SDRAM refresh margin, `RECOVER_CYCLES` (3 to 24 made no difference), request continuity, cold-start traffic volume.

## 16.19 Module notes

The Verilog headers are short on purpose; the longer "why" notes live here.

- **Entropy decoder (`gw_decoder_common`).**
  - `error_where` says which check set `error`: 1 zero-run unary above 33 bits, 2 `peek8` bit-reader error, 3 `getbit` bit-reader error, 4 escape1 unary above `LIMIT_ONES+1`, 5 escape2 unary above 33 bits. Codes 2 and 3 mean "ran out of real data". Codes 1, 4 and 5 are length guards that can fire for the same reason, because bits past the end of the window read as 0.
  - Both wait states check `br_error` immediately, so the decoder never acts on data past the loaded window (an earlier version hung on X propagation). `S_ERROR` returns to `S_IDLE`; without that a second, valid request after an error was ignored.
  - `ones_count` is bounded to 0..17 on the normal path, so `(ones_count-2)*get_med2` is a shift-add table that reproduces the 32-bit unsigned wraparound for 0 and 1 (checked with 3.6 million trials). Escape2 can exceed 17 and takes the multi-cycle multiplier (16.7).
  - `slow_level` is decayed on every zero output, not only when `hybrid_bitrate` is set.
  - `update_error_limit` takes four cycles (`S_UPDATE_ERROR_LIMIT`, `_1B`, `_2`, `_3`). The last one holds only the `gw_exp2s` call; it took three place-and-route passes to isolate that shift chain.
- **Term pipeline (`gw_decorr_pipe`, `decorr_stage`, `gw_postproc_stream`; 8.1.1).**
  - **Lockstep slots:** the stages share a free-running phase counter. A stage clears its in-flight frame at the start of each call (`clr`), so a frame left over from an aborted call never reaches the next one, and the load never races with the slot logic.
  - **History form:** the generic terms keep the C model's circular history (read at m, written at (m + term) & 7, m + 1 per frame). The commit writes it back rotated, so committed entry 0 is the next source, as the older core leaves it.
  - **The critical path at 75 MHz** (Game Bub, WNS +0.272 ns): the history RAM's read-address mux (load / commit / processing) in front of the multiplier. If more margin is needed, the processing address can be selected without the load / commit state in the path.
  - **The first stage design** (history in flip-flop shift registers, three multipliers per stage) synthesised at about 57k LUTs and 164 DSPs in Yosys. Distributed RAM and a shared multiplier brought it to the figures in 7.1.1.
- **Fusion core (`gw_decorr_fusion_general3`).**
  - Per-stage state is held in flat arrays (address = stage*8 + index) and staged through eight registers per stage, so it maps to block RAM. Write ports sit in their own `always` blocks (16.5). A flip-flop fallback for `final_stage_buf` (4096 x 32) overflowed the ECP5-85F by about 80 %.
  - The nine cores share one buffer through `decorr_mem_arbiter`, so there is no per-stage copy. Only the seed pass and the final read-out remain. `core_sel` comes from the dispatch logic, because a core issues host loads while it is not busy, and it changes only while the older core is idle on the port.
  - `sample_count == 0` is a legal request. The pipeline is skipped, and the skip must go through `S_DONE` so that `busy` pulses for one cycle (16.3). Without the guard `last_raw_addr` wraps to all ones and the seed and read-out loops run 4096 iterations.
- **Sample-buffer ports.** `bram_sample_port` takes four clocks per 32-bit access and ignores addresses beyond its depth (the write is suppressed, the read returns 0 and `oor_sticky` latches). `sdram_sample_port` takes two 16-bit transactions per access and is only used when `SAMPLE_MEM` selects SDRAM.
- **Bit reader (`gw_bitreader`).** `byte_addr` and `end_byte_addr` are one bit wider than the RAM address. At full capacity a narrow counter wraps to 0 and the end-of-data check never fires, which is a real hang. The buffer address is `ring_base` + `byte_addr` (mod 4096), with `ring_base` latched at `start` (the circular windows, 7.2). Every position the decoder sees stays relative to the window.
- **SDRAM controller.** Burst length is 2 so a read's valid data lasts two cycles, which makes a one-cycle capture margin possible (16.1). The port contract is: hold `req` until `ready`; read data arrives in the same cycle; the next request may follow one cycle later; `wr_mask` is DQM (1 masks a byte). `RECOVER_CYCLES`, `REFRESH_CYCLES` and `INIT_WAIT_CYCLES` were written for 25 MHz and only gain margin at the current clock.
- **Top level.** `m5_top` LEDs: 0 PLL locked, 1 running, 2 playing (PLAY) or decoder busy (verify), 3 frame dropped, 4 UART error, 5 BLOCK_DONE flags or CONFIG refused, 6 overflow or underrun, 7 playback finished (PLAY) or stream done (verify). The `m4_*` files are the verify-only milestone and are kept for regression.


## 16.20 Blocks without decorrelation terms

A block of digital silence can have no terms (`num_terms` 0; block 0 of `cue_sheet.wv`: 4 payload bytes, mute limit 6). With no
terms the older core goes from the seed straight to the read-out (`S_NOTERMS`). Running stage 0 anyway would filter the block
with the configuration and history the previously decoded block left: invisible inside a file, but a wrong CRC or a mute as a
session's first block, depending on what played before. The term pipeline passes frames through stages beyond `num_terms` by
design. Case: `cueb1` then `cueb0`.

## 16.21 The run after an error

The entropy decoder keeps its error flag until its next start and clears it one clock after seeing the start. The older core's
sequencer therefore ignores the flag in the clock after it issues the start; otherwise it would see the previous run's error and
end the new run at once, so **the block after a damaged block** would decode wrongly, and a retried chunk would decode nothing.
The fuzz file `crash-9ccab...` (blocks 4 and 7) checks it.

## 16.22 Use Vivado for 75 MHz; openXC7 pitfalls

openXC7 release 2026-10-11, the release this project's open-source builds were made and tested with, does not time DSP48E1 or
RAMB36E1 output paths. Its 75 MHz builds therefore fail in placement-dependent ways, with no timing report to warn of it;
Vivado's timing shows those paths, which had to be split to meet 75 MHz. The 37.5 MHz open-source builds have enough margin and
are fine. Later openXC7 releases may time these paths; until one has been checked against Vivado's report, use Vivado for
75 MHz. openXC7 releases before
2026-10-11 can route a net through an unused, unconfigured BUFGCTRL, which passes nothing, so the net is constant on the board;
`check_bufg_passthrough.py` stops such a build.

## 16.23 Game Bub specifics

- **RX_TIMEOUT 0.5 s:** the firmware pauses between USB transfers for longer than the UART boards' 6.7 ms mid-frame timeout,
  which would abandon frames that are only delayed.
- **Retransmit timeout 500 ms on USB** (capability bit 9): frames queued in the USB path looked lost to a 40 ms timer.
- **The USB link's speed** is set by TinyUSB's transfer size: 64-byte CDC transfers give about 0.49 MB/s, 512-byte transfers about 0.79 MB/s.
- **Memory:** without PSRAM the heap is about 60 to 75 KB free while playing, largest block about 31 KB. The UI's software
  renderer takes a transient vector per glyph on screen that doubles as it grows, so a large folder list runs out of memory. Hence the
  15-entry pages and 18-character list names, and the rule: keep a redraw under 512 glyph records.
- **SD card reads:** a read cache in one block (8 KB `.wv`, 4 KB `.wvc`, 512 B peeks), a second window for small reads, and
  FatFS fast seek: without them DSD256 would read the card 2.7 times over and slow down with every backward seek.

## 16.24 Native DSD: checking the rate as well as the bits

`dsd_sink` takes its bit-clock divider from the frame tag (`rdata[65:64]`). Bit-exact checks on the pins cannot prove that: a
divider taken from the wrong bits plays every bit right at the wrong speed. So the testbench also measures the frame rate on the
jack pins (failing beyond 0.2 %), and `m5_host` prints the playback rate it measures from STATUS.

## 16.25 The term pipeline: why frame by frame

The older core runs each term over a whole chunk in turn, as if decorrelation had to be a batch algorithm. It need not be: term
t's output for frame k depends only on term t's own state and term t-1's output for frame k (section 7.1). Running frame by frame
through 16 lockstep stages hides decorrelation behind entropy decoding (luckynight 99.2 -> 67.4 clocks per frame; 61.5 with the
circular windows) and removes the per-term read-back. Distributed-RAM history and one shared multiplier per stage keep the
stages small (flip-flop history and three multipliers per stage would need about 57k LUTs in Yosys); the figures are in 12.2.

# 17. Source map

| Area | Files |
|---|---|
| Player core (`common/rtl/`) | `m5_core.v` (wiring, run gating, capabilities), `cfg_queue.v`, `m5_play.v` |
| Transport | `uart.v`, `uart_cdc_bridge.v`, `async_fifo.v`, `stream_frame_rx.v`, `stream_status_tx.v`, `stream_bd_tx.v`, `stream_samples_tx.v`, `stream_sample_fifo.v` |
| Buffering | `stream_byte_fifo_sd.v`, `stream_byte_fifo3.v`, `stream_desc_q.v`, `sdram_ctrl.v`, `sdram_byte_port.v` |
| PCM sequencer | `stream_decoder.v` |
| PCM decode core (`common/rtl/core/`) | term pipeline (default): `gw_decorr_pipe.v`, `decorr_stage.v`, `gw_postproc_stream.v`; shared: `gw_decoder_common.v`, `gw_bitreader.v`, `gw_postproc.v` (the older core's post-processing; the pipeline's `PP_STREAM = 0` option uses it too) |
| Older decode core (`common/rtl/core_old/`, only with `OLD_DECORR`: the ULX3S builds and sims, M4, `sd_tests.py --old`) | `gw_decorr_fusion_general3.v`, `decorr_term17.v`, `decorr_term18.v`, `decorr_term_neg1/2/3.v`, `decorr_generic.v`, `decorr_mono_term17/18.v`, `decorr_mono_generic.v`, `decorr_mem_arbiter.v`, `bram_sample_port.v`, `sdram_sample_port.v` |
| DSD (`common/rtl/dsd/`) | `stream_dsd.v`, `dsd_core.v`, `dsd_hfilt.v`, `dsd_pcm.v`, `dsd_pcm_rom.v` (generated), `dsd_sink.v` |
| Playback | `audio_ring.v`, `audio_sink5.v`, `i2s_tx_ce.v`, `audio_jack.v`, `crc32_frame.v` |
| ULX3S (`ulx3s/`) | `m5_top.v`, `ulx3s_v20.lpf`, `pll_*.v`, `build_m5.bat`, `run_m5_hw.py`, `sim_m5_tests.py`, `m5_top_tb.v`, `README_M5.md`; `m4/` (the earlier VERIFY milestone); `us2_test/` (the US2 link test: `us2_test_top.v`, `us2_soak_app.v`, `pll_25_48.v`, `usb_cdc/` (ulixxe, MIT), `us2_soak.c`, `sim/`) |
| Edge (`edge_a7/`) | `edge_a7_top.v`, `clocks_a7.v`, `edge_a7.xdc`, `btn_polarity.v`, `build_edge_a7.*`, `build_oss_a7.py`, `sim_edge_tests.py`, `edge_a7_top_tb.v`, `sim_prims_a7.v`, sweep / soak / BRAM test tops, `README_EDGE_A7.md` |
| Game Bub (`gamebub/`) | `fpga/rtl/gbwv_core.v`, `gbwv_sdcal.v`, `gbwv_fifo.v`, `fpga/chisel/WavPlayerCore.scala`, `fpga/gbwv.xdc`, `fpga/sim/sim_gbwv.py`, `firmware/src/wavplayer.rs`, `wavtags.rs`, `firmware/components/wavplayer/`, `patches/`, build scripts, `README.md` (CERN-OHL-S-2.0 / GPL-3.0) |
| Portable C (`common/c/`) | `m2_proto.h` (frames, CRCs, STATUS), `wv_stream_gen.c` + `wvgen.h`, `wvs.c` / `wvs.h`, `wv_desc.c`, `m5_player.c` / `.h`, `dsd_ref.c`, `dsd_hw.c`, `dsd_hb_coefs.h`, the tiny decoder (`unpack_cap.c`, `words.c`, `bits.c`, `metadata.c`, `float.c`, `wputils_cap.c`, `wavpack.h`) |
| PC (`host/`) | `m5_host.c`, `m2_sender.h`, `m2_serial.h`, `m2_fpga_model.h`, `m5_emu.c`, `m5_dev.c`, `wv_scan.c`, `build_host.*`, `snapshot.bat` |
| Reference decoders | `common/wvdec/wvdec.c`, `common/wvdec-rs/` |
| Simulation (`common/sim/`) | `gen_m5_cases.py`, `cases.py`, `sd_tb.v` / `sd_tests.py`, `decorr_stage_tb.v` / `decorr_stage_vec.c`, `verify.py`, `difffuzz.py`, `dsdfuzz.py`, `dsddmg.py`, `sim_dsd_core.py`, `sim_dsd_pcm.py`, `sdram_model.v`, FIFO benches |
| Formal | `common/formal/` (`run.py`, `.sby` files) |
| Tools (`common/tools/`) | test-file and damage makers (`make_corrupt.py`, `corrupt_dsd.py`, `mk_gapwv.py`, `mk_silence.py`, `mk_gapless.py`, `mk_wvc_testfiles.py`, `make_many_wv.py`, `make_worst_case_wav.py`, `mkdsf.c`), filter / ROM generators (`dsd_hb_design.py`, `dsd_pcm_gen.c`), checkers (`dsd_check.c`, `dsd_hwcheck.c`, `wvc_check.c`, `wp1check.c`, `cdc_check.py`, `vivado_cdc_check.py`), `wvs_mutfuzz.c` |

# 18. Future work

Possible next steps, none of them needed for what works today: a deeper look-ahead for short-block files (descriptors in a byte
ring), cue-sheet tracks, fades, a level meter, error concealment for damaged blocks, a multichannel downmix, more decoder speed
(an overlapped window copy, a double-buffered read-out, a wider bit reader), the Edge jack's quality and link speed, DSD256 on
the Tang Console (a 75 MHz build), and the ULX3S player over its US2 port (the link test works at 954 kB/s).

# Appendix A. STATUS (type 0x81, 96 bytes; 80 without FIFO 2)

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | expected_seq |
| 2 | 1 | flags: bit 0 dropped a frame since the last STATUS; bits 1..7 from the top level (receive overflow, transmit overflow, framing error, PLL locked, ...) |
| 3 | 4 | consumed: FIFO 1 bytes the decoder has taken (cumulative, from the RESET preload, wraps) |
| 7 | 4 | descs: descriptors taken from the queue (cumulative, wraps) |
| 11 | 1 | state: 0 idle, 1 running, 2 paused, 3 end of stream seen |
| 12 | 4 | fifo_fill: FIFO 1 bytes buffered (stage + ring + front) |
| 16 | 4 | data_crc: CRC-32 of all decoder output words (raw) |
| 20 | 4 | {blocks_bad u16, blocks_done u16} |
| 24 | 4 | frames_ok |
| 28 | 4 | frames_bad |
| 32 | 4 | drop_seq |
| 36 | 4 | drop_ovf |
| 40 | 4 | consumer frames (played) |
| 44 | 4 | consumer CRC |
| 48 | 4 | underruns |
| 52 | 2 | ring level (frames) |
| 54 | 2 | ring minimum (until the stream ends) |
| 56 | 1 | play flags: bit 0 play mode, 1 CONFIG accepted, 2 CONFIG refused, 3 playing, 4 consumer done, 5 stream finished, 6 ring overflow, 7 total known |
| 57 | 1 | step[31:24] |
| 58 | 1 | bits |
| 59 | 1 | channels |
| 60 | 4 | frames pushed into the ring |
| 64 | 4 | work_clks: clocks the decoder spent working since RESET (wraps; the host unwraps) |
| 68 | 4 | max_chunk_clks: the longest decode of one chunk |
| 72 | 4 | capabilities: bit 0 DSD decoder, 1 native DSD, 2 silence descriptors, 3 frame window, 4 buffer CRC, 5 BLOCK_DONE diagnostics, 6 chunk retry, 7 DSD256, 8 FIFO 2 (`.wvc`), 9 USB link, 10 microSD card reader, 11 gamepads (STATUS 100 bytes), 12 Latin-1 text terminal (TEXT: 0xA0..0xFF printable, 0x02 / 0x03 inverted on / off; the Tang standalone player), 13 HDMI audio (IMAGE command 3 m: 0 HDMI with audio, 1 HDMI picture only, 2 DVI; command 4 r: the screen's audio rates, bit 0 32 ... bit 6 192 kHz), 14 EDID window (STATUS 104 bytes, [100:103] = {flags: valid, hot plug, pins swapped, HDMI rate divider (2 bits), generation (3 bits); byte index; two EDID bytes}) |
| 76 | 4 | buffer CRC: FIFO 1 bytes as they leave the buffer memory (raw CRC-32) |
| 80 | 4 | consumed2: FIFO 2 bytes taken |
| 84 | 4 | FIFO 2 fill |
| 88 | 4 | data2_crc: the decoder's CRC of the FIFO 2 bytes it took |
| 92 | 4 | buffer 2 CRC |
| 96 | 4 | gamepads (capability bit 11, the Tang standalone player): bits 9:0 the left USB-A port's buttons (up, down, left, right, A, B, X, Y, select, start from bit 0), bit 10 a gamepad there; bits 25:16 / 26 the right port. A STATUS goes at once when the word changes. |

# Appendix B. BLOCK_DONE (type 0x82, 32 bytes)

| Offset | Field |
|---|---|
| 0 | block index (from the descriptor) |
| 4 | flags: 0x01 CRC mismatch, 0x02 core error, 0x04 muted / undecodable, 0x08 bad descriptor, 0x10 hang (watchdog), 0x20 silence descriptor, 0x40 a chunk was retried, 0x80 decoded lossless with `.wvc` |
| 8 | the CRC the hardware computed |
| 12 | frames (PCM) or DSD bytes per channel (DSD) |
| 16 | header CRC: CRC-32 of the descriptor bytes the decoder loaded (120 + 80 x terms, + 32 with `.wvc`); 0 for DSD |
| 20 | mute position (frame in the block; FFFFFFFF = not muted) |
| 24 | the sample value that caused the mute |
| 28 | first-chunk copy CRC: the first min(payload, 4096) bytes copied into the core |

The frame's sequence field counts BLOCK_DONE frames since the RESET. Older bitstreams send 16 bytes (offsets 0 to 15).

# Appendix C. CONFIG (type 0x01, 16 bytes)

| Byte | Field |
|---|---|
| 0 | version (1) |
| 1 | mode: bit 0 play, bit 1 VERIFY (output to SAMPLES frames instead of the audio path) |
| 2..5 | sample rate u32 (DSD: the PCM output rate, or for native DSD the word rate) |
| 6 | bits per sample (8 / 16 / 24 / 32; DSD: 24, native 32) |
| 7 | words per frame (1 mono, 2 stereo; 0 or more than 2 = refused) |
| 8 | flags: bit 0 float, bit 1 int32-special (both refused), bit 2 DSD, bit 3 native DSD |
| 9 | DSD multiplier log2 (2 DSD64, 3 DSD128, 4 DSD256) |
| 10 | half-band plan: (first stage << 4) \| number of stages; bit 6 = the 1411.2 kHz stage first |
| 11..15 | 0 |

# Appendix D. Glossary

**Audio frame:** one sample for every channel. **Block:** a WavPack block. **Capability:** a bit in the STATUS capability word.
**Chunk:** the part of a block decoded in one core call (512 frames by default). **Credit:** the bytes or descriptors the host
may still send. **Descriptor:** a BLOCK frame's payload. **Decode core:** the module that decodes one chunk: `gw_decorr_pipe`
(the term pipeline) or `gw_decorr_fusion_general3` (the old "fusion core", `OLD_DECORR`). **Device builder:** the frame builder
that needs no decoding (`wvs.c`). **FIFO 1 / FIFO 2:** the compressed-data buffers for the main and the correction bitstream.
**Go-back-N:** resending from the first frame not acknowledged. **Medians:** the entropy decoder's adaptive state. **NCO:** the
phase accumulator that makes the sample-rate enable. **Segment:** tracks joined into one gapless stream. **Slot:** the term
pipeline's 4-clock period, one frame per stage. **Stage:** one term's hardware in the pipeline (`decorr_stage`). **Term:** one
decorrelation pass. **Virtual consumer:** the counter and CRC that behave like a DAC.
