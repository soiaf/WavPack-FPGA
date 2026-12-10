# wvdec: the FPGA player's WavPack decoder in one C file

`wvdec.c` turns a `.wv` file into a `.wav` file (or, for DSD, a `.wav` or a `.dsf`), using the same steps, in the same order,
with the same arithmetic as the WavPack FPGA player. It is also the source of the Rust port (`common/wvdec-rs`): everything the player does is gathered in
one place, with no hidden global state and explicit integer widths, so it can be translated function by function.

```
cc -O2 -o wvdec common/wvdec/wvdec.c -lm             (Linux / macOS)
cl /O2 /D_CRT_SECURE_NO_WARNINGS wvdec.c            (Windows: from the x64 Native Tools prompt, with /O2)

wvdec song.wv                      PCM file           -> song.wav (with song.wvc next to a hybrid song.wv: lossless)
wvdec song.wv                      DSD file           -> song.wav, 44.1 kHz 24-bit PCM, made the way the FPGA makes it
wvdec --dsd-pcm 88200 song.wv      DSD file           -> song.wav at 88.2 kHz (44100, 88200 or 176400)
wvdec --dsf song.wv                DSD file           -> song.dsf, the DSD bits themselves (native DSD)
wvdec song.wv out.wav              any                -> the name given
```

Other options: `--no-wvc` (ignore the correction file), `--chunk N` (frames per decoder chunk, 512 as the player),
`--words FILE` (also write the FPGA's output word stream, for checking), `-q` (no report). Exit code 0 clean, 1 decoded with
errors (CRC mismatches, damaged blocks), 2 not decodable.

## What it does, in the player's order

| Section of `wvdec.c` | Where it is in the player |
|---|---|
| 4 block scan and the player's checks (version 4.02 to 4.10, truncated blocks, index jumps, gaps as silence, mono / stereo changes) | host: `common/c/wvs.c` (Game Bub), the PC tools |
| 5 block set-up from the metadata: terms, weights, sample history, medians, hybrid profile, int32 / float info | host: the tiny decoder's `unpack_init`, packed into the descriptor |
| 6 the matching `.wvc` block, its noise-shaping state, its CRC | host: `wvc_attach` / `wvc_pair` |
| 7 bit reader: the payload, then 0xFF | core: `gw_bitreader.v`, the sequencer's 0xFF padding |
| 8 entropy decoder (medians, zero runs, escapes, hybrid error limit, the correction values) | core: `gw_decoder_common.v` |
| 9 decorrelation, one term over the whole chunk at a time | core: the nine `decorr_*.v` cores |
| 10 post-processing: joint stereo, correction + noise shaping, mute check, CRC, int32 / float fix-ups, shift | core: `gw_postproc.v` |
| 11 chunks of 512 frames from each block's start; a chunk that needs more than the 4096-byte window is decoded again with half the frames (to 64); after a mute the rest of the block is zeros; the block CRC | `stream_decoder.v` |
| 12 DSD block decoding (raw, fast, high modes) with the hardware's muting rules | `dsd_core.v` (C model `common/c/dsd_hw.c`) |
| 13 DSD to PCM: WavPack's fs/8 table decimator, then 0 to 4 half-band /2 stages, 24-bit | `dsd_pcm.v` (C model `common/c/dsd_ref.c`) |
| 14 output: WAV, DSF, the FPGA's word stream | the playback side (`m5_play.v`, `stream_dsd.v` native packing) |

Where the RTL and the C models would differ only on input that is already garbage, `wvdec` does what the RTL does:
- the decorrelation product is always exact (64-bit) and the term 17 / 18 prediction is not wrapped to 32 bits;
- shifts of 32 or more give 0 (or the sign), as in Verilog;
- the mute check uses the core's 32-bit absolute value;
- a chunk that runs past the end of its padded window is muted.

## What comes out

- **PCM:** the decoder's values, in the file's own container: 8-bit unsigned, 16, 24 or 32-bit.
  - 32-bit float files come out as clipped 24-bit integers, as on the FPGA.
  - 32-bit integer files: the extended-bits stream (`ID_WVX_BITSTREAM`) is not decoded, as on the FPGA.
  - Files with more than two channels: the first pair only.
  - Mono stays mono. The player duplicates it to both outputs, but that is playback, not decoding.
- **DSD as PCM:** 24-bit at 44.1, 88.2 or 176.4 kHz, from DSD64, DSD128 or DSD256.
- **DSD as DSF:** Sony DSF.
  - Bits least significant first, 4096-byte blocks per channel, the last block padded with zeros, which is the layout `wvunpack --dsf` writes.
  - DSF is the usual native DSD file. DSDIFF (`.dff`) is the other one; it could be added (it stores the bytes as they are), but it is not supported now.
- **Damage:**
  - A damaged block is silent from the chunk where it went wrong. PCM gives zeros; DSD gives 0x55, the byte the core plays for a muted frame.
  - CRC mismatches are counted.
  - Gaps in the block numbering, up to 60 s, are filled with silence: PCM zeros, DSD 0x69.
  - A truncated block, or an index that jumps more than 60 s or goes backwards, ends the decoding there, as on the player.

## How it was checked (`test_wvdec.py`)

`python3 common/wvdec/test_wvdec.py DIR ...` builds `wvdec` and the checking generator (`common/c/wv_stream_gen.c`, the model
the RTL is verified against bit for bit, in simulation and on the boards). For every file it compares wvdec's word stream with
the generator's expected FPGA output (`--play`; `--wvc`; `--dsd-rate R` / `--dsd-native`). The WAV and DSF files were also
compared with `wvunpack` 5.9.0.

Results: 1,853 runs of the replay, test and damaged-file corpora plus 720 worst-case runs identical to the FPGA's output; WAV / DSF sample data identical to `wvunpack` 5.9.0 (float files excepted: they come out as 24-bit integers, as on the FPGA); no undefined behaviour under UBSan.

## Speed

DSD is a lot more work than PCM: DSD128 is 5.6 million bits per second per channel. In high mode every bit is one range-coder
step plus a filter update. Measured with gcc -O2 on the build machine, for a 94 s DSD128 file:

| Mode | To DSF | To 44.1 kHz WAV |
|---|---|---|
| fast | 6 s | 9 s |
| high | 13 s | 16 s |

`wvunpack` takes 15 s of CPU time on the high-mode file. Fast mode is about 3x slower than `wvunpack`, because wvdec looks up each byte the way the hardware does: an 8-step binary search with multiplies, where libwavpack uses a lookup table.

Build with optimisation (`/O2` for cl): without it MSVC's code is several times slower. In the 32-bit (x86) prompt, every 64-bit multiply also becomes a library call, and the decimator and the fast-mode search are full of them. Use the x64 Native Tools prompt.
