# wvdec (Rust): the FPGA player's WavPack decoder

A port of `common/wvdec/wvdec.c` to Rust: the same decoding, the same options, the same output files and the same report.
It uses only the standard library and needs no crates.

```
cargo build --release                 (Windows, Linux, macOS; the program is target/release/wvdec[.exe])

wvdec song.wv                         PCM -> song.wav (with song.wvc next to a hybrid song.wv: lossless)
wvdec song.wv                         DSD -> song.wav, 44.1 kHz 24-bit PCM as the FPGA makes it
wvdec --dsd-pcm 88200 song.wv         DSD -> PCM at 88.2 kHz (or 176400)
wvdec --dsf song.wv                   DSD -> song.dsf (native DSD)
```

Other options: `--no-wvc`, `--chunk N`, `--words FILE` (the FPGA's output word stream), `-q`. Exit code 0 clean, 1 decoded
with errors, 2 not decodable. What the output is, and how each step corresponds to the player and the RTL, is in
`common/wvdec/README.md`.

## Modules (the C file's sections, in the player's order)

| Module | C section | Player / RTL |
|---|---|---|
| `blocks.rs` | 4 block scan | host (`wvs.c`) |
| `setup.rs` | 5 block set-up from the metadata | host: the descriptor (`unpack_init`) |
| `wvc.rs` | 6 the matching `.wvc` block | host |
| `bits.rs` | 7 bit reader | `gw_bitreader.v` |
| `words.rs` | 8 entropy decoder | `gw_decoder_common.v` |
| `decorr.rs` | 9 decorrelation | the `decorr_*.v` cores |
| `seq.rs` | 10 post-processing, 11 the core on a chunk and the chunk sequencer | `gw_postproc.v`, `stream_decoder.v` |
| `dsd.rs` | 12 DSD block decoder | `dsd_core.v` |
| `dsdpcm.rs` | 13 DSD to PCM | `dsd_pcm.v` |
| `out.rs` | 14 WAV, DSF, the word stream | |
| `defs.rs`, `tables.rs` | 1 to 3 | |
| `main.rs` | 15 options, the PCM and DSD file loops | |

All the arithmetic that wraps in the hardware wraps here explicitly (`wrapping_*`, 32-bit registers as `u32` / `i32`). The
debug build panics on any other integer overflow, and the whole test corpus runs through it without one.

## Checked

`python3 common/wvdec-rs/compare.py [--debug] DIR ...` runs the C and the Rust programs on every file and mode, and compares
them byte for byte: the output file, the FPGA word stream, the exit code and the report.

Results:
- **3,370 of 3,370 runs identical (release build).** The corpus:
  - the replay PCM and DSD sets in every mode;
  - `pcm_large`;
  - the test files, `.wvc`, fuzz and damaged files;
  - the 370 worst-case files.
- **918 of 918 identical in the debug build:** PCM and DSD 44.1 kHz / native, with no overflow panic.
- **Large files:** a 94 s DSD128 file (fast and high mode, WAV and DSF), the 192 kHz worst-case file and `stranded.wv` are identical. The Rust version is as fast as the C one on DSD and faster on PCM.

The C version itself is checked against the FPGA by `common/wvdec/test_wvdec.py`, so the Rust version is too.
