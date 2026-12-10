# Hardware verification on the ULX3S: every decoded sample back to the PC

The PC streams a test file (descriptors + compressed bytes) to the FPGA over the M2 link (the same frames as the player); the FPGA decodes it with the
real core and sends the **decoded samples and a BLOCK_DONE record per block back**; `m4_host` compares every returned word
with what the C reference decoder produced. PASS = bit-exact, zero BLOCK_DONE mismatches, FPGA output CRC equal.

    PC (m4_host) --BLOCK/DATA--> uart_cdc_bridge -> frame_rx -> byte FIFO (64 KB) + descriptor queue
                                                                  -> stream_decoder (sequencer + decoder core)
                                                                  -> sample FIFO (4096 words, BRAM)
    PC <--SAMPLES 0x83 / BLOCK_DONE 0x82 / STATUS 0x81-- tx arbiter <-- samples_tx / bd_tx / status_tx

This build checks the decoder itself, not real-time playback: the uplink limits it to about 75,000 words a second. It is
simulated at pin level (15 cases, a RESET replay, preloaded counters); `m4_emu.c` is a software board for testing `m4_host`
without hardware. The real-time player is `ulx3s/README_M5.md`.

## New uplink frames (FPGA -> PC), same framing as everything else: A5 | type | seq u16 | len u16 | payload | CRC16
* **0x83 SAMPLES**: payload = word_index u32 (index since RESET of the first word) + n words (u32 LE, n <= 128, len = 4+4n).
  seq counts SAMPLES frames since RESET. Sent when 64 words wait, or after 1 ms for fewer.
* **0x82 BLOCK_DONE**: 16 bytes: block_index, flags (bit0 CRC mismatch, 1 core error, 2 muted, 3 bad descriptor, 4 hang), crc, frames.
* **0x81 STATUS** unchanged, except: data_crc = CRC-32 of all output words; desc_crc = {blocks_bad[15:0], blocks_done[15:0]};
  flags byte bit 6 = BD queue overflow, bit 7 = sample FIFO overflow (both must stay 0).
* One transmit port, three senders, arbitrated per whole frame (STATUS > BLOCK_DONE > SAMPLES). A RESET never cuts a frame in half;
  the PC ignores everything received before the RESET confirmation.
* There is **no retransmission on the uplink**. A lost/corrupt SAMPLES frame fails the case with a clear message (USB serial is
  expected to be error-free; 10 M bytes passed in the loopback test). Backpressure is automatic: the decoder only starts a chunk when
  the sample FIFO has room, so a slow uplink slows decoding but never loses samples.
* The uplink limits the speed: 3 Mbaud = ~300 kB/s = ~75 k words/s (stereo 44.1 kHz needs 88 k words/s), so this is not real time.

## 1. Make the test cases (Visual Studio Developer Command Prompt: needs cl + python)
    python common/tools/make_corrupt.py C:\wv                 (once: damaged copies of 3 files -> wv_corrupt\, tests mute/CRC paths)
    python ulx3s/m4/gen_m4_cases.py --wv C:\wv            (15 short cases -> t\)
    python ulx3s/m4/gen_m4_cases.py --wv C:\wv --full     (whole files, every block -> full\; ~100 MB of text, takes a minute)
    cl /O2 /D_CRT_SECURE_NO_WARNINGS ulx3s\m4\m4_host.c   (-> m4_host.exe)
`--maxblocks N` limits the number of blocks per file for --full.

## 2. RTL simulation (OSS CAD Suite shell: iverilog)
    python ulx3s/m4/sim_m4_tests.py              (all 15 cases, ~1-2 min each; or give case names)
Each case is played through `m4_top` with a bit-level 3 Mbaud UART and checked frame by frame. Expect `ALL PASS`.
Extra checks (see m4_top_tb.v): `+reps=2` replays the stream (RESET restart), and
`python common/tools/rebase_stream.py t\mono.stream.hex t\mono_rb.stream.hex` + `+strm=` plays it with the sequence numbers and
counter preloads that m4_host uses.

## 3. Build the bitstream  (OSS CAD Suite shell: `ulx3s\m4\build_m4.bat`, or `build_m4.bat prog` to program the board too)
Top = `m4_top`, with the player's constraints (`ulx3s/ulx3s_v20.lpf`). Files:
    m4_top.v m4_core.v stream_decoder.v stream_frame_rx.v stream_byte_fifo3.v stream_desc_q.v stream_status_tx.v
    stream_sample_fifo.v stream_samples_tx.v stream_bd_tx.v uart.v async_fifo.v uart_cdc_bridge.v pll_25_24_37p5.v common\rtl\core\*.v
(not m4_top_tb.v / pll_stub_for_sim.v). Parameters worth knowing: FIFO_AW=16 (64 KB input FIFO), SF_AW=12 (4096-word sample FIFO; must be >= the largest chunk's
output words - chunk_frames*2 for stereo, so 512-frame chunks use 1024), NS_LOG2=2 (4 descriptors).

## 4. Run on the board (FTDI latency timer = 1 ms!)
    python ulx3s/m4/run_m4_hw.py COM4            all short cases
    python ulx3s/m4/run_m4_hw.py COM4 s12 c12             selected
    python ulx3s/m4/run_m4_hw.py COM4 --full              whole files (several minutes; the uplink is the bottleneck)
    python ulx3s/m4/run_m4_hw.py COM4 -- --flip 1e-5 --drop 1e-5 --rto-ms 15      same, with faults injected on the PC->FPGA link
(or call `m4_host COM4 t\s12 t\st16 ...` directly; `m4_host --uplink dump.hex t\s12` checks a recorded uplink dump offline.)
Expect `M4 PASS <case>` per case and `M4 ALL PASS`. c12 / cstA / cstB / chyb are the corrupted files: for them PASS means the FPGA
muted exactly like the C decoder (BLOCK_DONE flags 0x04, zeros afterwards, same words).
LEDs: 0 PLL locked, 1 running, 2 decoder busy, 3 a frame was dropped, 4 UART error, 5 a block finished with flags != 0
(expected for the corrupted files), 6 an overflow occurred (must stay off), 7 end of stream and everything done.

## 5. Failure messages
* `N output words differ (first at word W ...)` - a decoder bug; the case name and W locate it.
* `... never arrived (uplink loss ...)` / `uplink frames failed their CRC` - the FPGA->PC link lost data: check the cable/FTDI settings, rerun.
* `FPGA output CRC ...` but all words equal - uplink dropped words you did not notice; or CRC logic.
* `TIMEOUT ...` shows how far the case got (acked frames, words, BLOCK_DONE records).
* `BLOCK_DONE n mismatch` - flags/crc/frames differ from the C decoder.

## 6. Files
RTL: m4_top, m4_core (the stream decoder + sample sink + arbiter), and from common/rtl: stream_sample_fifo, stream_samples_tx,
stream_bd_tx, stream_status_tx, stream_decoder, stream_frame_rx, stream_byte_fifo3, stream_desc_q, core\. Tools: m4_host.c, m4_emu.c
(Linux software FPGA for testing m4_host), host/m2_*.h, common/c (C stream generator), *.py.
