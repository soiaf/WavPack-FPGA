# Tang Console 138K: the player's FPGA build

This folder builds the WavPack player for the Tang Console 138K: the whole player from `common/rtl` with a Tang board layer
(`tang_m5_top.v`). It makes two bitstreams from the same top level:

| Build | Output | What it is |
|---|---|---|
| Standalone (`set STANDALONE=1`) | `impl\pnr\tang_player.fs` | the player that reads a microSD card, with HDMI picture and sound, USB gamepads and the BL616 firmware in `../player_fw` |
| PC-streamed (default) | `impl\pnr\tang_m5.fs` | the decoder fed by `m5_host` on a PC over USB, sound on a Pmod DAC only |

How to set up and use the standalone player is in `../README.md`. This file describes the FPGA side.

## Building

The DDR3 IP must be generated once first (`../ddr3_test/README.md`, step 1); the standalone build needs it, and the PC-streamed
build falls back to a 64 KB block-RAM buffer without it. Then, in a Windows command prompt in this folder:

    set STANDALONE=1                         (leave out for the PC-streamed build)
    C:\Gowin\Gowin_V1.9.11.03_Education_x64\IDE\bin\gw_sh.exe build.tcl > build_log.txt 2>&1

A build takes tens of minutes. The log's first lines say which build and which stream buffer it made. For timing and resources,
see `impl\pnr\tang_m5.tr.html` (the maximum frequency per clock) and `impl\pnr\tang_m5.rpt.html`.

The builds target FPGA version B (GW5AST-LV138PG484AC1/I0, `-device_version B` in `build.tcl`).

Environment variables read by `build.tcl`:

| Variable | Default | |
|---|---|---|
| `STANDALONE` | 0 | 1: the standalone player |
| `BUF` | `ddr3` if the DDR3 IP is generated, else `bram` | the stream buffer: 4 MB rings in DDR3 and 32 block slots, or 64 KB of block RAM and 4 slots (host `--bram`) |
| `PLACE_OPT`, `ROUTE_OPT` | 3, 2 | Gowin's place and route options. These are the settings that route this design; others (place 0 to 2, route 0 / 1) left hundreds of nets unrouted in some builds |
| `IOREG` | 1 | registers in the I/O blocks |
| `RUN` | `all` | `pnr` to rerun place and route only |
| `DEFINES` | none | extra defines, for example `NO_HDMI` (standalone without the screen) |
| `CSTX` | none | extra constraint files from `cst_exp/`, for routing experiments |
| `PLL_INIT` | 0 | 1: use Gowin's `pll_init.v` helper for the DDR3 PLL (not needed: its static settings work) |
| `SHOW_WARN`, `REPLICATE` | 1, unset | Gowin's show_all_warn and replicate_resources options |

### Settings (`tang_m5_top.v` parameters)

| Parameter | Default | |
|---|---|---|
| `MAIN75` | 0 | 37.5 MHz main clock, DSD up to DSD128. 1 (75 MHz, for DSD256) does not meet timing on this chip |
| `LINK_USB` | 1 (PC-streamed), 0 (standalone) | 1: USB full speed on the FPGA USB-C port; 0: the BL616's UART |
| `UART_BAUD` | 10 Mbit/s (standalone), 2 Mbaud | the standalone link to our BL616 firmware; 2 Mbaud for a test build through Sipeed's BL616 USB bridge |
| `SD_FIFO`, `NS_LOG2` | set by `BUF` | the stream buffer and the number of block slots |

## The board layer

**Clocks.** One PLL (`pll_main.v`, VCO 1200 MHz) makes the 37.5 MHz main clock, the 60 MHz UART clock and the 48 MHz USB clock.
Two audio PLLs make the two sample-rate families: `pll_aud45.v` 45.161 MHz (+64 ppm) for 44.1 kHz and its multiples, and
`pll_aud49.v` 49.153 MHz (+11 ppm, fractional divider) for 48 kHz and its multiples. `clk_mux_gf.v` switches between them
without glitches (GowinSynthesis has no clock-mux primitive), and the DAC gets MCLK = audio clock / 2, so every rate from 32 to
192 kHz is an exact division (128, 256 or 512 x LRCK, the CS4344's modes). The DDR3 controller has its own PLL
(`../ddr3_test/pll_ddr3_400.v`), and the standalone build makes the HDMI clocks (25 and 125 MHz) with a fourth.

The audio PLLs' lock signals can flicker while the music plays on, so the player is reset only by the first lock (`lock_aud`
holds once both have been locked for 1.3 ms); the flickers are counted in STATUS for diagnosis.

**Stream buffer.** `common/rtl/ddr_phys_bridge.v` connects the two stream buffers (the `.wv` and `.wvc` streams, 4 MB rings
each) to the DDR3 controller's user interface on its 100 MHz clock: one transaction at a time, a 32-byte burst read per miss
with a one-line read cache per channel, writes as one word under a byte mask. It moves about 5.7 MB/s out while 3.6 MB/s come
in, far more than the link needs.

**Links.** The PC-streamed build uses `common/rtl/usb_cdc_bridge.v`: a USB full-speed CDC device (the ulixxe core at 48 MHz) on
the USB-C port marked FPGA (D+ J19, D- H19, pull-up control M17). Windows shows a "USB Serial Device" (VID 1209, PID 0001) with
its built-in driver, and the link carries about 0.88 MB/s. The standalone build talks to our BL616 firmware on its UART1 at
10 Mbit/s instead; Sipeed's own BL616 USB bridge passes only 115200 and 230400 baud, too slow for a stream.

**Card.** In the standalone build the FPGA reads the microSD card itself (`common/rtl/sd_ref.v`, SPI at 9.4 MHz, about
1 MB/s): the BL616 says which card sectors hold each block, and the audio data never crosses its UART.

**DAC.** The I2S signals (and MCLK) are driven on both PMOD connectors; a Pmod I2S2 goes on PMOD1, the connector on top as you
face the board.

**Screen (standalone).** An 80 x 30 text screen at 640 x 480 over HDMI:
* `text_frames.v` and `../bl616_link/text_term.v` show the firmware's TEXT frames, with cursor moves, inverted text and the
  ISO 8859-1 character set (`font8x16.v`);
* `cover_frames.v` keeps a 120 x 120 RGB565 album cover in block RAM from the firmware's IMAGE frames and shows it doubled over
  the text;
* `../bl616_link/hdmi_tx.v` sends HDMI with audio: audio clock regeneration, 2-channel 24-bit audio sample packets (32 to
  192 kHz), and the AVI and Audio InfoFrames. The AVI InfoFrame asks the screen not to overscan. The audio samples are taken
  back from the I2S the DAC gets, so HDMI and the DAC play together. The pixel clock is the 125 MHz serial clock divided by 5,
  which keeps the two in step;
* `ddc_edid.v` reads the screen's EDID over DDC (after configuration, on each hot-plug and every 2 s while a read fails; it
  finds which pin is the clock by itself) and passes it to the firmware in STATUS;
* `../bl616_link/hdmi_dec.v` halves or quarters the HDMI audio rate for a screen that does not take the file's rate (a 127-tap
  half-band filter, two stages); the DAC keeps the file's own rate.

**Gamepads (standalone).** The two bottom USB-A ports (usb1 D+ H13 / D- G13, usb2 D+ M15 / D- M16) each have one of
nand2mario's low-speed USB HID hosts (`common/rtl/usb_hid_host/`, Apache-2.0), on the UART clock with a 12 MHz clock enable.
A pad counts as present when D- has not been low for 1 ms; the buttons reach the firmware in STATUS, and a STATUS goes at
once when they change (at most every 2 ms).

**Keys.** On the PC-streamed build S0 held resets the player and S1 toggles a 1 kHz test tone; the DAC beeps for 1 s at
power-up. The standalone build ignores both keys: they pick up noise while a gamepad is in use.

**GowinSynthesis notes.** `gowin_defines.v` defines `SYNTHESIS` (GowinSynthesis does not, and `common/rtl` keeps simulation-only
code under it) and `GOWIN`. This GW5A has no LUT RAM, so the large arrays that other boards keep in distributed RAM are read
through a register here and carry `syn_ramstyle = "block_ram"` under `` `ifdef GOWIN ``.

## Resources

The standalone build is close to full: about 55 % of the logic, 98 % of the block RAM (330 of 340) and every primary clock line.
A new clock domain or a large memory would need room made first; that is also why the album cover stays at 120 x 120. Timing
is met on every clock at 37.5 MHz.

## Simulation

| Command | What it checks |
|---|---|
| `python sim/run_player_sim.py` | the standalone build at its pins: a BL616 stand-in sends TEXT frames and reference streams, a card model serves the card; consumer frames and CRC, BLOCK_DONE records, sector data, the text on the screen, STATUS and the capability bits |
| `python sim/run_usb_sim.py [--ddr3]` | the PC-streamed build with a USB host model: enumeration, STATUS frames, a PING |
| `sim/tb_cover_frames.v`, `sim/tb_ddc_edid.v`, `sim/tb_clk_mux_gf.v` | the cover memory, the EDID reader (EEPROM model, both pin orders, hot plug, no screen), the clock switch (random switching, no short pulses) |
| `../bl616_link/sim/tb_text_term.v`, `tb_hdmi_dec.v` + `check_hdmi_dec.py`, `check_hdmi.py` | the terminal, the rate divider (bit-exact against the Python model) and the HDMI packets |
| `common/sim/ddr_bridge_rand_tb.v`, `ddr_bridge_thr_tb.v` | the DDR3 bridge against a user-interface model with random stalls, aborts and resets; its throughput |
| `python edge_a7/sim_edge_tests.py --ddr` (repository root) | full playback cases through the DDR3 bridge instead of the SDRAM |

`sim/pll_sim.v` and `sim/ddr3_ip_sim.v` are behavioural stand-ins for the Gowin PLLs and the DDR3 IP.

## Board results

* The PC-streamed build plays every PCM file tested and DSD128 over USB, bit-exact with 0 underruns, through the Pmod I2S2. A
  3 s stop of the sender during a 44.1 kHz file is covered by the DDR3 buffer. The densest DSD128 files need `m5_host --device`,
  because the PC's own checking decode is slower than real time for them.
* The standalone build plays PCM up to 192 kHz, hybrid files with their `.wvc` and DSD64 / DSD128, gapless, over HDMI and the
  DAC at once. EDIDs were read correctly from four screens. One LG TV still overscans in spite of the InfoFrame; its own
  picture-size setting fixes it.
* DSD256 does not play: it needs the 75 MHz decoder.

## Test tools

`uart_listen.py COMx` shows whether the board's STATUS frames reach the PC over a serial port, and `uart_sweep.py` tests which
rates a serial bridge passes (with test builds that define `UART_HELLO` or `UART_SWEEP`). The defines `NO_CORE`, `NO_MAINPLL`,
`NO_UART` and `SDRAM_Z` strip the design down for bring-up tests.
