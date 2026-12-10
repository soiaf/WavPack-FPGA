# Tang Console 138K: BL616 link tests and the HDMI modules

The standalone player uses the board's BL616 microcontroller as its file and menu processor. This folder holds the tests that
established how the BL616 and the FPGA work together, and the screen and HDMI modules the player shares with them:

| File | Used by | What it is |
|---|---|---|
| `text_term.v`, `font8x16.v` | player, tests | 80 x 30 text screen: cursor moves, inverted text, ISO 8859-1 glyphs (rendered from DejaVu Sans Mono) |
| `dvi_tx.v` | player, tests | 640 x 480 TMDS output with OSER10 / ELVDS_OBUF |
| `hdmi_tx.v` | player, HDMI audio test | HDMI with audio: data islands, audio clock regeneration, audio sample packets, AVI and Audio InfoFrames |
| `hdmi_dec.v` | player | halves or quarters the HDMI audio rate for screens that do not take the file's rate |
| `pll_link.v` | player, tests | the 25 / 125 MHz HDMI clocks |
| `uart_rt.v` | tests | UART at a rate set at run time (120 MHz clock) |
| `link_test_top.v`, `fw/` | test 1, 2 | secondary boot and UART speed |
| `fw_sd/`, `sd_probe.v` | test 3 | the microSD card from the BL616's side, and a probe of it from the FPGA's side |
| `sd_link_top.v`, `fw_sdlink/` | test 3b | the card read by the FPGA and served to the BL616 |

`fw_sdlink/fatfs` is the FatFs the player firmware uses (read only, exFAT, long names, fast seek).

## What the tests established

1. **Secondary boot works.** Our firmware, flashed at 0x40000, runs by itself when the board is powered with no PC attached,
   while Sipeed's debugger firmware at 0x0 keeps working when a PC is attached (Sipeed's debugger 2025030317 or later).
2. **The UART between the BL616 and the FPGA runs at 10 Mbit/s with no errors.** UART1 (BL616 GPIO28 -> FPGA V14, FPGA U15 ->
   GPIO27, the pair Sipeed's debugger uses for its serial port) runs from the BL616's 160 MHz PLL clock, so every rate is exact.
   Measured, 1 MB to the FPGA and 256 KB back, with no wrong, missing or misframed byte:

   | Rate | BL616 -> FPGA | FPGA -> BL616 |
   |---|---|---|
   | 2 Mbit/s | 200 kB/s | 199 kB/s |
   | 4 Mbit/s | 400 kB/s | 397 kB/s |
   | 5 Mbit/s | 500 kB/s | 495 kB/s |
   | 8 Mbit/s | 800 kB/s | 789 kB/s |
   | 10 Mbit/s | 1000 kB/s | 983 kB/s |

3. **The microSD card cannot reach the BL616 on this board.** The card sits behind two CH445P switches controlled by BL616
   GPIO16 (TF_SDIO_SEL). Whatever that pin is set to, the card answers on the FPGA's pins (V15 CLK, Y16 CMD, AA15 D0, AB15 D1,
   W14 D2, W15 D3) and never on the BL616's (GPIO10-15). Card detect (BL616 GPIO17, FPGA Y13) is not switched; it reads 1 with a
   card in. `fw_sd/sdh/` holds a fix to the Bouffalo SDK 2.3.38 SD host driver, whose slowest clock was 12 MHz (card
   identification needs at most 400 kHz); it is kept for boards where the switch works.
4. **So the FPGA reads the card** (`common/rtl/sd_spi.v`: SPI mode, about 400 kHz to initialise, then 15 MHz; SD v1, SDSC,
   SDHC / SDXC; single and multiple block reads), and the BL616 asks it for sectors. Measured: 888 kB/s through the 10 Mbit/s
   UART; 1,751 kB/s for the FPGA reading a whole 72 MB file on its own (the player reads the audio this way). The card can take
   a few seconds to initialise just after power-up, so the ACMD41 timeout is about 2.9 s and the firmware tries up to 4 times.

## Running the tests

With no PC attached there is no serial port, so the tests show everything on an HDMI screen.

1. **FPGA:** `gw_sh build.tcl > build_log.txt 2>&1` (test 1 / 2 / 3, `impl\pnr\bl616_link.fs`) or `gw_sh build_sd.tcl`
   (test 3b, `impl\pnr\bl616_sd.fs`), then program the `.fs` into the board's **external flash** (Programmer: "External Flash
   Mode", "exFlash Erase, Program"), so it loads by itself at power-up.
2. **BL616:** build the firmware (in `fw/`, `fw_sd/` or `fw_sdlink/`:
   `make BL_SDK_BASE=<sdk> CROSS_COMPILE=<toolchain>/bin/riscv64-unknown-elf-`, with the Bouffalo SDK and gcc-riscv 14.3.0 as in
   `../README.md`) and flash it with BLDevCube: hold **BOOT** while plugging in the MCU USB-C cable, chip BL616/618, IOT tab,
   Single Download **Enable**, address **0x40000**. Do not touch address 0x0 (Sipeed's debugger).
3. **Run:** unplug the PC and power the board from a charger on the MCU USB-C port, with HDMI connected. The firmware's lines
   appear after about 2 s.

What each test shows:
* **Test 1 / 2** (`fw/`): rounds every 20 s at 2, 4, 5, 8 and 10 Mbit/s: 1 MB from the BL616 that the FPGA checks and times, and
  256 KB back that the BL616 checks. At 10 Mbit/s the ideal is 1000 kB/s.
* **Test 3** (`fw/` with `sd_probe.v`, or `fw_sd/`): the levels of the card's lines on the FPGA's pins and an SPI probe (CMD0,
  CMD8) from the FPGA, with TF_SDIO_SEL set each way in turn; or the SD host and FatFs on the BL616.
* **Test 3b** (`fw_sdlink/`): mounts the card through the FPGA, lists the root folder, reads the largest file's first 8 MB
  through the UART with a CRC-32, has the FPGA read the same bytes along the file's cluster map (the CRCs must match), times the
  FPGA alone over up to 128 MB, and times 64 seeks with 4 KB reads.

To check a CRC on the PC:
`python -c "import binascii,sys;print('%08X' % (binascii.crc32(open(sys.argv[1],'rb').read()) & 0xFFFFFFFF))" <file>`

To reach the BL616's download mode the board must be fully unpowered first, HDMI cable included (the screen powers the board).
If anything goes wrong with the BL616, flash Sipeed's `bl616_fpga_partner_Console.bin` at 0x0 again (`../README.md`).

## Simulation

| Command | What it checks |
|---|---|
| `iverilog -g2005 -DSIM_DVI -o t sim/tb_link.v sim/pll_sim.v link_test_top.v text_term.v font8x16.v msg_rom.v dvi_tx.v uart_rt.v && vvp -n t` | the link test with a BL616 stand-in at every rate, one corrupted byte, a +1.5 % clock error; prints the screen |
| `iverilog -g2005 -o p sim/tb_sd_probe.v sd_probe.v font8x16.v && vvp -n p` | the card probe |
| `iverilog -g2005 -DSIM_DVI -o s sim/tb_sd_link.v sim/pll_sim.v sd_link_top.v ../../common/rtl/sd_spi.v text_term.v font8x16.v dvi_tx.v uart_rt.v && vvp -n s` | test 3b with an SD card stand-in (SDHC, busy, data-token delay, CMD18 / CMD12) |
| `sim/tb_text_term.v` | the terminal: cursor moves, inverted text, Latin-1 and the older bit-7 mode |
| `sim/tb_hdmi_tx.v` + `sim/check_hdmi.py`, `sim/tb_hdmi_dec.v` + `sim/check_hdmi_dec.py` | the HDMI output and the rate divider; see `../hdmi_audio_test/README.md` |

`tools/make_font.py` and `tools/make_msgs.py` regenerate the font and message ROMs.
