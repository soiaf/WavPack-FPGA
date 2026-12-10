# ULX3S US2 link test

> **Ready-made bitstream:** `us2_test.bit` on the [Releases](../../../../releases) page.

A small bitstream that makes the ULX3S's second USB port (US2) a USB serial port run by the FPGA itself (USB full speed,
12 Mbit/s), and a PC program that measures it: a link of about 1 MB/s instead of the FT231X's 3 Mbaud (about 0.29 MB/s). The
player does not use it yet; the Tang Console's PC-streamed player uses the same USB core.

| File | What |
|---|---|
| `us2_test_top.v` | top level: 48 MHz PLL, the USB core on the US2 pins, the test logic, LEDs |
| `pll_25_48.v` | 25 -> 48 MHz exact (VCO 480 MHz) |
| `us2_soak_app.v` | the board's test commands (identify, downlink check, uplink sequence, echo) |
| `usb_cdc/` | ulixxe/usb_cdc, unchanged (MIT; `UPSTREAM.txt`): USB CDC-ACM device with its own soft PHY |
| `us2_soak.c` | the PC side (Windows / Linux), built by `host\build_host.bat` / `host/build_host.sh` as `us2_soak` |
| `sim/` | simulation: the upstream USB host model and enumeration test, plus `tb_us2_test.v` (`python ulx3s/us2_test/sim/run_sim.py`) |
| `build_us2_test.sh` / `.bat` | bitstream build (yosys, nextpnr-ecp5, ecppack) -> `build_ulx3s/us2_test/us2_test.bit` |

## Running it

1. Program through **US1** as usual: `fujprog us2_test.bit` (into the FPGA; not flash).
2. Plug a second cable into **US2** (keep US1 connected for power). Windows 10 / 11 should show a new COM port in Device
   Manager under "Ports (COM & LPT)" ("USB Serial Device", VID 1209, PID 0001), with its built-in driver. LED 0 lights when
   the PC has configured the device.
3. `host\build_host.bat` (builds `us2_soak.exe` too), then: `us2_soak COM9` (the new port's number).
   * default: identify, then 32 MB down (PC -> board, the player's direction), 32 MB up, 8 MB echo
   * `us2_soak COM9 64 d` for a longer downlink run alone; `us2_soak COM9 32 i` just checks the board answers
4. The output gives `down:` (kB/s by the PC's clock and by the board's, and the wrong-byte count), `up:`, `echo:` and PASS /
   FAIL.

LEDs: 0 configured by the PC; 1 toggles every 65,536 bytes; 2 a downlink byte was wrong (sticky until the next downlink test);
3 waiting for a command; 4 D+ pull-up on (the board presents itself to the PC); 6 PLL locked; 7 heartbeat (about 1.4 Hz).

If no COM port appears:
* LED 4 and 6 should be on: if not, the bitstream is not running.
* An "Unknown USB Device (Device Descriptor Request Failed)" in Device Manager means the PC sees the board but enumeration
  failed. Another USB port or a short cable is worth one try.

## Result (Windows, `us2_soak`)

| Test | Result |
|---|---|
| identify | US2SOAK1, version 1 (enumerated with the built-in driver) |
| down, 32 MB | 954.1 kB/s by the PC's clock and by the board's (steady 954-961 kB/s), 0 wrong |
| up, 32 MB | 1,106.7 kB/s, 0 wrong |
| echo, 8 MB | 547.1 kB/s each way at once, 0 wrong |
| verdict | PASS |

The USB full-speed bulk ceiling is 1,216 kB/s (19 packets of 64 bytes per 1 ms frame). For comparison: US1 (FT231X, 3 Mbaud)
carries about 290 kB/s, the Edge board's 12 Mbaud about 1,130 kB/s.

## Build and resources

* `ulx3s/us2_test/build_us2_test.sh`: under a minute.
* Size: 3,491 LUT4 + 179 CCU2C, 1,730 FF, no block RAM, 1 of 4 PLLs. The core keeps its 64-byte packet buffers in flip-flops.
* Timing: 106 MHz on the 48 MHz clock (seed 1).
* Simulation (`sim/run_sim.py`, iverilog): the upstream enumeration test (descriptors, set address, configuration, CDC line
  coding, resets), then identify, downlink 1,000 bytes (0 wrong) and 300 bytes with one wrong byte (1 counted, LED 2 on),
  junk before a command, uplink 700 bytes, echo 150 bytes: ALL PASS.
* Testbench note: the upstream host model's bit time is an integer 83 ns (1000 / 12). Its device clock (1000 / 48 = 20 ns,
  50 MHz) is 3.6 % off that. Its own 8-byte packets survive that; 64-byte packets of random data lose bit sync. So this
  testbench runs the device clock at 83 / 4 ns. On the board the PLL gives exactly 48 MHz and the PC's USB host is exact.
