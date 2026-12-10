# Tang Console 138K: USB link test on the FPGA USB-C port

The Console's second USB-C port, marked **FPGA**, is wired straight to the FPGA as a USB device port. The PC-streamed player uses
it as its link (Sipeed's BL616 USB bridge passes only 115200 and 230400 baud, far too slow for a stream). This test runs the same
USB full-speed core and soak test as the ULX3S (`ulx3s/us2_test/`).

## Wiring (Console schematic V32001B, sheet PERIPHERALS "USB Soft Device")

| Signal | Pin | Note |
|---|---|---|
| `usb_dp` | J19 | USB_DX_D+, 47.5 ohm in series to the connector |
| `usb_dn` | H19 | USB_DX_D- |
| `usb_pu` | M17 | USB_DP_PULL: 1.5 kohm to D+, driven high to attach as a full-speed device |
| (inputs, unused) | H17, H18, H20, G20, J16, AB16 | the high-speed soft PHY's receivers and termination: plain inputs, no pull |
| `uart_tx` | U15 | a status line to the BL616, 115200 baud |

Bank 3 (J19, H19, M17) is 3.3 V. The connector has 5.1 kohm CC resistors, so a PC's USB-C port powers and talks to it.

## Files

| File | |
|---|---|
| `tang_usb_test_top.v` | the board top: 48 MHz PLL, ulixxe `usb_cdc` (from `ulx3s/us2_test/usb_cdc`), the soak checker (`ulx3s/us2_test/us2_soak_app.v`), a status line |
| `pll_usb48.v` | 50 MHz x 24 / 25 = 48.000 MHz (VCO 1200 MHz) |
| `tang_usb_test.cst`, `.sdc`, `build.tcl` | Gowin build |
| `sim/run_sim.py` | the ULX3S test's simulation (upstream USB host model) on this top |

## Running it

1. Build from this folder: `gw_sh build.tcl > build_log.txt 2>&1`; the log ends with "Bitstream generation completed". Program
   `impl\pnr\tang_usb_test.fs` with the Programmer (SRAM).
2. Keep the MCU USB-C cable (programming) and plug a second cable into the port marked **FPGA**. Windows adds a COM port
   ("USB Serial Device", VID 1209, PID 0001) with its built-in driver.
3. `us2_soak COMx` on the new port (`host\build_host.bat` builds `us2_soak.exe`): downlink, uplink and echo, every byte checked.

The status line on the BL616's serial port (`python tang\m5\uart_listen.py COMx`) reads
`USB L<48 MHz PLL locked> P<pull-up on> C<configured by the PC> A<activity> I<idle> E<checker error>`.

## Result (Windows, `us2_soak`)

| Direction | Measured | ULX3S US2, same core |
|---|---|---|
| down (PC -> board, the player's direction) | **878.4 kB/s**, 32 MB, 0 wrong | 954 kB/s |
| up (board -> PC) | 1,077.9 kB/s, 32 MB, 0 wrong | 1,107 kB/s |
| echo (both at once) | 561.8 kB/s each way, 8 MB, 0 wrong | 547 kB/s |
