# Tang Console 138K: USB gamepad test

The standalone player is driven by a USB gamepad. On the Console the two bottom USB-A ports are wired straight to FPGA pins, and
this test checks that path with the FPGA alone (no BL616, card or PC link). It runs one of nand2mario's soft USB hosts
(`usb_hid_host`, Apache-2.0, in `common/rtl/usb_hid_host/` with its licence) per port at 12 MHz, low speed (1.5 Mbit/s).

Pins (from TangCore's Console constraints, usb1 is on the left): usb1 D+ H13, D- G13; usb2 D+ M15, D- M16.

The HDMI screen (640 x 480) shows for each port:
- the device type `usb_hid_host` recognised (none / keyboard / mouse / gamepad), its VID / PID (the host's microcode does not
  store them, so they read 0000), and the D+ / D- line levels (no device: both 0; a low-speed device pulls D- high, a full-speed
  one D+);
- reports received, timeouts, and re-enumerations;
- the last report, 8 bytes in hex (whatever layout the pad uses, pressing a button changes some byte here);
- the buttons as `usb_hid_host` decodes them (`U D L R`, `A B X Y`, select `S`, start `T`; yellow while held, `-` otherwise).

## Build and run

1. In `tang\gamepad_test`: `C:\Gowin\Gowin_V1.9.11.03_Education_x64\IDE\bin\gw_sh.exe build.tcl > build_log.txt 2>&1`
   -> `impl\pnr\gamepad_test.fs`.
2. Load it into **SRAM** with the Programmer (the player in flash comes back at the next power-up).
3. With the HDMI screen on, plug the pad into either bottom USB-A port and press each button.

Pass: the port with the pad shows `gamepad`, the report count rises (about 100 per second), the report bytes change with each
button, and the decoded letters follow the buttons. The generic SNES-style pad tested reports 7F 7F 00 80 80, then byte 5 with
the buttons in the high nibble and the d-pad as a hat in the low nibble (0F = centred).

## Changes to the USB host

Two changes to nand2mario's host, which the player uses too:
- After SET_ADDRESS the microcode (`common/rtl/usb_hid_host/firmware/ukp.s`) now waits 5 ms (with a keep-alive every
  millisecond) instead of 1 ms. USB allows a device 2 ms to take its new address; with 1 ms the tested pad stayed at address 0,
  typed `gamepad` but never answering, whenever it was plugged in after start-up or into the second port.
- A device that is present (D- high) but sends no report for 1.5 s gets its port's host reset, which starts the enumeration
  again. This is a safety net: with the 5 ms wait the count stays at 0.

## Simulation

`sim/tb_gamepad.v`: the screen's text over a frame with known values forced on both ports (every field and the template), then
the line levels with a low-speed pull-up on one port. The command is in the file. The USB host itself is not simulated against a
device model here. `make_template.py` writes `gp_template.vh`.
