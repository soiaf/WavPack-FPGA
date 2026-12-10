# Tang Console 138K: DAC tone test

A small bitstream, independent of the player, that plays test tones through an I2S DAC on a PMOD port. It was written for the Digilent
Pmod I2S2 (CS4344) and checks the Gowin build (device, PLLs, pins), the audio clocking and the DAC on a short PMOD
connection, independently of the player. On the test board every test played clean, in layout A (below), on either PMOD
connector.

| File | What |
|---|---|
| `tang_tone_top.v` | top level: two audio PLLs, two tone generators + I2S transmitters (44.1 / 48 kHz families), keys, PMOD pins |
| `tone_gen.v` | 1 kHz / 440 Hz sine at -12 dBFS, on / off and left / right patterns, 5.8 ms fades (the signal itself never clicks) |
| `pll_aud44.v`, `pll_aud48.v` | 50 MHz -> 22.5806 MHz (512 x 44.1 kHz, +64 ppm) and 24.5763 MHz (512 x 48 kHz, +11 ppm); Gowin `PLL` |
| `tang_tone.cst`, `tang_tone.sdc` | pins (from nand2mario's TangCore Tang Console file) and the 50 MHz clock |
| `build.tcl` | command-line build with `gw_sh` |
| `sim/` | iverilog simulation (`python tang/tone_test/sim/run_sim.py`: decodes the I2S on the pins, checks every mode and both layouts) |
| `../../common/rtl/i2s_tx_ce.v` | the player's own I2S transmitter, unchanged |

## Before plugging in the DAC

- Power off.
- Unplug anything else from both PMOD connectors. The test drives the same signals on PMOD0 and PMOD1, so either connector
  works.
- On the Pmod I2S2, set jumper JP1 (the ADC's master / slave) to **SLV**. Then the ADC row (the bottom row, which the DAC doesn't
  use) never drives any pin.
- Plug the Pmod I2S2 into either connector, module facing outwards as Pmods normally sit. Its top row is the DAC: pin 1 MCLK,
  2 LRCK, 3 SCLK, 4 SDIN, 5 GND, 6 VCC.
- Line out is the Pmod's green 3.5 mm jack. Start with the volume low: the tone is at -12 dBFS.

**Which FPGA pins reach the DAC row.** Sipeed's pin files call the connector's signals IO0..IO7 without saying which physical
pin each one is, so the bitstream has two layouts, switched with key S1:

- **A (at power-up):** MCLK IO0, LRCK IO2, BCK IO4, SDIN IO6. This is the right one: the Pmod I2S2 plays with it, and the player
  uses it.
- **B:** MCLK IO0, LRCK IO1, BCK IO2, SDIN IO3.

The unused pins stay floating (weak pull-down) and IO7 is never driven.

## Build

Command line (from this folder; the Education edition is fine):

```
C:\Gowin\Gowin_V1.9.xx\IDE\bin\gw_sh.exe build.tcl
```

The output is `impl\pnr\tang_tone.fs`.

Or in the IDE:
1. Create a new project in this folder for device GW5AST-LV138PG484AC1/I0, version B.
2. Add the five `.v` files above (including `common/rtl/i2s_tx_ce.v`), `tang_tone.cst` and `tang_tone.sdc`.
3. Set the top module to `tang_tone_top`.
4. Under Project -> Configuration -> Dual-Purpose Pin, tick SSPI and MSPI. `build.tcl` sets these too. If the build stops
   with a message about a dual-purpose pin, that is the setting to look at.
5. Run All.

If the tools reject a PLL setting, regenerate that PLL with IP Core Generator -> PLL (CLKIN 50 MHz, CLKOUT0 22.580645 or
24.576271 MHz). Keep the module name (`pll_aud44` / `pll_aud48`) and the ports `clkin`, `clkout0`, `lock`.

Program with the Gowin Programmer into SRAM (temporary, nothing written to flash).

## What to listen for

There are no LEDs (the Console's own LED pins aren't in the TangCore pin files); the sound tells you what is running.
Key S0 steps through the tests:

| Test | Sound | Listen for |
|---|---|---|
| 0 (at power-up) | steady 1 kHz, both channels, 44.1 kHz | a clean tone: no crackle, static or bursts |
| 1 | steady 1 kHz at 48 kHz (the other clock family) | the same; the pitch is the same |
| 2 | 1 kHz half a second on, half a second off | clicks or crackle in the gaps; the tone fades in and out, so a click is not in the signal |
| 3 | silence, all clocks running | hiss, crackle or whine with nothing playing |
| 4 | 440 Hz: left for 1 s, then right for 1 s | the channels are the right way round and separate |

Key S1 switches layout A / B. The test number stays the same.

If neither layout plays anything, check that the module is fully seated and JP1 is set, and hold no key while the bitstream
loads: it takes each key's resting level at start-up.

## Simulation

`python tang/tone_test/sim/run_sim.py`, with behavioural PLL models and half seconds shortened to 50 ms. ALL PASS:
- test 0: LRCK period 22,674 ns (44.1 kHz), peak 2,097,142 (-12 dBFS), 10 positive zero crossings in 10 ms (1 kHz) in each
  channel;
- test 1: LRCK 20,833 ns (48 kHz), 1 kHz;
- test 2: about half the samples non-zero;
- test 3: all zero;
- test 4: left 440 Hz with right silent, then the reverse;
- layout B: the tone on IO0..3, with IO4..7 floating;
- MCLK / LRCK = 256 in every measured frame;
- PMOD1 = PMOD0.
