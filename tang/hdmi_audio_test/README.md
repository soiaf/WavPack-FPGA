# HDMI audio test (Tang Console 138K)

A test bitstream that answers the question "does my screen play audio sent this way?". It sends a tone over HDMI and the same
samples to the Pmod DAC, with the HDMI output of the player (`../bl616_link/hdmi_tx.v`):
- the same 640 x 480 picture as the player;
- data islands in the blanking, carrying the AVI and Audio InfoFrames, audio clock regeneration (N, and a CTS counted against
  the real clocks) and 2-channel 24-bit audio samples;
- the samples taken back from the I2S that goes to the DAC (`i2s_rx`), as the player does.

No BL616 or card is needed.

## Build and run

1. Build the bitstream in this folder:
   `C:\Gowin\Gowin_V1.9.11.03_Education_x64\IDE\bin\gw_sh.exe build.tcl > build_log.txt 2>&1`, which writes
   `impl\pnr\hdmi_audio_test.fs`.
2. Load it into **SRAM** with the Programmer. The player in flash comes back at the next power-up.
3. Connect HDMI to a TV or monitor with speakers (and the DAC, if you like, to compare).

**The tone:** 440 Hz, 1 s in the left channel, then 1 s in the right, at -12 dBFS (479 Hz in the 48 kHz family).

**The keys:**
- S0 steps the rate: x1, x2, x4 (44.1 / 88.2 / 176.4 kHz, or 48 / 96 / 192 kHz). Held for 1 s, it turns the Pmod outputs off
  and on.
- S1 switches between the 44.1 kHz and 48 kHz families. Held for 1 s, it cycles the output: HDMI with audio, HDMI without audio
  packets, DVI.

**The screen shows** the rate sent and what the HDMI side measures: the rate, N, CTS (about 27775 in the 44.1 kHz family, 25000
in the 48 kHz family; it moves by 1 now and then, since the exact value lies between two whole numbers), samples lost (should
stay 0), the PLL lock drops (audio 44.1, audio 48, video) and the rate changes `hdmi_tx` saw.

Many TVs take only 32 / 44.1 / 48 kHz, so x2 / x4 may be silent: that is the screen, not the test. Some screens blank for a
moment when the rate changes.

## Design points this test settled

* **Pixel clock:** the 25 MHz pixel clock is divided from the 125 MHz serial clock by CLKDIV, as in Gowin's DVI / HDMI designs.
  With both taken from separate PLL outputs, the skew between them depended on placement, and some builds had TMDS bit errors
  (broken characters, wrong picture sizes, audio glitches) that came and went with the build.
* **The 48 kHz clock:** `pll_aud49` runs with IDIV 1 and a fractional multiplier (21.75, VCO 1087.5 MHz) for 49.1525 MHz
  (+11 ppm). With IDIV 2 and a 725 MHz VCO it lost lock many times a second; an integer setting with IDIV 1 was steady but
  +204 ppm, which an HDMI receiver reads as a rate change.
* **Resets:** the audio side resets only on the first steady lock of the PLLs, not on every flicker.
* `hdmi_tx` changes the rate only when two 128-sample windows agree.

Checked through a RetroTink 4K, whose protocol analyser showed the AVI InfoFrame byte for byte, VIC 1 at 800 x 525, RGB full
range, and N 6144 / CTS 24995 at 48 kHz: no audio or picture glitches in either family from 44.1 to 192 kHz.

## Simulation (no board)

- `../bl616_link/sim/tb_hdmi_tx.v` and `check_hdmi.py`: `hdmi_tx` on its own, with a counting source. They decode every TMDS
  character and check:
  - the island layout, the preambles and the guard bands;
  - HSYNC / VSYNC;
  - channel 0 bit 3;
  - every packet's BCH ECC (as division by x^8 + x^7 + x^6 + 1);
  - the InfoFrame checksums;
  - N, and CTS against the clocks;
  - the samples in sequence, and the B bits every 192 frames;
  - the channel status (rate, 24-bit words).

  Cases: 44.1 / 48 / 88.2 / 192 kHz, a switch from 44.1 to 88.2 kHz while running, and DVI mode.
- `sim/tb_hdmi_audio_test.v`: the whole test build with behavioural PLLs; `check_hdmi.py --tone` checks 44.1 kHz, CTS 27775, the
  tone at 0.25 of full scale and no samples lost.

```
iverilog -g2012 -DSIM_DVI -o t sim/tb_hdmi_tx.v hdmi_tx.v dvi_tx.v ../../common/rtl/i2s_tx_ce.v      (in ../bl616_link)
vvp -n t +frames=3 [+fam48] [+div=1|2|4] [+switch] [+dvi];  python3 sim/check_hdmi.py hdmi_chars.txt [--switch] [--dvi]
```
