# Tang Console 138K: DDR3 self-test

The player buffers the compressed stream in the board's DDR3 through Gowin's DDR3 Memory Interface IP. This folder holds that
IP's configuration, the DDR3 PLL the player uses, and a self-test that checks the controller builds, calibrates and holds data
on your board.

## Where the DDR3 parts come from

Gowin's DDR3 Memory Interface IP and a PLL, configured as in Sipeed's official example for this board
([TangMega-138K-example](https://github.com/sipeed/TangMega-138K-example), `ddr_memory/ddr_memory_test_uart`, Apache-2.0): both
16-bit DDR3 chips (32-bit bus, 1 GB), 400 MHz memory clock (800 MT/s), ratio 1:4, user clock 100 MHz, 256 bits (one BL8 burst)
per command, and the controller refreshing by itself.

* `ip/ddr3_memory_interface.ipc` is Sipeed's IP configuration with the target device set to version B (`gw5ast138b-011`).
  Your Gowin IDE generates the IP from it (below). Gowin's generated files carry no redistribution grant, so they are not in
  this repository (`ip/.gitignore`).
* `pll_ddr3_400.v` is Sipeed's PLL settings written out by hand: the version-B PLL dialog of IDE 1.9.11.03 refuses that
  configuration ("The Expected Frequency of CLKOUT0 cannot be generated"). Its loop settings are left to the tools.
* The pins are Sipeed's `ddr3_1v4_hs.cst`.

Use this configuration rather than a DDR3 IP generated for another board. The IP in nand2mario's ddr3_framebuffer_gowin, for
example, was generated for the Tang Primer 25K (one 2 Gb chip, 297 MHz, 16-bit): on this board it reaches only 256 MB and does
not refresh reliably.

## 1. Generating the DDR3 IP core (once)

In the Gowin IDE (Education 1.9.11.03):

1. Open a project for device GW5AST-LV138PG484AC1/I0, **Device Version B** (any scratch project outside this repository, for
   example `C:\temp\ipgen`): the IP Core Generator targets the open project's device.
2. Tools > IP Core Generator. Click **Open Config File** (the yellow folder icon on its toolbar) and open
   `tang\ddr3_test\ip\ddr3_memory_interface.ipc` from this repository.
3. In the dialog: **Create In** = `<this repository>\tang\ddr3_test\ip\ddr3_memory_interface`, File Name
   `ddr3_memory_interface`, Module Name `DDR3_Memory_Interface_Top`. The settings should show memory clock 400 MHz, clock ratio
   1:4, DQ width 32. Click OK. (If it asks to add the files to the current project, either answer is fine.)
4. Check that `ip\ddr3_memory_interface\ddr3_memory_interface.v` exists (or `ip\ddr3_memory_interface.v`: the builds take
   either).

If the dialog shows other values or an error, check the open project's device and version before generating.

## 2. The self-test

After calibration, the test writes all 1 GB (2^25 bursts) with a pattern that changes every pass, leaves it untouched for
`HOLD_S` seconds (default 10), reads it all back and compares, forever. The hold checks that the controller refreshes: without
refresh DDR3 loses bits within seconds.

1. Build from this folder: `gw_sh build.tcl > build_log.txt 2>&1`; the log ends with "Bitstream generation completed".
2. Program `impl\pnr\tang_ddr3_test.fs` into SRAM.
3. Read the status on the BL616's serial port ("USB Serial Converter B") at 115200 baud: `python ..\m5\uart_listen.py COMx`.
   A pass takes a few seconds plus the hold.

The status line, every 0.1 s:

    DDR3 C<calibrated> S<0 wait, 1 write, 3 hold, 2 read> P<passes> E<wrong bursts> A<first wrong burst> B<bursts in 0.1 s> L<wrong bursts in the last pass> R<refresh acknowledgements in 0.1 s> T<user refresh timeouts> M<most user refreshes pending>

All values are hex. Expected: `C1`, `S` cycling 1 / 3 / 2, `P` counting up, `E00000000`, `AFFFFFFFF`, `L00000000`. `R` is about
0x36A0: the controller refreshes by itself about every 7.1 us and acknowledges each one. No line at all means the DDR3 clocks do
not run. `B` x 320 is the bytes per second while writing or reading. The dock's LED (V13) lights after a pass with no errors and
blinks once there are errors.

Build switches: `set HOLD_S=n` (hold in seconds, 0 for none), `set REFRESH=1` (the test requests refreshes itself as well; `T`
and `M` count them), `set PLL_INIT=1` (Gowin's `pll_init.v` helper for the PLL, from a clone of ddr3_framebuffer_gowin next to
this repository or the folder in `DDR3FB`; not needed).

Measured on the test board: every pass of 1 GB held for 10 s, with no wrong burst.

Sipeed's own prebuilt test (`ddr_memory_test_uart_Ver.B.fs.7z` in their repository) prints "DDR3 TEST OKAY!" when the
hardware works with this configuration; it writes and reads back without a hold, so it does not check refresh.

## Simulation

The test logic against a memory stand-in with random stalls and one planted bad burst per pass:

    iverilog -o t.vvp sim/tb_ddr3_test.v sim/ddr3_stub.v tang_ddr3_test_top.v && vvp t.vvp
