# Licences

Most of this repository is under the BSD 3-Clause licence (`LICENSE`). A few folders extend other projects and take their
licence, and some third-party components keep their own. Each source file names its licence in an `SPDX-License-Identifier`
line or in its own notice. Full texts are in `LICENSES/`.

## The project's own code

| Where | Licence | Notes |
|---|---|---|
| everything not listed below | BSD-3-Clause | `LICENSE`. The decoder's algorithms follow WavPack (David Bryant / Conifer Software, BSD): `common/c/license.txt` |
| `gamebub/firmware/`, `gamebub/patches/firmware-player.patch` | GPL-3.0-only | extends the Game Bub firmware; `gamebub/firmware/LICENSE.md`, `LICENSES/GPL-3.0.txt` |
| `gamebub/fpga/`, `gamebub/patches/fpga-player.patch` | CERN-OHL-S-2.0 | extends the Game Bub FPGA platform; `gamebub/fpga/LICENSE.md`, `LICENSES/CERN-OHL-S-2.0.txt` |
| `mister/WavPack.sv` | GPL-2.0-or-later | the glue to MiSTer's framework (which is GPL-2.0 and is fetched, not included); `LICENSES/GPL-2.0.txt` |

Generated files (font and coefficient ROMs, the menu program's RAM image) carry the licence of the script that makes them,
except the font data (below).

## Built bitstreams and firmware

What a build combines decides the licence of the result:

| Result | Licence of the whole | Source |
|---|---|---|
| Edge Artix-7, ULX3S, Tang Console bitstreams; the PC tools; the Tang's BL616 firmware | BSD-3-Clause, plus the licences of the third-party parts below that a build includes (Apache-2.0, MIT, FatFs, TJpgDec) | this repository (+ the Bouffalo SDK for the BL616) |
| Game Bub pack core (`WavPack.Player`) | CERN-OHL-W-2.0 (the unmodified Game Bub framework, used through its documented interfaces) | this repository + Game Bub v1.1.0 |
| Game Bub player bitstream and firmware (patched) | CERN-OHL-S-2.0 (bitstream), GPL-3.0-only (firmware) | this repository + Game Bub v1.1.0 + `gamebub/patches/` |
| MiSTer core | GPL-2.0-or-later | this repository + Template_MiSTer (`mister/setup_sys.py`) |

A Tang Console bitstream also contains Gowin's DDR3 controller, which you generate with your own Gowin IDE (`tang/README.md`);
it is not included here and no Tang bitstream is published.

## Third-party components included

| Where | What | Licence |
|---|---|---|
| `common/c/` (`bits.c`, `float.c`, `metadata.c`, `unpack_cap.c`, `words.c`, `wputils_cap.c`, `wavpack.h`) | WavPack's tiny decoder, David Bryant / Conifer Software, adapted | BSD-3-Clause (`common/c/license.txt`) |
| `testfiles/fuzz/` | WavPack's fuzzing regression files | BSD-3-Clause (`testfiles/fuzz/COPYING_WavPack`) |
| `common/rtl/usb_hid_host/` | usb_hid_host, nand2mario (after hi631) | Apache-2.0 (`LICENSE` there) |
| `ulx3s/us2_test/usb_cdc/`, the USB host model in `ulx3s/us2_test/sim/` | usb_cdc, ulixxe | MIT (`LICENSE` there) |
| `tang/bl616_link/fw_sd/sdh/` | SD host driver from the Bouffalo SDK 2.3.38 | Apache-2.0 (`LICENSES/Apache-2.0.txt`) |
| `tang/bl616_link/*/fatfs/` | FatFs, ChaN | FatFs licence (BSD-style, in `ff.c`) |
| `tang/player_fw/tjpgd/`, `gamebub/firmware/covertest/tjpgdcnf.h` | TJpgDec, ChaN | TJpgDec licence (BSD-style, in `tjpgd.c`) |
| `gamebub/pack/rtl/picorv32.v` | PicoRV32, Claire Xenia Wolf / YosysHQ | ISC (in the file) |
| `gamebub/pack/rtl/gbpk_font.v` | X11 misc-fixed 6x13 font data | public domain |
| `tang/bl616_link/font8x16.v` | 8 x 16 glyphs rendered from DejaVu Sans Mono | Bitstream Vera / DejaVu font licence (permissive) |

## Not included

- The Game Bub firmware and FPGA platform: fetched at v1.1.0 by `gamebub/fetch_upstream.sh` (github.com/elipsitz/gamebub).
- MiSTer's framework: fetched by `mister/setup_sys.py` (Template_MiSTer).
- Gowin's IP (DDR3 controller, PLLs): only the IP generator's settings (`tang/ddr3_test/ip/*.ipc`) are included.
- The Bouffalo SDK and toolchain for the Tang's BL616 firmware.
