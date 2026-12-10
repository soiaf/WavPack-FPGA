# wvplayer: the MiSTer player's Linux side

This is the Tang Console standalone player's firmware (`tang/player_fw`: the menu, tags, covers, folders,
gapless playback; `common/c`: the stream builder and player engine) running on MiSTer's Linux, on the DE10-Nano's ARM. It feeds
the WavPack core (`mister/WavPack.sv`).

| | Tang (BL616) | MiSTer (this program) |
|---|---|---|
| link to the FPGA | UART, 10 Mbit/s | two byte rings in the DDR3 at 0x38000000, through `/dev/mem` (`mister/rtl/ddr_link.v`) |
| files | FatFs, the card read through the FPGA | Linux files under the music folder (`ff_posix.c` gives the firmware its FatFs calls) |
| the bitstream's bytes | references the FPGA reads from the card | DATA frames (`UI_REFS 0`) |
| controls | USB gamepad (FPGA) | MiSTer's joystick 0 and the keyboard (`mister/rtl/kbd_pad.v`) |
| the cover | 120 x 120, IMAGE row frames (shown doubled) | 240 x 240 (`COVER_N=240`), written straight into the DDR3 at 0x38200000 (`mister/rtl/cover_ddr.v`) |

It runs all the time, started at boot. It only touches the DDR3 while MiSTer has the WavPack core loaded (`/tmp/CORENAME` is
"WavPack"): another core may use that memory. When the core stops answering, because another core was loaded or the core was
reloaded, wvplayer waits and then connects again.

## Building (Ubuntu)

    sudo apt install gcc-arm-linux-gnueabihf
    make

The output is `wvplayer`: one static ARM program, with no library versions to match.

## Putting it on the card (with the card in this machine)

    sh install_to_card.sh /run/media/$USER/MiSTer_Data  ../output_files/WavPack.rbf

This does four things:
1. Copies `wvplayer` to `wavpack/` on the card.
2. Makes `music/` on the card if there is none.
3. Adds wvplayer's start to `linux/user-startup.sh` (MiSTer runs it at boot).
4. With the second argument, copies the core to `_Utility/WavPack_<date>.rbf`.

Then put your albums (folders of .wv files, optionally with `cover.jpg`) in `music/`.

The program's log is `wavpack/wvplayer.log` on the card, written again at every boot. It also says which core MiSTer has loaded
while it waits.

## Controls

| Keyboard | Gamepad | |
|---|---|---|
| arrows | D-pad | move (left / right: a page in the folders; next / back in now playing) |
| Enter or A | A | open / play; pause in now playing |
| Backspace or B | B | up a folder; to the folders from now playing |
| Space | Start | pause |
| Y | Y | stop |
| Tab | Select | now playing |
| X | X | the log |

F12 stays MiSTer's own menu.

## Tests (on a PC, no board)

`test/run_test.sh` builds wvplayer for the PC and `test/core_emu.c`. core_emu plays the core's part on a shared memory file:
- the rings;
- a software player;
- the text screen;
- buttons pressed on a schedule.

A music folder of the firmware's test files is played from its first file. The checks:
- every stream's bytes equal `tang/player_fw/pc_test`'s for the same files;
- DSD256 is refused (the core has no DSD256);
- files of one format are joined gapless;
- when the core goes away and comes back, the program notices, connects again, redraws the screen and plays.
