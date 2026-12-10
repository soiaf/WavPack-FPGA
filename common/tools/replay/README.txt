Board replay set (verification plan H1): the fuzz-generated files on the Edge board
==================================================================================

Every file here has already been checked in simulation: the C model against WavPack itself, and the RTL against the C
model on the Verilator models (except pcm_large, see below). This run plays the same files on the real board, so the
link, the SDRAM, the clocks and the real timing are part of the check. m5_host makes each file's expected results itself,
with the same generator as the simulations, and compares every block report (BLOCK_DONE), the decoder's output CRC, the
consumer's frame count and audio CRC, and the underrun count.

  pcm\         random valid PCM files (8 to 32-bit, float, 1-6 channels, 16-96 kHz, hybrid with and without .wvc)
  pcm_large\   20 random PCM files that were too large for the simulation testbench (no flow control there): their first
               RTL check
  dsd_44100\   random DSD64/128/256 files, valid and deliberately damaged, decimated to 44.1 kHz
  dsd_88200\   ... to 88.2 kHz
  dsd_176400\  ... to 176.4 kHz
  dsd_native\  ... played as native DSD on the jack

The damaged DSD files (names dsm_*) are meant to have bad blocks. A PASS means the board reported each bad block the way
the model predicts (0x02 "error" or 0x04 "mute" are both accepted), muted exactly the predicted frames, and kept playing.

How to run
  1. Program the Edge with the 75 MHz Vivado bitstream (m5_a7_192_75), built from the current repository.
  2. Build m5_host.exe from the same repository (host\build_host.bat): the expected results come from its generator.
  3. In this folder:   replay_edge.bat COM5 C:\path\to\m5_host.exe      (your COM port and m5_host path)
     About 15-20 minutes. Each folder's verdict is printed as it finishes, then a summary; the full logs are in logs\.
  4. The summary says PASS or FAIL per folder; the logs folder has the details of any failure.

The files are short (0.01 to 0.3 s each), so you will hear only clicks and bursts; the headphones can stay unplugged.
