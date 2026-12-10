# WavPack fuzzing regression files

Copied unchanged from WavPack 5.9.0's `fuzzing/regression/` folder (David Bryant; BSD licence, see `COPYING_WavPack`).
They are small files that once crashed or confused a decoder: damaged headers, odd block layouts, unusual formats.
The FPGA must never hang on them, and where the reference decoder produces audio the FPGA must produce the same audio.

Used by the `fz_*` cases in `common/sim/cases.py` (FUZZ_CASES).
