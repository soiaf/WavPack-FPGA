#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""
Generate a stereo WAV file that WavPack cannot compress well, for
worst-case decode-time measurements.

Why noise: a lossless coder can only exploit predictability. Full-scale
random noise has none, so the entropy decoder has to read the maximum number
of bits per sample, the residuals are as large as they can be, and the
decorrelation stages cannot reduce them. Left and right are generated
independently so joint-stereo coding cannot help either.

Modes
  white  uniform random over the full 24-bit range (the extreme case)
  gauss  gaussian noise, standard deviation set by --level-db (default -6 dBFS
         sigma, so peaks are clipped only rarely); still essentially
         incompressible but with a normal-looking amplitude distribution

Examples
  python make_worst_case_wav.py worst_192k_24.wav
  python make_worst_case_wav.py gauss_192k_24.wav --mode gauss
  python make_worst_case_wav.py worst_96k_24.wav --rate 96000 --seconds 20
"""
import argparse
import wave
import numpy as np


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out", help="output .wav file")
    ap.add_argument("--rate", type=int, default=192000, help="sample rate (default 192000)")
    ap.add_argument("--bits", type=int, default=24, choices=(16, 24), help="bits per sample (default 24)")
    ap.add_argument("--seconds", type=float, default=10.0, help="duration (default 10)")
    ap.add_argument("--mode", choices=("white", "gauss"), default="white")
    ap.add_argument("--level-db", type=float, default=-6.0,
                    help="gauss mode: sigma in dBFS (default -6)")
    ap.add_argument("--seed", type=int, default=1, help="random seed (default 1, reproducible)")
    a = ap.parse_args()

    nbytes = a.bits // 8
    full = 1 << (a.bits - 1)               # 2^23 for 24-bit
    total = int(round(a.rate * a.seconds))
    rng = np.random.default_rng(a.seed)

    with wave.open(a.out, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(nbytes)
        w.setframerate(a.rate)
        done = 0
        chunk = 1 << 16
        while done < total:
            n = min(chunk, total - done)
            if a.mode == "white":
                x = rng.integers(-full, full, size=(n, 2), dtype=np.int64)
            else:
                sigma = full * (10.0 ** (a.level_db / 20.0))
                x = np.rint(rng.normal(0.0, sigma, size=(n, 2))).astype(np.int64)
                x = np.clip(x, -full, full - 1)
            # little-endian signed, keep the low `nbytes` bytes of each sample
            raw = x.astype("<i8").view(np.uint8).reshape(n, 2, 8)[:, :, :nbytes]
            w.writeframes(raw.tobytes())
            done += n

    size = 44 + total * 2 * nbytes
    print(f"wrote {a.out}: {a.rate} Hz, {a.bits}-bit, stereo, {total} frames "
          f"({a.seconds:.1f} s), mode={a.mode}, about {size/1e6:.1f} MB")
    print("next: wavpack -hhx6 %s   (then check the .wv is roughly as large as the .wav)" % a.out)


if __name__ == "__main__":
    main()
