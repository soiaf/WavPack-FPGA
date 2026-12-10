# SPDX-License-Identifier: BSD-3-Clause
import os
# layout: this file is common/sim/cases.py. HERE / ROOT = the repository root (scripts run from there and keep their
# generated files there: p/, pfull/, wv_corrupt/, build_gen/); GEN_DIR = the C sources of the generator.
ROOT = HERE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
GEN_DIR = os.path.join(ROOT, "common", "c")
BUILD_GEN = os.path.join(ROOT, "build_gen")
def wv_dirs(wvdir):
    """where test files are looked for: the --wv folder, the damaged copies (make_corrupt.py), the small committed test files, ./wv"""
    return [wvdir, os.path.join(ROOT, "wv_corrupt"), os.path.join(ROOT, "testfiles"), os.path.join(ROOT, "wv")]
EXE = ".exe" if os.name == "nt" else ""
GEN_SRC = ["wv_stream_gen.c", "dsd_ref.c", "unpack_cap.c", "wputils_cap.c", "bits.c", "metadata.c", "words.c", "float.c"]

# name, wv file, generator args, (testbench args, unused in M4)
CASES = [
 ("s12",  "12bit.wv",        "--chunk 256 --count 2 --maxchunks 6", ""),
 ("st16", "stereo-2.wv",              "--chunk 300 --count 2 --maxchunks 5", ""),
 ("hyb",  "160kbps.wv",               "--chunk 256 --count 2", ""),
 ("mono", "32kbps.wv",                "--chunk 200 --count 2 --maxchunks 6", ""),
 ("hyb96","1024kbps.wv",              "--chunk 128 --count 1 --maxchunks 4", ""),
 ("flt",  "32bit_float.wv",           "--chunk 128 --count 1 --maxchunks 4", ""),
 ("i32",  "32bit_int.wv",             "--chunk 128 --count 1 --maxchunks 4", ""),
 ("lucky","luckynight.wv",   "--chunk 1024 --count 1 --maxchunks 3", ""),
 ("luckyb","luckynight.wv",  "--chunk 512 --count 1", ""),            # one whole block, chunked as m5_host does
 ("mix",  "stereo_mixing.wv",         "--chunk 256 --count 2 --maxchunks 4", ""),
 ("mc6",  "multichannel-6.wv",        "--chunk 256 --count 2 --maxchunks 4", ""),
 ("odd",  "stereo-2.wv",              "--chunks 7,1,100,33 --count 4 --maxchunks 8", ""),
 ("c12",  "c12a.wv",                  "--chunk 512 --count 1 --maxchunks 10", ""),
 ("cstA", "cst_a.wv",                 "--chunk 512 --count 1 --maxchunks 6", ""),
 ("cstB", "cst_b.wv",                 "--chunk 512 --count 1 --maxchunks 6", ""),
 ("chyb", "chyb.wv",                  "--chunk 256 --count 2", ""),
]


# DSD cases (M5 / Edge player only: the DSD decoder lives in m5_core). Short synthetic files in testfiles/ (common/tools/mkdsf.c + WavPack 5.9.0):
# d64 = DSD64 stereo, fast + high blocks; d64m = DSD64 mono, one fast block; d128 = DSD128 stereo, high + fast blocks. PCM out 44.1 kHz.
DSD_CASES = [
 ("d64",  "dsd64_tones_h.wv",    "--count 2", ""),
 ("d64m", "dsd64_mono_chirp.wv", "", ""),
 ("d128", "dsd128_chirp_h.wv",   "--count 2", ""),
 # native DSD on the jack: the DSD bits themselves, 32 per channel per word, at DSD rate / 32
 ("d64n",  "dsd64_tones_h.wv",    "--count 2 --dsd-native", ""),
 ("d64mn", "dsd64_mono_chirp.wv", "--dsd-native", ""),
 ("d128n", "dsd128_chirp_h.wv",   "--count 2 --dsd-native", ""),
]

# DSD256 (Edge at 75 MHz only: python edge_a7/sim_edge_tests.py --main75 ...): the 1411.2 kHz half-band stage; short
# synthetic files in testfiles/ (common/tools/mkdsf.c + WavPack 5.9.0): tones = fast mode, tones_h = high + fast, mono_chirp_h = mono
DSD256_CASES = [
 ("d256",    "dsd256_tones.wv",        "--count 1", ""),          # stereo fast mode: ~24 clocks per byte, ~90 % load
 ("d256h",   "dsd256_tones_h.wv",      "--count 4", ""),
 ("d256m",   "dsd256_mono_chirp_h.wv", "--count 3", ""),
 ("d256r88", "dsd256_tones_h.wv",      "--count 3 --dsd-rate 88200", ""),
 ("d256r176","dsd256_tones.wv",        "--count 1 --dsd-rate 176400", ""),
 ("d256n",   "dsd256_tones_h.wv",      "--count 3 --dsd-native", ""),
 ("d256mn",  "dsd256_mono_chirp_h.wv", "--count 2 --dsd-native", ""),
 # raw mode (mode 0), mono: block 1 of mono_chirp_h rewritten raw by common/tools/dsd_mkraw.c (same DSD bytes, same CRC);
 # high -> raw -> high. WavPack only writes raw blocks when compression fails, so real files rarely have them
 ("d256raw", "dsd256_mono_chirp_h_raw.wv", "--count 3", ""),
]

# chunk retry (M5 / Edge): every descriptor asks for --fixed-chunk N frames; where a chunk does not fit the core's
# 4096-byte window the FPGA decodes it again with half the frames, and the block reports BLOCK_DONE flag 0x40 (expected here)
RETRY_CASES = [
 ("rt192", "worst_192k_24.wv",  "--fixed-chunk 1024 --count 1 --maxchunks 5", ""),   # every 1024-frame chunk retried at 512
 ("rtvh",  "1024kbps_vhigh.wv", "--fixed-chunk 2048 --count 2 --maxchunks 4", ""),   # 2048 -> 1024 (-> 512)
 ("rtlk",  "luckynight.wv",     "--fixed-chunk 2048 --count 1 --maxchunks 8", ""),   # 2048-frame chunks that fit: no retry
 ("rtlk5", "luckynight.wv",     "--fixed-chunk 512 --count 1 --maxchunks 6", ""),    # the device's fixed 512
]

# coverage baseline: cases that reach decoder paths the music files above did not.
# testfiles/pcm/: short synthetic files, WavPack 5.9.0, the encoder options in the name (-f fast, -hh very high = mono term 18,
# -x6 extra, -bN hybrid at N kbps, -sN noise shaping, -c with correction file); fclip = float with clipping, i32ones / i32dups
# = 32-bit integer with the ones / duplicate-bits shifts, fstereo16 = false stereo (identical channels), mono16 = mono.
# mixt*: a stereo_mixing.wv (in --wv, not committed): blocks that mix joint, true and false stereo.
COVER_CASES = [
 ("gp_m",     "pcm/mono16.wv",          "--count 1", ""),
 ("gp_m18",   "pcm/mono16-hh.wv",       "--count 1", ""),       # mono decorrelation term 18
 ("gp_m18x",  "pcm/mono16-x6.wv",       "--count 1", ""),
 ("gp_fs",    "pcm/fstereo16.wv",       "--count 1", ""),       # false stereo
 ("gp_fsh",   "pcm/fstereo16-hh.wv",    "--count 1", ""),
 ("gp_fsx",   "pcm/fstereo16-x6.wv",    "--count 1", ""),
 ("gp_fclip", "pcm/fclip.wv",           "--count 1", ""),       # float, clipped to 24-bit
 ("gp_fcliph","pcm/fclip-hh.wv",        "--count 1", ""),
 ("gp_i32o",  "pcm/i32ones.wv",         "--count 1", ""),       # int32: shifted-ones
 ("gp_i32d",  "pcm/i32dups.wv",         "--count 1", ""),       # int32: duplicate bits
 ("gp_i32dh", "pcm/i32dups-hh.wv",      "--count 1", ""),
 ("gh_b24",   "pcm/hyb__b24.wv",        "--count 1", ""),       # hybrid, bitrate (kbps) settings
 ("gh_b3",    "pcm/hyb__b3.wv",         "--count 1", ""),       #   3 = bits per sample
 ("gh_b2_5_x4","pcm/hyb__b2_5__x4.wv",  "--count 1", ""),
 ("gh_b96_hh","pcm/hyb__b96__hh.wv",    "--count 1", ""),
 ("gh_b128",  "pcm/hyb__b128.wv",       "--count 1", ""),
 ("gh_b128_s1","pcm/hyb__b128__s1.wv",  "--count 1", ""),       # noise shaping
 ("gh_b160_c","pcm/hyb__b160__c.wv",    "--count 1", ""),       # lossy part of a -c file (variable block sizes)
 ("gh_b256",  "pcm/hyb__b256.wv",       "--count 1", ""),
 ("gp_fs2k",  "pcm/fstereo16.wv",       "--count 1 --fixed-chunk 2048", ""),   # false stereo: FPGA clamps chunks to 1024
 ("gh_4k",    "pcm/hyb__b24.wv",        "--count 1 --fixed-chunk 4096", ""),   # any chunk above 2048 clamped to 2048
 ("mixt1",    "stereo_mixing.wv",       "--first 24 --count 11 --chunk 512 --maxchunks 3", ""),
 ("mixt2",    "stereo_mixing.wv",       "--first 52 --count 8 --chunk 512 --maxchunks 3", ""),
 ("mixt3",    "stereo_mixing.wv",       "--first 84 --count 11 --chunk 512 --maxchunks 3", ""),
 # DSD raw mode (mode 0), stereo: a 1bit_dsd.wv (in --wv, not committed) has 20 raw blocks among 481
 ("draw1",    "1bit_dsd.wv",            "--first 147 --count 3", ""),   # one raw block between compressed ones
 ("draw2",    "1bit_dsd.wv",            "--first 397 --count 3", ""),   # raw -> raw -> compressed
]

# WavPack's own fuzzing regression files (testfiles/fuzz/, BSD): whole files, the generator's own chunking ("--first 0" = the
# defaults). crash-014e / 8131 / 9cca: the FPGA reports some damaged blocks 0x02 "error" where the model predicts 0x04 "mute"
# (the audio is identical); the testbenches and m5_host accept either for a damaged block. Not listed:
# 394980079 (6 kHz: refused by design, the generator does not predict the refusal).
FUZZ_CASES = [
 ("fz_pcm16",   "fuzz/pcm16.wv",   "--count 40", ""),   # 40 of 100: the testbench sends blind (no resend), the queue holds 32
 ("fz_float32", "fuzz/float32.wv", "--first 0", ""),
 ("fz_int32",   "fuzz/int32.wv",   "--first 0", ""),
 ("fz_lossy24", "fuzz/lossy24.wv", "--first 0", ""),
 ("fz_mchan",   "fuzz/mchan.wv",   "--first 0", ""),
 ("fz_dsd",     "fuzz/dsd.wv",     "--first 0", ""),
 ("fz_zero_decorr_samples", "fuzz/zero-decorr-samples.wv", "--first 0", ""),
 ("fz_crash_061d8a971bbc183caf", "fuzz/crash-061d8a971bbc183caff6198205f6b4a351b79b74.wv", "--first 0", ""),
 ("fz_crash_3cee413ea675272d3a", "fuzz/crash-3cee413ea675272d3a683992175d028e04c82656.wv", "--first 0", ""),
 ("fz_crash_692f0e47ded6716cff", "fuzz/crash-692f0e47ded6716cff0b11e77f8d8f41bf9cc2d4.wv", "--first 0", ""),
 ("fz_crash_73b68eee5234a31d6d", "fuzz/crash-73b68eee5234a31d6d91251e2a9c488071eb8984.wv", "--first 0", ""),
 ("fz_crash_9900920e9cfa7a92dd", "fuzz/crash-9900920e9cfa7a92ddffe068452221c7a6c7ab26.wv", "--first 0", ""),
 ("fz_crash_014e65d0a138558105", "fuzz/crash-014e65d0a1385581051dcb1c779401f8c2ac4783.wv", "--first 0", ""),
 ("fz_crash_8131c86bdf0ca4c10d", "fuzz/crash-8131c86bdf0ca4c10d9f091ddbbc6714a3069c2e.wv", "--first 0", ""),
 ("fz_crash_9ccab3307a6e4497ae", "fuzz/crash-9ccab3307a6e4497ae5b67919785f02c344d3642.wv", "--first 0", ""),
 # a valid file with a 3 KB RIFF header (a LIST chunk before the audio): the tiny decoder left metadata items over
 # 1 KB unread and failed ("invalid metadata!"); metadata.c skips them
 ("bighdr",     "pcm/bighdr_riff3k.wv", "--count 2", ""),   # 2 of 4 blocks: the testbench sends blind, within the data credit
 # (difffuzz.py): hybrid lossy 24-bit blocks whose low bits are all zeros / ones / duplicated (INT32_DATA with zeros /
 # ones / dups): WavPack restores them per value and then clips, the C model shifted them instead (off by up to 7 here, and a
 # different clip). Near-full-scale sines, so the lossy values clip.
 ("i32lz",      "pcm/hyb24_lowz.wv",  "--first 0", ""),
 ("i32lo",      "pcm/hyb24_lowo.wv",  "--first 0", ""),
 ("i32ld",      "pcm/hyb24_lowd.wv",  "--first 0", ""),
]

# correction files: hybrid .wv + .wvc decoded LOSSLESS (generator --wvc: DATA2 frames, the descriptor's
# correction extension, BLOCK_DONE 0x80). They need an FPGA with FIFO 2 and lossless decoding (STATUS capability bit 8).
# testfiles/wvc/: common/tools/mk_wvc_testfiles.py (short synthetic pairs); the
# own pairs (256kbps.wv + .wvc, ...) come from --wv.
WVC_CASES = [
 ("wvc_dns",   "wvc/st16_dns.wv",    "--wvc --count 2", ""),         # dynamic noise shaping, joint stereo
 ("wvc_cc",    "wvc/st16_cc_hh.wv",  "--wvc --count 2", ""),         # CROSS_DECORR with terms -1 / -2 / -3
 ("wvc_s0j0",  "wvc/st16_s0_j0.wv",  "--wvc --count 2", ""),         # no shaping, independent stereo
 ("wvc_sneg",  "wvc/st16_sneg.wv",   "--wvc --count 2", ""),         # negative shaping (NEW_SHAPING IIR)
 ("wvc_mono",  "wvc/mono16.wv",      "--wvc --count 2", ""),
 ("wvc_fst",   "wvc/fstereo16.wv",   "--wvc --count 2", ""),         # false stereo
 ("wvc_24cc",  "wvc/st24_96k_cc.wv", "--wvc --count 2", ""),         # 24-bit 96 kHz, cross terms -1 / -2
 ("wvc_flt",   "wvc/f32.wv",         "--wvc --count 2", ""),         # float (24-bit out)
 ("wvc_rt",    "wvc/st24_96k_cc.wv", "--wvc --count 1 --fixed-chunk 2048", ""),   # correction window overrun: retried (0xC0)
 ("wvc_c160",  "pcm/hyb__b160__c.wv","--wvc --count 4", ""),         # a -c file of the baseline set (variable block sizes)
 ("wvc_u256",  "256kbps.wv",         "--wvc --count 2 --maxchunks 6", ""),   # own pairs (not committed)
 ("wvc_u32",   "32kbps.wv",          "--wvc --count 2 --maxchunks 6", ""),
 ("wvc_u1024", "1024kbps.wv",        "--wvc --count 1 --maxchunks 6", ""),
 ("wvc_dmg",   "wvc/st16_dmg2.wv",   "--wvc --count 4", ""),         # block 2's .wvc block damaged: lossy between lossless blocks
]

# whole files for the hardware run: name, wv file
FULL = [
 ("f12",   "12bit.wv"), ("fst16", "stereo-2.wv"), ("fhyb",  "160kbps.wv"), ("fmono", "32kbps.wv"),
 ("fhyb96","1024kbps.wv"), ("fflt",  "32bit_float.wv"), ("fi32",  "32bit_int.wv"), ("flucky","luckynight.wv"),
 ("tone1", "tone1.wv"), ("tone2", "tone2.wv"), ("tone3", "tone3.wv"),
 ("fmix",  "stereo_mixing.wv"), ("fmc6",  "multichannel-6.wv"), ("f512",  "512kbps.wv"),
]
FULL_CHUNKS = [512, 256, 128, 64]       # tried in this order until the generator accepts the file
