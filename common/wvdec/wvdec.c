// SPDX-License-Identifier: BSD-3-Clause
/* wvdec.c -- a WavPack decoder that works the way the WavPack FPGA player does, in one C file.
 *
 *   cc -O2 -o wvdec wvdec.c -lm
 *   wvdec [options] INPUT.wv [OUTPUT]
 *     PCM files            -> OUTPUT.wav (with NAME.wvc next to a hybrid NAME.wv: lossless)
 *     DSD files            -> OUTPUT.wav, PCM made the way the FPGA makes it (default 44100 Hz, 24-bit), or
 *     DSD files with --dsf -> OUTPUT.dsf, the DSD bits themselves (Sony DSF, what the FPGA sends a DAC in native mode)
 *   options:
 *     --dsd-pcm RATE   PCM rate for DSD files: 44100 (default), 88200 or 176400
 *     --dsf            DSD files: native DSD as a .dsf file instead of PCM
 *     --no-wvc         do not use NAME.wvc (a hybrid file then decodes lossy, as it does without one)
 *     --chunk N        frames per decoder chunk (default 512, as the player's descriptors ask for; 64 .. 2048)
 *     --words FILE     also write the FPGA's output word stream (32-bit little-endian words), for checking against the
 *                      checking generator's PREFIX.out.hex (common/c/wv_stream_gen.c --play)
 *     -q               no report
 *   exit code: 0 decoded cleanly, 1 decoded with errors (CRC mismatches, damaged blocks), 2 not decodable / bad usage.
 *
 * WHAT THIS IS
 * The decoding in the FPGA project is spread over several programs: the host side (common/c/wvs.c on the Game Bub, the PC
 * tools) scans the file, sets up each block from its metadata and sends the FPGA a descriptor plus the compressed bytes; the
 * FPGA's stream_decoder cuts each block into chunks and runs the decode core on each chunk (common/rtl/core: entropy decoder,
 * decorrelation, post-processing); DSD blocks go to dsd_core and then to the dsd_pcm decimator or the native-DSD packer.
 * The C models of those pieces (common/c: our copy of the "tiny decoder", dsd_hw.c, dsd_ref.c) are what the RTL is checked
 * against, bit for bit. This file puts all of it into one program, keeping the same split and the same order of work:
 *
 *   section 4   host: block scan and the checks the player makes (wvs.c's rules: version, damaged / truncated blocks, index
 *               jumps, gaps played as silence, mono / stereo changes)
 *   section 5   host: block set-up from the metadata (the tiny decoder's unpack_init: this is the descriptor the FPGA gets)
 *   section 6   host: the matching .wvc block (pairing, noise-shaping state)
 *   section 7   core: bit reader (the compressed bytes, then 0xFF past the end, as the core's window is padded)
 *   section 8   core: entropy decoder (gw_decoder_common.v), with the second bitstream for .wvc corrections
 *   section 9   core: decorrelation, one term at a time over the whole chunk (the nine decorr_* cores, term-major)
 *   section 10  core: post-processing (gw_postproc.v): joint stereo, correction and noise shaping, mute check, CRC, fix-ups
 *   section 11  stream_decoder.v: chunks of 512 frames from each block's start, the 4096-byte window and its retry with
 *               fewer frames, mute = the rest of the block is zeros, the block CRC
 *   section 12  dsd_core.v (the dsd_hw.c model): one DSD block -> DSD bytes, with the hardware's muting rules
 *   section 13  dsd_pcm.v (dsd_ref.c): the fs/8 table decimator and the half-band stages -> 24-bit PCM
 *   section 14  outputs: WAV, DSF, and the FPGA's word stream
 *
 * Where the hardware's arithmetic and the C models differ only on input that is already garbage (values that overflow 32 bits,
 * shifts of 32 or more), this file does what the RTL does and says so at that place. Everything is in one context structure
 * per file (no hidden globals apart from constant tables), and every integer width is explicit, as a Rust port will want.
 *
 * WHAT THE OUTPUT IS (what the FPGA would play)
 *   PCM: the decoder's values, in the file's own container (8-bit unsigned, 16, 24 or 32-bit little-endian). 32-bit float
 *        files come out as 24-bit integers, clipped (the tiny decoder's and the FPGA's rule). 32-bit integer files: the top 24
 *        bits are exact; the extended bits (ID_WVX_BITSTREAM) are not decoded, as on the FPGA. Files with more than two
 *        channels: the first channel pair only (the FPGA decodes only that). A mono file stays mono (the FPGA's player
 *        duplicates it to both outputs, which is playback, not decoding).
 *   DSD as PCM: 24-bit, stereo (mono DSD: one channel), at the chosen rate; DSD64 / 128 / 256.
 *   DSD as DSF: the DSD bytes the FPGA would send in native mode, bit-reversed into DSF's least-significant-bit-first order,
 *        4096-byte blocks per channel, the last one padded with zeros (as wvunpack --dsf writes it).
 *   Damage: a block the decoder mutes plays as silence from the chunk where it went wrong (PCM: zeros; DSD: 0x55 frames), a
 *        CRC mismatch is reported; gaps in the block numbering are filled with silence (PCM zeros, DSD 0x69) up to 60 s; a
 *        truncated block, an index jump of more than 60 s or one going backwards (PCM) ends the decoding there, as on the player.
 *
 * Algorithms after WavPack (Copyright (c) 1998 - 2024 David Bryant / Conifer Software): the tiny decoder (BSD) and, for the
 * correction files and DSD, libwavpack 5.9.0 (BSD). See common/c/license.txt. This file: BSD, like the rest of common/.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>

/* =============================================================================================================== 1. helpers */

static uint16_t le16 (const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t le32 (const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

/* shifts as the RTL does them: a count of 32 or more gives 0 (left) or the sign (arithmetic right), never C's undefined result */
static int32_t shl32 (int32_t v, int n) { return n >= 32 ? 0 : (int32_t)((uint32_t)v << n); }
static int32_t sar32 (int32_t v, int n) { return n >= 32 ? (v < 0 ? -1 : 0) : (v >> n); }
/* 32-bit wrap-around arithmetic, as the hardware's registers (and the C models on a PC) do it */
static int32_t add32 (int32_t a, int32_t b) { return (int32_t)((uint32_t)a + (uint32_t)b); }
static int32_t sub32 (int32_t a, int32_t b) { return (int32_t)((uint32_t)a - (uint32_t)b); }
static int32_t mul32 (int32_t a, int32_t b) { return (int32_t)((uint32_t)a * (uint32_t)b); }

static uint8_t *slurp (const char *fn, size_t *len) {
    FILE *f = fopen (fn, "rb");
    uint8_t *d;
    long n;
    if (!f) return NULL;
    if (fseek (f, 0, SEEK_END) || (n = ftell (f)) < 0) { fclose (f); return NULL; }
    rewind (f);
    d = (uint8_t *)malloc ((size_t)n + 1);
    if (!d || fread (d, 1, (size_t)n, f) != (size_t)n) { fclose (f); free (d); return NULL; }
    fclose (f);
    *len = (size_t)n;
    return d;
}

/* ================================================================================================== 2. WavPack definitions */

#define BYTES_STORED    3u
#define MONO_FLAG       4u
#define HYBRID_FLAG     8u
#define JOINT_STEREO    0x10u
#define CROSS_DECORR    0x20u
#define HYBRID_SHAPE    0x40u
#define FLOAT_DATA      0x80u
#define INT32_DATA      0x100u
#define HYBRID_BITRATE  0x200u
#define HYBRID_BALANCE  0x400u
#define INITIAL_BLOCK   0x800u
#define FINAL_BLOCK     0x1000u
#define SHIFT_LSB       13
#define SHIFT_MASK      (0x1fu << SHIFT_LSB)
#define MAG_LSB         18
#define MAG_MASK        (0x1fu << MAG_LSB)
#define SRATE_LSB       23
#define SRATE_MASK      (0xfu << SRATE_LSB)
#define FALSE_STEREO    0x40000000u
#define NEW_SHAPING     0x20000000u
#define DSD_FLAG        0x80000000u
#define MONO_DATA       (MONO_FLAG | FALSE_STEREO)

#define ID_OPTIONAL_DATA   0x20
#define ID_ODD_SIZE        0x40
#define ID_LARGE           0x80
#define ID_DUMMY           0x0
#define ID_DECORR_TERMS    0x2
#define ID_DECORR_WEIGHTS  0x3
#define ID_DECORR_SAMPLES  0x4
#define ID_ENTROPY_VARS    0x5
#define ID_HYBRID_PROFILE  0x6
#define ID_SHAPING_WEIGHTS 0x7
#define ID_FLOAT_INFO      0x8
#define ID_INT32_INFO      0x9
#define ID_WV_BITSTREAM    0xa
#define ID_WVC_BITSTREAM   0xb
#define ID_WVX_BITSTREAM   0xc
#define ID_CHANNEL_INFO    0xd
#define ID_DSD_BLOCK       0xe
#define ID_CONFIG_BLOCK    (ID_OPTIONAL_DATA | 0x5)
#define ID_SAMPLE_RATE     (ID_OPTIONAL_DATA | 0x7)
#define ID_BLOCK_CHECKSUM  (ID_OPTIONAL_DATA | 0xf)

#define MIN_STREAM_VERS 0x402
#define MAX_STREAM_VERS 0x410
#define MAX_NTERMS      16
#define MAX_TERM        8

#define FLOAT_SHIFT_ONES 1
#define FLOAT_SHIFT_SAME 2
#define FLOAT_SHIFT_SENT 4
#define FLOAT_ZEROS_SENT 8
#define FLOAT_EXCEPTIONS 0x20

static const uint32_t sample_rates[15] = { 6000, 8000, 9600, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000, 64000, 88200, 96000, 192000 };

/* the player's limits (wvs.c) */
#define GAP_MAX_S      60          /* a gap in the block numbering up to this long is played as silence; more: damaged */
#define BLOCK_MAX      (1u << 20)  /* a block with more frames than this is taken as damaged */
#define CORE_WIN       4096        /* the decode core's compressed-byte window */
#define CORE_PAD       256         /* 0xFF bytes the sequencer pads the window with at the end of a block's payload */
#define CHUNK_DEFAULT  512         /* frames per chunk the descriptors ask for */
#define CHUNK_MIN      64          /* the sequencer's retry halves a chunk down to this */

/* =========================================================================================== 3. tables and log arithmetic */

static const uint8_t nbits_table[256] = {
    0,1,2,2,3,3,3,3,4,4,4,4,4,4,4,4,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,6,
    7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,
    8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,
    8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,
};

static const uint8_t log2_table[256] = {
    0x00,0x01,0x03,0x04,0x06,0x07,0x09,0x0a,0x0b,0x0d,0x0e,0x10,0x11,0x12,0x14,0x15,0x16,0x18,0x19,0x1a,0x1c,0x1d,0x1e,0x20,0x21,0x22,0x24,0x25,0x26,0x28,0x29,0x2a,
    0x2c,0x2d,0x2e,0x2f,0x31,0x32,0x33,0x34,0x36,0x37,0x38,0x39,0x3b,0x3c,0x3d,0x3e,0x3f,0x41,0x42,0x43,0x44,0x45,0x47,0x48,0x49,0x4a,0x4b,0x4d,0x4e,0x4f,0x50,0x51,
    0x52,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x5c,0x5d,0x5e,0x5f,0x60,0x61,0x62,0x63,0x64,0x66,0x67,0x68,0x69,0x6a,0x6b,0x6c,0x6d,0x6e,0x6f,0x70,0x71,0x72,0x74,0x75,
    0x76,0x77,0x78,0x79,0x7a,0x7b,0x7c,0x7d,0x7e,0x7f,0x80,0x81,0x82,0x83,0x84,0x85,0x86,0x87,0x88,0x89,0x8a,0x8b,0x8c,0x8d,0x8e,0x8f,0x90,0x91,0x92,0x93,0x94,0x95,
    0x96,0x97,0x98,0x99,0x9a,0x9b,0x9b,0x9c,0x9d,0x9e,0x9f,0xa0,0xa1,0xa2,0xa3,0xa4,0xa5,0xa6,0xa7,0xa8,0xa9,0xa9,0xaa,0xab,0xac,0xad,0xae,0xaf,0xb0,0xb1,0xb2,0xb2,
    0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xb9,0xba,0xbb,0xbc,0xbd,0xbe,0xbf,0xc0,0xc0,0xc1,0xc2,0xc3,0xc4,0xc5,0xc6,0xc6,0xc7,0xc8,0xc9,0xca,0xcb,0xcb,0xcc,0xcd,0xce,
    0xcf,0xd0,0xd0,0xd1,0xd2,0xd3,0xd4,0xd4,0xd5,0xd6,0xd7,0xd8,0xd8,0xd9,0xda,0xdb,0xdc,0xdc,0xdd,0xde,0xdf,0xe0,0xe0,0xe1,0xe2,0xe3,0xe4,0xe4,0xe5,0xe6,0xe7,0xe7,
    0xe8,0xe9,0xea,0xea,0xeb,0xec,0xed,0xee,0xee,0xef,0xf0,0xf1,0xf1,0xf2,0xf3,0xf4,0xf4,0xf5,0xf6,0xf7,0xf7,0xf8,0xf9,0xf9,0xfa,0xfb,0xfc,0xfc,0xfd,0xfe,0xff,0xff,
};

static const uint8_t exp2_table[256] = {
    0x00,0x01,0x01,0x02,0x03,0x03,0x04,0x05,0x06,0x06,0x07,0x08,0x08,0x09,0x0a,0x0b,0x0b,0x0c,0x0d,0x0e,0x0e,0x0f,0x10,0x10,0x11,0x12,0x13,0x13,0x14,0x15,0x16,0x16,
    0x17,0x18,0x19,0x19,0x1a,0x1b,0x1c,0x1d,0x1d,0x1e,0x1f,0x20,0x20,0x21,0x22,0x23,0x24,0x24,0x25,0x26,0x27,0x28,0x28,0x29,0x2a,0x2b,0x2c,0x2c,0x2d,0x2e,0x2f,0x30,
    0x30,0x31,0x32,0x33,0x34,0x35,0x35,0x36,0x37,0x38,0x39,0x3a,0x3a,0x3b,0x3c,0x3d,0x3e,0x3f,0x40,0x41,0x41,0x42,0x43,0x44,0x45,0x46,0x47,0x48,0x48,0x49,0x4a,0x4b,
    0x4c,0x4d,0x4e,0x4f,0x50,0x51,0x51,0x52,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x5b,0x5c,0x5d,0x5e,0x5e,0x5f,0x60,0x61,0x62,0x63,0x64,0x65,0x66,0x67,0x68,0x69,
    0x6a,0x6b,0x6c,0x6d,0x6e,0x6f,0x70,0x71,0x72,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x7b,0x7c,0x7d,0x7e,0x7f,0x80,0x81,0x82,0x83,0x84,0x85,0x87,0x88,0x89,0x8a,
    0x8b,0x8c,0x8d,0x8e,0x8f,0x90,0x91,0x92,0x93,0x95,0x96,0x97,0x98,0x99,0x9a,0x9b,0x9c,0x9d,0x9f,0xa0,0xa1,0xa2,0xa3,0xa4,0xa5,0xa6,0xa8,0xa9,0xaa,0xab,0xac,0xad,
    0xaf,0xb0,0xb1,0xb2,0xb3,0xb4,0xb6,0xb7,0xb8,0xb9,0xba,0xbc,0xbd,0xbe,0xbf,0xc0,0xc2,0xc3,0xc4,0xc5,0xc6,0xc8,0xc9,0xca,0xcb,0xcd,0xce,0xcf,0xd0,0xd2,0xd3,0xd4,
    0xd6,0xd7,0xd8,0xd9,0xdb,0xdc,0xdd,0xde,0xe0,0xe1,0xe2,0xe4,0xe5,0xe6,0xe8,0xe9,0xea,0xec,0xed,0xee,0xf0,0xf1,0xf2,0xf4,0xf5,0xf6,0xf8,0xf9,0xfa,0xfc,0xfd,0xff,
};

/* the number of 1 bits before the first 0 bit (from bit 0), for a byte that is not 0xFF */
static const uint8_t ones_count_table[256] = {
    0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,4,0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,5,0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,4,0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,6,
    0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,4,0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,5,0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,4,0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,7,
    0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,4,0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,5,0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,4,0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,6,
    0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,4,0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,5,0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,4,0,1,0,2,0,1,0,3,0,1,0,2,0,1,0,8,
};

/* the bit length of v (0 for 0) */
static int count_bits (uint32_t v) {
    if (v < (1u << 8)) return nbits_table[v];
    if (v < (1u << 16)) return nbits_table[v >> 8] + 8;
    if (v < (1u << 24)) return nbits_table[v >> 16] + 16;
    return nbits_table[v >> 24] + 24;
}

/* WavPack's 8.8 fixed-point log2 of a magnitude (words.c mylog2) */
static int32_t mylog2 (uint32_t avalue) {
    int dbits;
    avalue += avalue >> 9;
    if (avalue < (1u << 8)) {
        dbits = nbits_table[avalue];
        return (dbits << 8) + log2_table[(avalue << (9 - dbits)) & 0xff];
    }
    dbits = count_bits (avalue);
    return (dbits << 8) + log2_table[(avalue >> (dbits - 9)) & 0xff];
}

/* its inverse (words.c exp2s); a result shifted by 32 or more is 0, as the RTL's gw_exp2s gives it */
static int32_t exp2s (int32_t log) {
    uint32_t value, mag = log < 0 ? (uint32_t)0 - (uint32_t)log : (uint32_t)log, sh;
    value = exp2_table[mag & 0xff] | 0x100u;
    sh = mag >> 8;
    value = sh <= 9 ? value >> (9 - sh) : (sh - 9 >= 32 ? 0 : value << (sh - 9));
    return log < 0 ? (int32_t)(0u - value) : (int32_t)value;
}

/* a decorrelation weight from its 8-bit metadata form */
static int32_t restore_weight (int8_t weight) {
    int32_t result = (int32_t)weight * 8;
    if (result > 0) result += (result + 64) >> 7;
    return result;
}

/* ========================================================================================== 4. host: blocks of the file */

typedef struct {
    long hdr_off, end;                  /* the header's offset, the block's end (clipped to the file) */
    uint32_t index, samples, flags, crc;
    int version;
    long pay_off, pay_len; int ok;      /* the audio bitstream (ID_WV_BITSTREAM, even length) and whether it is inside the block */
    long dsd_off, dsd_len;              /* the DSD payload (ID_DSD_BLOCK) */
} Block;

/* the next block at or after *scan (wvs.c next_block: the scan looks for "wvpk" and follows the block's own size) */
static int next_block (const uint8_t *f, long flen, long *scan, Block *b, uint32_t *custom_rate) {
    long p = *scan;
    while (p + 32 <= flen) {
        const uint8_t *h = f + p;
        long q, end; uint32_t ck;
        if (memcmp (h, "wvpk", 4)) {                     /* not a header: on to the next 'w' within these 32 bytes */
            int k = 1;
            while (k < 32 && h[k] != 'w') k++;
            p += k;
            continue;
        }
        memset (b, 0, sizeof *b);
        ck = le32 (h + 4);
        b->hdr_off = p; b->version = le16 (h + 8);
        b->index = le32 (h + 16); b->samples = le32 (h + 20); b->flags = le32 (h + 24); b->crc = le32 (h + 28);
        end = p + 8 + (long)ck;
        if (ck < 24 || end > flen) end = flen;
        for (q = p + 32; q + 2 <= end; ) {
            uint8_t id = f[q]; long len;
            if (id & ID_LARGE) { if (q + 4 > end) break; len = ((long)f[q + 1] | ((long)f[q + 2] << 8) | ((long)f[q + 3] << 16)) * 2; q += 4; }
            else { len = (long)f[q + 1] * 2; q += 2; }
            if ((id & 0x3f) == ID_WV_BITSTREAM) { b->pay_off = q; b->pay_len = len; b->ok = (q + len <= end); }
            if ((id & 0x3f) == ID_DSD_BLOCK) { b->dsd_off = q; b->dsd_len = len - ((id & ID_ODD_SIZE) ? 1 : 0); b->ok = (q + len <= end); }
            if ((id & 0x3f) == ID_SAMPLE_RATE && !*custom_rate && len >= 3 && q + 3 <= flen)
                *custom_rate = (uint32_t)f[q] | ((uint32_t)f[q + 1] << 8) | ((uint32_t)f[q + 2] << 16) |
                               ((len >= 4 && q + 4 <= flen && !(id & ID_ODD_SIZE)) ? ((uint32_t)f[q + 3] << 24) : 0);
            q += len;
        }
        b->end = end;
        *scan = end;
        return 1;
    }
    *scan = flen;
    return 0;
}

/* the tiny decoder's header test (wputils.c read_next_header): a header it accepts at p */
static int header_ok (const uint8_t *h) {
    return !memcmp (h, "wvpk", 4) && !(h[4] & 1) && h[6] < 16 && !h[7] && h[9] == 4 &&
           h[8] >= (MIN_STREAM_VERS & 0xff) && h[8] <= (MAX_STREAM_VERS & 0xff);
}
/* ... and its search: the first acceptable header at or after p (within 1 MB), -1 if none */
static long find_header (const uint8_t *f, long flen, long p) {
    long start = p;
    for (; p + 32 <= flen && p - start <= 1048576L; p++) if (header_ok (f + p)) return p;
    return -1;
}

/* =============================================================== 5. host: a PCM block's set-up from its metadata (descriptor) */

typedef struct { int32_t term, delta, weight_A, weight_B; int32_t samples_A[MAX_TERM], samples_B[MAX_TERM]; } DecorrPass;
typedef struct { uint32_t median[3], slow_level, error_limit; } EntropyChan;
typedef struct {
    uint32_t bitrate_delta[2], bitrate_acc[2];
    uint32_t holding_one, zeros_acc; int32_t holding_zero;
    EntropyChan c[2];
} Words;

/* the bit reader's state (section 7) */
typedef struct {
    const uint8_t *buf; uint32_t len;   /* the bytes; past them the reader sees 0xFF */
    uint32_t pos;                       /* bytes taken so far */
    uint32_t sr; int32_t bc;            /* the shift register and the number of valid bits in it */
    uint8_t cur;                        /* the last byte taken */
    int open, error;                    /* error: the reader went past the bytes */
} Bits;

/* everything one block's decoding needs and changes. The host fills it in (this is what the descriptor carries), the core
   works on it chunk by chunk, and the sequencer keeps a copy to undo a chunk that ran past its window. */
typedef struct {
    uint32_t flags, index, samples, crc_expect;
    int num_terms;
    DecorrPass dp[MAX_NTERMS];          /* in decoding order (the reverse of the metadata's) */
    Words w;
    Bits wv, wvc;
    int wvc_ok;                         /* decoded lossless with the matching .wvc block */
    int32_t sh_acc[2], sh_delta[2], sh_err[2];      /* noise shaping (correction files) */
    uint8_t i32_sent, i32_zeros, i32_ones, i32_dups;
    uint8_t f_flags, f_shift, f_max_exp, f_norm_exp;
    int32_t wv_len;                     /* the bitstream item's length (without an odd item's pad byte) */
    long meta_end;                      /* where the metadata reading stopped (the tiny decoder's file position) */
    uint32_t crc;                       /* running block CRC */
    int muted;                          /* the rest of the block is zeros */
} PcmBlock;

/* what persists from block to block in the tiny decoder (it does not clear these per block, so neither does the player) */
typedef struct {
    int num_terms;
    uint8_t i32_sent, i32_zeros, i32_ones, i32_dups;
    uint8_t f_flags, f_shift, f_max_exp, f_norm_exp;
    int num_channels; uint32_t channel_mask;
} Persist;

/* one metadata item as the tiny decoder reads it: items longer than its 1 KB buffer are skipped (data NULL) */
typedef struct { uint8_t id; int32_t len; const uint8_t *data; long data_off; } Meta;

static int read_terms (PcmBlock *b, Persist *ps, const Meta *m) {
    int n = m->len, i;
    if (n > MAX_NTERMS) return 0;
    ps->num_terms = b->num_terms = n;
    for (i = 0; i < n; i++) {
        DecorrPass *dp = &b->dp[n - 1 - i];
        dp->term = (int32_t)(m->data[i] & 0x1f) - 5;
        dp->delta = (m->data[i] >> 5) & 7;
        if (!dp->term || dp->term < -3 || (dp->term > MAX_TERM && dp->term < 17) || dp->term > 18) return 0;
    }
    return 1;
}

static int read_weights (PcmBlock *b, const Meta *m) {
    int n = m->len, k, t;
    const int8_t *p = (const int8_t *)m->data;
    if (!(b->flags & MONO_DATA)) n /= 2;
    if (n > b->num_terms) return 0;
    for (t = 0; t < b->num_terms; t++) b->dp[t].weight_A = b->dp[t].weight_B = 0;
    for (k = b->num_terms - 1; k >= 0 && n--; k--) {
        b->dp[k].weight_A = restore_weight (*p++);
        if (!(b->flags & MONO_DATA)) b->dp[k].weight_B = restore_weight (*p++);
    }
    return 1;
}

static int read_samples (PcmBlock *b, int version, const Meta *m) {
    const uint8_t *p = m->data, *e = p + m->len;
    int k, t, mono = (b->flags & MONO_DATA) ? 1 : 0;
#define S16(q) exp2s ((int16_t)le16 (q))
    for (t = 0; t < b->num_terms; t++) { memset (b->dp[t].samples_A, 0, sizeof b->dp[t].samples_A); memset (b->dp[t].samples_B, 0, sizeof b->dp[t].samples_B); }
    if (version == 0x402 && (b->flags & HYBRID_FLAG)) {          /* noise shaping error state (used only with a .wvc) */
        b->sh_err[0] = S16 (p); p += 2;
        if (!mono) { b->sh_err[1] = S16 (p); p += 2; }
    }
    for (k = b->num_terms - 1; k >= 0 && p < e; k--) {
        DecorrPass *dp = &b->dp[k];
        if (dp->term > MAX_TERM) {
            dp->samples_A[0] = S16 (p); dp->samples_A[1] = S16 (p + 2); p += 4;
            if (!mono) { dp->samples_B[0] = S16 (p); dp->samples_B[1] = S16 (p + 2); p += 4; }
        } else if (dp->term < 0) {
            dp->samples_A[0] = S16 (p); dp->samples_B[0] = S16 (p + 2); p += 4;
        } else {
            int i;
            for (i = 0; i < dp->term; i++) {
                dp->samples_A[i] = S16 (p); p += 2;
                if (!mono) { dp->samples_B[i] = S16 (p); p += 2; }
            }
        }
    }
#undef S16
    return p == e;
}

static int read_entropy (PcmBlock *b, const Meta *m) {
    const uint8_t *p = m->data;
    if (m->len != ((b->flags & MONO_DATA) ? 6 : 12)) return 0;
    b->w.c[0].median[0] = (uint32_t)exp2s (le16 (p)); b->w.c[0].median[1] = (uint32_t)exp2s (le16 (p + 2)); b->w.c[0].median[2] = (uint32_t)exp2s (le16 (p + 4));
    if (!(b->flags & MONO_DATA)) {
        b->w.c[1].median[0] = (uint32_t)exp2s (le16 (p + 6)); b->w.c[1].median[1] = (uint32_t)exp2s (le16 (p + 8)); b->w.c[1].median[2] = (uint32_t)exp2s (le16 (p + 10));
    }
    return 1;
}

static int read_hybrid (PcmBlock *b, const Meta *m) {
    const uint8_t *p = m->data, *e = p + m->len;
    int mono = (b->flags & MONO_DATA) ? 1 : 0, need = mono ? 2 : 4;
    if (!p || m->len < need * ((b->flags & HYBRID_BITRATE) ? 2 : 1)) return 0;
    if (b->flags & HYBRID_BITRATE) {
        b->w.c[0].slow_level = (uint32_t)exp2s (le16 (p)); p += 2;
        if (!mono) { b->w.c[1].slow_level = (uint32_t)exp2s (le16 (p)); p += 2; }
    }
    b->w.bitrate_acc[0] = (uint32_t)le16 (p) << 16; p += 2;
    if (!mono) { b->w.bitrate_acc[1] = (uint32_t)le16 (p) << 16; p += 2; }
    if (p < e) {
        if (p + need > e) return 0;
        b->w.bitrate_delta[0] = (uint32_t)exp2s ((int16_t)le16 (p)); p += 2;
        if (!mono) { b->w.bitrate_delta[1] = (uint32_t)exp2s ((int16_t)le16 (p)); p += 2; }
        if (p < e) return 0;
    } else
        b->w.bitrate_delta[0] = b->w.bitrate_delta[1] = 0;
    return 1;
}

/* Set up a PCM block from the metadata after its header at hdr (the tiny decoder's unpack_init: it reads items in order up to
   the audio bitstream, from the file, not bounded by the block's stated size). Returns 1, or 0 if the metadata is invalid. */
static int pcm_setup (const uint8_t *f, long flen, long hdr, PcmBlock *b, Persist *ps, int *bits_open) {
    const uint8_t *h = f + hdr;
    long q = hdr + 32;
    int version = le16 (h + 8);
    memset (b, 0, sizeof *b);
    b->index = le32 (h + 16); b->samples = le32 (h + 20); b->flags = le32 (h + 24); b->crc_expect = le32 (h + 28);
    b->crc = 0xffffffffu;
    b->num_terms = ps->num_terms;
    b->i32_sent = ps->i32_sent; b->i32_zeros = ps->i32_zeros; b->i32_ones = ps->i32_ones; b->i32_dups = ps->i32_dups;
    b->f_flags = ps->f_flags; b->f_shift = ps->f_shift; b->f_max_exp = ps->f_max_exp; b->f_norm_exp = ps->f_norm_exp;
    *bits_open = 0;
    for (;;) {
        Meta m; uint8_t id; int32_t len; long need;
        if (q + 2 > flen) { b->meta_end = q; return 1; }  /* out of metadata: the caller checks for the bitstream */
        id = f[q]; len = (int32_t)f[q + 1] << 1; q += 2;
        if (id & ID_LARGE) {
            if (q + 2 > flen) { b->meta_end = q; return 1; }
            len += ((int32_t)f[q] << 9) + ((int32_t)f[q + 1] << 17); q += 2;
            id &= (uint8_t)~ID_LARGE;
        }
        if (id & ID_ODD_SIZE) { id &= (uint8_t)~ID_ODD_SIZE; len--; }
        m.id = id; m.len = len; m.data = NULL; m.data_off = q;
        need = len + (len & 1);
        if (len && len <= 1024) {
            if (q + need > flen) { b->meta_end = q; return 1; }
            m.data = f + q;
        } else if (len && id != ID_WV_BITSTREAM && q + need > flen) { b->meta_end = q; return 1; }
        if (id == ID_WV_BITSTREAM) {
            /* the audio bitstream: the player sends its full (even) length; past it the core's window is 0xFF */
            if (len) {
                long full = (long)len + (len & 1);
                if (q + full > flen) full = flen - q;
                b->wv.buf = f + q; b->wv.len = (uint32_t)full; b->wv.open = 1; b->wv_len = len;
                *bits_open = (len <= 1024) ? 2 : 1;   /* 2: the tiny decoder held it in its buffer (length without the pad) */
            }
            b->meta_end = q + ((len && len <= 1024) ? need : 0);    /* where the tiny decoder's file position is now */
            return 1;
        }
        q += need;
        if (!m.data && len && id != ID_WVC_BITSTREAM && id != ID_WVX_BITSTREAM) {
            if (!(id & ID_OPTIONAL_DATA)) return 0;  /* a skipped item may only be an optional one */
            continue;
        }
        switch (id) {
        case ID_DUMMY: break;
        case ID_DECORR_TERMS: if (!read_terms (b, ps, &m)) return 0; break;
        case ID_DECORR_WEIGHTS: if (!read_weights (b, &m)) return 0; break;
        case ID_DECORR_SAMPLES: if (!read_samples (b, version, &m)) return 0; break;
        case ID_ENTROPY_VARS: if (!read_entropy (b, &m)) return 0; break;
        case ID_HYBRID_PROFILE: if (!read_hybrid (b, &m)) return 0; break;
        case ID_FLOAT_INFO:
            if (len != 4) return 0;
            ps->f_flags = b->f_flags = m.data[0]; ps->f_shift = b->f_shift = m.data[1];
            ps->f_max_exp = b->f_max_exp = m.data[2]; ps->f_norm_exp = b->f_norm_exp = m.data[3];
            break;
        case ID_INT32_INFO:
            if (len != 4) return 0;
            ps->i32_sent = b->i32_sent = m.data[0]; ps->i32_zeros = b->i32_zeros = m.data[1];
            ps->i32_ones = b->i32_ones = m.data[2]; ps->i32_dups = b->i32_dups = m.data[3];
            break;
        case ID_CHANNEL_INFO: {
            int k; uint32_t mask = 0;
            if (!len || len > 5) return 0;
            ps->num_channels = m.data[0];
            for (k = 1; k < len; k++) mask |= (uint32_t)m.data[k] << (8 * (k - 1));
            ps->channel_mask = mask;
            break;
        }
        case ID_CONFIG_BLOCK: case ID_SHAPING_WEIGHTS: case ID_WVC_BITSTREAM: case ID_WVX_BITSTREAM: break;
        default: if (!(id & ID_OPTIONAL_DATA)) return 0;
        }
    }
}

/* ================================================================== 6. host: the matching .wvc block (correction file) */

typedef struct { const uint8_t *d; size_t len, scan; unsigned used, missing, bad; } Wvc;

/* the .wvc block's own checksum (ID_BLOCK_CHECKSUM): 0 if the block is malformed or the checksum is wrong */
static int wvc_block_ok (const uint8_t *blk, uint32_t blen) {
    uint32_t bcount, bc;
    const uint8_t *dp;
    if (blen < 32 || le32 (blk + 4) + 8 > blen || le32 (blk + 4) + 8 < 32) return 0;
    bcount = le32 (blk + 4) - 24;
    dp = blk + 32;
    while (bcount >= 2) {
        uint8_t id = *dp++, c1 = *dp++;
        bc = (uint32_t)c1 << 1; bcount -= 2;
        if (id & ID_LARGE) {
            if (bcount < 2) return 0;
            bc += ((uint32_t)dp[0] << 9) + ((uint32_t)dp[1] << 17); dp += 2; bcount -= 2;
        }
        if (bcount < bc) return 0;
        if ((id & 0x3f) == ID_BLOCK_CHECKSUM) {
            int words = (int)(dp - 2 - blk) >> 1;
            const uint8_t *cp = blk;
            uint32_t cs = 0xffffffffu;
            if ((id & ID_ODD_SIZE) || bc < 2 || bc > 4) return 0;
            while (words--) { cs = cs * 3 + cp[0] + ((uint32_t)cp[1] << 8); cp += 2; }
            if (bc == 4) { if (le32 (dp) != cs) return 0; }
            else { cs ^= cs >> 16; if (dp[0] != (cs & 0xff) || dp[1] != ((cs >> 8) & 0xff)) return 0; }
        }
        bcount -= bc; dp += bc;
    }
    return bcount == 0;
}

static int read_shaping (PcmBlock *b, const uint8_t *p, uint32_t n) {
    int mono = (b->flags & MONO_DATA) ? 1 : 0;
    if (n == 2) {
        b->sh_acc[0] = (int32_t)((uint32_t)restore_weight ((int8_t)p[0]) << 16);
        b->sh_acc[1] = (int32_t)((uint32_t)restore_weight ((int8_t)p[1]) << 16);
        return 1;
    }
    if (n >= (uint32_t)(mono ? 4 : 8)) {
        b->sh_err[0] = exp2s ((int16_t)le16 (p)); b->sh_acc[0] = exp2s ((int16_t)le16 (p + 2)); p += 4;
        if (!mono) { b->sh_err[1] = exp2s ((int16_t)le16 (p)); b->sh_acc[1] = exp2s ((int16_t)le16 (p + 2)); p += 4; }
        if (n == (uint32_t)(mono ? 6 : 12)) {
            b->sh_delta[0] = exp2s ((int16_t)le16 (p));
            if (!mono) b->sh_delta[1] = exp2s ((int16_t)le16 (p + 2));
        }
        return 1;
    }
    return 0;
}

/* Find the .wvc block with the same index and length as this hybrid block (unpack_cap.c wvc_attach, wvs.c wvc_pair): earlier
   blocks are skipped, a later one means this block has none (it then decodes lossy). Sets b->wvc_ok, the correction
   bitstream and the shaping state, and replaces the CRC to check with the .wvc header's (over the lossless values). */
static void wvc_attach (Wvc *c, PcmBlock *b) {
    size_t pos = c->scan;
    if (!c->d || !b->samples || !(b->flags & HYBRID_FLAG) || !(b->flags & INITIAL_BLOCK)) return;
    while (pos + 32 <= c->len) {
        const uint8_t *h = c->d + pos;
        uint32_t blen, bidx, bsam, bfl;
        if (memcmp (h, "wvpk", 4)) { pos++; continue; }
        blen = le32 (h + 4) + 8; bidx = le32 (h + 16); bsam = le32 (h + 20); bfl = le32 (h + 24);
        if (blen < 32 || pos + blen > c->len) { pos = c->len; break; }      /* truncated: nothing more to use */
        if (bidx == b->index && bsam == b->samples && (bfl & INITIAL_BLOCK)) {
            const uint8_t *dp = h + 32, *ep = h + blen;
            c->scan = pos + blen;
            if (bfl != b->flags || !wvc_block_ok (h, blen)) { c->bad++; return; }
            while (dp + 2 <= ep) {
                uint8_t id = dp[0]; uint32_t len = (uint32_t)dp[1] << 1;
                dp += 2;
                if (id & ID_LARGE) { len += ((uint32_t)dp[0] << 9) + ((uint32_t)dp[1] << 17); dp += 2; }
                if (dp + len > ep) break;
                if ((id & 0x3f) == ID_SHAPING_WEIGHTS) {
                    if (!read_shaping (b, dp, len - ((id & ID_ODD_SIZE) ? 1 : 0))) {
                        c->bad++;
                        b->sh_acc[0] = b->sh_acc[1] = b->sh_delta[0] = b->sh_delta[1] = b->sh_err[0] = b->sh_err[1] = 0;
                        return;
                    }
                } else if ((id & 0x3f) == ID_WVC_BITSTREAM && len && !(id & ID_ODD_SIZE)) {
                    b->wvc.buf = dp; b->wvc.len = len; b->wvc.open = 1;
                }
                dp += len;
            }
            /* a .wvc block without a correction bitstream still decodes the lossless way (corrections 0) */
            b->wvc_ok = 1;
            b->crc_expect = le32 (h + 28);
            c->used++;
            return;
        }
        if ((int32_t)(bidx - b->index) > 0) break;       /* a later block: this one has none */
        pos += blen;
    }
    c->scan = pos;
    c->missing++;
}

/* =========================================================================================================== 7. bit reader */

/* the next byte of the window: the bitstream's bytes, then 0xFF (the sequencer pads the window with 0xFF) */
static uint8_t next_byte (Bits *bs) {
    uint8_t v = 0xff;
    if (bs->pos < bs->len) v = bs->buf[bs->pos];
    else bs->error = 1;
    bs->pos++;
    bs->cur = v;
    return v;
}

static uint32_t getbit (Bits *bs) {
    uint32_t bit;
    if (bs->bc) { bs->bc--; bit = bs->sr & 1; }
    else { bs->sr = next_byte (bs); bs->bc = 7; bit = bs->sr & 1; }
    bs->sr >>= 1;
    return bit;
}

/* nbits (0 .. 31) bits, least significant first; the bits above nbits in the result are not cleared (the caller masks) */
static uint32_t getbits (Bits *bs, int nbits) {
    uint32_t value;
    while (nbits > bs->bc) {
        bs->sr |= (uint32_t)next_byte (bs) << bs->bc;
        bs->bc += 8;
    }
    value = bs->sr;
    if (bs->bc > 32) {                         /* more than 32 bits were wanted at once: the register holds the newest byte's rest */
        bs->bc -= nbits;
        bs->sr = (uint32_t)bs->cur >> (8 - bs->bc);
    } else {
        bs->bc -= nbits;
        bs->sr = nbits >= 32 ? 0 : bs->sr >> nbits;
    }
    return value;
}

/* a value 0 .. maxcode in WavPack's minimum-redundancy code (words.c read_code) */
static uint32_t read_code (Bits *bs, uint32_t maxcode) {
    int bitcount = count_bits (maxcode);
    uint32_t extras = (uint32_t)(((uint64_t)1 << bitcount) - maxcode - 1), code;
    if (!bitcount) return 0;
    code = getbits (bs, bitcount - 1) & (uint32_t)(((uint64_t)1 << (bitcount - 1)) - 1);
    if (code >= extras) {
        code = (code << 1) - extras;
        if (getbit (bs)) code++;
    }
    return code;
}

/* ====================================================================================================== 8. entropy decoder */

#define LIMIT_ONES 16
#define SLS 8
#define SLO (1 << (SLS - 1))
#define GET_MED(c, n) (((c)->median[n] >> 4) + 1)

static void update_error_limit (Words *w, uint32_t flags) {
    int32_t bitrate_0 = (int32_t)(w->bitrate_acc[0] += w->bitrate_delta[0]) >> 16;
    if (flags & MONO_DATA) {
        if (flags & HYBRID_BITRATE) {
            int32_t slow_log_0 = (int32_t)((w->c[0].slow_level + SLO) >> SLS);
            w->c[0].error_limit = slow_log_0 - bitrate_0 > -0x100 ? (uint32_t)exp2s (slow_log_0 - bitrate_0 + 0x100) : 0;
        } else
            w->c[0].error_limit = (uint32_t)exp2s (bitrate_0);
    } else {
        int32_t bitrate_1 = (int32_t)(w->bitrate_acc[1] += w->bitrate_delta[1]) >> 16;
        if (flags & HYBRID_BITRATE) {
            int32_t slow_log_0 = (int32_t)((w->c[0].slow_level + SLO) >> SLS);
            int32_t slow_log_1 = (int32_t)((w->c[1].slow_level + SLO) >> SLS);
            if (flags & HYBRID_BALANCE) {
                int32_t balance = (slow_log_1 - slow_log_0 + bitrate_1 + 1) >> 1;
                if (balance > bitrate_0) { bitrate_1 = bitrate_0 * 2; bitrate_0 = 0; }
                else if (-balance > bitrate_0) { bitrate_0 = bitrate_0 * 2; bitrate_1 = 0; }
                else { bitrate_1 = bitrate_0 + balance; bitrate_0 = bitrate_0 - balance; }
            }
            w->c[0].error_limit = slow_log_0 - bitrate_0 > -0x100 ? (uint32_t)exp2s (slow_log_0 - bitrate_0 + 0x100) : 0;
            w->c[1].error_limit = slow_log_1 - bitrate_1 > -0x100 ? (uint32_t)exp2s (slow_log_1 - bitrate_1 + 0x100) : 0;
        } else {
            w->c[0].error_limit = (uint32_t)exp2s (bitrate_0);
            w->c[1].error_limit = (uint32_t)exp2s (bitrate_1);
        }
    }
}

/* the Elias-gamma-like count used for zero runs and long escapes: up to 32 ones, a zero, then that many - 1 bits; 0 if bad */
static int read_count (Bits *bs, uint32_t *out) {
    int cbits;
    uint32_t mask, v;
    for (cbits = 0; cbits < 33 && getbit (bs); ++cbits);
    if (cbits == 33) return 0;
    if (cbits < 2) { *out = (uint32_t)cbits; return 1; }
    for (mask = 1, v = 0; --cbits; mask <<= 1) if (getbit (bs)) v |= mask;
    *out = v | mask;
    return 1;
}

/* Decode the residuals of n frames into buf (interleaved for stereo); with a correction bitstream (cbs) also the corrections
   into cbuf. Returns the frames decoded: fewer than n means the bitstream is damaged (the caller mutes). (words.c get_words) */
static uint32_t get_words (int32_t *buf, uint32_t n, uint32_t flags, Words *w, Bits *bs, Bits *cbs, int32_t *cbuf) {
    EntropyChan *c = w->c;
    uint32_t total = (flags & MONO_DATA) ? n : n * 2, k;
    for (k = 0; k < total; k++) {
        uint32_t ones_count, low, mid, high;
        if (!(flags & MONO_DATA)) c = w->c + (k & 1);

        /* zero runs: only while all medians are tiny */
        if (!(w->c[0].median[0] & ~1u) && !w->holding_zero && !w->holding_one && !(w->c[1].median[0] & ~1u)) {
            if (w->zeros_acc) {
                if (--w->zeros_acc) {
                    c->slow_level -= (c->slow_level + SLO) >> SLS;
                    *buf++ = 0;
                    if (cbs) *cbuf++ = 0;
                    continue;
                }
            } else {
                if (!read_count (bs, &w->zeros_acc)) break;
                if (w->zeros_acc) {
                    c->slow_level -= (c->slow_level + SLO) >> SLS;
                    memset (w->c[0].median, 0, sizeof w->c[0].median);
                    memset (w->c[1].median, 0, sizeof w->c[1].median);
                    *buf++ = 0;
                    if (cbs) *cbuf++ = 0;
                    continue;
                }
            }
        }

        /* the unary part: the number of ones, two values per count with the holding bits */
        if (w->holding_zero)
            ones_count = (uint32_t)(w->holding_zero = 0);
        else {
            uint32_t next8;
            if (bs->bc < 8) {
                bs->sr |= (uint32_t)next_byte (bs) << bs->bc;
                next8 = bs->sr & 0xff;
                bs->bc += 8;
            } else
                next8 = bs->sr & 0xff;
            if (next8 == 0xff) {
                bs->bc -= 8;
                bs->sr >>= 8;
                for (ones_count = 8; ones_count < LIMIT_ONES + 1 && getbit (bs); ++ones_count);
                if (ones_count == LIMIT_ONES + 1) break;
                if (ones_count == LIMIT_ONES) {
                    uint32_t v;
                    if (!read_count (bs, &v)) break;
                    ones_count = v + LIMIT_ONES;
                }
            } else {
                ones_count = ones_count_table[next8];
                bs->bc -= (int32_t)ones_count + 1;
                bs->sr >>= ones_count + 1;
            }
            if (w->holding_one) {
                w->holding_one = ones_count & 1;
                ones_count = (ones_count >> 1) + 1;
            } else {
                w->holding_one = ones_count & 1;
                ones_count >>= 1;
            }
            w->holding_zero = (int32_t)(~w->holding_one & 1);
        }

        if ((flags & HYBRID_FLAG) && ((flags & MONO_DATA) || !(k & 1))) update_error_limit (w, flags);

        /* the range the count selects, from the medians (which adapt) */
        if (ones_count == 0) {
            low = 0; high = GET_MED (c, 0) - 1;
            c->median[0] -= ((c->median[0] + 126) / 128) * 2;
        } else {
            low = GET_MED (c, 0);
            c->median[0] += ((c->median[0] + 128) / 128) * 5;
            if (ones_count == 1) {
                high = low + GET_MED (c, 1) - 1;
                c->median[1] -= ((c->median[1] + 62) / 64) * 2;
            } else {
                low += GET_MED (c, 1);
                c->median[1] += ((c->median[1] + 64) / 64) * 5;
                if (ones_count == 2) {
                    high = low + GET_MED (c, 2) - 1;
                    c->median[2] -= ((c->median[2] + 30) / 32) * 2;
                } else {
                    low += (ones_count - 2) * GET_MED (c, 2);     /* 32-bit wrap-around, as in the core (reference 15.7) */
                    high = low + GET_MED (c, 2) - 1;
                    c->median[2] += ((c->median[2] + 32) / 32) * 5;
                }
            }
        }

        /* the value inside the range: exact (lossless), or bisected down to the error limit (hybrid) */
        mid = (high + low + 1) >> 1;
        if (!c->error_limit)
            mid = read_code (bs, high - low) + low;
        else
            while (high - low > c->error_limit) {
                if (getbit (bs)) mid = (high + (low = mid) + 1) >> 1;
                else mid = ((high = mid - 1) + low + 1) >> 1;
            }

        {
            uint32_t sign = getbit (bs);
            *buf++ = sign ? (int32_t)~mid : (int32_t)mid;
            if (cbs) {
                if (c->error_limit) {
                    uint32_t value = read_code (cbs, high - low) + low;
                    *cbuf++ = sign ? (int32_t)(mid - value) : (int32_t)(value - mid);
                } else
                    *cbuf++ = 0;
            }
        }

        if (flags & HYBRID_BITRATE) c->slow_level = c->slow_level - ((c->slow_level + SLO) >> SLS) + (uint32_t)mylog2 (mid);
    }
    return (flags & MONO_DATA) ? k : k / 2;
}

/* ======================================================================================================= 9. decorrelation */

/* (weight * sample + 512) >> 10 with a product wide enough never to overflow, as every decorr_* core computes it. (The tiny
   decoder splits the product for samples outside 16 bits; the two agree unless the product would overflow 32 bits, which
   only damaged data can cause.) */
static int32_t apply_weight (int32_t weight, int64_t sample) { return (int32_t)(((int64_t)weight * sample + 512) >> 10); }

static void update_weight (int32_t *weight, int32_t delta, int64_t source, int32_t result) {
    if (source && result) *weight += ((source < 0) != (result < 0)) ? -delta : delta;
}
static void update_weight_clip (int32_t *weight, int32_t delta, int32_t source, int32_t result) {
    if (source && result) {
        if ((source ^ result) < 0) { if ((*weight -= delta) < -1024) *weight = -1024; }
        else if ((*weight += delta) > 1024) *weight = 1024;
    }
}

/* the term 17 / 18 prediction from the last two values (in the core 34 bits wide: no 32-bit wrap) */
static int64_t predict (int32_t term, int32_t s0, int32_t s1) {
    return term == 17 ? 2 * (int64_t)s0 - s1 : (3 * (int64_t)s0 - s1) >> 1;
}

/* one stereo term over the whole chunk (buf interleaved A, B) */
static void decorr_stereo (DecorrPass *dp, int32_t *buf, uint32_t n) {
    int32_t delta = dp->delta, wA = dp->weight_A, wB = dp->weight_B, sam_A, sam_B;
    int32_t *p, *e = buf + 2 * (size_t)n;
    switch (dp->term) {
    case 17: case 18:
        for (p = buf; p < e; p += 2) {
            int64_t pa = predict (dp->term, dp->samples_A[0], dp->samples_A[1]), pb;
            dp->samples_A[1] = dp->samples_A[0];
            dp->samples_A[0] = add32 (apply_weight (wA, pa), p[0]);
            update_weight (&wA, delta, pa, p[0]);
            p[0] = dp->samples_A[0];
            pb = predict (dp->term, dp->samples_B[0], dp->samples_B[1]);
            dp->samples_B[1] = dp->samples_B[0];
            dp->samples_B[0] = add32 (apply_weight (wB, pb), p[1]);
            update_weight (&wB, delta, pb, p[1]);
            p[1] = dp->samples_B[0];
        }
        break;
    case -1:
        for (p = buf; p < e; p += 2) {
            sam_A = add32 (p[0], apply_weight (wA, dp->samples_A[0]));
            update_weight_clip (&wA, delta, dp->samples_A[0], p[0]);
            p[0] = sam_A;
            dp->samples_A[0] = add32 (p[1], apply_weight (wB, sam_A));
            update_weight_clip (&wB, delta, sam_A, p[1]);
            p[1] = dp->samples_A[0];
        }
        break;
    case -2:
        for (p = buf; p < e; p += 2) {
            sam_B = add32 (p[1], apply_weight (wB, dp->samples_B[0]));
            update_weight_clip (&wB, delta, dp->samples_B[0], p[1]);
            p[1] = sam_B;
            dp->samples_B[0] = add32 (p[0], apply_weight (wA, sam_B));
            update_weight_clip (&wA, delta, sam_B, p[0]);
            p[0] = dp->samples_B[0];
        }
        break;
    case -3:
        for (p = buf; p < e; p += 2) {
            sam_A = add32 (p[0], apply_weight (wA, dp->samples_A[0]));
            update_weight_clip (&wA, delta, dp->samples_A[0], p[0]);
            sam_B = add32 (p[1], apply_weight (wB, dp->samples_B[0]));
            update_weight_clip (&wB, delta, dp->samples_B[0], p[1]);
            p[0] = dp->samples_B[0] = sam_A;
            p[1] = dp->samples_A[0] = sam_B;
        }
        break;
    default: {                                    /* terms 1 .. 8: the value term samples back, in a circular history */
        int m = 0, k = dp->term & (MAX_TERM - 1);
        for (p = buf; p < e; p += 2) {
            sam_A = dp->samples_A[m];
            dp->samples_A[k] = add32 (apply_weight (wA, sam_A), p[0]);
            update_weight (&wA, delta, sam_A, p[0]);
            p[0] = dp->samples_A[k];
            sam_B = dp->samples_B[m];
            dp->samples_B[k] = add32 (apply_weight (wB, sam_B), p[1]);
            update_weight (&wB, delta, sam_B, p[1]);
            p[1] = dp->samples_B[k];
            m = (m + 1) & (MAX_TERM - 1);
            k = (k + 1) & (MAX_TERM - 1);
        }
        if (m) {                                  /* rotate the history so that it starts at index 0 again */
            int32_t t[MAX_TERM]; int i;
            memcpy (t, dp->samples_A, sizeof t);
            for (i = 0; i < MAX_TERM; i++) dp->samples_A[i] = t[(m + i) & (MAX_TERM - 1)];
            memcpy (t, dp->samples_B, sizeof t);
            for (i = 0; i < MAX_TERM; i++) dp->samples_B[i] = t[(m + MAX_TERM + i) & (MAX_TERM - 1)];
        }
    }
    }
    dp->weight_A = (int16_t)wA; dp->weight_B = (int16_t)wB;       /* weights are 16 bits wide (decorr_pass, the RTL) */
}

/* Terms -1 and -2 in a hybrid lossless block with CROSS_DECORR: the lossy pass above, plus the change it makes to the
   corrections d (corrected minus lossy value, interleaved like buf): those terms feed the other channel's corrected value
   into one product. Every other term leaves the corrections unchanged. (unpack_cap.c decorr_stereo_pass_x) As the RTL
   (decorr_term_neg1 / neg2, decorr_stage) the corrected product is exact: w * (sam + d) without a 32-bit wrap of sam + d
   (w*sam + w*d there); unpack_cap.c's add32 differs only when sam + d leaves 32 bits, i.e. on damaged data. */
static void decorr_stereo_x (DecorrPass *dp, int32_t *buf, int32_t *d, uint32_t n) {
    int32_t delta = dp->delta, wA = dp->weight_A, wB = dp->weight_B, sam, p_lossy, p_corr;
    int32_t *p, *e = buf + 2 * (size_t)n;
    if (dp->term == -1)
        for (p = buf; p < e; p += 2, d += 2) {
            sam = dp->samples_A[0];
            p_lossy = apply_weight (wA, sam);
            update_weight_clip (&wA, delta, sam, p[0]);
            sam = p[0] = add32 (p[0], p_lossy);
            p_lossy = apply_weight (wB, sam);
            p_corr = apply_weight (wB, (int64_t)sam + d[0]);
            d[1] = add32 (d[1], sub32 (p_corr, p_lossy));
            update_weight_clip (&wB, delta, sam, p[1]);
            p[1] = dp->samples_A[0] = add32 (p[1], p_lossy);
        }
    else
        for (p = buf; p < e; p += 2, d += 2) {
            sam = dp->samples_B[0];
            p_lossy = apply_weight (wB, sam);
            update_weight_clip (&wB, delta, sam, p[1]);
            sam = p[1] = add32 (p[1], p_lossy);
            p_lossy = apply_weight (wA, sam);
            p_corr = apply_weight (wA, (int64_t)sam + d[1]);
            d[0] = add32 (d[0], sub32 (p_corr, p_lossy));
            update_weight_clip (&wA, delta, sam, p[0]);
            p[0] = dp->samples_B[0] = add32 (p[0], p_lossy);
        }
    dp->weight_A = (int16_t)wA; dp->weight_B = (int16_t)wB;
}

static void decorr_mono (DecorrPass *dp, int32_t *buf, uint32_t n) {
    int32_t delta = dp->delta, wA = dp->weight_A, sam;
    int32_t *p, *e = buf + n;
    switch (dp->term) {
    case 17: case 18:
        for (p = buf; p < e; p++) {
            int64_t pa = predict (dp->term, dp->samples_A[0], dp->samples_A[1]);
            dp->samples_A[1] = dp->samples_A[0];
            dp->samples_A[0] = add32 (apply_weight (wA, pa), p[0]);
            update_weight (&wA, delta, pa, p[0]);
            p[0] = dp->samples_A[0];
        }
        break;
    default: {
        int m = 0, k = dp->term & (MAX_TERM - 1);
        for (p = buf; p < e; p++) {
            sam = dp->samples_A[m];
            dp->samples_A[k] = add32 (apply_weight (wA, sam), p[0]);
            update_weight (&wA, delta, sam, p[0]);
            p[0] = dp->samples_A[k];
            m = (m + 1) & (MAX_TERM - 1);
            k = (k + 1) & (MAX_TERM - 1);
        }
        if (m) {
            int32_t t[MAX_TERM]; int i;
            memcpy (t, dp->samples_A, sizeof t);
            for (i = 0; i < MAX_TERM; i++) dp->samples_A[i] = t[(m + i) & (MAX_TERM - 1)];
        }
    }
    }
    dp->weight_A = (int16_t)wA;
}

/* ================================================================================================== 10. post-processing */

/* |x| as the core's mute check computes it: 32-bit, so -2^31 stays negative */
static int32_t abs32 (int32_t x) { return x < 0 ? (int32_t)(0u - (uint32_t)x) : x; }

/* the mute limit: a value whose magnitude exceeds it means the block is damaged (2^MAG + 2, doubled for lossy hybrid) */
static int32_t mute_limit (const PcmBlock *b) {
    uint32_t lim = (1u << ((b->flags & MAG_MASK) >> MAG_LSB)) + 2;
    if ((b->flags & HYBRID_FLAG) && !b->wvc_ok) lim *= 2;
    return (int32_t)lim;
}

/* noise shaping of one channel (hybrid lossless): returns the output value and updates the channel's state */
static int32_t shape (PcmBlock *b, int ch, int32_t corrected, int32_t correction) {
    int32_t weight = (b->sh_acc[ch] = add32 (b->sh_acc[ch], b->sh_delta[ch])) >> 16;
    int32_t err = b->sh_err[ch];
    int32_t temp = -apply_weight (weight, err);
    if ((b->flags & NEW_SHAPING) && weight < 0 && temp) {
        if (temp == err) temp = (temp < 0) ? temp + 1 : temp - 1;
        b->sh_err[ch] = sub32 (temp, correction);
    } else
        b->sh_err[ch] = (int32_t)(0u - (uint32_t)correction);
    return sub32 (corrected, temp);
}

/* the last step (unpack.c fixup_samples): float to clipped 24-bit integers, or the int32 bit restoration, the hybrid clip and
   the shift. count = values (frames x channels as decoded). */
static void fixup (const PcmBlock *b, int32_t *buf, uint32_t count) {
    uint32_t flags = b->flags, i;
    int shift = (int)((flags & SHIFT_MASK) >> SHIFT_LSB);
    if (flags & FLOAT_DATA) {
        int fs = (int)b->f_max_exp - (int)b->f_norm_exp + (int)b->f_shift;
        if (fs > 32) fs = 32; else if (fs < -32) fs = -32;
        for (i = 0; i < count; i++) {
            int32_t v = buf[i];
            if (fs > 0) v = shl32 (v, fs); else if (fs < 0) v = sar32 (v, -fs);     /* a shift of 32: the RTL's result */
            if (v > 8388607) v = 8388607; else if (v < -8388608) v = -8388608;
            buf[i] = v;
        }
        return;
    }
    if (flags & INT32_DATA) {
        int sent = b->i32_sent & 0x1f, zeros = b->i32_zeros & 0x1f, ones = b->i32_ones & 0x1f, dups = b->i32_dups & 0x1f;
        if (!sent && (zeros + ones + dups)) {
            /* as libwavpack 5.9.0: the low bits are restored per value; only a 32-bit lossy block first turns up to 8 of
               them into the shift */
            if ((flags & HYBRID_FLAG) && !b->wvc_ok && (flags & BYTES_STORED) == 3)
                while (shift < 8 && (zeros + ones + dups)) {
                    if (zeros) zeros--; else if (ones) ones--; else dups--;
                    shift++;
                }
            for (i = 0; i < count; i++) {
                int32_t v = buf[i];
                if (zeros) v = shl32 (v, zeros);
                else if (ones) v = sub32 (shl32 (add32 (v, 1), ones), 1);
                else if (dups) v = sub32 (shl32 (add32 (v, v & 1), dups), v & 1);
                buf[i] = v;
            }
        } else
            shift += zeros + sent + ones + dups;
    }
    if ((flags & HYBRID_FLAG) && !b->wvc_ok) {          /* lossy: clip to the container first */
        int32_t lo, hi;
        switch (flags & BYTES_STORED) {
        case 0: lo = -128; hi = 127; break;
        case 1: lo = -32768; hi = 32767; break;
        case 2: lo = -8388608; hi = 8388607; break;
        default: lo = INT32_MIN; hi = INT32_MAX; break;
        }
        lo = sar32 (lo, shift); hi = sar32 (hi, shift);
        for (i = 0; i < count; i++) {
            if (buf[i] < lo) buf[i] = shl32 (lo, shift);
            else if (buf[i] > hi) buf[i] = shl32 (hi, shift);
            else buf[i] = shl32 (buf[i], shift);
        }
    } else if (shift)
        for (i = 0; i < count; i++) buf[i] = shl32 (buf[i], shift);
}

/* ========================================================================================== 11. chunk sequencer + core */

typedef struct { int32_t *buf, *cbuf; uint32_t cap; } Scratch;

/* The decode core on one chunk of n frames (the tiny decoder's unpack_samples): entropy decoding, each decorrelation term over
   the whole chunk, then post-processing. out gets n frames (2 values per frame for stereo and false stereo). A chunk that hits
   damage is all zeros and sets b->muted. */
static void core_chunk (PcmBlock *b, int32_t *out, uint32_t n, Scratch *s) {
    uint32_t flags = b->flags, i, k, crc = b->crc;
    int32_t lim = mute_limit (b);
    int mono = (flags & MONO_DATA) ? 1 : 0, t;
    int32_t *cb = s->cbuf;

    if (b->wvc_ok && !b->wvc.open) memset (cb, 0, sizeof (int32_t) * 2 * n);
    i = get_words (out, n, flags, &b->w, &b->wv, (b->wvc_ok && b->wvc.open) ? &b->wvc : NULL, cb);

    for (t = 0; t < b->num_terms; t++) {
        DecorrPass *dp = &b->dp[t];
        if (mono) decorr_mono (dp, out, n);
        else if (b->wvc_ok && (flags & CROSS_DECORR) && (dp->term == -1 || dp->term == -2)) decorr_stereo_x (dp, out, cb, n);
        else decorr_stereo (dp, out, n);
    }

    if (!b->wvc_ok) {
        if (mono) {
            for (k = 0; k < i; k++) {
                if (abs32 (out[k]) > lim) { i = k; break; }
                crc = add32 (mul32 (crc, 3), out[k]);
            }
        } else
            for (k = 0; k < i; k++) {
                int32_t *p = out + 2 * k;
                if (flags & JOINT_STEREO) { p[1] = sub32 (p[1], p[0] >> 1); p[0] = add32 (p[0], p[1]); }
                if (abs32 (p[0]) > lim || abs32 (p[1]) > lim) { i = k; break; }
                crc = add32 (mul32 (add32 (mul32 (crc, 3), p[0]), 3), p[1]);
            }
    } else {                                       /* hybrid lossless: add the corrections, shape, check */
        if (mono) {
            for (k = 0; k < i; k++) {
                int32_t v = add32 (out[k], cb[k]);
                if (flags & HYBRID_SHAPE) v = shape (b, 0, v, cb[k]);
                if (abs32 (v) > lim) { i = k; break; }
                crc = add32 (mul32 (crc, 3), v);
                out[k] = v;
            }
        } else
            for (k = 0; k < i; k++) {
                int32_t l = out[2 * k], r = out[2 * k + 1];
                int32_t lc = add32 (l, cb[2 * k]), rc = add32 (r, cb[2 * k + 1]);
                if (flags & JOINT_STEREO) {
                    rc = sub32 (rc, lc >> 1); lc = add32 (lc, rc);
                    r = sub32 (r, l >> 1); l = add32 (l, r);
                }
                if (flags & HYBRID_SHAPE) { l = shape (b, 0, lc, sub32 (lc, l)); r = shape (b, 1, rc, sub32 (rc, r)); }
                else { l = lc; r = rc; }
                if (abs32 (l) > lim || abs32 (r) > lim) { i = k; break; }
                crc = add32 (mul32 (add32 (mul32 (crc, 3), l), 3), r);
                out[2 * k] = l; out[2 * k + 1] = r;
            }
    }

    if (i != n) {                                  /* damage: the whole chunk is silent, and so is the rest of the block */
        memset (out, 0, sizeof (int32_t) * (mono && !(flags & FALSE_STEREO) ? 1 : 2) * n);
        b->muted = 1;
        i = n;
    }
    fixup (b, out, mono ? i : 2 * i);
    if (flags & FALSE_STEREO)                      /* one channel decoded, two output */
        for (k = i; k--;) { out[2 * k + 1] = out[k]; out[2 * k] = out[k]; }
    b->crc = crc;
}

typedef struct { unsigned retries; } SeqStats;

/* The sequencer (stream_decoder.v) on one block: chunks of `chunk` frames from the block's start. The core sees a window of at
   most 4096 compressed bytes per chunk (at the end of the payload: what is left plus up to 256 bytes of 0xFF). A chunk that
   needs more than a window cut at 4096 bytes is undone and decoded again with half the frames (down to 64; the next chunk
   starts at the full size again); one that still does not fit, or that runs past the padded end, is damage (muted). After a
   mute the rest of the block is zeros. out gets samples x wpf values. Returns 1 if the block's CRC matched. */
static int sequencer_block (PcmBlock *b, int32_t *out, int wpf, int chunk, Scratch *s, SeqStats *st) {
    uint32_t done = 0;
    while (done < b->samples) {
        uint32_t n = b->samples - done;
        if (n > (uint32_t)chunk) n = (uint32_t)chunk;
        if (b->muted) {
            memset (out + (size_t)done * wpf, 0, sizeof (int32_t) * wpf * n);
            done += n;
            continue;
        }
        for (;;) {
            PcmBlock before = *b;
            uint32_t rem1 = b->wv.len > before.wv.pos ? b->wv.len - before.wv.pos : 0, used1, used2 = 0, rem2 = 0;
            int over = 0, cut;
            core_chunk (b, out + (size_t)done * wpf, n, s);
            if (b->muted) break;
            used1 = b->wv.pos - before.wv.pos;
            cut = rem1 > CORE_WIN;
            if (cut ? used1 > CORE_WIN : used1 > rem1 + CORE_PAD) over = cut ? 1 : 2;
            if (b->wvc_ok && b->wvc.open) {
                rem2 = b->wvc.len > before.wvc.pos ? b->wvc.len - before.wvc.pos : 0;
                used2 = b->wvc.pos - before.wvc.pos;
                if (rem2 > CORE_WIN ? used2 > CORE_WIN : used2 > rem2 + CORE_PAD) { if (rem2 > CORE_WIN) { if (!over) over = 1; } else over = 2; }
            }
            if (over == 1 && n > CHUNK_MIN) {      /* ran past a cut window: undo and retry with half the frames */
                *b = before;
                n /= 2;
                st->retries++;
                continue;
            }
            if (over) {                            /* still too long at 64 frames, or past the end of the payload: damage */
                memset (out + (size_t)done * wpf, 0, sizeof (int32_t) * wpf * n);
                b->muted = 1;
            }
            break;
        }
        done += n;
    }
    return !b->muted && b->crc == b->crc_expect;
}

/* ================================================================================== 12. DSD block decoder (dsd_core.v) */

typedef struct { const uint8_t *p, *end; uint32_t low, high, value; } RangeCoder;

#define DSD_BYTE_READY(low, high) (!(((low) ^ (high)) & 0xff000000u))
#define DSD_MUTE    0x55            /* the byte a muted DSD frame plays (dsd_core) */
#define DSD_SILENCE 0x69            /* DSD idle pattern: gaps and padding (stream_dsd) */

/* For 1 <= d < 2^16: L = ceil(log2 d), R = ceil(2^(32+L) / d), rp = R - 2^32; then floor(N / d) = ((N << 32) + N * rp) >> (32 + L)
   for every 32-bit N. The hardware makes R with a bit-serial division at block start and divides with one multiply. */
static void dsd_recip (uint32_t d, uint32_t *rp, int *L) {
    int l = 0, i;
    uint64_t num, q = 0, rem = 0;
    while ((1u << l) < d) l++;
    num = (uint64_t)1 << (32 + l);
    for (i = 48; i >= 0; i--) {
        rem = (rem << 1) | ((num >> i) & 1);
        q <<= 1;
        if (rem >= d) { rem -= d; q |= 1; }
    }
    if (rem) q++;
    *rp = (uint32_t)(q - ((uint64_t)1 << 32));
    *L = l;
}
static uint32_t dsd_div (uint32_t n, uint32_t rp, int L) {
    uint64_t lo = (uint64_t)n * rp;
    return (uint32_t)(((uint64_t)n + (lo >> 32)) >> L);
}

#define DSD_MAX_HISTORY_BITS 5
#define DSD_MAX_BYTES_PER_BIN 1280

/* fast mode (1): a range coder with byte probabilities per history bin. sum: the cumulative tables (8192 x 16 bits). */
static int dsd_fast (RangeCoder *r, const uint8_t *bp, const uint8_t *ep, uint32_t frames, int stereo, uint8_t *out, uint32_t *crc,
                     uint32_t *good, uint16_t (*sum)[256]) {
    uint32_t tot[1 << DSD_MAX_HISTORY_BITS], rp[1 << DSD_MAX_HISTORY_BITS];
    int L[1 << DSD_MAX_HISTORY_BITS], history_bins, b, i;
    unsigned max_probability;
    uint32_t total = 0, p0 = 0, p1 = 0, n = frames * (stereo ? 2 : 1), k;
    if (bp == ep) return 0;
    { int hb = *bp++; if (bp == ep || hb > DSD_MAX_HISTORY_BITS) return 0; history_bins = 1 << hb; }
    max_probability = *bp++;
    if (max_probability < 0xff) {                 /* run-length coded probabilities, summed as they arrive */
        uint32_t idx = 0, nent = 256u * (uint32_t)history_bins, run = 0;
        while (idx < nent && bp < ep) {
            int code = *bp++;
            if (code > (int)max_probability) {
                int z = code - (int)max_probability;
                while (idx < nent && z--) { if (!(idx & 255)) run = 0; sum[idx >> 8][idx & 255] = (uint16_t)run; idx++; }
            } else if (code) {
                if (!(idx & 255)) run = 0;
                run += (uint32_t)code;
                sum[idx >> 8][idx & 255] = (uint16_t)run; idx++;
            } else break;
        }
        if (idx < nent) return 0;
        if (bp < ep && *bp++) return 0;
    } else if (ep - bp > 256 * history_bins) {
        uint32_t idx, run = 0;
        for (idx = 0; idx < 256u * (uint32_t)history_bins; idx++) {
            if (!(idx & 255)) run = 0;
            run += *bp++;
            sum[idx >> 8][idx & 255] = (uint16_t)run;
        }
    } else return 0;
    for (b = 0; b < history_bins; b++) {
        tot[b] = sum[b][255];
        total += tot[b];
        if (tot[b]) dsd_recip (tot[b], &rp[b], &L[b]);
    }
    if (ep - bp < 4 || total > (uint32_t)history_bins * DSD_MAX_BYTES_PER_BIN) return 0;
    r->value = 0;
    for (i = 4; i--;) r->value = (r->value << 8) | *bp++;
    r->low = 0; r->high = 0xffffffffu; r->p = bp; r->end = ep;
    for (k = 0; k < n; k++) {
        uint32_t mult, V, c = 0, plow = 0, phigh, low_old;
        int bit;
        *good = stereo ? k >> 1 : k;
        if (!tot[p0]) return 0;
        mult = dsd_div (r->high - r->low, rp[p0], L[p0]);
        if (!mult) {                              /* the range is too small for this bin: restart the coder */
            if (r->end - r->p < 4) return 0;
            for (i = 4; i--;) r->value = (r->value << 8) | *r->p++;
            r->low = 0; r->high = 0xffffffffu;
            mult = dsd_div (r->high, rp[p0], L[p0]);
            if (!mult) return 0;
        }
        V = r->value - r->low;
        for (bit = 7; bit >= 0; bit--) {          /* the smallest c with sum[c] * mult > V: an 8-step binary search */
            uint32_t t = c + (1u << bit) - 1;
            uint32_t P = (uint32_t)((uint64_t)sum[p0][t] * mult);
            if (P <= V) { c = t + 1; plow = P; }
        }
        phigh = (uint32_t)((uint64_t)sum[p0][c] * mult);
        if (phigh <= V) return 0;
        out[k] = (uint8_t)c;
        low_old = r->low;
        r->low = low_old + plow;
        r->high = low_old + phigh - 1;
        *crc += (*crc << 1) + c;
        if (!stereo) p0 = c & (uint32_t)(history_bins - 1);
        else { p0 = p1; p1 = c & (uint32_t)(history_bins - 1); }
        while (DSD_BYTE_READY (r->high, r->low)) {
            if (r->p >= r->end) return 0;
            r->value = (r->value << 8) | *r->p++; r->high = (r->high << 8) | 0xff; r->low <<= 8;
        }
    }
    *good = frames;
    return 1;
}

/* high mode (3): one coded bit at a time against an adaptive probability from a noise-shaping filter's state */
#define PTABLE_BINS 256
#define DSD_UP   0x010000fe
#define DSD_DOWN 0x00010000
#define VALUE_ONE (1 << 20)

typedef struct { uint32_t value, f0, f1, f2, f3, f4, f5, f6, factor, byte; } DsdFilter;   /* 32-bit registers */

static uint32_t asr (uint32_t v, int n) { return (uint32_t)((int32_t)v >> n); }

/* WavPack's init_ptable, its loops stopping once value reaches DOWN (nothing changes after that) */
static void dsd_ptable (uint32_t *table, int rate_i) {
    int32_t value = 0x808000;
    int64_t rate = (int64_t)rate_i << 8, c;
    int i;
    for (c = (rate + 128) >> 8; c-- && value != DSD_DOWN;) value += (DSD_DOWN - value) >> 8;
    for (i = 0; i < PTABLE_BINS / 2; ++i) {
        table[i] = (uint32_t)value;
        table[PTABLE_BINS - 1 - i] = (uint32_t)(0x100ffff - value);
        if (value > 0x010000) {
            rate += (rate * 20 + 128) >> 8;
            for (c = (rate + 64) >> 7; c-- && value != DSD_DOWN;) value += (DSD_DOWN - value) >> 8;
        }
    }
}

/* f6 * factor >> 2: the low 32 bits of the product, arithmetic shift */
static uint32_t f6xf (const DsdFilter *f) { return asr ((uint32_t)((uint64_t)(int64_t)(int32_t)f->f6 * (uint64_t)(int64_t)(int32_t)f->factor), 2); }

static int dsd_high_bit (RangeCoder *r, uint32_t *ptable, DsdFilter *sp) {
    uint32_t *pp = ptable + ((sp->value >> 8) & 0xff);
    uint32_t split = r->low + ((r->high - r->low) >> 8) * (*pp >> 16), t;
    if (r->value <= split) { r->high = split; *pp += asr (DSD_UP - *pp, 8); sp->f0 = 0xffffffffu; }
    else { r->low = split + 1; *pp += asr (DSD_DOWN - *pp, 8); sp->f0 = 0; }
    while (DSD_BYTE_READY (r->high, r->low)) {
        if (r->p >= r->end) return 0;
        r->value = (r->value << 8) | *r->p++; r->high = (r->high << 8) | 0xff; r->low <<= 8;
    }
    sp->value += sp->f6 << 3;
    sp->byte = (sp->byte << 1) | (sp->f0 & 1);
    t = sp->value - (sp->f6 << 4);
    sp->factor += (asr (sp->value ^ sp->f0, 31) | 1) & asr (sp->value ^ t, 31);
    sp->f1 += asr ((sp->f0 & VALUE_ONE) - sp->f1, 6);
    sp->f2 += asr ((sp->f0 & VALUE_ONE) - sp->f2, 4);
    sp->f3 += asr (sp->f2 - sp->f3, 4);
    sp->f4 += asr (sp->f3 - sp->f4, 4);
    sp->value = asr (sp->f4 - sp->f5, 4);
    sp->f5 += sp->value;
    sp->f6 += asr (sp->value - sp->f6, 3);
    sp->value = sp->f1 - sp->f5 + f6xf (sp);
    return 1;
}

static int dsd_high (RangeCoder *r, const uint8_t *bp, const uint8_t *ep, uint32_t frames, int stereo, uint8_t *out, uint32_t *crc, uint32_t *good) {
    uint32_t ptable[PTABLE_BINS], k;
    DsdFilter f[2];
    int ch, i, rate_i, rate_s, nch = stereo ? 2 : 1;
    memset (f, 0, sizeof f);
    if (ep - bp < (stereo ? 20 : 13)) return 0;
    rate_i = *bp++; rate_s = *bp++;
    if (rate_s != 20) return 0;
    dsd_ptable (ptable, rate_i);
    for (ch = 0; ch < nch; ch++) {
        DsdFilter *sp = &f[ch];
        sp->f1 = (uint32_t)*bp++ << 12; sp->f2 = (uint32_t)*bp++ << 12; sp->f3 = (uint32_t)*bp++ << 12;
        sp->f4 = (uint32_t)*bp++ << 12; sp->f5 = (uint32_t)*bp++ << 12; sp->f6 = 0;
        sp->factor = (uint32_t)(int32_t)(int16_t)(uint16_t)((uint32_t)bp[0] | ((uint32_t)bp[1] << 8)); bp += 2;
    }
    r->high = 0xffffffffu; r->low = 0; r->value = 0;
    for (i = 4; i--;) r->value = (r->value << 8) | *bp++;
    r->p = bp; r->end = ep;
    for (k = 0; k < frames; k++) {
        int bit;
        *good = k;
        for (ch = 0; ch < nch; ch++) f[ch].value = f[ch].f1 - f[ch].f5 + f6xf (&f[ch]);
        for (bit = 0; bit < 8; bit++) for (ch = 0; ch < nch; ch++) if (!dsd_high_bit (r, ptable, &f[ch])) return 0;
        for (ch = 0; ch < nch; ch++) {
            uint8_t byte = (uint8_t)(f[ch].byte & 0xff);
            out[stereo ? 2 * k + (uint32_t)ch : k] = byte;
            *crc += (*crc << 1) + byte;
            f[ch].factor -= asr (f[ch].factor + 512, 10);
        }
    }
    *good = frames;
    return 1;
}

/* One DSD block (its ID_DSD_BLOCK payload) -> frames x 2 bytes, L R interleaved (mono duplicated, as the core emits it).
   Returns 0 decoded and the CRC matched; 1 CRC mismatch (only the final frame is muted: the core holds one frame back until
   it knows); 2 undecodable: a bad header or table mutes the whole block, an error inside the data mutes the frame where it
   happened and every frame after it. Muted frames are 0x55. *mode = 0 raw / 1 fast / 3 high (-1: unusable header). */
static int dsd_block (const uint8_t *blob, long len, uint32_t frames, uint32_t flags, uint32_t hdr_crc, uint8_t *out, int *mode,
                      uint16_t (*sum)[256]) {
    const uint8_t *bp = blob, *ep = blob + len;
    int mono = (flags & MONO_DATA) ? 1 : 0, ok = 0, rc = 0;
    uint32_t crc = 0xffffffffu, k, good = 0;
    RangeCoder r;
    memset (&r, 0, sizeof r);
    *mode = -1;
    if (len < 2 || blob[0] > 31) goto mute_all;
    bp++;                                          /* the DSD multiplier (log2): the stream's, checked by the host */
    *mode = *bp++;
    if (*mode == 0) {
        uint32_t n = frames * (mono ? 1 : 2);
        if ((uint32_t)(ep - bp) != n) goto mute_all;
        for (k = 0; k < n; k++) crc += (crc << 1) + (out[k] = bp[k]);
        good = frames;
        ok = 1;
    } else if (*mode == 1) ok = dsd_fast (&r, bp, ep, frames, !mono, out, &crc, &good, sum);
    else if (*mode == 3) ok = dsd_high (&r, bp, ep, frames, !mono, out, &crc, &good);
    else goto mute_all;
    if (ok && crc != hdr_crc) { good = frames - 1; rc = 1; }
    else if (!ok) rc = 2;
    if (mono) for (k = good; k--;) { out[2 * k + 1] = out[k]; out[2 * k] = out[k]; }
    memset (out + 2 * (size_t)good, DSD_MUTE, (size_t)(frames - good) * 2);
    return rc;
mute_all:
    memset (out, DSD_MUTE, (size_t)frames * 2);
    return 2;
}

/* ===================================================================================== 13. DSD -> PCM (dsd_pcm.v, dsd_ref.c) */

/* WavPack's 56-tap fs/8 decimator (decimate_dsd_run), as seven 256-entry tables over the last seven bytes */
static const int32_t decm_filter[56] = {
    4, 17, 56, 147, 336, 692, 1315, 2337, 3926, 6281, 9631, 14216, 20275, 28021, 37619, 49155,
    62616, 77870, 94649, 112551, 131049, 149507, 167220, 183448, 197472, 208636, 216402, 220385, 220385, 216402, 208636, 197472,
    183448, 167220, 149507, 131049, 112551, 94649, 77870, 62616, 49155, 37619, 28021, 20275, 14216, 9631, 6281, 3926,
    2337, 1315, 692, 336, 147, 56, 17, 4,
};

/* the half-band /2 stages after it (common/c/dsd_hb_coefs.h, Q23; only the centre and odd-offset taps are non-zero) */
static const int32_t hb_s1411[15] = { -172, 0, 34428, 0, -366054, 0, 2428936, 4194332, 2428936, 0, -366054, 0, 34428, 0, -172 };
static const int32_t hb_s705[19] = { 343, 0, -18841, 0, 134496, 0, -556296, 0, 2537464, 4194276, 2537464, 0, -556296, 0, 134496, 0, -18841, 0, 343 };
static const int32_t hb_s352[19] = { 52, 0, -8943, 0, 95946, 0, -496066, 0, 2506179, 4194272, 2506179, 0, -496066, 0, 95946, 0, -8943, 0, 52 };
static const int32_t hb_s176[27] = {
    73, 0, -3156, 0, 21702, 0, -86379, 0, 257863, 0, -689141, 0, 2596184, 4194316, 2596184, 0, -689141, 0, 257863, 0, -86379,
    0, 21702, 0, -3156, 0, 73
};
static const int32_t hb_s88[143] = {
    -11, 0, 33, 0, -75, 0, 145, 0, -254, 0, 416, 0, -650, 0, 977, 0, -1422, 0, 2015, 0, -2792, 0, 3792, 0, -5059, 0, 6646, 0,
    -8609, 0, 11013, 0, -13930, 0, 17439, 0, -21634, 0, 26618, 0, -32515, 0, 39470, 0, -47663, 0, 57318, 0, -68730, 0, 82294,
    0, -98566, 0, 118357, 0, -142911, 0, 174239, 0, -215828, 0, 274281, 0, -363784, 0, 521282, 0, -882354, 0, 2667600, 4194312,
    2667600, 0, -882354, 0, 521282, 0, -363784, 0, 274281, 0, -215828, 0, 174239, 0, -142911, 0, 118357, 0, -98566, 0, 82294,
    0, -68730, 0, 57318, 0, -47663, 0, 39470, 0, -32515, 0, 26618, 0, -21634, 0, 17439, 0, -13930, 0, 11013, 0, -8609, 0, 6646,
    0, -5059, 0, 3792, 0, -2792, 0, 2015, 0, -1422, 0, 977, 0, -650, 0, 416, 0, -254, 0, 145, 0, -75, 0, 33, 0, -11
};

#define HB_BUF 1024                    /* history buffer per stage and channel (at least the longest stage, 143) */

typedef struct {
    int32_t conv[7][256];
    int pre, first, count;              /* the plan: DSD256's 1411.2 kHz stage first (pre), then stages first .. first+count-1 */
    uint8_t delay[2][7];                /* fs/8 history per channel (starts at 0x55) */
    int32_t hist[5][2][HB_BUF];         /* half-band histories (start at 0): the newest input at hist[..][wp], older after it */
    int wp[5][2];                       /* where the newest input is (moves down; the window is copied up when it reaches 0) */
    uint32_t pos[5][2];                 /* inputs per stage and channel (an output after every second) */
} DsdPcm;

/* fs8 = DSD bytes per second per channel (352800 DSD64, 705600 DSD128, 1411200 DSD256); 0 or -1 (rate not offered) */
static int dsd_pcm_init (DsdPcm *s, uint32_t fs8, uint32_t out_rate) {
    double fsum = 0, scale;
    int i, j, c, pre = 0, first, count = 0;
    uint32_t r;
    memset (s, 0, sizeof *s);
    for (i = 0; i < 56; i++) fsum += decm_filter[i];
    scale = ((1 << 23) - 1) / fsum * 16.0;
    for (i = 0; i < 56; i++) {                    /* exactly decimate_dsd_init's tables (the RTL's ROMs are made from these) */
        int t = (int)floor (decm_filter[i] * scale + 0.5);
        if (t) for (j = 0; j < 256; j++) { if (j & (0x80 >> (i & 7))) s->conv[i >> 3][j] += t; else s->conv[i >> 3][j] -= t; }
    }
    if (fs8 == 1411200) { pre = 1; first = 0; fs8 = 705600; }
    else if (fs8 == 705600) first = 0;
    else if (fs8 == 352800) first = 1;
    else return -1;
    for (r = fs8; r > out_rate && first + count < 4; r >>= 1) count++;
    if (r != out_rate) return -1;
    s->pre = pre; s->first = first; s->count = count;
    for (i = 0; i < 5; i++) for (c = 0; c < 2; c++) s->wp[i][c] = HB_BUF - 143;
    for (c = 0; c < 2; c++) for (i = 0; i < 7; i++) s->delay[c][i] = 0x55;
    return 0;
}

static int32_t dsd_dec8 (DsdPcm *s, int ch, uint8_t byte) {
    uint8_t *d = s->delay[ch];
    int32_t sum = 0; int i;
    for (i = 0; i < 6; i++) sum += s->conv[i][d[i] = d[i + 1]];
    sum += s->conv[6][d[6] = byte];
    return (sum + 8) >> 4;
}

static int64_t floor_shift (int64_t v, int sh) { return v >= 0 ? v >> sh : -((-v + ((int64_t)1 << sh) - 1) >> sh); }

/* one half-band stage (0 705.6, 1 352.8, 2 176.4, 3 88.2, 4 1411.2 kHz input): push x; 1 and *y on every second input.
   y = sat24 (floor ((sum h[k] * x[n-k] + 2^22) / 2^23)). The taps are symmetric and every other one is zero (half-band), so the
   sum is taken as the RTL takes it: over the non-zero taps only, folded, coef * (x[n-k] + x[n-(len-1-k)]), plus the centre tap.
   (Exactly the same sum, about four times fewer multiplies.) */
static int hb_push (DsdPcm *s, int st, int ch, int32_t x, int32_t *y) {
    static const int32_t *tab[5] = { hb_s705, hb_s352, hb_s176, hb_s88, hb_s1411 };
    static const int len[5] = { 19, 19, 27, 143, 15 };
    int32_t *buf = s->hist[st][ch], *h;
    int n = len[st], k, c = n / 2;
    int64_t acc, v;
    const int32_t *t = tab[st];
    if (s->wp[st][ch] == 0) {                      /* keep the newest 142 inputs, at the top of the buffer */
        memmove (buf + HB_BUF - 142, buf, sizeof (int32_t) * 142);
        s->wp[st][ch] = HB_BUF - 142;
    }
    h = buf + --s->wp[st][ch];                     /* h[k]: the input k steps back */
    h[0] = x;
    if (!(s->pos[st][ch]++ & 1)) return 0;
    acc = (int64_t)t[c] * h[c];
    for (k = c & 1 ? 0 : 1; k < c; k += 2)        /* the non-zero taps sit at an odd distance from the centre */
        acc += (int64_t)t[k] * ((int64_t)h[k] + h[n - 1 - k]);
    v = floor_shift (acc + ((int64_t)1 << 22), 23);
    if (v > 8388607) v = 8388607; else if (v < -8388608) v = -8388608;
    *y = (int32_t)v;
    return 1;
}

/* n stereo DSD frames (L R bytes) -> PCM pairs in pcm; returns the PCM frames made */
static int dsd_pcm_run (DsdPcm *s, const uint8_t *dsd, int n, int32_t *pcm) {
    int i, c, nout = 0;
    for (i = 0; i < n; i++) {
        int32_t v[2]; int have = 1, st;
        for (c = 0; c < 2; c++) v[c] = dsd_dec8 (s, c, dsd[2 * i + c]);
        if (s->pre) {
            int32_t y[2]; int got = 0;
            for (c = 0; c < 2; c++) got = hb_push (s, 4, c, v[c], &y[c]);
            if (!got) have = 0; else { v[0] = y[0]; v[1] = y[1]; }
        }
        for (st = s->first; st < s->first + s->count && have; st++) {
            int32_t y[2]; int got = 0;
            for (c = 0; c < 2; c++) got = hb_push (s, st, c, v[c], &y[c]);
            if (!got) have = 0; else { v[0] = y[0]; v[1] = y[1]; }
        }
        if (have) { pcm[2 * nout] = v[0]; pcm[2 * nout + 1] = v[1]; nout++; }
    }
    return nout;
}

/* ===================================================================================================== 14. outputs */

typedef struct {
    FILE *f; int kind;                  /* 0 WAV, 1 DSF */
    int channels, bytes, bits;          /* WAV: container bytes and valid bits per sample */
    uint32_t rate;
    uint64_t frames;                    /* frames written (DSF: DSD bytes per channel) */
    uint8_t dsf_buf[2][4096]; int dsf_n;
    FILE *words;                        /* the FPGA's output word stream (testing) */
    uint32_t nat_w[2]; int nat_n;       /* native DSD words being packed */
    int err;
} Out;

static void put_le (uint8_t *p, uint64_t v, int n) { int i; for (i = 0; i < n; i++) p[i] = (uint8_t)(v >> (8 * i)); }

static void wav_header (Out *o) {
    uint8_t h[68]; int ext = o->bytes > 2, hl = ext ? 68 : 44;
    uint64_t data = o->frames * (uint64_t)o->channels * (uint64_t)o->bytes;
    if (data > 0xffffffffu - 60) data = 0xffffffffu - 60;           /* RIFF's limit */
    memset (h, 0, sizeof h);
    memcpy (h, "RIFF", 4); put_le (h + 4, (uint32_t)(hl - 8 + data + (data & 1)), 4); memcpy (h + 8, "WAVE", 4);
    memcpy (h + 12, "fmt ", 4); put_le (h + 16, ext ? 40 : 16, 4);
    put_le (h + 20, ext ? 0xfffe : 1, 2); put_le (h + 22, (uint32_t)o->channels, 2); put_le (h + 24, o->rate, 4);
    put_le (h + 28, o->rate * (uint32_t)(o->channels * o->bytes), 4); put_le (h + 32, (uint32_t)(o->channels * o->bytes), 2);
    put_le (h + 34, (uint32_t)(o->bytes * 8), 2);
    if (ext) {                                     /* WAVE_FORMAT_EXTENSIBLE: valid bits, channel mask, KSDATAFORMAT_SUBTYPE_PCM */
        static const uint8_t guid[16] = { 1, 0, 0, 0, 0, 0, 0x10, 0, 0x80, 0, 0, 0xaa, 0, 0x38, 0x9b, 0x71 };
        put_le (h + 36, 22, 2); put_le (h + 38, (uint32_t)o->bits, 2); put_le (h + 40, o->channels == 1 ? 4 : 3, 4);
        memcpy (h + 44, guid, 16);
    }
    memcpy (h + hl - 8, "data", 4); put_le (h + hl - 4, (uint32_t)data, 4);
    if (fwrite (h, 1, (size_t)hl, o->f) != (size_t)hl) o->err = 1;
}

/* the 92 bytes before a DSF file's sample data: DSD chunk, fmt chunk, data chunk header */
static void dsf_header (Out *o) {
    uint8_t h[92];
    uint64_t blocks = (o->frames + 4095) / 4096, data = blocks * 4096 * (uint64_t)o->channels;
    memset (h, 0, sizeof h);
    memcpy (h, "DSD ", 4); put_le (h + 4, 28, 8); put_le (h + 12, 92 + data, 8); put_le (h + 20, 0, 8);
    memcpy (h + 28, "fmt ", 4); put_le (h + 32, 52, 8); put_le (h + 40, 1, 4); put_le (h + 44, 0, 4);
    put_le (h + 48, o->channels == 1 ? 1 : 2, 4); put_le (h + 52, (uint32_t)o->channels, 4); put_le (h + 56, o->rate, 4);
    put_le (h + 60, 1, 4); put_le (h + 64, o->frames * 8, 8); put_le (h + 72, 4096, 4); put_le (h + 76, 0, 4);
    memcpy (h + 80, "data", 4); put_le (h + 84, 12 + data, 8);
    if (fwrite (h, 1, sizeof h, o->f) != sizeof h) o->err = 1;
}

static void word (Out *o, uint32_t w) {
    uint8_t b[4];
    if (!o->words) return;
    put_le (b, w, 4);
    if (fwrite (b, 1, 4, o->words) != 4) o->err = 1;
}

/* PCM frames: n frames of wpf values each (the FPGA's words); the file gets the first `channels` of them */
static void out_pcm (Out *o, const int32_t *v, uint32_t n, int wpf, uint32_t word_mask) {
    uint8_t buf[4096 * 2 * 4];
    uint32_t i, k = 0; int c;
    for (i = 0; i < n; i++) {
        for (c = 0; c < wpf; c++) word (o, (uint32_t)v[(size_t)i * wpf + c] & word_mask);
        for (c = 0; c < o->channels; c++) {
            int32_t x = v[(size_t)i * wpf + c];
            if (o->bytes == 1) buf[k++] = (uint8_t)(x + 128);            /* 8-bit WAV is unsigned */
            else { put_le (buf + k, (uint32_t)x, o->bytes); k += (uint32_t)o->bytes; }
        }
        if (k > sizeof buf - 8) { if (fwrite (buf, 1, k, o->f) != k) o->err = 1; k = 0; }
    }
    if (k && fwrite (buf, 1, k, o->f) != k) o->err = 1;
    o->frames += n;
}

static const uint8_t *bit_reverse (void) {
    static uint8_t t[256]; static int ready;
    int i, b;
    if (!ready) { for (i = 0; i < 256; i++) { uint8_t r = 0; for (b = 0; b < 8; b++) if (i & (1 << b)) r |= (uint8_t)(0x80 >> b); t[i] = r; } ready = 1; }
    return t;
}

/* native DSD: n frames of L R bytes. The FPGA's words: 4 bytes per channel, first byte in bits 31:24, L then R. */
static void out_dsd (Out *o, const uint8_t *d, uint32_t n) {
    const uint8_t *rev = bit_reverse ();
    uint32_t i; int c;
    for (i = 0; i < n; i++) {
        o->nat_w[0] = (o->nat_w[0] << 8) | d[2 * i]; o->nat_w[1] = (o->nat_w[1] << 8) | d[2 * i + 1];
        if (++o->nat_n == 4) { word (o, o->nat_w[0]); word (o, o->nat_w[1]); o->nat_n = 0; o->nat_w[0] = o->nat_w[1] = 0; }
        for (c = 0; c < o->channels; c++) o->dsf_buf[c][o->dsf_n] = rev[d[2 * i + c]];
        if (++o->dsf_n == 4096) {
            for (c = 0; c < o->channels; c++) if (fwrite (o->dsf_buf[c], 1, 4096, o->f) != 4096) o->err = 1;
            o->dsf_n = 0;
        }
    }
    o->frames += n;
}

static void out_finish (Out *o) {
    int c;
    if (o->kind == 1) {
        while (o->nat_n) {                         /* the FPGA completes its last word with DSD silence */
            o->nat_w[0] = (o->nat_w[0] << 8) | DSD_SILENCE; o->nat_w[1] = (o->nat_w[1] << 8) | DSD_SILENCE;
            if (++o->nat_n == 4) { word (o, o->nat_w[0]); word (o, o->nat_w[1]); o->nat_n = 0; }
        }
        if (o->dsf_n) {                            /* DSF: the last block padded with zeros */
            for (c = 0; c < o->channels; c++) {
                memset (o->dsf_buf[c] + o->dsf_n, 0, (size_t)(4096 - o->dsf_n));
                if (fwrite (o->dsf_buf[c], 1, 4096, o->f) != 4096) o->err = 1;
            }
        }
        rewind (o->f); dsf_header (o);
    } else {
        long data = (long)(o->frames * (uint64_t)o->channels * (uint64_t)o->bytes);
        if (data & 1) { if (fputc (0, o->f) == EOF) o->err = 1; }
        rewind (o->f); wav_header (o);
    }
}

/* ======================================================================================================= 15. the file */

typedef struct {
    const char *in, *out, *words; int dsf, nowvc, quiet, chunk; uint32_t dsd_rate;
} Options;

typedef struct {
    unsigned blocks, crc_errors, muted, gaps, retries, dsd_modes[4]; double gap_s;
    const char *stop;                  /* why the decoding ended early (NULL: the whole file) */
    char msg[160];
} Report;

static int open_out (Out *o, const Options *op, int kind, int channels, int bytes, int bits, uint32_t rate) {
    memset (o, 0, sizeof *o);
    o->kind = kind; o->channels = channels; o->bytes = bytes; o->bits = bits; o->rate = rate;
    if (!(o->f = fopen (op->out, "wb"))) { fprintf (stderr, "wvdec: cannot write %s\n", op->out); return 0; }
    if (op->words && !(o->words = fopen (op->words, "wb"))) { fprintf (stderr, "wvdec: cannot write %s\n", op->words); return 0; }
    if (kind == 1) dsf_header (o); else wav_header (o);
    return 1;
}

/* ---------------------------------------------------------------------------------------------------------------- PCM */
static int decode_pcm (const uint8_t *f, long flen, const Block *b0, uint32_t custom_rate, Wvc *wvc, const Options *op, Report *rp) {
    Persist ps; PcmBlock blk; Scratch sc; SeqStats st; Out o;
    Block b; long scan = 0;
    uint32_t next_idx = 0, rate, flags0 = b0->flags;
    int wpf = (flags0 & MONO_FLAG) ? 1 : 2, channels, bytes, bits, first = 1, bopen;
    int32_t *buf = NULL; size_t bufcap = 0;

    memset (&ps, 0, sizeof ps); memset (&sc, 0, sizeof sc); memset (&st, 0, sizeof st);
    if ((flags0 & SRATE_MASK) == SRATE_MASK) rate = custom_rate ? custom_rate : 44100;
    else rate = sample_rates[(flags0 & SRATE_MASK) >> SRATE_LSB];
    bytes = (int)(flags0 & BYTES_STORED) + 1;
    bits = bytes * 8 - (int)((flags0 & SHIFT_MASK) >> SHIFT_LSB);
    if (flags0 & FLOAT_DATA) { bytes = 3; bits = 24; }           /* float files are played as 24-bit integers */
    if (bits < 1 || bits > bytes * 8) bits = bytes * 8;
    channels = wpf;
    if (!open_out (&o, op, 0, channels, bytes, bits, rate)) return 2;

    while (next_block (f, flen, &scan, &b, &custom_rate)) {
        long h;
        if (!b.samples || !(b.flags & INITIAL_BLOCK)) continue;  /* not audio, or not the first channel pair */
        if (!first && b.index > next_idx) {                      /* a gap: silence, if it is plausible */
            uint32_t gap = b.index - next_idx;
            if (gap > (uint32_t)GAP_MAX_S * rate) { rp->stop = "a block's index jumps ahead by more than 60 s (damaged header?)"; break; }
            rp->gaps++; rp->gap_s += (double)gap / rate;
            while (gap) {
                uint32_t n = gap > 4096 ? 4096 : gap; static int32_t z[4096 * 2];
                out_pcm (&o, z, n, wpf, 0xffffffffu); gap -= n;
            }
        }
        if (!first && b.index < next_idx) { rp->stop = "a block's index goes backwards (damaged file?)"; break; }
        if (!b.ok) { rp->stop = "a block is damaged or truncated"; break; }
        if (b.samples > BLOCK_MAX) { rp->stop = "a block has an implausible length"; break; }
        /* the tiny decoder's view of the block: its header test from here, then the metadata */
        h = find_header (f, flen, b.hdr_off);
        if (h < 0 || le32 (f + h + 16) != b.index || !pcm_setup (f, flen, h, &blk, &ps, &bopen) || !bopen) {
            rp->stop = "a block's metadata cannot be read"; break;
        }
        /* (wvs.c's cross-check: the length the tiny decoder sees, which leaves out an odd item's pad byte when it holds the
           bitstream in its 1 KB buffer, against the scan's) */
        if ((bopen == 1 ? (long)blk.wv_len + (blk.wv_len & 1) : (long)blk.wv_len) != b.pay_len) { rp->stop = "a block's bitstream length does not match"; break; }
        if (!op->nowvc) wvc_attach (wvc, &blk);
        if (((b.flags & MONO_FLAG) ? 1 : 2) != wpf) { rp->stop = "the blocks change between mono and stereo (not supported)"; break; }
        if ((int)(b.flags & BYTES_STORED) + 1 != (int)(flags0 & BYTES_STORED) + 1 || ((b.flags ^ flags0) & FLOAT_DATA)) {
            rp->stop = "the blocks change their sample format (not supported)"; break;
        }
        if (bufcap < (size_t)b.samples * 2) {
            bufcap = (size_t)b.samples * 2;
            buf = (int32_t *)realloc (buf, bufcap * sizeof (int32_t));
        }
        if (sc.cap < (uint32_t)op->chunk) { sc.cap = (uint32_t)op->chunk; sc.cbuf = (int32_t *)realloc (sc.cbuf, sizeof (int32_t) * 2 * sc.cap); }
        if (!buf || !sc.cbuf) { fprintf (stderr, "wvdec: out of memory\n"); return 2; }
        if (!sequencer_block (&blk, buf, wpf, op->chunk, &sc, &st)) { if (blk.muted) rp->muted++; else rp->crc_errors++; }
        out_pcm (&o, buf, b.samples, wpf, 0xffffffffu);
        rp->blocks++;
        next_idx = b.index + b.samples;
        first = 0;
    }
    rp->retries = st.retries;
    out_finish (&o);
    fclose (o.f); if (o.words) fclose (o.words);
    free (buf); free (sc.cbuf);
    if (o.err) { fprintf (stderr, "wvdec: write error\n"); return 2; }
    if (!rp->blocks) { snprintf (rp->msg, sizeof rp->msg, "no playable blocks%s%s", rp->stop ? ": " : "", rp->stop ? rp->stop : ""); return 2; }
    snprintf (rp->msg, sizeof rp->msg, "%u Hz, %d-bit%s, %d ch%s%s", rate, bits, (flags0 & FLOAT_DATA) ? " (from 32-bit float)" : "",
              (ps.num_channels > 2) ? 2 : channels, (ps.num_channels > 2) ? " (first pair of a multichannel file)" : "",
              (flags0 & HYBRID_FLAG) ? (wvc->used ? ", hybrid + .wvc" : ", hybrid (lossy)") : ", lossless");
    return (rp->crc_errors || rp->muted || rp->stop) ? 1 : 0;
}

/* ---------------------------------------------------------------------------------------------------------------- DSD */
/* n DSD frames through the decimator to the output. The FPGA's words are always L R (24-bit); a mono file's WAV gets one */
static void dsd_pcm_out (Out *o, DsdPcm *pcm, const uint8_t *dsd, uint32_t n, int32_t *pv) {
    int m = dsd_pcm_run (pcm, dsd, (int)n, pv), i;
    FILE *w = o->words;
    for (i = 0; i < m; i++) { word (o, (uint32_t)pv[2 * i] & 0xffffffu); word (o, (uint32_t)pv[2 * i + 1] & 0xffffffu); }
    if (o->channels == 1) for (i = 0; i < m; i++) pv[i] = pv[2 * i];
    o->words = NULL;
    out_pcm (o, pv, (uint32_t)m, o->channels, 0xffffffu);
    o->words = w;
}

static int decode_dsd (const uint8_t *f, long flen, const Block *b0, const Options *op, Report *rp) {
    static uint16_t sum[1 << DSD_MAX_HISTORY_BITS][256];
    static DsdPcm pcm;
    Block b; long scan = 0; Out o;
    uint32_t next_idx = 0, fs8, dsd_rate, custom = 0;
    int ml = -1, first = 1, channels = (b0->flags & MONO_FLAG) ? 1 : 2;
    uint8_t *dsd = NULL; size_t dcap = 0;
    int32_t *pv = NULL; size_t pcap = 0;

    if (!b0->ok || b0->dsd_len < 1) { rp->stop = "the first block is damaged or truncated"; return 2; }
    ml = f[b0->dsd_off] <= 31 ? f[b0->dsd_off] : -1;
    if (((b0->flags & SRATE_MASK) >> SRATE_LSB) != 12 || ml < 2 || ml > 4) {
        snprintf (rp->msg, sizeof rp->msg, "DSD rate not supported (multiplier 2^%d; DSD64, DSD128 and DSD256 are)", ml);
        return 2;
    }
    fs8 = 88200u << ml;                            /* DSD bytes per second per channel */
    dsd_rate = fs8 * 8;
    if (op->dsf) { if (!open_out (&o, op, 1, channels, 1, 1, dsd_rate)) return 2; }
    else {
        if (dsd_pcm_init (&pcm, fs8, op->dsd_rate) || op->dsd_rate < 44100 || op->dsd_rate > 176400) {
            snprintf (rp->msg, sizeof rp->msg, "PCM rate %u not available for DSD%u (choose 44100, 88200 or 176400)", op->dsd_rate, dsd_rate / 44100);
            return 2;
        }
        if (!open_out (&o, op, 0, channels, 3, 24, op->dsd_rate)) return 2;
    }

    while (next_block (f, flen, &scan, &b, &custom)) {
        int mode, rc;
        uint32_t n;
        if (!b.samples || !(b.flags & INITIAL_BLOCK)) continue;
        if (!b.ok || !b.dsd_len) { rp->stop = "a block is damaged or truncated"; break; }
        if (b.samples > BLOCK_MAX) { rp->stop = "a block has an implausible length"; break; }
        n = b.samples;
        if (dcap < (size_t)n * 2) { dcap = (size_t)n * 2 + 8192; dsd = (uint8_t *)realloc (dsd, dcap); }
        if (pcap < dcap) { pcap = dcap; pv = (int32_t *)realloc (pv, pcap * sizeof (int32_t)); }
        if (!dsd || !pv) { fprintf (stderr, "wvdec: out of memory\n"); return 2; }
        if (!first && b.index > next_idx) {                      /* a gap: DSD silence */
            uint32_t gap = b.index - next_idx;
            if (gap > (uint32_t)GAP_MAX_S * fs8) { rp->stop = "a block's index jumps ahead by more than 60 s (damaged header?)"; break; }
            rp->gaps++; rp->gap_s += (double)gap / fs8;
            while (gap) {
                uint32_t k = gap > (uint32_t)(dcap / 2) ? (uint32_t)(dcap / 2) : gap;
                memset (dsd, DSD_SILENCE, (size_t)k * 2);
                if (op->dsf) out_dsd (&o, dsd, k);
                else dsd_pcm_out (&o, &pcm, dsd, k, pv);
                gap -= k;
            }
        }
        rc = dsd_block (f + b.dsd_off, b.dsd_len, n, b.flags, b.crc, dsd, &mode, sum);
        if (mode >= 0 && mode < 4) rp->dsd_modes[mode]++;
        if (rc == 1) rp->crc_errors++; else if (rc == 2) rp->muted++;
        if (op->dsf) out_dsd (&o, dsd, n);
        else dsd_pcm_out (&o, &pcm, dsd, n, pv);
        rp->blocks++;
        next_idx = b.index + b.samples;
        first = 0;
    }
    out_finish (&o);
    fclose (o.f); if (o.words) fclose (o.words);
    free (dsd); free (pv);
    if (o.err) { fprintf (stderr, "wvdec: write error\n"); return 2; }
    if (!rp->blocks) { snprintf (rp->msg, sizeof rp->msg, "no playable blocks%s%s", rp->stop ? ": " : "", rp->stop ? rp->stop : ""); return 2; }
    if (op->dsf) snprintf (rp->msg, sizeof rp->msg, "DSD%u, %d ch -> DSF", dsd_rate / 44100, channels);
    else snprintf (rp->msg, sizeof rp->msg, "DSD%u, %d ch -> PCM %u Hz 24-bit", dsd_rate / 44100, channels, op->dsd_rate);
    return (rp->crc_errors || rp->muted || rp->stop) ? 1 : 0;
}

static void usage (void) {
    fprintf (stderr, "usage: wvdec [--dsd-pcm 44100|88200|176400] [--dsf] [--no-wvc] [--chunk N] [--words FILE] [-q] INPUT.wv [OUTPUT]\n");
}

int main (int argc, char **argv) {
    Options op; Report rp; Block b0;
    uint8_t *f, *wv_c = NULL; size_t flen, wlen = 0; long scan = 0;
    uint32_t custom = 0; Wvc wvc;
    char outname[4096], wvcname[4096];
    int i, rc;

    memset (&op, 0, sizeof op); memset (&rp, 0, sizeof rp); memset (&wvc, 0, sizeof wvc);
    op.dsd_rate = 44100; op.chunk = CHUNK_DEFAULT;
    for (i = 1; i < argc; i++) {
        if (!strcmp (argv[i], "--dsd-pcm") && i + 1 < argc) op.dsd_rate = (uint32_t)strtoul (argv[++i], NULL, 10);
        else if (!strcmp (argv[i], "--dsf")) op.dsf = 1;
        else if (!strcmp (argv[i], "--no-wvc")) op.nowvc = 1;
        else if (!strcmp (argv[i], "--chunk") && i + 1 < argc) op.chunk = atoi (argv[++i]);
        else if (!strcmp (argv[i], "--words") && i + 1 < argc) op.words = argv[++i];
        else if (!strcmp (argv[i], "-q")) op.quiet = 1;
        else if (argv[i][0] == '-' && argv[i][1]) { usage (); return 2; }
        else if (!op.in) op.in = argv[i];
        else if (!op.out) op.out = argv[i];
        else { usage (); return 2; }
    }
    if (!op.in || op.chunk < CHUNK_MIN || op.chunk > 2048) { usage (); return 2; }
    if (!(f = slurp (op.in, &flen))) { fprintf (stderr, "wvdec: cannot read %s\n", op.in); return 2; }

    /* the first block: version, DSD or PCM, the format */
    for (;;) {
        if (!next_block (f, (long)flen, &scan, &b0, &custom)) { fprintf (stderr, "wvdec: %s: no WavPack blocks found\n", op.in); return 2; }
        if (b0.version < MIN_STREAM_VERS || b0.version > MAX_STREAM_VERS) {
            fprintf (stderr, "wvdec: %s: WavPack stream version 0x%X is not supported (4.0 and later are)\n", op.in, (unsigned)b0.version);
            return 2;
        }
        if (b0.samples && (b0.flags & INITIAL_BLOCK)) break;
    }
    /* a PCM file is opened as the player opens it (WavpackOpenFileInput): from the start, every header the tiny decoder finds
       up to the first audio block must have readable metadata, or the file is refused */
    if (!(b0.flags & DSD_FLAG)) {
        Persist ps; PcmBlock *pb = (PcmBlock *)malloc (sizeof *pb); long pos = 0; int bo, ok = 0;
        memset (&ps, 0, sizeof ps);
        while (pb && (pos = find_header (f, (long)flen, pos)) >= 0) {
            if (!pcm_setup (f, (long)flen, pos, pb, &ps, &bo)) break;
            if (pb->samples) { ok = bo != 0; break; }
            pos = pb->meta_end > pos ? pb->meta_end : pos + 32;
        }
        free (pb);
        if (!ok) { fprintf (stderr, "wvdec: %s: invalid metadata in the first blocks (not a playable WavPack file)\n", op.in); return 2; }
    }
    {
        int is_dsd = (b0.flags & DSD_FLAG) != 0;
        size_t l = strlen (op.in);
        if (!op.out) {
            const char *ext = (is_dsd && op.dsf) ? ".dsf" : ".wav";
            if (l > 3 && !strcmp (op.in + l - 3, ".wv")) l -= 3;
            if (l + 5 > sizeof outname) return 2;
            memcpy (outname, op.in, l); strcpy (outname + l, ext);
            op.out = outname;
        }
        if (!is_dsd && !op.nowvc && (b0.flags & HYBRID_FLAG) && strlen (op.in) + 2 < sizeof wvcname) {
            snprintf (wvcname, sizeof wvcname, "%sc", op.in);
            if ((wv_c = slurp (wvcname, &wlen))) { wvc.d = wv_c; wvc.len = wlen; }
        }
        rc = is_dsd ? decode_dsd (f, (long)flen, &b0, &op, &rp) : decode_pcm (f, (long)flen, &b0, custom, &wvc, &op, &rp);
    }
    if (!op.quiet || rc == 2) {
        fprintf (stderr, "%s: %s", op.in, rp.msg);
        if (rc < 2) {
            fprintf (stderr, "; %u blocks", rp.blocks);
            if (wvc.d) fprintf (stderr, " (.wvc: %u lossless, %u without a .wvc block, %u damaged .wvc blocks)", wvc.used, wvc.missing, wvc.bad);
            if (rp.crc_errors) fprintf (stderr, ", %u CRC errors", rp.crc_errors);
            if (rp.muted) fprintf (stderr, ", %u damaged (muted from the error on)", rp.muted);
            if (rp.gaps) fprintf (stderr, ", %u gaps (%.2f s of silence)", rp.gaps, rp.gap_s);
            if (rp.retries) fprintf (stderr, ", %u chunk retries", rp.retries);
            if (rp.stop) fprintf (stderr, "; stopped early: %s", rp.stop);
            fprintf (stderr, " -> %s", op.out);
        }
        fprintf (stderr, "\n");
    }
    free (f); free (wv_c);
    return rc;
}
