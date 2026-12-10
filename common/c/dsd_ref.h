// SPDX-License-Identifier: BSD-3-Clause
/* dsd_ref.h -- bit-exact reference of the DSD hardware path (PC side; also the oracle for the RTL).
 *
 *   1. dsd_decode_block(): one WavPack DSD block (the ID_DSD_BLOCK metadata) -> DSD bytes, modes 0 / 1 / 3, block CRC.
 *      The algorithms are WavPack's unpack_dsd.c as of libwavpack 5.9.0 (5.8.1 plus its two fixes: running out of data
 *      inside a block is an error), and the output equals libwavpack 5.9.0 called for ONE frame at a time, which is how a
 *      streaming decoder (the FPGA) behaves: checked identical on intact and damaged files with tools in the stage-2 notes.
 *   2. dsd_pcm: WavPack's 56-tap fs/8 decimator (decimate_dsd_run, same tables), WITHOUT its float extrapolation of the very first
 *      samples, followed by 0 .. 4 half-band /2 stages (dsd_hb_coefs.h) down to the chosen output rate. Integer only:
 *        y = sat24( floor( (sum h[k] * x[n-k] + 2^22) / 2^23 ) ), history starts at 0, an output is made after every 2nd input.
 */
#ifndef DSD_REF_H
#define DSD_REF_H
#include <stdint.h>

/* WavPack header flags used here */
#define DSDR_MONO_FLAG     4u
#define DSDR_FALSE_STEREO  0x40000000u

/* Decode one block. blob/len = the ID_DSD_BLOCK payload (first byte: log2 of the DSD multiplier, second: mode).
 * frames = block_samples (DSD bytes per channel), flags = block header flags, hdr_crc = block header CRC.
 * out receives frames * 2 bytes (interleaved L, R; mono and false-stereo blocks are duplicated to both channels).
 * Returns 0 if the block decoded and its CRC matched; 1 = decoded but the CRC differs: only the FINAL frame is muted (0x55);
 * 2 = undecodable: a bad header or tables mute the whole block, an error inside the data (range coder out of step, data
 * ran out) mutes the frame where it happened and every frame after it. Frames before the error are kept.
 * *mode_out = 0 / 1 / 3 (or -1 if the header is unusable), *mult_log2_out = the multiplier byte, *crc_out = computed CRC. */
int dsd_decode_block(const uint8_t *blob, int len, uint32_t frames, uint32_t flags, uint32_t hdr_crc, uint8_t *out,
                     int *mode_out, int *mult_log2_out, uint32_t *crc_out);

/* PCM path: fs/8 decimator + half-band stages down to out_rate. */
typedef struct {
    int n_hb;                       /* (first stage << 4) | number of half-band stages; bit 6: first run stage 4 (1411.2 kHz, DSD256) */
    uint8_t delay[2][7];            /* fs/8 decimator history (7 bytes per channel) */
    int64_t hist[5][2][160];        /* half-band histories */
    int     pos[5][2];              /* sample count per stage and channel (output on odd counts) */
} dsd_pcm_t;
/* fs8 = DSD bytes per second per channel (352800 = DSD64, 705600 = DSD128); out_rate = 352800 ... 44100 (a power-of-2 division).
   Returns 0, or -1 if the combination is not supported. */
int dsd_pcm_init(dsd_pcm_t *s, uint32_t fs8, uint32_t out_rate);
/* Feed nframes stereo DSD bytes (interleaved); writes left/right 24-bit PCM pairs to pcm (2 words per output frame),
 * returns the number of output frames. */
int dsd_pcm_run(dsd_pcm_t *s, const uint8_t *dsd, int nframes, int32_t *pcm);
/* WavPack's 7 x 256 fs/8 lookup tables (as used by dsd_dec8), for generating the RTL ROMs */
const int32_t *dsd_conv_tables(void);
/* The fs/8 stage alone (for comparison with WavPack's OPEN_DSD_AS_PCM output) */
int32_t dsd_dec8(dsd_pcm_t *s, int ch, uint8_t byte);

#endif
