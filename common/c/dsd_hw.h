// SPDX-License-Identifier: BSD-3-Clause
/* dsd_hw.h -- bit-exact C model of the DSD block decoder hardware.
 *
 * Same contract as dsd_decode_block() in dsd_ref.h (identical output, return code, mode and CRC for every input, including
 * damaged ones), but written the way the RTL will work, with a clock count for each phase:
 *
 *   fast mode (1): no dividers. Each block's 32 bin totals get a reciprocal when the block starts (one bit-serial division per
 *                  used bin); per byte, mult = range / total becomes one 32x32 multiply, and the symbol search becomes an
 *                  8-step binary search comparing sum[c] * mult with (value - low), one 16x32 multiply per step.
 *                  Only the cumulative table (8192 x 16 bits) is stored; the per-symbol probabilities are not needed.
 *   high mode (3): fixed 32-bit registers with explicit wrap-around, one 24x9 multiply per bit, one 32x17 per byte;
 *                  the probability table is built with the iteration loop stopping early once it can no longer change.
 *   raw mode (0):  copy.
 */
#ifndef DSD_HW_H
#define DSD_HW_H
#include <stdint.h>

/* clock costs of the hardware's schedule (cycles of the main clock). Change here to re-evaluate a different schedule. */
#ifndef HW_FAST_MULT_CLK
#define HW_FAST_MULT_CLK 3     /* mult = (range * R) >> (32 + L): 32x32 multiply, pipelined */
#endif
#ifndef HW_FAST_STEP_CLK
#define HW_FAST_STEP_CLK 2     /* one search step: read sum[p0][t], multiply by mult, compare */
#endif
#ifndef HW_FAST_FINAL_CLK
#define HW_FAST_FINAL_CLK 2     /* sum[p0][c] * mult for the new high, then low/high/CRC/history update */
#endif
#ifndef HW_FAST_SYM_CLK
#define HW_FAST_SYM_CLK 1     /* symbol bookkeeping (output byte, CRC) */
#endif
#ifndef HW_HIGH_BIT_CLK
#define HW_HIGH_BIT_CLK 2     /* one coded bit: table read, split multiply, compare + filter update */
#endif
#ifndef HW_HIGH_FRAME_CLK
#define HW_HIGH_FRAME_CLK 2     /* per frame: value = f1 - f5 + (f6 * factor) >> 2 for each channel */
#endif
#ifndef HW_RENORM_CLK
#define HW_RENORM_CLK 1     /* each extra input byte shifted into the range coder */
#endif
#ifndef HW_RAW_BYTE_CLK
#define HW_RAW_BYTE_CLK 1
#endif
#ifndef HW_RECIP_CLK
#define HW_RECIP_CLK 36    /* one bin reciprocal: 34-bit restoring division + setup */
#endif

typedef struct {
    /* clocks */
    uint64_t clk_setup;        /* header, table build, reciprocals / probability table */
    uint64_t clk_decode;       /* symbol decoding */
    uint32_t out_bytes;        /* DSD bytes produced (both channels) */
    uint32_t in_bytes;         /* payload bytes consumed */
    /* fast mode */
    uint32_t bins;             /* history bins used */
    uint32_t max_tot;          /* largest bin total */
    uint32_t reloads;          /* mult == 0 range-coder restarts */
    uint32_t renorm_max;       /* most input bytes taken after one symbol */
    /* high mode */
    uint32_t ptab_iter;        /* probability-table iterations actually executed (early exit) */
    int32_t  max_abs_value, max_abs_f6, max_abs_factor, max_abs_f15;   /* largest magnitudes seen (register widths) */
    uint32_t wraps;            /* 32-bit wrap-arounds that occurred (only expected with damaged data) */
} dsd_hw_stats_t;

int dsd_hw_decode_block(const uint8_t *blob, int len, uint32_t frames, uint32_t flags, uint32_t hdr_crc, uint8_t *out,
                        int *mode_out, int *mult_log2_out, uint32_t *crc_out, dsd_hw_stats_t *st);

/* the reciprocal used for a bin total d (1 .. 65535): q = floor(N / d) = (N * 2^32 + N * rp) >> (32 + L) for every 32-bit N */
void dsd_hw_recip(uint32_t d, uint32_t *rp, int *L);
uint32_t dsd_hw_div(uint32_t n, uint32_t rp, int L);
/* the high-mode probability table for a block rate byte (adds its iterations / clocks to st) */
void dsd_hw_ptable(uint32_t *table, int rate_i, dsd_hw_stats_t *st);

#endif
