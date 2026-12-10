// SPDX-License-Identifier: BSD-3-Clause
/* dsd_hw.c -- see dsd_hw.h. Every arithmetic step here is one the RTL will perform with the stated widths; dsd_hwcheck.c
 * compares it against dsd_ref.c (and so against WavPack's unpack_dsd.c) block by block, including damaged blocks.
 *
 * Algorithms after WavPack's unpack_dsd.c (libwavpack 5.9.0, Copyright (c) 1998 - 2024 David Bryant, BSD licence, see license.txt).
 */
#include <string.h>
#include <limits.h>
#include "dsd_hw.h"
#ifdef HW_TRACE
#include <stdio.h>
#endif

#define DSD_BYTE_READY(low, high) (!(((low) ^ (high)) & 0xff000000))

typedef struct { const uint8_t *p, *end; uint32_t low, high, value; } rc_t;

/* ------------------------------------------------------------------ reciprocal division
 * For 1 <= d < 2^16 let L = ceil(log2 d) (0 for d = 1) and R = ceil(2^(32+L) / d), so 2^32 <= R < 2^33; store rp = R - 2^32.
 * Then for every 32-bit N:  floor(N / d) = (N * R) >> (32 + L) = ((N << 32) + N * rp) >> (32 + L).
 * Proof: R*d = 2^(32+L) + e with 0 <= e < d, so N*R / 2^(32+L) = N/d + N*e / (d * 2^(32+L)), and the second term is below
 * 2^32 * d / (d * 2^(32+L)) = 2^-L <= 1/d, too small to carry N/d past the next integer. (Checked exhaustively in the self test.)
 * In hardware: R comes from a 34-step restoring division at block start, the per-symbol product is one 32x32 multiply. */
void dsd_hw_recip(uint32_t d, uint32_t *rp, int *L) {
    int l = 0;
    uint64_t num, q = 0, rem = 0;
    int i;
    while ((1u << l) < d) l++;
    num = (uint64_t)1 << (32 + l);
    for (i = 48; i >= 0; i--) {                     /* bit-serial restoring division, as the RTL does it */
        rem = (rem << 1) | ((num >> i) & 1);
        q <<= 1;
        if (rem >= d) { rem -= d; q |= 1; }
    }
    if (rem) q++;                                   /* ceiling */
    *rp = (uint32_t)(q - ((uint64_t)1 << 32));
    *L = l;
}

uint32_t dsd_hw_div(uint32_t n, uint32_t rp, int L) {
    uint64_t lo = (uint64_t)n * rp;                 /* 32x32 -> 64 */
    /* (n << 32) + lo needs 65 bits: keep the carry separately (the RTL has a 65-bit sum) */
    uint64_t hi_part = (uint64_t)n + (lo >> 32);    /* bits 32 .. 64 of the sum */
    return (uint32_t)(hi_part >> L);                /* >> (32 + L) */
}

/* ------------------------------------------------------------------ fast mode (1) */
#define MAX_HISTORY_BITS   5
#define MAX_BYTES_PER_BIN  1280

static int hw_fast(rc_t *r, const uint8_t *bp, const uint8_t *ep, uint32_t frames, int stereo, uint8_t *out, uint32_t *crc,
                   uint32_t *good, dsd_hw_stats_t *st) {
    static uint16_t sum[1 << MAX_HISTORY_BITS][256];     /* the only table: 8192 x 16 bits */
    uint32_t tot[1 << MAX_HISTORY_BITS], rp[1 << MAX_HISTORY_BITS];
    int L[1 << MAX_HISTORY_BITS];
    int history_bins, b, i;
    unsigned max_probability;
    uint32_t total = 0, p0 = 0, p1 = 0, n = frames * (stereo ? 2 : 1), k;

    if (bp == ep) return 0;
    {
        int hb = *bp++;
        st->clk_setup++;
        if (bp == ep || hb > MAX_HISTORY_BITS) return 0;
        history_bins = 1 << hb;
    }
    st->bins = (uint32_t)history_bins;
    max_probability = *bp++;
    st->clk_setup++;
    if (max_probability < 0xff) {
        /* run-length coded probabilities, written straight into the cumulative table: one entry per clock */
        uint32_t idx = 0, nent = 256u * (uint32_t)history_bins, run = 0;
        while (idx < nent && bp < ep) {
            int code = *bp++;
            if (code > (int)max_probability) {
                int z = code - (int)max_probability, w = 0;
                while (idx < nent && z--) { if (!(idx & 255)) run = 0; sum[idx >> 8][idx & 255] = (uint16_t)run; idx++; w++; }
                st->clk_setup += (uint64_t)(w ? w : 1);
            } else if (code) {
                if (!(idx & 255)) run = 0;
                run += (uint32_t)code;
                sum[idx >> 8][idx & 255] = (uint16_t)run; idx++;
                st->clk_setup++;
            } else { st->clk_setup++; break; }
        }
        if (idx < nent) return 0;
        if (bp < ep) { st->clk_setup++; if (*bp++) return 0; }
    } else if (ep - bp > 256 * history_bins) {
        uint32_t idx, run = 0;
        for (idx = 0; idx < 256u * (uint32_t)history_bins; idx++) {
            if (!(idx & 255)) run = 0;
            run += *bp++;
            sum[idx >> 8][idx & 255] = (uint16_t)run;
        }
        st->clk_setup += 256u * (uint32_t)history_bins;
    } else return 0;

    for (b = 0; b < history_bins; b++) {
        tot[b] = sum[b][255];
        total += tot[b];
        if (tot[b] > st->max_tot) st->max_tot = tot[b];
        if (tot[b]) { dsd_hw_recip(tot[b], &rp[b], &L[b]); st->clk_setup += HW_RECIP_CLK; }
    }
    if (ep - bp < 4 || total > (uint32_t)history_bins * MAX_BYTES_PER_BIN) return 0;
    r->value = 0;
    for (i = 4; i--;) r->value = (r->value << 8) | *bp++;
    st->clk_setup += 4;
    r->low = 0; r->high = 0xffffffff; r->p = bp; r->end = ep;

    for (k = 0; k < n; k++) {
        uint32_t mult, V, c = 0, plow = 0, phigh, low_old, nr = 0;
        int bit;
        *good = stereo ? k >> 1 : k;
        if (!tot[p0]) return 0;
        mult = dsd_hw_div(r->high - r->low, rp[p0], L[p0]);
        st->clk_decode += HW_FAST_MULT_CLK;
        if (!mult) {                                         /* range too small for this bin: restart the coder */
            if (r->end - r->p < 4) return 0;                 /* out of data (WavPack 5.9.0) */
            for (i = 4; i--;) r->value = (r->value << 8) | *r->p++;
            st->clk_decode += 4 * HW_RENORM_CLK;
            r->low = 0; r->high = 0xffffffff;
            mult = dsd_hw_div(r->high, rp[p0], L[p0]);
            st->clk_decode += HW_FAST_MULT_CLK;
            st->reloads++;
            if (!mult) return 0;
        }
        V = r->value - r->low;
        /* smallest c with sum[c] * mult > V  (== smallest c with sum[c] > V / mult, WavPack's value_lookup) */
        for (bit = 7; bit >= 0; bit--) {
            uint32_t t = c + (1u << bit) - 1;
            uint32_t P = (uint32_t)((uint64_t)sum[p0][t] * mult);    /* fits: sum[t] * mult <= tot * mult <= range */
            if (P <= V) { c = t + 1; plow = P; }
        }
        st->clk_decode += 8 * HW_FAST_STEP_CLK;
        phigh = (uint32_t)((uint64_t)sum[p0][c] * mult);
        if (phigh <= V) return 0;                            /* only possible for c = 255: WavPack's "index >= total" */
        st->clk_decode += HW_FAST_FINAL_CLK + HW_FAST_SYM_CLK;
        out[k] = (uint8_t)c;
        low_old = r->low;
        r->low = low_old + plow;
        r->high = low_old + phigh - 1;                       /* = new low + prob[c] * mult - 1 */
        *crc += (*crc << 1) + c;
        if (!stereo) p0 = c & (uint32_t)(history_bins - 1);
        else { p0 = p1; p1 = c & (uint32_t)(history_bins - 1); }
        while (DSD_BYTE_READY(r->high, r->low)) {
            if (r->p >= r->end) return 0;                    /* out of data (WavPack 5.9.0) */
            r->value = (r->value << 8) | *r->p++; r->high = (r->high << 8) | 0xff; r->low <<= 8;
            nr++;
        }
        st->clk_decode += nr * HW_RENORM_CLK;
        if (nr > st->renorm_max) st->renorm_max = nr;
    }
    *good = frames;
    return 1;
}

/* ------------------------------------------------------------------ high mode (3) */
#define PTABLE_BINS 256
#define UP   0x010000fe
#define DOWN 0x00010000
#define VALUE_ONE (1 << 20)

typedef struct { uint32_t value, f0, f1, f2, f3, f4, f5, f6, factor, byte; } hwf_t;   /* 32-bit registers, two's complement */

static int32_t S(uint32_t v) { return (int32_t)v; }
static uint32_t asr(uint32_t v, int n) { return (uint32_t)(S(v) >> n); }               /* arithmetic shift right */
static int32_t absv(int32_t v) { return v < 0 ? (v == INT32_MIN ? INT32_MAX : -v) : v; }

/* WavPack's init_ptable with the inner loops stopping once value == DOWN (from then on every step adds 0, and the
 * "value > 0x10000" test keeps rate from changing again), so the result is the same with a few thousand iterations at most. */
void dsd_hw_ptable(uint32_t *table, int rate_i, dsd_hw_stats_t *st) {
    int32_t value = 0x808000;
    int64_t rate = (int64_t)rate_i << 8, c;
    int i;
    for (c = (rate + 128) >> 8; c-- && value != DOWN;) { value += (DOWN - value) >> 8; st->ptab_iter++; }
    for (i = 0; i < PTABLE_BINS / 2; ++i) {
        table[i] = (uint32_t)value;
        table[PTABLE_BINS - 1 - i] = (uint32_t)(0x100ffff - value);
        if (value > 0x010000) {
            rate += (rate * 20 + 128) >> 8;
            for (c = (rate + 64) >> 7; c-- && value != DOWN;) { value += (DOWN - value) >> 8; st->ptab_iter++; }
        }
    }
    st->clk_setup += st->ptab_iter + PTABLE_BINS / 2;
}

static void track(dsd_hw_stats_t *st, const hwf_t *f) {
    int32_t v;
    if ((v = absv(S(f->value))) > st->max_abs_value) st->max_abs_value = v;
    if ((v = absv(S(f->f6))) > st->max_abs_f6) st->max_abs_f6 = v;
    if ((v = absv(S(f->factor))) > st->max_abs_factor) st->max_abs_factor = v;
    if ((v = absv(S(f->f1))) > st->max_abs_f15) st->max_abs_f15 = v;
    if ((v = absv(S(f->f5))) > st->max_abs_f15) st->max_abs_f15 = v;
}

/* f6 * factor >> 2 as the RTL does it: low 32 bits of the product (WavPack: int32 multiply), arithmetic shift */
static uint32_t f6xf(const hwf_t *f, dsd_hw_stats_t *st) {
    int64_t full = (int64_t)S(f->f6) * S(f->factor);
    uint32_t lo = (uint32_t)(uint64_t)full;
    if (full != (int64_t)S(lo)) st->wraps++;
    return asr(lo, 2);
}

static int hw_high_bit(rc_t *r, uint32_t *ptable, hwf_t *sp, dsd_hw_stats_t *st) {
    uint32_t *pp = ptable + ((sp->value >> 8) & 0xff);                  /* value bits 15:8 */
    uint32_t split = r->low + ((r->high - r->low) >> 8) * (*pp >> 16);  /* 24 x 9 bit multiply */
    uint32_t nr = 0, t;
#ifdef HW_TRACE
    { static long nb = 0; if (nb < HW_TRACE) fprintf(stderr, "bit %ld val %08x pp %07x split %08x rh %08x rl %08x rv %08x fac %d f6 %d\n", nb,
        sp->value, *pp, split, r->high, r->low, r->value, (int)sp->factor, (int)sp->f6); nb++; }
#endif
    if (r->value <= split) { r->high = split; *pp += asr(UP - *pp, 8); sp->f0 = 0xffffffff; }
    else { r->low = split + 1; *pp += asr(DOWN - *pp, 8); sp->f0 = 0; }
    while (DSD_BYTE_READY(r->high, r->low)) {
        if (r->p >= r->end) return 0;                        /* out of data (WavPack 5.9.0) */
        r->value = (r->value << 8) | *r->p++; r->high = (r->high << 8) | 0xff; r->low <<= 8;
        nr++;
    }
    st->clk_decode += HW_HIGH_BIT_CLK + nr * HW_RENORM_CLK;
    sp->value += sp->f6 << 3;
    sp->byte = (sp->byte << 1) | (sp->f0 & 1);
    t = sp->value - (sp->f6 << 4);
    sp->factor += (asr(sp->value ^ sp->f0, 31) | 1) & asr(sp->value ^ t, 31);
    sp->f1 += asr((sp->f0 & VALUE_ONE) - sp->f1, 6);
    sp->f2 += asr((sp->f0 & VALUE_ONE) - sp->f2, 4);
    sp->f3 += asr(sp->f2 - sp->f3, 4);
    sp->f4 += asr(sp->f3 - sp->f4, 4);
    sp->value = asr(sp->f4 - sp->f5, 4);
    sp->f5 += sp->value;
    sp->f6 += asr(sp->value - sp->f6, 3);
    sp->value = sp->f1 - sp->f5 + f6xf(sp, st);
    track(st, sp);
    return 1;
}

static int hw_high(rc_t *r, const uint8_t *bp, const uint8_t *ep, uint32_t frames, int stereo, uint8_t *out, uint32_t *crc,
                   uint32_t *good, dsd_hw_stats_t *st) {
    uint32_t ptable[PTABLE_BINS];
    hwf_t f[2];
    int ch, i, rate_i, rate_s, nch = stereo ? 2 : 1;
    uint32_t k;
    memset(f, 0, sizeof f);
    if (ep - bp < (stereo ? 20 : 13)) return 0;
    rate_i = *bp++; rate_s = *bp++;
    st->clk_setup += 2;
    if (rate_s != 20) return 0;
    dsd_hw_ptable(ptable, rate_i, st);
    for (ch = 0; ch < nch; ch++) {
        hwf_t *sp = &f[ch];
        sp->f1 = (uint32_t)*bp++ << 12; sp->f2 = (uint32_t)*bp++ << 12; sp->f3 = (uint32_t)*bp++ << 12;
        sp->f4 = (uint32_t)*bp++ << 12; sp->f5 = (uint32_t)*bp++ << 12; sp->f6 = 0;
        sp->factor = (uint32_t)bp[0] | ((uint32_t)bp[1] << 8); bp += 2;
        sp->factor = (uint32_t)(int32_t)(int16_t)(uint16_t)sp->factor;        /* sign-extend 16 bits */
        st->clk_setup += 7;
    }
    r->high = 0xffffffff; r->low = 0; r->value = 0;
    for (i = 4; i--;) r->value = (r->value << 8) | *bp++;
    st->clk_setup += 4;
    r->p = bp; r->end = ep;
    for (k = 0; k < frames; k++) {
        int bit;
        *good = k;
        for (ch = 0; ch < nch; ch++) f[ch].value = f[ch].f1 - f[ch].f5 + f6xf(&f[ch], st);
        st->clk_decode += HW_HIGH_FRAME_CLK;
        for (bit = 0; bit < 8; bit++) for (ch = 0; ch < nch; ch++) if (!hw_high_bit(r, ptable, &f[ch], st)) return 0;
        for (ch = 0; ch < nch; ch++) {
            uint8_t byte = (uint8_t)(f[ch].byte & 0xff);
            out[stereo ? 2 * k + (uint32_t)ch : k] = byte;
            *crc += (*crc << 1) + byte;
            f[ch].factor -= asr(f[ch].factor + 512, 10);
        }
    }
    *good = frames;
    return 1;
}

/* ------------------------------------------------------------------ block */
int dsd_hw_decode_block(const uint8_t *blob, int len, uint32_t frames, uint32_t flags, uint32_t hdr_crc, uint8_t *out,
                        int *mode_out, int *mult_log2_out, uint32_t *crc_out, dsd_hw_stats_t *st) {
    /* Output rule (= libwavpack 5.9.0 asked for one frame per call): frames are emitted as they complete; on a decoding error
     * the frame being decoded and the rest of the block are 0x55; a CRC mismatch mutes only the final frame (the RTL holds
     * back one frame until the CRC is known); a bad block header / table mutes the whole block. */
    const uint8_t *bp = blob, *ep = blob + len;
    int mono = (flags & (4u | 0x40000000u)) ? 1 : 0, mode, ok = 0, rc = 0;
    uint32_t crc = 0xffffffff, k, good = 0;
    rc_t r;
    memset(st, 0, sizeof *st);
    memset(&r, 0, sizeof r);
    r.p = bp;
    *mode_out = -1; *mult_log2_out = -1; *crc_out = 0;
    st->out_bytes = frames * 2;
    if (len < 2 || blob[0] > 31) goto mute_all;
    *mult_log2_out = *bp++;
    mode = *bp++;
    *mode_out = mode;
    st->clk_setup += 2;
    r.p = bp;
    if (mode == 0) {
        uint32_t n = frames * (mono ? 1 : 2);
        if ((uint32_t)(ep - bp) != n) goto mute_all;
        for (k = 0; k < n; k++) crc += (crc << 1) + (out[k] = bp[k]);
        /* the RTL (dsd_core S_RAW / S_EMIT): one clock per input byte plus one per emitted frame, i.e. 3 clocks per stereo frame
           (1.5 per output byte) and 2 per mono frame (1.0) */
        st->clk_decode += (uint64_t)n * HW_RAW_BYTE_CLK + frames;
        r.p = bp + n;
        good = frames;
        ok = 1;
    } else if (mode == 1) ok = hw_fast(&r, bp, ep, frames, !mono, out, &crc, &good, st);
    else if (mode == 3) ok = hw_high(&r, bp, ep, frames, !mono, out, &crc, &good, st);
    else goto mute_all;
    st->in_bytes = (uint32_t)(r.p - blob);
    *crc_out = crc;
    if (ok && crc != hdr_crc) { good = frames - 1; rc = 1; }
    else if (!ok) rc = 2;
    if (mono) for (k = good; k--;) { out[2 * k + 1] = out[k]; out[2 * k] = out[k]; }   /* the RTL emits each byte twice */
    memset(out + 2 * (size_t)good, 0x55, (size_t)(frames - good) * 2);
    return rc;
mute_all:
    memset(out, 0x55, (size_t)frames * 2);
    return 2;
}
