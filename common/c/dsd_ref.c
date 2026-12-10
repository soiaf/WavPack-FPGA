// SPDX-License-Identifier: BSD-3-Clause
/* dsd_ref.c -- see dsd_ref.h.
 *
 * The DSD block decoder follows WavPack's unpack_dsd.c (libwavpack 5.9.0, Copyright (c) 1998 - 2024 David Bryant, BSD licence;
 * the licence text is in common/c/license.txt), with frame-by-frame muting (see dsd_ref.h). Differences that do not change the output:
 *   - one block per call, all state local (WavPack's DSD state is per block too: everything is re-initialised from the block's
 *     own header bytes, only the decimator carries across blocks);
 *   - fast mode finds the byte value with a binary search over the cumulative probability table instead of WavPack's
 *     value_lookup table (the same answer: the smallest c with summed[c] > index); this is how the hardware will do it.
 * The PCM path is WavPack's decimate_dsd_run without extrapolate_pcm, plus the half-band stages of dsd_hb_coefs.h.
 */
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "dsd_ref.h"
#include "dsd_hb_coefs.h"

#define MAX_HISTORY_BITS   5
#define MAX_BYTES_PER_BIN  1280
#define DSD_BYTE_READY(low, high) (!(((low) ^ (high)) & 0xff000000))

typedef struct { const uint8_t *p, *end; uint32_t low, high, value; } rc_t;

/* ------------------------------------------------------------------ fast mode (1) */
static int decode_fast(const uint8_t *bp, const uint8_t *ep, uint32_t frames, int stereo, uint8_t *out, uint32_t *crc, uint32_t *good) {
    static uint8_t prob[1 << MAX_HISTORY_BITS][256];
    static uint16_t sum[1 << MAX_HISTORY_BITS][256];
    int history_bins, bi, i, total = 0;
    unsigned max_probability;
    rc_t r;
    uint32_t p0 = 0, p1 = 0, n = frames * (stereo ? 2 : 1), k;

    if (bp == ep) return 0;
    {
        int hb = *bp++;
        if (bp == ep || hb > MAX_HISTORY_BITS) return 0;
        history_bins = 1 << hb;
    }
    max_probability = *bp++;
    if (max_probability < 0xff) {
        uint8_t *o = &prob[0][0], *oe = o + 256 * history_bins;
        while (o < oe && bp < ep) {
            int code = *bp++;
            if (code > (int)max_probability) { int z = code - (int)max_probability; while (o < oe && z--) *o++ = 0; }
            else if (code) *o++ = (uint8_t)code;
            else break;
        }
        if (o < oe || (bp < ep && *bp++)) return 0;
    } else if (ep - bp > 256 * history_bins) {
        memcpy(prob, bp, (size_t)(256 * history_bins)); bp += 256 * history_bins;
    } else return 0;

    for (bi = 0; bi < history_bins; bi++) {
        int32_t s = 0;
        for (i = 0; i < 256; i++) sum[bi][i] = (uint16_t)(s += prob[bi][i]);
        if (s && (total += s) > history_bins * MAX_BYTES_PER_BIN) return 0;
    }
    if (ep - bp < 4 || total > history_bins * MAX_BYTES_PER_BIN) return 0;
    r.value = 0;
    for (i = 4; i--;) r.value = (r.value << 8) | *bp++;
    r.low = 0; r.high = 0xffffffff; r.p = bp; r.end = ep;

    for (k = 0; k < n; k++) {
        uint32_t mult, index, code, tot = sum[p0][255];
        *good = stereo ? k >> 1 : k;                 /* frames complete before this symbol */
        if (!tot) return 0;
        mult = (r.high - r.low) / tot;
        if (!mult) {
            if (r.end - r.p >= 4) { for (i = 4; i--;) r.value = (r.value << 8) | *r.p++; }
            else return 0;                           /* WavPack 5.9.0: out of data */
            r.low = 0; r.high = 0xffffffff;
            mult = r.high / tot;
            if (!mult) return 0;
        }
        index = (r.value - r.low) / mult;
        if (index >= tot) return 0;
        {   /* smallest code with sum[code] > index (WavPack: value_lookup[p0][index]) */
            int lo = 0, hi = 255;
            while (lo < hi) { int mid = (lo + hi) >> 1; if (sum[p0][mid] > index) hi = mid; else lo = mid + 1; }
            code = (uint32_t)lo;
        }
        out[k] = (uint8_t)code;
        if (code) r.low += sum[p0][code - 1] * mult;
        r.high = r.low + prob[p0][code] * mult - 1;
        *crc += (*crc << 1) + code;
        if (!stereo) p0 = code & (uint32_t)(history_bins - 1);
        else { p0 = p1; p1 = code & (uint32_t)(history_bins - 1); }
        while (DSD_BYTE_READY(r.high, r.low)) {
            if (r.p >= r.end) return 0;              /* WavPack 5.9.0: out of data */
            r.value = (r.value << 8) | *r.p++; r.high = (r.high << 8) | 0xff; r.low <<= 8;
        }
    }
    *good = frames;
    return 1;
}

/* ------------------------------------------------------------------ high mode (3) */
#define PTABLE_BITS 8
#define PTABLE_BINS (1 << PTABLE_BITS)
#define PTABLE_MASK (PTABLE_BINS - 1)
#define UP   0x010000fe
#define DOWN 0x00010000
#define DECAY 8
#define PRECISION 20
#define VALUE_ONE (1 << PRECISION)
#define PRECISION_USE 12
#define RATE_S 20

typedef struct { int32_t value, filter0, filter1, filter2, filter3, filter4, filter5, filter6, factor, byte; } dsdf_t;

static void init_ptable(int32_t *table, int rate_i, int rate_s) {
    int value = 0x808000, rate = rate_i << 8, c, i;
    for (c = (rate + 128) >> 8; c--;) value += (DOWN - value) >> DECAY;
    for (i = 0; i < PTABLE_BINS / 2; ++i) {
        table[i] = value;
        table[PTABLE_BINS - 1 - i] = 0x100ffff - value;
        if (value > 0x010000) {
            rate += (rate * rate_s + 128) >> 8;
            for (c = (rate + 64) >> 7; c--;) value += (DOWN - value) >> DECAY;
        }
    }
}

static int high_bit(rc_t *r, int32_t *ptable, dsdf_t *sp) {
    int32_t *pp = ptable + ((sp->value >> (PRECISION - PRECISION_USE)) & PTABLE_MASK);
    uint32_t split = r->low + ((r->high - r->low) >> 8) * (uint32_t)(*pp >> 16);
    if (r->value <= split) { r->high = split; *pp += (UP - *pp) >> DECAY; sp->filter0 = -1; }
    else { r->low = split + 1; *pp += (DOWN - *pp) >> DECAY; sp->filter0 = 0; }
    while (DSD_BYTE_READY(r->high, r->low)) {
        if (r->p >= r->end) return 0;                /* WavPack 5.9.0: out of data */
        r->value = (r->value << 8) | *r->p++; r->high = (r->high << 8) | 0xff; r->low <<= 8;
    }
    sp->value += sp->filter6 * 8;
    sp->byte = (sp->byte << 1) | (sp->filter0 & 1);
    sp->factor += (((sp->value ^ sp->filter0) >> 31) | 1) & ((sp->value ^ (sp->value - (sp->filter6 * 16))) >> 31);
    sp->filter1 += ((sp->filter0 & VALUE_ONE) - sp->filter1) >> 6;
    sp->filter2 += ((sp->filter0 & VALUE_ONE) - sp->filter2) >> 4;
    sp->filter3 += (sp->filter2 - sp->filter3) >> 4;
    sp->filter4 += (sp->filter3 - sp->filter4) >> 4;
    sp->value = (sp->filter4 - sp->filter5) >> 4;
    sp->filter5 += sp->value;
    sp->filter6 += (sp->value - sp->filter6) >> 3;
    sp->value = sp->filter1 - sp->filter5 + ((sp->filter6 * sp->factor) >> 2);
    return 1;
}

static int decode_high(const uint8_t *bp, const uint8_t *ep, uint32_t frames, int stereo, uint8_t *out, uint32_t *crc, uint32_t *good) {
    int32_t ptable[PTABLE_BINS];
    dsdf_t f[2];
    rc_t r;
    int ch, i, rate_i, rate_s;
    uint32_t k;
    memset(f, 0, sizeof f);
    if (ep - bp < (stereo ? 20 : 13)) return 0;
    rate_i = *bp++; rate_s = *bp++;
    if (rate_s != RATE_S) return 0;
    init_ptable(ptable, rate_i, rate_s);
    for (ch = 0; ch < (stereo ? 2 : 1); ch++) {
        dsdf_t *sp = &f[ch];
        sp->filter1 = *bp++ << (PRECISION - 8); sp->filter2 = *bp++ << (PRECISION - 8); sp->filter3 = *bp++ << (PRECISION - 8);
        sp->filter4 = *bp++ << (PRECISION - 8); sp->filter5 = *bp++ << (PRECISION - 8); sp->filter6 = 0;
        sp->factor = *bp++ & 0xff; sp->factor |= (*bp++ << 8) & 0xff00; sp->factor = (int32_t)((uint32_t)sp->factor << 16) >> 16;
    }
    r.high = 0xffffffff; r.low = 0; r.value = 0;
    for (i = 4; i--;) r.value = (r.value << 8) | *bp++;
    r.p = bp; r.end = ep;
    for (k = 0; k < frames; k++) {
        int bit;
        *good = k;
        f[0].value = f[0].filter1 - f[0].filter5 + ((f[0].filter6 * f[0].factor) >> 2);
        if (stereo) f[1].value = f[1].filter1 - f[1].filter5 + ((f[1].filter6 * f[1].factor) >> 2);
        for (bit = 0; bit < 8; bit++) {
            if (!high_bit(&r, ptable, &f[0])) return 0;
            if (stereo && !high_bit(&r, ptable, &f[1])) return 0;
        }
        *crc += (*crc << 1) + (uint32_t)(out[stereo ? 2 * k : k] = (uint8_t)(f[0].byte & 0xff));
        f[0].factor -= (f[0].factor + 512) >> 10;
        if (stereo) {
            *crc += (*crc << 1) + (uint32_t)(out[2 * k + 1] = (uint8_t)(f[1].byte & 0xff));
            f[1].factor -= (f[1].factor + 512) >> 10;
        }
    }
    *good = frames;
    return 1;
}

int dsd_decode_block(const uint8_t *blob, int len, uint32_t frames, uint32_t flags, uint32_t hdr_crc, uint8_t *out,
                     int *mode_out, int *mult_log2_out, uint32_t *crc_out) {
    const uint8_t *bp = blob, *ep = blob + len;
    int mono = (flags & (DSDR_MONO_FLAG | DSDR_FALSE_STEREO)) ? 1 : 0, mode, ok = 0, rc = 0;
    uint32_t crc = 0xffffffff, k, good = 0;
    uint8_t *tmp = out;               /* mono blocks decode into the first half, then expand */
    *mode_out = -1; *mult_log2_out = -1; *crc_out = 0;
    if (len < 2 || blob[0] > 31) goto mute_all;
    *mult_log2_out = *bp++;
    mode = *bp++;
    *mode_out = mode;
    if (mode == 0) {
        uint32_t n = frames * (mono ? 1 : 2);
        if ((uint32_t)(ep - bp) != n) goto mute_all;
        for (k = 0; k < n; k++) crc += (crc << 1) + (tmp[k] = bp[k]);
        good = frames;
        ok = 1;
    } else if (mode == 1) ok = decode_fast(bp, ep, frames, !mono, tmp, &crc, &good);
    else if (mode == 3) ok = decode_high(bp, ep, frames, !mono, tmp, &crc, &good);
    else goto mute_all;
    *crc_out = crc;
    if (ok && crc != hdr_crc) { good = frames - 1; rc = 1; }     /* only the final frame (the call that ends the block) */
    else if (!ok) rc = 2;
    if (mono) for (k = good; k--;) { out[2 * k + 1] = tmp[k]; out[2 * k] = tmp[k]; }
    memset(out + 2 * (size_t)good, 0x55, (size_t)(frames - good) * 2);
    return rc;
mute_all:
    memset(out, 0x55, (size_t)frames * 2);
    return 2;
}

/* ------------------------------------------------------------------ PCM path */
static const int32_t decm_filter[56] = {
    4, 17, 56, 147, 336, 692, 1315, 2337, 3926, 6281, 9631, 14216, 20275, 28021, 37619, 49155,
    62616, 77870, 94649, 112551, 131049, 149507, 167220, 183448, 197472, 208636, 216402, 220385, 220385, 216402, 208636, 197472,
    183448, 167220, 149507, 131049, 112551, 94649, 77870, 62616, 49155, 37619, 28021, 20275, 14216, 9631, 6281, 3926,
    2337, 1315, 692, 336, 147, 56, 17, 4,
};
static int32_t conv[7][256];
static int conv_ready;
static void conv_init(void) {               /* exactly decimate_dsd_init's tables */
    double fsum = 0, scale; int i, j;
    memset(conv, 0, sizeof conv);
    for (i = 0; i < 56; i++) fsum += decm_filter[i];
    scale = ((1 << 23) - 1) / fsum * 16.0;
    for (i = 0; i < 56; i++) {
        int t = (int)floor(decm_filter[i] * scale + 0.5);
        if (t) for (j = 0; j < 256; j++) { if (j & (0x80 >> (i & 7))) conv[i >> 3][j] += t; else conv[i >> 3][j] -= t; }
    }
    conv_ready = 1;
}

const int32_t *dsd_conv_tables(void) { if (!conv_ready) conv_init(); return &conv[0][0]; }

int dsd_pcm_init(dsd_pcm_t *s, uint32_t fs8, uint32_t out_rate) {
    int c, i, first, count = 0;
    uint32_t r;
    if (!conv_ready) conv_init();
    memset(s, 0, sizeof *s);
    int pre = 0;
    if (fs8 == 1411200) { pre = 1; first = 0; fs8 = 705600; }                        /* DSD256: stage 4 (1411.2 -> 705.6) first */
    else if (fs8 == 705600) first = 0; else if (fs8 == 352800) first = 1; else return -1;     /* DSD128 / DSD64 */
    if (pre && out_rate == 1411200) return -1;                                         /* fs/8 itself is not offered */
    for (r = fs8; r > out_rate && first + count < 4; r >>= 1) count++;
    if (r != out_rate) return -1;
    s->n_hb = (pre << 6) | (first << 4) | count;
    for (c = 0; c < 2; c++) for (i = 0; i < 7; i++) s->delay[c][i] = 0x55;
    return 0;
}

int32_t dsd_dec8(dsd_pcm_t *s, int ch, uint8_t byte) {
    uint8_t *d = s->delay[ch]; int32_t sum = 0; int i;
    for (i = 0; i < 6; i++) sum += conv[i][d[i] = d[i + 1]];
    sum += conv[6][d[6] = byte];
    return (sum + 8) >> 4;
}

static int64_t floor_shift(int64_t v, int sh) { return v >= 0 ? v >> sh : -((-v + ((int64_t)1 << sh) - 1) >> sh); }

/* one half-band stage: push x; returns 1 and sets *y on every 2nd input */
static int hb_push(dsd_pcm_t *s, int st, int ch, int32_t x, int32_t *y) {
    static const int32_t *tab[5] = { hb_s705, hb_s352, hb_s176, hb_s88, hb_s1411 };
    static const int len[5] = { 19, 19, 27, 143, 15 };
    int64_t *h = s->hist[st][ch], acc = 0, v;
    int n = len[st], k;
    memmove(h + 1, h, sizeof(int64_t) * (size_t)(n - 1));
    h[0] = x;
    if (!(s->pos[st][ch]++ & 1)) return 0;
    for (k = 0; k < n; k++) acc += (int64_t)tab[st][k] * h[k];
    v = floor_shift(acc + ((int64_t)1 << 22), 23);
    if (v > 8388607) v = 8388607; else if (v < -8388608) v = -8388608;
    *y = (int32_t)v;
    return 1;
}

int dsd_pcm_run(dsd_pcm_t *s, const uint8_t *dsd, int nframes, int32_t *pcm) {
    /* stages: DSD64 (fs/8 = 352.8 kHz) starts at stage 1 (hb_s352), DSD128 at stage 0 (hb_s705); n_hb = (first << 4) | count */
    int first = (s->n_hb >> 4) & 3, count = s->n_hb & 15, pre = (s->n_hb >> 6) & 1, i, c, nout = 0;
    for (i = 0; i < nframes; i++) {
        int32_t v[2]; int have = 1, st;
        for (c = 0; c < 2; c++) v[c] = dsd_dec8(s, c, dsd[2 * i + c]);
        if (pre) {                     /* DSD256: 1411.2 -> 705.6 kHz first (stage 4) */
            int32_t y[2]; int got = 0;
            for (c = 0; c < 2; c++) got = hb_push(s, 4, c, v[c], &y[c]);
            if (!got) have = 0; else { v[0] = y[0]; v[1] = y[1]; }
        }
        for (st = first; st < first + count && have; st++) {
            int32_t y[2]; int got = 0;
            for (c = 0; c < 2; c++) got = hb_push(s, st, c, v[c], &y[c]);
            if (!got) have = 0; else { v[0] = y[0]; v[1] = y[1]; }
        }
        if (have) { pcm[2 * nout] = v[0]; pcm[2 * nout + 1] = v[1]; nout++; }
    }
    return nout;
}
