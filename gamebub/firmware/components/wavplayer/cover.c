// SPDX-License-Identifier: GPL-3.0-only
// cover.c -- an album cover for the Game Bub player's picture: a JPEG, from a file or from inside
// one (the APEv2 tag's "Cover Art (Front)" item), decoded with TJpgDec and reduced to COVER_N x COVER_N RGB555 pixels, handed
// out a finished row at a time. The whole picture never sits in RAM.
//
// Memory, all freed before returning: TJpgDec's work area (3,100 bytes, the ROM version's size) and the rows of one band of
// the image (at most ~17 rows x 240 bytes; usually 2-5 rows). The decoder: the ESP32-S3's ROM copy (COVER_ROM, as Espressif's
// esp_jpeg uses it) on the device; on the PC, TJpgDec R0.03 (ChaN; esp_jpeg's tjpgd.c) for the tests (covertest/).
//
// Reduction (from the centred square: a non-square cover is cropped): TJpgDec first scales by 1/1, 1/2, 1/4 or 1/8 (it
// averages), the largest that keeps the shorter side >= 2 x COVER_N; then each output pixel is the average of the 2-4 x 2-4
// decoded pixels that fall in it (a box filter: board, taking the centre pixel instead turned fine line art into
// noise). A cover smaller than 2 x COVER_N keeps the centre-pixel sampling (each output pixel then covers 1-2 pixels, or
// fewer when enlarged). Box filter memory: the sums of the output rows one band touches (up to 11 rows x 720 bytes). Limits:
// baseline JPEG only (progressive JPEG, 12-bit, CMYK and arithmetic coding are refused by TJpgDec: COVER_E_FORMAT); PNG and
// anything else is not a JPEG (COVER_E_FORMAT).
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include "cover.h"

#if COVER_ROM
#include "rom/tjpgd.h"
typedef unsigned int in_ret_t, in_len_t, out_ret_t;
#else
#include "tjpgd.h"
typedef size_t in_ret_t, in_len_t;
typedef int out_ret_t;
#endif

#define WORK 3100

typedef struct {
    int fd;
    uint32_t left;                  // bytes of the JPEG not yet read
    cover_row_fn row;
    void *ctx;
    cover_tick_fn tick;
    unsigned ws, hs;                // the decoded (scaled) size
    unsigned x0, y0, sq;            // the centred square used
    uint16_t sx[COVER_N];           // source column of each output column
    uint16_t *band;                 // rows of the current band (centre-pixel mode)
    unsigned band_rows;             // its capacity
    int box;                        // box filter mode
    uint8_t cnt[COVER_N];           // box: the source pixels of each output column (and row: the crop is square)
    uint16_t *acc;                  // box: r, g, b sums of output rows acc_base ..
    unsigned acc_rows, acc_base;
    int cur_top;                    // the band being filled (-1: none yet)
    int cur_top_bottom;             // its last source row (box mode)
    unsigned oy_lo, oy_hi;          // its output rows (oy_hi exclusive)
    unsigned next_oy;               // the first output row not yet in a band
    int stop;                       // the row callback asked to stop
} cv_t;

static unsigned src_of(const cv_t *c, unsigned o) { return (unsigned)(((2u * o + 1u) * c->sq) / (2u * COVER_N)); }

static in_ret_t in_cb(JDEC *jd, uint8_t *buf, in_len_t n)
{
    cv_t *c = (cv_t *)jd->device;
    if (c->tick) c->tick();
    if (n > c->left) n = (in_len_t)c->left;
    if (!buf) {
        if (lseek(c->fd, (off_t)n, SEEK_CUR) < 0) return 0;
        c->left -= (uint32_t)n;
        return (in_ret_t)n;
    }
    in_len_t got = 0;
    while (got < n) {
        ssize_t r = read(c->fd, buf + got, n - got);
        if (r <= 0) break;
        got += (in_len_t)r;
    }
    c->left -= (uint32_t)got;
    return (in_ret_t)got;
}

static void flush(cv_t *c)
{
    for (unsigned oy = c->oy_lo; oy < c->oy_hi && !c->stop; oy++)
        if (c->row(c->ctx, (int)oy, c->band + (size_t)(oy - c->oy_lo) * COVER_N, COVER_N) != 0) c->stop = 1;
}

static unsigned box_of(const cv_t *c, unsigned j) { return (unsigned)(((uint32_t)j * COVER_N) / c->sq); }

// box mode: hand out the output rows whose source rows all came (the source rows up to `last`), keep the rest
static void box_emit(cv_t *c, int last)
{
    if (last < (int)c->y0) return;
    unsigned next = (unsigned)last + 1 - c->y0;
    unsigned done = next >= c->sq ? COVER_N : box_of(c, next);
    uint16_t px[COVER_N];
    unsigned oy;
    for (oy = c->acc_base; oy < done && !c->stop; oy++) {
        const uint16_t *a = c->acc + (size_t)(oy - c->acc_base) * COVER_N * 3;
        for (unsigned ox = 0; ox < COVER_N; ox++) {
            unsigned n = (unsigned)c->cnt[ox] * c->cnt[oy];
            if (!n) n = 1;
            unsigned r = (a[ox * 3] + n / 2) / n, g = (a[ox * 3 + 1] + n / 2) / n, b = (a[ox * 3 + 2] + n / 2) / n;
            px[ox] = (uint16_t)(((r >> 3) << 10) | ((g >> 3) << 5) | (b >> 3));
        }
        if (c->row(c->ctx, (int)oy, px, COVER_N) != 0) c->stop = 1;
    }
    if (done > c->acc_base) {
        unsigned k = done - c->acc_base, keep = k < c->acc_rows ? c->acc_rows - k : 0;
        size_t rowb = (size_t)COVER_N * 3 * 2;
        if (keep) memmove(c->acc, c->acc + (size_t)k * COVER_N * 3, keep * rowb);
        memset((uint8_t *)c->acc + keep * rowb, 0, (c->acc_rows - keep) * rowb);
        c->acc_base = done;
        c->next_oy = done;
    }
}

static out_ret_t out_box(cv_t *c, const uint8_t *px, JRECT *r)
{
    if ((int)r->top != c->cur_top) {
        if (c->cur_top >= 0) box_emit(c, c->cur_top_bottom);
        if (c->tick) c->tick();
        c->cur_top = r->top;
        c->cur_top_bottom = r->bottom;
    }
    unsigned rw = (unsigned)(r->right - r->left + 1);
    for (unsigned sy = r->top; sy <= r->bottom; sy++) {
        if (sy < c->y0 || sy >= c->y0 + c->sq) continue;
        unsigned oy = box_of(c, sy - c->y0);
        if (oy < c->acc_base || oy - c->acc_base >= c->acc_rows) continue;   // cannot happen (acc_rows is the bound); safe
        uint16_t *a = c->acc + (size_t)(oy - c->acc_base) * COVER_N * 3;
        const uint8_t *p = px + 3u * (sy - r->top) * rw;
        for (unsigned sx = r->left; sx <= r->right; sx++, p += 3) {
            if (sx < c->x0 || sx >= c->x0 + c->sq) continue;
            uint16_t *q = a + 3u * box_of(c, sx - c->x0);
            q[0] += p[0]; q[1] += p[1]; q[2] += p[2];
        }
    }
    return 1;
}

static out_ret_t out_cb(JDEC *jd, void *bitmap, JRECT *r)
{
    cv_t *c = (cv_t *)jd->device;
    if (c->stop) return 0;
    if (c->box) return out_box(c, (const uint8_t *)bitmap, r);
    if ((int)r->top != c->cur_top) {
        // a new band: the previous one's rows are complete
        if (c->cur_top >= 0) flush(c);
        if (c->tick) c->tick();
        c->cur_top = r->top;
        c->oy_lo = c->next_oy;
        unsigned oy = c->next_oy;
        while (oy < COVER_N && c->y0 + src_of(c, oy) <= r->bottom) oy++;
        if (oy - c->oy_lo > c->band_rows) oy = c->oy_lo + c->band_rows;   // cannot happen (band_rows is the bound); safe
        c->oy_hi = c->next_oy = oy;
    }
    const uint8_t *px = (const uint8_t *)bitmap;
    unsigned rw = (unsigned)(r->right - r->left + 1);
    for (unsigned oy = c->oy_lo; oy < c->oy_hi; oy++) {
        unsigned sy = c->y0 + src_of(c, oy);
        if (sy < r->top || sy > r->bottom) continue;
        uint16_t *dst = c->band + (size_t)(oy - c->oy_lo) * COVER_N;
        for (unsigned ox = 0; ox < COVER_N; ox++) {
            unsigned sx = c->sx[ox];
            if (sx < r->left) continue;
            if (sx > r->right) break;
            const uint8_t *p = px + 3u * ((sy - r->top) * rw + (sx - r->left));
            dst[ox] = (uint16_t)(((p[0] >> 3) << 10) | ((p[1] >> 3) << 5) | (p[2] >> 3));
        }
    }
    return 1;
}

int cover_decode(const char *path, uint32_t offset, uint32_t length, cover_row_fn row, void *ctx, cover_tick_fn tick)
{
    int rc = COVER_E_FORMAT;
    cv_t *c = (cv_t *)calloc(1, sizeof(cv_t));
    void *work = malloc(WORK);
    if (!c || !work) { free(c); free(work); return COVER_E_MEMORY; }
    c->row = row; c->ctx = ctx; c->tick = tick; c->cur_top = -1;
    c->fd = open(path, O_RDONLY);
    if (c->fd < 0) { free(c); free(work); return COVER_E_OPEN; }
    if (length == 0) {
        off_t end = lseek(c->fd, 0, SEEK_END);
        length = end > (off_t)offset ? (uint32_t)(end - (off_t)offset) : 0;
    }
    c->left = length;
    uint8_t soi[2] = {0, 0};
    if (lseek(c->fd, (off_t)offset, SEEK_SET) < 0 || read(c->fd, soi, 2) != 2 || soi[0] != 0xFF || soi[1] != 0xD8) {
        rc = COVER_E_FORMAT;                                    // not a JPEG (a PNG, say)
        goto out;
    }
    lseek(c->fd, (off_t)offset, SEEK_SET);

    JDEC jd;
    memset(&jd, 0, sizeof jd);
    if (jd_prepare(&jd, in_cb, work, WORK, c) != JDR_OK) { rc = COVER_E_FORMAT; goto out; }   // progressive, CMYK, damaged ...
    unsigned w = jd.width, h = jd.height, s = 0;
    while (s < 3 && ((w < h ? w : h) >> (s + 1)) >= 2 * COVER_N) s++;
    c->ws = w >> s; c->hs = h >> s;
    if (c->ws == 0 || c->hs == 0) { rc = COVER_E_FORMAT; goto out; }
    c->sq = c->ws < c->hs ? c->ws : c->hs;
    c->x0 = (c->ws - c->sq) / 2; c->y0 = (c->hs - c->sq) / 2;
    for (unsigned o = 0; o < COVER_N; o++) c->sx[o] = (uint16_t)(c->x0 + src_of(c, o));
    // a band's source rows (8 or 16 per MCU row, scaled)
    unsigned bh = (8u * (jd.msy ? jd.msy : 2u)) >> s;
    if (bh == 0) bh = 1;
    c->box = c->sq >= 2 * COVER_N;
    if (c->box) {
        // sums of the output rows one band touches, and one carried over from the band before
        for (unsigned j = 0; j < c->sq; j++) c->cnt[box_of(c, j)]++;
        c->acc_rows = (bh * COVER_N + c->sq - 1) / c->sq + 2;
        if (c->acc_rows > COVER_N) c->acc_rows = COVER_N;
        c->acc = (uint16_t *)calloc((size_t)c->acc_rows * COVER_N * 3, 2);
        if (!c->acc) { rc = COVER_E_MEMORY; goto out; }
    } else {
        // the output rows one band can hold: its source rows mapped to output rows, plus one
        c->band_rows = (bh * COVER_N + c->sq - 1) / c->sq + 1;
        if (c->band_rows > COVER_N) c->band_rows = COVER_N;
        c->band = (uint16_t *)malloc((size_t)c->band_rows * COVER_N * 2);
        if (!c->band) { rc = COVER_E_MEMORY; goto out; }
    }
    JRESULT jr = jd_decomp(&jd, out_cb, (uint8_t)s);
    if (c->cur_top >= 0) { if (c->box) box_emit(c, c->cur_top_bottom); else flush(c); }
    if (c->stop) rc = COVER_E_STOPPED;
    else if (jr != JDR_OK) rc = COVER_E_DECODE;
    else if (c->next_oy < COVER_N) rc = COVER_E_DECODE;          // ended early
    else rc = COVER_OK;
out:
    close(c->fd);
    free(c->band);
    free(c->acc);
    free(c);
    free(work);
    return rc;
}
