// SPDX-License-Identifier: BSD-3-Clause
/* cover.c -- album covers for the Tang player: finds a cover (APEv2 tag item or a picture file in the folder) and
 * decodes it with TJpgDec (tjpgd/, ChaN) to COVER_N x COVER_N RGB565, handed out a row at a time; the picture is never held
 * whole. Reads through FatFs (on the BL616: the card through the FPGA, fileio.c). BSD.
 *
 * Reduction: from the centred square (non-square covers are cropped). TJpgDec first scales by 1/1..1/8, the most that keeps the
 * square's side >= 2 x COVER_N; then each output pixel is the average of the source pixels that fall in it (a box filter; the
 * Game Bub's board run showed that taking one pixel per output turns line art into noise). Covers smaller than COVER_N are
 * enlarged (each source pixel fills several output pixels). Memory: TJpgDec's work area (4 KB), the sums of ACC output rows. */
#include <stdio.h>
#include <string.h>
#include "cover.h"
#include "tjpgd/tjpgd.h"
/* 4-byte aligned buffers (the BL616's reads): GCC's attribute, Visual C++'s declspec (the Windows pack tool) */
#if defined(_MSC_VER)
#define ALIGN4_PRE __declspec(align(4))
#define ALIGN4_POST
#else
#define ALIGN4_PRE
#define ALIGN4_POST __attribute__((aligned(4)))
#endif

/* ---------------- finding the cover ---------------- */
static int ci_eq (const char *a, const char *b) { for (; *a && *b; a++, b++) { int x = *a, y = *b; if (x >= 'A' && x <= 'Z') x += 32; if (y >= 'A' && y <= 'Z') y += 32; if (x != y) return 0; } return !*a && !*b; }
static uint32_t le32 (const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
/* the APEv2 tag at the file's end (after it maybe an ID3v1 tag): its "Cover Art (Front)" item */
static int ape_cover (const char *wv, uint32_t *off, uint32_t *len)
{
    static FIL f; uint8_t b[64]; UINT n; int found = 0;
    if (f_open (&f, wv, FA_READ) != FR_OK) return 0;
    FSIZE_t sz = f_size (&f), foot = 0;
    for (int k = 0; k < 2 && !foot; k++) {               /* the footer: at the end, or before a 128-byte ID3v1 tag */
        FSIZE_t at = sz - 32 - (k ? 128 : 0);
        if (sz < 32 + (k ? 128u : 0u)) break;
        if (f_lseek (&f, at) != FR_OK || f_read (&f, b, 32, &n) != FR_OK || n != 32) break;
        if (!memcmp (b, "APETAGEX", 8)) foot = at;
    }
    if (foot) {
        uint32_t tsize = le32 (b + 12), items = le32 (b + 16);   /* tsize: items + footer */
        if (tsize >= 32 && tsize - 32 <= foot) {
            FSIZE_t p = foot - (tsize - 32), end = foot;
            for (uint32_t i = 0; i < items && i < 256 && p + 8 < end && !found; i++) {   /* (at most 256 items, as tags.c) */
                char key[64]; int kl = 0, kn = 0;
                if (f_lseek (&f, p) != FR_OK || f_read (&f, b, 8, &n) != FR_OK || n != 8) break;
                uint32_t vsize = le32 (b); p += 8;
                for (;;) {                                /* the key, NUL-terminated (at most 255 bytes) */
                    uint8_t c; if (f_read (&f, &c, 1, &n) != FR_OK || n != 1) { p = end; break; }
                    p++;
                    if (!c) break;
                    if (kl < (int)sizeof key - 1) key[kl++] = (char)c;
                    if (++kn > 255) { p = end; break; }   /* (counted apart from kl, which stops at 63) */
                }
                key[kl] = 0;
                if (p >= end) break;
                if (ci_eq (key, "Cover Art (Front)") && vsize > 1) {
                    /* the value: a file name, NUL, then the picture */
                    uint32_t k2 = 0; uint8_t c;
                    while (k2 < vsize && k2 < 512 && f_read (&f, &c, 1, &n) == FR_OK && n == 1) { k2++; if (!c) break; }
                    if (k2 < vsize) { *off = (uint32_t)(p + k2); *len = vsize - k2; found = 1; }
                }
                p += vsize;
            }
        }
    }
    f_close (&f);
    return found;
}
int cover_find (const char *wv_path, const char *dir, char *path, int path_n, uint32_t *off, uint32_t *len, int *embedded)
{
    static const char *names[] = { "cover.jpg", "folder.jpg", "front.jpg", "cover.jpeg", "folder.jpeg", "front.jpeg" };
    static FILINFO fi;
    if (ape_cover (wv_path, off, len)) { snprintf (path, (size_t)path_n, "%s", wv_path); *embedded = 1; return 1; }
    for (unsigned i = 0; i < sizeof names / sizeof names[0]; i++) {
        snprintf (path, (size_t)path_n, "%s/%s", dir, names[i]);   /* (FAT and exFAT match names in any case) */
        if (f_stat (path, &fi) == FR_OK && !(fi.fattrib & AM_DIR) && fi.fsize > 0) {
            *off = 0; *len = (uint32_t)fi.fsize; *embedded = 0; return 1;
        }
    }
    return 0;
}

/* ---------------- decoding ---------------- */
#ifndef COVER_ACC
#define COVER_ACC 40                              /* output rows summed at once (the MiSTer player: COVER_N, memory is plentiful) */
#endif
#define ACC COVER_ACC
#define SRC_MAX 1500                              /* the decoded square's side, at most (16-bit sums: <= 13 x 13 pixels each) */
/* reading: TJpgDec asks for 512 bytes at a time, and FatFs fetched each sector with its own request to the FPGA
   (a 3.3 MB cover.jpg took 16 s on the board, about 200 kB/s). The file is now read RB bytes at a time, sector-aligned, so FatFs
   reads whole runs of sectors straight into rb (one SECTOR_READ request of up to 64 sectors each, fileio.c). */
#define RB 32768
static ALIGN4_PRE uint8_t rb[RB] ALIGN4_POST;
extern uint32_t now_ms (void);
static struct {
    FIL f; uint32_t left; int bad_read;
    uint32_t fleft;                               /* the picture's bytes not yet read from the file */
    uint32_t rb_at, rb_n;                         /* rb: the next byte, the bytes in it */
    uint32_t read_ms;
    cover_row_fn row; void *ctx; cover_tick_fn tick;
    unsigned x0, y0, sq;                          /* the centred square in the decoded (scaled) picture */
    uint16_t lo[SRC_MAX], hi[SRC_MAX];            /* source -> output columns / rows [lo, hi] */
    uint16_t acc[ACC][COVER_N][3];                /* sums of output rows next_out .. next_out + ACC - 1 (ring by row % ACC) */
    uint8_t cnt[COVER_N];                         /* source pixels per output column / row (the square: the same both ways) */
    uint16_t last[COVER_N];                       /* the last source row (and column) of each output row */
    unsigned next_out;                            /* the first output row not yet handed out */
    int cur_top;                                  /* the MCU row being decoded */
    unsigned ticks;
} C;
/* the next piece of the picture into rb: up to the next sector boundary first, then RB bytes at a time */
static int rb_fill (void)
{
    uint32_t want = RB, pos = (uint32_t)f_tell (&C.f);
    if (pos % 512u) want = 512u - pos % 512u;
    if (want > C.fleft) want = C.fleft;
    if (!want) return 0;
    UINT got = 0; uint32_t t0 = now_ms ();
    if (f_read (&C.f, rb, (UINT)want, &got) != FR_OK || !got) { C.bad_read = 1; return 0; }
    C.read_ms += now_ms () - t0;
    C.fleft -= got; C.rb_at = 0; C.rb_n = got;
    return 1;
}
static size_t in_cb (JDEC *jd, uint8_t *buf, size_t n)
{
    (void)jd; size_t got = 0;
    if (n > C.left) n = C.left;
    while (got < n) {
        if (C.rb_at >= C.rb_n && !rb_fill ()) break;
        size_t k = C.rb_n - C.rb_at; if (k > n - got) k = n - got;
        if (buf) memcpy (buf + got, rb + C.rb_at, k);
        C.rb_at += (uint32_t)k; got += k;
    }
    if (got < n && !C.bad_read) C.bad_read = 1;
    C.left -= (uint32_t)got;
    if (C.tick && ++C.ticks % 2 == 0) C.tick ();
    return got;
}
/* sharpening: a 120 x 120 cover reduced from a large picture looked soft on the board, so a reduced cover gets a mild
   unsharp mask: out = c + (c - mean of its 4 neighbours) / 2, i.e. 1.5 c - (n + s + e + w) / 8, edges repeated, clamped to 0..255.
   Rows go out one row late (the row below is needed): sh[] keeps the last three reduced rows. An enlarged (small) cover is not
   sharpened. */
static uint8_t sh[3][COVER_N][3];
static int sh_on;
static void emit_row (unsigned o)               /* row o, from the reduced rows o - 1, o, o + 1 held in sh (edges repeated) */
{
    uint16_t px[COVER_N];
    const uint8_t (*u)[3] = sh[(o ? o - 1 : 0) % 3], (*c)[3] = sh[o % 3], (*d)[3] = sh[(o + 1 < COVER_N ? o + 1 : o) % 3];
    for (unsigned x = 0; x < COVER_N; x++) {
        unsigned xl = x ? x - 1 : 0, xr = x + 1 < COVER_N ? x + 1 : x; int v[3];
        for (int k = 0; k < 3; k++) {
            int cc = c[x][k];
            v[k] = cc;
            if (sh_on) {
                int t = 12 * cc - (u[x][k] + d[x][k] + c[xl][k] + c[xr][k]);    /* 8 x (1.5 c - sum / 8) */
                v[k] = (t + 4) >> 3; if (v[k] < 0) v[k] = 0; if (v[k] > 255) v[k] = 255;
            }
        }
        px[x] = (uint16_t)(((v[0] >> 3) << 11) | ((v[1] >> 2) << 5) | (v[2] >> 3));
    }
    C.row ((int)o, px, C.ctx);
}
/* output rows below src_row (exclusive) are complete: reduce them, hand them out (one row late) */
static void flush_rows (unsigned src_row)
{
    while (C.next_out < COVER_N) {
        /* the last source row of output row next_out: the highest source row whose hi == next_out */
        unsigned o = C.next_out;
        if (C.y0 + C.last[o] >= src_row) return;
        uint16_t (*a)[3] = C.acc[o % ACC];
        unsigned rc = C.cnt[o];
        for (unsigned x = 0; x < COVER_N; x++) {
            unsigned d = rc * C.cnt[x]; if (!d) d = 1;
            for (int k = 0; k < 3; k++) { sh[o % 3][x][k] = (uint8_t)((a[x][k] + d / 2) / d); a[x][k] = 0; }
        }
        if (o) emit_row (o - 1);
        if (o == COVER_N - 1) emit_row (o);
        C.next_out++;
    }
}
static int out_cb (JDEC *jd, void *bitmap, JRECT *r)
{
    (void)jd;
    const uint8_t *p = (const uint8_t *)bitmap;
    unsigned w = (unsigned)(r->right - r->left + 1);
    if ((int)r->top != C.cur_top) { C.cur_top = r->top; flush_rows (r->top); if (C.tick) C.tick (); }
    for (unsigned yy = r->top; yy <= r->bottom; yy++) {
        if (yy < C.y0 || yy >= C.y0 + C.sq) { p += 3 * w; continue; }
        unsigned sy = yy - C.y0;
        for (unsigned xx = r->left; xx <= r->right; xx++, p += 3) {
            if (xx < C.x0 || xx >= C.x0 + C.sq) continue;
            unsigned sx = xx - C.x0;
            for (unsigned oy = C.lo[sy]; oy <= C.hi[sy]; oy++) {
                if (oy < C.next_out || oy >= C.next_out + ACC) continue;   /* (cannot happen with ACC rows) */
                uint16_t (*a)[3] = C.acc[oy % ACC];
                for (unsigned ox = C.lo[sx]; ox <= C.hi[sx]; ox++) { a[ox][0] += p[0]; a[ox][1] += p[1]; a[ox][2] += p[2]; }
            }
        }
    }
    return 1;
}
uint32_t cover_read_ms (void) { return C.read_ms; }
int cover_decode (const char *path, uint32_t off, uint32_t len, cover_row_fn row, void *ctx, cover_tick_fn tick)
{
    static ALIGN4_PRE uint8_t work[4096] ALIGN4_POST;
    JDEC jd; int rc = COVER_OK;
    memset (C.acc, 0, sizeof C.acc);
    C.row = row; C.ctx = ctx; C.tick = tick; C.bad_read = 0; C.next_out = 0; C.cur_top = -1; C.ticks = 0;
    if (f_open (&C.f, path, FA_READ) != FR_OK) return COVER_E_READ;
    if (f_lseek (&C.f, off) != FR_OK) { f_close (&C.f); return COVER_E_READ; }
    C.left = len; C.fleft = len; C.rb_at = C.rb_n = 0; C.read_ms = 0;
    if (jd_prepare (&jd, in_cb, work, sizeof work, NULL) != JDR_OK) { f_close (&C.f); return C.bad_read ? COVER_E_READ : COVER_E_FORMAT; }
    unsigned w = jd.width, h = jd.height, side = w < h ? w : h, s = 0;
    while (s < 3 && (side >> (s + 1)) >= 2 * COVER_N) s++;
    /* the scaled picture's size: TJpgDec rounds each MCU's scaled size down, so the picture it delivers is w >> s by h >> s (rounding
       up would leave the last column and row without pixels when a side is not a multiple of 2^s: dark edges) */
    unsigned ws = w >> s, hs = h >> s;
    C.sq = ws < hs ? ws : hs;
    if (C.sq == 0 || C.sq > SRC_MAX) { f_close (&C.f); return COVER_E_SIZE; }
    C.x0 = (ws - C.sq) / 2; C.y0 = (hs - C.sq) / 2;
    /* each output pixel o covers source [o * sq / N, (o + 1) * sq / N) (at least one pixel); per source pixel, its outputs */
    for (unsigned i = 0; i < C.sq; i++) { C.lo[i] = 0xFFFF; C.hi[i] = 0; }
    for (unsigned o = 0; o < COVER_N; o++) {
        unsigned a = o * C.sq / COVER_N, b = (o + 1) * C.sq / COVER_N;
        if (b <= a) b = a + 1;
        if (b > C.sq) b = C.sq;
        C.cnt[o] = (uint8_t)((b - a) > 255 ? 255 : (b - a)); C.last[o] = (uint16_t)(b - 1);
        for (unsigned i = a; i < b; i++) { if (o < C.lo[i]) C.lo[i] = (uint16_t)o; if (o > C.hi[i]) C.hi[i] = (uint16_t)o; }
    }
    sh_on = C.sq > COVER_N;                       /* sharpen reduced covers only */
    /* every output row an MCU row reaches must fit in the ACC rows summed at once (an enlarged small cover reaches more than one
       output row per source row; with too few ACC rows, rows were left black: a 60 x 60 cover at COVER_N 240) */
    unsigned mcu_rows = ((unsigned)jd.msy * 8u) >> s;
    if (!mcu_rows) mcu_rows = 1;
    if (ACC < COVER_N && (mcu_rows * COVER_N + C.sq - 1) / C.sq + 2 > ACC) { f_close (&C.f); return COVER_E_SIZE; }
    for (unsigned i = 0; i < C.sq; i++) if (C.lo[i] == 0xFFFF) { C.lo[i] = 1; C.hi[i] = 0; }   /* (feeds no output) */
    JRESULT jr = jd_decomp (&jd, out_cb, (uint8_t)s);
    if (jr != JDR_OK) rc = C.bad_read ? COVER_E_READ : COVER_E_FORMAT;
    else flush_rows (0xFFFFFFFFu);
    f_close (&C.f);
    return rc;
}
