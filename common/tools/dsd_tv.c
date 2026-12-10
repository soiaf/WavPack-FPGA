// SPDX-License-Identifier: BSD-3-Clause
/* dsd_tv.c -- test vectors for the DSD block decoder RTL (common/rtl/dsd/dsd_core.v), from .wv files.
 *   cc -O2 -o dsd_tv dsd_tv.c dsd_ref.c dsd_hw.c -lm
 *   dsd_tv OUT_PREFIX [--blocks N] [--fuzz K] [--seed S] FILE.wv ...
 * Takes up to N blocks from each file (spread over the file, always including the first and last), plus K damaged variants of
 * randomly chosen taken blocks per file. Writes
 *   OUT_PREFIX.in : per block  'B', frames u32, mono u8, header CRC u32, payload length u32, payload bytes;  then 'E'
 *   OUT_PREFIX.exp: per block  result u8, mode u8, mult u8, CRC u32, frames*2 output bytes, model clocks u32
 * (little-endian). The expected values come from dsd_ref.c; dsd_hw.c must agree (checked here) and gives the model clock count.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dsd_ref.h"
#include "dsd_hw.h"

static uint32_t g32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static void p32(FILE *f, uint32_t v) { fputc(v & 255, f); fputc((v >> 8) & 255, f); fputc((v >> 16) & 255, f); fputc(v >> 24, f); }
static uint64_t rs = 88172645463325252ull;
static uint32_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)(rs >> 11); }
static uint8_t o1[2 * 1048576], o2[2 * 1048576];
static FILE *fi, *fe;
static int nvec, nbad, ncode[3];

static void emit(const uint8_t *blob, int len, uint32_t bs, uint32_t flags, uint32_t crc) {
    int m1, m2, l1, l2, r1, r2; uint32_t c1, c2; dsd_hw_stats_t st;
    int mono = (flags & (4u | 0x40000000u)) ? 1 : 0;
    r1 = dsd_decode_block(blob, len, bs, flags, crc, o1, &m1, &l1, &c1);
    r2 = dsd_hw_decode_block(blob, len, bs, flags, crc, o2, &m2, &l2, &c2, &st);
    if (r1 != r2 || m1 != m2 || l1 != l2 || c1 != c2 || memcmp(o1, o2, (size_t)bs * 2)) { nbad++; return; }
    fputc('B', fi); p32(fi, bs); fputc(mono, fi); p32(fi, crc); p32(fi, (uint32_t)len); fwrite(blob, 1, (size_t)len, fi);
    fputc(r1, fe); fputc(m1 & 255, fe); fputc(l1 & 255, fe); p32(fe, c1); fwrite(o1, 1, (size_t)bs * 2, fe);
    p32(fe, (uint32_t)(st.clk_setup + st.clk_decode));
    nvec++; ncode[r1]++;
}

typedef struct { const uint8_t *blob; int blen; uint32_t bs, flags, crc; } blk_t;

int main(int argc, char **argv) {
    int i, nblk = 8, nfz = 4; char fn[512]; const char *pre = NULL;
    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--blocks") && i + 1 < argc) nblk = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--fuzz") && i + 1 < argc) nfz = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--seed") && i + 1 < argc) rs ^= (uint64_t)atoll(argv[++i]) * 0x9E3779B97F4A7C15ull;
        else if (!pre) {
            pre = argv[i];
            snprintf(fn, sizeof fn, "%s.in", pre); fi = fopen(fn, "wb");
            snprintf(fn, sizeof fn, "%s.exp", pre); fe = fopen(fn, "wb");
            if (!fi || !fe) { fprintf(stderr, "cannot write %s.*\n", pre); return 1; }
        } else {
            FILE *f = fopen(argv[i], "rb"); uint8_t *d; long n, pos = 0; int nb = 0, cap = 0, k, ntake;
            blk_t *bl = NULL; int *taken;
            if (!f) { fprintf(stderr, "cannot open %s\n", argv[i]); return 1; }
            fseek(f, 0, SEEK_END); n = ftell(f); rewind(f); d = malloc((size_t)n);
            if (fread(d, 1, (size_t)n, f) != (size_t)n) return 1;
            fclose(f);
            while (pos + 32 <= n) {
                uint32_t ck, bs, flags, crc; long end, q; const uint8_t *blob = NULL; int blen = 0;
                if (memcmp(d + pos, "wvpk", 4)) { pos++; continue; }
                ck = g32(d + pos + 4); bs = g32(d + pos + 20); flags = g32(d + pos + 24); crc = g32(d + pos + 28);
                end = pos + 8 + ck; if (end > n) end = n;
                for (q = pos + 32; q + 2 <= end;) {
                    int id = d[q]; long len;
                    if (id & 0x80) { if (q + 4 > end) break; len = (d[q + 1] | (d[q + 2] << 8) | (d[q + 3] << 16)) * 2L; q += 4; }
                    else { len = d[q + 1] * 2L; q += 2; }
                    if (q + len > end) len = end - q;
                    if ((id & 0x3f) == 0x0e) { blob = d + q; blen = (int)(len - ((id & 0x40) ? 1 : 0)); }
                    q += len;
                }
                if (bs && bs <= 1048576 && (flags & 0x80000000u) && blob && blen > 0) {
                    if (nb == cap) { cap = cap ? 2 * cap : 256; bl = realloc(bl, sizeof *bl * (size_t)cap); }
                    bl[nb].blob = blob; bl[nb].blen = blen; bl[nb].bs = bs; bl[nb].flags = flags; bl[nb].crc = crc; nb++;
                }
                pos = end > pos ? end : pos + 1;
            }
            ntake = nb < nblk ? nb : nblk;
            taken = malloc(sizeof(int) * (size_t)(ntake > 0 ? ntake : 1));
            for (k = 0; k < ntake; k++) {
                int b = ntake == 1 ? 0 : (int)((long)k * (nb - 1) / (ntake - 1));
                taken[k] = b;
                emit(bl[b].blob, bl[b].blen, bl[b].bs, bl[b].flags, bl[b].crc);
            }
            for (k = 0; k < nfz && ntake; k++) {
                blk_t *b = &bl[taken[rnd() % (uint32_t)ntake]];
                uint8_t *cp = malloc((size_t)b->blen + 8); int len = b->blen, kind = (int)(rnd() % 7), j;
                uint32_t bs = b->bs, crc = b->crc;
                memcpy(cp, b->blob, (size_t)b->blen);
                switch (kind) {
                case 0: for (j = (int)(rnd() % 4) + 1; j--;) cp[rnd() % (uint32_t)len] ^= (uint8_t)(1u << (rnd() % 8)); break;
                case 1: cp[len - 1 - (int)(rnd() % (uint32_t)(len < 16 ? len : 16))] ^= (uint8_t)(1u << (rnd() % 8)); break;
                case 2: len = len - 1 - (int)(rnd() % (uint32_t)(len / 2 + 1)); if (len < 0) len = 0; break;   /* truncated */
                case 3: { int o = 2 + (int)(rnd() % 300); if (o < len) cp[o] = (uint8_t)rnd(); } break;          /* tables */
                case 4: if (len > 1) cp[1] = (uint8_t)(rnd() % 5); break;                                        /* mode */
                case 5: crc ^= 1u << (rnd() % 32); break;                                                         /* CRC only */
                default: bs = bs + (rnd() % 64) - 32; if (!bs) bs = 1; break;                                     /* length */
                }
                if (bs > 1048576) bs = 1048576;
                emit(cp, len, bs, b->flags, crc);
                free(cp);
            }
            free(taken); free(bl); free(d);
        }
    }
    if (!pre) { fprintf(stderr, "usage: dsd_tv OUT_PREFIX [--blocks N] [--fuzz K] [--seed S] FILE.wv ...\n"); return 2; }
    fputc('E', fi); fclose(fi); fclose(fe);
    printf("%d vectors (%d ok, %d CRC mismatch, %d undecodable)%s\n", nvec, ncode[0], ncode[1], ncode[2],
           nbad ? "  -- MODEL DISAGREES WITH REFERENCE on some, skipped" : "");
    return nbad ? 1 : 0;
}
