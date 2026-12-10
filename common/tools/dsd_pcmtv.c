// SPDX-License-Identifier: BSD-3-Clause
/* dsd_pcmtv.c -- test vectors for the DSD -> PCM RTL (common/rtl/dsd/dsd_pcm.v).
 *   cc -O2 -o dsd_pcmtv dsd_pcmtv.c dsd_ref.c -lm
 *   dsd_pcmtv OUT_PREFIX [--frames N] [--synth] FILE.wv ...
 * For each DSD64 / DSD128 file and each output rate it supports (352.8 / 176.4 / 88.2 / 44.1 kHz from DSD64, 705.6 ... 44.1 from
 * DSD128) one stream of N stereo frames (default 6000) of decoded DSD, taken from the middle of the file; --synth adds streams
 * built to hit saturation and odd patterns (long 0x00 / 0xFF runs = full-scale steps, random bytes, the 0x55 idle pattern).
 * The PCM is from dsd_ref.c's dsd_pcm_run, starting from a fresh state as the RTL does after `init`.
 *   OUT_PREFIX.in : per stream 'S', first u8 (bit 2: the 1411.2 kHz stage first, DSD256), count u8, frames u32, frames*2 DSD bytes;  then 'E'
 *   OUT_PREFIX.exp: per stream  words u32, then words x 3 bytes (24-bit little-endian; L, R, L, R ...)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dsd_ref.h"

static uint32_t g32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static void p32(FILE *f, uint32_t v) { fputc(v & 255, f); fputc((v >> 8) & 255, f); fputc((v >> 16) & 255, f); fputc(v >> 24, f); }
static FILE *fi, *fe;
static int nstream;
static uint64_t rs = 0x9E3779B97F4A7C15ull;
static uint32_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)(rs >> 11); }

static void stream(const uint8_t *dsd, int nfr, uint32_t fs8, uint32_t rate) {
    dsd_pcm_t s; int32_t *pcm; int no, i;
    if (dsd_pcm_init(&s, fs8, rate)) return;
    pcm = malloc(sizeof(int32_t) * 2 * (size_t)nfr + 16);
    no = dsd_pcm_run(&s, dsd, nfr, pcm);
    fputc('S', fi); fputc(s.n_hb >> 4, fi); fputc(s.n_hb & 15, fi); p32(fi, (uint32_t)nfr); fwrite(dsd, 1, (size_t)nfr * 2, fi);
    p32(fe, (uint32_t)(2 * no));
    for (i = 0; i < 2 * no; i++) { fputc(pcm[i] & 255, fe); fputc((pcm[i] >> 8) & 255, fe); fputc((pcm[i] >> 16) & 255, fe); }
    free(pcm);
    printf("  stream %d: fs/8 %u -> %u Hz, first stage %d, %d stages, %d frames in, %d out\n", nstream, fs8, rate, s.n_hb >> 4,
           s.n_hb & 15, nfr, no);
    nstream++;
}

static void all_rates(const uint8_t *dsd, int nfr, uint32_t fs8) {
    uint32_t r;
    for (r = fs8; r >= 44100; r >>= 1) stream(dsd, nfr, fs8, r);
}

int main(int argc, char **argv) {
    int i, nfr = 6000, synth = 0; char fn[512]; const char *pre = NULL;
    static uint8_t blk[2 * 1048576];
    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--frames") && i + 1 < argc) nfr = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--synth")) synth = 1;
        else if (!pre) {
            pre = argv[i];
            snprintf(fn, sizeof fn, "%s.in", pre); fi = fopen(fn, "wb");
            snprintf(fn, sizeof fn, "%s.exp", pre); fe = fopen(fn, "wb");
            if (!fi || !fe) { fprintf(stderr, "cannot write %s.*\n", pre); return 1; }
            if (synth) { /* handled after the files */ }
        } else {
            FILE *f = fopen(argv[i], "rb"); uint8_t *d, *buf; long n, pos = 0; int have = 0, nb = 0, ml = -1, skip;
            if (!f) { fprintf(stderr, "cannot open %s\n", argv[i]); return 1; }
            fseek(f, 0, SEEK_END); n = ftell(f); rewind(f); d = malloc((size_t)n);
            if (fread(d, 1, (size_t)n, f) != (size_t)n) return 1;
            fclose(f);
            buf = malloc((size_t)nfr * 2 + 2 * 1048576);
            skip = -1;
            while (pos + 32 <= n && have < nfr) {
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
                    int mode, m2; uint32_t c2;
                    if (skip < 0) {                        /* start in the middle: count the blocks first */
                        long p2 = pos; int nblk = 0;
                        while (p2 + 32 <= n) { if (!memcmp(d + p2, "wvpk", 4)) { nblk++; p2 += 8 + g32(d + p2 + 4); } else p2++; }
                        skip = nblk / 2;
                    }
                    if (nb++ >= skip) {
                        dsd_decode_block(blob, blen, bs, flags, crc, blk, &mode, &m2, &c2);
                        if (ml < 0) ml = m2;
                        memcpy(buf + 2 * (size_t)have, blk, (size_t)bs * 2); have += (int)bs;
                    }
                }
                pos = end > pos ? end : pos + 1;
            }
            if (have > nfr) have = nfr;
            if (ml >= 2 && ml <= 4) { printf("%s: DSD%d\n", argv[i], 16 << ml); all_rates(buf, have, 88200u << ml); }
            else printf("%s: skipped (not DSD64 / DSD128 / DSD256)\n", argv[i]);
            free(buf); free(d);
        }
    }
    if (!pre) { fprintf(stderr, "usage: dsd_pcmtv OUT_PREFIX [--frames N] [--synth] FILE.wv ...\n"); return 2; }
    if (synth) {
        int k, m = nfr; uint8_t *b = malloc((size_t)m * 2);
        printf("synthetic: full-scale steps, random bytes, idle pattern\n");
        for (k = 0; k < m; k++) {
            int seg = (k / 700) % 6;
            uint8_t v = seg == 0 ? 0x00 : seg == 1 ? 0xff : seg == 2 ? (uint8_t)rnd() : seg == 3 ? 0x55 : seg == 4 ? 0xff : 0x00;
            b[2 * k] = v; b[2 * k + 1] = seg == 2 ? (uint8_t)rnd() : (uint8_t)~v;
        }
        all_rates(b, m, 1411200);      /* DSD256 */
        all_rates(b, m, 705600);
        all_rates(b, m, 352800);
        free(b);
    }
    fputc('E', fi); fclose(fi); fclose(fe);
    printf("%d streams\n", nstream);
    return 0;
}
