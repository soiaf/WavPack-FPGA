// SPDX-License-Identifier: BSD-3-Clause
/* dsd_hwcheck.c -- checks the hardware model (dsd_hw.c) against the reference (dsd_ref.c) and reports the clock budget.
 *   cc -O2 -o dsd_hwcheck dsd_hwcheck.c dsd_hw.c dsd_ref.c -lm
 *   dsd_hwcheck --selftest                      reciprocal division (every divisor) and probability-table build (every rate)
 *   dsd_hwcheck [--fuzz N] [--seed S] [--clock MHZ] [--link KB_PER_S] FILE.wv ...
 *       every DSD block of each file is decoded by both; output bytes, return code, mode and CRC must agree.
 *       --fuzz N: additionally N damaged copies of random blocks (bytes changed, truncated, header bytes altered).
 *       Prints clocks per output byte (setup included) per mode, the worst block, and the budget at the given clock(s).
 *       Also per file: duration, average data rate against the link (--link, default 1130 kB/s = 12 Mbaud payload) and the
 *       prefill needed so that no block arrives after it is due to play.
 * Exit code 0 = all identical.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dsd_ref.h"
#include "dsd_hw.h"

static uint32_t g32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static uint64_t rng_s = 88172645463325252ull;
static uint32_t rnd(void) { rng_s ^= rng_s << 13; rng_s ^= rng_s >> 7; rng_s ^= rng_s << 17; return (uint32_t)(rng_s >> 11); }

/* ------------------------------------------------------------------ self test */
static void wp_init_ptable(int32_t *table, int rate_i, int rate_s) {      /* WavPack 5.8.1 unpack_dsd.c, verbatim logic */
    int value = 0x808000, rate = rate_i << 8, c, i;
    for (c = (rate + 128) >> 8; c--;) value += (0x00010000 - value) >> 8;
    for (i = 0; i < 256 / 2; ++i) {
        table[i] = value;
        table[256 - 1 - i] = 0x100ffff - value;
        if (value > 0x010000) {
            rate += (rate * rate_s + 128) >> 8;
            for (c = (rate + 64) >> 7; c--;) value += (0x00010000 - value) >> 8;
        }
    }
}

/* hw_ptable is static in dsd_hw.c: exercise it through a minimal high-mode block (rate_i, 20, zero filters, 4 code bytes) */
static int selftest(void) {
    uint32_t d, fails = 0, rp; int L, ri; uint64_t tests = 0, maxiter = 0;
    for (d = 1; d < 65536; d++) {
        dsd_hw_recip(d, &rp, &L);
        for (int j = 0; j < 64; j++) {
            uint32_t n;
            switch (j) {
            case 0: n = 0; break; case 1: n = 0xffffffffu; break; case 2: n = d; break; case 3: n = d - 1; break;
            case 4: n = 0xffffffffu - (0xffffffffu % d); break; case 5: n = 0xffffffffu - (0xffffffffu % d) - 1; break;
            default: { uint64_t q = rnd() | ((uint64_t)rnd() << 21); q %= (uint64_t)(0xffffffffu / d) + 1; n = (uint32_t)(q * d) + ((j & 1) ? 0 : d - 1); if (j > 40) n = rnd() ^ (rnd() << 16); }
            }
            tests++;
            if (dsd_hw_div(n, rp, L) != n / d) { if (fails++ < 10) printf("  div FAIL n=%u d=%u got %u\n", n, d, dsd_hw_div(n, rp, L)); }
        }
    }
    printf("reciprocal division: %llu tests over every divisor 1..65535, %u failures\n", (unsigned long long)tests, fails);
    /* probability table: decode one-frame stereo high-mode blocks with every rate_i, compare with the reference decoder; the
       table itself is compared indirectly, so additionally build WavPack's table here and decode a long random block. */
    for (ri = 0; ri < 256; ri++) {
        uint8_t blob[2 + 2 + 14 + 4 + 4096], o1[2 * 2048], o2[2 * 2048];
        int m1, m2, l1, l2, r1, r2; uint32_t c1, c2; dsd_hw_stats_t st; int32_t tab[256];
        int i;
        blob[0] = 2; blob[1] = 3; blob[2] = (uint8_t)ri; blob[3] = 20;
        for (i = 4; i < (int)sizeof blob; i++) blob[i] = (uint8_t)rnd();
        wp_init_ptable(tab, ri, 20);
        { uint32_t ht[256]; dsd_hw_stats_t s2; memset(&s2, 0, sizeof s2); dsd_hw_ptable(ht, ri, &s2);
          for (i = 0; i < 256; i++) if ((uint32_t)tab[i] != ht[i]) { fails++; printf("  ptable rate %d entry %d differs\n", ri, i); break; } }
        r1 = dsd_decode_block(blob, (int)sizeof blob, 2048, 0, 0, o1, &m1, &l1, &c1);
        r2 = dsd_hw_decode_block(blob, (int)sizeof blob, 2048, 0, 0, o2, &m2, &l2, &c2, &st);
        if (st.ptab_iter > maxiter) maxiter = st.ptab_iter;
        if (r1 != r2 || c1 != c2 || memcmp(o1, o2, sizeof o1)) { fails++; printf("  ptable rate %d: MISMATCH\n", ri); }
    }
    printf("high-mode table build: rates 0..255 checked by decoding, longest build %llu iterations (+128 writes)\n",
           (unsigned long long)maxiter);
    {   /* register widths under hostile input: random high-mode payloads with extreme filter / factor start values */
        static uint8_t blob[2 + 2 + 14 + 4 + 65536], a[2 * 32768], b[2 * 32768];
        int32_t mv = 0, m6 = 0, mf = 0, m15 = 0; uint32_t wr = 0; int t, i;
        for (t = 0; t < 3000; t++) {
            int m1, m2, l1, l2, r1, r2; uint32_t c1, c2; dsd_hw_stats_t st;
            blob[0] = 3; blob[1] = 3; blob[2] = (uint8_t)rnd(); blob[3] = 20;
            for (i = 4; i < (int)sizeof blob; i++) blob[i] = (uint8_t)((t & 1) ? rnd() : ((rnd() & 7) ? 0xff : rnd()));
            for (i = 0; i < 2; i++) {                       /* factor bytes: alternate between +32767 / -32768 / random */
                int fv = (t % 3 == 0) ? 32767 : (t % 3 == 1) ? -32768 : (int)(rnd() & 0xffff);
                blob[4 + 7 * i + 5] = (uint8_t)fv; blob[4 + 7 * i + 6] = (uint8_t)(fv >> 8);
                if (t & 2) { int k; for (k = 0; k < 5; k++) blob[4 + 7 * i + k] = 0xff; }
            }
            r1 = dsd_decode_block(blob, (int)sizeof blob, 32768, (t & 4) ? 4 : 0, 0, a, &m1, &l1, &c1);
            r2 = dsd_hw_decode_block(blob, (int)sizeof blob, 32768, (t & 4) ? 4 : 0, 0, b, &m2, &l2, &c2, &st);
            if (r1 != r2 || c1 != c2 || memcmp(a, b, sizeof a)) { fails++; printf("  hostile high block %d: MISMATCH\n", t); }
            if (st.max_abs_value > mv) mv = st.max_abs_value;
            if (st.max_abs_f6 > m6) m6 = st.max_abs_f6;
            if (st.max_abs_factor > mf) mf = st.max_abs_factor;
            if (st.max_abs_f15 > m15) m15 = st.max_abs_f15;
            wr += st.wraps;
        }
        printf("hostile high-mode blocks: 3000 x 32768 frames, |value| <= %d, |filter6| <= %d, |factor| <= %d, |filter1/5| <= %d, "
               "product wraps %u\n", mv, m6, mf, m15, wr);
    }
    return fails ? 1 : 0;
}

/* ------------------------------------------------------------------ per-file check */
typedef struct { uint64_t clk, bytes, blocks; double worst; } acc_t;
static acc_t acc[4];
static double worst_all; static char worst_name[300];
static uint32_t mism, nblocks, nfuzz, fuzz_diff_rc[3];
static int32_t mx_value, mx_f6, mx_factor, mx_f15; static uint32_t mx_tot, mx_bins, mx_renorm, tot_wraps, tot_reloads;
static uint8_t o1[2 * 1048576], o2[2 * 1048576];
static double g_link = 1130e3;     /* link payload rate, bytes/s (12 Mbaud) */

static int cmp_block(const uint8_t *blob, int blen, uint32_t bs, uint32_t flags, uint32_t crc, const char *what, int fuzz) {
    int m1, m2, l1, l2, r1, r2; uint32_t c1, c2; dsd_hw_stats_t st;
    r1 = dsd_decode_block(blob, blen, bs, flags, crc, o1, &m1, &l1, &c1);
    r2 = dsd_hw_decode_block(blob, blen, bs, flags, crc, o2, &m2, &l2, &c2, &st);
    if (r1 != r2 || m1 != m2 || l1 != l2 || c1 != c2 || memcmp(o1, o2, (size_t)bs * 2)) {
        if (mism++ < 20) printf("  MISMATCH %s: ref rc %d mode %d crc %08X, hw rc %d mode %d crc %08X%s\n", what, r1, m1, c1, r2, m2, c2,
                                memcmp(o1, o2, (size_t)bs * 2) ? ", data differs" : "");
        return 1;
    }
    if (fuzz) { if (r1 >= 0 && r1 < 3) fuzz_diff_rc[r1]++; return 0; }
    if (st.wraps) tot_wraps += st.wraps;
    if (r1 == 0 && m1 >= 0 && m1 < 4) {
        double cpb = (double)(st.clk_setup + st.clk_decode) / st.out_bytes;
        acc[m1].clk += st.clk_setup + st.clk_decode; acc[m1].bytes += st.out_bytes; acc[m1].blocks++;
        if (cpb > acc[m1].worst) acc[m1].worst = cpb;
        if (cpb > worst_all) { worst_all = cpb; snprintf(worst_name, sizeof worst_name, "%s (mode %d)", what, m1); }
        if (st.max_abs_value > mx_value) mx_value = st.max_abs_value;
        if (st.max_abs_f6 > mx_f6) mx_f6 = st.max_abs_f6;
        if (st.max_abs_factor > mx_factor) mx_factor = st.max_abs_factor;
        if (st.max_abs_f15 > mx_f15) mx_f15 = st.max_abs_f15;
        if (st.max_tot > mx_tot) mx_tot = st.max_tot;
        if (st.bins > mx_bins) mx_bins = st.bins;
        if (st.renorm_max > mx_renorm) mx_renorm = st.renorm_max;
        tot_reloads += st.reloads;
    }
    return 0;
}

typedef struct { const uint8_t *blob; int blen; uint32_t bs, flags, crc; } blk_t;

static int check_file(const char *in, int nfz, double *fs8_out) {
    FILE *f = fopen(in, "rb"); uint8_t *d; long n, pos = 0; int nb = 0, cap = 0, i, bad = 0;
    blk_t *bl = NULL;
    double a_clk[4] = {0}, a_bytes[4] = {0};
    double t_play = 0, sent = 0, prefill = 0;          /* link model: block i must be fully received before it plays */
    if (!f) { printf("%s: cannot open\n", in); return 1; }
    fseek(f, 0, SEEK_END); n = ftell(f); rewind(f); d = malloc((size_t)n);
    if (fread(d, 1, (size_t)n, f) != (size_t)n) { fclose(f); return 1; } fclose(f);
    for (i = 0; i < 4; i++) { a_clk[i] = (double)acc[i].clk; a_bytes[i] = (double)acc[i].bytes; }
    *fs8_out = 0;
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
            char what[300];
            if (!nb) *fs8_out = 88200.0 * (1u << (blob[0] & 7));
            snprintf(what, sizeof what, "%s block %d", in, nb);
            if (nb == cap) { cap = cap ? 2 * cap : 256; bl = realloc(bl, sizeof *bl * (size_t)cap); }
            bl[nb].blob = blob; bl[nb].blen = blen; bl[nb].bs = bs; bl[nb].flags = flags; bl[nb].crc = crc;
            bad |= cmp_block(blob, blen, bs, flags, crc, what, 0);
            sent += blen + 24;                          /* payload + 24-byte BLOCK descriptor */
            if (sent - g_link * t_play > prefill) prefill = sent - g_link * t_play;
            if (*fs8_out > 0) t_play += bs / *fs8_out;
            nb++; nblocks++;
        }
        pos = end > pos ? end : pos + 1;
    }
    for (i = 0; i < nfz && nb; i++) {
        blk_t *b = &bl[rnd() % (uint32_t)nb];
        uint8_t *cp = malloc((size_t)b->blen + 8); int len = b->blen, kind = (int)(rnd() % 6), j;
        uint32_t bs = b->bs, crc = b->crc;
        char what[300];
        memcpy(cp, b->blob, (size_t)b->blen);
        switch (kind) {
        case 0: for (j = (int)(rnd() % 8) + 1; j--;) cp[rnd() % (uint32_t)len] ^= (uint8_t)(1u << (rnd() % 8)); break;   /* bit flips */
        case 1: for (j = (int)(rnd() % 4) + 1; j--;) cp[rnd() % (uint32_t)len] = (uint8_t)rnd(); break;              /* byte changes */
        case 2: len = (int)(rnd() % (uint32_t)len); break;                                                           /* truncation */
        case 3: cp[2 + rnd() % 8 < (uint32_t)len ? 2 + rnd() % 8 : 0] = (uint8_t)rnd(); break;                       /* table header */
        case 4: if (len > 1) cp[1] = (uint8_t)(rnd() % 5); break;                                                     /* mode byte */
        default: bs = bs + (rnd() % 64) - 32; if (!bs) bs = 1; crc ^= rnd() & 1; break;                               /* wrong length */
        }
        if (bs > 1048576) bs = 1048576;
        snprintf(what, sizeof what, "%s fuzz %d (kind %d)", in, i, kind);
        bad |= cmp_block(cp, len, bs, b->flags, crc, what, 1);
        nfuzz++;
        free(cp);
    }
    printf("%-40s %5d blocks", in, nb);
    for (i = 0; i < 4; i++) if (acc[i].bytes > a_bytes[i])
        printf("  %s %.2f clk/B", i == 0 ? "raw" : i == 1 ? "fast" : "high", (acc[i].clk - a_clk[i]) / (acc[i].bytes - a_bytes[i]));
    printf("  DSD%.0f%s\n", *fs8_out * 8 / 44100, bad ? "  MISMATCH" : "");
    if (nb && t_play > 0)
        printf("      %.1f s, %.0f kB/s average = %.0f %% of the link (%.0f kB/s); %s",
               t_play, sent / t_play / 1e3, 100.0 * sent / t_play / g_link, g_link / 1e3,
               prefill > 64e3 ? "" : "no prefill needed\n");
    if (nb && t_play > 0 && prefill > 64e3)
        printf("prefill to play without a stall: %.1f MB (%.1f s wait)%s\n", prefill / 1e6, prefill / g_link,
               prefill > 32e6 ? " -- more than the 32 MB SDRAM" : "");
    free(bl); free(d);
    return bad;
}

int main(int argc, char **argv) {
    int i, nfz = 0, bad = 0, nf = 0; double clk[2] = {37.5e6, 75e6}, fs8, fs8max = 0;
    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--selftest")) return selftest();
        else if (!strcmp(argv[i], "--fuzz") && i + 1 < argc) nfz = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--seed") && i + 1 < argc) rng_s ^= (uint64_t)atoll(argv[++i]) * 0x9E3779B97F4A7C15ull;
        else if (!strcmp(argv[i], "--clock") && i + 1 < argc) clk[0] = atof(argv[++i]) * 1e6;
        else if (!strcmp(argv[i], "--link") && i + 1 < argc) g_link = atof(argv[++i]) * 1e3;
        else { bad |= check_file(argv[i], nfz, &fs8); nf++; if (fs8 > fs8max) fs8max = fs8; }
    }
    if (!nf) { fprintf(stderr, "usage: dsd_hwcheck --selftest | [--fuzz N] [--seed S] [--clock MHZ] FILE.wv ...\n"); return 2; }
    printf("\n%u blocks compared, %u damaged variants compared (ref outcome: %u ok, %u CRC mismatch, %u undecodable), %u mismatches\n",
           nblocks, nfuzz, fuzz_diff_rc[0], fuzz_diff_rc[1], fuzz_diff_rc[2], mism);
    for (i = 0; i < 4; i++) if (acc[i].bytes)
        printf("  %-4s: %6.2f clocks per output byte on average, worst block %6.2f  (%llu blocks)\n", i == 0 ? "raw" : i == 1 ? "fast" : "high",
               (double)acc[i].clk / acc[i].bytes, acc[i].worst, (unsigned long long)acc[i].blocks);
    if (worst_all > 0) printf("  worst block: %s, %.2f clocks/byte\n", worst_name, worst_all);
    for (i = 0; i < 2; i++) {
        printf("  budget at %.1f MHz: DSD64 %.1f, DSD128 %.1f, DSD256 %.1f clocks per output byte\n", clk[i] / 1e6, clk[i] / (2 * 352800.0),
               clk[i] / (2 * 705600.0), clk[i] / (2 * 1411200.0));
    }
    printf("  widths: |value| <= %d, |filter6| <= %d, |factor| <= %d, |filter1/5| <= %d, product wraps %u; "
           "fast: max bin total %u, max bins %u, max renorm bytes/symbol %u, range restarts %u\n",
           mx_value, mx_f6, mx_factor, mx_f15, tot_wraps, mx_tot, mx_bins, mx_renorm, tot_reloads);
    (void)fs8max;
    return (bad || mism) ? 1 : 0;
}
