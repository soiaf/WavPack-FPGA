// SPDX-License-Identifier: BSD-3-Clause
/* wv_scan.c -- what the FPGA player would face with a set of .wv files. Prepares each file exactly as m5_host does
 * (the same in-memory generator) and reports, per file and for the whole set:
 *   * chunks: the compressed bytes the largest 512-frame chunk needs, against the decoder core's 4096-byte window (and the 99th
 *     percentile); blocks that need smaller chunks (the case a fixed 512-frame rule could not play); whether 1024-frame chunks
 *     would fit (two consecutive 512-frame chunks of a block).
 *   * decoder load: the most decorrelation terms in any block (with the sample rate, what decides the FPGA decoder's work).
 *   * link: the stream's average share of the 12 Mbaud link, and the data that must be buffered before playing so that the
 *     link never falls behind (shown when it is more than the first block; above the FPGA's 4 MB ring = stalls on this link).
 *   * health / support: damaged or missing blocks, formats the player cannot play.
 *   * DSD files, any rate including DSD256: read straight from the file, every block through the bit-exact model
 *     of the FPGA's DSD block decoder (common/c/dsd_hw.c, as dsd_hwcheck): blocks per mode (raw / fast / high), compression, the
 *     main clock the decoder needs (the model's clocks per block x the RTL's measured overhead, 1.06 fast / 1.09 high; the model
 *     identifies each block's mode and checks its CRC), CRC failures, and the link: average rate, buffering at
 *     the given link rate, and the link rate needed with the 4 MB ring, with the whole 32 MB SDRAM, and with no buffering.
 * No board needed. Build (Windows, Developer Command Prompt): see host/build_host.bat. Linux: host/build_host.sh
 *   * correction files: a hybrid NAME.wv with NAME.wvc is prepared lossless, as m5_host plays it with a bitstream that
 *     has capability bit 8: the link figures include the correction bytes, and the correction bitstream's 512-frame chunks are
 *     reported against its own 4096-byte window; blocks without a usable .wvc block (played lossy) are counted. --no-wvc: the .wv alone.
 *   wv_scan [--recursive] [--csv FILE] [--baud 12] [--no-wvc] FILE.wv | FOLDER ...
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#ifdef _WIN32
#include <windows.h>
#endif
#include "m2_proto.h"
#include "wvgen.h"           /* common/c (include path) */
#include "dsd_hw.h"

#define WIN 4096
#define RING_BYTES (4L << 20)

static char **g_list; static int g_n, g_cap;
static void list_add(const char *s) {
    if (g_n == g_cap) { g_cap = g_cap ? 2 * g_cap : 256; g_list = (char **)realloc(g_list, sizeof(char *) * (size_t)g_cap); }
    g_list[g_n] = (char *)malloc(strlen(s) + 1); strcpy(g_list[g_n++], s);
}
static int is_wv(const char *s) { size_t n = strlen(s); return n > 3 && s[n - 3] == '.' && (s[n - 2] | 32) == 'w' && (s[n - 1] | 32) == 'v'; }
static int ci_cmp(const void *a, const void *b) {
    const unsigned char *x = *(const unsigned char * const *)a, *y = *(const unsigned char * const *)b;
    for (;; x++, y++) {
        int cx = *x, cy = *y;
        if (cx >= 'A' && cx <= 'Z') cx += 32;
        if (cy >= 'A' && cy <= 'Z') cy += 32;
        if (cx == '\\') cx = '/';
        if (cy == '\\') cy = '/';
        if (cx != cy || !cx) return cx - cy;
    }
}
#ifdef _WIN32
static int is_dir(const char *p) { DWORD a = GetFileAttributesA(p); return a != INVALID_FILE_ATTRIBUTES && (a & FILE_ATTRIBUTE_DIRECTORY); }
static void scan_dir(const char *dir, int rec) {
    char pat[1024], full[1024]; WIN32_FIND_DATAA fd; HANDLE h;
    snprintf(pat, sizeof pat, "%s\\*", dir);
    h = FindFirstFileA(pat, &fd);
    if (h == INVALID_HANDLE_VALUE) return;
    do {
        if (!strcmp(fd.cFileName, ".") || !strcmp(fd.cFileName, "..")) continue;
        snprintf(full, sizeof full, "%s\\%s", dir, fd.cFileName);
        if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) { if (rec) scan_dir(full, 1); }
        else if (is_wv(fd.cFileName)) list_add(full);
    } while (FindNextFileA(h, &fd));
    FindClose(h);
}
#else
#include <dirent.h>
#include <sys/stat.h>
static int is_dir(const char *p) { struct stat st; return stat(p, &st) == 0 && S_ISDIR(st.st_mode); }
static void scan_dir(const char *dir, int rec) {
    DIR *d = opendir(dir); struct dirent *e; char full[1024];
    if (!d) return;
    while ((e = readdir(d))) {
        if (!strcmp(e->d_name, ".") || !strcmp(e->d_name, "..")) continue;
        snprintf(full, sizeof full, "%s/%s", dir, e->d_name);
        if (is_dir(full)) { if (rec) scan_dir(full, 1); }
        else if (is_wv(e->d_name)) list_add(full);
    }
    closedir(d);
}
#endif
static int cmp_u16(const void *a, const void *b) { return (int)*(const uint16_t *)a - (int)*(const uint16_t *)b; }

typedef struct {
    int ok, is_dsd; long rate, bits; int ch, hybrid, flt, dsdx;
    double secs;
    int c512_max, c512_p99, n_small, chunk_min, c1024_max, pairs_ok;
    int terms_max; double terms_avg;
    int wvc, wvc_used, wvc_lossy, c2_max, c2_p99;   /* correction file: blocks lossless / lossy; correction bytes per 512-frame chunk */
    double link_avg, prefill, first;   /* % of the link; bytes to buffer before playing; the first block's bytes */
    int ngap, bad; char note[160];
    /* DSD (dsd_scan) */
    int d_ok, d_x, d_blocks, d_mode[4], d_crc, d_undec; double d_secs, d_ratio, d_clk_byte[4], d_mhz, d_worst, d_kbps, d_pre,
        d_link_ring, d_link_sd, d_link_none, d_peak;
} res_t;

/* ---------------- DSD: every block through the hardware decoder model ---------------- */
static uint32_t g32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static uint8_t g_dout[2 * 1048576];
/* buffering needed (bytes) when blocks of b[k] bytes play for t[k] seconds each and the link adds L bytes/s */
static double need_at(const double *b, const double *t, long n, double L) {
    double cum = 0, at = 0, need = 0; long k;
    for (k = 0; k < n; k++) { cum += b[k]; if (cum - L * at > need) need = cum - L * at; at += t[k]; }
    return need;
}
/* the slowest link (bytes/s) for which the buffering needed stays within cap bytes */
static double link_for(const double *b, const double *t, long n, double cap) {
    double lo = 1e3, hi = 1e9; int it;
    if (need_at(b, t, n, hi) > cap) return -1;
    if (need_at(b, t, n, lo) <= cap) return 0;          /* the whole file fits in the buffer: any link rate */
    for (it = 0; it < 60; it++) { double mid = sqrt(lo * hi); if (need_at(b, t, n, mid) > cap) lo = mid; else hi = mid; }
    return hi;
}
static int is_dsd_file(const char *path) {
    FILE *f = fopen(path, "rb"); uint8_t h[32]; int r = 0;
    if (!f) return 0;
    if (fread(h, 1, 32, f) == 32 && !memcmp(h, "wvpk", 4)) r = (g32(h + 24) & 0x80000000u) != 0;
    fclose(f); return r;
}
static void dsd_scan(const char *path, double link_bps, res_t *o) {
    FILE *f = fopen(path, "rb"); uint8_t *d; long n, pos = 0, nb = 0, cap = 0; double *bb = NULL, *bt = NULL, fs8 = 0, out_tot[4] = {0}, clk_tot[4] = {0};
    double in_tot = 0, raw_tot = 0, clk_all = 0, out_all = 0, peak = 0;
    if (!f) return;
    fseek(f, 0, SEEK_END); n = ftell(f); rewind(f); d = (uint8_t *)malloc((size_t)n + 1);
    if (fread(d, 1, (size_t)n, f) != (size_t)n) { fclose(f); free(d); return; }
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
            dsd_hw_stats_t st; int mode = -1, ml = 0, rc; uint32_t c2;
            double wire = 8 + 24 + blen + 8.0 * ((blen + 255) / 256);     /* descriptor frame + DATA frames with framing */
            memset(&st, 0, sizeof st);
            rc = dsd_hw_decode_block(blob, blen, bs, flags, crc, g_dout, &mode, &ml, &c2, &st);
            if (!fs8) { fs8 = 88200.0 * (1u << (blob[0] & 7)); o->d_x = (int)(64 << ((blob[0] & 7) - 2)); }
            if (rc == 1) o->d_crc++; else if (rc == 2) o->d_undec++;
            if (mode >= 0 && mode < 4) {
                double c = (double)(st.clk_setup + st.clk_decode), ob = (double)st.out_bytes;
                o->d_mode[mode]++; clk_tot[mode] += c; out_tot[mode] += ob;
                if (ob > 0 && c / ob > o->d_worst) o->d_worst = c / ob;
                clk_all += c; out_all += ob;
            }
            in_tot += blen; raw_tot += (double)bs * ((flags & 4) ? 1 : 2);
            if (nb == cap) { cap = cap ? 2 * cap : 1024; bb = (double *)realloc(bb, sizeof(double) * (size_t)cap); bt = (double *)realloc(bt, sizeof(double) * (size_t)cap); }
            bb[nb] = wire; bt[nb] = fs8 > 0 ? (double)bs / fs8 : 0; nb++;
        }
        pos = end > pos ? end : pos + 1;
    }
    if (nb) {
        long k, j; double t = 0;
        for (k = 0; k < nb; k++) t += bt[k];
        o->d_ok = 1; o->d_blocks = (int)nb; o->d_secs = t; o->d_ratio = raw_tot > 0 ? 100.0 * in_tot / raw_tot : 0;
        for (k = 0; k < 4; k++) o->d_clk_byte[k] = out_tot[k] > 0 ? clk_tot[k] / out_tot[k] : 0;
        /* the clock needed: the model's own clock count per block, times the RTL's measured overhead over the model
           (common/sim/sim_dsd_core.py: fast 1.05, high 1.09; raw exact: 1.5 clocks per output byte stereo, 1.0 mono). Fast mode's cost depends on the material: 14 clocks
           per byte on the DSD128 test files, 24 on DSD256 fast-mode blocks, so fixed per-mode rates (used before) underestimated it. */
        o->d_mhz = t > 0 ? (clk_tot[0] + clk_tot[1] * 1.06 + clk_tot[3] * 1.09) / t / 1e6 : 0;   /* raw: the model's count is the RTL's */
        (void)clk_all;
        { double w = 0; for (k = 0; k < nb; k++) w += bb[k]; o->d_kbps = t > 0 ? w / t / 1e3 : 0; }
        for (k = 0; k < nb; k++) {            /* peak over about one second of audio */
            double w = 0, tt = 0;
            for (j = k; j < nb && tt < 1.0; j++) { w += bb[j]; tt += bt[j]; }
            if (tt >= 0.99 && w / tt > peak) peak = w / tt;
        }
        o->d_peak = peak / 1e3;
        o->d_pre = need_at(bb, bt, nb, link_bps);
        o->d_link_ring = link_for(bb, bt, nb, (double)RING_BYTES);
        o->d_link_sd = link_for(bb, bt, nb, 32.0 * 1048576);
        o->d_link_none = link_for(bb, bt, nb, bb[0] * 1.01);
        (void)out_all;
    }
    free(bb); free(bt); free(d);
}

static void scan_one(const char *path, double link_bps, res_t *o) {
    wvgen_result_t r; long i, nb = 0, nterms_sum = 0, ci = 0; m2_rxp_t rx; m2_frame_t fr;
    double cum = 0, t = 0, need = 0, fsum = 0, scale; long blk_bytes = 0; long blk_frames = 0; int have_blk = 0;
    double *bb = NULL, *bf = NULL; long nbk = 0, bcap = 0, k2;
    memset(o, 0, sizeof *o); memset(&r, 0, sizeof r);
    if (is_dsd_file(path)) dsd_scan(path, link_bps, o);
    if (wvgen_file2(path, 512, 1, 0, &r)) { snprintf(o->note, sizeof o->note, "%s", r.msg); free(r.chunks); return; }
    o->ok = 1; o->is_dsd = r.is_dsd; o->rate = r.rate; o->bits = r.bits; o->ch = r.channels; o->hybrid = r.hybrid; o->flt = r.is_float;
    o->dsdx = r.is_dsd ? (64 << (r.dsd_mult_log2 - 2)) : 0;
    o->secs = r.rate > 0 ? (double)r.frames / (double)r.rate : 0;
    o->n_small = r.nsmall; o->chunk_min = r.chunk_min; o->ngap = r.ngap; o->bad = r.dsd_bad;
    if (r.msg[0]) snprintf(o->note, sizeof o->note, "%s", r.msg);
    /* walk the stream: per block its bytes on the wire (descriptor + data frames, with framing) and duration; decorrelation terms;
       the chunks of each PCM block (to pair 512-frame chunks into 1024-frame ones) */
    memset(&rx, 0, sizeof rx);
    o->pairs_ok = r.chunks != NULL;
    for (i = 0; i <= r.slen; i++) {
        int got = i < r.slen ? m2_rxp_step(&rx, r.stream[i], &fr) == 1 : 0;
        int end = (i == r.slen) || (got && (fr.type == M2_T_BLOCK || (fr.type == M2_T_CONTROL && fr.len >= 1 && fr.pl[0] == 5)));
        if (end && have_blk) {      /* the previous block is complete: its bytes on the wire and its length */
            if (nbk == bcap) { bcap = bcap ? 2 * bcap : 1024; bb = (double *)realloc(bb, sizeof(double) * (size_t)bcap); bf = (double *)realloc(bf, sizeof(double) * (size_t)bcap); }
            bb[nbk] = (double)blk_bytes; bf[nbk] = (double)blk_frames; fsum += (double)blk_frames; nbk++;
            have_blk = 0;
        }
        if (!got) continue;
        if (fr.type == M2_T_BLOCK) {
            const uint8_t *p = fr.pl;
            have_blk = 1; blk_bytes = 8 + fr.len; blk_frames = (long)m2_get32(p + 4);
            if (fr.len >= 120 && !r.is_dsd) {
                int nt = p[88] & 31, cf = p[16] | (p[17] << 8); long nch, k;
                nb++; nterms_sum += nt; if (nt > o->terms_max) o->terms_max = nt;
                nch = cf ? (blk_frames + cf - 1) / cf : 0;
                if (r.chunks) {
                    if (ci + nch > r.nchunk) { o->pairs_ok = 0; }
                    else {
                        if (cf == 512) for (k = 0; k + 1 < nch; k++) {
                            uint16_t a = r.chunks[ci + k], b = r.chunks[ci + k + 1];
                            if (a != 0xFFFF && b != 0xFFFF && a + b > o->c1024_max) o->c1024_max = a + b;
                        }
                        ci += nch;
                    }
                }
            } else if (fr.len == 24 && !r.is_dsd) blk_frames = (long)m2_get32(p + 4);      /* silence: no data, but plays N frames */
        } else if ((fr.type == M2_T_DATA || fr.type == M2_T_DATA2) && have_blk) blk_bytes += 8 + fr.len;
    }
    if (r.chunks && ci != r.nchunk) o->pairs_ok = 0;
    /* buffering needed before playing: block k's bytes must all have arrived when block k starts to play, with P bytes buffered
       first and the link adding link_bps per second: P >= bytes up to block k - link_bps x (start time of block k). Durations are
       the block's share of the file's length (DSD descriptors count DSD bytes, not output frames). */
    scale = fsum > 0 ? o->secs / fsum : 0;
    for (k2 = 0; k2 < nbk; k2++) { cum += bb[k2]; if (cum - link_bps * t > need) need = cum - link_bps * t; t += bf[k2] * scale; }
    o->first = nbk ? bb[0] : 0;
    free(bb); free(bf);
    o->terms_avg = nb ? (double)nterms_sum / (double)nb : 0;
    o->link_avg = o->secs > 0 ? 100.0 * (double)r.slen / (link_bps * o->secs) : 0;
    o->prefill = need;
    if (r.chunks && r.nchunk > 0 && !r.is_dsd) {     /* chunk statistics over the 512-frame chunks */
        uint16_t *v = (uint16_t *)malloc(sizeof(uint16_t) * (size_t)r.nchunk); long n = 0;
        for (i = 0; i < r.nchunk; i++) if (r.chunks[i] != 0xFFFF) v[n++] = r.chunks[i];
        if (n) { qsort(v, (size_t)n, sizeof *v, cmp_u16); o->c512_max = v[n - 1]; o->c512_p99 = v[(n - 1) * 99 / 100]; }
        free(v);
    }
    o->wvc = r.wvc; o->wvc_used = r.wvc_used; o->wvc_lossy = r.wvc_missing + r.wvc_bad;
    if (r.chunks2 && r.nchunk > 0) {                 /* the correction bitstream's chunks (0 = a chunk without correction data) */
        uint16_t *v = (uint16_t *)malloc(sizeof(uint16_t) * (size_t)r.nchunk); long n = 0;
        for (i = 0; i < r.nchunk; i++) if (r.chunks2[i]) v[n++] = r.chunks2[i];
        if (n) { qsort(v, (size_t)n, sizeof *v, cmp_u16); o->c2_max = v[n - 1]; o->c2_p99 = v[(n - 1) * 99 / 100]; }
        free(v);
    }
    free(r.stream); free(r.out); free(r.blk); free(r.chunks); free(r.chunks2);
}

static void print_dsd(const res_t *o, double baud) {
    double L = baud / 10.0;
    printf("    DSD%d, %.1f s, %d blocks of %.1f ms: raw %d, fast %d, high %d | compressed to %.0f%% of raw DSD\n", o->d_x, o->d_secs, o->d_blocks,
           o->d_blocks ? 1000.0 * o->d_secs / o->d_blocks : 0, o->d_mode[0], o->d_mode[1], o->d_mode[3], o->d_ratio);
    printf("    decoder: needs about %.1f MHz of main clock = %.0f%% of 37.5 MHz, %.0f%% of 75 MHz (the hardware model's clocks per block x the\n"
           "      RTL's measured 1.06 fast / 1.09 high)\n", o->d_mhz, 100.0 * o->d_mhz / 37.5, 100.0 * o->d_mhz / 75.0);
    printf("    link: %.0f kB/s average = %.0f%% of %.0f Mbaud", o->d_kbps, 100.0 * o->d_kbps * 1e3 / L, baud / 1e6);
    if (o->d_peak > 0) printf(", busiest second %.0f kB/s", o->d_peak);
    printf(";");
    if (o->d_pre > 1.5 * 65536) printf(" at %.0f Mbaud needs %.1f MB buffered before playing%s\n", baud / 1e6, o->d_pre / 1048576.0,
                                       o->d_pre > 32.0 * 1048576 ? " (MORE THAN THE 32 MB SDRAM)" : o->d_pre > RING_BYTES ? " (more than the 4 MB ring)" : "");
    else printf(" plays at %.0f Mbaud without extra buffering\n", baud / 1e6);
    {
        char a[48], b[48];
        if (o->d_link_ring > 0) snprintf(a, sizeof a, "%.1f Mbaud", o->d_link_ring * 10 / 1e6); else snprintf(a, sizeof a, "any (the whole file fits)");
        if (o->d_link_sd > 0) snprintf(b, sizeof b, "%.1f Mbaud", o->d_link_sd * 10 / 1e6); else snprintf(b, sizeof b, "any (the whole file fits)");
        printf("    link needed (UART rate, 8N1): %s with the 4 MB ring, %s with all 32 MB, %.1f Mbaud with no buffering\n", a, b, o->d_link_none * 10 / 1e6);
    }
    if (o->d_crc || o->d_undec) printf("    note: %d block(s) fail their CRC, %d cannot be decoded\n", o->d_crc, o->d_undec);
}
static void csv_row(FILE *csv, const char *name, const res_t *o, int ok) {
    if (!csv) return;
    if (ok) fprintf(csv, "\"%s\",1,%d,%ld,%ld,%d,%.2f,%d,%d,%.1f,%d,%d,%d,%.2f,%.1f,%.0f,%d,\"%s\"", name, o->is_dsd, o->rate, o->bits, o->ch, o->secs,
                    o->c512_max, o->c512_p99, 100.0 * o->c512_max / WIN, o->n_small, o->pairs_ok ? o->c1024_max : -1, o->terms_max, o->terms_avg,
                    o->link_avg, o->prefill, o->ngap, o->note);
    else fprintf(csv, "\"%s\",0,%d,,,,,,,,,,,,,,,\"%s\"", name, o->d_ok, o->note);
    fprintf(csv, ",%d,%d,%d", ok ? o->wvc_used : 0, ok ? o->wvc_lossy : 0, ok ? o->c2_max : 0);
    if (o->d_ok) fprintf(csv, ",%d,%d,%d,%d,%d,%.1f,%.2f,%.2f,%.1f,%.0f,%.0f,%.0f,%.0f,%.0f,%d,%d\n", o->d_x, o->d_blocks, o->d_mode[0], o->d_mode[1], o->d_mode[3],
                         o->d_ratio, o->d_clk_byte[1], o->d_clk_byte[3], o->d_mhz, o->d_kbps, o->d_peak, o->d_link_ring / 1e3, o->d_link_sd / 1e3,
                         o->d_link_none / 1e3, o->d_crc, o->d_undec);
    else fprintf(csv, ",,,,,,,,,,,,,,,,\n");
}

int main(int argc, char **argv) {
    int i, rec = 0, nfiles; double baud = 12e6; const char *csvp = NULL; FILE *csv = NULL;
    int n_dsd_only = 0, n_ok = 0, n_fail = 0, n_dsd = 0, n_small = 0, n_no1024 = 0, n_link = 0, n_ring = 0, n_unsup = 0, n_damaged = 0;
    int best512 = -1, besti = -1, bestt = -1, bestti = -1; double worst_link = 0; int worst_li = -1; res_t *R;
    int no_wvc = 0, n_wvc = 0, n_wvc_lossy = 0, best2 = -1, best2i = -1;
    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--recursive")) rec = 1;
        else if (!strcmp(argv[i], "--csv") && i + 1 < argc) csvp = argv[++i];
        else if (!strcmp(argv[i], "--baud") && i + 1 < argc) { baud = atof(argv[++i]); if (baud < 100) baud *= 1e6; }
        else if (!strcmp(argv[i], "--no-wvc")) no_wvc = 1;
        else if (argv[i][0] == '-') { fprintf(stderr, "unknown option %s\n", argv[i]); return 2; }
    }
    for (i = 1; i < argc; i++) {
        if (argv[i][0] == '-') { if (!strcmp(argv[i], "--csv") || !strcmp(argv[i], "--baud")) i++; continue; }
        if (is_dir(argv[i])) { int f = g_n; scan_dir(argv[i], rec); qsort(g_list + f, (size_t)(g_n - f), sizeof(char *), ci_cmp); }
        else list_add(argv[i]);
    }
    if (!g_n) { fprintf(stderr, "usage: wv_scan [--recursive] [--csv FILE] [--baud 12] FILE.wv | FOLDER ...\n"); return 2; }
    if (csvp && !(csv = fopen(csvp, "w"))) { fprintf(stderr, "cannot write %s\n", csvp); return 2; }
    if (csv) fprintf(csv, "file,ok,dsd,rate,bits,channels,seconds,chunk512_max_bytes,chunk512_p99_bytes,window_pct,blocks_needing_smaller,chunk1024_max_bytes,"
                          "terms_max,terms_avg,link_avg_pct,prefill_bytes,gaps,note,"
                          "dsd_x,dsd_blocks,dsd_raw,dsd_fast,dsd_high,dsd_pct_of_raw,dsd_model_clk_per_byte_fast,dsd_model_clk_per_byte_high,dsd_mhz_needed,"
                          "wvc_blocks_lossless,wvc_blocks_lossy,wvc_chunk512_max_bytes,"
                          "dsd_kBps_avg,dsd_kBps_peak,dsd_link_kBps_4MB,dsd_link_kBps_32MB,dsd_link_kBps_nobuffer,dsd_crc_fail,dsd_undecodable\n");
    wvgen_keep_chunks(1); wvgen_set_silence(1); wvgen_set_wvc(!no_wvc);
    nfiles = g_n; R = (res_t *)calloc((size_t)nfiles, sizeof *R);
    printf("wv_scan: %d file(s); link %.0f Mbaud (%.0f kB/s raw); decoder window %d bytes\n\n", nfiles, baud / 1e6, baud / 10 / 1e3, WIN);
    for (i = 0; i < nfiles; i++) {
        res_t *o = &R[i]; char fmt[96], chk[160], lk[96];
        scan_one(g_list[i], baud / 10.0, o);
        if (!o->ok && o->d_ok) {          /* a DSD rate the player cannot play (above DSD256): analysed from the file */
            n_dsd_only++; printf("%s\n", g_list[i]); print_dsd(o, baud);
            printf("    support: DSD%d is not supported by the player yet (link and decoder figures above are for planning)\n", o->d_x);
            csv_row(csv, g_list[i], o, 0); continue;
        }
        if (!o->ok) { n_fail++; printf("%s\n    CANNOT BE PREPARED: %s\n", g_list[i], o->note); csv_row(csv, g_list[i], o, 0); continue; }
        n_ok++;
        if (o->is_dsd) snprintf(fmt, sizeof fmt, "DSD%d %s, %.1f s", o->dsdx, o->ch == 1 ? "mono" : "stereo", o->secs);
        else snprintf(fmt, sizeof fmt, "%ld Hz %ld-bit %d ch%s%s, %.1f s", o->rate, o->bits, o->ch, o->hybrid ? " hybrid" : "", o->flt ? " float" : "", o->secs);
        if (o->is_dsd) { n_dsd++; snprintf(chk, sizeof chk, "chunks: n/a (DSD decoder)"); }
        else {
            snprintf(chk, sizeof chk, "512-frame chunks: max %d B (%.0f%% of the window), 99%% %d B", o->c512_max, 100.0 * o->c512_max / WIN, o->c512_p99);
            if (o->n_small) { size_t l = strlen(chk); snprintf(chk + l, sizeof chk - l, "; %d block(s) NEED SMALLER CHUNKS (down to %d)", o->n_small, o->chunk_min); n_small++; }
            if (o->c512_max > best512) { best512 = o->c512_max; besti = i; }
            if (o->terms_max > bestt || (o->terms_max == bestt && bestti >= 0 && o->rate > R[bestti].rate)) { bestt = o->terms_max; bestti = i; }
            if (o->pairs_ok && o->c1024_max > WIN) n_no1024++;
        }
        snprintf(lk, sizeof lk, "link: %.0f%% average", o->link_avg);
        if (o->prefill > 1.5 * o->first && o->prefill > 65536) {      /* more than the first block (which always has to arrive first) */ size_t l = strlen(lk); snprintf(lk + l, sizeof lk - l, ", needs %.1f MB buffered before playing%s", o->prefill / 1048576.0,
                                                               o->prefill > RING_BYTES ? " (MORE THAN THE 4 MB RING: stalls)" : ""); }
        if (o->link_avg > 100.0) n_link++;
        if (o->prefill > RING_BYTES) n_ring++;
        if (o->link_avg > worst_link) { worst_link = o->link_avg; worst_li = i; }
        printf("%s\n    %s | %s\n", g_list[i], fmt, chk);
        if (!o->is_dsd) printf("    1024-frame chunks: %s | decorrelation terms: max %d, average %.1f | %s\n",
                               !o->pairs_ok ? "n/a" : o->c1024_max > WIN ? "would NOT fit" : "would fit", o->terms_max, o->terms_avg, lk);
        else if (o->d_ok) print_dsd(o, baud);
        else printf("    %s\n", lk);
        if (o->wvc) {
            n_wvc++; if (o->wvc_lossy) n_wvc_lossy++;
            if (o->c2_max > best2) { best2 = o->c2_max; best2i = i; }
            printf("    correction file: %d block(s) lossless%s; correction 512-frame chunks: max %d B (%.0f%% of its window), 99%% %d B\n", o->wvc_used,
                   o->wvc_lossy ? "" : " (every block)", o->c2_max, 100.0 * o->c2_max / WIN, o->c2_p99);
            if (o->wvc_lossy) printf("    correction file: %d block(s) play LOSSY (no matching or a damaged .wvc block)\n", o->wvc_lossy);
        }
        if (o->ngap || o->bad || o->note[0]) { n_damaged++; printf("    note: %s%s%s\n", o->ngap ? "missing blocks (played as silence) " : "", o->bad ? "damaged DSD blocks " : "", o->note); }
        if ((!o->is_dsd && o->rate > 192000) || (o->is_dsd && o->dsdx > 128) || (!o->is_dsd && o->ch > 2)) {
            n_unsup++;
            printf("    support: %s\n", o->ch > 2 ? "multichannel: only the first pair plays" : "above what the player supports (PCM up to 192 kHz, DSD64 / DSD128)");
        }
        csv_row(csv, g_list[i], o, 1);
    }
    printf("\nSummary: %d file(s), %d prepared (%d DSD), %d DSD file(s) analysed but not playable (above DSD256), %d could not be prepared\n",
           nfiles, n_ok, n_dsd, n_dsd_only, n_fail);
    {   /* DSD planning figures */
        double mhz = 0, lk = 0; int im = -1, il = -1, k;
        for (k = 0; k < nfiles; k++) if (R[k].d_ok) {
            if (R[k].d_mhz > mhz) { mhz = R[k].d_mhz; im = k; }
            if (R[k].d_link_ring > lk) { lk = R[k].d_link_ring; il = k; }
        }
        if (im >= 0) printf("  DSD: most decoder clock needed about %.1f MHz, in %s\n", mhz, g_list[im]);
        if (il >= 0) printf("  DSD: fastest link needed with the 4 MB ring %.1f Mbaud, for %s\n", lk * 10 / 1e6, g_list[il]);
    }
    if (besti >= 0) printf("  largest 512-frame chunk: %d bytes = %.0f%% of the 4096-byte window, in %s\n", best512, 100.0 * best512 / WIN, g_list[besti]);
    printf("  files with blocks that need chunks smaller than 512 frames: %d%s\n", n_small, n_small ? "" : "  (a fixed 512-frame chunk size plays every file)");
    printf("  files whose 1024-frame chunks would not fit the window: %d\n", n_no1024);
    if (bestti >= 0) printf("  most decorrelation terms: %d, in %s (%ld Hz)\n", bestt, g_list[bestti], R[bestti].rate);
    if (worst_li >= 0) printf("  highest link use: %.0f%% in %s; files above 100%%: %d; files that cannot stream without stalls: %d\n", worst_link, g_list[worst_li], n_link, n_ring);
    if (n_wvc) printf("  correction files: %d file(s) play lossless (%d with some lossy blocks); largest correction chunk %d bytes = %.0f%% of its window, in %s\n",
                      n_wvc, n_wvc_lossy, best2, 100.0 * best2 / WIN, best2i >= 0 ? g_list[best2i] : "-");
    printf("  damaged / with notes: %d; beyond the player's support: %d\n", n_damaged, n_unsup);
    if (csv) { fclose(csv); printf("  details: %s\n", csvp); }
    return 0;
}
