// SPDX-License-Identifier: BSD-3-Clause
/* wvc_check.c -- checks the C model's hybrid lossless decoding (.wv + .wvc) against a reference decode.
 *   cc -O2 -o wvc_check wvc_check.c ../c/unpack_cap.c ../c/wputils_cap.c ../c/bits.c ../c/metadata.c ../c/words.c ../c/float.c
 *         -I../c -DWVC_CHECK_STUBS
 *   wvc_check FILE.wv [--wvc FILE.wvc | --no-wvc] [--chunk N | --chunk rand] [--ref REF.raw --ref-bytes B --ref-chans C]
 *             [--dump OUT]   (OUT: the model's output, int32 little-endian, first two channels)
 *             [--ref-shift S]  compare only the bits above the lowest S (32-bit integer: 8, the FPGA plays the top 24)
 *             [--chunk-stats N]  bytes per N-frame chunk of each bitstream (chunks cut from each block's start, as the FPGA)
 * Decodes through the model in chunks of N frames (default 512; "rand": 1..4096, seeded), as the FPGA calls the core, and
 * reports the blocks decoded lossless / without a .wvc block / with a damaged one, and the block CRC errors (the CRC checked
 * is the .wvc header's, over the lossless values). With --ref (wvunpack --raw output: little-endian, B bytes per sample,
 * C channels) every output sample of the first two channels is compared (integer files up to 24 bits; for 32-bit integer
 * and float files the model gives 24-bit values, so only the CRCs are checked).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "wavpack.h"
uint32_t read_next_header (read_stream infile, WavpackHeader *wphdr);

#ifdef WVC_CHECK_STUBS          /* the capture hooks the checking generator provides */
void cap_call_begin (WavpackStream *wps, uint32_t flags, uint32_t sample_count) { (void) wps; (void) flags; (void) sample_count; }
void cap_call_end (WavpackStream *wps, int32_t *buffer, uint32_t nframes, uint32_t flags, uint32_t crc, int muted, int skipped)
{ (void) wps; (void) buffer; (void) nframes; (void) flags; (void) crc; (void) muted; (void) skipped; }
#endif

static uchar *g_d; static long g_n, g_p;
static int32_t rd (void *buf, int32_t n) { long left = g_n - g_p; if (n > left) n = (int32_t) left; if (n > 0) { memcpy (buf, g_d + g_p, n); g_p += n; } return n > 0 ? n : 0; }

static uchar *slurp (const char *fn, long *len) {
    FILE *f = fopen (fn, "rb"); uchar *d;
    if (!f) return NULL;
    fseek (f, 0, SEEK_END); *len = ftell (f); rewind (f);
    d = (uchar *) malloc (*len + 1);
    if (fread (d, 1, *len, f) != (size_t) *len) { fclose (f); free (d); return NULL; }
    fclose (f); return d;
}

/* --chunk-stats N: decode block by block in chunks of N frames from each block's start (as the FPGA cuts them) and report
   the bytes each chunk takes from the main and the correction bitstream, and the extra per-sample work of hybrid lossless */
static long off_wv (const Bitstream *bs, uint32_t pay) { return bs->file ? (long)(pay - bs->file_bytes) - (long)(bs->end - bs->ptr - 1) : (long)(bs->ptr + 1 - bs->buf); }
static long off_mem (const Bitstream *bs) { return bs_is_open (bs) ? (long)(bs->ptr + 1 - bs->buf) : 0; }
static int chunk_stats (WavpackContext *wpc, int chunk) {
    WavpackStream *wps = &wpc->stream; static int32_t buf[2 * 65536];
    long max_wv = 0, max_wvc = 0, max_sum = 0, nch = 0, over[3] = {0}; double sum_wv = 0, sum_wvc = 0;
    unsigned long long fr = 0, fr_wvc = 0, fr_shape = 0, pair_cross = 0; int t; uint32_t bad = 0;
    int first = 1;
    for (;;) {
        uint32_t rem, pay;
        if (!first) {
            if (read_next_header (wpc->infile, &wps->wphdr) == (uint32_t) -1) break;
            if (!wps->wphdr.block_samples || !(wps->wphdr.flags & INITIAL_BLOCK)) continue;
            if (!unpack_init (wpc)) break;
        }
        first = 0;
        if (!wps->wphdr.block_samples || !(wps->wphdr.flags & INITIAL_BLOCK)) continue;
        pay = wps->wvbits.file ? wps->wvbits.file_bytes : 0;
        for (rem = wps->wphdr.block_samples; rem; ) {
            int n = (int)(rem < (uint32_t) chunk ? rem : (uint32_t) chunk);
            long a0 = off_wv (&wps->wvbits, pay), c0 = off_mem (&wps->wvcbits), dw, dc;
            if (n > 65536) n = 65536;
            unpack_samples (wpc, buf, n);
            dw = off_wv (&wps->wvbits, pay) - a0; dc = off_mem (&wps->wvcbits) - c0;
            if (dw > max_wv) max_wv = dw; if (dc > max_wvc) max_wvc = dc; if (dw + dc > max_sum) max_sum = dw + dc;
            if (dw > 4096) over[0]++; if (dc > 4096) over[1]++; if (dc > 3072) over[2]++;
            sum_wv += dw; sum_wvc += dc; nch++; fr += n; rem -= n;
            if (wps->wvc_ok) {
                fr_wvc += n;
                if (wps->wphdr.flags & HYBRID_SHAPE) fr_shape += n;
                if ((wps->wphdr.flags & CROSS_DECORR) && !(wps->wphdr.flags & MONO_DATA))
                    for (t = 0; t < wps->num_terms; t++) if (wps->decorr_passes[t].term == -1 || wps->decorr_passes[t].term == -2) pair_cross += n;
            }
        }
        if (check_crc_error (wpc)) bad++;
    }
    printf ("chunks of %d frames: %ld chunks; bytes per chunk: main max %ld (mean %.0f), correction max %ld (mean %.0f), both max %ld; "
            "over 4096: main %ld, correction %ld (correction over 3072: %ld)\n", chunk, nch, max_wv, nch ? sum_wv / nch : 0, max_wvc,
            nch ? sum_wvc / nch : 0, max_sum, over[0], over[1], over[2]);
    printf ("  lossless frames %llu of %llu; noise shaped %llu; extra cross-channel multiplies %.3f per frame (lossless frames); CRC errors %u\n",
            fr_wvc, fr, fr_shape, fr_wvc ? (double) pair_cross / (double) fr_wvc : 0.0, bad);
    return bad ? 1 : 0;
}

int main (int argc, char **argv) {
    const char *fwv = NULL, *fwvc = NULL, *fref = NULL, *fdump = NULL; FILE *dump = NULL; int nowvc = 0, chunk = 512, randc = 0, rbytes = 2, rch = 2, rshift = 0, cstats = 0, i;
    uchar *wvc = NULL, *ref = NULL; long wvclen = 0, reflen = 0; char err[80], auto_wvc[1024];
    WavpackContext *wpc; int32_t *buf; uint32_t seed = 12345, total = 0, nmis = 0, first_mis = 0; int bits, ch;
    for (i = 1; i < argc; i++) {
        if (!strcmp (argv[i], "--wvc") && i + 1 < argc) fwvc = argv[++i];
        else if (!strcmp (argv[i], "--no-wvc")) nowvc = 1;
        else if (!strcmp (argv[i], "--chunk") && i + 1 < argc) { i++; if (!strcmp (argv[i], "rand")) randc = 1; else chunk = atoi (argv[i]); }
        else if (!strcmp (argv[i], "--ref") && i + 1 < argc) fref = argv[++i];
        else if (!strcmp (argv[i], "--ref-bytes") && i + 1 < argc) rbytes = atoi (argv[++i]);
        else if (!strcmp (argv[i], "--ref-chans") && i + 1 < argc) rch = atoi (argv[++i]);
        else if (!strcmp (argv[i], "--dump") && i + 1 < argc) fdump = argv[++i];
        else if (!strcmp (argv[i], "--ref-shift") && i + 1 < argc) rshift = atoi (argv[++i]);
        else if (!strcmp (argv[i], "--chunk-stats") && i + 1 < argc) cstats = atoi (argv[++i]);
        else fwv = argv[i];
    }
    if (!fwv || !(g_d = slurp (fwv, &g_n))) { fprintf (stderr, "usage: wvc_check FILE.wv [--wvc F | --no-wvc] [--chunk N|rand] [--ref R --ref-bytes B --ref-chans C]\n"); return 2; }
    if (!fwvc && !nowvc) { snprintf (auto_wvc, sizeof auto_wvc, "%sc", fwv); fwvc = auto_wvc; }
    if (fwvc && !nowvc && !(wvc = slurp (fwvc, &wvclen))) { if (fwvc != auto_wvc) { fprintf (stderr, "cannot read %s\n", fwvc); return 2; } }
    if (fref && !(ref = slurp (fref, &reflen))) { fprintf (stderr, "cannot read %s\n", fref); return 2; }
    if (!(wpc = WavpackOpenFileInput (rd, err))) { fprintf (stderr, "%s: %s\n", fwv, err); return 1; }
    if (wvc) WavpackSetCorrection (wpc, wvc, (uint32_t) wvclen);
    if (cstats > 0) return chunk_stats (wpc, cstats);
    bits = WavpackGetBitsPerSample (wpc); ch = WavpackGetReducedChannels (wpc) ? WavpackGetReducedChannels (wpc) : WavpackGetNumChannels (wpc);
    if (ch > 2) ch = 2;
    buf = (int32_t *) malloc (sizeof (int32_t) * 2 * (size_t)(randc || chunk < 4096 ? 4096 : chunk));
    for (;;) {
        int n = randc ? 1 + (int)((seed = seed * 1103515245u + 12345u) >> 16) % 4096 : chunk;
        uint32_t got = WavpackUnpackSamples (wpc, buf, n), k; int c;
        if (!got) break;
        if (fdump && (dump || (dump = fopen (fdump, "wb")))) fwrite (buf, sizeof (int32_t), (size_t) got * ch, dump);
        if (ref) for (k = 0; k < got; k++) for (c = 0; c < ch; c++) {
            long o = ((long)(total + k) * rch + c) * rbytes; int32_t rv = 0, mv = buf[k * ch + c]; int b;
            if (o + rbytes > reflen) { if (!nmis++) first_mis = total + k; continue; }
            for (b = 0; b < rbytes; b++) rv |= (int32_t) ref[o + b] << (8 * b);
            if (rbytes < 4) rv = (rv << (32 - 8 * rbytes)) >> (32 - 8 * rbytes);
            if (rbytes == 1) rv = (int32_t)(uchar) ref[o] - 128;     /* 8-bit raw is unsigned, as in WAV files */
            if ((rv >> rshift) != (mv >> rshift)) { if (!nmis) first_mis = total + k; if (nmis < 5) fprintf (stderr, "  frame %u ch %d: model %d, reference %d\n", total + k, c, mv, rv); nmis++; }
        }
        total += got;
    }
    printf ("%s: %u frames, %d-bit, %d ch; blocks lossless %u, no .wvc block %u, damaged .wvc block %u; CRC errors %d",
            fwv, total, bits, ch, wpc->wvc_used, wpc->wvc_missing, wpc->wvc_bad, WavpackGetNumErrors (wpc));
    if (ref) printf ("; vs reference: %s", nmis ? "MISMATCH" : "identical");
    if (ref && nmis) printf (" (%u samples differ, first at frame %u)", nmis, first_mis);
    printf ("\n");
    return (WavpackGetNumErrors (wpc) || nmis) ? 1 : 0;
}
