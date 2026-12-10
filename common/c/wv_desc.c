// SPDX-License-Identifier: BSD-3-Clause
/* wv_desc.c -- the device's descriptor builder: turns a .wv file into the PC->FPGA frame stream WITHOUT decoding it.
 *
 * This is the job the player's own processor will do (the ESP32 on the Game Bub): parse each block's header and metadata, build
 * its block descriptor (the decoder state at the start of the block: entropy medians, hybrid state, decorrelation terms, weights
 * and history), and send it with the block's compressed bytes. The heavy work (entropy decoding and decorrelation) stays on
 * the FPGA. Differences from wv_stream_gen.c (the PC's checking path, which runs the reference decoder over every sample):
 *   * the chunk size is a fixed 512 frames (wv_scan over our test sets: every block fits the decoder's 4096-byte window);
 *   * no expected output: the expected BLOCK_DONE record of a block is {index, flags 0, the CRC in its header, frames}, which is
 *     what the checking path expects for every intact block; there are no consumer / decoder output CRCs;
 *   * the words per frame come from the block flags (mono or not), not from the decoded output;
 *   * DSD: the coding mode is read from the block (no decode), the PCM frame count follows from the byte counts (each half-band
 *     stage halves the rate), native DSD is 4 bytes per word.
 * The stream is otherwise byte-identical to the checking path's for the same file and options (DATA frame sizes from the same
 * seeded generator): m5_host --check-device compares the two.
 * Metadata parsing uses the tiny decoder (unpack_init and its read_* helpers: light), which keeps one global context, so this
 * cannot run interleaved with wv_stream_gen.c.
 * the work is done by wvs.c, the streaming builder the device runs (files read block by block, frames one at a time);
 * this file only collects its frames into the in-memory stream and result m5_host expects (the stream is byte-identical to the
 * previous in-memory version's on every test file).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "m2_proto.h"
#include "wvgen.h"
#include "wvs.h"

static int s_chunk = 512;
void wvdesc_set_chunk (int frames) { s_chunk = frames > 0 && frames < 65536 ? frames : 512; }
static uint32_t s_dsd_rate = 44100; static int s_dsd_native = 0, s_sil_ok = 1; static double s_trs_start = 0, s_trs_len = 0;
void wvdesc_set_dsd (uint32_t out_rate, int native) { s_dsd_rate = out_rate; s_dsd_native = native ? 1 : 0; }
void wvdesc_set_silence (int ok) { s_sil_ok = ok ? 1 : 0; }
void wvdesc_set_trim (double start_s, double len_s) { s_trs_start = start_s > 0 ? start_s : 0; s_trs_len = len_s > 0 ? len_s : 0; }
static int s_wvc = 0;
void wvdesc_set_wvc (int on) { s_wvc = on ? 1 : 0; }

static struct { uint8_t *sb; long sbn, sbcap; int done; } W;

static void rec (void *ctx, uint32_t idx, uint32_t flags, uint32_t crc, uint32_t frames) {
    wvgen_result_t *res = (wvgen_result_t *)ctx;
    if ((res->nblk & 1023) == 0) res->blk = (uint32_t *)realloc (res->blk, sizeof (uint32_t) * 4 * ((size_t)res->nblk + 1024));
    res->blk[4 * res->nblk] = idx; res->blk[4 * res->nblk + 1] = flags; res->blk[4 * res->nblk + 2] = crc; res->blk[4 * res->nblk + 3] = frames;
    res->nblk++;
}
static void put (const uint8_t *p, long n) {
    if (W.sbn + n > W.sbcap) { W.sbcap = (W.sbn + n) * 2 + 4096; W.sb = (uint8_t *)realloc (W.sb, (size_t)W.sbcap); }
    memcpy (W.sb + W.sbn, p, (size_t)n); W.sbn += n;
}
static void result (wvgen_result_t *res, int final) {
    wvs_info_t i;
    wvs_info (&i);
    res->stream = W.sb; res->slen = W.sbn;
    res->rate = i.rate; res->bits = i.bits; res->channels = i.channels; res->hybrid = i.hybrid; res->is_float = i.is_float;
    res->is_dsd = i.is_dsd; res->chunk = res->chunk_min = s_chunk; res->nsmall = 0; res->no_crcs = 1;
    if (i.is_dsd) { res->dsd_mult_log2 = i.dsd_mult_log2; res->dsd_native = s_dsd_native; memcpy (res->dsd_modes, i.dsd_modes, sizeof i.dsd_modes); res->wpf = 2; }
    else res->wpf = i.wpf;
    res->frames = i.frames;
    res->wvc = i.wvc; res->wvc_used = i.wvc_used; res->wvc_missing = i.wvc ? i.wvc_lossy - i.wvc_bad : 0; res->wvc_bad = i.wvc ? i.wvc_bad : 0; res->wvc_bytes = i.wvc_bytes;
    if (res->wvc_missing < 0) res->wvc_missing = 0;
    if (final) {
        res->done = 1; res->nout = i.frames * res->wpf;
        res->ngap = i.ngap; res->gap_sil = i.gap_sil; res->gap_s = i.gap_s; snprintf (res->gaps, sizeof res->gaps, "%s", i.gaps);
        snprintf (res->msg, sizeof res->msg, "%s", wvs_message ());
        W.sb = NULL; W.sbn = W.sbcap = 0;       /* the stream is the caller's now */
    }
}

/* ---------------------------------------------------------------- API (as wvgen_begin / wvgen_more) */
int wvdesc_begin (const char *path, int datamax, unsigned long seed, wvgen_result_t *res) {
    wvs_opts_t o; int rc;
    free (W.sb); memset (&W, 0, sizeof W);
    memset (res, 0, sizeof *res);
    wvs_default_opts (&o);
    o.datamax = datamax > 0 ? datamax : 512; o.seed = seed; o.chunk = s_chunk; o.dsd_rate = s_dsd_rate; o.dsd_native = s_dsd_native;
    o.silence = s_sil_ok; o.trim_start_s = s_trs_start; o.trim_len_s = s_trs_len; o.wvc = s_wvc;
    rc = wvs_open (path, &o, rec, res, res->msg, (int)sizeof res->msg);
    return rc;                                  /* (the format fields are filled by wvdesc_more) */
}
int wvdesc_more (wvgen_result_t *res, long min_bytes) {
    uint8_t f[8 + M2_MAXPL + 8]; long s0 = W.sbn; int n;
    if (res->done) return 1;
    while (!W.done && W.sbn - s0 < min_bytes) {
        n = wvs_next (f);
        if (n > 0) { put (f, n); continue; }
        W.done = 1;
        if (n < 0) {
            res->stream = W.sb; res->slen = W.sbn; res->fail = -n;
            snprintf (res->msg, sizeof res->msg, "%s", wvs_message ()[0] ? wvs_message () : "the stream could not be built");
            wvs_close ();
            return -1;
        }
    }
    if (!W.done) { result (res, 0); return 0; }
    result (res, 1);
    wvs_close ();
    return 1;
}
int wvdesc_file (const char *path, int datamax, unsigned long seed, wvgen_result_t *res) {
    int rc = wvdesc_begin (path, datamax, seed, res);
    if (rc) return rc;
    rc = wvdesc_more (res, 1L << 30);
    return rc < 0 ? (res->fail ? res->fail : 1) : 0;
}
