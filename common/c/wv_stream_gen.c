// SPDX-License-Identifier: BSD-3-Clause
/* wv_stream_gen.c  --  M3 stream generator
 *
 * Runs the tiny C WavPack decoder (unpack_cap.c = unpack.c plus two hooks)
 * over a .wv file and writes everything the streaming sequencer simulation
 * (m3_core_tb.v) needs:
 *
 *   PREFIX.stream.hex   PC->FPGA bytes: RESET, CONFIG, START, then per block one BLOCK
 *                       frame (descriptor) + DATA frames (the block's bitstream bytes),
 *                       END_OF_STREAM.  One hex byte per line.
 *   PREFIX.out.hex      expected output words (32 bit, one per line) = what the real
 *                       decoder returns for every chunk (muted chunks are zeros)
 *   PREFIX.blk.hex      per block, 4 words: block_index, expected flags, final crc, frames
 *   PREFIX.chunk.hex    per chunk: expected bytes consumed by the core (FFFF = not checked)
 *   PREFIX.info         key=value lines for the run script
 *
 * usage: wv_stream_gen in.wv PREFIX [--chunk N | --chunks a,b,c] [--first B] [--count K]
 *                                   [--seed S] [--datamax M] [--maxframes F]
 *   --chunk N       frames per chunk (default 512), the last chunk of a block is the remainder
 *   --chunks a,b,c  per-block chunk size, cycled
 *   --first/--count only blocks first .. first+count-1 (counted from 0) are written
 *   --maxframes F   only blocks whose block_samples <= F are written (skip the rest)
 *   --datamax M     largest DATA frame payload (default 512)
 *
 * Descriptor layout: see stream_decoder.v.
 *
 * Library use (wvgen.h): compiled into m5_host, wvgen_file() does the same work in memory for any .wv file (no files written),
 * trying chunk sizes 512, 256, 128, 64 until every chunk fits the core's 4096-byte window, as gen_m5_cases.py does. Build the
 * generator alone with -DWVGEN_MAIN (gen_m5_cases.py does); m5_host links this file without it.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "wavpack.h"
#include "m2_proto.h"
#include "wvgen.h"
#include "dsd_ref.h"
#ifndef ID_DSD_BLOCK
#define ID_DSD_BLOCK 0xe
#endif

#ifndef CORE_WIN
#define CORE_WIN 4096          /* the decoder core's compressed-byte window (smaller only to test the chunk-size fallback) */
#endif
static int g_quiet;              /* library use: no progress messages */
#define LOG(...) do { if (!g_quiet) fprintf (stderr, __VA_ARGS__); } while (0)
static char g_msg[256];          /* last error, for the library caller */

uint32_t read_next_header (read_stream infile, WavpackHeader *wphdr);

/* ---------------------------------------------------------------- input */
static uint8_t *g_file; static long g_flen, g_fpos;
static int32_t read_bytes (void *buff, int32_t bcount) {
    long n = g_flen - g_fpos;
    if (n > bcount) n = bcount;
    if (n <= 0) return 0;
    memcpy (buff, g_file + g_fpos, (size_t)n);
    g_fpos += n;
    return (int32_t)n;
}

/* correction file: NAME.wvc next to NAME.wv, in memory; the model pairs its blocks (WavpackSetCorrection) */
static uint8_t *g_wvc; static long g_wvclen;
static int g_wvc_lib = 0;        /* wvgen_set_wvc */
void wvgen_set_wvc (int on) { g_wvc_lib = on ? 1 : 0; }
static long wvc_off (const WavpackStream *wps) { return bs_is_open (&wps->wvcbits) ? (long)(wps->wvcbits.ptr + 1 - wps->wvcbits.buf) : 0; }

/* ------------------------------------------------------- block pre-scan */
typedef struct { long hdr_off; uint32_t block_index, block_samples, flags, crc; long pay_off, pay_len; int ok; long dsd_off, dsd_len; } pblk_t;
static pblk_t *g_pb; static int g_npb;
static uint32_t g_custom_rate;
static int g_first_version;      /* WavPack stream version of the first block header (0x402..0x410 are decodable) */   /* ID_SAMPLE_RATE metadata (rates the header's 4-bit code cannot express), 0 = none */

static void prescan (void) {
    long p = 0; int cap = 0;
    while (p + 32 <= g_flen) {
        const uint8_t *h = g_file + p;
        if (memcmp (h, "wvpk", 4)) { p++; continue; }
        {
            uint32_t cksize = m2_get32 (h + 4);
            pblk_t b; long q, end;
            memset (&b, 0, sizeof b);
            b.hdr_off = p; b.block_samples = m2_get32 (h + 20); b.block_index = m2_get32 (h + 16);
            b.flags = m2_get32 (h + 24); b.crc = m2_get32 (h + 28);
            if (!g_npb) g_first_version = h[8] | (h[9] << 8);
            end = p + 8 + (long)cksize;
            if (cksize < 24 || end > g_flen) end = g_flen;          /* truncated / damaged header: the block is not usable */
            q = p + 32;
            while (q + 2 <= end && q + 2 <= g_flen) {
                uint8_t id = g_file[q]; long len;
                if (id & ID_LARGE) { if (q + 4 > end) break; len = (long)g_file[q + 1] | ((long)g_file[q + 2] << 8) | ((long)g_file[q + 3] << 16); len *= 2; q += 4; }
                else { len = (long)g_file[q + 1] * 2; q += 2; }
                if ((id & 0x3f) == ID_WV_BITSTREAM) { b.pay_off = q; b.pay_len = len; b.ok = (q + len <= end); }
                if ((id & 0x3f) == ID_DSD_BLOCK) { b.dsd_off = q; b.dsd_len = len - ((id & ID_ODD_SIZE) ? 1 : 0); b.ok = (q + len <= end); }
                if ((id & 0x3f) == 0x27 && !g_custom_rate && len >= 3 && q + 3 <= g_flen)          /* ID_SAMPLE_RATE: 3 (or 4) bytes LE */
                    g_custom_rate = (uint32_t)g_file[q] | ((uint32_t)g_file[q + 1] << 8) | ((uint32_t)g_file[q + 2] << 16) |
                                    ((len >= 4 && !(id & ID_ODD_SIZE)) ? ((uint32_t)g_file[q + 3] << 24) : 0);
                q += len;
            }
            if (g_npb == cap) { cap = cap ? cap * 2 : 64; g_pb = (pblk_t *)realloc (g_pb, sizeof (pblk_t) * (size_t)cap); }
            g_pb[g_npb++] = b;
            p = end;
        }
    }
}

/* -------------------------------------------------------- output records */
typedef struct {
    uint8_t *desc; int desc_len;
    long pay_off, pay_len, stream_len;
    uint32_t block_index, frames, exp_crc_hw;   /* exp_crc_hw = final software crc */
    int flags;                                  /* expected BLOCK_DONE flags */
    int sel;                                    /* written to the output */
    long ofr;                                   /* frames this record puts out (a trimmed block: its window) */
    long nw;                                    /* expected output words this record produced */
    int has_wvc;                                /* decoded lossless: DATA2 frames and the descriptor's correction extension */
    long wvc_off, wvc_stream_len;               /* the correction bitstream in the .wvc data, and the bytes sent of it */
} oblk_t;

static oblk_t *g_ob; static int g_nob;
static uint32_t *g_out; static long g_nout, g_outcap;
static uint16_t *g_chunk; static long g_nchunk, g_chunkcap;
static uint16_t *g_chunk2; static long g_nchunk2, g_chunk2cap;    /* correction bytes per chunk (only with a .wvc) */
static int g_keep_chunks = 0;    /* wvgen_keep_chunks (1): hand the per-chunk byte counts over in the result (wv_scan) */
void wvgen_keep_chunks (int on) { g_keep_chunks = on; }

static int g_toolong;            /* the expected output would exceed MAX_OUT_WORDS (damaged header claiming a huge block) */
#define MAX_OUT_WORDS (1L << 27)   /* 128 M words = 512 MB: over an hour of 192 kHz stereo */
static int g_store_out = 1;      /* keep every expected word (the CLI and check-gen do); 0 = only the running CRCs below */
static int g_shift = 0;          /* 32 - bits per sample: the consumer sees left-justified words */
static uint32_t g_crc_data, g_crc_st, g_crc_mo;
static uint32_t g_seed_d = 0xFFFFFFFFu, g_seed_c = 0xFFFFFFFFu;   /* the next file's starting CRC states (gapless chains; wvgen_set_crc_seed) */
void wvgen_set_crc_seed (uint32_t data, uint32_t consumer) { g_seed_d = data; g_seed_c = consumer; }   /* CRC-32 of the words; of the left-justified words (stereo), each twice (mono) */
static uint32_t crc32_byte (uint32_t c, uint8_t b) { return m2_crc32_update (c, b); }      /* table-driven (m2_proto.h) */
static uint32_t crc32_word (uint32_t c, uint32_t w) { int k; for (k = 0; k < 4; k++) c = crc32_byte (c, (uint8_t)(w >> (8 * k))); return c; }
static void out_word (uint32_t w) {
    uint32_t lj = w << g_shift;
    g_crc_data = crc32_word (g_crc_data, w);
    g_crc_st = crc32_word (g_crc_st, lj);
    g_crc_mo = crc32_word (crc32_word (g_crc_mo, lj), lj);
    if (!g_store_out) { g_nout++; return; }
    if (g_nout >= MAX_OUT_WORDS) { g_toolong = 1; return; }
    if (g_nout == g_outcap) {
        uint32_t *n = (uint32_t *)realloc (g_out, sizeof (uint32_t) * (size_t)(g_outcap ? g_outcap * 2 : 65536));
        if (!n) { g_toolong = 1; return; }
        g_out = n; g_outcap = g_outcap ? g_outcap * 2 : 65536;
    }
    g_out[g_nout++] = w;
}

/* ---- missing blocks: a gap between one block's end and the next block's index is played as silence, as libwavpack /
   wvunpack do (zeros up to the next block's index). The FPGA gets a silence descriptor (24 bytes, marker 0x51; stream_decoder.v),
   which needs a bitstream with STATUS capability bit 2; without it (wvgen_set_silence (0)) the gap is skipped and only reported. */
static int g_sil_ok = 1;                 /* send silence descriptors for gaps */
static int g_ngap; static double g_gap_s; static char g_gapmsg[200];   /* gaps found, their length, where (for the note) */
static long g_gap_rate;                  /* units of the gap per second (PCM frames, DSD bytes per channel) */
void wvgen_set_silence (int ok) { g_sil_ok = ok ? 1 : 0; }
/* ---- play window: only [g_tr_start, g_tr_end) of the file (PCM frames or DSD bytes per channel; end 0 = to the end).
   Blocks outside it are not sent; a block it cuts gets skip / keep in its descriptor (stream_decoder.v [18:23], stream_dsd.v
   32-byte form), is still decoded in full on the FPGA (CRC check unchanged) and puts out only the window. */
static uint32_t g_tr_start, g_tr_end;            /* in the file's units */
static double g_trs_start = 0, g_trs_len = 0;   /* library: in seconds (len <= 0: to the end) */
static int g_tr_sec;                             /* the window was given in seconds (converted once the rate is known) */
static uint32_t g_blk_f, g_win_s, g_win_e;       /* frame position in the current block, and its window */
void wvgen_set_trim (double start_s, double len_s) { g_trs_start = start_s > 0 ? start_s : 0; g_trs_len = len_s > 0 ? len_s : 0; }
static void trim_from_seconds (double rate) {
    if (!g_tr_sec) return;
    g_tr_start = (uint32_t)(g_trs_start * rate + 0.5);
    g_tr_end = g_trs_len > 0 ? g_tr_start + (uint32_t)(g_trs_len * rate + 0.5) : 0;
    g_tr_sec = 0;
}
/* the part of [a, a+n) inside the window: *s0 = first unit, return the count (0 = none) */
static uint32_t win_clip (uint32_t a, uint32_t n, uint32_t *s0) {
    uint32_t lo = a > g_tr_start ? a : g_tr_start, hi = a + n;
    if (g_tr_end && hi > g_tr_end) hi = g_tr_end;
    *s0 = lo;
    return hi > lo ? hi - lo : 0;
}
#define GAP_MAX_S 60                     /* a longer jump is taken as a damaged block index, not missing audio */
static void add_silence (uint32_t at, uint32_t n, int mono) {      /* records only; the expected output is the caller's */
    while (n > 0) {
        uint32_t m = n > (1u << 24) ? (1u << 24) : n;
        oblk_t *o;
        g_ob = (oblk_t *)realloc (g_ob, sizeof (oblk_t) * (size_t)(g_nob + 1));
        o = &g_ob[g_nob++]; memset (o, 0, sizeof *o);
        o->block_index = at; o->frames = m; o->ofr = m; o->flags = 0x20; o->exp_crc_hw = 0;
        o->desc = (uint8_t *)calloc (1, 24); o->desc_len = 24;
        m2_put32 (o->desc + 0, at); m2_put32 (o->desc + 4, m); o->desc[20] = 0x51; o->desc[21] = (uint8_t)(mono ? 1 : 0);
        at += m; n -= m;
    }
}
static void note_gap (uint32_t at, uint32_t n) {
    size_t l = strlen (g_gapmsg);
    g_ngap++; g_gap_s += (double)n / (double)g_gap_rate;
    if (g_ngap <= 4 && l < sizeof g_gapmsg - 24) snprintf (g_gapmsg + l, sizeof g_gapmsg - l, "%s%.2f s", l ? ", " : "", (double)at / (double)g_gap_rate);
    else if (g_ngap == 5 && l < sizeof g_gapmsg - 8) snprintf (g_gapmsg + l, sizeof g_gapmsg - l, ", ...");
}
static void chunk2_word (uint16_t w) {
    if (g_nchunk2 == g_chunk2cap) { g_chunk2cap = g_chunk2cap ? g_chunk2cap * 2 : 1024; g_chunk2 = (uint16_t *)realloc (g_chunk2, sizeof (uint16_t) * (size_t)g_chunk2cap); }
    g_chunk2[g_nchunk2++] = w;
}
static void chunk_word (uint16_t w) {
    if (g_nchunk == g_chunkcap) { g_chunkcap = g_chunkcap ? g_chunkcap * 2 : 1024; g_chunk = (uint16_t *)realloc (g_chunk, sizeof (uint16_t) * (size_t)g_chunkcap); }
    g_chunk[g_nchunk++] = w;
}

/* ------------------------------------------------------------ hook state */
static int g_recording;          /* current block is selected */
static int g_first_call;         /* next hook call is the first of a block */
static long g_cur_pay_len;
static oblk_t *g_cur;
static long g_off_before, g_off2_before;
static int g_err;
static int autochunk_on (void);   /* a chunk that does not fit is decoded again smaller (G.autochunk, defined below) */
static int g_skipcall;

static long bs_off (const Bitstream *bs) {
    if (!bs->file) return (long)(bs->ptr + 1 - bs->buf);
    return (long)(g_cur_pay_len - (long)bs->file_bytes) - (long)(bs->end - bs->ptr - 1);
}

static void put16 (uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static int g_chunk_frames = 512;
/* fixed chunk size (the FPGA's chunk retry): every descriptor asks for g_fix_chunk frames (0 = off: the descriptor says
   the size that fitted). The reference still decodes with sizes that fit; a block that needed a smaller one is expected to report
   flag 0x40 (the FPGA retried a chunk). fix_base: the size the FPGA starts each chunk with (its clamp: 2048, false stereo 1024). */
static int g_fix_chunk = 0, s_lib_fix = 0;
void wvgen_set_chunk (int frames) { s_lib_fix = frames > 0 ? frames : 0; }
static int fix_base (uint32_t flags) {
    int lim = (flags & FALSE_STEREO) ? 1024 : 2048;
    return g_fix_chunk > lim ? lim : g_fix_chunk;
}

/* Build the descriptor from the decoder state at the start of the block's first call. */
static void build_desc (WavpackStream *wps, uint32_t flags, uint8_t *d, int *dlen) {
    uint8_t req[99];
    int off = 0, i, j, is_mono, is_false_stereo, is_joint, is_float, is_int32, is_hybrid, is_hbr, is_hbal;
    int shift, int32_per_value_mode = 0, i32z = 0, i32o = 0, i32d = 0;
    int32_t mute_limit, min_value = 0, max_value = 0, min_shifted = 0, max_shifted = 0;
    signed char float_shift_amount = 0;
    int nt = wps->num_terms;

    is_mono = (flags & MONO_DATA) ? 1 : 0;
    is_hybrid = (flags & HYBRID_FLAG) ? 1 : 0; is_hbr = (flags & HYBRID_BITRATE) ? 1 : 0; is_hbal = (flags & HYBRID_BALANCE) ? 1 : 0;
    is_joint = (flags & JOINT_STEREO) ? 1 : 0; is_false_stereo = (flags & FALSE_STEREO) ? 1 : 0;
    is_float = (flags & FLOAT_DATA) ? 1 : 0; is_int32 = (flags & INT32_DATA) ? 1 : 0;
    mute_limit = (1L << ((flags & MAG_MASK) >> MAG_LSB)) + 2;
    if (is_hybrid && !wps->wvc_ok) mute_limit *= 2;            /* lossless (a .wvc block): the lossless limit */
    shift = (flags & SHIFT_MASK) >> SHIFT_LSB;
    if (is_int32) {
        int sb = wps->int32_sent_bits & 0x1f, z = wps->int32_zeros & 0x1f, o = wps->int32_ones & 0x1f, du = wps->int32_dups & 0x1f;
        /* as WavPack's fixup_samples (5.9.0): without sent bits, zeros / ones / dups are restored per value, also for hybrid
           lossy blocks; only 32-bit lossy blocks turn up to 8 of them into the shift first. (The tiny decoder
           makes them all a shift for lossy blocks, off by up to 2^n - 1 against the library.) The descriptor
           carries the remaining counts. */
        if (!sb && (z + o + du)) {
            if (is_hybrid && !wps->wvc_ok && (flags & BYTES_STORED) == 3)
                while (shift < 8 && (z + o + du)) {
                    if (z) z--; else if (o) o--; else du--;
                    shift++;
                }
            int32_per_value_mode = (z + o + du) ? 1 : 0;
        } else
            shift += z + sb + o + du;
        i32z = z; i32o = o; i32d = du;
    }
    if (is_hybrid && wps->wvc_ok) {                              /* lossless: no clipping (the full 32-bit range) */
        min_value = (int32_t)0x80000000 >> shift; max_value = 0x7FFFFFFF >> shift;
        min_shifted = (int32_t)((uint32_t)min_value << shift); max_shifted = (int32_t)((uint32_t)max_value << shift);
    } else if (is_hybrid) {
        switch (flags & BYTES_STORED) {
            case 0:  min_value = -128 >> shift;      max_value = 127 >> shift; break;
            case 1:  min_value = -32768 >> shift;    max_value = 32767 >> shift; break;
            case 2:  min_value = -8388608 >> shift;  max_value = 8388607 >> shift; break;
            default: min_value = (int32_t)0x80000000 >> shift; max_value = (int32_t)0x7FFFFFFF >> shift; break;
        }
        min_shifted = min_value << shift; max_shifted = max_value << shift;
    }
    if (is_float) {
        int fs = wps->float_max_exp - wps->float_norm_exp + wps->float_shift;
        if (fs > 32) fs = 32; else if (fs < -32) fs = -32;
        float_shift_amount = (signed char)fs;
    }

    memset (req, 0, sizeof req);
    req[off++] = 0x01;
    off += 2;                                      /* sample_count: per chunk, set by the sequencer */
    req[off++] = (uint8_t)(is_mono | (wps->w.holding_one << 1) | (wps->w.holding_zero << 2) | (is_hybrid << 3) |
                           (is_hbr << 4) | (is_hbal << 5) | (is_joint << 6) | (is_false_stereo << 7));
    req[off++] = (uint8_t)wps->wvbits.bc;
    put16 (&req[off], wps->wvbits.sr); off += 2;
    m2_put32 (&req[off], wps->w.c[0].median[0]); off += 4;
    m2_put32 (&req[off], wps->w.c[0].median[1]); off += 4;
    m2_put32 (&req[off], wps->w.c[0].median[2]); off += 4;
    m2_put32 (&req[off], wps->w.c[1].median[0]); off += 4;
    m2_put32 (&req[off], wps->w.c[1].median[1]); off += 4;
    m2_put32 (&req[off], wps->w.c[1].median[2]); off += 4;
    m2_put32 (&req[off], wps->w.zeros_acc); off += 4;
    m2_put32 (&req[off], is_hybrid ? wps->w.c[0].error_limit : 0); off += 4;
    m2_put32 (&req[off], is_hybrid ? wps->w.c[1].error_limit : 0); off += 4;
    m2_put32 (&req[off], is_hybrid ? wps->w.c[0].slow_level : 0); off += 4;
    m2_put32 (&req[off], is_hybrid ? wps->w.c[1].slow_level : 0); off += 4;
    m2_put32 (&req[off], is_hybrid ? wps->w.bitrate_delta[0] : 0); off += 4;
    m2_put32 (&req[off], is_hybrid ? wps->w.bitrate_delta[1] : 0); off += 4;
    m2_put32 (&req[off], is_hybrid ? wps->w.bitrate_acc[0] : 0); off += 4;
    m2_put32 (&req[off], is_hybrid ? wps->w.bitrate_acc[1] : 0); off += 4;
    req[off++] = (uint8_t)nt;
    off += 2;                                      /* compressed_byte_count: per chunk */
    req[off++] = (uint8_t)((shift & 0x1f) | (int32_per_value_mode << 5) | ((wps->wvc_ok ? 1 : 0) << 6) | (is_float << 7));
    m2_put32 (&req[off], (uint32_t)mute_limit); off += 4;
    m2_put32 (&req[off], (uint32_t)min_value); off += 4;
    m2_put32 (&req[off], (uint32_t)max_value); off += 4;
    m2_put32 (&req[off], (uint32_t)min_shifted); off += 4;
    m2_put32 (&req[off], (uint32_t)max_shifted); off += 4;
    m2_put32 (&req[off], (uint32_t)wps->crc); off += 4;
    req[off++] = (uint8_t)float_shift_amount;
    req[off++] = (uint8_t)i32z; req[off++] = (uint8_t)i32o; req[off++] = (uint8_t)i32d;
    /* off == 99 */
    memset (d, 0, 120);
    memcpy (d + 24, req + 3, 96);
    for (i = 0; i < nt; i++) {
        const struct decorr_pass *dpp = &wps->decorr_passes[i];
        uint8_t *q = d + 120 + 80 * i;
        m2_put32 (q + 0, (uint32_t)(int32_t)dpp->term); m2_put32 (q + 4, (uint32_t)(int32_t)dpp->delta);
        m2_put32 (q + 8, (uint32_t)(int32_t)dpp->weight_A); m2_put32 (q + 12, is_mono ? 0 : (uint32_t)(int32_t)dpp->weight_B);
        for (j = 0; j < 8; j++) m2_put32 (q + 16 + 4 * j, (uint32_t)dpp->samples_A[j]);
        for (j = 0; j < 8; j++) m2_put32 (q + 48 + 4 * j, is_mono ? 0 : (uint32_t)dpp->samples_B[j]);
    }
    *dlen = 120 + 80 * nt;
    if (wps->wvc_ok) {      /* the correction extension; [+4] (correction bytes) is set at the block's end */
        uint8_t *x = d + *dlen;
        memset (x, 0, M5_DESC_WVC_EXT);
        x[0] = (uint8_t)(((flags & CROSS_DECORR) ? 1 : 0) | ((flags & HYBRID_SHAPE) ? 2 : 0) | ((flags & NEW_SHAPING) ? 4 : 0));
        m2_put32 (x + 8, (uint32_t)wps->dc.error[0]); m2_put32 (x + 12, (uint32_t)wps->dc.error[1]);
        m2_put32 (x + 16, (uint32_t)wps->dc.shaping_acc[0]); m2_put32 (x + 20, (uint32_t)wps->dc.shaping_acc[1]);
        m2_put32 (x + 24, (uint32_t)wps->dc.shaping_delta[0]); m2_put32 (x + 28, (uint32_t)wps->dc.shaping_delta[1]);
        *dlen += M5_DESC_WVC_EXT;
    }
}

void cap_call_begin (WavpackStream *wps, uint32_t flags, uint32_t sample_count) {
    (void)sample_count;
    g_skipcall = 0;
    if (!g_recording) return;
    g_off_before = bs_off (&wps->wvbits);
    g_off2_before = wvc_off (wps);
    if (g_first_call) {
        /* fresh block: entropy state, bit position and CRC are all initial */
        g_cur->desc = (uint8_t *)calloc (1, 2048);
        build_desc (wps, flags, g_cur->desc, &g_cur->desc_len);
        { int dc = g_fix_chunk ? g_fix_chunk : g_chunk_frames; g_cur->desc[16] = (uint8_t)dc; g_cur->desc[17] = (uint8_t)(dc >> 8); }
        g_first_call = 0;
    }
}

void cap_call_end (WavpackStream *wps, int32_t *buffer, uint32_t nframes, uint32_t flags, uint32_t crc, int muted, int skipped) {
    long nwords, k, used;
    (void)crc;
    if (!g_recording) return;
    nwords = (flags & FALSE_STEREO) ? (long)nframes * 2 : ((flags & MONO_DATA) ? (long)nframes : (long)nframes * 2);
    {   /* the play window: words of the frames inside [g_win_s, g_win_e) of this block only */
        long wpfc = nframes ? nwords / (long)nframes : 1, f;
        for (f = 0; f < (long)nframes; f++) {
            uint32_t pos = g_blk_f + (uint32_t)f;
            if (pos >= g_win_s && pos < g_win_e) for (k = 0; k < wpfc; k++) out_word ((uint32_t)buffer[f * wpfc + k]);
        }
        g_blk_f += nframes;
    }
    if (skipped || muted || wps->wvbits.error) {
        chunk_word (0xFFFF);
    } else {
        used = bs_off (&wps->wvbits) - g_off_before;
        {
            long pay_rem = g_cur_pay_len - g_off_before;
            long win = pay_rem > CORE_WIN ? CORE_WIN : pay_rem;
            if (used < 0 || used > win) {       /* with autochunk the block is decoded again with smaller chunks: a note, not an error */
                LOG ("%s: chunk needs %ld bytes, window %ld (block %u)%s\n", autochunk_on () ? "retry" : "ERROR", used, win, g_cur->block_index, autochunk_on () ? ": decoded again with fewer frames" : "");
                g_err = 1;
            }
        }
        chunk_word ((uint16_t)used);
    }
    if (g_wvc) {            /* the correction window: the same 4096-byte limit as the main one */
        long used2 = 0;
        if (wps->wvc_ok && !skipped && !muted) {
            long rem2 = (long)wps->wvc_pay_len - g_off2_before, win2 = rem2 > CORE_WIN ? CORE_WIN : rem2;
            used2 = wvc_off (wps) - g_off2_before;
            if (used2 < 0 || used2 > win2) {
                LOG ("%s: chunk needs %ld correction bytes, window %ld (block %u)%s\n", autochunk_on () ? "retry" : "ERROR", used2, win2, g_cur->block_index, autochunk_on () ? ": decoded again with fewer frames" : "");
                g_err = 1;
            }
        }
        chunk2_word ((uint16_t)used2);
    }
    if (nwords > 4096) { LOG ("ERROR: chunk outputs %ld words (> 4096)\n", nwords); g_err = 1; }
}

/* ---------------------------------------------------------------- output */
static uint8_t *g_sb; static long g_sbn, g_sbcap;
static void sb_put (const uint8_t *p, long n) {
    if (g_sbn + n > g_sbcap) { g_sbcap = (g_sbn + n) * 2 + 4096; g_sb = (uint8_t *)realloc (g_sb, (size_t)g_sbcap); }
    memcpy (g_sb + g_sbn, p, (size_t)n); g_sbn += n;
}
static uint16_t g_seq;
static void emit_frame (uint8_t type, const uint8_t *pl, int len, int bump) {
    uint8_t f[8 + M2_MAXPL];
    int n = m2_frame_encode (f, type, g_seq, pl, (uint16_t)len);
    sb_put (f, n);
    if (bump) g_seq++;
}

static long g_play_frames; static int g_play_wpf; static int g_first_float;

/* ------------------------------------------------------------------ DSD (dsd_ref.c) */
static uint32_t g_dsd_rate = 44100;  /* PCM output rate for DSD files (44100, 88200, 176400; 352800 for DSD128) */
static int g_dsd_native = 0;         /* native DSD on the jack: the DSD bits themselves are the expected result (see gen_dsd) */
static int g_dsd_modes[4], g_dsd_bad, g_dsd_mult;
void wvgen_set_dsd (uint32_t out_rate, int native) { g_dsd_rate = out_rate ? out_rate : 44100; g_dsd_native = native; }

/* DSD stream: CONFIG (flags bit 2 = DSD, bit 3 = native output; byte 9 = log2 DSD multiplier; byte 10 = half-band plan
   (first stage << 4) | stages), then per block a 24-byte DSD descriptor + the ID_DSD_BLOCK payload as DATA. Expected results:
   the decoded and decimated PCM (24-bit, stereo) and per block {index, flags (0 ok, 1 CRC mismatch (final frame muted), 4 undecodable (muted from the error on)),
   computed CRC, DSD bytes per channel}.
   Native output (g_dsd_native): no decimation; the DSD bytes themselves, packed 4 per channel into 32-bit words (first byte in
   the MSBs, i.e. the first bit in time is bit 31), L then R, mono duplicated. Blocks are not multiples of 4 bytes, so 0..3 bytes
   per channel carry over into the next block, and the last word of the stream is padded with DSD silence (0x69). CONFIG: rate =
   DSD rate / 32 (88200 DSD64, 176400 DSD128), 32 bits, 2 channels, plan byte 0. */
#define DSD_SILENCE 0x69u
static uint32_t dsd_native_rate (void) { return 2822400u / 32u << (g_dsd_mult - 2); }   /* DSD64 -> 88200, DSD128 -> 176400 */
static uint32_t g_nat_w[2]; static int g_nat_n;     /* native packer: partial words and bytes in them (per channel, same count) */
static void nat_put (const uint8_t *dsd, int nframes) {
    int k;
    for (k = 0; k < nframes; k++) {
        g_nat_w[0] = (g_nat_w[0] << 8) | dsd[2 * k]; g_nat_w[1] = (g_nat_w[1] << 8) | dsd[2 * k + 1];
        if (++g_nat_n == 4) { out_word (g_nat_w[0]); out_word (g_nat_w[1]); g_play_frames++; g_nat_n = 0; g_nat_w[0] = g_nat_w[1] = 0; }
    }
}
static void nat_flush (void) {
    static const uint8_t sil[8] = { DSD_SILENCE, DSD_SILENCE, DSD_SILENCE, DSD_SILENCE, DSD_SILENCE, DSD_SILENCE, DSD_SILENCE, DSD_SILENCE };
    if (g_nat_n) nat_put (sil, 4 - g_nat_n);
}
/* ================================================================ incremental generation
   The work is done block by block: wvgen_begin opens the file, wvgen_more decodes blocks and appends their frames to the stream
   (RESET, CONFIG, START before the first one; END after the last), so a caller can start sending while the rest of a long file is
   still being prepared. wvgen_file / wvgen_file2 and the command line run the same steps to the end, so their results are
   unchanged. Library use also picks the chunk size per block (512, then 256, 128, 64 for a block whose chunks do not fit the core's
   4096-byte window) instead of retrying the whole file. */
static struct {
    int is_dsd, done, rc, hdr_sent, nemit, ndone, play, datamax, autochunk, wvc;
    int hybrid;                          /* the first block's HYBRID flag (the last header read is often an empty trailing block) */
    int chunks[64], nchunks_arg, first, count, maxframes, maxchunks;
    char in[1024], prefix[1024];
    m2_rng_t rng;
    WavpackContext *wpc; WavpackStream *wps;
    int blk_ord, sel_ord;
    long cfg_pos;                        /* offset of the CONFIG frame in the stream */
    int cfg_wpf;                         /* words per frame announced in CONFIG (PCM) */
    int chunk_max, chunk_min, nsmall;    /* chunk sizes used; blocks that needed a smaller one */
    dsd_pcm_t pc; int pi, dfirst, nseen; uint32_t next_idx;   /* DSD */
} G;

static int autochunk_on (void) { return G.autochunk; }
static void emit_config (uint8_t *cfg) {          /* the 16-byte CONFIG for this file */
    memset (cfg, 0, 16); cfg[0] = 1; cfg[1] = 1;
    if (G.is_dsd) {
        if (G.play) { m2_put32 (cfg + 2, g_dsd_native ? dsd_native_rate () : g_dsd_rate); cfg[6] = g_dsd_native ? 32 : 24; cfg[7] = 2; }
        /* the DSD fields also in a VERIFY CONFIG (rate 0): the FPGA picks its DSD decoder from flags bit 2 */
        cfg[8] = (uint8_t)(0x04 | (g_dsd_native ? 0x08 : 0)); cfg[9] = (uint8_t)g_dsd_mult; cfg[10] = (uint8_t)G.pc.n_hb;
    } else if (G.play) {
        m2_put32 (cfg + 2, (uint32_t) G.wpc->config.sample_rate);
        cfg[6] = (uint8_t)(G.wpc->config.bytes_per_sample * 8);
        cfg[7] = (uint8_t) G.cfg_wpf;     /* 0 (unclear words per frame): PLAY will be refused; multichannel files play their first pair */
        /* float files decode to clipped 24-bit integers (tiny decoder), so PLAY treats them as ordinary 24-bit data: flag bit0 stays 0 */
    }
}
static void emit_header (void) {
    uint8_t cfg[16], ctl[5];
    g_seq = 0;
    emit_frame (M2_T_RESET, NULL, 0, 0);
    G.cfg_pos = g_sbn;
    emit_config (cfg);
    emit_frame (M2_T_CONFIG, cfg, 16, 1);
    ctl[0] = M2_C_START; m2_put32 (ctl + 1, 0); emit_frame (M2_T_CONTROL, ctl, 5, 1);
    G.hdr_sent = 1;
}
/* frames of the records that are complete and not yet in the stream */
static void emit_ready (void) {
    while (G.nemit < G.ndone) {
        oblk_t *o = &g_ob[G.nemit];
        long left = o->stream_len, pos = o->pay_off;
        if (!G.hdr_sent) {
            if (!G.is_dsd) {       /* words per frame from the first record (checked against the whole file at the end) */
                int ch = G.wpc->config.num_channels;
                G.cfg_wpf = o->ofr > 0 ? (int)(o->nw / o->ofr) : (ch == 1 ? 1 : 2);
                if (G.cfg_wpf != 1 && G.cfg_wpf != 2) G.cfg_wpf = 0;
            }
            emit_header ();
        }
        emit_frame (M2_T_BLOCK, o->desc, o->desc_len, 1);
        if (!o->has_wvc)
            while (left > 0) {
                int l = 1 + (int)(m2_rnd32 (&G.rng) % (uint32_t)G.datamax);
                if (l > left) l = (int)left;
                emit_frame (M2_T_DATA, g_file + pos, l, 1);
                pos += l; left -= l;
            }
        else {      /* DATA and DATA2 in proportion to the two lengths, so both FIFOs fill evenly */
            long n1 = o->stream_len, n2 = o->wvc_stream_len, s1 = 0, s2 = 0;
            while (s1 < n1 || s2 < n2) {
                int two = s2 < n2 && (s1 >= n1 || (int64_t)s2 * n1 < (int64_t)s1 * n2),   /* (64-bit products: wvs.c) */ l = 1 + (int)(m2_rnd32 (&G.rng) % (uint32_t)G.datamax);
                if (two) { if (l > n2 - s2) l = (int)(n2 - s2); emit_frame (M2_T_DATA2, g_wvc + o->wvc_off + s2, l, 1); s2 += l; }
                else     { if (l > n1 - s1) l = (int)(n1 - s1); emit_frame (M2_T_DATA, g_file + pos + s1, l, 1); s1 += l; }
            }
        }
        G.nemit++;
    }
}

/* ---------------------------------------------------------------- DSD: one block per step */
static int dsd_step (void) {      /* 0 = go on, 1 = the block loop ended (G.rc set on failure) */
    static uint8_t dsd[2 * (1 << 20)]; static int32_t pcm[2 * (1 << 20)];
    const char *in = G.in;
    pblk_t *b; oblk_t *o; int mode, ml, r, k; uint32_t crc, dsk, dkn;
    if (G.pi >= g_npb) return 1;
    b = &g_pb[G.pi++];
    if (!b->block_samples || !(b->flags & INITIAL_BLOCK)) return 0;          /* the first channel pair */
    if (G.nseen++ < G.first) return 0;                                        /* --first / --count */
    if (G.count > 0 && g_nob >= G.count) return 1;
    if (!b->ok || !b->dsd_len) {
        snprintf (g_msg, sizeof g_msg, "%s: block %d is damaged or truncated", in, g_nob);
        if (g_nob == 0) G.rc = 1;
        return 1;
    }
    if (b->block_samples > (1u << 20)) {
        snprintf (g_msg, sizeof g_msg, "%s: block %d has an implausible length (%u samples)", in, g_nob, b->block_samples);
        if (g_nob == 0) G.rc = 1;
        return 1;
    }
    if (!G.dfirst) {                       /* play window (known once the first block gave the DSD rate) */
        uint32_t w0;
        if (g_tr_end && b->block_index >= g_tr_end) return 1;
        if (!win_clip (b->block_index, b->block_samples, &w0)) { G.next_idx = b->block_index + b->block_samples; return 0; }
    }
    r = dsd_decode_block (g_file + b->dsd_off, (int)b->dsd_len, b->block_samples, b->flags, b->crc, dsd, &mode, &ml, &crc);
    if (G.dfirst) {
        uint32_t fs8 = 88200u << (ml >= 0 && ml < 8 ? ml : 0);
        if (((b->flags & SRATE_MASK) >> SRATE_LSB) != 12 || ml < 2 || ml > 4) {
            unsigned rc = (unsigned)((b->flags & SRATE_MASK) >> SRATE_LSB);
            if (rc == 12 && ml >= 0 && ml < 8)   /* 44.1 kHz family: DSD level = 16 << ml (2 -> DSD64) */
                snprintf (g_msg, sizeof g_msg, "%s: DSD%u not supported (DSD64, DSD128 and DSD256 are)", in, 16u << ml);
            else
                snprintf (g_msg, sizeof g_msg, "%s: DSD rate not supported (rate code %u, multiplier 2^%d; DSD64, DSD128 and DSD256 are)",
                          in, rc, ml);
            G.rc = 2; return 1;
        }
        if (!g_dsd_native && dsd_pcm_init (&G.pc, fs8, g_dsd_rate)) {
            snprintf (g_msg, sizeof g_msg, "%s: PCM rate %u not available for DSD%u (choose 44100, 88200 or 176400)", in, g_dsd_rate, fs8 * 8 / 44100);
            G.rc = 2; return 1;
        }
        g_dsd_mult = ml; G.dfirst = 0;
        trim_from_seconds ((double)(352800L << (ml - 2)));     /* DSD bytes per channel per second */
        {
            uint32_t w0;
            if ((g_tr_end && b->block_index >= g_tr_end) || !win_clip (b->block_index, b->block_samples, &w0)) {
                G.next_idx = b->block_index + b->block_samples; return 0;          /* the first block is outside the window */
            }
        }
    }
    if (g_nob > 0 && b->block_index > G.next_idx) {
        /* missing blocks: DSD idle pattern for the gap (bytes per channel), through the same packer / decimator as real DSD */
        uint32_t gap = b->block_index - G.next_idx;
        g_gap_rate = 352800L << (g_dsd_mult - 2);
        if (gap > (uint32_t)(GAP_MAX_S * g_gap_rate)) {
            snprintf (g_msg, sizeof g_msg, "%s: block %d's index jumps %.1f s ahead (damaged header?)", in, g_nob, (double)gap / (double)g_gap_rate);
            return 1;
        }
        {
            uint32_t s0, ng = win_clip (G.next_idx, gap, &s0);
            if (ng) note_gap (s0, ng);
            if (g_sil_ok && ng) {
                static uint8_t idle[2 * 65536]; uint32_t left = ng; long nw0 = g_nout; int r0 = g_nob;
                memset (idle, DSD_SILENCE, sizeof idle);
                add_silence (s0, ng, 0);
                while (left > 0 && !g_toolong) {
                    int n = left > 65536u ? 65536 : (int)left;
                    if (g_dsd_native) nat_put (idle, n);
                    else { int no = dsd_pcm_run (&G.pc, idle, n, pcm); for (k = 0; k < 2 * no; k++) out_word ((uint32_t)pcm[k] & 0xFFFFFFu); g_play_frames += no; }
                    left -= (uint32_t)n;
                }
                if (g_nob > r0) g_ob[r0].nw = g_nout - nw0;
                G.ndone = g_nob;
            }
        }
    }
    G.next_idx = b->block_index + b->block_samples;
    if (mode >= 0 && mode < 4) g_dsd_modes[mode]++;
    if (r) g_dsd_bad++;
    g_ob = (oblk_t *)realloc (g_ob, sizeof (oblk_t) * (size_t)(g_nob + 1));
    o = &g_ob[g_nob++]; memset (o, 0, sizeof *o);
    o->block_index = b->block_index; o->frames = b->block_samples; o->exp_crc_hw = crc;
    o->flags = r == 0 ? 0 : (r == 1 ? 0x01 : 0x04);
    o->pay_off = b->dsd_off; o->pay_len = o->stream_len = b->dsd_len;
    o->desc = (uint8_t *)calloc (1, 24); o->desc_len = 24;
    m2_put32 (o->desc + 0, b->block_index); m2_put32 (o->desc + 4, b->block_samples); m2_put32 (o->desc + 8, b->crc);
    m2_put32 (o->desc + 12, (uint32_t)b->dsd_len);
    o->desc[20] = 0xD5; o->desc[21] = (uint8_t)((b->flags & (MONO_FLAG | FALSE_STEREO)) ? 1 : 0); o->desc[22] = (uint8_t)mode; o->desc[23] = (uint8_t)ml;
    {   /* play window: a cut block gets the 32-byte descriptor with skip [24:27] / keep [28:31] (keep 0 = to the end) */
        uint32_t w0, wn = win_clip (b->block_index, b->block_samples, &w0), ws = w0 - b->block_index;
        dsk = ws; dkn = wn;
        if (ws > 0 || wn < b->block_samples) {
            uint8_t *d2 = (uint8_t *)realloc (o->desc, 32);
            o->desc = d2; o->desc_len = 32;
            m2_put32 (o->desc + 24, ws); m2_put32 (o->desc + 28, ws + wn < b->block_samples ? wn : 0);
        }
    }
    {
        long nw0 = g_nout;
        if (g_dsd_native) nat_put (dsd + 2 * dsk, (int)dkn);
        else {
            int no = dsd_pcm_run (&G.pc, dsd + 2 * dsk, (int)dkn, pcm);
            for (k = 0; k < 2 * no; k++) out_word ((uint32_t)pcm[k] & 0xFFFFFFu);
            g_play_frames += no;
        }
        g_ob[g_nob - 1].nw = g_nout - nw0;
    }
    if (g_toolong) { snprintf (g_msg, sizeof g_msg, "%s: the expected output (%ld words) is too long to hold in memory", in, g_nout); G.rc = 2; return 1; }
    G.ndone = g_nob;
    return 0;
}

/* ---------------------------------------------------------------- PCM: one pass of the block loop per step */
static int pcm_step (void) {      /* 0 = go on, 1 = the block loop ended (G.rc set on failure) */
    static int32_t buf[16384];
    WavpackContext *wpc = G.wpc; WavpackStream *wps = G.wps;
    const char *in = G.in;
    int blk_ord = G.blk_ord;
    int is_initial = wps->wphdr.block_samples && (wps->wphdr.flags & INITIAL_BLOCK);
    if (is_initial && g_tr_end && wps->wphdr.block_index >= g_tr_end) return 1;      /* past the play window */
    if (is_initial && g_nob > 0 && wps->sample_index < wps->wphdr.block_index &&
        blk_ord >= G.first && blk_ord < G.first + G.count) {
        /* missing blocks: silence up to this block's index, then decode from here (unpack_init sets sample_index) */
        uint32_t gap = wps->wphdr.block_index - wps->sample_index, at = wps->sample_index;
        int wpf = (wpc->config.num_channels == 1) ? 1 : 2;
        g_gap_rate = wpc->config.sample_rate ? (long)wpc->config.sample_rate : 44100;
        if (gap > (uint32_t)(GAP_MAX_S * g_gap_rate)) {
            LOG ("block %d: index jumps by %u frames, stopping there\n", blk_ord, gap);
            snprintf (g_msg, sizeof g_msg, "%s: block %d's index jumps %.1f s ahead (damaged header?)", in, blk_ord, (double)gap / (double)g_gap_rate);
            return 1;
        }
        {
            uint32_t s0, ng = win_clip (at, gap, &s0);          /* only the part inside the play window */
            if (ng) {
                note_gap (s0, ng);
                if (g_sil_ok) {
                    uint32_t q; long nw0 = g_nout; int r0 = g_nob;
                    add_silence (s0, ng, wpf == 1);
                    for (q = 0; q < ng * (uint32_t)wpf && !g_toolong; q++) out_word (0);
                    if (g_nob > r0) g_ob[r0].nw = g_nout - nw0;
                    G.ndone = g_nob;
                }
            }
        }
        if (!unpack_init (wpc)) return 1;
    }
    if (is_initial && wps->sample_index < wps->wphdr.block_index + wps->wphdr.block_samples) {
        /* find this block in the prescan list: the blk_ord-th initial block that has samples */
        int pi, ord = 0, found = -1;
        for (pi = 0; pi < g_npb; pi++)
            if (g_pb[pi].block_samples && (g_pb[pi].flags & INITIAL_BLOCK)) { if (ord == blk_ord) { found = pi; break; } ord++; }
        if (found < 0 || !g_pb[found].ok || g_pb[found].block_index != wps->wphdr.block_index) {
            /* a truncated or damaged block: stop here, keeping the blocks before it (if there are any) */
            LOG ("block %d: damaged or truncated, stopping there\n", blk_ord);
            snprintf (g_msg, sizeof g_msg, "%s: block %d is damaged or truncated", in, blk_ord);
            if (g_nob == 0) G.rc = 1;
            return 1;
        }
        if (wps->wphdr.block_samples > (1u << 20)) {      /* WavPack blocks are far smaller; a damaged header */
            LOG ("block %d: implausible block_samples %u, stopping there\n", blk_ord, wps->wphdr.block_samples);
            snprintf (g_msg, sizeof g_msg, "%s: block %d has an implausible length (%u samples)", in, blk_ord, wps->wphdr.block_samples);
            if (g_nob == 0) G.rc = 1;
            return 1;
        }
        {
            uint32_t w0, wn = win_clip (wps->wphdr.block_index, wps->wphdr.block_samples, &w0);
            int selected = (blk_ord >= G.first && blk_ord < G.first + G.count && (int)wps->wphdr.block_samples <= G.maxframes) && wn > 0;
            int cf = g_fix_chunk ? fix_base (wps->wphdr.flags) : G.chunks[blk_ord % G.nchunks_arg];
            /* state before the block, to undo a decode whose chunks did not fit (library: retried with smaller chunks) */
            uint32_t s_cd = g_crc_data, s_cs = g_crc_st, s_cm = g_crc_mo; long s_nout = g_nout, s_nchunk = g_nchunk, s_nchunk2 = g_nchunk2;
            g_recording = selected;
            if (selected) {
                g_ob = (oblk_t *)realloc (g_ob, sizeof (oblk_t) * (size_t)(g_nob + 1));
                g_cur = &g_ob[g_nob]; memset (g_cur, 0, sizeof *g_cur);
                g_nob++;
                /* realloc may have moved earlier entries; g_cur always points at the last one */
                g_cur->block_index = wps->wphdr.block_index;
                g_cur->pay_off = g_pb[found].pay_off; g_cur->pay_len = g_pb[found].pay_len;
                g_cur_pay_len = g_pb[found].pay_len;
                g_cur->frames = wps->wphdr.block_samples;
                g_cur->stream_len = g_pb[found].pay_len;
                g_cur->has_wvc = wps->wvc_ok; g_cur->wvc_off = wps->wvc_pay_off; g_cur->wvc_stream_len = wps->wvc_ok ? (long)wps->wvc_pay_len : 0;
                g_blk_f = 0; g_win_s = w0 - wps->wphdr.block_index; g_win_e = g_win_s + wn;
                g_chunk_frames = cf;
                g_first_call = 1;
                /* cross-check the decoder's view of the bitstream length */
                {
                    long dl = wps->wvbits.file ? (long)wps->wvbits.file_bytes : (long)(wps->wvbits.end - wps->wvbits.buf);
                    if (dl != g_pb[found].pay_len) { LOG ("block %d: bitstream length mismatch (decoder %ld, scan %ld)\n", blk_ord, dl, g_pb[found].pay_len); G.rc = 1; return 1; }
                }
            }
            for (;;) {
                uint32_t end = wps->wphdr.block_index + wps->wphdr.block_samples;
                int nc = 0;
                while (wps->sample_index < end) {
                    uint32_t n = end - wps->sample_index;
                    if (n > (uint32_t)cf) n = (uint32_t)cf;
                    unpack_samples (wpc, buf, n);
                    nc++;
                    if (selected && nc >= G.maxchunks && wps->sample_index < end) {
                        /* truncated test block: keep only the chunks decoded so far */
                        long used = bs_off (&wps->wvbits) + 256;
                        g_cur->frames = wps->sample_index - wps->wphdr.block_index;
                        g_cur->stream_len = used < g_pb[found].pay_len ? used : g_pb[found].pay_len;
                        if (g_cur->has_wvc) { long u2 = wvc_off (wps) + 256; g_cur->wvc_stream_len = u2 < (long)wps->wvc_pay_len ? u2 : (long)wps->wvc_pay_len; }
                        wps->sample_index = end;
                        break;
                    }
                }
                if (selected && g_err && G.autochunk && !g_toolong) {
                    /* a chunk did not fit: undo this block's output and decode it again with chunks half as long, or, at 64 frames,
                       stop before it (the blocks before it are played) */
                    g_crc_data = s_cd; g_crc_st = s_cs; g_crc_mo = s_cm; g_nout = s_nout; g_nchunk = s_nchunk; g_nchunk2 = s_nchunk2; g_err = 0;
                    free (g_cur->desc); g_cur->desc = NULL;
                    if (cf <= 64) {
                        g_nob--; g_recording = 0;
                        snprintf (g_msg, sizeof g_msg, "%s: block %d does not fit the decoder core's 4096-byte window even in 64-frame chunks", in, blk_ord);
                        if (g_nob == 0) G.rc = 1;
                        return 1;
                    }
                    cf /= 2;
                    g_fpos = g_pb[found].hdr_off;
                    if (read_next_header (wpc->infile, &wps->wphdr) == (uint32_t)-1 || !unpack_init (wpc)) { G.rc = 1; return 1; }
                    g_cur->frames = wps->wphdr.block_samples; g_cur->stream_len = g_pb[found].pay_len;
                    g_cur->has_wvc = wps->wvc_ok; g_cur->wvc_off = wps->wvc_pay_off; g_cur->wvc_stream_len = wps->wvc_ok ? (long)wps->wvc_pay_len : 0;
                    g_blk_f = 0; g_chunk_frames = cf; g_first_call = 1;
                    continue;
                }
                break;
            }
            if (selected) {
                int muted = wps->mute_error;
                g_cur->exp_crc_hw = wps->crc;
                g_cur->flags = muted ? 0x04 : ((wps->crc != wps->wphdr.crc) ? 0x01 : 0x00);
                if (g_fix_chunk && cf < fix_base (wps->wphdr.flags)) g_cur->flags |= 0x40;     /* the FPGA retries a chunk of this block */
                if (g_cur->has_wvc) {      /* decoded lossless: BLOCK_DONE 0x80; the correction bytes this block sends */
                    g_cur->flags |= M5_BD_LOSSLESS;
                    m2_put32 (g_cur->desc + g_cur->desc_len - M5_DESC_WVC_EXT + 4, (uint32_t)g_cur->wvc_stream_len);
                }
                g_cur->nw = g_nout - s_nout;
                /* descriptor header fields that need the block header */
                m2_put32 (g_cur->desc + 0, wps->wphdr.block_index);
                m2_put32 (g_cur->desc + 4, g_cur->frames);
                m2_put32 (g_cur->desc + 8, wps->wphdr.crc);
                m2_put32 (g_cur->desc + 12, (uint32_t)g_cur->stream_len);
                {   /* play window: skip [18:20] / keep [21:23] (both 0 = the whole block) */
                    uint32_t fr = g_cur->frames, ws = g_win_s, we = g_win_e < fr ? g_win_e : fr;
                    g_cur->ofr = we > ws ? (long)(we - ws) : 0;
                    if (ws > 0 || we < fr) {
                        uint32_t keep = we < fr ? (we > ws ? we - ws : 0) : 0;
                        g_cur->desc[18] = (uint8_t)ws; g_cur->desc[19] = (uint8_t)(ws >> 8); g_cur->desc[20] = (uint8_t)(ws >> 16);
                        g_cur->desc[21] = (uint8_t)keep; g_cur->desc[22] = (uint8_t)(keep >> 8); g_cur->desc[23] = (uint8_t)(keep >> 16);
                    }
                }
                if (!G.chunk_max || cf > G.chunk_max) G.chunk_max = cf;
                if (!G.chunk_min || cf < G.chunk_min) G.chunk_min = cf;
                if (cf < (g_fix_chunk ? fix_base (wps->wphdr.flags) : G.chunks[blk_ord % G.nchunks_arg])) G.nsmall++;
                G.sel_ord++;
                G.ndone = g_nob;
            }
            G.blk_ord++;
            if (g_err) { G.rc = 1; return 1; }
            if (wpc->total_samples != (uint32_t)-1 && wps->sample_index > wpc->total_samples + (1u << 20)) {
                snprintf (g_msg, sizeof g_msg, "%s: decoding ran past the header's total of %u samples (damaged file?)", in, wpc->total_samples);
                G.rc = 2; return 1;
            }
            if (g_toolong) { snprintf (g_msg, sizeof g_msg, "%s: the expected output (%ld words) is too long to hold in memory", in, g_nout); G.rc = 2; return 1; }
        }
    }
    /* advance to the next block */
    {
        uint32_t bcount = read_next_header (wpc->infile, &wps->wphdr);
        if (bcount == (uint32_t)-1) return 1;
        if (!wps->wphdr.block_samples || wps->sample_index == wps->wphdr.block_index)
            if (!unpack_init (wpc)) return 1;
    }
    return 0;
}

/* ---------------------------------------------------------------- begin / step / finish */
static int gen_begin (int argc, char **argv) {     /* 0 ok, 2 cannot be read / not supported (g_msg) */
    const char *in = NULL, *prefix = NULL;
    unsigned long seed = 1;
    char err[80];
    int k;
    FILE *fp;

    /* fresh state (the library calls this once per file) */
    { int b; for (b = 0; b < g_nob; b++) free (g_ob[b].desc); }
    free (g_file); free (g_pb); free (g_ob); free (g_out); free (g_chunk); free (g_sb); free (g_wvc); free (g_chunk2);
    g_wvc = NULL; g_wvclen = 0; g_chunk2 = NULL; g_nchunk2 = g_chunk2cap = 0;
    g_file = NULL; g_flen = g_fpos = 0; g_pb = NULL; g_npb = 0; g_custom_rate = 0; g_first_version = 0; g_ob = NULL; g_nob = 0;
    g_out = NULL; g_nout = g_outcap = 0; g_chunk = NULL; g_nchunk = g_chunkcap = 0; g_sb = NULL; g_sbn = g_sbcap = 0;
    g_recording = g_first_call = 0; g_cur_pay_len = 0; g_cur = NULL; g_off_before = 0; g_err = 0; g_skipcall = 0; g_seq = 0;
    g_chunk_frames = 512; g_toolong = 0; g_crc_data = g_seed_d; g_crc_st = g_crc_mo = g_seed_c; g_seed_d = g_seed_c = 0xFFFFFFFFu; g_play_frames = 0; g_play_wpf = 0; g_first_float = 0; g_msg[0] = 0;
    g_ngap = 0; g_gap_s = 0; g_gapmsg[0] = 0; g_gap_rate = 1;
    g_tr_start = 0; g_tr_end = 0; g_tr_sec = (g_trs_start > 0 || g_trs_len > 0);
    { int ac = G.autochunk, wv = G.wvc; memset (&G, 0, sizeof G); G.autochunk = ac; G.wvc = wv; }
    G.first = 0; G.count = 1 << 30; G.datamax = 512; G.maxframes = 1 << 30; G.maxchunks = 1 << 30;
    g_fix_chunk = s_lib_fix;
    for (k = 1; k < argc; k++) {
        if (!strcmp (argv[k], "--fixed-chunk")) { g_fix_chunk = atoi (argv[++k]); G.autochunk = 1; continue; }
        if (!strcmp (argv[k], "--chunk")) { G.chunks[0] = atoi (argv[++k]); G.nchunks_arg = 1; }
        else if (!strcmp (argv[k], "--chunks")) {
            char *s = argv[++k], *t; G.nchunks_arg = 0;
            for (t = strtok (s, ","); t && G.nchunks_arg < 64; t = strtok (NULL, ",")) G.chunks[G.nchunks_arg++] = atoi (t);
        }
        else if (!strcmp (argv[k], "--first")) G.first = atoi (argv[++k]);
        else if (!strcmp (argv[k], "--count")) G.count = atoi (argv[++k]);
        else if (!strcmp (argv[k], "--seed")) seed = strtoul (argv[++k], NULL, 10);
        else if (!strcmp (argv[k], "--datamax")) G.datamax = atoi (argv[++k]);
        else if (!strcmp (argv[k], "--maxframes")) G.maxframes = atoi (argv[++k]);
        else if (!strcmp (argv[k], "--maxchunks")) G.maxchunks = atoi (argv[++k]);
        else if (!strcmp (argv[k], "--play")) G.play = 1;
        else if (!strcmp (argv[k], "--wvc")) G.wvc = 1;                    /* decode losslessly with NAME.wvc (must exist) */
        else if (!strcmp (argv[k], "--dsd-rate")) g_dsd_rate = (uint32_t)atol (argv[++k]);
        else if (!strcmp (argv[k], "--dsd-native")) g_dsd_native = 1;     /* native DSD: the DSD bits are the expected words */
        else if (!strcmp (argv[k], "--start-frame")) { g_tr_start = (uint32_t)atol (argv[++k]); g_tr_sec = 0; }   /* play window, file units */
        else if (!strcmp (argv[k], "--end-frame"))   { g_tr_end = (uint32_t)atol (argv[++k]); g_tr_sec = 0; }
        else if (!in) in = argv[k];
        else if (!prefix) prefix = argv[k];
        else { LOG ("unknown arg %s\n", argv[k]); return 2; }
    }
    if (!in || !prefix) { LOG ("usage: wv_stream_gen in.wv PREFIX [--chunk N | --chunks a,b,c] [--first B] [--count K] [--maxframes F] [--seed S] [--datamax M]\n"); return 2; }
    snprintf (G.in, sizeof G.in, "%s", in); snprintf (G.prefix, sizeof G.prefix, "%s", prefix);
    if (G.nchunks_arg == 0) { G.chunks[0] = 512; G.nchunks_arg = 1; }
    if (g_fix_chunk < 0 || g_fix_chunk > 65535) { LOG ("--fixed-chunk: 1 .. 65535 frames\n"); return 2; }
    G.rng.s = seed * 0x9E3779B97F4A7C15ULL + 99;
    for (k = 0; k < 8; k++) m2_rnd32 (&G.rng);

    fp = fopen (in, "rb");
    if (!fp) { snprintf (g_msg, sizeof g_msg, "cannot open %s", in); LOG ("%s\n", g_msg); return 2; }
    fseek (fp, 0, SEEK_END); g_flen = ftell (fp); fseek (fp, 0, SEEK_SET);
    g_file = (uint8_t *)malloc ((size_t)g_flen);
    if (fread (g_file, 1, (size_t)g_flen, fp) != (size_t)g_flen) { snprintf (g_msg, sizeof g_msg, "read error on %s", in); LOG ("%s\n", g_msg); fclose (fp); return 2; }
    fclose (fp);
    prescan ();
    if (g_npb == 0) { snprintf (g_msg, sizeof g_msg, "%s: no WavPack blocks found (not a .wv file?)", in); LOG ("%s\n", g_msg); return 2; }
    if (g_first_version < 0x402 || g_first_version > 0x410) {
        snprintf (g_msg, sizeof g_msg, "%s: WavPack stream version 0x%X (%s): not supported by this decoder (it reads versions 4.0 and later)", in,
                  (unsigned)g_first_version, g_first_version < 0x402 ? "a WavPack 1-3 file, before 4.0" : "newer than this decoder");
        LOG ("%s\n", g_msg); return 2;
    }
    if (g_pb[0].flags & 0x80000000u) {        /* DSD: dsd_ref.c instead of the PCM reference decoder */
        G.is_dsd = 1;
        memset (g_dsd_modes, 0, sizeof g_dsd_modes); g_dsd_bad = 0; g_dsd_mult = -1;
        g_shift = g_dsd_native ? 0 : 8;  /* 24-bit PCM, left-justified for the consumer; native: full 32-bit words */
        g_nat_n = 0; g_nat_w[0] = g_nat_w[1] = 0; G.pc.n_hb = 0;
        G.pi = 0; G.dfirst = 1; G.nseen = 0; G.next_idx = 0;
        return 0;
    }
    G.wpc = WavpackOpenFileInput (read_bytes, err);
    if (!G.wpc) { snprintf (g_msg, sizeof g_msg, "%s: %s", in, err); LOG ("%s\n", g_msg); return 2; }
    G.wps = &G.wpc->stream;
    if ((G.wps->wphdr.flags & SRATE_MASK) == SRATE_MASK && g_custom_rate) G.wpc->config.sample_rate = g_custom_rate;   /* e.g. 176400 Hz */
    if (G.wvc && (G.wps->wphdr.flags & HYBRID_FLAG)) {     /* correction file: NAME.wvc */
        char cn[1040]; FILE *cf;
        snprintf (cn, sizeof cn, "%sc", in);
        if ((cf = fopen (cn, "rb"))) {
            fseek (cf, 0, SEEK_END); g_wvclen = ftell (cf); fseek (cf, 0, SEEK_SET);
            g_wvc = (uint8_t *)malloc ((size_t)g_wvclen + 1);
            if (fread (g_wvc, 1, (size_t)g_wvclen, cf) != (size_t)g_wvclen) { free (g_wvc); g_wvc = NULL; g_wvclen = 0; }
            fclose (cf);
        }
        if (!g_wvc && !g_wvc_lib) { snprintf (g_msg, sizeof g_msg, "%s: --wvc: cannot read %s", in, cn); LOG ("%s\n", g_msg); return 2; }
        if (g_wvc) { WavpackSetCorrection (G.wpc, g_wvc, (uint32_t)g_wvclen); LOG ("%s: correction file %s (%ld bytes)\n", in, cn, g_wvclen); }
    }
    g_shift = 32 - G.wpc->config.bytes_per_sample * 8;
    trim_from_seconds (G.wpc->config.sample_rate ? (double)G.wpc->config.sample_rate : 44100.0);
    g_first_float = (G.wps->wphdr.flags & FLOAT_DATA) ? 1 : 0;
    G.hybrid = (G.wps->wphdr.flags & HYBRID_FLAG) ? 1 : 0;
    LOG ("%s: %d channel(s), %u Hz, hybrid=%d float=%d, %d wvpk blocks\n", in, G.wpc->config.num_channels,
             G.wpc->config.sample_rate, (G.wps->wphdr.flags & HYBRID_FLAG) ? 1 : 0, (G.wps->wphdr.flags & FLOAT_DATA) ? 1 : 0, g_npb);
    return 0;
}

/* run blocks until at least min_bytes more of the stream exist or the file is done: 0 = more to come, 1 = done */
static int gen_step (long min_bytes) {
    long s0 = g_sbn;
    if (G.done) return 1;
    while (g_sbn - s0 < min_bytes) {
        int end = G.is_dsd ? dsd_step () : pcm_step ();
        emit_ready ();
        if (end) { G.done = 1; break; }
    }
    return G.done;
}

/* after the last step: END, the final checks; 0 ok, else the failure code (g_msg) */
static int gen_finish (void) {
    uint8_t ctl[5];
    if (G.rc) return G.rc;
    if (G.is_dsd) {
        if (g_nob == 0) { if (!g_msg[0]) snprintf (g_msg, sizeof g_msg, "%s: no DSD blocks", G.in); return 1; }
        if (g_dsd_native) nat_flush ();
        g_play_wpf = 2;
    } else {
        long tf = 0; int bb, wpf;
        LOG ("%d blocks recorded (%d seen), %ld output words, %ld chunks\n", g_nob, G.blk_ord, g_nout, g_nchunk);
        if (g_nob == 0) {
            if (!g_msg[0]) snprintf (g_msg, sizeof g_msg, "%s: %s", G.in, "no playable blocks");
            LOG ("FAILED\n"); return 1;
        }
        for (bb = 0; bb < g_nob; bb++) tf += g_ob[bb].ofr;
        wpf = (tf > 0 && g_nout == tf) ? 1 : ((tf > 0 && g_nout == 2 * tf) ? 2 : 0);
        g_play_frames = tf; g_play_wpf = wpf;
        if (G.play && G.hdr_sent && wpf != G.cfg_wpf) {
            /* the words per frame of the whole file differ from those of its first block: correct the CONFIG frame (same length) */
            uint8_t cfg[16], f[8 + 16 + 8];
            G.cfg_wpf = wpf; emit_config (cfg);
            m2_frame_encode (f, M2_T_CONFIG, 0, cfg, 16);     /* CONFIG is frame 0 (the RESET before it does not count) */
            memcpy (g_sb + G.cfg_pos, f, 8 + 16);
        }
    }
    if (!G.hdr_sent) emit_header ();
    ctl[0] = M2_C_END; m2_put32 (ctl + 1, 0); emit_frame (M2_T_CONTROL, ctl, 5, 1);
    return 0;
}

/* the result fields (stream / blocks so far; everything once done) */
static void gen_result (wvgen_result_t *res, int final) {
    int b;
    res->stream = g_sb; res->slen = g_sbn;
    res->blk = (uint32_t *)realloc (res->blk, sizeof (uint32_t) * 4 * (size_t)(G.nemit ? G.nemit : 1));
    for (b = res->nblk; b < G.nemit; b++) {
        res->blk[4 * b] = g_ob[b].block_index; res->blk[4 * b + 1] = (uint32_t)g_ob[b].flags;
        res->blk[4 * b + 2] = g_ob[b].exp_crc_hw; res->blk[4 * b + 3] = g_ob[b].frames;
    }
    res->nblk = G.nemit;
    res->is_dsd = G.is_dsd;
    res->chunk = G.chunk_max ? G.chunk_max : 512; res->chunk_min = G.chunk_min ? G.chunk_min : res->chunk; res->nsmall = G.nsmall;
    if (G.is_dsd) {
        res->channels = (g_pb[0].flags & MONO_FLAG) ? 1 : 2;
        res->dsd_mult_log2 = g_dsd_mult; res->dsd_bad = g_dsd_bad; res->dsd_native = g_dsd_native;
        memcpy (res->dsd_modes, g_dsd_modes, sizeof g_dsd_modes);
        if (g_dsd_mult >= 2) { res->rate = g_dsd_native ? (long)dsd_native_rate () : (long)g_dsd_rate; res->bits = g_dsd_native ? 32 : 24; res->wpf = 2; }
    } else {
        res->rate = (long)G.wpc->config.sample_rate; res->bits = G.wpc->config.bytes_per_sample * 8;
        res->channels = G.wpc->config.num_channels;
        res->hybrid = G.hybrid; res->is_float = g_first_float;
        res->wvc = g_wvc != NULL; res->wvc_used = res->wvc_missing = res->wvc_bad = 0; res->wvc_bytes = 0;
        if (g_wvc) {      /* over the blocks recorded so far */
            for (b = 0; b < G.nemit; b++) if (g_ob[b].flags != 0x20) { if (g_ob[b].has_wvc) { res->wvc_used++; res->wvc_bytes += g_ob[b].wvc_stream_len; } else res->wvc_missing++; }
            res->wvc_bad = (int)G.wpc->wvc_bad;
            if (res->wvc_missing >= res->wvc_bad) res->wvc_missing -= res->wvc_bad;
        }
        if (!final) res->wpf = G.cfg_wpf;
    }
    if (final) {
        res->out = g_store_out ? g_out : NULL; res->nout = g_nout;
        res->crc_data = g_crc_data; res->crc_consumer = (!G.is_dsd && g_play_wpf == 1) ? g_crc_mo : g_crc_st;
        res->wpf = g_play_wpf; res->frames = g_play_frames; res->nchunk = g_nchunk;
        if (g_keep_chunks) { res->chunks = g_chunk; g_chunk = NULL; g_chunkcap = 0; if (g_wvc) { res->chunks2 = g_chunk2; g_chunk2 = NULL; g_chunk2cap = 0; } }
        snprintf (res->msg, sizeof res->msg, "%s", g_msg);        /* a note (e.g. truncated file) even on success */
        res->ngap = g_ngap; res->gap_sil = g_sil_ok; res->gap_s = g_gap_s; snprintf (res->gaps, sizeof res->gaps, "%s", g_gapmsg);
        res->done = 1;
        /* hand the buffers over (the next file starts afresh) */
        g_sb = NULL; g_sbn = g_sbcap = 0; g_out = NULL; g_nout = g_outcap = 0;
    } else {
        res->frames = g_play_frames;   /* DSD: frames so far; PCM: known at the end */
        res->nout = g_nout;
    }
}

/* ---------------------------------------------------------------- command line */
#ifdef WVGEN_MAIN
static int gen_main (int argc, char **argv) {
    const char *prefix; int rc;
    G.autochunk = 0;
    rc = gen_begin (argc, argv);
    if (rc) return rc;
    prefix = G.prefix;
    while (!gen_step (1L << 30)) ;
    rc = gen_finish ();
    if (rc) { if (g_msg[0]) LOG ("%s\n", g_msg); else LOG ("%s: %s\n", G.in, g_err ? "a chunk does not fit the core's 4096-byte window or 4096-word output" : "the reference decoder failed"); return 1; }
    {
        char name[512]; FILE *f; long i; int b;
        snprintf (name, sizeof name, "%s.stream.hex", prefix); f = fopen (name, "w");
        if (!f) { LOG ("cannot write %s\n", name); return 2; }
        for (i = 0; i < g_sbn; i++) fprintf (f, "%02x\n", g_sb[i]);
        fclose (f);
        snprintf (name, sizeof name, "%s.out.hex", prefix); f = fopen (name, "w");
        for (i = 0; i < g_nout; i++) fprintf (f, "%08x\n", g_out[i]);
        fclose (f);
        snprintf (name, sizeof name, "%s.blk.hex", prefix); f = fopen (name, "w");
        for (b = 0; b < g_nob; b++)
            fprintf (f, "%08x\n%08x\n%08x\n%08x\n", g_ob[b].block_index, (unsigned)g_ob[b].flags, g_ob[b].exp_crc_hw, g_ob[b].frames);
        fclose (f);
        if (!G.is_dsd) {
            snprintf (name, sizeof name, "%s.chunk.hex", prefix); f = fopen (name, "w");
            for (i = 0; i < g_nchunk; i++) fprintf (f, "%04x\n", g_chunk[i]);
            fclose (f);
        }
        snprintf (name, sizeof name, "%s.info", prefix); f = fopen (name, "w");
        if (G.is_dsd) {
            fprintf (f, "len=%ld\nnout=%ld\nnblk=%d\nnchunk=0\nrate=%u\nbits=%d\nwpf=2\nframes=%ld\nplay=%d\ndsd=%d\nnative=%d\n", g_sbn, g_nout, g_nob,
                     g_dsd_native ? (unsigned)dsd_native_rate () : (unsigned)g_dsd_rate, g_dsd_native ? 32 : 24, g_play_frames, G.play, 1 << g_dsd_mult, g_dsd_native);
            fclose (f);
            LOG ("wrote %s.*  (DSD: stream %ld bytes, %ld %s words, %d blocks: raw %d fast %d high %d, %d with errors, muted from the error on)\n", prefix, g_sbn, g_nout, g_dsd_native ? "native DSD" : "PCM", g_nob,
                 g_dsd_modes[0], g_dsd_modes[1], g_dsd_modes[3], g_dsd_bad);
        } else {
            fprintf (f, "len=%ld\nnout=%ld\nnblk=%d\nnchunk=%ld\n", g_sbn, g_nout, g_nob, g_nchunk);
            fprintf (f, "rate=%u\nbits=%d\nwpf=%d\nframes=%ld\nplay=%d\n", (unsigned) G.wpc->config.sample_rate, G.wpc->config.bytes_per_sample * 8, g_play_wpf, g_play_frames, G.play);
            if (g_wvc) {
                int nl = 0; long nb2 = 0;
                for (b = 0; b < g_nob; b++) if (g_ob[b].has_wvc) { nl++; nb2 += g_ob[b].wvc_stream_len; }
                fprintf (f, "wvc=%d\nwvcbytes=%ld\n", nl, nb2);
                LOG ("correction: %d of %d blocks lossless, %ld correction bytes (DATA2)\n", nl, g_nob, nb2);
            }
            fclose (f);
            if (g_wvc) {
                snprintf (name, sizeof name, "%s.chunk2.hex", prefix); f = fopen (name, "w");
                for (i = 0; i < g_nchunk2; i++) fprintf (f, "%04x\n", g_chunk2[i]);
                fclose (f);
            }
            LOG ("wrote %s.*  (stream %ld bytes, %ld words, %d blocks, %ld chunks)\n", prefix, g_sbn, g_nout, g_nob, g_nchunk);
        }
        if (g_ngap) LOG ("%d gap(s) of missing blocks, %.2f s, %s at %s\n", g_ngap, g_gap_s, g_sil_ok ? "played as silence" : "skipped", g_gapmsg);
    }
    return 0;
}

#endif

/* ---------------------------------------------------------------- library entry */
int wvgen_begin (const char *path, int datamax, unsigned long seed, int store_out, wvgen_result_t *res) {
    char dbuf[16], sbuf[24]; int rc;
    char *av[] = { "wvgen", (char *)path, "mem", "--datamax", dbuf, "--seed", sbuf, "--play" };
    g_quiet = 1; g_store_out = store_out; G.autochunk = 1;
    snprintf (dbuf, sizeof dbuf, "%d", datamax > 0 ? datamax : 512);
    snprintf (sbuf, sizeof sbuf, "%lu", seed ? seed : 1UL);
    memset (res, 0, sizeof *res);
    G.wvc = g_wvc_lib;            /* NAME.wvc if it exists (a missing one is not an error here) */
    rc = gen_begin (8, av);
    if (rc) snprintf (res->msg, sizeof res->msg, "%s", g_msg[0] ? g_msg : "generator failed");
    else gen_result (res, 0);
    return rc;
}
int wvgen_more (wvgen_result_t *res, long min_bytes) {
    int rc;
    if (res->done) return 1;
    if (!gen_step (min_bytes)) { gen_result (res, 0); return 0; }
    rc = gen_finish ();
    if (rc) {
        res->stream = g_sb; res->slen = g_sbn;
        snprintf (res->msg, sizeof res->msg, "%s", g_msg[0] ? g_msg : (g_err ? "a chunk does not fit the core's 4096-byte window or 4096-word output"
                                                                              : "the reference decoder failed part-way (damaged file?)"));
        res->fail = rc;
        return -1;
    }
    gen_result (res, 1);
    g_store_out = 1;
    return 1;
}
int wvgen_file2 (const char *path, int datamax, unsigned long seed, int store_out, wvgen_result_t *res);
int wvgen_file (const char *path, int datamax, unsigned long seed, wvgen_result_t *res) { return wvgen_file2 (path, datamax, seed, 1, res); }
int wvgen_file2 (const char *path, int datamax, unsigned long seed, int store_out, wvgen_result_t *res) {
    int rc = wvgen_begin (path, datamax, seed, store_out, res);
    if (rc) { char m[256]; snprintf (m, sizeof m, "%s", res->msg); free (res->blk); memset (res, 0, sizeof *res); snprintf (res->msg, sizeof res->msg, "%s", m); g_store_out = 1; return rc; }
    rc = wvgen_more (res, 1L << 30);
    if (rc < 0) { char m[256]; int f = res->fail; snprintf (m, sizeof m, "%s", res->msg); free (res->blk); memset (res, 0, sizeof *res); snprintf (res->msg, sizeof res->msg, "%s", m); g_store_out = 1; return f ? f : 1; }
    return 0;
}

#ifdef WVGEN_MAIN
int main (int argc, char **argv) { return gen_main (argc, argv); }
#endif
