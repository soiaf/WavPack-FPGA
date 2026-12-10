// SPDX-License-Identifier: BSD-3-Clause
/* wvs.c -- streaming frame builder (see wvs.h): wv_desc.c's logic, step for step, with the files read as needed.
 *
 * Differences in structure from the in-memory version (the output is the same byte for byte):
 *   * blocks are found one at a time (the in-memory version scanned the whole file first): the same rule ("wvpk", block end =
 *     header + 8 + ckSize, clipped to the file), the sub-blocks walked from their 2- / 4-byte headers with seeks over the data;
 *   * frames come out one per wvs_next call: the frames of one step (RESET / CONFIG / START, silence descriptors, a BLOCK) wait in
 *     a small queue, and a block's DATA / DATA2 frames are cut from the files only when they are due;
 *   * the .wvc is paired block by block from the file (the in-memory version: the tiny decoder's wvc_attach on the whole .wvc in
 *     memory). Same rules: the matching block (index, samples, first channel pair, same flags) must pass its own checksum, which
 *     is computed while the block is read in pieces; its noise-shaping metadata goes through the tiny decoder's read_shaping_info;
 *     its correction bitstream is read again, in pieces, for the DATA2 frames.
 * One known difference: a custom sample rate (metadata 0x27) is taken from the first block that has one *among the blocks read
 * so far*; the in-memory version found it in any block of the file before starting. Real files carry it in every block.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "wavpack.h"
#include "m2_proto.h"
#include "wvs.h"
/* The files are read with open / lseek / read, not stdio: on the Game Bub a FILE gets a stdio buffer from the heap
   on first use (sized by the file system), which the device cannot spare; and an unbuffered FILE's fread went a byte at a time. */
#if defined(WVS_FILE_HOOKS)
/* the platform's own file layer (the Tang standalone player's BL616 firmware reads the card through FatFs and the
   FPGA, tang/player_fw/fileio.c): file descriptors are small integers >= 0 */
int  wvs_fd_open (const char *path);
void wvs_fd_close (int fd);
long wvs_fd_size (int fd);
int  wvs_fd_seek (int fd, long pos);         /* 1 ok */
long wvs_fd_read (int fd, void *b, long n);  /* bytes read, <= 0 at the end or on an error */
#define FD_OPEN(path) wvs_fd_open (path)
#define FD_CLOSE(fd) wvs_fd_close (fd)
#define FD_SIZE(fd) wvs_fd_size (fd)
#define FD_SEEK(fd, pos) wvs_fd_seek ((fd), (pos))
#define FD_READ(fd, b, n) wvs_fd_read ((fd), (b), (long)(n))
#else
#include <fcntl.h>
#if defined(_WIN32)
#include <io.h>
#define FD_OPEN(path) _open ((path), _O_RDONLY | _O_BINARY)
#define FD_CLOSE(fd) _close (fd)
#define FD_SIZE(fd) ((long)_lseeki64 ((fd), 0, SEEK_END))
#define FD_SEEK(fd, pos) (_lseeki64 ((fd), (pos), SEEK_SET) == (pos))
#define FD_READ(fd, b, n) _read ((fd), (b), (unsigned)(n))
#else
#include <unistd.h>
#ifndef O_BINARY
#define O_BINARY 0
#endif
#define FD_OPEN(path) open ((path), O_RDONLY | O_BINARY)
#define FD_CLOSE(fd) close (fd)
#define FD_SIZE(fd) ((long)lseek ((fd), 0, SEEK_END))
#define FD_SEEK(fd, pos) (lseek ((fd), (off_t)(pos), SEEK_SET) == (off_t)(pos))
#define FD_READ(fd, b, n) read ((fd), (b), (size_t)(n))
#endif
#endif

uint32_t read_next_header (read_stream infile, WavpackHeader *wphdr);
int read_shaping_info (WavpackStream *wps, const uchar *byteptr, uint32_t byte_length);   /* unpack_cap.c */

#define GAP_MAX_S 60
#ifndef ID_DSD_BLOCK
#define ID_DSD_BLOCK 0xe
#endif
#define QCAP (3 * (8 + M2_MAXPL + 8) + 512)

typedef struct { long hdr_off, end; uint32_t block_index, block_samples, flags, crc; long pay_off, pay_len; int ok; long dsd_off, dsd_len; } dblk_t;

static wvs_opts_t O;
static wvs_record_fn s_rec; static void *s_rec_ctx;
static struct {
    int fp, fc; long flen, scan, rdpos;         /* the .wv and the .wvc (file descriptors, -1: none); where the next block search starts; the tiny decoder's read position */
    uint32_t custom_rate; int version, have_version;
    int is_dsd, ord, hdr_sent, done, finished, rc, wpf_cfg, wpf_all;
    uint32_t next_idx; int nrec;
    uint32_t tr_start, tr_end; int tr_sec;
    m2_rng_t rng; uint16_t seq;
    uint8_t q[QCAP]; int qh, qn;                /* encoded frames waiting (FIFO of whole frames) */
    /* the current block's DATA / DATA2 frames */
    int pay_on; long p_off, p_len, w_off, w_len, s1, s2;
    long frames; double gap_s; int ngap; long gap_rate; char gaps[200]; char msg[256];
    WavpackContext *wpc; long rate; int bits, channels, hybrid, is_float; uint32_t total_samples;
    int dsd_ml, dsd_n_hb, dsd_modes[4]; uint64_t dsd_in;
    long wvclen, wvc_scan; int wvc_used, wvc_lossy, wvc_bad; long wvc_bytes;
    uint8_t buf[1024];
} S = { -1, -1 };

void wvs_default_opts (wvs_opts_t *o) {
    memset (o, 0, sizeof *o);
    o->datamax = 512; o->seed = 1; o->chunk = 512; o->dsd_rate = 44100; o->silence = 1;
}

/* ---------------------------------------------------------------- file access */
/* A read cache per file: the builder reads small pieces all over the current block (headers, metadata IDs, one
   DATA frame's payload at a time). Unbuffered, each piece was a seek and a read of its own; on the Game Bub's SD card (FAT,
   ESP-IDF) that is a few card commands per 2 KB frame, too slow for DSD256 (~1.5 MB/s). The cache reads WVS_CACHE bytes at a
   time from a 512-byte boundary (one multi-sector read). The cache reads with the file descriptor's read() / lseek(), not
   fread: on the device the unbuffered fread went a byte at a time (about 100 ms per 16 KB, 23 KB/s on the board). The buffers
   are allocated on first use and kept (no allocation per file). WVS_CACHE 0: no cache (every read goes to the file). */
#ifndef WVS_CACHE
#define WVS_CACHE 16384
#endif
/* Two windows per file: the main one for the payload as it streams, and a small one for the small reads elsewhere (the builder
   looks at the next block's header and sub-block IDs while the current block's payload is still going out; with one window
   each look moved the window away and back, and DSD files were read about twice over). */
#ifndef WVS_PEEK
#define WVS_PEEK 1024
#endif
#ifndef WVS_CACHE_WVC
#define WVS_CACHE_WVC 8192   /* the .wvc's main window (the Game Bub has no PSRAM: its heap is shared with the UI's renderer) */
#endif
typedef struct { long base, n, cap; uint8_t *b; } fwin_t;
typedef struct { int f; fwin_t w[2]; } fcache_t;
static fcache_t FC[2] = { { -1 }, { -1 } };            /* [0] the .wv, [1] the .wvc */
/* All four windows come from one allocation, made at the first open and kept: on the device one block fragments the heap less
   than four (the sizes are set smaller there: components/wavplayer/CMakeLists.txt). */
static long cs_wv = WVS_CACHE, cs_wvc = WVS_CACHE_WVC, cs_peek = WVS_PEEK;
int wvs_cache_sizes (long wv, long wvc, long peek) {
    if (FC[0].w[0].b || wv < 1024 || wvc < 1024 || peek < 256) return -1;     /* before the cache is made, sane sizes only */
    cs_wv = wv & ~511L; cs_wvc = wvc & ~511L; cs_peek = peek;
    return 0;
}
int wvs_reserve (void) {
#if WVS_CACHE > 0
    if (!FC[0].w[0].b) {
        uint8_t *m = (uint8_t *)malloc ((size_t)(cs_wv + cs_wvc + 2 * cs_peek));
        if (m) {
            FC[0].w[0].b = m;                               FC[0].w[0].cap = cs_wv;
            FC[0].w[1].b = m + cs_wv;                       FC[0].w[1].cap = cs_peek;
            FC[1].w[0].b = m + cs_wv + cs_peek;             FC[1].w[0].cap = cs_wvc;
            FC[1].w[1].b = m + cs_wv + cs_peek + cs_wvc;    FC[1].w[1].cap = cs_peek;
        }
    }
    return FC[0].w[0].b ? 0 : -1;
#else
    return -1;
#endif
}
static void cache_attach (int i, int f) {
    FC[i].f = f; FC[i].w[0].base = FC[i].w[0].n = FC[i].w[1].base = FC[i].w[1].n = 0;
    wvs_reserve ();
}
static uint64_t (*io_clock) (void);
static uint64_t io_us, io_bytes; static uint32_t io_reads;
void wvs_set_clock (uint64_t (*clock_us) (void)) { io_clock = clock_us; }
void wvs_io_stats (uint64_t *us, uint64_t *bytes, uint32_t *reads) {
    if (us) *us = io_us;
    if (bytes) *bytes = io_bytes;
    if (reads) *reads = io_reads;
    io_us = io_bytes = 0; io_reads = 0;
}
/* n bytes at pos (fewer at the end of the file; -1: the seek failed) */
static long fd_at (int fd, long pos, uint8_t *b, long n) {
    long got = 0;
    uint64_t t0 = io_clock ? io_clock () : 0;
    if (FD_SEEK (fd, pos)) {
        while (got < n) {
            long r = (long)FD_READ (fd, b + got, n - got);
            if (r <= 0) break;
            got += r;
        }
    } else got = -1;
    if (io_clock) io_us += io_clock () - t0;
    io_reads++; if (got > 0) io_bytes += (uint64_t)got;
    return got;
}
static int rd_at (int f, long pos, void *b, long n) {
    fcache_t *c = (f < 0) ? NULL : (f == FC[0].f) ? &FC[0] : (f == FC[1].f) ? &FC[1] : NULL;
    uint8_t *d = (uint8_t *)b;
    int small = n <= 512, k;
    if (f < 0) return 0;
    if (!c || !c->w[0].b || !c->w[1].b || n <= 0) return n <= 0 || fd_at (f, pos, d, n) == n;
    while (n > 0) {
        fwin_t *w = NULL;
        for (k = 0; k < 2; k++) if (pos >= c->w[k].base && pos < c->w[k].base + c->w[k].n) w = &c->w[k];
        if (w) {
            long m = w->base + w->n - pos; if (m > n) m = n;
            memcpy (d, w->b + (pos - w->base), (size_t)m); d += m; pos += m; n -= m;
            continue;
        }
        if (n >= c->w[0].cap) return fd_at (f, pos, d, n) == n;
        w = &c->w[small ? 1 : 0];
        w->base = pos & ~511L; w->n = 0;
        w->n = fd_at (f, w->base, w->b, w->cap);
        if (w->n < 0) { w->n = 0; return 0; }
        if (pos >= w->base + w->n) return 0;          /* past the end of the file */
    }
    return 1;
}
static int32_t rd (void *buff, int32_t n) {            /* the tiny decoder's reader: the .wv from S.rdpos on */
    long left = S.flen - S.rdpos;
    if (n > left) n = (int32_t)left;
    if (n <= 0) return 0;
    if (!rd_at (S.fp, S.rdpos, buff, n)) return 0;
    S.rdpos += n;
    return n;
}

/* ---------------------------------------------------------------- frames out */
static void qput (const uint8_t *f, int n) {
    int i, t = (S.qh + S.qn) % QCAP;
    if (S.qn + n > QCAP) { snprintf (S.msg, sizeof S.msg, "internal: frame queue full"); S.rc = 1; return; }
    for (i = 0; i < n; i++) { S.q[t] = f[i]; t = (t + 1) % QCAP; }
    S.qn += n;
}
static void emit (uint8_t type, const uint8_t *pl, int len, int bump) {
    uint8_t f[8 + M2_MAXPL];
    int n = m2_frame_encode (f, type, S.seq, pl, (uint16_t)len);
    qput (f, n);
    if (bump) S.seq++;
}
static int qget (uint8_t *out) {                        /* one whole frame from the queue (its length is in its header) */
    int i, len;
    if (S.qn < 8) return 0;
    len = 8 + (S.q[(S.qh + 4) % QCAP] | (S.q[(S.qh + 5) % QCAP] << 8));
    for (i = 0; i < len; i++) out[i] = S.q[(S.qh + i) % QCAP];
    S.qh = (S.qh + len) % QCAP; S.qn -= len;
    return len;
}
static void rec (uint32_t idx, uint32_t flags, uint32_t crc, uint32_t frames) { if (s_rec) s_rec (s_rec_ctx, idx, flags, crc, frames); }

/* ---------------------------------------------------------------- the next block of the .wv (prescan's rule, one block) */
static int next_block (dblk_t *b) {
    uint8_t h[32];
    long p = S.scan;
    while (p + 32 <= S.flen) {
        long q, end; uint32_t ck;
        if (!rd_at (S.fp, p, h, 32)) return 0;
        if (memcmp (h, "wvpk", 4)) {                    /* not a header: on to the next 'w' (prescan steps one byte at a time) */
            int k = 1;
            while (k < 32 && h[k] != 'w') k++;
            p += k; continue;
        }
        memset (b, 0, sizeof *b);
        ck = m2_get32 (h + 4);
        b->hdr_off = p; b->block_index = m2_get32 (h + 16); b->block_samples = m2_get32 (h + 20); b->flags = m2_get32 (h + 24); b->crc = m2_get32 (h + 28);
        if (!S.have_version) { S.version = h[8] | (h[9] << 8); S.have_version = 1; }
        end = p + 8 + (long)ck;
        if (ck < 24 || end > S.flen) end = S.flen;
        q = p + 32;
        while (q + 2 <= end) {
            uint8_t sh[4]; uint8_t id; long len;
            if (!rd_at (S.fp, q, sh, (q + 4 <= end) ? 4 : 2)) break;
            id = sh[0];
            if (id & ID_LARGE) { if (q + 4 > end) break; len = ((long)sh[1] | ((long)sh[2] << 8) | ((long)sh[3] << 16)) * 2; q += 4; }
            else { len = (long)sh[1] * 2; q += 2; }
            if ((id & 0x3f) == ID_WV_BITSTREAM) { b->pay_off = q; b->pay_len = len; b->ok = (q + len <= end); }
            if ((id & 0x3f) == ID_DSD_BLOCK) { b->dsd_off = q; b->dsd_len = len - ((id & ID_ODD_SIZE) ? 1 : 0); b->ok = (q + len <= end); }
            if ((id & 0x3f) == 0x27 && !S.custom_rate && len >= 3 && q + 3 <= S.flen) {
                uint8_t r[4] = {0, 0, 0, 0};
                if (rd_at (S.fp, q, r, (len >= 4 && q + 4 <= S.flen) ? 4 : 3))
                    S.custom_rate = (uint32_t)r[0] | ((uint32_t)r[1] << 8) | ((uint32_t)r[2] << 16) | ((len >= 4 && !(id & ID_ODD_SIZE)) ? ((uint32_t)r[3] << 24) : 0);
            }
            q += len;
        }
        b->end = end;
        S.scan = end;
        return 1;
    }
    S.scan = S.flen;
    return 0;
}

/* ---------------------------------------------------------------- the .wvc, block by block (unpack_cap.c wvc_attach's rules) */
/* sequential byte reader over the .wvc with the WavPack block checksum (16-bit words, csum = csum * 3 + word) */
static struct { long pos; int bn, bi; uint32_t c_now, c_m1; int odd; uint8_t lo; int nock; } R;
static void r_open (long pos) { R.pos = pos; R.bn = R.bi = 0; R.c_now = R.c_m1 = (uint32_t)-1; R.odd = 0; R.nock = 0; }
/* step over n bytes without reading them (an even count, so the word pairing holds); the block checksum can then not be
   checked (nock) */
static void r_skip (uint32_t n) {
    uint32_t inbuf = (uint32_t)(R.bn - R.bi);
    if (n <= inbuf) R.bi += (int)n;
    else { R.pos += (long)(n - inbuf); R.bn = R.bi = 0; }
    R.nock = 1;
}
static int r_byte (void) {
    int v;
    if (R.bi == R.bn) {
        long n = S.wvclen - R.pos; if (n > (long)sizeof S.buf) n = sizeof S.buf;
        if (n <= 0 || !rd_at (S.fc, R.pos, S.buf, n)) return -1;
        R.pos += n; R.bn = (int)n; R.bi = 0;
    }
    v = S.buf[R.bi++];
    if (!R.odd) { R.lo = (uint8_t)v; R.odd = 1; }
    else { R.c_m1 = R.c_now; R.c_now = R.c_now * 3 + R.lo + ((uint32_t)v << 8); R.odd = 0; }
    return v;
}
/* walk one .wvc block (blen bytes from its start): its own checksum (wvc_block_ok), its shaping metadata (applied only when the
   block is good) and where its correction bitstream is */
static int wvc_block (long pos, uint32_t blen, WavpackStream *wps, long *bs_off, uint32_t *bs_len) {
    uint8_t shp[4][16]; uint32_t shl[4]; int nsh = 0, i, k;
    uint32_t bcount, meta_bc, ck = 0;
    long off;
    r_open (pos);
    for (i = 0; i < 32; i++) {                          /* the header (its words count in the checksum) */
        int v = r_byte (); if (v < 0) return 0;
        if (i == 4) ck = (uint32_t)v; else if (i > 4 && i < 8) ck |= (uint32_t)v << (8 * (i - 4));
    }
    if (blen < 32 || ck + 8 > blen || ck + 8 < 32) return 0;
    bcount = ck - 24; off = 32;
    *bs_off = 0; *bs_len = 0;
    while (bcount >= 2) {
        int id = r_byte (), c1 = r_byte (); uint32_t start = (uint32_t)off;
        if (id < 0 || c1 < 0) return 0;
        meta_bc = (uint32_t)c1 << 1; bcount -= 2; off += 2;
        if (id & ID_LARGE) {
            int a, b2;
            if (bcount < 2) return 0;
            a = r_byte (); b2 = r_byte (); if (a < 0 || b2 < 0) return 0;
            meta_bc += ((uint32_t)a << 9) + ((uint32_t)b2 << 17); bcount -= 2; off += 2;
        }
        if (bcount < meta_bc) return 0;
        if ((id & 0x3f) == (ID_OPTIONAL_DATA | 0xf)) {  /* ID_BLOCK_CHECKSUM: the sum of the words before (dp - 2) */
            uint32_t csum = R.c_m1; uint8_t d[4];
            (void)start;
            if ((id & ID_ODD_SIZE) || meta_bc < 2 || meta_bc > 4) return 0;
            for (k = 0; k < (int)meta_bc; k++) { int v = r_byte (); if (v < 0) return 0; d[k] = (uint8_t)v; }
            if (R.nock) ;                               /* the bitstream was stepped over (references): not checked here */
            else if (meta_bc == 4) { if (m2_get32 (d) != csum) return 0; }
            else { csum ^= csum >> 16; if (d[0] != (csum & 0xff) || d[1] != ((csum >> 8) & 0xff)) return 0; }
        } else if ((id & 0x3f) == ID_SHAPING_WEIGHTS && nsh < 4 && meta_bc <= 16) {
            for (k = 0; k < (int)meta_bc; k++) { int v = r_byte (); if (v < 0) return 0; shp[nsh][k] = (uint8_t)v; }
            shl[nsh++] = meta_bc - ((id & ID_ODD_SIZE) ? 1 : 0);
        } else {
            if ((id & 0x3f) == ID_WVC_BITSTREAM && meta_bc && !(id & ID_ODD_SIZE)) {
                *bs_off = pos + off; *bs_len = meta_bc;
                /* references (opts.refs): the bitstream goes from the card to the FPGA by itself, so it is not read here just
                   for the block checksum (the Tang player read every .wvc twice over: 6.8 MB of sector reads through the UART
                   for the 30 s 1024kbps file). A damaged .wvc block then shows in the FPGA's decode check (the
                   block's CRC) instead of being left out here. */
                if (O.refs) { r_skip (meta_bc); bcount -= meta_bc; off += meta_bc; continue; }
            }
            for (k = 0; k < (int)meta_bc; k++) if (r_byte () < 0) return 0;      /* through the checksum */
        }
        bcount -= meta_bc; off += meta_bc;
    }
    if (bcount != 0) return 0;
    for (i = 0; i < nsh; i++)
        if (!read_shaping_info (wps, shp[i], shl[i])) { CLEAR (wps->dc); return -1; }
    return 1;
}
static void wvc_pair (WavpackStream *wps, long *w_off, long *w_len) {
    long pos = S.wvc_scan; uint8_t h[32];
    *w_off = *w_len = 0;
    if (S.fc < 0 || !wps->wphdr.block_samples || !(wps->wphdr.flags & HYBRID_FLAG) || !(wps->wphdr.flags & INITIAL_BLOCK)) return;
    while (pos + 32 <= S.wvclen) {
        uint32_t blen, bidx, bsam, bflags;
        if (!rd_at (S.fc, pos, h, 32)) break;
        if (h[0] != 'w' || h[1] != 'v' || h[2] != 'p' || h[3] != 'k') { pos++; continue; }
        blen = m2_get32 (h + 4) + 8; bidx = m2_get32 (h + 16); bsam = m2_get32 (h + 20); bflags = m2_get32 (h + 24);
        if (blen < 32 || pos + (long)blen > S.wvclen) { pos = S.wvclen; break; }
        if (bidx == wps->wphdr.block_index && bsam == wps->wphdr.block_samples && (bflags & INITIAL_BLOCK)) {
            long bo; uint32_t bl; int r;
            S.wvc_scan = pos + (long)blen;
            if (bflags != wps->wphdr.flags) { S.wvc_bad++; return; }
            r = wvc_block (pos, blen, wps, &bo, &bl);
            if (r <= 0) { S.wvc_bad++; return; }             /* r = -1: bad shaping data (wvc_block has cleared dc) */
            wps->wvc_ok = 1;
            wps->wvc_pay_off = (uint32_t)bo; wps->wvc_pay_len = bl;
            wps->wphdr.crc = m2_get32 (h + 28);
            *w_off = bo; *w_len = bl;
            return;
        }
        if ((int32_t)(bidx - wps->wphdr.block_index) > 0) break;
        pos += (long)blen;
    }
    S.wvc_scan = pos;
}

/* DSD as PCM: the half-band plan the FPGA's decimator runs (dsd_ref.c dsd_pcm_init's rule, without its 32 KB of tables, which
   the device does not need): bits 3:0 stages, 5:4 first stage, 6 DSD256's extra stage; -1 = this output rate is not offered */
static int dsd_plan (uint32_t fs8, uint32_t out_rate) {
    int first, count = 0, pre = 0; uint32_t r;
    if (fs8 == 1411200) { pre = 1; first = 0; fs8 = 705600; }
    else if (fs8 == 705600) first = 0; else if (fs8 == 352800) first = 1; else return -1;
    if (pre && out_rate == 1411200) return -1;
    for (r = fs8; r > out_rate && first + count < 4; r >>= 1) count++;
    if (r != out_rate) return -1;
    return (pre << 6) | (first << 4) | count;
}

/* ---------------------------------------------------------------- play window, gaps */
static void trim_from_seconds (double rate) {
    if (!S.tr_sec) return;
    S.tr_start = (uint32_t)(O.trim_start_s * rate + 0.5);
    S.tr_end = O.trim_len_s > 0 ? S.tr_start + (uint32_t)(O.trim_len_s * rate + 0.5) : 0;
    S.tr_sec = 0;
}
static uint32_t win_clip (uint32_t a, uint32_t n, uint32_t *s0) {
    uint32_t lo = a > S.tr_start ? a : S.tr_start, hi = a + n;
    if (S.tr_end && hi > S.tr_end) hi = S.tr_end;
    *s0 = lo;
    return hi > lo ? hi - lo : 0;
}
static void note_gap (uint32_t at, uint32_t n) {
    size_t l = strlen (S.gaps);
    S.ngap++; S.gap_s += (double)n / (double)S.gap_rate;
    if (S.ngap <= 4 && l < sizeof S.gaps - 24) snprintf (S.gaps + l, sizeof S.gaps - l, "%s%.2f s", l ? ", " : "", (double)at / (double)S.gap_rate);
    else if (S.ngap == 5 && l < sizeof S.gaps - 8) snprintf (S.gaps + l, sizeof S.gaps - l, ", ...");
}

/* ---------------------------------------------------------------- stream head, blocks, silence */
static uint32_t dsd_native_rate (void) { return 2822400u / 32u << (S.dsd_ml - 2); }
static void config (uint8_t *cfg) {
    memset (cfg, 0, 16); cfg[0] = 1; cfg[1] = 1;
    if (S.is_dsd) {
        m2_put32 (cfg + 2, O.dsd_native ? dsd_native_rate () : O.dsd_rate); cfg[6] = O.dsd_native ? 32 : 24; cfg[7] = 2;
        cfg[8] = (uint8_t)(0x04 | (O.dsd_native ? 0x08 : 0)); cfg[9] = (uint8_t)S.dsd_ml; cfg[10] = (uint8_t)S.dsd_n_hb;
    } else {
        m2_put32 (cfg + 2, (uint32_t)S.rate); cfg[6] = (uint8_t)(S.wpc->config.bytes_per_sample * 8); cfg[7] = (uint8_t)S.wpf_cfg;
    }
}
static void header (void) {
    uint8_t cfg[16], ctl[5];
    S.seq = 0;
    emit (M2_T_RESET, NULL, 0, 0);
    config (cfg); emit (M2_T_CONFIG, cfg, 16, 1);
    ctl[0] = M2_C_START; m2_put32 (ctl + 1, 0); emit (M2_T_CONTROL, ctl, 5, 1);
    S.hdr_sent = 1;
}
static void block_frames (const uint8_t *desc, int dlen, long pay_off, long pay_len, long wvc_off, long wvc_len) {
    if (!S.hdr_sent) header ();
    emit (M2_T_BLOCK, desc, dlen, 1);
    S.pay_on = (pay_len > 0 || wvc_len > 0); S.p_off = pay_off; S.p_len = pay_len; S.w_off = wvc_off; S.w_len = wvc_len > 0 ? wvc_len : 0; S.s1 = S.s2 = 0;
}
static int data_size (void) { return O.fixed ? O.datamax : 1 + (int)(m2_rnd32 (&S.rng) % (uint32_t)O.datamax); }
/* opts.refs: one DATA_REF frame for the next piece of file `file` from offset `off`, at most `max` bytes (to the end of its
   fragment on the card): its length, or -1 */
static wvs_map_fn s_map; static void *s_map_ctx;
void wvs_set_mapper (wvs_map_fn map, void *ctx) { s_map = map; s_map_ctx = ctx; }
static long ref_frame (uint8_t *f, int *n, int file, long off, long max) {
    uint8_t pl[M2_DREF_LEN]; uint32_t lba, skip; long run;
    if (!s_map || s_map (s_map_ctx, file, off, &lba, &skip, &run) != 0 || run < 1 || skip > 511) return -1;
    if (run > max) run = max;
    pl[0] = (uint8_t)(file ? 2 : 1); m2_put32 (pl + 1, lba); pl[5] = (uint8_t)skip; pl[6] = (uint8_t)(skip >> 8); m2_put32 (pl + 7, (uint32_t)run);
    *n = m2_frame_encode (f, M2_T_DREF, S.seq++, pl, M2_DREF_LEN);
    return run;
}
/* the current block's next DATA / DATA2 frame: 1 made, 0 none left, -1 read error */
static int pay_frame (uint8_t *f, int *n) {
    uint8_t pl[M2_MAXPL];
    if (!S.pay_on) return 0;
    if (O.refs) {               /* references: the .wv's bytes, then the .wvc's (separate FIFOs: the order between them does not matter) */
        long l;
        if (S.s1 < S.p_len) { if ((l = ref_frame (f, n, 0, S.p_off + S.s1, S.p_len - S.s1)) < 0) return -1; S.s1 += l; return 1; }
        if (S.s2 < S.w_len) { if ((l = ref_frame (f, n, 1, S.w_off + S.s2, S.w_len - S.s2)) < 0) return -1; S.s2 += l; return 1; }
        S.pay_on = 0; return 0;
    }
    if (S.w_len <= 0) {
        int l;
        if (S.s1 >= S.p_len) { S.pay_on = 0; return 0; }
        l = data_size (); if (l > S.p_len - S.s1) l = (int)(S.p_len - S.s1);
        if (!rd_at (S.fp, S.p_off + S.s1, pl, l)) return -1;
        *n = m2_frame_encode (f, M2_T_DATA, S.seq++, pl, (uint16_t)l); S.s1 += l;
        return 1;
    } else {                    /* DATA and DATA2 in proportion to the two lengths (the same order as wv_stream_gen.c) */
        long n1 = S.p_len, n2 = S.w_len; int two, l;
        if (S.s1 >= n1 && S.s2 >= n2) { S.pay_on = 0; return 0; }
        /* (64-bit products, with a 32-bit long, as on Windows, the ESP32 and the BL616, s2 x n1 passes 2^31 in a large
           block with a .wvc and the order came out different from a 64-bit PC's; both orders were valid streams) */
        two = S.s2 < n2 && (S.s1 >= n1 || (int64_t)S.s2 * n1 < (int64_t)S.s1 * n2); l = data_size ();
        if (two) { if (l > n2 - S.s2) l = (int)(n2 - S.s2); if (!rd_at (S.fc, S.w_off + S.s2, pl, l)) return -1; *n = m2_frame_encode (f, M2_T_DATA2, S.seq++, pl, (uint16_t)l); S.s2 += l; }
        else     { if (l > n1 - S.s1) l = (int)(n1 - S.s1); if (!rd_at (S.fp, S.p_off + S.s1, pl, l)) return -1; *n = m2_frame_encode (f, M2_T_DATA, S.seq++, pl, (uint16_t)l); S.s1 += l; }
        return 1;
    }
}
static void silence (uint32_t at, uint32_t n, int mono) {
    while (n > 0) {
        uint32_t m = n > (1u << 24) ? (1u << 24) : n; uint8_t d[24];
        memset (d, 0, sizeof d); m2_put32 (d + 0, at); m2_put32 (d + 4, m); d[20] = 0x51; d[21] = (uint8_t)(mono ? 1 : 0);
        if (!S.hdr_sent) header ();
        emit (M2_T_BLOCK, d, 24, 1);
        rec (at, 0x20, 0, m); S.nrec++;
        at += m; n -= m;
    }
}

/* the decoder state at the start of a block (after unpack_init), packed as stream_decoder.v reads it (wv_desc.c's build_desc) */
static void put16 (uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static int build_desc (WavpackStream *wps, uint32_t flags, uint8_t *d) {
    uint8_t req[99];
    int off = 0, i, j, is_mono, is_false_stereo, is_joint, is_float, is_int32, is_hybrid, is_hbr, is_hbal, shift, i32pv = 0, i32z = 0, i32o = 0, i32d = 0, nt = wps->num_terms;
    int32_t mute_limit, min_value = 0, max_value = 0, min_shifted = 0, max_shifted = 0; signed char fsa = 0;
    is_mono = (flags & MONO_DATA) ? 1 : 0;
    is_hybrid = (flags & HYBRID_FLAG) ? 1 : 0; is_hbr = (flags & HYBRID_BITRATE) ? 1 : 0; is_hbal = (flags & HYBRID_BALANCE) ? 1 : 0;
    is_joint = (flags & JOINT_STEREO) ? 1 : 0; is_false_stereo = (flags & FALSE_STEREO) ? 1 : 0;
    is_float = (flags & FLOAT_DATA) ? 1 : 0; is_int32 = (flags & INT32_DATA) ? 1 : 0;
    mute_limit = (1L << ((flags & MAG_MASK) >> MAG_LSB)) + 2;
    if (is_hybrid && !wps->wvc_ok) mute_limit *= 2;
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
            i32pv = (z + o + du) ? 1 : 0;
        } else
            shift += z + sb + o + du;
        i32z = z; i32o = o; i32d = du;
    }
    if (is_hybrid && wps->wvc_ok) {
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
        fsa = (signed char)fs;
    }
    memset (req, 0, sizeof req);
    req[off++] = 0x01;
    off += 2;
    req[off++] = (uint8_t)(is_mono | (wps->w.holding_one << 1) | (wps->w.holding_zero << 2) | (is_hybrid << 3) |
                           (is_hbr << 4) | (is_hbal << 5) | (is_joint << 6) | (is_false_stereo << 7));
    req[off++] = (uint8_t)wps->wvbits.bc;
    put16 (&req[off], wps->wvbits.sr); off += 2;
    for (i = 0; i < 2; i++) for (j = 0; j < 3; j++) { m2_put32 (&req[off], wps->w.c[i].median[j]); off += 4; }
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
    off += 2;
    req[off++] = (uint8_t)((shift & 0x1f) | (i32pv << 5) | ((wps->wvc_ok ? 1 : 0) << 6) | (is_float << 7));
    m2_put32 (&req[off], (uint32_t)mute_limit); off += 4;
    m2_put32 (&req[off], (uint32_t)min_value); off += 4;
    m2_put32 (&req[off], (uint32_t)max_value); off += 4;
    m2_put32 (&req[off], (uint32_t)min_shifted); off += 4;
    m2_put32 (&req[off], (uint32_t)max_shifted); off += 4;
    m2_put32 (&req[off], (uint32_t)wps->crc); off += 4;
    req[off++] = (uint8_t)fsa;
    req[off++] = (uint8_t)i32z; req[off++] = (uint8_t)i32o; req[off++] = (uint8_t)i32d;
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
    if (wps->wvc_ok) {
        uint8_t *x = d + 120 + 80 * nt;
        memset (x, 0, M5_DESC_WVC_EXT);
        x[0] = (uint8_t)(((flags & CROSS_DECORR) ? 1 : 0) | ((flags & HYBRID_SHAPE) ? 2 : 0) | ((flags & NEW_SHAPING) ? 4 : 0));
        m2_put32 (x + 4, wps->wvc_pay_len);
        m2_put32 (x + 8, (uint32_t)wps->dc.error[0]); m2_put32 (x + 12, (uint32_t)wps->dc.error[1]);
        m2_put32 (x + 16, (uint32_t)wps->dc.shaping_acc[0]); m2_put32 (x + 20, (uint32_t)wps->dc.shaping_acc[1]);
        m2_put32 (x + 24, (uint32_t)wps->dc.shaping_delta[0]); m2_put32 (x + 28, (uint32_t)wps->dc.shaping_delta[1]);
        return 120 + 80 * nt + M5_DESC_WVC_EXT;
    }
    return 120 + 80 * nt;
}

/* ---------------------------------------------------------------- one block per step: 0 = go on, 1 = done (S.rc set on failure) */
static int pcm_step (void) {
    WavpackStream *wps = &S.wpc->stream; dblk_t bb, *b = &bb; uint8_t desc[120 + 80 * 16 + M5_DESC_WVC_EXT + 8]; int dlen, wpf;
    uint32_t w0, wn; long w_off = 0, w_len = 0;
    if (!next_block (b)) return 1;
    if (!b->block_samples || !(b->flags & INITIAL_BLOCK)) return 0;
    if (S.tr_end && b->block_index >= S.tr_end) return 1;
    if (S.nrec > 0 && b->block_index > S.next_idx) {
        uint32_t gap = b->block_index - S.next_idx, s0, ng;
        S.gap_rate = S.rate ? S.rate : 44100;
        if (gap > (uint32_t)(GAP_MAX_S * S.gap_rate)) {
            snprintf (S.msg, sizeof S.msg, "block %d's index jumps %.1f s ahead (damaged header?)", S.ord, (double)gap / (double)S.gap_rate);
            return 1;
        }
        ng = win_clip (S.next_idx, gap, &s0);
        if (ng) { note_gap (s0, ng); if (O.silence) { silence (s0, ng, S.channels == 1); S.frames += ng; } }
    }
    if (S.nrec > 0 && b->block_index < S.next_idx) {
        snprintf (S.msg, sizeof S.msg, "block %d's index goes backwards (damaged file?), stopping there", S.ord);
        return 1;
    }
    if (!b->ok) {
        snprintf (S.msg, sizeof S.msg, "block %d is damaged or truncated", S.ord);
        if (S.nrec == 0) S.rc = 1;
        return 1;
    }
    if (b->block_samples > (1u << 20)) {
        snprintf (S.msg, sizeof S.msg, "block %d has an implausible length (%u samples)", S.ord, b->block_samples);
        if (S.nrec == 0) S.rc = 1;
        return 1;
    }
    S.rdpos = b->hdr_off;
    if (read_next_header (S.wpc->infile, &wps->wphdr) == (uint32_t)-1 || wps->wphdr.block_index != b->block_index || !unpack_init (S.wpc)) {
        snprintf (S.msg, sizeof S.msg, "block %d: its metadata cannot be read", S.ord);
        if (S.nrec == 0) S.rc = 1;
        return 1;
    }
    wvc_pair (wps, &w_off, &w_len);                         /* (the tiny decoder pairs at the end of unpack_init) */
    {
        long dl = wps->wvbits.file ? (long)wps->wvbits.file_bytes : (long)(wps->wvbits.end - wps->wvbits.buf);
        if (dl != b->pay_len) { snprintf (S.msg, sizeof S.msg, "block %d: bitstream length mismatch", S.ord); S.rc = 1; return 1; }
    }
    S.next_idx = b->block_index + b->block_samples;
    wn = win_clip (b->block_index, b->block_samples, &w0);
    S.ord++;
    if (!wn) return 0;
    wpf = (b->flags & MONO_FLAG) ? 1 : 2;
    if (!S.hdr_sent) { S.wpf_cfg = wpf; S.wpf_all = wpf; }
    else if (wpf != S.wpf_all) S.wpf_all = 0;
    dlen = build_desc (wps, b->flags, desc);
    desc[16] = (uint8_t)O.chunk; desc[17] = (uint8_t)(O.chunk >> 8);
    m2_put32 (desc + 0, b->block_index); m2_put32 (desc + 4, b->block_samples); m2_put32 (desc + 12, (uint32_t)b->pay_len);
    m2_put32 (desc + 8, wps->wvc_ok ? wps->wphdr.crc : b->crc);
    {
        uint32_t ws = w0 - b->block_index, we = ws + wn;
        if (ws > 0 || we < b->block_samples) {
            uint32_t keep = we < b->block_samples ? wn : 0;
            desc[18] = (uint8_t)ws; desc[19] = (uint8_t)(ws >> 8); desc[20] = (uint8_t)(ws >> 16);
            desc[21] = (uint8_t)keep; desc[22] = (uint8_t)(keep >> 8); desc[23] = (uint8_t)(keep >> 16);
        }
    }
    block_frames (desc, dlen, b->pay_off, b->pay_len, wps->wvc_ok ? w_off : 0, wps->wvc_ok ? w_len : 0);
    if (wps->wvc_ok) { rec (b->block_index, M5_BD_LOSSLESS, wps->wphdr.crc, b->block_samples); S.wvc_used++; S.wvc_bytes += w_len; }
    else { rec (b->block_index, 0, b->crc, b->block_samples); if (S.fc >= 0) S.wvc_lossy++; }
    S.nrec++;
    S.frames += wn;
    return 0;
}

static void dsd_count (uint32_t bytes) {
    uint64_t before = S.dsd_in, after = S.dsd_in + bytes; int stages = (S.dsd_n_hb & 15) + ((S.dsd_n_hb >> 6) & 1);
    S.dsd_in = after;
    if (O.dsd_native) return;
    S.frames += (long)((after >> stages) - (before >> stages));
}
static int dsd_step (void) {
    dblk_t bb, *b = &bb; uint8_t desc[32], d2[2]; int mode, ml, dlen = 24; uint32_t w0, wn;
    if (!next_block (b)) return 1;
    if (!b->block_samples || !(b->flags & INITIAL_BLOCK)) return 0;
    if (!b->ok || !b->dsd_len) { snprintf (S.msg, sizeof S.msg, "block %d is damaged or truncated", S.nrec); if (S.nrec == 0) S.rc = 1; return 1; }
    if (b->block_samples > (1u << 20)) { snprintf (S.msg, sizeof S.msg, "block %d has an implausible length (%u samples)", S.nrec, b->block_samples); if (S.nrec == 0) S.rc = 1; return 1; }
    if (!rd_at (S.fp, b->dsd_off, d2, b->dsd_len >= 2 ? 2 : 1)) { snprintf (S.msg, sizeof S.msg, "read error"); S.rc = 2; return 1; }
    ml = d2[0] <= 31 ? d2[0] : -1;
    mode = (b->dsd_len >= 2 && ml >= 0) ? d2[1] : -1;
    if (S.dsd_ml < 0) {
        uint32_t fs8 = 88200u << (ml >= 0 && ml < 8 ? ml : 0); int plan = O.dsd_native ? 0 : dsd_plan (fs8, O.dsd_rate);
        unsigned rc = (unsigned)((b->flags & SRATE_MASK) >> SRATE_LSB);
        if (rc != 12 || ml < 2 || ml > 4) {
            if (rc == 12 && ml >= 0 && ml < 8) snprintf (S.msg, sizeof S.msg, "DSD%u not supported (DSD64, DSD128 and DSD256 are)", 16u << ml);
            else snprintf (S.msg, sizeof S.msg, "DSD rate not supported (rate code %u, multiplier 2^%d; DSD64, DSD128 and DSD256 are)", rc, ml);
            S.rc = 2; return 1;
        }
        if (!O.dsd_native && plan < 0) {
            snprintf (S.msg, sizeof S.msg, "PCM rate %u not available for DSD%u (choose 44100, 88200 or 176400)", O.dsd_rate, fs8 * 8 / 44100);
            S.rc = 2; return 1;
        }
        S.dsd_ml = ml; S.dsd_n_hb = plan;
        S.rate = O.dsd_native ? (long)dsd_native_rate () : (long)O.dsd_rate; S.bits = O.dsd_native ? 32 : 24;
        trim_from_seconds ((double)(352800L << (ml - 2)));
        if ((S.tr_end && b->block_index >= S.tr_end) || !win_clip (b->block_index, b->block_samples, &w0)) { S.next_idx = b->block_index + b->block_samples; return 0; }
    } else {
        if (S.tr_end && b->block_index >= S.tr_end) return 1;
        if (!win_clip (b->block_index, b->block_samples, &w0)) { S.next_idx = b->block_index + b->block_samples; return 0; }
    }
    if (S.nrec > 0 && b->block_index > S.next_idx) {
        uint32_t gap = b->block_index - S.next_idx, s0, ng;
        S.gap_rate = 352800L << (S.dsd_ml - 2);
        if (gap > (uint32_t)(GAP_MAX_S * S.gap_rate)) { snprintf (S.msg, sizeof S.msg, "block %d's index jumps %.1f s ahead (damaged header?)", S.nrec, (double)gap / (double)S.gap_rate); return 1; }
        ng = win_clip (S.next_idx, gap, &s0);
        if (ng) note_gap (s0, ng);
        if (O.silence && ng) { silence (s0, ng, 0); dsd_count (ng); }
    }
    S.next_idx = b->block_index + b->block_samples;
    if (mode >= 0 && mode < 4) S.dsd_modes[mode]++;
    wn = win_clip (b->block_index, b->block_samples, &w0);
    memset (desc, 0, sizeof desc);
    m2_put32 (desc + 0, b->block_index); m2_put32 (desc + 4, b->block_samples); m2_put32 (desc + 8, b->crc); m2_put32 (desc + 12, (uint32_t)b->dsd_len);
    desc[20] = 0xD5; desc[21] = (uint8_t)((b->flags & (MONO_FLAG | FALSE_STEREO)) ? 1 : 0); desc[22] = (uint8_t)mode; desc[23] = (uint8_t)ml;
    {
        uint32_t ws = w0 - b->block_index;
        if (ws > 0 || wn < b->block_samples) { dlen = 32; m2_put32 (desc + 24, ws); m2_put32 (desc + 28, ws + wn < b->block_samples ? wn : 0); }
    }
    block_frames (desc, dlen, b->dsd_off, b->dsd_len, 0, 0);
    rec (b->block_index, 0, b->crc, b->block_samples); S.nrec++;
    dsd_count (wn);
    return 0;
}

static int finish (void) {
    uint8_t ctl[5];
    if (S.rc) return S.rc;
    if (S.nrec == 0) { if (!S.msg[0]) snprintf (S.msg, sizeof S.msg, "no playable blocks"); return 1; }
    if (S.is_dsd) { if (O.dsd_native) S.frames = (long)((S.dsd_in + 3) / 4); }
    else if (S.wpf_all != S.wpf_cfg) { snprintf (S.msg, sizeof S.msg, "the blocks disagree on mono / stereo (not supported without decoding)"); return 1; }
    if (!S.hdr_sent) header ();
    ctl[0] = M2_C_END; m2_put32 (ctl + 1, 0); emit (M2_T_CONTROL, ctl, 5, 1);
    return 0;
}

/* ---------------------------------------------------------------- API */
void wvs_seq_add (uint16_t k) { S.seq = (uint16_t)(S.seq + k); }
void wvs_close (void) {
    if (S.fp >= 0) FD_CLOSE (S.fp);
    if (S.fc >= 0) FD_CLOSE (S.fc);
    S.fp = S.fc = -1;
    FC[0].f = FC[1].f = -1;
}
int wvs_open (const char *path, const wvs_opts_t *o, wvs_record_fn recfn, void *rec_ctx, char *msg, int msglen) {
    char err[80]; int k; dblk_t b0;
    wvs_close ();
    memset (&S, 0, sizeof S); S.fp = S.fc = -1;
    if (o) O = *o; else wvs_default_opts (&O);
    if (O.datamax <= 0 || O.datamax > M2_MAXPL) O.datamax = 512;
    if (O.chunk <= 0 || O.chunk >= 65536) O.chunk = 512;
    s_rec = recfn; s_rec_ctx = rec_ctx;
    S.dsd_ml = -1; S.tr_sec = (O.trim_start_s > 0 || O.trim_len_s > 0);
    S.rng.s = (O.seed ? O.seed : 1UL) * 0x9E3779B97F4A7C15ULL + 99;
    for (k = 0; k < 8; k++) m2_rnd32 (&S.rng);
    S.fp = FD_OPEN (path);
    if (S.fp < 0) { snprintf (msg, (size_t)msglen, "cannot open %s", path); return 2; }
    cache_attach (0, S.fp);
    S.flen = FD_SIZE (S.fp);
    /* the first block: version, DSD or PCM, total length (later blocks are found as the stream is built) */
    if (!next_block (&b0)) { snprintf (msg, (size_t)msglen, "%s: no WavPack blocks found (not a .wv file?)", path); wvs_close (); return 2; }
    S.scan = 0;
    if (S.version < 0x402 || S.version > 0x410) {
        snprintf (msg, (size_t)msglen, "%s: WavPack stream version 0x%X (%s): not supported by this decoder (it reads versions 4.0 and later)", path,
                  (unsigned)S.version, S.version < 0x402 ? "a WavPack 1-3 file, before 4.0" : "newer than this decoder");
        wvs_close (); return 2;
    }
    { uint8_t h[32]; if (rd_at (S.fp, b0.hdr_off, h, 32)) S.total_samples = m2_get32 (h + 12); }
    if (b0.flags & 0x80000000u) { S.is_dsd = 1; S.channels = (b0.flags & MONO_FLAG) ? 1 : 2; return 0; }
    S.rdpos = 0;
    S.wpc = WavpackOpenFileInput (rd, err);
    if (!S.wpc) { snprintf (msg, (size_t)msglen, "%s: %s", path, err); wvs_close (); return 2; }
    if ((S.wpc->stream.wphdr.flags & SRATE_MASK) == SRATE_MASK && S.custom_rate) S.wpc->config.sample_rate = S.custom_rate;
    S.rate = (long)S.wpc->config.sample_rate; S.bits = S.wpc->config.bytes_per_sample * 8; S.channels = S.wpc->config.num_channels;
    S.hybrid = (S.wpc->stream.wphdr.flags & HYBRID_FLAG) ? 1 : 0; S.is_float = (S.wpc->stream.wphdr.flags & FLOAT_DATA) ? 1 : 0;
    trim_from_seconds (S.rate ? (double)S.rate : 44100.0);
    if (O.wvc && S.hybrid) {
        char cn[1040];
        snprintf (cn, sizeof cn, "%sc", path);
        if ((S.fc = FD_OPEN (cn)) >= 0) { cache_attach (1, S.fc); S.wvclen = FD_SIZE (S.fc); }
    }
    return 0;
}
int wvs_next (uint8_t *frame) {
    int n = 0, r;
    for (;;) {
        if (S.rc && !S.done) S.done = 1;
        if ((n = qget (frame)) > 0) return n;
        if (S.finished) return 0;
        r = pay_frame (frame, &n);
        if (r < 0) { snprintf (S.msg, sizeof S.msg, "read error"); S.rc = 2; S.finished = 1; return -2; }
        if (r > 0) return n;
        if (!S.done) {
            if (S.is_dsd ? dsd_step () : pcm_step ()) S.done = 1;
            continue;
        }
        r = finish ();
        S.finished = 1;
        if (r) { if (!S.msg[0]) snprintf (S.msg, sizeof S.msg, "the stream could not be built"); return -r; }
    }
}
void wvs_info (wvs_info_t *i) {
    memset (i, 0, sizeof *i);
    i->rate = S.rate; i->bits = S.bits; i->channels = S.channels; i->hybrid = S.hybrid; i->is_float = S.is_float;
    i->is_dsd = S.is_dsd; i->dsd_mult_log2 = S.dsd_ml; i->dsd_native = O.dsd_native; i->wpf = S.is_dsd ? 2 : S.wpf_cfg;
    i->frames = S.frames; i->total_samples = S.total_samples;
    i->wvc = S.fc >= 0; i->wvc_used = S.wvc_used; i->wvc_lossy = S.wvc_lossy; i->wvc_bad = S.wvc_bad; i->wvc_bytes = S.wvc_bytes;
    i->ngap = S.ngap; i->gap_sil = O.silence; i->gap_s = S.gap_s; memcpy (i->gaps, S.gaps, sizeof i->gaps);
    memcpy (i->dsd_modes, S.dsd_modes, sizeof i->dsd_modes); i->nrec = S.nrec;
}
const char *wvs_message (void) { return S.msg; }
