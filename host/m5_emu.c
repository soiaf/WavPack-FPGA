// SPDX-License-Identifier: BSD-3-Clause
/* m5_emu.c -- software M5 board on a pseudo terminal (POSIX only), for testing m5_host without hardware.
 *   host/build_host.sh (Linux; builds this with the other PC tools into the repository root)
 *   ./m5_emu [--dsd-native] [--dsd-rate N] [--start-s S] [--length-s L] [--rate B] [--speed X] [--chunk N] [--caps HEX] [--bad-hdr K] [--bad-copy K] FILE.wv [FILE.wv ...]
 *      prints the pty path; then run  ./m5_host <path> FILE.wv ... --baud 12   with the same files and DSD options.
 * Downlink: the M2 reference model (m2_fpga_model.h: frame acceptance, FIFO and descriptor credits), with a "decoder" that takes
 * compressed bytes at --rate bytes/s (default 3 MB/s, faster than the 12 Mbaud link). When a block's payload has been taken it
 * sends that block's BLOCK_DONE: index / flags / CRC / frames as the C reference expects them (the emulator runs the same
 * generator on the same file), and the M5 diagnostics computed from what it received (header CRC, first-chunk copy CRC; DSD
 * blocks report none, as the RTL does). STATUS (80 bytes, capabilities FF) every 6.7 ms: the playback fields advance at --speed
 * times real time; the decoder and consumer CRCs are computed from the expected output words of the blocks done (running across
 * the tracks of a segment), and the buffer CRC from the bytes taken. Gapless segments: a RESET starts a segment; each
 * CONFIG in it starts a track, and the track's file is recognised by its first block descriptor, so the emulator follows whatever
 * grouping (and track skips) the host chooses. --bad-hdr K / --bad-copy K corrupt block K's header / copy CRC (negative tests:
 * m5_host must report the damage and FAIL).
 * Correction files: capabilities 1FF (bit 8: FIFO 2); DATA2 frames go to the model's second FIFO, a block whose
 * descriptor has the correction extension is done once its main and its correction bytes have both been taken, and the 96-byte
 * STATUS reports consumed2 / fifo2_fill / data2_crc / buf2_crc. --caps FF emulates a bitstream without it (m5_host then plays lossy).
 * Protocol trace (docs/wavpack_fpga_reference.md chapter 5): --trace FILE writes one line per frame in each direction
 * (time in ms, direction, type, seq, length, the decoded fields) and, for each frame received, what the receiver did with it
 * (accepted, dropped for its sequence number or for lack of room, bad CRC, RESET). Downlink frames are parsed by an independent
 * parser (m2_rxp_step) on the bytes as received; uplink frames are logged as they start to go out. --corrupt N flips one payload
 * byte of the Nth downlink frame (0-based) as if the line had damaged it, to show the recovery (bad CRC, STATUS, go-back-N).
 */
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <signal.h>
#include "m2_proto.h"
#include "m2_fpga_model.h"
#include "m2_serial.h"
#include "wvgen.h"           /* common/c (include path) */

static volatile int g_stop = 0;
static uint32_t g_caps = 0x1FFu;  /* STATUS capabilities (--caps HEX: e.g. 7F = a 37.5 MHz bitstream without DSD256; FF = no correction files) */
static void on_sig(int s) { (void)s; g_stop = 1; }

/* ---------------- --trace ---------------- */
static FILE *g_tr; static int64_t g_t0 = -1; static m2_rxp_t g_trx; static long g_dnf = 0, g_corrupt = -1;
static const char *tr_name(int t) {
    switch (t) {
    case M2_T_CONFIG: return "CONFIG"; case M2_T_BLOCK: return "BLOCK"; case M2_T_DATA: return "DATA"; case M2_T_CONTROL: return "CONTROL";
    case M2_T_PING: return "PING"; case M2_T_RESET: return "RESET"; case M2_T_DATA2: return "DATA2";
    case 0x81: return "STATUS"; case 0x82: return "BLOCK_DONE"; case 0x83: return "SAMPLES"; default: return "?";
    }
}
static void tr_fields(FILE *o, int type, const uint8_t *p, int len) {
    static const char *cmd[] = { "?", "START", "PAUSE", "RESUME", "FLUSH", "END", "SET_VOLUME" };
    if (type == M2_T_CONFIG && len >= 11)
        fprintf(o, "rate %u, %u bits, %u ch, flags %02x, mode %02x", m2_get32(p + 2), p[6], p[7], p[8], p[1]);
    else if (type == M2_T_RESET && len >= 8)
        fprintf(o, "preload consumed %u, descs %u%s", m2_get32(p), m2_get32(p + 4), len >= 12 ? (m2_get32(p + 8) ? ", consumed2 set" : ", consumed2 0") : "");
    else if (type == M2_T_CONTROL && len >= 5)
        fprintf(o, "%s arg %u", p[0] == M2_C_SETRATE ? "SET_RATE" : p[0] < 7 ? cmd[p[0]] : "?", m2_get32(p + 1));
    else if (type == M2_T_BLOCK && len >= 18)
        fprintf(o, "index %u: %u frames, payload %u bytes, %u frames/chunk, %d terms, WavPack CRC %08x", m2_get32(p), m2_get32(p + 4),
                m2_get32(p + 12), m2_get16(p + 16), len >= 120 ? (p[88] & 31) : 0, m2_get32(p + 8));
    else if (type == M2_T_DATA || type == M2_T_DATA2)
        fprintf(o, "%d compressed bytes", len);
    else if (type == 0x81 && len >= 76) {
        static const char *stn[] = { "idle", "running", "paused", "ended" };
        fprintf(o, "expected_seq %u, dropped %u, state %s, consumed %u, descs %u, fifo %u, ok %u, bad %u, drop_seq %u, drop_ovf %u, "
                   "pushed %u, played %u, flags %02x, caps %x",
                m2_get16(p), p[2] & 1, p[11] < 4 ? stn[p[11]] : "?", m2_get32(p + 3), m2_get32(p + 7), m2_get32(p + 12), m2_get32(p + 24),
                m2_get32(p + 28), m2_get32(p + 32), m2_get32(p + 36), m2_get32(p + 60), m2_get32(p + 40), p[56], m2_get32(p + 72));
    } else if (type == 0x82 && len >= 16)
        fprintf(o, "index %u: flags %02x, output CRC %08x, %u frames", m2_get32(p), m2_get32(p + 4), m2_get32(p + 8), m2_get32(p + 12));
}
static void tr_line(int64_t t, int up, int type, int seq, int len, const uint8_t *pl) {
    if (!g_tr) return;
    if (g_t0 < 0) g_t0 = t;
    fprintf(g_tr, "%9.3f %s %-10s seq %5d len %4d  ", (double)(t - g_t0) / 1000.0, up ? "FPGA->PC" : "PC->FPGA", tr_name(type), seq, len);
    tr_fields(g_tr, type, pl, len);
    fputc('\n', g_tr);
}

typedef struct { wvgen_result_t r; uint8_t *fb; int fblen; long *bw0; } ecase_t;   /* result (with the output words), first BLOCK payload, word offset per block */
typedef struct { uint32_t pay, pay2; uint32_t hcrc, ccrc; long cc_left; int pcm; } rblk_t;   /* blocks as received (pay2: correction bytes) */
typedef struct { const uint32_t *x; int fi; long w0, nw; } xblk_t;                      /* the segment's expected blocks */
static uint8_t *txq; static long txh = 0, txt = 0, txcap = 0;
static uint8_t *sq_; static long sqh = 0, sqt = 0, sqcap = 0;      /* STATUS queue: has priority at frame boundaries, like the arbiter */
static void q_put(uint8_t **q, long *h, long *t, long *cap, const uint8_t *d, long n) {
    if (*h == *t) *h = *t = 0;
    if (*t + n > *cap) { *cap = (*t + n) * 2 + 4096; *q = (uint8_t *)realloc(*q, (size_t)*cap); }
    memcpy(*q + *t, d, (size_t)n); *t += n;
}

/* a file's first BLOCK payload (to recognise which file a track is) and each block's first output word */
static void prep_file(ecase_t *c) {
    m2_rxp_t rx; m2_frame_t fr; long i, w = 0; int b, wpf = c->r.wpf ? (int)c->r.wpf : 2;
    memset(&rx, 0, sizeof rx);
    for (i = 0; i < c->r.slen; i++) if (m2_rxp_step(&rx, c->r.stream[i], &fr) == 1 && fr.type == M2_T_BLOCK) {
        c->fb = (uint8_t *)malloc(fr.len ? fr.len : 1); memcpy(c->fb, fr.pl, fr.len); c->fblen = fr.len; break;
    }
    c->bw0 = (long *)calloc((size_t)c->r.nblk + 1, sizeof(long));
    for (b = 0; b < c->r.nblk; b++) { c->bw0[b] = w; w += (long)c->r.blk[4 * b + 3] * wpf; }
    c->bw0[c->r.nblk] = w;
    if (w != c->r.nout && !c->r.is_dsd) fprintf(stderr, "m5_emu: note: block frames x %d = %ld words, the file has %ld (CRCs will not match)\n", wpf, w, c->r.nout);
}
static int find_file(ecase_t *cs, int ncs, int from, const uint8_t *d, int len) {
    int k;
    for (k = from; k < ncs; k++) if (cs[k].fb && cs[k].fblen == len && !memcmp(cs[k].fb, d, (size_t)len)) return k;
    return -1;
}

int main(int argc, char **argv) {
    static ecase_t cs[1024]; int ncs = 0, i, native = 0, bad_hdr = -1, bad_copy = -1, no_wvc = 0; uint32_t drate = 44100; double rate = 3e6, speed = 20, st_s = 0, len_s = 0;
    static fpga_t f;
    static rblk_t *rb; long nrb = 0, rbcap = 0, rcur = -1;
    static xblk_t *xb; long nxb = 0, xbcap = 0;
    int fd; int64_t next_status, last_cons, t, t_play = 0, t_last_st;
    int inframe = 0, src = 0; long left = 0;
    int nbd = 0, nbad = 0, cfg_seen = 0, refused = 0, new_track = 0; long bd_seq = 0; uint32_t cbase = 0, dbase = 0, cbase2 = 0; int64_t cum = 0, cum2 = 0;
    int seg_first = -1, seg_last = -1, ntracks = 0;
    double pushed = 0, played = 0, seg_frames = 0; uint8_t cfg[16]; uint32_t crc_d = 0xFFFFFFFFu, crc_c = 0xFFFFFFFFu;
    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--dsd-native")) native = 1;
        else if (!strcmp(argv[i], "--dsd-rate") && i + 1 < argc) drate = (uint32_t)atol(argv[++i]);
        else if (!strcmp(argv[i], "--rate") && i + 1 < argc) rate = atof(argv[++i]);
        else if (!strcmp(argv[i], "--speed") && i + 1 < argc) speed = atof(argv[++i]);
        else if (!strcmp(argv[i], "--bad-hdr") && i + 1 < argc) bad_hdr = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--caps") && i + 1 < argc) g_caps = (uint32_t)strtoul(argv[++i], NULL, 16);
        else if (!strcmp(argv[i], "--chunk") && i + 1 < argc) wvgen_set_chunk(atoi(argv[++i]));     /* as m5_host --chunk: expected retry flags */
        else if (!strcmp(argv[i], "--start-s") && i + 1 < argc) { st_s = atof(argv[++i]); wvgen_set_trim(st_s, len_s); }
        else if (!strcmp(argv[i], "--length-s") && i + 1 < argc) { len_s = atof(argv[++i]); wvgen_set_trim(st_s, len_s); }
        else if (!strcmp(argv[i], "--bad-copy") && i + 1 < argc) bad_copy = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--no-wvc")) no_wvc = 1;                  /* as m5_host --no-wvc */
        else if (!strcmp(argv[i], "--trace") && i + 1 < argc) { g_tr = fopen(argv[++i], "w"); if (!g_tr) { perror(argv[i]); return 1; } }
        else if (!strcmp(argv[i], "--corrupt") && i + 1 < argc) g_corrupt = atol(argv[++i]);
        else if (ncs < 1024) {
            wvgen_set_dsd(drate, native);
            wvgen_set_wvc(!no_wvc && (g_caps & 0x100u));                    /* as m5_host: correction files with capability bit 8 */
            if (wvgen_file2(argv[i], 512, 1, 1, &cs[ncs].r)) { fprintf(stderr, "m5_emu: %s: %s (not used)\n", argv[i], cs[ncs].r.msg); continue; }
            prep_file(&cs[ncs]); free(cs[ncs].r.stream); cs[ncs].r.stream = NULL;
            fprintf(stderr, "m5_emu: %s: %d blocks, %ld frames expected\n", argv[i], cs[ncs].r.nblk, cs[ncs].r.frames);
            ncs++;
        }
    }
    if (!ncs) { fprintf(stderr, "usage: m5_emu [--dsd-native] [--dsd-rate N] [--start-s S] [--length-s L] [--rate B] [--speed X] [--bad-hdr K] [--bad-copy K] FILE.wv...\n"); return 2; }
    fd = posix_openpt(O_RDWR | O_NOCTTY);
    if (fd < 0 || grantpt(fd) || unlockpt(fd)) { perror("pty"); return 1; }
    fcntl(fd, F_SETFL, O_NONBLOCK);
    { struct termios tio; if (tcgetattr(fd, &tio) == 0) { cfmakeraw(&tio); tcsetattr(fd, TCSANOW, &tio); } }
    printf("%s\n", ptsname(fd)); fflush(stdout);
    signal(SIGINT, on_sig); signal(SIGTERM, on_sig);
    fpga_init(&f, 4000000 + 65536, 32, 750000);
    t = m2_now_us(); next_status = t + 6700; last_cons = t; t_last_st = t;
    memset(cfg, 0, sizeof cfg);
    while (!g_stop) {
        if (g_tr) fflush(g_tr);
        uint8_t buf[4096]; int busy = 0, n, k;
        t = m2_now_us();
        n = (int)read(fd, buf, sizeof buf);
        for (k = 0; k < n; k++) {
            uint32_t fo = f.frames_ok; long nres = f.resets; int pst = f.st;
            uint32_t fb0 = f.frames_bad, ds0 = f.drop_seq, do0 = f.drop_ovf; uint16_t es0 = f.expected_seq;
            if (g_corrupt >= 0 && g_dnf == g_corrupt && g_trx.st == 2 && g_trx.n == 8) buf[k] ^= 0x10;   /* --corrupt: one payload bit */
            fpga_rx(&f, t * 25, buf[k]); busy = 1;
            if (g_tr) {
                m2_frame_t tf = { 0, 0, 0, NULL }; int r = m2_rxp_step(&g_trx, buf[k], &tf);
                if (r == 1) tr_line(t, 0, tf.type, tf.seq, tf.len, tf.pl);
                else if (r == -1) fprintf(g_tr, "%9.3f PC->FPGA %-10s seq %5d len %4d  (CRC does not match: damaged on the line)\n",
                                          (double)(t - (g_t0 < 0 ? t : g_t0)) / 1000.0, tr_name(g_trx.bad_hdr[1]), m2_get16(g_trx.bad_hdr + 2), m2_get16(g_trx.bad_hdr + 4));
                if (r) {
                    g_dnf++;
                    if (f.resets != nres) fprintf(g_tr, "%23s-> RESET accepted: expected_seq = %u, counters preloaded, queues emptied\n", "", f.expected_seq);
                    else if (f.frames_bad != fb0) fprintf(g_tr, "%23s-> rejected: bad CRC (frames_bad %u); a STATUS with the dropped flag follows\n", "", f.frames_bad);
                    else if (f.drop_seq != ds0) fprintf(g_tr, "%23s-> dropped: seq %u is not the expected %u (drop_seq %u)\n", "", tf.seq, f.expected_seq, f.drop_seq);
                    else if (f.drop_ovf != do0) fprintf(g_tr, "%23s-> dropped: no room (drop_ovf %u)\n", "", f.drop_ovf);
                    else if (f.frames_ok != fo && f.expected_seq != es0) fprintf(g_tr, "%23s-> accepted; expected_seq now %u\n", "", f.expected_seq);
                    else if (f.frames_ok != fo) fprintf(g_tr, "%23s-> answered with a STATUS (no sequence number used)\n", "");
                }
            }
            if (pst == 8 && f.resets != nres) {      /* a RESET was accepted: a new segment (frames_bad is cleared by it, so it cannot tell) */
                if (ntracks) fprintf(stderr, "m5_emu: segment of %d track(s) ended (files %d..%d)\n", ntracks, seg_first, seg_last);
                nbd = 0; nbad = 0; bd_seq = 0; cbase = f.consumed; dbase = f.descs; cbase2 = f.consumed2; cum = 0; cum2 = 0; nrb = 0; rcur = -1; cfg_seen = 0; refused = 0;
                pushed = played = 0; t_play = 0; nxb = 0; seg_frames = 0; crc_d = crc_c = 0xFFFFFFFFu; ntracks = 0; new_track = 0;
                if (inframe) { if (src == 2) { txt = txh + left; sqh = sqt = 0; } else { sqt = sqh + left; txh = txt = 0; } } else { txh = txt = 0; sqh = sqt = 0; }
            } else if (pst == 8 && f.frames_ok == fo + 1) {          /* a frame was accepted */
                if (f.ftype == M2_T_CONFIG) {                         /* each track starts with its CONFIG */
                    if (!cfg_seen) { memcpy(cfg, f.pl, 16); refused = (cfg[8] & 3) || cfg[7] == 0 || cfg[7] > 2; }
                    else if (memcmp(cfg, f.pl, 16)) fprintf(stderr, "m5_emu: WARNING: a track's CONFIG differs from the segment's\n");
                    cfg_seen = 1; new_track = 1;
                }
                if (f.ftype == M2_T_BLOCK) {
                    const uint8_t *d = f.dq[(f.dq_t + f.dq_max - 1) % f.dq_max]; int len = f.dq_len[(f.dq_t + f.dq_max - 1) % f.dq_max], j;
                    rblk_t *b;
                    if (new_track) {                                  /* which file is this track? (its first block) */
                        int fi = find_file(cs, ncs, seg_last + 1, d, len);
                        if (fi < 0) fi = find_file(cs, ncs, seg_first + 1, d, len);
                        if (fi < 0) fi = find_file(cs, ncs, 0, d, len);
                        if (fi < 0) { fprintf(stderr, "m5_emu: a track that matches none of the files\n"); fi = seg_last + 1 < ncs ? seg_last + 1 : 0; }
                        if (!ntracks) seg_first = fi;
                        seg_last = fi; ntracks++; new_track = 0;
                        fprintf(stderr, "m5_emu: track %d of the segment: file %d\n", ntracks, fi);
                        if (nxb + cs[fi].r.nblk > xbcap) { xbcap = (nxb + cs[fi].r.nblk) * 2; xb = (xblk_t *)realloc(xb, (size_t)xbcap * sizeof *xb); }
                        for (j = 0; j < cs[fi].r.nblk; j++) {
                            xb[nxb].x = &cs[fi].r.blk[4 * j]; xb[nxb].fi = fi; xb[nxb].w0 = cs[fi].bw0[j]; xb[nxb].nw = cs[fi].bw0[j + 1] - cs[fi].bw0[j]; nxb++;
                        }
                        seg_frames += (double)cs[fi].r.frames;
                    }
                    if (nrb == rbcap) { rbcap = rbcap ? rbcap * 2 : 1024; rb = (rblk_t *)realloc(rb, (size_t)rbcap * sizeof *rb); }
                    b = &rb[nrb]; memset(b, 0, sizeof *b);
                    b->pay = len >= 16 ? m2_get32(d + 12) : 0;
                    if (len >= 120) {        /* what stream_decoder loads: 120 + 80 x nterms bytes */
                        int nt = d[88] & 31, hn = 120 + 80 * nt;
                        if (nt > 16 || hn > len) hn = 120;      /* nt 0: no terms, the extension still follows */
                        else if ((d[91] & 0x40) && hn + 32 <= len) { b->pay2 = m2_get32(d + hn + 4); hn += 32; }   /* the correction extension */
                        b->hcrc = 0xFFFFFFFFu; for (j = 0; j < hn; j++) b->hcrc = m2_crc32_update(b->hcrc, d[j]);
                        b->pcm = 1; b->ccrc = 0xFFFFFFFFu; b->cc_left = b->pay > 4096 ? 4096 : b->pay;
                    }
                    rcur = nrb++;
                }
                if (f.ftype == M2_T_DATA && rcur >= 0) {            /* the first chunk's bytes of the PCM block they belong to */
                    rblk_t *b = &rb[rcur]; int j;
                    for (j = 0; j < f.stage_n && b->cc_left > 0; j++, b->cc_left--) b->ccrc = m2_crc32_update(b->ccrc, f.stage[j]);
                }
            }
        }
        if (last_cons < t) { if (!refused) fpga_consume(&f, rate * (double)(t - last_cons) / 1e6); last_cons = t; }
        /* a block is done once its payload has been taken: its BLOCK_DONE, and its output words into the running CRCs */
        while (nbd < nrb && nbd < nxb && (uint32_t)(f.descs - dbase) > (uint32_t)nbd && (int64_t)(uint32_t)(f.consumed - cbase) >= cum + rb[nbd].pay &&
               (int64_t)(uint32_t)(f.consumed2 - cbase2) >= cum2 + rb[nbd].pay2) {
            uint8_t fr[8 + 64], pl[32]; int len; const xblk_t *xe = &xb[nbd]; const uint32_t *x = xe->x; const wvgen_result_t *r = &cs[xe->fi].r;
            rblk_t *b = &rb[nbd]; long w; int sh = r->bits >= 32 ? 0 : 32 - (int)r->bits, mono = !r->is_dsd && r->wpf == 1, q;
            cum += b->pay; cum2 += b->pay2;
            for (w = xe->w0; w < xe->w0 + xe->nw && w < r->nout; w++) {
                uint32_t v = r->out[w], lj = v << sh;
                for (q = 0; q < 4; q++) crc_d = m2_crc32_update(crc_d, (uint8_t)(v >> (8 * q)));
                for (q = 0; q < 4; q++) crc_c = m2_crc32_update(crc_c, (uint8_t)(lj >> (8 * q)));
                if (mono) for (q = 0; q < 4; q++) crc_c = m2_crc32_update(crc_c, (uint8_t)(lj >> (8 * q)));
            }
            m2_put32(pl, x[0]); m2_put32(pl + 4, x[1]); m2_put32(pl + 8, x[2]); m2_put32(pl + 12, x[3]);
            if (b->pcm) {
                m2_put32(pl + 16, b->hcrc ^ (nbd == bad_hdr ? 0x00010000u : 0));
                m2_put32(pl + 20, (x[1] & 4) ? 0u : 0xFFFFFFFFu); m2_put32(pl + 24, 0);
                m2_put32(pl + 28, b->ccrc ^ (nbd == bad_copy ? 0x00000100u : 0));
            } else { m2_put32(pl + 16, 0); m2_put32(pl + 20, 0xFFFFFFFFu); m2_put32(pl + 24, 0); m2_put32(pl + 28, 0); }
            if ((x[1] & ~0x80u) != 0 && x[1] != 0x20) nbad++;
            len = m2_frame_encode(fr, 0x82, (uint16_t)bd_seq++, pl, 32);
            q_put(&txq, &txh, &txt, &txcap, fr, len);
            pushed += x[3]; if (!t_play) t_play = t;
            nbd++;
        }
        {   /* playback: the consumer plays what was pushed, speed x real time */
            int all = f.ended && nbd >= nxb && ntracks > 0;
            if (pushed > seg_frames) pushed = seg_frames;
            if (f.status_req || t >= next_status) {
                m2_status_t st; uint8_t pl[96], fr[8 + 96 + 4]; int done, flags, slen = (g_caps & 0x100u) ? 96 : 80;
                if (t_play && !refused && cfg_seen) {
                    double r = (double)m2_get32(cfg + 2); if (r <= 0) r = 44100;
                    played += r * speed * (double)(t - t_last_st) / 1e6;
                    if (played > pushed) played = pushed;
                }
                done = all && played >= seg_frames;
                memset(&st, 0, sizeof st);
                st.expected_seq = f.expected_seq; st.flags = (uint8_t)((f.dropped ? 1 : 0) | 0x10); st.consumed = f.consumed; st.descs = f.descs;
                st.state = f.ended ? 3 : f.paused ? 2 : f.running ? 1 : 0; st.fifo_fill = (uint32_t)f.fifo_n;
                st.data_crc = crc_d; st.desc_crc = ((uint32_t)nbad << 16) | (uint32_t)nbd; st.frames_ok = f.frames_ok; st.frames_bad = f.frames_bad;
                st.drop_seq = f.drop_seq; st.drop_ovf = f.drop_ovf;
                memset(pl, 0, sizeof pl);
                m2_status_encode(pl, &st);
                flags = refused ? (0x01 | 0x04) : (cfg_seen ? (0x01 | 0x02 | 0x08) : 0x01);
                if (!refused && all) flags |= 0x80 | 0x20;
                if (!refused && done) flags |= 0x10;
                m2_put32(pl + 40, refused ? 0 : (uint32_t)played); m2_put32(pl + 44, done ? crc_c : 0xFFFFFFFFu); m2_put32(pl + 48, 0);
                pl[52] = 0; pl[53] = 0; pl[54] = 0x00; pl[55] = 0x10; pl[56] = (uint8_t)flags; pl[57] = 1; pl[58] = cfg[6]; pl[59] = cfg[7];
                m2_put32(pl + 60, refused ? 0 : (uint32_t)pushed); m2_put32(pl + 64, 0); m2_put32(pl + 68, 0);
                m2_put32(pl + 72, g_caps); m2_put32(pl + 76, f.data_crc);
                m2_put32(pl + 80, f.consumed2); m2_put32(pl + 84, (uint32_t)f.fifo2_n); m2_put32(pl + 88, f.data2_crc); m2_put32(pl + 92, f.data2_crc);
                n = m2_frame_encode(fr, M2_T_STATUS, f.expected_seq, pl, (uint16_t)slen);
                q_put(&sq_, &sqh, &sqt, &sqcap, fr, n);
                f.dropped = 0; f.status_req = 0; next_status = t + 6700; t_last_st = t;
            }
        }
        /* uplink: whole frames, STATUS first at frame boundaries */
        for (;;) {
            uint8_t b;
            if (!inframe) {
                if (sqh != sqt) { src = 1; inframe = 1; left = 8 + (long)(sq_[sqh + 4] | (sq_[sqh + 5] << 8)); }
                else if (txh != txt) { src = 2; inframe = 1; left = 8 + (long)(txq[txh + 4] | (txq[txh + 5] << 8)); }
                else break;
                if (g_tr && (g_t0 >= 0)) { const uint8_t *q = (src == 1) ? sq_ + sqh : txq + txh; tr_line(t, 1, q[1], m2_get16(q + 2), m2_get16(q + 4), q + 6); }
            }
            b = (src == 1) ? sq_[sqh] : txq[txh];
            if (write(fd, &b, 1) != 1) break;
            busy = 1; if (src == 1) sqh++; else txh++;
            if (--left == 0) inframe = 0;
        }
        if (!busy) m2_sleep_us(200);
    }
    return 0;
}
