// SPDX-License-Identifier: BSD-3-Clause
/* m4_emu.c -- software FPGA on a pseudo terminal (POSIX only) for testing m4_host without hardware.
 *   gcc -O2 -D_GNU_SOURCE -o m4_emu m4_emu.c
 *   ./m4_emu [--uplink-flip P] [--uplink-drop-frame N] CASE [CASE ...]   prints the pty path, then run: ./m4_host <path> CASE ...
 * Downlink (PC -> FPGA): the M2 reference model (m2_fpga_model.h): same acceptance rules, FIFO and
 * descriptor credits, consumer paced by SET_RATE.  When the consumer has eaten a block's payload the
 * emulator "decodes" it by emitting that block's expected SAMPLES and BLOCK_DONE frames (taken from the
 * C decoder's PREFIX.out.hex / PREFIX.blk.hex), plus STATUS every 10 ms.  A RESET after a case was used
 * moves on to the next CASE.  --uplink-flip flips bits in uplink bytes, --uplink-drop-frame N drops the
 * N-th SAMPLES frame: negative tests that m4_host must FAIL.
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

static volatile int g_stop = 0;
static void on_sig(int s) { (void)s; g_stop = 1; }

typedef struct { uint32_t *out; long nout; uint32_t *blk; int nblk; int64_t *bpay; long *bwords; } ecase_t;

static uint8_t *hex_bytes(const char *path, long *n) {
    FILE *f = fopen(path, "r"); long cap = 1 << 16, k = 0; uint8_t *b; unsigned v;
    if (!f) return NULL;
    b = (uint8_t *)malloc((size_t)cap);
    while (fscanf(f, "%x", &v) == 1) { if (k == cap) { cap *= 2; b = (uint8_t *)realloc(b, (size_t)cap); } b[k++] = (uint8_t)v; }
    fclose(f); *n = k; return b;
}
static uint32_t *hex_words(const char *path, long *n) {
    FILE *f = fopen(path, "r"); long cap = 1 << 16, k = 0; uint32_t *b; unsigned v;
    if (!f) return NULL;
    b = (uint32_t *)malloc((size_t)cap * 4);
    while (fscanf(f, "%x", &v) == 1) { if (k == cap) { cap *= 2; b = (uint32_t *)realloc(b, (size_t)cap * 4); } b[k++] = v; }
    fclose(f); *n = k; return b;
}
static int load(ecase_t *c, const char *pre) {
    char p[512]; long n, sl, nb, i; uint8_t *st; m2_rxp_t *rx; m2_frame_t fr; int b = 0;
    snprintf(p, sizeof p, "%s.stream.hex", pre); st = hex_bytes(p, &sl);
    snprintf(p, sizeof p, "%s.out.hex", pre);    c->out = hex_words(p, &c->nout);
    snprintf(p, sizeof p, "%s.blk.hex", pre);    c->blk = hex_words(p, &nb);
    if (!st || !c->out || !c->blk) { fprintf(stderr, "cannot load %s\n", pre); return 0; }
    c->nblk = (int)(nb / 4); (void)n;
    c->bpay = (int64_t *)calloc((size_t)c->nblk + 1, 8); c->bwords = (long *)calloc((size_t)c->nblk + 1, sizeof(long));
    rx = (m2_rxp_t *)calloc(1, sizeof *rx);
    for (i = 0; i < sl; i++) if (m2_rxp_step(rx, st[i], &fr) == 1 && fr.type == M2_T_BLOCK && b < c->nblk) {
        uint32_t frames = m2_get32(fr.pl + 4), payload = m2_get32(fr.pl + 12); uint8_t flags = fr.pl[24];
        int mono_out = (flags & 1) && !(flags & 0x80);
        c->bpay[b] = payload; c->bwords[b] = (long)frames * (mono_out ? 1 : 2); b++;
    }
    free(rx); free(st);
    { long s = 0; for (i = 0; i < c->nblk; i++) s += c->bwords[i];
      if (b != c->nblk || s != c->nout) { fprintf(stderr, "%s: descriptor word count %ld != out.hex %ld (blocks %d/%d)\n", pre, s, c->nout, b, c->nblk); return 0; } }
    return 1;
}

static uint8_t *txq; static long txh = 0, txt = 0, txcap = 0;
static uint8_t *sq_; static long sqh = 0, sqt = 0, sqcap = 0;      /* STATUS queue: has priority at frame boundaries, like the arbiter */
static void st_put(const uint8_t *d, long n) {
    if (sqh == sqt) sqh = sqt = 0;
    if (sqt + n > sqcap) { sqcap = (sqt + n) * 2; sq_ = (uint8_t *)realloc(sq_, (size_t)sqcap); }
    memcpy(sq_ + sqt, d, (size_t)n); sqt += n;
}
static void tx_put(const uint8_t *d, long n) {
    if (txh == txt) txh = txt = 0;
    if (txt + n > txcap) { txcap = (txt + n) * 2; txq = (uint8_t *)realloc(txq, (size_t)txcap); }
    memcpy(txq + txt, d, (size_t)n); txt += n;
}

int main(int argc, char **argv) {
    ecase_t cs[64]; int ncs = 0, ci = 0, i; double uflip = 0; long udrop = -1;
    static fpga_t f; m2_rng_t rng; rng.s = 88172645463325252ULL;
    int fd; int64_t next_rx, next_tx, next_status, last_cons, t;
    int inframe = 0, src = 0; long left = 0;
    int case_used = 0, nbd_done = 0, nbad = 0; long words_sent = 0, sm_seq = 0, bd_seq = 0, sm_total = 0; uint32_t ocrc = 0xFFFFFFFFu; uint32_t cbase = 0; int64_t cum = 0;
    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--uplink-flip") && i + 1 < argc) uflip = atof(argv[++i]);
        else if (!strcmp(argv[i], "--uplink-drop-frame") && i + 1 < argc) udrop = atol(argv[++i]);
        else if (ncs < 64) { if (!load(&cs[ncs], argv[i])) return 1; ncs++; }
    }
    if (!ncs) { fprintf(stderr, "usage: m4_emu [--uplink-flip P] [--uplink-drop-frame N] CASE...\n"); return 2; }
    fd = posix_openpt(O_RDWR | O_NOCTTY);
    if (fd < 0 || grantpt(fd) || unlockpt(fd)) { perror("pty"); return 1; }
    fcntl(fd, F_SETFL, O_NONBLOCK);
    { struct termios tio; if (tcgetattr(fd, &tio) == 0) { cfmakeraw(&tio); tcsetattr(fd, TCSANOW, &tio); } }
    printf("%s\n", ptsname(fd)); fflush(stdout);
    signal(SIGINT, on_sig); signal(SIGTERM, on_sig);
    fpga_init(&f, 65536, 4, 750000);
    f.period = 192;
    t = m2_now_us(); next_rx = next_tx = t; next_status = t + 10000; last_cons = t;
    while (!g_stop) {
        uint8_t b; int busy = 0;
        t = m2_now_us();
        if (t >= next_rx && read(fd, &b, 1) == 1) {
            uint32_t fo = f.frames_ok;
            fpga_rx(&f, t * 25, b); next_rx = (t > next_rx + 1000 ? t : next_rx) + 4; busy = 1;
            if (f.frames_ok == 1 && fo != 1) {                      /* a RESET was accepted */
                if (case_used && ci + 1 < ncs) ci++;
                case_used = 0; nbd_done = 0; nbad = 0; words_sent = 0; sm_seq = 0; bd_seq = 0; ocrc = 0xFFFFFFFFu; cbase = f.consumed; cum = 0;
                if (inframe) { if (src == 2) { txt = txh + left; sqh = sqt = 0; } else { sqt = sqh + left; txh = txt = 0; } } else { txh = txt = 0; sqh = sqt = 0; }   /* a frame in flight completes, like the RTL */
            }
            if (f.running) case_used = 1;
        } else if (t >= next_rx + 2000) next_rx = t;
        while (last_cons < t) {
            double per = f.period < 2 ? 2 : f.period;
            fpga_consume(&f, 25.0 / per);
            last_cons++;
        }
        /* a block is decoded once its payload has been consumed */
        while (nbd_done < cs[ci].nblk && (int64_t)(uint32_t)(f.consumed - cbase) >= cum + cs[ci].bpay[nbd_done] && f.running) {
            ecase_t *c = &cs[ci]; long w0 = words_sent, n = c->bwords[nbd_done], k;
            uint8_t fr[8 + 600], pl[600]; int len;
            cum += c->bpay[nbd_done];
            while (n > 0) {
                int m = n > 128 ? 128 : (int)n, j;
                m2_put32(pl, (uint32_t)w0);
                for (j = 0; j < m; j++) { m2_put32(pl + 4 + 4 * j, c->out[w0 + j]); for (k = 0; k < 4; k++) ocrc = m2_crc32_update(ocrc, (uint8_t)(c->out[w0 + j] >> (8 * k))); }
                len = m2_frame_encode(fr, 0x83, (uint16_t)sm_seq, pl, (uint16_t)(4 + 4 * m));
                sm_seq++; sm_total++;
                if (sm_total - 1 != udrop) {
                    if (uflip > 0) { int q; for (q = 0; q < len; q++) if (m2_rnd01(&rng) < uflip) fr[q] ^= (uint8_t)(1u << (m2_rnd32(&rng) & 7)); }
                    tx_put(fr, len);
                }
                w0 += m; n -= m;
            }
            words_sent = w0;
            { uint8_t *e = (uint8_t *)&c->blk[4 * nbd_done]; (void)e;
              m2_put32(pl, c->blk[4 * nbd_done]); m2_put32(pl + 4, c->blk[4 * nbd_done + 1]); m2_put32(pl + 8, c->blk[4 * nbd_done + 2]); m2_put32(pl + 12, c->blk[4 * nbd_done + 3]);
              if (c->blk[4 * nbd_done + 1] != 0) nbad++;
              len = m2_frame_encode(fr, 0x82, (uint16_t)bd_seq++, pl, 16); tx_put(fr, len); }
            nbd_done++;
        }
        if (f.status_req || t >= next_status) {
            m2_status_t st; uint8_t pl[M2_STATUS_LEN], fr[8 + M2_STATUS_LEN + 4]; int n;
            memset(&st, 0, sizeof st);
            st.expected_seq = f.expected_seq; st.flags = (uint8_t)((f.dropped ? 1 : 0) | 0x10); st.consumed = f.consumed; st.descs = f.descs;
            st.state = f.ended ? 3 : f.paused ? 2 : f.running ? 1 : 0; st.fifo_fill = (uint32_t)f.fifo_n;
            st.data_crc = ocrc; st.desc_crc = ((uint32_t)nbad << 16) | (uint32_t)nbd_done; st.frames_ok = f.frames_ok; st.frames_bad = f.frames_bad;
            st.drop_seq = f.drop_seq; st.drop_ovf = f.drop_ovf;
            m2_status_encode(pl, &st);
            n = m2_frame_encode(fr, M2_T_STATUS, f.expected_seq, pl, M2_STATUS_LEN);
            st_put(fr, n);
            f.dropped = 0; f.status_req = 0; next_status = t + 10000;
        }
        if (t >= next_tx) {
            if (!inframe) {
                if (sqh != sqt) { src = 1; inframe = 1; left = 8 + (long)(sq_[sqh + 4] | (sq_[sqh + 5] << 8)); }
                else if (txh != txt) { src = 2; inframe = 1; left = 8 + (long)(txq[txh + 4] | (txq[txh + 5] << 8)); if (uflip > 0) left = left; }
            }
            if (inframe) {
                b = (src == 1) ? sq_[sqh] : txq[txh];
                if (write(fd, &b, 1) == 1) { if (src == 1) sqh++; else txh++; next_tx = t + 4; busy = 1; if (--left == 0) inframe = 0; }
            }
        }
        if (!busy && !inframe && txh == txt && sqh == sqt) m2_sleep_us(20);      /* spin while there are bytes to pace out */
    }
    return 0;
}
