// SPDX-License-Identifier: BSD-3-Clause
/* pc_test.c -- the player firmware's card side on the PC (tang/player_fw/fileio.c with FatFs, wvs.c with WVS_FILE_HOOKS and
 * m5_player.c, all as on the BL616) against a software FPGA: SECTOR_READ frames are answered from a card image, DATA_REF frames
 * are resolved in that image, and a decoder that consumes slowly reports STATUS. Each .wv file in the image's root is played
 * twice: normally (DATA / DATA2 frames, the bytes read through FatFs) and with references (the bytes the FPGA would copy from the
 * card); the two must give the same bytes in each FIFO and the same other frames. BSD.
 *   pc_test IMAGE      (run.sh builds it and makes the images) */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include "ff.h"
#include "m2_proto.h"
#include "m5_player.h"
#include "fileio.h"
#ifdef PC_UI
static void pc_ui_image (const m2_frame_t *f);
#endif

static uint8_t *img; static long img_n;
static uint32_t clock_ms;
#ifdef PC_UI
uint32_t now_ms (void) { return (clock_ms++) / 16u; }        /* (the UI's timers: every call is 1/16 ms) */
#else
uint32_t now_ms (void) { return clock_ms++; }
#endif
#ifndef PC_UI
void say (const char *fmt, ...) { va_list ap; va_start (ap, fmt); vprintf (fmt, ap); va_end (ap); }
#endif

/* ---------------- the software FPGA ---------------- */
static uint8_t up[1 << 20]; static long up_h, up_n;           /* bytes on their way to the BL616 */
static void up_put (const uint8_t *p, int n) { if (up_n + n > (long)sizeof up) { printf ("uplink overflow\n"); exit (1); } memcpy (up + up_n, p, (size_t)n); up_n += n; }
static m2_rxp_t down;                                           /* frames from the BL616 */
typedef struct { uint8_t *b; long n, cap; } buf_t;
static void bput (buf_t *x, const uint8_t *p, long n) { if (x->n + n > x->cap) { x->cap = (x->n + n) * 2 + 65536; x->b = realloc (x->b, (size_t)x->cap); } memcpy (x->b + x->n, p, (size_t)n); x->n += n; }
static buf_t fifo[2], other;                                    /* this run's FIFO bytes and its other frames */
static uint32_t cons[2], descs, nblock, nref, nsread, nsec_bytes; static int ended, bad;
#ifdef PC_UI
static void pc_ui_text (const m2_frame_t *f);
static uint32_t pc_ui_edid_win (void);
#endif
static uint32_t fake_caps = 0x5FF;                            /* the capabilities reported (pc_ui: with / without bit 12) */
static void status_frame (int done) {
    uint8_t pl[104], f[130]; memset (pl, 0, sizeof pl); int plen = 96;
    m2_put32 (pl + 3, cons[0]); m2_put32 (pl + 7, descs); m2_put32 (pl + 72, fake_caps);
    m2_put32 (pl + 80, cons[1]); pl[56] = done ? 0x90 : 0;
#ifdef PC_UI
    m2_put32 (pl + 40, done ? 0x7FFFFFFFu : cons[0] / 8u);   /* frames played: something that grows (not true frames), all once done */
    if (fake_caps & 0x4000u) { m2_put32 (pl + 100, pc_ui_edid_win ()); plen = 104; }   /* the EDID window */
#endif
    int n = m2_frame_encode (f, M2_T_STATUS, 0, pl, (uint16_t)plen); up_put (f, n);
}
static void fpga_frame (const m2_frame_t *f) {
    if (f->type == M2_T_RESET) { cons[0] = cons[1] = descs = nblock = 0; fifo[0].n = fifo[1].n = 0; other.n = 0; ended = 0; status_frame (0); return; }
    if (f->type == M2_T_SREAD) {
        uint32_t lba = m2_get32 (f->pl), n = f->pl[4]; nsread++;
        for (uint32_t k = 0; k < n; k++) {
            uint8_t pl[517], fr[530]; m2_put32 (pl, lba + k);
            if ((long)(lba + k + 1) * 512 <= img_n) { memcpy (pl + 4, img + (long)(lba + k) * 512, 512); pl[516] = 0; } else { memset (pl + 4, 0, 512); pl[516] = 8; }
            up_put (fr, m2_frame_encode (fr, M2_T_SECTOR, 0, pl, 517)); nsec_bytes += 512;
        }
        return;
    }
#ifdef PC_UI
    if (f->type == M2_T_TEXT) { pc_ui_text (f); return; }
#endif
    if (f->type == M2_T_TEXT) return;
#ifdef PC_UI
    if (f->type == M2_T_IMAGE) { pc_ui_image (f); return; }
#endif
    if (f->type == M2_T_DATA || f->type == M2_T_DATA2) { bput (&fifo[f->type == M2_T_DATA2], f->pl, f->len); return; }
    if (f->type == M2_T_DREF) {
        int k = f->pl[0] == 2; uint32_t lba = m2_get32 (f->pl + 1), skip = f->pl[5] | (f->pl[6] << 8), l = m2_get32 (f->pl + 7);
        long at = (long)lba * 512 + skip;
        if (skip > 511 || at + (long)l > img_n) { printf ("bad reference\n"); bad++; return; }
        bput (&fifo[k], img + at, l); nref++; return;
    }
    if (f->type == M2_T_BLOCK) nblock++;
    if (f->type == M2_T_CONTROL && f->len >= 1 && f->pl[0] == M2_C_END) ended = 1;
    uint8_t h[3] = { f->type, (uint8_t)f->len, (uint8_t)(f->len >> 8) }; bput (&other, h, 3); bput (&other, f->pl, f->len);
}
void link_send (const uint8_t *p, int n) { m2_frame_t f; for (int i = 0; i < n; i++) if (m2_rxp_step (&down, p[i], &f) == 1) fpga_frame (&f); }

/* the BL616's side: what main.c's link_poll does */
#ifdef PC_UI
static void pc_ui_status (const m2_frame_t *f);
#endif
static m2_rxp_t upp;
void link_poll (void) {
    m2_frame_t f;
    /* the decoder: consumes 3000 bytes of each FIFO per call (slow: the reference limit must hold the sender back) */
#ifdef PC_UI
    const uint32_t rate = 100;                                   /* (the UI test watches the files go by) */
#else
    const uint32_t rate = 3000;
#endif
    for (int k = 0; k < 2; k++) { uint32_t have = (uint32_t)fifo[k].n; if (cons[k] < have) cons[k] += (have - cons[k]) > rate ? rate : (have - cons[k]); }
    descs = nblock;
    status_frame (ended && cons[0] == (uint32_t)fifo[0].n && cons[1] == (uint32_t)fifo[1].n);
    while (up_h < up_n) {
        if (m2_rxp_step (&upp, up[up_h++], &f) != 1) continue;
        if (f.type == M2_T_SECTOR) fileio_sector (f.pl, f.len);
        else {
#ifdef PC_UI
            pc_ui_status (&f);
#endif
            m5p_rx (upp.buf, 8 + f.len, now_ms ());
        }
    }
    if (up_h == up_n) up_h = up_n = 0;
}

#ifndef PC_UI   /* (pc_ui.c includes this file for its software FPGA) */
static uint32_t crc (const buf_t *b) { uint32_t c = 0xFFFFFFFF; for (long i = 0; i < b->n; i++) c = m2_crc32_update (c, b->b[i]); return c ^ 0xFFFFFFFF; }
static int play (const char *path, int refs, uint32_t out[5]) {
    wvs_opts_t o; m5p_status_t st; static uint8_t tx[4096];
    wvs_default_opts (&o); o.refs = refs; o.wvc = 1; o.fixed = 1; o.datamax = 2048;
    fileio_close_all (); nref = nblock = 0;
    if (m5p_start (path, &o, now_ms ())) { m5p_get (&st); printf ("  start: %s\n", st.msg); return -1; }
    for (long it = 0; it < 50000000; it++) {
        link_poll ();
        int n = m5p_tx (tx, sizeof tx, now_ms ());
        if (n > 0) link_send (tx, n);
        m5p_get (&st);
        if (st.state == M5P_DONE || st.state == M5P_ERROR) break;
    }
    if (st.state != M5P_DONE) { printf ("  state %d: %s\n", st.state, st.msg); return -1; }
    out[0] = crc (&fifo[0]); out[1] = crc (&fifo[1]); out[2] = crc (&other); out[3] = (uint32_t)fifo[0].n; out[4] = (uint32_t)fifo[1].n;
    return 0;
}

/* gapless: the folder played as main.c does it: each file joins the one before when it has the same format
   (m5p_set_next), else a new segment starts. Per segment: the FIFO / other-frame CRCs, folded into one value, and the files in
   it. Run normally and with references; both must agree. */
static int play_chain (char names[][300], int nn, int refs, uint32_t *fold, char *segs, int segs_n) {
    wvs_opts_t o; m5p_status_t st; static uint8_t tx[4096]; int i = 0, k = 0;
    wvs_default_opts (&o); o.refs = refs; o.wvc = 1; o.fixed = 1; o.datamax = 2048;
    *fold = 0; segs[0] = 0;
    while (i < nn) {
        fileio_close_all (); nref = nblock = 0;
        if (m5p_start (names[i], &o, now_ms ())) { m5p_get (&st); printf ("  start: %s\n", st.msg); return -1; }
        int given = 0;
        for (long it = 0; it < 50000000; it++) {
            link_poll ();
            m5p_get (&st);
            if (given == st.segment_files - 1 && i + st.segment_files < nn) { m5p_set_next (names[i + st.segment_files]); given++; }
            int n = m5p_tx (tx, sizeof tx, now_ms ());
            if (n > 0) link_send (tx, n);
            m5p_get (&st);
            if (st.state == M5P_DONE || st.state == M5P_ERROR) break;
        }
        if (st.state != M5P_DONE) { printf ("  state %d: %s\n", st.state, st.msg); return -1; }
        *fold = (*fold * 31u) ^ crc (&fifo[0]) ^ (crc (&fifo[1]) << 1) ^ (crc (&other) << 2);
        k += snprintf (segs + k, (size_t)(segs_n - k), "%s%d", k ? "+" : "", st.segment_files);
        i += st.segment_files;
    }
    return 0;
}

int main (int argc, char **argv) {
    static DIR dir; static FILINFO fno; static char names[32][300]; int nn = 0, fails = 0;
    FILE *fi = argc > 1 ? fopen (argv[1], "rb") : NULL;
    if (!fi) { printf ("usage: pc_test IMAGE\n"); return 2; }
    fseek (fi, 0, SEEK_END); img_n = ftell (fi); fseek (fi, 0, SEEK_SET); img = malloc ((size_t)img_n);
    if (fread (img, 1, (size_t)img_n, fi) != (size_t)img_n) return 2;
    fclose (fi);
    wvs_cache_sizes (1024, 8192, 512); wvs_reserve (); fileio_setup ();
    if (fileio_mount () != FR_OK) { printf ("mount failed (%s)\n", fileio_card_msg ()); return 1; }
    f_opendir (&dir, "/");
    while (nn < 32 && f_readdir (&dir, &fno) == FR_OK && fno.fname[0]) {
        size_t l = strlen (fno.fname);
        if (l > 3 && !strcmp (fno.fname + l - 3, ".wv")) snprintf (names[nn++], sizeof names[0], "/%s", fno.fname);
    }
    f_closedir (&dir);
    for (int i = 0; i < nn; i++) {
        uint32_t a[5], b[5]; uint32_t s0 = nsread, s1, sb0 = nsec_bytes, sb1;
        if (play (names[i], 0, a)) { printf ("%s: FAILED to play\n", names[i]); fails++; continue; }
        s1 = nsread; sb1 = nsec_bytes;
        if (play (names[i], 1, b)) { printf ("%s: FAILED to play\n", names[i]); fails++; continue; }
        int same = !memcmp (a, b, sizeof a);
        printf ("%s: FIFO 1 %u bytes %08x / %08x, FIFO 2 %u bytes %08x / %08x, other frames %08x / %08x, %u references, sector reads %u (%u kB) normally, %u (%u kB) with references: %s\n",
                names[i] + 1, a[3], a[0], b[0], a[4], a[1], b[1], a[2], b[2], nref, s1 - s0, (sb1 - sb0) / 1024u, nsread - s1,
                (nsec_bytes - sb1) / 1024u, same ? "SAME" : "DIFFERENT");
        fails += !same;
    }
    if (nn > 1) {                                      /* the names in play order, as main.c sorts them */
        qsort (names, (size_t)nn, sizeof names[0], (int (*)(const void *, const void *))strcmp);
        uint32_t fa, fb; char sa[200], sb[200];
        if (play_chain (names, nn, 0, &fa, sa, sizeof sa) || play_chain (names, nn, 1, &fb, sb, sizeof sb)) { printf ("gapless chain: FAILED to play\n"); fails++; }
        else {
            int same = fa == fb && !strcmp (sa, sb);
            printf ("gapless chain: segments (files in each) %s / %s, %08x / %08x: %s\n", sa, sb, fa, fb, same ? "SAME" : "DIFFERENT");
            fails += !same;
            if (getenv ("EXPECT_SEGS") && strcmp (sa, getenv ("EXPECT_SEGS"))) { printf ("gapless chain: expected segments %s\n", getenv ("EXPECT_SEGS")); fails++; }
        }
    }
    printf ("%d file(s), %s (sector bytes sent %u)\n", nn, fails ? "FAILED" : "ALL PASS", nsec_bytes);
    return fails ? 1 : 0;
}
#endif
