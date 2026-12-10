// SPDX-License-Identifier: BSD-3-Clause
/* wvpak_check.c -- checks a Game Bub pack file (wvpak.h) as the core will use it. BSD.
 *
 *   wvpak_check [-l] [-s] PACK.wvpak
 *     -l   list the tracks (number, segment, format, length, title / artist / album)
 *     -d N the frames of segment N (types, numbers, lengths; all but DATA / DATA2 in hex): two packs compared frame by frame
 *     -s   a CRC-32 of every part of the file (header, each track entry, each cover, each segment): two packs compared without
 *          moving either
 *
 * Plays the stream through as the core's reader does (all of it, in order) and jumps to every track (its prologue, then the
 * stream from its entry point to its segment's end), each time through a receiver with stream_frame_rx.v's rules (CRC, RESET
 * sets the expected sequence number, sequenced frames must carry it). Checks: no frame refused; segments as the track table
 * says (each begins with RESET, CONFIG, START and ends with CONTROL END); a jump's first sequenced frame after its prologue is
 * the track's CONFIG; the bytes a jump puts into the FIFOs are exactly those of playing through from that track on.
 * Prints, per segment and per track, the FIFO 1 / FIFO 2 byte counts and CRC-32s (as mister/linux/test/core_emu.c prints them, to
 * compare with the other boards' tests). Exit 0 all good, 1 a problem (said on stderr).
 */
#define _FILE_OFFSET_BITS 64
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "m2_proto.h"
#include "wvpak.h"
#include "pack_os.h"

static const uint8_t *pk; static uint64_t pk_n;
static int bad;
static void problem (const char *fmt, const char *a, long b, long c)
{
    fprintf (stderr, "wvpak_check: "); fprintf (stderr, fmt, a, b, c); fputc ('\n', stderr); bad = 1;
}

/* a receiver: the acceptance rules of stream_frame_rx.v for a reliable link (no timeouts), and what reaches the FIFOs */
typedef struct {
    uint16_t exp; int have_reset;
    uint32_t refused, frames, resets, ends, configs, starts;
    uint64_t n[2]; uint32_t crc[2];
    int first_seq_type;                    /* the type of the first sequenced frame after the last RESET (-1 none yet) */
    int after_start_type;                  /* the type of the first sequenced frame after a CONTROL START (-1 none yet) */
    int saw_start;
} rx_t;
static void rx_init (rx_t *r) { memset (r, 0, sizeof *r); r->crc[0] = r->crc[1] = 0xFFFFFFFFu; r->first_seq_type = r->after_start_type = -1; }
/* one whole frame at p (n bytes available): its length, or 0 if it is not a valid frame */
static int rx_frame (rx_t *r, const uint8_t *p, uint64_t n)
{
    uint16_t len, seq, crc = 0xFFFF; uint8_t type;
    if (n < 8 || p[0] != M2_SYNC) return 0;
    type = p[1]; seq = (uint16_t)m2_get16 (p + 2); len = (uint16_t)m2_get16 (p + 4);
    if (len > M2_MAXPL || n < (uint64_t)len + 8) return 0;
    for (int i = 1; i < 6 + len; i++) crc = m2_crc16_update (crc, p[i]);
    if (crc != m2_get16 (p + 6 + len)) return 0;
    r->frames++;
    if (type == M2_T_PING || type == M2_T_SREAD || type == M2_T_TEXT || type == M2_T_IMAGE) return 8 + len;
    if (type == M2_T_RESET) { r->exp = seq; r->have_reset = 1; r->resets++; r->first_seq_type = -1; r->saw_start = 0; r->after_start_type = -1; return 8 + len; }
    if (!r->have_reset || seq != r->exp) { r->refused++; return 8 + len; }
    r->exp++;
    if (r->first_seq_type < 0) r->first_seq_type = type;
    if (r->saw_start && r->after_start_type < 0) r->after_start_type = type;
    if (type == M2_T_DATA || type == M2_T_DATA2) {
        int k = type == M2_T_DATA2;
        for (int i = 0; i < len; i++) r->crc[k] = m2_crc32_update (r->crc[k], p[6 + i]);
        r->n[k] += len;
    } else if (type == M2_T_CONFIG) r->configs++;
    else if (type == M2_T_CONTROL && len >= 1 && p[6] == M2_C_START) { r->starts++; r->saw_start = 1; }
    else if (type == M2_T_CONTROL && len >= 1 && p[6] == M2_C_END) r->ends++;
    return 8 + len;
}
/* frames from a to b: 0 ok, -1 not whole frames */
static int rx_run (rx_t *r, uint64_t a, uint64_t b)
{
    while (a < b) {
        int k = rx_frame (r, pk + a, b - a);
        if (!k) return -1;
        a += (uint64_t)k;
    }
    return 0;
}
static void cells_str (char *o, const uint8_t *c, int n)
{
    int k = n;
    while (k > 0 && c[k - 1] == ' ') k--;
    /* the cells are Latin-1 (the player's screen font): shown as UTF-8; o needs room for 2 bytes a cell */
    int j = 0;
    for (int i = 0; i < k; i++) {
        uint8_t v = c[i];
        if (v >= 0x20 && v < 0x7F) o[j++] = (char)v;
        else if (v >= 0xA0) { o[j++] = (char)(0xC0 | (v >> 6)); o[j++] = (char)(0x80 | (v & 0x3F)); }
        else o[j++] = '?';
    }
    o[j] = 0;
}

int main (int argc, char **argv)
{
    int list = 0, sums = 0, dump = -1; const char *path = NULL;
    os_args (&argc, &argv);
    for (int a = 1; a < argc; a++) { if (!strcmp (argv[a], "-l")) list = 1; else if (!strcmp (argv[a], "-s")) sums = 1;
                                     else if (!strcmp (argv[a], "-d") && a + 1 < argc) dump = atoi (argv[++a]); else path = argv[a]; }
    if (!path) { fprintf (stderr, "usage: wvpak_check [-l] [-s] [-d SEGMENT] PACK.wvpak\n"); return 2; }
    /* mapped, not read: a pack can be 4 GB (the system pages it in as the check walks it) */
    if (!(pk = os_map (path, &pk_n))) { fprintf (stderr, "wvpak_check: cannot read %s\n", path); return 1; }
    if (pk_n < WVPAK_HDR || memcmp (pk, WVPAK_MAGIC, 8) || wp_get32 (pk + WH_VERSION) != WVPAK_VERSION) { fprintf (stderr, "wvpak_check: not a version %u pack\n", WVPAK_VERSION); return 1; }
    uint32_t nt = wp_get32 (pk + WH_NTRACKS), nc = wp_get32 (pk + WH_NCOVERS), ns = wp_get32 (pk + WH_NSEGS);
    uint64_t to = wp_get64 (pk + WH_TRK_OFF), co = wp_get64 (pk + WH_COVER_OFF), so = wp_get64 (pk + WH_STREAM_OFF), sl = wp_get64 (pk + WH_STREAM_LEN);
    uint64_t ao = wp_get64 (pk + WH_ALB_OFF); uint32_t na = wp_get32 (pk + WH_NALBUMS);
    if (wp_get32 (pk + WH_TRK_SIZE) != WVPAK_TRK || wp_get32 (pk + WH_COVER_N) != WVPAK_COVER_N || wp_get32 (pk + WH_COVER_SLOT) != WVPAK_COVER_SLOT)
        problem ("unexpected entry / cover sizes%s%ld%ld", "", 0, 0);
    if (ao != to + (uint64_t)nt * WVPAK_TRK || wp_get32 (pk + WH_ALB_SIZE) != WVPAK_ALB || ao + (uint64_t)na * WVPAK_ALB > co || co + (uint64_t)nc * WVPAK_COVER_SLOT > so || so + sl > pk_n || pk_n - (so + sl) >= 16 || pk_n % 16 || so % WVPAK_STREAM_ALIGN)
        { problem ("the parts overlap or do not fill the file%s%ld%ld", "", 0, 0); return 1; }
    { char nm[160]; cells_str (nm, pk + WH_NAME, 64);
      printf ("%s: \"%s\", %u tracks, %u albums, %u segments, %u covers, stream %llu bytes at %llu (frames up to %u bytes, DATA %u, %s)\n",
              path, nm, nt, wp_get32 (pk + WH_NALBUMS), ns, nc, (unsigned long long)sl, (unsigned long long)so, wp_get32 (pk + WH_MAX_FRAME),
              wp_get32 (pk + WH_DATAMAX), (pk + WH_TOOL)[0] ? (char *)pk + WH_TOOL : "?"); }

    /* play through, a segment at a time (the reader stops at each segment's end and waits for the player) */
    uint64_t a = so; uint32_t seg = 0, ti = 0;
    rx_t r; rx_init (&r);
    while (a < so + sl) {
        const uint8_t *t = pk + to + (uint64_t)ti * WVPAK_TRK;
        uint64_t s0, s1;
        if (ti >= nt) { problem ("stream bytes after the last track's segment (at %s%ld)%ld", "", (long)a, 0); break; }
        s0 = wp_get64 (t + WT_SEG_START); s1 = wp_get64 (t + WT_SEG_END);
        if (s0 != a || s1 <= s0 || s1 > so + sl || wp_get32 (t + WT_SEG) != seg) { problem ("track %s%ld: its segment is not the next one (%ld)", "", (long)ti, (long)seg); break; }
        rx_t q = r; q.n[0] = q.n[1] = 0; q.crc[0] = q.crc[1] = 0xFFFFFFFFu; q.ends = q.configs = q.starts = q.resets = 0; q.refused = 0;
        if (rx_run (&q, s0, s1)) { problem ("segment %s%ld: not whole frames%ld", "", (long)seg, 0); break; }
        if (q.refused || q.resets != 1 || q.ends != 1 || q.starts != 1 || q.first_seq_type != M2_T_CONFIG || pk[s0 + 1] != M2_T_RESET)
            problem ("segment %s%ld: refused %ld, or not RESET CONFIG START ... END", "", (long)seg, (long)q.refused);
        /* the last frame is the END */
        { uint64_t e = s0; int k = 0; while (e < s1) { k = 8 + (int)m2_get16 (pk + e + 4); e += (uint64_t)k; }
          if (pk[s1 - (uint64_t)k + 1] != M2_T_CONTROL || pk[s1 - (uint64_t)k + 6] != M2_C_END) problem ("segment %s%ld: does not end with END%ld", "", (long)seg, 0); }
        uint32_t ntr = 0;
        while (ti + ntr < nt && wp_get64 (pk + to + (uint64_t)(ti + ntr) * WVPAK_TRK + WT_SEG_START) == s0) ntr++;
        if (q.configs != ntr) problem ("segment %s%ld: %ld CONFIGs for its tracks", "", (long)seg, (long)q.configs);
        printf ("segment %u: tracks %u..%u, FIFO 1 %llu bytes %08x, FIFO 2 %llu bytes %08x\n", seg, ti + 1, ti + ntr,
                (unsigned long long)q.n[0], q.crc[0] ^ 0xFFFFFFFFu, (unsigned long long)q.n[1], q.crc[1] ^ 0xFFFFFFFFu);

        /* each track of it: jump there */
        for (uint32_t k = 0; k < ntr; k++) {
            const uint8_t *e = pk + to + (uint64_t)(ti + k) * WVPAK_TRK;
            uint64_t eo = wp_get64 (e + WT_ENTRY_OFF), ee = k + 1 < ntr ? wp_get64 (e + WVPAK_TRK + WT_ENTRY_OFF) : s1;
            int pl = e[WT_PRO_LEN];
            rx_t j, own, tail; rx_init (&j); rx_init (&own);
            if (wp_get64 (e + WT_SEG_END) != s1 || wp_get32 (e + WT_SEG) != seg || wp_get16 (e + WT_IN_SEG) != k) problem ("track %s%ld: wrong segment fields%ld", "", (long)(ti + k), 0);
            if (eo < s0 || eo >= s1 || (k == 0 && (eo != s0 || pl)) || (k > 0 && (!pl || pl > (int)WVPAK_PROLOGUE_MAX))) {
                problem ("track %s%ld: bad entry point / prologue%ld", "", (long)(ti + k), 0); continue;
            }
            /* the prologue: whole frames, RESET then START */
            { int x = 0;
              while (x < pl) { int fl = rx_frame (&j, e + WT_PROLOGUE + x, (uint64_t)(pl - x)); if (!fl) break; x += fl; }
              if (x != pl || (k > 0 && (j.resets != 1 || j.starts != 1 || j.refused))) problem ("track %s%ld: bad prologue%ld", "", (long)(ti + k), 0); }
            if (rx_run (&j, eo, s1)) { problem ("track %s%ld: entry not at a frame%ld", "", (long)(ti + k), 0); continue; }
            if (j.refused || j.ends != 1 || (k > 0 ? j.after_start_type : j.first_seq_type) != M2_T_CONFIG)
                problem ("track %s%ld: a jump there is refused (%ld frames) or does not start with its CONFIG", "", (long)(ti + k), (long)j.refused);
            /* the jump's FIFO bytes are those of playing through from the entry on */
            rx_init (&tail); tail.have_reset = 1; tail.exp = (uint16_t)m2_get16 (pk + eo + 2);
            if (pk[eo + 1] == M2_T_RESET) tail.have_reset = 0;
            rx_run (&tail, eo, s1);
            if (tail.n[0] != j.n[0] || tail.n[1] != j.n[1] || tail.crc[0] != j.crc[0] || tail.crc[1] != j.crc[1]) problem ("track %s%ld: jump bytes differ%ld", "", (long)(ti + k), 0);
            /* the track's own bytes (to the next track's entry): what the file alone would send */
            own.have_reset = 1; own.exp = (uint16_t)m2_get16 (pk + eo + 2); if (pk[eo + 1] == M2_T_RESET) own.have_reset = 0;
            rx_run (&own, eo, ee);
            printf ("  track %u: FIFO 1 %llu bytes %08x, FIFO 2 %llu bytes %08x\n", ti + k + 1, (unsigned long long)own.n[0], own.crc[0] ^ 0xFFFFFFFFu,
                    (unsigned long long)own.n[1], own.crc[1] ^ 0xFFFFFFFFu);
            if (wp_get32 (e + WT_NEXT_TRK) != ti + ntr) problem ("track %s%ld: next segment's track %ld wrong", "", (long)(ti + k), (long)wp_get32 (e + WT_NEXT_TRK));
            uint32_t cv = wp_get32 (e + WT_COVER);
            if (cv != WVPAK_NO_COVER && cv >= nc) problem ("track %s%ld: cover %ld does not exist", "", (long)(ti + k), (long)cv);
            if (list) {
                char tt[160], ar[160], al[160]; uint32_t fr = wp_get32 (e + WT_FRAMES), rt = wp_get32 (e + WT_RATE);
                cells_str (tt, e + WT_TITLE, WT_TITLE_N); cells_str (ar, e + WT_ARTIST, WT_ARTIST_N); cells_str (al, e + WT_ALBUMNAME, WT_ALBUM_N);
                printf ("    %u/%u %u Hz %u bit %u ch%s%s %u:%02u  \"%s\" / \"%s\" / \"%s\"%s\n", wp_get32 (e + WT_ALBUM), wp_get16 (e + WT_NUM), rt, e[WT_BITS], e[WT_CH],
                        e[WT_DSD] ? (e[WT_DSD] == 1 ? " DSD64" : e[WT_DSD] == 2 ? " DSD128" : " DSD256") : "", (e[WT_HYBRID] & 2) ? " +wvc" : "",
                        rt ? fr / rt / 60 : 0, rt ? fr / rt % 60 : 0, tt, ar, al, cv == WVPAK_NO_COVER ? " (no cover)" : "");
            }
        }
        r = q; a = s1; ti += ntr; seg++;
    }
    /* the albums: consecutive runs covering every track once, each track's WT_ALBUM pointing back */
    { uint32_t next = 0;
      for (uint32_t a = 0; a < na; a++) {
          const uint8_t *A = pk + ao + (uint64_t)a * WVPAK_ALB; uint32_t f = wp_get32 (A + WA_FIRST), n = wp_get32 (A + WA_NTRACKS);
          if (f != next || n == 0 || f + n > nt) { problem ("album %s%ld: tracks not the next run (first %ld)", "", (long)a + 1, (long)f); break; }
          for (uint32_t t = f; t < f + n; t++) if (wp_get32 (pk + to + (uint64_t)t * WVPAK_TRK + WT_ALBUM) != a) problem ("track %s%ld: album %ld wrong", "", (long)t + 1, (long)a + 1);
          if (list) { char an[160], ar[160]; cells_str (an, A + WA_NAME, 48); cells_str (ar, A + WA_ARTIST, 48);
                      printf ("album %u: tracks %u..%u, %u:%02u, \"%s\" / \"%s\"%s\n", a + 1, f + 1, f + n, wp_get32 (A + WA_SECONDS) / 60, wp_get32 (A + WA_SECONDS) % 60,
                              an, ar, wp_get32 (A + WA_COVER) == WVPAK_NO_COVER ? " (no cover)" : ""); }
          next = f + n;
      }
      if (next != nt) problem ("the albums cover %s%ld of %ld tracks", "", (long)next, (long)nt); }
    if (ti != nt || seg != ns) problem ("%s%ld tracks / %ld segments in the stream, not as the header says", "", (long)ti, (long)seg);
    if (dump >= 0) {
        /* every frame of one segment: offset, type, sequence number, length; the payload in hex except DATA / DATA2 (their
           bytes are in the FIFO checksums), so two packs' segments can be compared frame by frame */
        for (uint32_t t = 0, sg = 0; t < nt; t++) {
            const uint8_t *e = pk + to + (uint64_t)t * WVPAK_TRK;
            if (wp_get16 (e + WT_IN_SEG) != 0) continue;
            if ((int)sg++ != dump) continue;
            uint64_t a = wp_get64 (e + WT_SEG_START), b = wp_get64 (e + WT_SEG_END);
            while (a + 8 <= b) {
                const uint8_t *f = pk + a; uint32_t len = wp_get16 (f + 4);
                printf ("frame at %llu: type %02x seq %u len %u crc %04x", (unsigned long long)a, f[1], wp_get16 (f + 2), len, wp_get16 (f + 6 + len));
                if (f[1] != M2_T_DATA && f[1] != M2_T_DATA2) { printf (":"); for (uint32_t i = 0; i < len; i++) printf (" %02x", f[6 + i]); }
                printf ("\n");
                a += 8 + (uint64_t)len;
            }
        }
    }
    if (sums) {
        /* CRC-32 of every part of the file, to compare two packs on two computers without moving them */
        #define PSUM(name, a, n) do { uint32_t c_ = 0xFFFFFFFFu; for (uint64_t i_ = 0; i_ < (uint64_t)(n); i_++) c_ = m2_crc32_update (c_, pk[(a) + i_]); \
                                      printf ("sum %-14s at %12llu, %11llu bytes: %08x\n", name, (unsigned long long)(a), (unsigned long long)(n), c_ ^ 0xFFFFFFFFu); } while (0)
        char nm[48];
        PSUM ("header", 0, WVPAK_HDR);
        for (uint32_t t = 0; t < nt; t++) { snprintf (nm, sizeof nm, "track %u entry", t + 1); PSUM (nm, to + (uint64_t)t * WVPAK_TRK, WVPAK_TRK); }
        for (uint32_t a = 0; a < na; a++) { snprintf (nm, sizeof nm, "album %u", a + 1); PSUM (nm, ao + (uint64_t)a * WVPAK_ALB, WVPAK_ALB); }
        PSUM ("gap (table)", ao + (uint64_t)na * WVPAK_ALB, co - (ao + (uint64_t)na * WVPAK_ALB));
        for (uint32_t c = 0; c < nc; c++) { snprintf (nm, sizeof nm, "cover %u", c); PSUM (nm, co + (uint64_t)c * WVPAK_COVER_SLOT, WVPAK_COVER_SLOT); }
        PSUM ("gap (covers)", co + (uint64_t)nc * WVPAK_COVER_SLOT, so - (co + (uint64_t)nc * WVPAK_COVER_SLOT));
        for (uint32_t t = 0, sg = 0; t < nt; t++) {
            const uint8_t *e = pk + to + (uint64_t)t * WVPAK_TRK;
            if (wp_get16 (e + WT_IN_SEG) != 0) continue;
            snprintf (nm, sizeof nm, "segment %u", sg++);
            PSUM (nm, wp_get64 (e + WT_SEG_START), wp_get64 (e + WT_SEG_END) - wp_get64 (e + WT_SEG_START));
        }
        PSUM ("end", so + sl, pk_n - (so + sl));
    }
    printf (bad ? "PROBLEMS\n" : "OK\n");
    return bad;
}
