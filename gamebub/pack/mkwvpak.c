// SPDX-License-Identifier: BSD-3-Clause
/* mkwvpak.c -- builds a Game Bub pack file (.wvpak, wvpak.h) from a music folder. BSD.
 *
 *   mkwvpak [options] MUSIC_FOLDER OUT.wvpak
 *     --name TEXT      the pack's name (default: the folder's name)
 *     --datamax N      DATA frame payload (default 2048, the largest; the stream is the same music either way)
 *     --no-wvc         ignore correction files (hybrid files then play lossy)
 *     --dsd-rate R     DSD is played as PCM at R (44100 default, 88200, 176400)
 *     -q               only errors
 *     --manifest FILE  write "segment in_segment path" per track (the core's simulation: gamebub/pack/sim)
 *     --trim S L       (tests) each file from S seconds, L seconds long
 *
 * Every folder under MUSIC_FOLDER (itself included) that holds .wv files is an album; albums in name order (of their paths,
 * letter case ignored, as the Tang player sorts), and in each the .wv files in name order. The stream is recorded by running the
 * player engine (common/c/m5_player.c) against a pretend FPGA that always has room: the frames are what any board's firmware
 * sends while playing the album through, gapless joins of files of the same format included (a new album always starts a new
 * segment). Files the Game Bub core cannot play (float samples, sample rates its DAC cannot be set to, unreadable files) are
 * left out, with a note.
 * Tags (title, artist, album: APEv2, else ID3v1) and covers (embedded, else cover.jpg / folder.jpg / front.jpg) are found as the
 * Tang player finds them (tang/player_fw/tags.c, cover.c) and stored ready for the screen: Latin-1 cells, 120 x 120 RGB555.
 */
#define _FILE_OFFSET_BITS 64
#define _GNU_SOURCE
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ff.h"
#include "m2_proto.h"
#include "m5_player.h"
#include "wvs.h"
#include "tags.h"
#include "cover.h"
#include "wvpak.h"
#include "pack_os.h"

#define TOOL_NAME "mkwvpak 1 (2026-12-08)"

extern char ff_root[512];
uint32_t now_ms (void) { return 0; }          /* (cover.c times its card reads) */
static int quiet;
static void note (const char *fmt, ...) { va_list a; if (quiet) return; va_start (a, fmt); vprintf (fmt, a); va_end (a); }
static void die (const char *fmt, ...) { va_list a; va_start (a, fmt); fprintf (stderr, "mkwvpak: "); vfprintf (stderr, fmt, a); va_end (a); fputc ('\n', stderr); exit (1); }
static void *xrealloc (void *p, size_t n) { p = realloc (p, n); if (!p) die ("out of memory"); return p; }
static char *xstrdup (const char *s) { char *d = strdup (s); if (!d) die ("out of memory"); return d; }

/* the ui's sort (tang/player_fw/ui.inc.c ci_cmp): bytes, ASCII letter case ignored */
static int ci_cmp (const char *a, const char *b)
{
    for (;; a++, b++) {
        int x = (unsigned char)*a, y = (unsigned char)*b;
        if (x >= 'A' && x <= 'Z') x += 32;
        if (y >= 'A' && y <= 'Z') y += 32;
        if (x != y || !x) return x - y;
    }
}
static int cmp_str (const void *a, const void *b) { return ci_cmp (*(char *const *)a, *(char *const *)b); }
static int is_wv (const char *n)
{
    size_t l = strlen (n);
    return l > 3 && n[l - 3] == '.' && (n[l - 2] == 'w' || n[l - 2] == 'W') && (n[l - 1] == 'v' || n[l - 1] == 'V');
}

/* ---------------- the folders ---------------- */
typedef struct { char *dir; char **files; int nfiles; } album_t;
static album_t *albums; static int nalbums;

void *pd_open (const char *path);                 /* mister/linux/posix_dir.c (ff.h has its own DIR) */
void pd_close (void *d);
int pd_next (void *d, const char *dirpath, char *name, int n, int *isdir, unsigned long long *size);
static void scan (const char *rel)
{
    char full[2048], nm[1024]; void *d; int isdir; unsigned long long sz;
    char **subs = NULL, **wvs = NULL; int nsub = 0, nwv = 0;
    if (rel[0]) snprintf (full, sizeof full, "%s/%s", ff_root, rel); else snprintf (full, sizeof full, "%s", ff_root);
    if (!(d = pd_open (full))) { note ("  (cannot read the folder %s)\n", full); return; }
    while (pd_next (d, full, nm, sizeof nm, &isdir, &sz)) {
        if (nm[0] == '.') continue;
        if (isdir) { subs = xrealloc (subs, sizeof *subs * (size_t)(nsub + 1)); subs[nsub++] = xstrdup (nm); }
        else if (is_wv (nm)) { wvs = xrealloc (wvs, sizeof *wvs * (size_t)(nwv + 1)); wvs[nwv++] = xstrdup (nm); }
    }
    pd_close (d);
    if (nwv) {
        qsort (wvs, (size_t)nwv, sizeof *wvs, cmp_str);
        albums = xrealloc (albums, sizeof *albums * (size_t)(nalbums + 1));
        albums[nalbums].dir = xstrdup (rel); albums[nalbums].files = wvs; albums[nalbums].nfiles = nwv; nalbums++;
    }
    qsort (subs, (size_t)nsub, sizeof *subs, cmp_str);
    for (int i = 0; i < nsub; i++) {
        char r[2048];
        if (rel[0]) snprintf (r, sizeof r, "%s/%s", rel, subs[i]); else snprintf (r, sizeof r, "%s", subs[i]);
        scan (r);
        free (subs[i]);
    }
    free (subs);
}

/* ---------------- the tracks ---------------- */
typedef struct {
    char path[2048];                       /* relative to the music folder */
    int album, num;
    wvs_info_t info;
    int cover;
    uint8_t ent[WVPAK_TRK];
} track_t;
static track_t *tracks; static int ntracks;

/* the Game Bub core's DAC (m5_play.v, DUAL): exactly 45.1584 or 49.152 MHz / (256 N), N = 1 .. 32 */
static int rate_ok (long r)
{
    for (int n = 1; n <= 32; n++) if ((long long)r * 256 * n == 45158400LL || (long long)r * 256 * n == 49152000LL) return 1;
    return 0;
}

static void cells (uint8_t *o, const char *s, int n)
{
    int k = text_cells (s, o, n, 0);
    for (; k < n; k++) o[k] = ' ';
}

/* ---------------- the covers ---------------- */
typedef struct { char key[2100]; } cover_key_t;
static cover_key_t *ckeys; static int ncovers;
static uint8_t *cover_px;                  /* ncovers x WVPAK_COVER_SLOT */
static uint8_t *cov_dst;
static void cov_row (int row, const uint16_t *px, void *ctx)
{
    (void)ctx;
    for (int c = 0; c < (int)WVPAK_COVER_N; c++) {
        uint32_t v = px[c];                 /* RGB565 -> RGB555 */
        uint32_t o = ((v >> 11) & 31u) << 10 | ((v >> 6) & 31u) << 5 | (v & 31u);
        wp_put16 (cov_dst + 2 * ((uint32_t)row * WVPAK_COVER_N + (uint32_t)c), o);
    }
}
static int cover_of (const track_t *t, const char *dir)
{
    char src[2048], key[2100]; uint32_t off = 0, len = 0; int emb = 0;
    if (!cover_find (t->path, dir, src, sizeof src, &off, &len, &emb)) return (int)WVPAK_NO_COVER;
    snprintf (key, sizeof key, "%s@%u", src, (unsigned)off);
    for (int i = 0; i < ncovers; i++) if (!strcmp (ckeys[i].key, key)) return i;
    ckeys = xrealloc (ckeys, sizeof *ckeys * (size_t)(ncovers + 1));
    cover_px = xrealloc (cover_px, (size_t)(ncovers + 1) * WVPAK_COVER_SLOT);
    cov_dst = cover_px + (size_t)ncovers * WVPAK_COVER_SLOT;
    memset (cov_dst, 0, WVPAK_COVER_SLOT);
    int r = cover_decode (src, off, len, cov_row, NULL, NULL);
    if (r != COVER_OK) {
        note ("  cover %s: %s (none shown)\n", src, r == COVER_E_FORMAT ? "not a baseline JPEG" : r == COVER_E_SIZE ? "too large" : "read error");
        return (int)WVPAK_NO_COVER;
    }
    snprintf (ckeys[ncovers].key, sizeof ckeys[ncovers].key, "%s", key);
    note ("  cover %d: %s%s\n", ncovers, emb ? "embedded in " : "", src);
    return ncovers++;
}

/* ---------------- the recording ---------------- */
static FILE *out;
static uint64_t pos;                       /* where the next stream byte goes (file offset) */
static uint32_t max_frame;
static void put (const uint8_t *b, int n)
{
    if (n && fwrite (b, 1, (size_t)n, out) != (size_t)n) die ("write failed");
    pos += (uint64_t)n;
}
/* a STATUS from the pretend FPGA: everything sent has been consumed, the RESET is confirmed (all counters 0 before anything
   follows it), and the segment has played up to `played` (so the engine's ring of joined tracks moves on) */
static void status (uint32_t cons, uint32_t cons2, uint32_t descs, uint32_t played, uint32_t now)
{
    uint8_t pl[100], f[120]; int n;
    memset (pl, 0, sizeof pl);
    m2_put32 (pl + 3, cons); m2_put32 (pl + 7, descs); m2_put32 (pl + 40, played);
    m2_put32 (pl + 72, 0x1FFu | 0x80u);    /* capabilities: the correction FIFO, DSD256 (the Game Bub's 75 MHz build) */
    m2_put32 (pl + 80, cons2);
    n = m2_frame_encode (f, M2_T_STATUS, 0, pl, (uint16_t)sizeof pl);
    m5p_rx (f, n, now);
}

static wvs_opts_t opts;

/* one segment, from track first: returns the number of tracks in it */
static int record_segment (int first, int last_of_album, int seg)
{
    static uint8_t buf[8 + M2_MAXPL + 8 + 64];
    uint32_t now = 1, cons = 0, cons2 = 0, descs = 0, played = 0;
    uint8_t start_pl[16]; int start_len = -1, ncfg = 0, given = 1, idle = 0, ended = 0;
    uint64_t seg_start = pos;
    m5p_status_t st;
    track_t *t0 = &tracks[first];
    if (m5p_start (t0->path, &opts, now)) { m5p_get (&st); die ("%s: %s", t0->path, st.msg); }
    if (first + 1 <= last_of_album) m5p_set_next (tracks[first + 1].path);
    wp_put64 (t0->ent + WT_ENTRY_OFF, seg_start);
    t0->ent[WT_PRO_LEN] = 0;
    while (!ended) {
        /* one frame at a time (room for the largest): the next file must be given (m5p_set_next) before the engine reaches the
           END of the one just joined, as the boards' firmware does while the FPGA's FIFO paces it */
        int n = m5p_tx (buf, 8 + M2_MAXPL + 8, now);
        for (int i = 0; i < n;) {
            uint8_t type = buf[i + 1]; uint16_t sq = (uint16_t)m2_get16 (buf + i + 2), len = (uint16_t)m2_get16 (buf + i + 4);
            int fl = 8 + len;
            if (i + fl > n) die ("internal: a frame cut short");
            if ((uint32_t)fl > max_frame) max_frame = (uint32_t)fl;
            if (type == M2_T_DATA) cons += len;
            else if (type == M2_T_DATA2) cons2 += len;
            else if (type == M2_T_BLOCK) descs++;
            else if (type == M2_T_CONTROL && len >= 1 && buf[i + 6] == M2_C_START && start_len < 0) {
                start_len = len < sizeof start_pl ? len : (int)sizeof start_pl; memcpy (start_pl, buf + i + 6, (size_t)start_len);
            } else if (type == M2_T_CONTROL && len >= 1 && buf[i + 6] == M2_C_END) ended = 1;
            else if (type == M2_T_CONFIG && ncfg++ > 0) {
                /* a joined file's CONFIG: that track's entry point */
                track_t *t = &tracks[first + ncfg - 1];
                uint8_t *p = t->ent + WT_PROLOGUE; int k;
                if (first + ncfg - 1 > last_of_album || start_len < 0) die ("internal: a join without its file");
                k = m2_frame_encode (p, M2_T_RESET, (uint16_t)(sq - 1), NULL, 0);
                k += m2_frame_encode (p + k, M2_T_CONTROL, (uint16_t)(sq - 1), start_pl, (uint16_t)start_len);
                if (k > (int)WVPAK_PROLOGUE_MAX) die ("internal: prologue too long");
                t->ent[WT_PRO_LEN] = (uint8_t)k;
                wp_put64 (t->ent + WT_ENTRY_OFF, pos + (uint64_t)i);
                played = wp_get32 (t->ent + WT_SEG_FRAME);
            }
            i += fl;
        }
        put (buf, n);
        status (cons, cons2, descs, played, now);
        m5p_get (&st);
        if (st.state == M5P_ERROR) die ("%s: %s", tracks[first + st.segment_files - 1].path, st.msg);
        if (st.segment_files > given && first + st.segment_files <= last_of_album) {
            given = st.segment_files; m5p_set_next (tracks[first + given].path);
        }
        if (n == 0 && ++idle > 1000) die ("internal: the engine stopped at %s", tracks[first].path);
        if (n) idle = 0;
        now++;
    }
    if (ncfg != st.segment_files) die ("internal: %d CONFIGs for %d files", ncfg, st.segment_files);
    m5p_stop ();
    for (int k = 0; k < st.segment_files; k++) {
        track_t *t = &tracks[first + k];
        wp_put64 (t->ent + WT_SEG_START, seg_start); wp_put64 (t->ent + WT_SEG_END, pos);
        wp_put32 (t->ent + WT_SEG, (uint32_t)seg); wp_put16 (t->ent + WT_IN_SEG, (uint32_t)k);
    }
    return st.segment_files;
}

int main (int argc, char **argv)
{
    const char *name = NULL, *folder = NULL, *outp = NULL, *manp = NULL; int a;
    os_args (&argc, &argv);                  /* (Windows: the arguments as UTF-8) */
    wvs_default_opts (&opts);
    opts.wvc = 1; opts.fixed = 1; opts.datamax = 2048;
    for (a = 1; a < argc; a++) {
        if (!strcmp (argv[a], "--name") && a + 1 < argc) name = argv[++a];
        else if (!strcmp (argv[a], "--datamax") && a + 1 < argc) opts.datamax = atoi (argv[++a]);
        else if (!strcmp (argv[a], "--no-wvc")) opts.wvc = 0;
        else if (!strcmp (argv[a], "--dsd-rate") && a + 1 < argc) opts.dsd_rate = (uint32_t)atol (argv[++a]);
        else if (!strcmp (argv[a], "-q")) quiet = 1;
        else if (!strcmp (argv[a], "--manifest") && a + 1 < argc) manp = argv[++a];
        else if (!strcmp (argv[a], "--trim") && a + 2 < argc) { opts.trim_start_s = atof (argv[a + 1]); opts.trim_len_s = atof (argv[a + 2]); a += 2; }
        else if (argv[a][0] == '-' && argv[a][1]) die ("unknown option %s", argv[a]);
        else if (!folder) folder = argv[a];
        else if (!outp) outp = argv[a];
        else die ("too many arguments");
    }
    if (!folder || !outp) {
        fprintf (stderr, "usage: mkwvpak [--name TEXT] [--datamax N] [--no-wvc] [--dsd-rate R] [-q] MUSIC_FOLDER OUT.wvpak\n");
        return 2;
    }
    if (opts.datamax < 16 || opts.datamax > M2_MAXPL) die ("--datamax must be 16 .. %d", M2_MAXPL);
    if (opts.dsd_rate != 44100 && opts.dsd_rate != 88200 && opts.dsd_rate != 176400) die ("--dsd-rate must be 44100, 88200 or 176400");
    snprintf (ff_root, sizeof ff_root, "%s", folder);
    { size_t l = strlen (ff_root);
      while (l > 1 && (ff_root[l - 1] == '/' || ff_root[l - 1] == '\\') && !(l == 3 && ff_root[1] == ':')) ff_root[--l] = 0; }
    if (!name) {
        const char *s = ff_root, *q;
        for (q = ff_root; *q; q++) if ((*q == '/' || *q == '\\') && q[1]) s = q + 1;
        name = s;
    }

    scan ("");
    if (!nalbums) die ("no .wv files under %s", folder);

    /* each file once on its own: can the core play it, its length, tags and cover */
    for (int al = 0; al < nalbums; al++) {
        album_t *A = &albums[al]; int num = 0;
        note ("album %d: %s\n", al, A->dir[0] ? A->dir : "(the folder itself)");
        for (int f = 0; f < A->nfiles; f++) {
            track_t t; char msg[256]; uint8_t fr[8 + M2_MAXPL + 8]; int n;
            memset (&t, 0, sizeof t);
            if (A->dir[0]) snprintf (t.path, sizeof t.path, "%s/%s", A->dir, A->files[f]); else snprintf (t.path, sizeof t.path, "%s", A->files[f]);
            if (wvs_open (t.path, &opts, NULL, NULL, msg, sizeof msg)) { note ("  %s: left out (%s)\n", A->files[f], msg); continue; }
            while ((n = wvs_next (fr)) > 0) {}
            wvs_info (&t.info);
            wvs_close ();
            if (n < 0) { note ("  %s: left out (%s)\n", A->files[f], wvs_message ()); continue; }
            if (t.info.is_float) { note ("  %s: left out (floating-point samples: the FPGA decoder plays integer samples)\n", A->files[f]); continue; }
            if (!rate_ok (t.info.rate)) { note ("  %s: left out (%ld Hz: the Game Bub core plays 44.1 / 88.2 / 176.4 kHz, 48 / 96 / 192 kHz and their divisions)\n", A->files[f], t.info.rate); continue; }
            if (t.info.frames <= 0) { note ("  %s: left out (no audio)\n", A->files[f]); continue; }
            t.album = al; t.num = ++num;
            {
                tags_t tg; char fb[512]; const char *base = A->files[f]; size_t l;
                tags_read (t.path, &tg);
                snprintf (fb, sizeof fb, "%s", base); l = strlen (fb); if (l > 3) fb[l - 3] = 0;
                cells (t.ent + WT_TITLE, tg.title[0] ? tg.title : fb, WT_TITLE_N);
                cells (t.ent + WT_ARTIST, tg.artist, WT_ARTIST_N);
                { const char *s = strrchr (A->dir, '/'); s = s ? s + 1 : A->dir[0] ? A->dir : name;
                  cells (t.ent + WT_ALBUMNAME, tg.album[0] ? tg.album : s, WT_ALBUM_N); }
            }
            t.cover = cover_of (&t, A->dir);
            wp_put32 (t.ent + WT_COVER, (uint32_t)t.cover);
            wp_put32 (t.ent + WT_FRAMES, (uint32_t)t.info.frames);
            wp_put32 (t.ent + WT_RATE, (uint32_t)t.info.rate);
            t.ent[WT_BITS] = (uint8_t)t.info.bits; t.ent[WT_CH] = (uint8_t)t.info.channels;
            t.ent[WT_DSD] = (uint8_t)(t.info.is_dsd ? t.info.dsd_mult_log2 - 1 : 0);
            t.ent[WT_HYBRID] = (uint8_t)((t.info.hybrid ? 1 : 0) | (t.info.wvc_used > 0 ? 2 : 0));
            wp_put32 (t.ent + WT_ALBUM, (uint32_t)al); wp_put16 (t.ent + WT_NUM, (uint32_t)t.num);
            tracks = xrealloc (tracks, sizeof *tracks * (size_t)(ntracks + 1));
            tracks[ntracks++] = t;
            note ("  %2d %s: %ld Hz, %d bits, %d ch%s%s, %.1f s\n", t.num, A->files[f], t.info.rate, t.info.bits, t.info.channels,
                  t.info.is_dsd ? (t.info.dsd_mult_log2 == 2 ? ", DSD64" : t.info.dsd_mult_log2 == 3 ? ", DSD128" : ", DSD256") : "",
                  t.info.wvc_used > 0 ? ", lossless with .wvc" : t.info.hybrid ? ", hybrid (lossy)" : "", (double)t.info.frames / (double)t.info.rate);
        }
    }
    if (!ntracks) die ("nothing playable");

    /* the albums: runs of tracks from one folder (folders whose files were all left out have none) */
    int nalb = 0; uint8_t *alb = NULL;
    for (int i = 0; i < ntracks;) {
        int k = i; double secs = 0;
        while (k < ntracks && tracks[k].album == tracks[i].album) { secs += (double)tracks[k].info.frames / (double)tracks[k].info.rate; k++; }
        alb = xrealloc (alb, (size_t)(nalb + 1) * WVPAK_ALB);
        uint8_t *a = alb + (size_t)nalb * WVPAK_ALB; memset (a, 0, WVPAK_ALB);
        wp_put32 (a + WA_FIRST, (uint32_t)i); wp_put32 (a + WA_NTRACKS, (uint32_t)(k - i));
        wp_put32 (a + WA_COVER, (uint32_t)tracks[i].cover); wp_put32 (a + WA_SECONDS, (uint32_t)(secs + 0.5));
        memcpy (a + WA_NAME, tracks[i].ent + WT_ALBUMNAME, 48); memcpy (a + WA_ARTIST, tracks[i].ent + WT_ARTIST, 48);
        for (int j = i; j < k; j++) wp_put32 (tracks[j].ent + WT_ALBUM, (uint32_t)nalb);
        nalb++; i = k;
    }

    /* where everything goes */
    uint64_t trk_off = WVPAK_HDR;
    uint64_t alb_off = trk_off + (uint64_t)ntracks * WVPAK_TRK;
    uint64_t cov_off = (alb_off + (uint64_t)nalb * WVPAK_ALB + 4095u) & ~(uint64_t)4095u;
    uint64_t str_off = (cov_off + (uint64_t)ncovers * WVPAK_COVER_SLOT + WVPAK_STREAM_ALIGN - 1) & ~(uint64_t)(WVPAK_STREAM_ALIGN - 1);
    if (!(out = os_fopen (outp, "wb"))) die ("cannot write %s", outp);
    if (os_seek (out, str_off)) die ("seek failed");
    pos = str_off;

    /* the stream: per album, segment after segment */
    m5p_set_window (1L << 30, 1L << 30, 1 << 20);
    int nsegs = 0;
    for (int i = 0; i < ntracks;) {
        int last = i; uint32_t f = 0;
        while (last + 1 < ntracks && tracks[last + 1].album == tracks[i].album) last++;
        /* the segment frame counts, assuming every file of the album joins (only the joined ones' are used) */
        for (int k = i; k <= last; k++) { wp_put32 (tracks[k].ent + WT_SEG_FRAME, f); f += (uint32_t)tracks[k].info.frames; }
        while (i <= last) {
            uint32_t base = wp_get32 (tracks[i].ent + WT_SEG_FRAME);
            for (int k = i; k <= last; k++) wp_put32 (tracks[k].ent + WT_SEG_FRAME, wp_get32 (tracks[k].ent + WT_SEG_FRAME) - base);
            int n = record_segment (i, last, nsegs++);
            if (n > 1) note ("segment %d: %d files joined gaplessly\n", nsegs - 1, n);
            i += n;
        }
    }
    for (int i = 0; i < ntracks; i++) {
        int k = i; while (k < ntracks && wp_get32 (tracks[k].ent + WT_SEG) == wp_get32 (tracks[i].ent + WT_SEG)) k++;
        wp_put32 (tracks[i].ent + WT_NEXT_TRK, (uint32_t)k);
    }
    /* the file's end padded to a 16-byte multiple: the core reads whole 32-bit words (the QSPI bus drops a partial last one) */
    { static const uint8_t z[16]; int padn = (int)((16 - pos % 16) % 16); if (padn) { if (fwrite (z, 1, (size_t)padn, out) != (size_t)padn) die ("write failed"); } }
    uint64_t str_len = pos - str_off;
    if (pos > 0xFFFFFFFFull) die ("the pack would be %.2f GB: the Game Bub's card (FAT32) holds files up to 4 GB; make several packs", (double)pos / 1e9);

    /* the header, the track table, the covers */
    {
        uint8_t h[WVPAK_HDR]; memset (h, 0, sizeof h);
        memcpy (h + WH_MAGIC, WVPAK_MAGIC, 8);
        wp_put32 (h + WH_VERSION, WVPAK_VERSION); wp_put32 (h + WH_HDR_SIZE, WVPAK_HDR);
        wp_put32 (h + WH_NTRACKS, (uint32_t)ntracks); wp_put32 (h + WH_TRK_SIZE, WVPAK_TRK); wp_put64 (h + WH_TRK_OFF, trk_off);
        wp_put32 (h + WH_NCOVERS, (uint32_t)ncovers); wp_put32 (h + WH_COVER_N, WVPAK_COVER_N); wp_put64 (h + WH_COVER_OFF, cov_off);
        wp_put32 (h + WH_COVER_SLOT, WVPAK_COVER_SLOT); wp_put32 (h + WH_NSEGS, (uint32_t)nsegs);
        wp_put64 (h + WH_STREAM_OFF, str_off); wp_put64 (h + WH_STREAM_LEN, str_len);
        wp_put32 (h + WH_DATAMAX, (uint32_t)opts.datamax); wp_put32 (h + WH_DSD_RATE, opts.dsd_rate);
        wp_put32 (h + WH_FLAGS, opts.wvc ? 1u : 0u); wp_put32 (h + WH_NALBUMS, (uint32_t)nalb);
        wp_put64 (h + WH_ALB_OFF, alb_off); wp_put32 (h + WH_ALB_SIZE, WVPAK_ALB); wp_put32 (h + WH_MAX_FRAME, max_frame);
        snprintf ((char *)h + WH_TOOL, 64, "%s", TOOL_NAME);
        cells (h + WH_NAME, name, 64);
        if (os_seek (out, 0) || fwrite (h, 1, sizeof h, out) != sizeof h) die ("write failed");
        for (int i = 0; i < ntracks; i++) if (fwrite (tracks[i].ent, 1, WVPAK_TRK, out) != WVPAK_TRK) die ("write failed");
        /* the gaps (after the table, after the covers) written as zeros, not left to the seek: a file extended by seeking past
           its end need not read back as zeros everywhere */
        {
            static const uint8_t zero[4096];
            if (nalb && fwrite (alb, 1, (size_t)nalb * WVPAK_ALB, out) != (size_t)nalb * WVPAK_ALB) die ("write failed");
            uint64_t at = alb_off + (uint64_t)nalb * WVPAK_ALB;
            while (at < cov_off) { size_t k = (size_t)(cov_off - at < sizeof zero ? cov_off - at : sizeof zero); if (fwrite (zero, 1, k, out) != k) die ("write failed"); at += k; }
            if (ncovers && fwrite (cover_px, 1, (size_t)ncovers * WVPAK_COVER_SLOT, out) != (size_t)ncovers * WVPAK_COVER_SLOT) die ("write failed");
            at = cov_off + (uint64_t)ncovers * WVPAK_COVER_SLOT;
            while (at < str_off) { size_t k = (size_t)(str_off - at < sizeof zero ? str_off - at : sizeof zero); if (fwrite (zero, 1, k, out) != k) die ("write failed"); at += k; }
        }
        if (fclose (out)) die ("write failed");
    }
    if (manp) {
        FILE *m = os_fopen (manp, "w");
        if (!m) die ("cannot write %s", manp);
        for (int i = 0; i < ntracks; i++) fprintf (m, "%u %u %s/%s\n", wp_get32 (tracks[i].ent + WT_SEG), wp_get16 (tracks[i].ent + WT_IN_SEG), ff_root, tracks[i].path);
        fclose (m);
    }
    note ("%s: %d tracks in %d albums (%d segments), %d covers, stream %.1f MB, file %.1f MB\n", outp, ntracks, nalb, nsegs, ncovers,
          (double)str_len / 1e6, (double)pos / 1e6);
    return 0;
}
