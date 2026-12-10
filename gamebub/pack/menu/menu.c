// SPDX-License-Identifier: BSD-3-Clause
/* menu.c -- the Game Bub pack core's menu (gbpk_menu.v's processor). BSD.
 *
 * The screen is 40 x 12 cells of 6 x 13 pixels (240 x 160, shown 3 times larger),
 * with the album cover (120 x 120) at its left on the now-playing view. Three views:
 *   ALBUMS   the pack's albums (header: the pack's name)                     A: its tracks
 *   TRACKS   one album's tracks                                              A: play from this one; B: back to the albums
 *   PLAYING  the cover, title, artist, album, format, time, track number     B: back to the list
 * Everywhere: up / down (held: repeats) move, L / R a page, START pause / resume, SELECT the playing view <-> the list,
 * left / right the previous / next track while something plays.
 * Nothing plays until a track is chosen; playing on goes through the whole pack in order (the reader's job).
 * The pack's tables are read through the reader's spare FileRead into BUF; the cover straight into the cover's memory.
 */
#include <stdint.h>
#include "../wvpak.h"
void *memcpy (void *d, const void *s, unsigned int n);   /* (rt.c) */

#define IO   ((volatile uint32_t *)0x10000000u)
#define TXT  ((volatile uint32_t *)0x20000000u)
enum { IO_BTN = 0, IO_MS = 1, IO_COVER = 2, IO_PLAY = 3, IO_PAUSE = 4, IO_READER = 5, IO_RUN = 6, IO_PLAYED = 7, IO_FLAGS = 8,
       IO_AUX_ADDR = 9, IO_AUX_OFF = 10, IO_AUX_LEN = 11, IO_AUX_ST = 12, IO_AUX_GOT = 13 };
enum { B_A = 1, B_B = 2, B_X = 4, B_Y = 8, B_UP = 16, B_DOWN = 32, B_LEFT = 64, B_RIGHT = 128, B_L = 256, B_R = 512, B_START = 1024,
       B_SELECT = 2048 };
#define COLS 40
#define ROWS 12
#define X_TEXT 21                                   /* the now-playing text's column: a 6-pixel gap after the 120-pixel cover */
#define LIST (ROWS - 3)                             /* list rows (1 .. ROWS - 3; then a blank row, the status line) */
#define BUF  ((uint8_t *)0x2400u)                   /* 3 KB: the tables (host bus 0x0005_2400) */
#define BUF_HOST 0x00052400u
#define COVER_HOST 0x00030000u
enum { A_NORM = 0, A_SEL = 1, A_HEAD = 2, A_DIM = 3 };

/* ---------------- the screen ---------------- */
static void put (int r, int c, int ch, int attr) { if (r >= 0 && r < ROWS && c >= 0 && c < COLS) TXT[r * COLS + c] = ((uint32_t)attr << 8) | (uint8_t)ch; }
static void fill (int r, int c0, int c1, int attr) { for (int c = c0; c < c1; c++) put (r, c, ' ', attr); }
static int text (int r, int c, int cmax, const char *s, int attr) { while (*s && c < cmax) put (r, c++, (uint8_t)*s++, attr); return c; }
/* n cells (Latin-1, space-padded) from the pack: their length without the padding */
static int cells_len (const uint8_t *s, int n) { while (n > 0 && s[n - 1] == ' ') n--; return n; }
static int cells (int r, int c, int cmax, const uint8_t *s, int n, int attr) { n = cells_len (s, n); for (int i = 0; i < n && c < cmax; i++) put (r, c++, s[i], attr); return c; }
/* cells over several rows, broken at spaces: rows used */
static int wrap (int r, int c0, int c1, int rmax, const uint8_t *s, int n, int attr)
{
    int w = c1 - c0, i = 0, used = 0; n = cells_len (s, n);
    while (i < n && r < rmax) {
        int k = n - i < w ? n - i : w;
        if (i + k < n) { int j = k; while (j > 0 && s[i + j] != ' ') j--; if (j > w / 2) k = j; }   /* break at a space */
        for (int q = 0; q < k; q++) put (r, c0 + q, s[i + q], attr);
        fill (r, c0 + k, c1, attr);
        i += k; while (i < n && s[i] == ' ') i++;
        r++; used++;
    }
    return used;
}
static char *utoa (char *o, uint32_t v, int width)  /* (zero-padded to width) */
{
    char t[12]; int n = 0;
    do { t[n++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (n < width) t[n++] = '0';
    while (n) *o++ = t[--n];
    *o = 0;
    return o;
}
static char *mmss (char *o, uint32_t s) { o = utoa (o, s / 60, 1); *o++ = ':'; return utoa (o, s % 60, 2); }

/* ---------------- the pack ---------------- */
static uint32_t ms (void) { return IO[IO_MS]; }
static int fetch (uint32_t off, uint32_t len, uint32_t host)
{
    IO[IO_AUX_ADDR] = host; IO[IO_AUX_OFF] = off; IO[IO_AUX_LEN] = len;
    while (IO[IO_AUX_ST] & 1) ;
    return !(IO[IO_AUX_ST] & 2) && IO[IO_AUX_GOT] >= len;
}
static uint32_t ntracks, nalbums, trk_off, alb_off, cov_off;
static uint8_t pack_name[64];
static int read_header (void)
{
    if (!fetch (0, 256, BUF_HOST)) return 0;
    if (wp_get32 (BUF + WH_VERSION) != WVPAK_VERSION) return -1;
    ntracks = wp_get32 (BUF + WH_NTRACKS); nalbums = wp_get32 (BUF + WH_NALBUMS);
    trk_off = (uint32_t)wp_get64 (BUF + WH_TRK_OFF); alb_off = (uint32_t)wp_get64 (BUF + WH_ALB_OFF); cov_off = (uint32_t)wp_get64 (BUF + WH_COVER_OFF);
    memcpy (pack_name, BUF + WH_NAME, 64);
    return ntracks != 0 && nalbums != 0;
}

/* ---------------- what plays ---------------- */
typedef struct {
    int valid; uint32_t trk;
    uint32_t seg_frame, frames, rate, next_trk, cover, album, num, album_n;
    uint8_t bits, ch, dsd, hyb;
    uint8_t title[WT_TITLE_N], artist[WT_ARTIST_N], album_name[WT_ALBUM_N];
} cur_t;
static cur_t cur;                                   /* the track playing */
static uint32_t run_start, run_count = 0xFFFFFFFFu, run_base;   /* the run (from a jump or a segment start): its first track and its seg_frame */
static int load_entry (uint32_t t, cur_t *e)
{
    const uint8_t *b = BUF + 2048;                  /* (the last KB: the lists use the first two) */
    if (!fetch (trk_off + t * WVPAK_TRK, WVPAK_TRK, BUF_HOST + 2048)) return 0;
    e->valid = 1; e->trk = t;
    e->seg_frame = wp_get32 (b + WT_SEG_FRAME); e->frames = wp_get32 (b + WT_FRAMES); e->rate = wp_get32 (b + WT_RATE);
    e->next_trk = wp_get32 (b + WT_NEXT_TRK); e->cover = wp_get32 (b + WT_COVER); e->album = wp_get32 (b + WT_ALBUM); e->num = wp_get16 (b + WT_NUM);
    e->bits = b[WT_BITS]; e->ch = b[WT_CH]; e->dsd = b[WT_DSD]; e->hyb = b[WT_HYBRID];
    memcpy (e->title, b + WT_TITLE, WT_TITLE_N); memcpy (e->artist, b + WT_ARTIST, WT_ARTIST_N); memcpy (e->album_name, b + WT_ALBUMNAME, WT_ALBUM_N);
    e->album_n = 0;
    if (fetch (alb_off + e->album * WVPAK_ALB, WVPAK_ALB, BUF_HOST + 2304)) e->album_n = wp_get32 (BUF + 2304 + WA_NTRACKS);
    return 1;
}
static uint32_t shown_cover = WVPAK_NO_COVER;
static void cover_for (uint32_t c, int want)
{
    if (!want || c == WVPAK_NO_COVER) { IO[IO_COVER] = 0; return; }
    if (c != shown_cover) {
        IO[IO_COVER] = 0;                           /* hidden while it is written */
        /* in two halves (FileReads of at most 16 KB, as the stream's) */
        uint32_t half = WVPAK_COVER_N * WVPAK_COVER_N, o = cov_off + c * WVPAK_COVER_SLOT;
        if (!fetch (o, half, COVER_HOST) || !fetch (o + half, half, COVER_HOST + half)) { shown_cover = WVPAK_NO_COVER; return; }
        shown_cover = c;
    }
    IO[IO_COVER] = 1;
}
static int playing (void) { return run_count != 0xFFFFFFFFu && cur.valid; }
/* follow the reader: a new run (jump, next segment), and the track inside a gapless run from the frames played */
static int follow (void)
{
    uint32_t run = IO[IO_RUN], changed = 0;
    if ((run >> 16) != run_count) {
        run_count = run >> 16; run_start = run & 0xFFFF;
        if (load_entry (run_start, &cur)) { run_base = cur.seg_frame; changed = 1; }
    }
    if (cur.valid) {
        uint32_t played = IO[IO_PLAYED];
        while (cur.trk + 1 < cur.next_trk && played >= cur.seg_frame + cur.frames - run_base) {
            if (!load_entry (cur.trk + 1, &cur)) break;
            changed = 1;
        }
    }
    return changed;
}
static uint32_t position_s (void)                   /* seconds into the playing track */
{
    uint32_t p = IO[IO_PLAYED], at = cur.seg_frame - run_base;
    if (!cur.rate) return 0;
    p = p > at ? p - at : 0;
    if (p > cur.frames) p = cur.frames;
    return p / cur.rate;
}

/* ---------------- the views ---------------- */
enum { V_ALBUMS, V_TRACKS, V_PLAYING };
static int view = V_ALBUMS;
static uint32_t alb_sel, alb_top, trk_sel, trk_top, trk_album, trk_first, trk_n;
static int paused;

static void status_line (void)
{
    char t[16], *o;
    fill (ROWS - 1, 0, COLS, A_DIM);
    if (!playing ()) { text (ROWS - 1, 0, COLS, view == V_TRACKS ? "A: play  B: albums" : "A: open the album", A_DIM); return; }
    int c = text (ROWS - 1, 0, COLS, paused ? "|| " : "> ", A_DIM);
    o = mmss (t, position_s ()); *o = 0;
    int w = (int)(o - t);
    cells (ROWS - 1, c, COLS - w - 1, cur.title, WT_TITLE_N, A_DIM);
    text (ROWS - 1, COLS - w, COLS, t, A_DIM);
}
static void draw_albums (void)
{
    IO[IO_COVER] = 0;
    fill (0, 0, COLS, A_HEAD); cells (0, 0, COLS, pack_name, 64, A_HEAD);
    if (alb_sel < alb_top) alb_top = alb_sel;
    if (alb_sel >= alb_top + LIST) alb_top = alb_sel - LIST + 1;
    uint32_t n = nalbums - alb_top; if (n > LIST) n = LIST;
    int ok = fetch (alb_off + alb_top * WVPAK_ALB, n * WVPAK_ALB, BUF_HOST);
    for (uint32_t i = 0; i < LIST; i++) {
        int r = 1 + (int)i, attr = (alb_top + i == alb_sel) ? A_SEL : A_NORM;
        fill (r, 0, COLS, attr);
        if (i >= n || !ok) continue;
        const uint8_t *a = BUF + i * WVPAK_ALB;
        int c = cells (r, 1, COLS - 1, a + WA_NAME, 48, attr);
        if (cells_len (a + WA_ARTIST, 48) && c < COLS - 4) { c = text (r, c, COLS - 1, " - ", attr == A_SEL ? A_SEL : A_DIM); cells (r, c, COLS - 1, a + WA_ARTIST, 48, attr == A_SEL ? A_SEL : A_DIM); }
    }
    fill (ROWS - 2, 0, COLS, A_NORM);
    status_line ();
}
static void open_album (uint32_t a)
{
    if (!fetch (alb_off + a * WVPAK_ALB, WVPAK_ALB, BUF_HOST)) return;
    trk_album = a; trk_first = wp_get32 (BUF + WA_FIRST); trk_n = wp_get32 (BUF + WA_NTRACKS);
    trk_sel = 0; trk_top = 0;
    if (playing () && cur.trk >= trk_first && cur.trk < trk_first + trk_n) trk_sel = cur.trk - trk_first;
}
static void draw_tracks (void)
{
    IO[IO_COVER] = 0;
    if (trk_sel < trk_top) trk_top = trk_sel;
    if (trk_sel >= trk_top + LIST) trk_top = trk_sel - LIST + 1;
    uint32_t n = trk_n - trk_top; if (n > 8) n = 8;  /* (8 entries a read: 2 KB) */
    int ok = fetch (trk_off + (trk_first + trk_top) * WVPAK_TRK, n * WVPAK_TRK, BUF_HOST);
    fill (0, 0, COLS, A_HEAD);
    if (ok) cells (0, 0, COLS, BUF + WT_ALBUMNAME, WT_ALBUM_N, A_HEAD);
    for (uint32_t i = 0; i < LIST; i++) {
        uint32_t t = trk_top + i; int r = 1 + (int)i, attr = (t == trk_sel) ? A_SEL : A_NORM;
        if (i == 8 && t < trk_n) { uint32_t m = trk_n - t; if (m > 8) m = 8; ok = fetch (trk_off + (trk_first + t) * WVPAK_TRK, m * WVPAK_TRK, BUF_HOST); }
        fill (r, 0, COLS, attr);
        if (t >= trk_n || !ok) continue;
        const uint8_t *e = BUF + (i & 7) * WVPAK_TRK;
        char num[8]; utoa (num, wp_get16 (e + WT_NUM), 2);
        int c = text (r, 0, COLS, (playing () && cur.trk == trk_first + t) ? ">" : " ", attr);
        c = text (r, c, COLS, num, attr == A_SEL ? A_SEL : A_DIM);
        c = text (r, c, COLS, " ", attr);
        cells (r, c, COLS - 1, e + WT_TITLE, WT_TITLE_N, attr);
    }
    fill (ROWS - 2, 0, COLS, A_NORM);
    status_line ();
}
static uint32_t pl_drawn_s = 0xFFFFFFFFu;
static void draw_playing_time (void)
{
    int x0 = (shown_cover != WVPAK_NO_COVER && cur.cover != WVPAK_NO_COVER) ? X_TEXT : 0;
    char t[24], *o; uint32_t s = position_s ();
    pl_drawn_s = s;
    o = mmss (t, s); *o++ = '/'; o = mmss (o, cur.rate ? cur.frames / cur.rate : 0); *o = 0;
    fill (ROWS - 3, x0, COLS, A_NORM); text (ROWS - 3, x0, COLS, t, A_NORM);
    fill (ROWS - 2, x0, COLS, A_DIM);
    o = utoa (t, cur.num, 1);
    if (cur.album_n) { *o++ = '/'; o = utoa (o, cur.album_n, 1); }
    *o = 0;
    text (ROWS - 2, x0, COLS, t, A_DIM);
    fill (ROWS - 1, x0, COLS, A_DIM); text (ROWS - 1, x0, COLS, paused ? "|| paused" : "> playing", paused ? A_HEAD : A_DIM);
}
static void draw_playing (void)
{
    if (!playing ()) { view = V_ALBUMS; draw_albums (); return; }
    cover_for (cur.cover, 1);
    int x0 = (shown_cover != WVPAK_NO_COVER && cur.cover != WVPAK_NO_COVER) ? X_TEXT : 0;
    for (int r = 0; r < ROWS; r++) fill (r, 0, COLS, A_NORM);
    int r = 0;
    r += wrap (r, x0, COLS, 3, cur.title, WT_TITLE_N, A_HEAD);
    r++;
    r += wrap (r, x0, COLS, r + 2, cur.artist, WT_ARTIST_N, A_NORM);
    r += wrap (r, x0, COLS, ROWS - 4 < r + 2 ? ROWS - 4 : r + 2, cur.album_name, WT_ALBUM_N, A_DIM);
    /* the format: 44.1k 16bit, DSD64, +wvc */
    {
        char t[24], *o = t;
        if (cur.dsd) { const char *d = cur.dsd == 1 ? "DSD64" : cur.dsd == 2 ? "DSD128" : "DSD256"; while (*d) *o++ = *d++; }
        else {
            o = utoa (o, cur.rate / 1000, 1);
            if (cur.rate % 1000) { *o++ = '.'; o = utoa (o, (cur.rate % 1000) / 100, 1); }
            *o++ = 'k'; *o++ = ' '; o = utoa (o, cur.bits, 1); *o++ = 'b';
        }
        if (cur.hyb & 2) { *o++ = ' '; *o++ = '+'; *o++ = 'w'; *o++ = 'v'; *o++ = 'c'; }
        *o = 0;
        text (ROWS - 4, x0, COLS, t, A_DIM);
    }
    draw_playing_time ();
}
static void redraw (void) { if (view == V_ALBUMS) draw_albums (); else if (view == V_TRACKS) draw_tracks (); else draw_playing (); }

static void play_track (uint32_t t)
{
    if (t >= ntracks) return;
    paused = 0; IO[IO_PAUSE] = 0;
    IO[IO_PLAY] = t;
    /* wait for the reader to start the run (the entry is read first) */
    uint32_t before = run_count, t0 = ms ();
    while ((IO[IO_RUN] >> 16) == before && ms () - t0 < 2000) ;
    follow ();
}

int main (void)
{
    for (int r = 0; r < ROWS; r++) fill (r, 0, COLS, A_NORM);
    text (4, 13, COLS, "WavPack player", A_HEAD);
    text (6, 10, COLS, "reading the pack...", A_DIM);
    while (!(IO[IO_READER] & 0x1000)) {
        if ((IO[IO_READER] >> 8) & 15) { text (6, 6, COLS, "no pack (or not a pack file)", A_HEAD); for (;;) ; }
    }
    int h = read_header ();
    if (h < 0) { text (6, 4, COLS, "an old pack: make it again with", A_HEAD); text (7, 4, COLS, "the current mkwvpak", A_HEAD); for (;;) ; }
    if (!h) { text (6, 6, COLS, "the pack could not be read", A_HEAD); for (;;) ; }
    run_count = IO[IO_RUN] >> 16;                    /* (nothing plays yet) */
    cur.valid = 0;
    draw_albums ();
    uint32_t prev = 0, next_rep = 0, last_tick = ms ();
    for (;;) {
        uint32_t b = IO[IO_BTN], now = ms (), press = b & ~prev, rep = 0;
        if (b & (B_UP | B_DOWN)) {
            if (press & (B_UP | B_DOWN)) next_rep = now + 400;
            else if (now - next_rep < 0x80000000u) { rep = b & (B_UP | B_DOWN); next_rep = now + 70; }
        }
        prev = b;
        uint32_t act = press | rep;
        int dirty = 0;
        if (follow ()) dirty = 1;
        if (act & B_START) { if (playing ()) { paused = !paused; IO[IO_PAUSE] = (uint32_t)paused; dirty = 1; } }
        if (act & B_SELECT) { if (view == V_PLAYING) view = trk_n ? V_TRACKS : V_ALBUMS; else if (playing ()) view = V_PLAYING; dirty = 1; }
        if ((act & (B_LEFT | B_RIGHT)) && playing ()) {
            if (act & B_RIGHT) { if (cur.trk + 1 < ntracks) play_track (cur.trk + 1); }
            else play_track (position_s () > 3 || cur.trk == 0 ? cur.trk : cur.trk - 1);
            dirty = 1;
        }
        if (view == V_ALBUMS) {
            if ((act & B_UP) && alb_sel > 0) { alb_sel--; dirty = 1; }
            if ((act & B_DOWN) && alb_sel + 1 < nalbums) { alb_sel++; dirty = 1; }
            if (act & B_L) { alb_sel = alb_sel > LIST ? alb_sel - LIST : 0; dirty = 1; }
            if (act & B_R) { alb_sel = alb_sel + LIST < nalbums ? alb_sel + LIST : nalbums - 1; dirty = 1; }
            if (act & B_A) { open_album (alb_sel); view = V_TRACKS; dirty = 1; }
        } else if (view == V_TRACKS) {
            if ((act & B_UP) && trk_sel > 0) { trk_sel--; dirty = 1; }
            if ((act & B_DOWN) && trk_sel + 1 < trk_n) { trk_sel++; dirty = 1; }
            if (act & B_L) { trk_sel = trk_sel > LIST ? trk_sel - LIST : 0; dirty = 1; }
            if (act & B_R) { trk_sel = trk_sel + LIST < trk_n ? trk_sel + LIST : trk_n - 1; dirty = 1; }
            if (act & B_B) { view = V_ALBUMS; alb_sel = trk_album; dirty = 1; }
            if (act & B_A) { play_track (trk_first + trk_sel); view = V_PLAYING; dirty = 1; }
        } else {
            if (act & B_B) { view = trk_n ? V_TRACKS : V_ALBUMS; dirty = 1; }
        }
        if (dirty) { redraw (); last_tick = now; }
        else if (now - last_tick >= 250) {          /* the time and the status line move on */
            last_tick = now;
            if (view == V_PLAYING) { if (position_s () != pl_drawn_s) draw_playing_time (); }
            else status_line ();
        }
    }
}
