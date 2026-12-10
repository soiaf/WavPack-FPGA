// SPDX-License-Identifier: BSD-3-Clause
/* ui.inc.c -- the player firmware's screen, folder lists, play queue and gamepad handling. Included by main.c, and
 * by pc_test/pc_ui.c, which runs it on the PC against pc_test.c's software FPGA. Needs from the includer: link_send, link_poll,
 * now_ms, the STATUS fields pads / last_st / st_blk, diag (), stack_used (). BSD.
 * Platform choices (for the MiSTer player in mister/linux): UI_REFS (1: the bitstream bytes as references the FPGA
 * reads from the card itself; 0: as DATA frames) and UI_FPGA_NAME (the bitstream named in a message). */
#ifndef UI_REFS
#define UI_REFS 1
#endif
#ifndef UI_FPGA_NAME
#define UI_FPGA_NAME "tang_player.fs"
#endif
/* ---------------- the log: say() lines go into a ring; the screen shows the newest (and all of them in the log view) ---------------- */
#define LOG_N 64
#define LOG_B 330                        /* a line's bytes: 80 characters of UTF-8 (names), at most 4 bytes each */
static char logl[LOG_N][LOG_B];
static uint32_t log_n;                   /* lines so far */
static char log_part[LOG_B]; static int log_pl, log_pc;   /* bytes, characters */
static uint32_t msg_first, last_msg = 0xFFFFFFFFu; static int last_more;   /* the last whole message: its first line, and
                                                                             whether it went on (lines of 80) */
static void log_line_end (void) { memcpy (logl[log_n % LOG_N], log_part, sizeof log_part); log_n++; log_pl = log_pc = 0; log_part[0] = 0; }
void say (const char *fmt, ...)
{
    char b[400];
    va_list ap;
    va_start (ap, fmt);
    int n = vsnprintf (b, sizeof b, fmt, ap);
    va_end (ap);
    if (n < 0) return;
    if (n > (int)sizeof b - 1) n = sizeof b - 1;
    for (int i = 0; i < n; i++) {        /* long lines are cut into lines of 80 */
        if (b[i] == '\n') {
            if (log_pl || i > 0) log_line_end ();
            if (log_n > msg_first) { last_msg = msg_first; last_more = log_n - msg_first > 1; }
            msg_first = log_n;
            continue;
        }
        unsigned char c = (unsigned char)b[i];
        if (c < 32 || c == 127) continue;
        int starts = (c & 0xC0) != 0x80;             /* (UTF-8: a continuation byte stays with its character) */
        if (starts && log_pc == 80) log_line_end ();
        if (log_pl >= LOG_B - 1) continue;
        log_part[log_pl++] = (char)c; log_part[log_pl] = 0; log_pc += starts;
    }
}


/* ---------------- the screen: 80 x 30 characters, drawn by rows ----------------
   The FPGA's terminal (tang/bl616_link/text_term.v) takes 0x01, row + 32, column + 32 to move the cursor. Since
   (STATUS capability bit 12) its characters are Latin-1 and 0x02 / 0x03 turn inverted text on / off; an older bitstream has
   ASCII only and shows characters with bit 7 set inverted, so then the cells are folded to ASCII (e acute -> e).
   scr[][] is what we want on the screen (Latin-1 cells; scr_inv[] the inverted rows), shown[][] what was sent; scr_flush()
   sends the rows that differ, each as one TEXT frame (cursor move, inverted on / off, 80 characters). The text given to row_put
   is UTF-8 (names, tags) and becomes cells by text_cells (tags.c). */
#include "cover.h"
#include "tags.h"
static uint8_t scr[30][80], shown[30][80], scr_inv[30], shown_inv[30];
static int scr_l1 = -1;                   /* the terminal has the Latin-1 font (capability bit 12); -1 not known yet */
static char cov_key[900];                 /* the source shown: file and offset */
static int cov_have, cov_shown = -1, cov_busy, cov_check;

static int scr_all = 1;                  /* resend everything (start-up) */
static void scr_flush (void)
{
    int l1 = (last_caps & M5_CAP_TEXT_L1) != 0;
    if (l1 != scr_l1) { scr_l1 = l1; scr_all = 1; }   /* (another bitstream: all rows again, in its form) */
    for (int r = 0; r < 30; r++) {
        if (!scr_all && !memcmp (scr[r], shown[r], 80) && scr_inv[r] == shown_inv[r]) continue;
        uint8_t pl[84], f[100]; int n = 0;
        pl[n++] = 0x01; pl[n++] = (uint8_t)(32 + r); pl[n++] = 32;
        if (l1) { pl[n++] = scr_inv[r] ? 0x02 : 0x03; memcpy (pl + n, scr[r], 80); n += 80; }
        else for (int i = 0; i < 80; i++) pl[n++] = (uint8_t)(cell_ascii (scr[r][i]) | (scr_inv[r] ? 0x80 : 0));
        link_send (f, m2_frame_encode (f, M2_T_TEXT, 0, pl, (uint16_t)n));
        memcpy (shown[r], scr[r], 80); shown_inv[r] = scr_inv[r];
    }
    scr_all = 0;
}
/* row r: the text (UTF-8, cut or padded to 80 cells), inverted when inv */
static void row_put (int r, const char *t, int inv)
{
    int i = text_cells (t, scr[r], 80, 0);
    for (; i < 80; i++) scr[r][i] = ' ';
    scr_inv[r] = (uint8_t)(inv != 0);
}
/* row r from cells (already Latin-1) */
static void row_cells (int r, const uint8_t *c, int n, int indent)
{
    int i = 0;
    for (; i < indent && i < 80; i++) scr[r][i] = ' ';
    for (int k = 0; k < n && i < 80; k++) scr[r][i++] = c[k];
    for (; i < 80; i++) scr[r][i] = ' ';
    scr_inv[r] = 0;
}
static void row_printf (int r, int inv, const char *fmt, ...)
{
    char b[200]; va_list ap; va_start (ap, fmt); vsnprintf (b, sizeof b, fmt, ap); va_end (ap); row_put (r, b, inv);
}
static void mmss (uint32_t frames, long rate, char *o, int n)
{
    uint32_t s = rate > 0 ? (uint32_t)(frames / (uint32_t)rate) : 0;
    snprintf (o, n, "%u:%02u", (unsigned)(s / 60u), (unsigned)(s % 60u));
}

/* ---------------- names: the folder being browsed, and the folder being played ----------------
   A list holds a folder's entries in a pool: sub-folders first, then .wv files, each group in name order (case ignored). */
#define LIST_MAX 512
typedef struct { char path[512]; char pool[40000]; uint16_t off[LIST_MAX]; uint8_t dir[LIST_MAX]; int n, used; int trunc; } list_t;
static list_t browse, queue;              /* queue: the .wv files of the folder being played (no sub-folders) */
static int ends_wv (const char *n)
{
    size_t l = strlen (n);
    return l > 3 && (n[l - 3] == '.') && (n[l - 2] == 'w' || n[l - 2] == 'W') && (n[l - 1] == 'v' || n[l - 1] == 'V');
}
static list_t *sort_l;
static int ci_cmp (const char *a, const char *b)
{
    for (;; a++, b++) {
        int x = (unsigned char)*a, y = (unsigned char)*b;
        if (x >= 'A' && x <= 'Z') x += 32;
        if (y >= 'A' && y <= 'Z') y += 32;
        if (x != y || !x) return x - y;
    }
}
static int ent_cmp (const void *pa, const void *pb)
{
    int a = *(const int *)pa, b = *(const int *)pb;
    if (sort_l->dir[a] != sort_l->dir[b]) return sort_l->dir[b] - sort_l->dir[a];
    return ci_cmp (sort_l->pool + sort_l->off[a], sort_l->pool + sort_l->off[b]);
}
static const char *l_name (const list_t *l, int i) { return l->pool + l->off[i]; }
/* read folder path into l (dirs too when with_dirs); 0 ok, else the FatFs error */
static int list_read (list_t *l, const char *path, int with_dirs)
{
    static DIR dir; static FILINFO fno; static int idx[LIST_MAX]; static uint16_t off2[LIST_MAX]; static uint8_t dir2[LIST_MAX];
    snprintf (l->path, sizeof l->path, "%s", path);
    l->n = 0; l->used = 0; l->trunc = 0;
    FRESULT r = f_opendir (&dir, path[0] ? path : "/");
    if (r != FR_OK) return (int)r;
    while (f_readdir (&dir, &fno) == FR_OK && fno.fname[0]) {
        if (fno.fattrib & (AM_HID | AM_SYS)) continue;
        if (fno.fname[0] == '.') continue;                  /* also macOS's ._ files */
        int isdir = (fno.fattrib & AM_DIR) != 0;
        if (!isdir && !ends_wv (fno.fname)) continue;
        if (isdir && !with_dirs) continue;
        size_t len = strlen (fno.fname) + 1;
        if (l->n == LIST_MAX || l->used + len > sizeof l->pool) { l->trunc = 1; break; }
        memcpy (l->pool + l->used, fno.fname, len); l->off[l->n] = (uint16_t)l->used; l->dir[l->n] = (uint8_t)isdir;
        l->used += (int)len; l->n++;
    }
    f_closedir (&dir);
    for (int i = 0; i < l->n; i++) idx[i] = i;
    sort_l = l; qsort (idx, (size_t)l->n, sizeof idx[0], ent_cmp);
    for (int i = 0; i < l->n; i++) { off2[i] = l->off[idx[i]]; dir2[i] = l->dir[idx[i]]; }
    memcpy (l->off, off2, sizeof off2[0] * (size_t)l->n); memcpy (l->dir, dir2, (size_t)l->n);
    return 0;
}
static void path_join (char *o, int n, const char *dir, const char *name) { snprintf (o, (size_t)n, "%s/%s", dir, name); }

/* ---------------- the player: plays the queue's files from one on, joining those of one format without a gap ----------------
   (m5p_set_next, as pc_test's play_chain); a file of another format starts a new segment after a short gap. */
static uint8_t txbuf[4096];
static struct {
    int active;                           /* something is playing (or starting) */
    int base;                             /* the queue index of the segment's first file */
    int given;                            /* m5p_set_next calls in this segment */
    uint32_t t_move, last_played, t0;     /* the no-progress watchdog */
    int cur;                              /* the queue index playing now (base + track) */
    int stopped_err;                      /* an error stopped the last file: go on with the next after a pause */
    uint32_t t_err;
} pl;
static wvs_opts_t play_opts;
static void pl_start (int i)
{
    char path[800];
    m5p_status_t st;
    if (i < 0 || i >= queue.n) { pl.active = 0; return; }
    wvs_default_opts (&play_opts);
    play_opts.refs = UI_REFS; play_opts.wvc = 1; play_opts.fixed = 1; play_opts.datamax = 2048;
    fileio_close_all ();
    path_join (path, sizeof path, queue.path, l_name (&queue, i));
    pl.base = pl.cur = i; pl.given = 0; pl.active = 1; pl.stopped_err = 0; cov_check = 1;
    pl.t_move = pl.t0 = now_ms (); pl.last_played = 0;
    if (m5p_start (path, &play_opts, now_ms ())) {
        m5p_get (&st); say ("cannot play %s: %s\n", l_name (&queue, i), st.msg);
        pl.active = 0; pl.stopped_err = 1; pl.t_err = now_ms (); pl.cur = i;
    }
}
static void pl_stop (void)
{
    if (!pl.active) return;
    m5p_stop (); int n = m5p_tx (txbuf, sizeof txbuf, now_ms ()); if (n > 0) link_send (txbuf, n);
    pl.active = 0;
}
/* one step of the player: the engine, gapless joins, the end of a segment, errors */
static void pl_step (void)
{
    m5p_status_t st;
    if (!pl.active) {
        if (pl.stopped_err && now_ms () - pl.t_err > 2000) { pl.stopped_err = 0; if (pl.cur + 1 < queue.n) pl_start (pl.cur + 1); }
        return;
    }
    m5p_get (&st);
    if (pl.given == st.segment_files - 1 && pl.base + st.segment_files < queue.n) {
        char path[800]; path_join (path, sizeof path, queue.path, l_name (&queue, pl.base + st.segment_files));
        m5p_set_next (path); pl.given++;
    }
    int n = m5p_tx (txbuf, sizeof txbuf, now_ms ());
    if (n > 0) link_send (txbuf, n);
    m5p_get (&st);
    if (pl.base + st.track != pl.cur) {                 /* the next file of the segment is playing now: gapless */
        pl.cur = pl.base + st.track; cov_check = 1;
        say ("playing %s (gapless)\n", l_name (&queue, pl.cur));
    }
    if (st.state == M5P_DONE) {
        if (st.blocks_bad) { say ("%s: %u bad blocks\n", l_name (&queue, pl.cur), (unsigned)st.blocks_bad); diag (); }
        int next = pl.base + st.segment_files;
        pl.active = 0;
        if (next < queue.n) pl_start (next);
        else say ("end of the folder (stack used %u of 48 KB)\n", (unsigned)(stack_used () / 1024u));
        return;
    }
    if (st.state == M5P_ERROR) {
        say ("%s stopped: %s\n", l_name (&queue, pl.cur), st.msg);
        diag (); pl_stop ();
        pl.stopped_err = 1; pl.t_err = now_ms ();
        return;
    }
    if (st.state == M5P_STARTING && now_ms () - pl.t0 > 5000) {
        say ("the FPGA does not answer (no STATUS): is " UI_FPGA_NAME " loaded?\n"); pl_stop (); return;
    }
    if (st.played_frames != pl.last_played || st.state != M5P_PLAYING || st.paused) { pl.last_played = st.played_frames; pl.t_move = now_ms (); }
    if (now_ms () - pl.t_move > 12000) {
        say ("%s: no progress for 12 s: going on with the next file\n", l_name (&queue, pl.cur));
        diag (); pl_stop (); pl.stopped_err = 1; pl.t_err = now_ms () - 2000;
    }
}

/* ---------------- the gamepad ----------------
   Both USB-A ports count as one pad. New presses, and repeats of a held direction (after 400 ms, every 90 ms). */
static uint32_t pad_last, pad_held_t, pad_rep_t;
static uint32_t pad_buttons (void) { return (pads | (pads >> 16)) & 0x3FFu; }
static uint32_t pad_pressed (void)
{
    uint32_t b = pad_buttons (), n = b & ~pad_last, dirs = M5_PAD_UP | M5_PAD_DOWN | M5_PAD_LEFT | M5_PAD_RIGHT;
    if (n) { pad_held_t = now_ms (); pad_rep_t = now_ms (); }
    else if ((b & dirs) && b == pad_last && now_ms () - pad_held_t > 400 && now_ms () - pad_rep_t > 90) { pad_rep_t = now_ms (); n = b & dirs; }
    pad_last = b;
    return n;
}
static const char *pad_where (void)
{
    int here = ((pads & M5_PAD_HERE) ? 1 : 0) | ((pads & (M5_PAD_HERE << 16)) ? 2 : 0);
    return here == 3 ? "pads: both" : here == 1 ? "pad: left" : here == 2 ? "pad: right" : "no pad";
}

/* ---------------- the album cover: IMAGE frames to the FPGA (tang/m5/cover_frames.v) ----------------
   Looked up when another file starts playing; decoded only when its source differs from the one shown (an album's files
   share the folder's picture). Shown in the now-playing view only. */
static void img_send (const uint8_t *pl_, int n) { uint8_t f[260]; link_send (f, m2_frame_encode (f, M2_T_IMAGE, 0, pl_, (uint16_t)n)); }
static void img_show (int on) { uint8_t c = on ? 1 : 0; img_send (&c, 1); cov_shown = on; }
static void cov_row (int row, const uint16_t *px, void *ctx)
{
    (void)ctx;
#ifdef UI_COVER_ROW                       /* the board takes the rows some other way (MiSTer: written straight into the DDR3) */
    UI_COVER_ROW (row, px);
#else
    _Static_assert (8 + 2 + 2 * COVER_N <= 260, "a cover row must fit img_send's frame: a larger COVER_N needs UI_COVER_ROW");
    uint8_t p[2 + 2 * COVER_N];
    p[0] = 2; p[1] = (uint8_t)row;
    for (int i = 0; i < COVER_N; i++) { p[2 + 2 * i] = (uint8_t)px[i]; p[3 + 2 * i] = (uint8_t)(px[i] >> 8); }
    img_send (p, (int)sizeof p);
#endif
}
static void pl_step (void);
static void cov_tick (void) { link_poll (); pl_step (); }
static void cover_update (void)
{
    char wv[800], src[800], key[900]; uint32_t off = 0, len = 0; int emb = 0;
    cov_check = 0;
    if (cov_busy || !pl.active || pl.cur >= queue.n) return;
    path_join (wv, sizeof wv, queue.path, l_name (&queue, pl.cur));
    int found = cover_find (wv, queue.path, src, sizeof src, &off, &len, &emb);
    if (found) snprintf (key, sizeof key, "%s@%u", src, (unsigned)off); else key[0] = 0;
    if (!strcmp (key, cov_key) && (cov_have || !found)) return;
    snprintf (cov_key, sizeof cov_key, "%s", key);
    if (cov_shown) img_show (0);
    cov_have = 0;
    if (!found) { say ("no cover for %s\n", l_name (&queue, pl.cur)); return; }
    cov_busy = 1;
    uint32_t t0 = now_ms ();
#ifdef PC_UI
    extern uint32_t fileio_requests; uint32_t rq0 = fileio_requests;
#endif
    int r = cover_decode (src, off, len, cov_row, NULL, cov_tick);
#ifdef PC_UI
    printf ("  (cover %s: %u kB in %u card requests)\n", src, (unsigned)(len / 1024u), (unsigned)(fileio_requests - rq0));
#endif
    cov_busy = 0;
    if (r == COVER_OK) { cov_have = 1; say ("cover: %s%s (%u kB, %u ms; reading %u ms)\n", emb ? "embedded in " : "", src, (unsigned)(len / 1024u), (unsigned)(now_ms () - t0), (unsigned)cover_read_ms ()); }
    else say ("cover %s: %s\n", src, r == COVER_E_FORMAT ? "not a baseline JPEG" : r == COVER_E_SIZE ? "too large" : "read error");
}

/* ---------------- tags: title / artist / album of the file playing and the next one (tags.c) ---------------- */
static tags_t tg_cur, tg_next;
static int tg_cur_i = -1, tg_next_i = -1;
static char tg_dir[512];                 /* the queue folder the two belong to */
static void tags_update (void)
{
    char path[800];
    if (strcmp (tg_dir, queue.path)) { snprintf (tg_dir, sizeof tg_dir, "%s", queue.path); tg_cur_i = tg_next_i = -1; }
    if (pl.cur != tg_cur_i && pl.cur < queue.n) {
        if (pl.cur == tg_next_i) tg_cur = tg_next;
        else { path_join (path, sizeof path, queue.path, l_name (&queue, pl.cur)); tags_read (path, &tg_cur); }
        tg_cur_i = pl.cur;                 /* (not logged: the view shows them) */
    }
    if (pl.cur + 1 != tg_next_i && pl.cur + 1 < queue.n) {
        path_join (path, sizeof path, queue.path, l_name (&queue, pl.cur + 1)); tags_read (path, &tg_next); tg_next_i = pl.cur + 1;
    }
}
/* a file's name without .wv (for a title when there is none) */
static void name_stem (const char *nm, char *o, int n) { snprintf (o, (size_t)n, "%s", nm); size_t l = strlen (o); if (ends_wv (o)) o[l - 3] = 0; }

/* ---------------- the views ---------------- */
enum { V_BROWSE, V_NOW, V_LOG };
static int view = V_LOG, sel, top_row;
#define LIST_ROWS 25                       /* rows 3..27 */
static void draw_title (const char *what)
{
    char b[81]; int n = snprintf (b, sizeof b, " WavPack player  -  %s", what);
    const char *p = pad_where (); int pl_ = (int)strlen (p);
    while (n < 79 - pl_) b[n++] = ' ';
    snprintf (b + n, sizeof b - (size_t)n, "%s", p);
    row_put (0, b, 1);
}
static void draw_bottom (const char *help)
{
    /* the newest message, from its start: a long one (a name, the tags) is cut with "..." (board, the screen
       showed the last few characters of a message that had gone on to a second line) */
    if (last_msg != 0xFFFFFFFFu && log_n - last_msg <= LOG_N) {
        uint8_t c[80]; int L = text_cells (logl[last_msg % LOG_N], c, 80, 0);
        if (last_more) { if (L > 77) L = 77; c[L++] = '.'; c[L++] = '.'; c[L++] = '.'; }
        row_cells (28, c, L, 0);
    } else row_put (28, "", 0);
    row_put (29, help, 1);
}
static void draw_browse (void)
{
    char b[200];
    draw_title ("folders");
    row_printf (1, 0, " %s%s", browse.path[0] ? browse.path : "/", browse.trunc ? "   (too many entries: list cut short)" : "");
    row_put (2, "", 0);
    if (sel >= browse.n) sel = browse.n - 1;
    if (sel < 0) sel = 0;
    if (sel < top_row) top_row = sel;
    if (sel >= top_row + LIST_ROWS) top_row = sel - LIST_ROWS + 1;
    for (int r = 0; r < LIST_ROWS; r++) {
        int i = top_row + r;
        if (i >= browse.n) { row_put (3 + r, i == 0 && r == 0 ? "   (no folders or .wv files here)" : "", 0); continue; }
        int playing = pl.active && !browse.dir[i] && !strcmp (browse.path, queue.path) && pl.cur < queue.n &&
                      !strcmp (l_name (&queue, pl.cur), l_name (&browse, i));
        snprintf (b, sizeof b, " %c %s%s", playing ? '>' : ' ', browse.dir[i] ? "[" : "", l_name (&browse, i));
        if (browse.dir[i]) strncat (b, "]", sizeof b - strlen (b) - 1);
        row_put (3 + r, b, i == sel);
    }
    draw_bottom (" UP/DOWN choose  LEFT/RIGHT page  A open/play  B up  SELECT now playing  X log");
}
static void draw_now (void)
{
    m5p_status_t st; char a[16], t[16], b[600];
    m5p_get (&st);
    draw_title ("now playing");
    row_printf (1, 0, " %s", queue.path[0] ? queue.path : "/");
    for (int r = 2; r < 28; r++) row_put (r, "", 0);
    if (!pl.active && !pl.stopped_err) {
        row_put (3, "   Nothing is playing.", 0);
        draw_bottom (" SELECT / B folders  X log");
        return;
    }
    /* the left 46 columns (the cover is at columns 48-77, rows 3-17), then full width from row 19 */
    tags_update ();
    row_printf (3, 0, "   %d / %d", pl.cur + 1, queue.n);
    {
        const char *nm = pl.cur < queue.n ? l_name (&queue, pl.cur) : "";
        uint8_t c[3 * 43]; int L;
        if (tg_cur_i == pl.cur && (tg_cur.title[0] || tg_cur.artist[0] || tg_cur.album[0])) {
            /* the title over up to two rows of 43 (the name when there is no title), the artist, the album; the file name below */
            char stem[300]; name_stem (nm, stem, sizeof stem);
            L = text_cells (tg_cur.title[0] ? tg_cur.title : stem, c, 2 * 43, 0);
            row_cells (5, c, L < 43 ? L : 43, 3);
            if (L > 43) row_cells (6, c + 43, L - 43, 3);
            L = text_cells (tg_cur.artist, c, 43, 0); row_cells (7, c, L, 3);
            L = text_cells (tg_cur.album, c, 43, 0); row_cells (8, c, L, 3);
            L = text_cells (nm, c, 43, 0); row_cells (16, c, L, 3);
        } else {
            /* no tags: the name over up to three rows of 43 */
            L = text_cells (nm, c, 3 * 43, 0);
            for (int k = 0; k < 3 && k * 43 < L; k++) row_cells (5 + k, c + k * 43, L - k * 43 < 43 ? L - k * 43 : 43, 3);
        }
    }
    mmss (st.played_frames, st.rate, a, sizeof a); mmss (st.total_frames, st.rate, t, sizeof t);
    row_printf (10, 0, "   %s / %s%s", a, t, st.paused ? "   PAUSED" : "");
    {
        int w = 40, f = st.total_frames ? (int)((uint64_t)st.played_frames * (uint64_t)w / st.total_frames) : 0;
        if (f > w) f = w;
        char bar[48]; for (int i = 0; i < w; i++) bar[i] = i < f ? '#' : '-'; bar[w] = 0;
        row_printf (11, 0, "   [%s]", bar);
    }
    if (st.is_dsd) row_printf (13, 0, "   DSD%d%s", 16 << (st.dsd_mult_log2 < 0 ? 0 : st.dsd_mult_log2 > 8 ? 8 : st.dsd_mult_log2),
                               st.channels == 1 ? " mono" : st.channels > 2 ? " multichannel" : "");
    else row_printf (13, 0, "   %ld Hz %s%s", st.rate, st.bits == 32 ? "32-bit" : st.bits == 24 ? "24-bit" : "16-bit",
                     st.channels == 1 ? " mono" : st.channels > 2 ? " multichannel" : "");
    row_printf (14, 0, "   %s", st.lossless ? "lossless (.wvc)" : st.hybrid ? "lossy (hybrid)" : "lossless");
    row_printf (19, 0, "   buffer %u kB, blocks %u (%u bad), underruns %u", (unsigned)(last_st.fifo_fill / 1024u),
                (unsigned)(st_blk & 0xFFFFu), (unsigned)(st_blk >> 16), (unsigned)st.underruns);
    if (pl.cur + 1 < queue.n) {
        const char *nn = l_name (&queue, pl.cur + 1); char stem[300];
        if (tg_next_i == pl.cur + 1 && tg_next.title[0]) snprintf (b, sizeof b, "   next: %.300s%s%.150s", tg_next.title,
                                                                   tg_next.artist[0] ? "  -  " : "", tg_next.artist);
        else { name_stem (nn, stem, sizeof stem); snprintf (b, sizeof b, "   next: %s", stem); }
        row_put (21, b, 0);
    }
    else row_put (21, "   next: (end of the folder)", 0);
    if (pl.stopped_err) row_put (23, "   stopped by an error (see the log: X); going on with the next file", 0);
    draw_bottom (" START pause  LEFT/RIGHT previous/next  Y stop  SELECT/B folders  X log");
}
/* ---------------- HDMI output (STATUS capability bit 13): IMAGE commands 3 / 4 to tang/m5/cover_frames.v ----------------
   The output: Auto (the default from the screen's EDID), HDMI with audio, HDMI picture only, DVI; chosen in the
   log view with A. Command 3 sends what the FPGA does (0 HDMI with audio, 1 HDMI picture only, 2 DVI), command 4 the screen's
   audio rates (bit 0 32, 1 44.1, 2 48, 3 88.2, 4 96, 5 176.4, 6 192 kHz): the FPGA halves / quarters the HDMI audio for a stream
   the screen does not take (hdmi_dec.v). Both are sent when they change and every 2 s (a reset of the FPGA player clears them).
   The EDID comes two bytes at a time in STATUS [100:103] (capability bit 14; tang/m5/ddc_edid.v): main.c queues the windows,
   edid_poll() collects the 256 bytes and parses the base block and the CEA-861 extension. */
static int hdmi_mode;                    /* 0 Auto, 1 HDMI with audio, 2 HDMI picture only, 3 DVI */
static uint32_t hdmi_sent_t; static int hdmi_sent = -1, hmask_sent = -1;
static uint8_t edid[256], edid_seen[16]; static int edid_gen = -1, edid_ok, edid_div = -1;
static uint32_t ew_taken;
static struct { int hdmi, cea; uint8_t rates; char name[16]; } scrn;
static const char *hdmi_name (int m) { return m == 0 ? "Auto" : m == 1 ? "HDMI with audio" : m == 2 ? "HDMI, picture only" : "DVI (no audio)"; }
static void rates_text (uint8_t r, char *o, int n)
{
    static const char *nm[7] = { "32", "44.1", "48", "88.2", "96", "176.4", "192" };
    int k = 0; o[0] = 0;
    for (int i = 0; i < 7; i++) if (r & (1u << i)) k += snprintf (o + k, (size_t)(n - k > 0 ? n - k : 0), "%s%s", k ? " / " : "", nm[i]);
    if (!k) snprintf (o, (size_t)n, "none");
}
static void nv_screen (void);
static void edid_parse (void)
{
    static const uint8_t hdr[8] = { 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0 };
    uint8_t sum = 0; for (int i = 0; i < 128; i++) sum += edid[i];
    memset (&scrn, 0, sizeof scrn);
    if (memcmp (edid, hdr, 8) || sum) { edid_ok = 0; say ("screen: EDID unreadable (header / checksum); HDMI with audio assumed\n"); return; }
    for (int d = 54; d <= 108; d += 18)                               /* the monitor name descriptor */
        if (!edid[d] && !edid[d + 1] && edid[d + 3] == 0xFC) {
            int k = 0; for (int i = 5; i < 18 && edid[d + i] != 0x0A && k < 15; i++) scrn.name[k++] = (char)((edid[d + i] >= 32 && edid[d + i] < 127) ? edid[d + i] : '?');
            while (k && scrn.name[k - 1] == ' ') k--;
            scrn.name[k] = 0;
        }
    if (edid[126] >= 1 && edid[128] == 0x02) {                         /* the CEA-861 extension */
        uint8_t s1 = 0; for (int i = 128; i < 256; i++) s1 += edid[i];
        if (!s1) {
            scrn.cea = 1;
            int basic = edid[131] & 0x40, end = edid[130] >= 4 && edid[130] <= 127 ? 128 + edid[130] : 132;   /* (byte 2: where the data blocks end, from the block's start) */
            for (int i = 132; i < end && i < 255; ) {
                int tag = edid[i] >> 5, len = edid[i] & 31;
                if (tag == 1) for (int j = i + 1; j + 2 <= i + len && j + 2 < 255; j += 3) if (((edid[j] >> 3) & 15) == 1) scrn.rates |= edid[j + 1] & 0x7F;
                if (tag == 3 && len >= 3 && i + 3 < 256 && edid[i + 1] == 0x03 && edid[i + 2] == 0x0C && edid[i + 3] == 0x00) scrn.hdmi = 1;
                i += 1 + len;
            }
            if (!scrn.rates && basic) scrn.rates = 0x07;              /* basic audio: 32 / 44.1 / 48 kHz */
        }
    }
    edid_ok = 1;
    char r[64]; rates_text (scrn.rates, r, sizeof r);
    if (!scrn.hdmi) say ("screen: %s, DVI only (no HDMI block in its EDID)\n", scrn.name[0] ? scrn.name : "no name");
    else say ("screen: %s, HDMI, audio PCM %s kHz\n", scrn.name[0] ? scrn.name : "no name", r);
    nv_screen ();
}
static void edid_poll (void)
{
    if (!(last_caps & M5_CAP_EDID)) return;
    if (ew_n - ew_taken > 64) ew_taken = ew_n - 64;
    for (; ew_taken != ew_n; ew_taken++) {
        uint32_t w = ewin[ew_taken % 64];
        int div = (int)((w >> 27) & 3);
        if (div != edid_div) {
            if (edid_div >= 0 || div) say (div ? "HDMI audio: the rate divided by %d for the screen\n" : "HDMI audio: the stream's own rate\n", 1 << div);
            edid_div = div;
        }
        if (!(w >> 31)) { if (edid_gen >= 0) { edid_gen = -1; edid_ok = 0; say ("screen: no EDID (unplugged?)\n"); } continue; }
        int gen = (int)((w >> 24) & 7), i = (int)((w >> 16) & 0xFE);
        if (gen != edid_gen) { edid_gen = gen; memset (edid_seen, 0, sizeof edid_seen); edid_ok = 0; }
        edid[i] = (uint8_t)(w >> 8); edid[i + 1] = (uint8_t)w; edid_seen[i >> 4] |= (uint8_t)(1u << ((i >> 1) & 7));
        if (!edid_ok) { int all = 1; for (int k = 0; k < 16; k++) if (edid_seen[k] != 0xFF) all = 0; if (all) edid_parse (); }
    }
}
/* ---------------- the output chosen per screen ----------------
   A choice made with A in the log view while a screen's EDID is known is kept for that screen (by its EDID manufacturer /
   product code and name) in one 4 KB sector of the BL616's own flash (nv_read / nv_erase / nv_write: main.c, NV_ADDR), and
   comes back whenever that screen is seen again; Auto forgets it. The sector (the first of main.c's candidates that already
   holds these records, else the first that is empty; 0x200000 was in use on the test board): "WVPSCRN1" and 8 spare bytes, then 255 records of
   16 bytes, appended (a record is written once; the last one for a screen counts):
     [0] 0x5A  [1..4] EDID bytes 8..11  [5..6] the name's hash  [7] the output (0 Auto = forgotten, 1..3)  [8..14] the name's
     start  [15] the sum of bytes 0..14
   When it is full the live records are written back after an erase. Writing to the flash stops the CPU's interrupts (bytes from
   the FPGA can be lost meanwhile: harmless while nothing plays, the frames are checked), so a choice is written 3 s after the
   last press, and only while no file plays (otherwise when playback stops). The sector is used only if it is empty (all 0xFF)
   or already ours. */
#define NV_REC 16
static void nv_poll (int force);
#define NV_N 255
static int nv_state;                     /* 0 not looked at, 1 ours / usable, -1 something else is there: not used */
static int nv_pend = -1; static uint32_t nv_t; static uint8_t nv_key[6]; static char nv_name[16]; static int nv_waiting_said;
static void scr_key (uint8_t k[6])
{
    uint16_t h = 0x5A5A; for (const char *c = scrn.name; *c; c++) h = (uint16_t)((h << 5) + (h >> 11) + (uint8_t)*c);
    k[0] = edid[8]; k[1] = edid[9]; k[2] = edid[10]; k[3] = edid[11]; k[4] = (uint8_t)h; k[5] = (uint8_t)(h >> 8);
}
static int nv_rec_ok (const uint8_t *r) { uint8_t s = 0; for (int i = 0; i < 15; i++) s += r[i]; return r[0] == 0x5A && r[15] == s && r[7] <= 3; }
/* find the sector: one already ours among the candidates (nv_cand, main.c), else the first empty one (all 0xFF) */
static int nv_empty (void)
{
    uint8_t b[256];
    for (uint32_t o = 0; o < 4096; o += 256) { if (nv_read (o, b, 256)) return 0; for (int i = 0; i < 256; i++) if (b[i] != 0xFF) return 0; }
    return 1;
}
static int nv_open (void)
{
    if (nv_state) return nv_state > 0;
    uint8_t b[16]; static const char mg[8] = "WVPSCRN1"; int i, found = -1;
    for (i = 0; found < 0 && nv_cand (i); i++) { nv_base = nv_cand (i); if (!nv_read (0, b, 16) && !memcmp (b, mg, 8)) found = i; }
    if (found < 0) for (i = 0; found < 0 && nv_cand (i); i++) {
        nv_base = nv_cand (i);
        if (nv_empty ()) {
            uint8_t h[16]; memset (h, 0xFF, sizeof h); memcpy (h, mg, 8);
            if (!nv_write (0, h, 16) && !nv_read (0, b, 16) && !memcmp (b, mg, 8)) found = i;
        }
    }
    if (found < 0) {
        nv_base = nv_cand (0); memset (b, 0, sizeof b); nv_read (0, b, 16);
        char inf[64]; nv_info (inf, sizeof inf);
        say ("screen settings: no free flash sector (0x%06x holds %02x %02x %02x %02x %02x %02x %02x %02x; %s): not saved\n", (unsigned)nv_base,
             b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], inf);
        nv_state = -1; return 0;
    }
    nv_base = nv_cand (found); nv_state = 1;
    say ("screen settings: kept in flash at 0x%06x\n", (unsigned)nv_base);
    return 1;
}
/* the screen's saved output, or 0 */
static int nv_find (const uint8_t k[6])
{
    if (!nv_open ()) return 0;
    int m = 0; uint8_t r[NV_REC];
    for (int i = 0; i < NV_N; i++) {
        if (nv_read (16 + (uint32_t)i * NV_REC, r, NV_REC)) break;
        if (r[0] == 0xFF) break;
        if (nv_rec_ok (r) && !memcmp (r + 1, k, 6)) m = r[7];
    }
    return m;
}
static void nv_rec_make (uint8_t *r, const uint8_t k[6], int mode, const char *name)
{
    memset (r, 0, NV_REC); r[0] = 0x5A; memcpy (r + 1, k, 6); r[7] = (uint8_t)mode;
    for (int i = 0; i < 7 && name[i]; i++) r[8 + i] = (uint8_t)name[i];
    uint8_t s = 0; for (int i = 0; i < 15; i++) s += r[i]; r[15] = s;
}
static int nv_put (const uint8_t k[6], int mode, const char *name)
{
    if (!nv_open ()) return -1;
    static uint8_t keep[NV_N][NV_REC]; int nk = 0, slot = -1; uint8_t r[NV_REC];
    for (int i = 0; i < NV_N; i++) {
        if (nv_read (16 + (uint32_t)i * NV_REC, r, NV_REC)) return -1;
        if (r[0] == 0xFF) { slot = i; break; }
        if (!nv_rec_ok (r)) continue;
        int j = 0; while (j < nk && memcmp (keep[j] + 1, r + 1, 6)) j++;
        memcpy (keep[j], r, NV_REC); if (j == nk) nk++;
    }
    uint8_t n[NV_REC]; nv_rec_make (n, k, mode, name);
    if (slot >= 0) return nv_write (16 + (uint32_t)slot * NV_REC, n, NV_REC) ? -1 : 0;
    /* full: the live records (not this screen's, not forgotten ones) back after an erase, then this one */
    uint8_t h[16]; memset (h, 0xFF, sizeof h); memcpy (h, "WVPSCRN1", 8);
    if (nv_erase () || nv_write (0, h, 16)) { nv_state = -1; return -1; }
    int w = 0;
    for (int j = 0; j < nk; j++) if (keep[j][7] && memcmp (keep[j] + 1, k, 6)) { if (nv_write (16 + (uint32_t)w * NV_REC, keep[j], NV_REC)) return -1; w++; }
    return nv_write (16 + (uint32_t)w * NV_REC, n, NV_REC) ? -1 : 0;
}
/* a new screen's EDID: its saved output, or Auto */
static void nv_screen (void)
{
    uint8_t k[6]; scr_key (k);
    if (nv_pend >= 0 && memcmp (k, nv_key, 6)) nv_poll (1);            /* (a choice for the screen before, not written yet) */
    int m = nv_find (k);
    if (m != hdmi_mode) {
        hdmi_mode = m;
        if (m) say ("screen: %s: HDMI output %s (saved for this screen; A in this view changes it)\n", scrn.name[0] ? scrn.name : "no name", hdmi_name (m));
    }
}
/* write a pending choice when it is due (force: now, whatever plays) */
static void nv_poll (int force)
{
    if (nv_pend < 0) return;
    if (!force) {
        if (now_ms () - nv_t < 3000) return;
        if (pl.active) { if (!nv_waiting_said) { say ("HDMI output for %s: saved when playback stops\n", nv_name); nv_waiting_said = 1; } return; }
    }
    int m = nv_pend; nv_pend = -1; nv_waiting_said = 0;
    if (nv_find (nv_key) == m) return;
    if (nv_put (nv_key, m, nv_name)) say ("HDMI output for %s: could not be saved\n", nv_name);
    else if (m) say ("HDMI output for %s saved: %s\n", nv_name, hdmi_name (m));
    else say ("HDMI output for %s: back to Auto (saved)\n", nv_name);
}
/* A in the log view */
static void hdmi_cycle (void)
{
    hdmi_mode = (hdmi_mode + 1) % 4;
    if (edid_ok) {
        scr_key (nv_key); snprintf (nv_name, sizeof nv_name, "%s", scrn.name[0] ? scrn.name : "no name");
        nv_pend = hdmi_mode; nv_t = now_ms ();
        say ("HDMI output: %s (for %s)\n", hdmi_name (hdmi_mode), nv_name);
    }
    else say ("HDMI output: %s (no EDID: not saved)\n", hdmi_name (hdmi_mode));
}
/* what the FPGA should do now */
static int hdmi_eff (void)
{
    if (hdmi_mode) return hdmi_mode - 1;
    if (!edid_ok) return 0;
    return !scrn.hdmi ? 2 : scrn.rates ? 0 : 1;
}
static void hdmi_send (void)
{
    if (!(last_caps & M5_CAP_HDMI_AUD)) return;
    edid_poll ();
    nv_poll (0);
    int m = hdmi_eff (), mk = (edid_ok && scrn.hdmi && scrn.rates) ? scrn.rates : 0x7F;
    if (hdmi_sent == m && hmask_sent == mk && now_ms () - hdmi_sent_t < 2000) return;
    uint8_t p[2] = { 3, (uint8_t)m }; img_send (p, 2);
    uint8_t q[2] = { 4, (uint8_t)mk }; img_send (q, 2);
    hdmi_sent = m; hmask_sent = mk; hdmi_sent_t = now_ms ();
}
static void draw_log (void)
{
    draw_title ("log");
    for (int r = 1; r < 29; r++) {
        int k = (int)log_n - 28 + (r - 1);
        row_put (r, k >= 0 ? logl[k % LOG_N] : "", 0);
    }
    if (last_caps & M5_CAP_HDMI_AUD) {
        if (hdmi_mode == 0) row_printf (29, 1, " X back    A HDMI output: Auto (%s)", hdmi_name (hdmi_eff () + 1));
        else row_printf (29, 1, " X back    A HDMI output: %s", hdmi_name (hdmi_mode));
    }
    else row_put (29, " X back", 1);
}
static void draw (void)
{
    if (cov_check && !cov_busy) cover_update ();
    if (view == V_BROWSE) draw_browse (); else if (view == V_NOW) draw_now (); else draw_log ();
    scr_flush ();
    hdmi_send ();
    int want = view == V_NOW && cov_have && (pl.active || pl.stopped_err);
    if (want != cov_shown) img_show (want);
}

/* ---------------- what the buttons do ---------------- */
static void browse_open (const char *path)
{
    int r = list_read (&browse, path, 1);
    if (r) say ("cannot read folder %s (FatFs error %d)\n", path[0] ? path : "/", r);
    sel = 0; top_row = 0;
}
static void on_buttons (uint32_t pr)
{
    m5p_status_t st; m5p_get (&st);
    if (pr & M5_PAD_X) { static int back = V_BROWSE; if (view == V_LOG) view = back; else { back = view; view = V_LOG; } return; }
    if (pr & M5_PAD_START) { if (pl.active) m5p_pause (!st.paused); return; }
    if (pr & M5_PAD_Y) { if (pl.active || pl.stopped_err) { say ("stopped\n"); pl_stop (); pl.stopped_err = 0; } return; }
    if (view == V_LOG) {
        if ((pr & M5_PAD_A) && (last_caps & M5_CAP_HDMI_AUD)) hdmi_cycle ();
        return;
    }
    if (view == V_NOW) {
        if (pr & (M5_PAD_SELECT | M5_PAD_B)) { view = V_BROWSE; return; }
        if (pr & M5_PAD_A) { if (pl.active) m5p_pause (!st.paused); return; }
        if ((pr & M5_PAD_RIGHT) && (pl.active || pl.stopped_err)) { pl_stop (); if (pl.cur + 1 < queue.n) pl_start (pl.cur + 1); return; }
        if ((pr & M5_PAD_LEFT) && (pl.active || pl.stopped_err)) {
            uint32_t s = st.rate > 0 ? st.played_frames / (uint32_t)st.rate : 0;
            int to = (s < 3 && pl.cur > 0) ? pl.cur - 1 : pl.cur;
            pl_stop (); pl_start (to); return;
        }
        return;
    }
    /* folders */
    if (pr & M5_PAD_SELECT) { view = V_NOW; return; }
    if (pr & M5_PAD_UP) sel--;
    if (pr & M5_PAD_DOWN) sel++;
    if (pr & M5_PAD_LEFT) sel -= LIST_ROWS;
    if (pr & M5_PAD_RIGHT) sel += LIST_ROWS;
    if (sel >= browse.n) sel = browse.n - 1;
    if (sel < 0) sel = 0;
    if (pr & M5_PAD_B) {                                 /* up a folder, with the one we left chosen */
        char *p = strrchr (browse.path, '/');
        if (!p || !browse.path[0]) return;
        char left[256]; snprintf (left, sizeof left, "%s", p + 1);
        char up_[512]; snprintf (up_, sizeof up_, "%.*s", (int)(p - browse.path), browse.path);
        browse_open (up_);
        for (int i = 0; i < browse.n; i++) if (browse.dir[i] && !strcmp (l_name (&browse, i), left)) { sel = i; break; }
        return;
    }
    if ((pr & M5_PAD_A) && browse.n > 0) {
        char path[800];
        path_join (path, sizeof path, browse.path, l_name (&browse, sel));
        if (browse.dir[sel]) { browse_open (path); return; }
        /* a file: play this folder from it */
        pl_stop ();
        int r = list_read (&queue, browse.path, 0);
        if (r) { say ("cannot read folder (FatFs error %d)\n", r); return; }
        int qi = 0;
        for (int i = 0; i < queue.n; i++) if (!strcmp (l_name (&queue, i), l_name (&browse, sel))) { qi = i; break; }
        pl_start (qi);
        view = V_NOW;
    }
}

