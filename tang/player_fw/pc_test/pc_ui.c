// SPDX-License-Identifier: BSD-3-Clause
/* pc_ui.c -- the player firmware's screen and controls (../ui.inc.c, as main.c includes it) on the PC, with pc_test.c's
 * software FPGA and the firmware's card path: gamepad presses are simulated and the screen (the rows the firmware sends) is
 * checked: the folder view, entering a folder, playing a file and the rest of its folder (gapless joins), next / previous,
 * pause, going up, the log view. BSD.   pc_ui IMAGE   (run.sh builds it and makes the image) */
#define PC_UI
#include "pc_test.c"
static uint32_t pads, st_blk;
static uint32_t ewin[64]; static uint32_t ew_n;
/* the FPGA's EDID window (ddc_edid.v): a screen's 256 bytes two at a time, one pair per STATUS here */
static uint8_t fe[256]; static int fe_valid, fe_gen, fe_div, fe_i;
static uint32_t pc_ui_edid_win (void)
{
    uint32_t w = ((uint32_t)fe_valid << 31) | (1u << 30) | ((uint32_t)fe_div << 27) | ((uint32_t)(fe_gen & 7) << 24) |
                 ((uint32_t)(fe_i * 2) << 16) | ((uint32_t)fe[fe_i * 2] << 8) | fe[fe_i * 2 + 1];
    fe_i = (fe_i + 1) % 128; return w;
}
/* an EDID: name, with or without the CEA-861 extension (an audio block with LPCM rates, the HDMI vendor block) */
static void fe_make (const char *name, int cea, uint8_t rates)
{
    memset (fe, 0, sizeof fe);
    static const uint8_t hdr[8] = { 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0 }; memcpy (fe, hdr, 8);
    fe[18] = 1; fe[19] = 3;
    uint8_t *d = fe + 72; d[3] = 0xFC; int k = 0; for (; name[k] && k < 13; k++) d[5 + k] = (uint8_t)name[k]; if (k < 13) d[5 + k++] = 0x0A; for (; k < 13; k++) d[5 + k] = ' ';
    fe[126] = cea ? 1 : 0;
    uint8_t s = 0; for (int i = 0; i < 127; i++) s += fe[i]; fe[127] = (uint8_t)(0x100 - s);
    if (cea) {
        uint8_t *e = fe + 128; e[0] = 2; e[1] = 3; e[3] = 0x40;
        int i = 4;
        e[i++] = (1 << 5) | 3; e[i++] = (1 << 3) | 1; e[i++] = rates; e[i++] = 7;                 /* audio: LPCM, 2 ch */
        e[i++] = (3 << 5) | 5; e[i++] = 0x03; e[i++] = 0x0C; e[i++] = 0x00; e[i++] = 0x10; e[i++] = 0x00;   /* HDMI */
        e[2] = (uint8_t)i;
        s = 0; for (int j = 0; j < 127; j++) s += e[j]; e[127] = (uint8_t)(0x100 - s);
    }
    fe_valid = 1; fe_gen++;
}
static m2_status_t last_st; static uint32_t last_caps;
static int ndiag;
static void diag (void) { char b[200]; m5p_status_t st; m5p_get (&st); m5p_debug (b, sizeof b); ndiag++; printf ("  diag: %s; state %d played %u total %u fifo %ld/%ld cons %u/%u ended %d\n", b, st.state, (unsigned)st.played_frames, (unsigned)st.total_frames, fifo[0].n, fifo[1].n, (unsigned)cons[0], (unsigned)cons[1], ended); }
static uint32_t stack_used (void) { return 0; }
static void pc_ui_status (const m2_frame_t *f) { if (f->type == M2_T_STATUS && f->len >= 76) { m2_status_decode (f->pl, &last_st); last_caps = m2_get32 (f->pl + 72);
    if (f->len >= 104) ewin[ew_n++ % 64] = m2_get32 (f->pl + 100); } }
/* the FPGA's text terminal (text_term.v) as the TEXT frames leave it: Latin-1 with 0x02 / 0x03
   inverted on / off (capability bit 12), or ASCII with bit 7 = inverted; term[][] bit 8 = inverted */
static uint16_t term[30][80]; static int t_row, t_col, t_esc, t_erow, t_att;
static void pc_ui_text (const m2_frame_t *f)
{
    int l1 = (fake_caps & 0x1000u) != 0;
    for (int i = 0; i < f->len; i++) {
        uint8_t c = f->pl[i];
        if (t_esc == 1) { t_erow = c < 32 ? 0 : c - 32 > 29 ? 29 : c - 32; t_esc = 2; continue; }
        if (t_esc == 2) { t_row = t_erow; t_col = c < 32 ? 0 : c - 32 > 79 ? 79 : c - 32; t_esc = 0; continue; }
        if (c == 1) { t_esc = 1; continue; }
        if (l1 && (c == 2 || c == 3)) { t_att = c == 2; continue; }
        int pr = l1 ? ((c >= 0x20 && c < 0x7F) || c >= 0xA0) : ((c & 0x7F) >= 0x20 && (c & 0x7F) < 0x7F);
        if (!pr || t_col >= 80) continue;                 /* (the firmware never wraps: full rows after cursor moves) */
        term[t_row][t_col++] = l1 ? (uint16_t)(c | (t_att << 8)) : (uint16_t)((c & 0x7F) | ((c & 0x80) << 1));
    }
}
/* row r of the terminal as text (Latin-1 bytes), and whether its first cell is inverted */
static int term_row (int r, char *o) { for (int i = 0; i < 80; i++) o[i] = (char)(term[r][i] & 0xFF); o[80] = 0; return (term[r][0] >> 8) & 1; }
/* the FPGA's cover picture (cover_frames.v): rows and the show flag */
static uint16_t cimg[120][120]; static int cshow, crows, chmode = -1, chmask = -1;
static void pc_ui_image (const m2_frame_t *f)
{
    if (f->len >= 1 && f->pl[0] <= 1) cshow = f->pl[0];
    if (f->len == 2 && f->pl[0] == 3) chmode = f->pl[1];
    if (f->len == 2 && f->pl[0] == 4) chmask = f->pl[1];
    if (f->len == 242 && f->pl[0] == 2 && f->pl[1] < 120) { for (int i = 0; i < 120; i++) cimg[f->pl[1]][i] = (uint16_t)(f->pl[2 + 2 * i] | (f->pl[3 + 2 * i] << 8)); crows++; }
}
static void save_ppm (const char *name)
{
    FILE *o = fopen (name, "wb"); if (!o) return;
    fprintf (o, "P6 120 120 255\n");
    for (int y = 0; y < 120; y++) for (int x = 0; x < 120; x++) {
        uint16_t p = cimg[y][x]; uint8_t c[3] = { (uint8_t)(((p >> 11) & 31) * 255 / 31), (uint8_t)(((p >> 5) & 63) * 255 / 63), (uint8_t)((p & 31) * 255 / 31) };
        fwrite (c, 1, 3, o);
    }
    fclose (o);
}
/* the BL616's flash sectors for the screen settings (main.c nv_*): two candidates here; erased = 0xFF, a write only clears bits */
static uint8_t nvb[2][4096]; static int nvm_init, nvm_erases, nvm_writes; static uint32_t nv_base = 1;
#define nvm (nvb[nv_base - 1])
static void nvm_setup (void) { if (!nvm_init) { memset (nvb, 0xFF, sizeof nvb); nvm_init = 1; } }
static uint32_t nv_cand (int i) { return i < 2 ? (uint32_t)i + 1 : 0; }
static void nv_info (char *o, int n) { snprintf (o, (size_t)n, "flash (PC)"); }
static int nv_read (uint32_t off, uint8_t *p, uint32_t n) { nvm_setup (); if (off + n > 4096) return -1; memcpy (p, nvm + off, n); return 0; }
static int nv_erase (void) { nvm_setup (); memset (nvm, 0xFF, 4096); nvm_erases++; return 0; }
static int nv_write (uint32_t off, const uint8_t *p, uint32_t n) { nvm_setup (); if (off + n > 4096) return -1; for (uint32_t i = 0; i < n; i++) nvm[off + i] &= p[i]; nvm_writes++; return 0; }
#include "../ui.inc.c"

static int errors;
static void step (int n)
{
    for (int i = 0; i < n; i++) {
        link_poll (); pl_step ();
        uint32_t pr = pad_pressed (); if (pr) on_buttons (pr);
        if (i % 64 == 0 || pr) draw ();
    }
    draw ();
}
static void press (uint32_t b) { pads = M5_PAD_HERE | b; step (40); pads = M5_PAD_HERE; step (40); }
static void row_text (int r, char *o) { for (int i = 0; i < 80; i++) o[i] = (char)scr[r][i]; o[80] = 0; while (o[0] && o[strlen (o) - 1] == ' ') o[strlen (o) - 1] = 0; }
static int screen_has (const char *t)
{
    char b[81]; for (int r = 0; r < 30; r++) { row_text (r, b); if (strstr (b, t)) return 1; } return 0;
}
static int log_has (const char *t) { for (uint32_t i = log_n > LOG_N ? log_n - LOG_N : 0; i < log_n; i++) if (strstr (logl[i % LOG_N], t)) return 1; return 0; }
static void show (const char *title)
{
    char b[81]; printf ("---- %s\n", title);
    for (int r = 0; r < 30; r++) { row_text (r, b); int inv = scr_inv[r]; if (b[0] || inv) printf ("%2d%c|%s\n", r, inv ? '*' : ' ', b); }
}
static void expect (const char *what, int ok) { if (!ok) { errors++; printf ("ERROR: %s\n", what); } }
static int sel_is (const char *t) { char b[81]; for (int r = 3; r < 28; r++) if (scr_inv[r]) { row_text (r, b); return strstr (b, t) != NULL; } return 0; }

int main (int argc, char **argv)
{
    FILE *fi = argc > 1 ? fopen (argv[1], "rb") : NULL;
    if (!fi) { printf ("usage: pc_ui IMAGE\n"); return 2; }
    fseek (fi, 0, SEEK_END); img_n = ftell (fi); fseek (fi, 0, SEEK_SET); img = malloc ((size_t)img_n);
    if (fread (img, 1, (size_t)img_n, fi) != (size_t)img_n) return 2;
    fclose (fi);
    wvs_cache_sizes (1024, 8192, 512); wvs_reserve (); fileio_setup ();
    if (fileio_mount () != FR_OK) { printf ("mount failed\n"); return 1; }
    fake_caps = 0x7DFF;                                 /* the standalone player's capabilities (bit 12 Latin-1, bit 13 HDMI audio) */
    browse_open (""); view = V_BROWSE; pads = M5_PAD_HERE; step (10);
    show ("root");
    expect ("the root lists the folder first", sel_is ("[Album]"));
    expect ("the root lists z_single.wv", screen_has ("z_single.wv"));
    expect ("title shows the pad", screen_has ("pad: left"));
    press (M5_PAD_A);                                   /* into Album */
    show ("Album");
    expect ("inside /Album", screen_has ("/Album") && sel_is ("a1.wv"));
    press (M5_PAD_DOWN);
    expect ("DOWN chooses a2.wv", sel_is ("a2.wv"));
    press (M5_PAD_A);                                   /* play a2: a2 + a3 join (same format), then b1 */
    show ("now playing a2");
    expect ("now playing view", screen_has ("now playing") && screen_has ("a2.wv") && screen_has ("2 / 4"));
    expect ("next is a3", screen_has ("next: a3"));
    printf ("  cover 1: %s\n", logl[(log_n - 1) % LOG_N]);
    expect ("the folder's cover.jpg is shown", cshow && crows >= 120 && screen_has ("cover: /Album/cover.jpg"));
    save_ppm (getenv ("COVER_OUT1") ? getenv ("COVER_OUT1") : "cover1.ppm");
    press (M5_PAD_B);
    expect ("the cover is hidden in the folder view", !cshow);
    press (M5_PAD_SELECT);
    expect ("and shown again in the now-playing view", cshow);
    press (M5_PAD_START); step (100);
    { m5p_status_t st; m5p_get (&st); expect ("START pauses", st.paused); }
    press (M5_PAD_START);
    { m5p_status_t st; m5p_get (&st); expect ("START resumes", !st.paused); }
    for (int k = 0; k < 20000 && pl.active; k++) step (100);   /* to the end of the folder */
    show ("the folder played");
    {
        char b[81]; int gap = 0, endf = 0;
        for (uint32_t i = 0; i < log_n; i++) { if (strstr (logl[i % LOG_N], "a3.wv (gapless)")) gap = 1; if (strstr (logl[i % LOG_N], "end of the folder")) endf = 1; }
        (void)b;
        expect ("a3 joined a2 without a gap (log)", gap);
        expect ("the folder played to its end (log)", endf);
    }
    press (M5_PAD_B);                                   /* now playing -> folders */
    expect ("B goes back to the folders", screen_has ("folders"));
    press (M5_PAD_UP); press (M5_PAD_A);                /* a1: play from the start of the folder */
    press (M5_PAD_RIGHT);
    expect ("RIGHT: the next file (a2)", screen_has ("2 / 4") && screen_has ("a2.wv"));
    press (M5_PAD_LEFT);                                /* (the test's played frames grow slowly: under 3 s) the file before */
    expect ("LEFT: the file before (a1)", screen_has ("1 / 4") && screen_has ("a1.wv"));
    press (M5_PAD_Y); step (100);
    expect ("Y stops", !pl.active && screen_has ("Nothing is playing"));
    press (M5_PAD_B);
    press (M5_PAD_B);                                   /* up to the root, Album chosen */
    show ("back at the root");
    expect ("B goes up, with the folder we left chosen", sel_is ("[Album]") && screen_has (" /"));
    /* the embedded cover (APEv2 tag) of /Tagged/t1.wv, then /Prog (a progressive cover.jpg: refused, nothing shown) */
    for (int i = 0; i < browse.n; i++) if (!strcmp (l_name (&browse, i), "Tagged")) sel = i;
    press (M5_PAD_A); press (M5_PAD_A); step (200);
    show ("tagged");
    expect ("the embedded cover is shown", cshow && log_has ("cover: embedded in /Tagged/t1.wv"));
    save_ppm (getenv ("COVER_OUT2") ? getenv ("COVER_OUT2") : "cover2.ppm");
    /* tags: the APEv2 values in Latin-1 cells, folded to ASCII for an older bitstream; ID3v1 */
    expect ("title: UTF-8 to Latin-1, l stroke / z acute to base letters (o acute kept), en dash to '-'", screen_has ("Caf\xe9 \xd6lberg - L\xf3" "dz Tagged"));
    expect ("artist: the first value, trimmed", screen_has ("   Bj\xf6rk") && !screen_has ("Other"));
    expect ("the file name below the tags", screen_has ("   t1.wv"));
    expect ("next: t2's ID3v1 title and artist", screen_has ("next: Gar\xe7on  -  Zo\xeb"));
    {
        char b[81]; int ok = 0, inv0 = 0, inv5 = 1;
        for (int r = 0; r < 30; r++) { int inv = term_row (r, b); if (strstr (b, "Caf\xe9 \xd6lberg")) { ok = 1; inv5 = inv; } if (r == 0) inv0 = inv; }
        expect ("the terminal (Latin-1) got the title, row 0 inverted, the title row not", ok && inv0 && !inv5);
        fake_caps = 0x5FF; step (200);                  /* an older bitstream: ASCII, bit 7 = inverted */
        ok = 0; inv0 = 0; inv5 = 1;
        for (int r = 0; r < 30; r++) { int inv = term_row (r, b); if (strstr (b, "Cafe Olberg - Lodz")) { ok = 1; inv5 = inv; } if (r == 0) inv0 = inv; }
        expect ("an older bitstream: the title folded to ASCII, row 0 inverted by bit 7", ok && inv0 && !inv5);
        fake_caps = 0x7DFF; step (200);
        show ("tagged (terminal)");
    }
    press (M5_PAD_Y); press (M5_PAD_B); press (M5_PAD_B);
    for (int i = 0; i < browse.n; i++) if (!strcmp (l_name (&browse, i), "Prog")) sel = i;
    press (M5_PAD_A); press (M5_PAD_A); step (200);
    expect ("a progressive JPEG is refused: no cover", !cshow && screen_has ("not a baseline JPEG"));
    press (M5_PAD_Y); press (M5_PAD_B); press (M5_PAD_B);
    press (M5_PAD_X);
    expect ("X shows the log", screen_has ("WavPack player  -  log"));
    show ("log");
    expect ("the log view offers the HDMI output (Auto, no EDID yet: HDMI with audio)", screen_has ("A HDMI output: Auto (HDMI with audio)") && chmode == 0 && chmask == 0x7F);
    press (M5_PAD_A); press (M5_PAD_A);
    expect ("A twice: HDMI picture only, sent to the FPGA", screen_has ("A HDMI output: HDMI, picture only") && chmode == 1);
    press (M5_PAD_A); press (M5_PAD_A);
    expect ("A twice more: back to Auto", chmode == 0 && screen_has ("Auto ("));
    /* the screen's EDID: a TV with HDMI and 32 / 44.1 / 48 kHz; then a DVI monitor; the FPGA dividing the rate */
    fe_make ("TEST TV", 1, 0x07); step (400);
    expect ("EDID parsed: name, HDMI, rates", log_has ("screen: TEST TV, HDMI, audio PCM 32 / 44.1 / 48 kHz"));
    expect ("the screen's rates sent to the FPGA, HDMI with audio", chmask == 0x07 && chmode == 0);
    expect ("the log view says Auto (HDMI with audio)", screen_has ("A HDMI output: Auto (HDMI with audio)"));
    fe_div = 1; step (200);
    expect ("the FPGA's divider reported", log_has ("HDMI audio: the rate divided by 2 for the screen"));
    fe_div = 0;
    fe_make ("OLD MONITOR", 0, 0); step (400);
    expect ("a DVI-only EDID: DVI chosen, all rates mask", log_has ("screen: OLD MONITOR, DVI only") && chmode == 2 && chmask == 0x7F);
    expect ("the log view says Auto (DVI)", screen_has ("Auto (DVI (no audio))"));
    press (M5_PAD_A);
    expect ("A: HDMI with audio forced", chmode == 0 && screen_has ("A HDMI output: HDMI with audio"));
    press (M5_PAD_A); press (M5_PAD_A); press (M5_PAD_A);
    expect ("A three times more: Auto again (DVI)", chmode == 2);
    fe_valid = 0; step (300);
    expect ("no EDID: noticed", log_has ("screen: no EDID"));
    /* the output kept per screen: picture only for one screen, saved 3 s after the press; another screen: Auto;
       the first one again: picture only, from the flash */
    fe_make ("PACKED PIXELS", 1, 0x7F); step (400);
    expect ("a new screen: Auto", hdmi_mode == 0 && chmode == 0);
    press (M5_PAD_A); press (M5_PAD_A);
    expect ("A twice: picture only, for this screen", chmode == 1 && log_has ("HDMI output: HDMI, picture only (for PACKED PIXELS)"));
    clock_ms += 16u * 3100u; step (100);
    expect ("saved to the flash after 3 s", log_has ("HDMI output for PACKED PIXELS saved: HDMI, picture only") && !memcmp (nvb[0], "WVPSCRN1", 8));
    fe_make ("TEST TV", 1, 0x07); step (400);
    expect ("another screen: Auto (HDMI with audio)", hdmi_mode == 0 && chmode == 0 && chmask == 0x07);
    fe_make ("PACKED PIXELS", 1, 0x7F); step (400);
    expect ("the first screen again: picture only, remembered", hdmi_mode == 2 && chmode == 1 && log_has ("screen: PACKED PIXELS: HDMI output HDMI, picture only (saved"));
    show ("screen remembered");
    /* the sector filling up: the live records come back after an erase */
    { uint8_t k[6] = { 1, 2, 3, 4, 5, 6 }, pk[6]; scr_key (pk); int e0 = nvm_erases;
      for (int i = 0; i < 600; i++) { k[0] = (uint8_t)(i % 5); nv_put (k, 1 + i % 3, "X"); }
      k[0] = 4; int m4 = nv_find (k);
      expect ("a full sector compacted: the other screens' choices kept", nvm_erases > e0 && nv_find (pk) == 2 && m4 == 1 + 599 % 3); }
    /* A to Auto forgets it */
    press (M5_PAD_A); press (M5_PAD_A);
    clock_ms += 16u * 3100u; step (100);
    { uint8_t pk[6]; scr_key (pk); expect ("Auto forgets the screen", hdmi_mode == 0 && nv_find (pk) == 0); }
    /* someone else's data in the first candidate: the second one is used; in both: nothing is written */
    { nvm_setup (); memset (nvb, 0xFF, sizeof nvb); nvb[0][300] = 0x12; nv_state = 0; uint8_t k[6] = { 9 };
      expect ("first sector foreign: the second one used", nv_put (k, 1, "Y") == 0 && nvb[0][300] == 0x12 && nvb[0][0] == 0xFF && !memcmp (nvb[1], "WVPSCRN1", 8)
              && nv_find (k) == 1 && log_has ("kept in flash at 0x000002"));
      nv_state = 0;
      expect ("found again (ours) after a restart", nv_find (k) == 1 && nv_base == 2);
      memset (nvb, 0xFF, sizeof nvb); nvb[0][300] = 0x12; nvb[1][5] = 0x34; nv_state = 0; int w0 = nvm_writes;
      expect ("both foreign: nothing written", nv_put (k, 1, "Y") < 0 && nvm_writes == w0 && log_has ("no free flash sector"));
      memset (nvb, 0xFF, sizeof nvb); nv_state = 0; }
    press (M5_PAD_X);
    expect ("X again: back", screen_has ("folders"));
    /* a choice made while a file plays is written when playback stops (writing the flash stops the interrupts) */
    { int f = -1; for (int i = 0; i < browse.n; i++) if (!strcmp (l_name (&browse, i), "z_single.wv")) f = i;
      expect ("z_single.wv in the root", f >= 0); sel = f;
      press (M5_PAD_A); step (200);
      uint8_t pk[6]; scr_key (pk); int w0 = nvm_writes;
      press (M5_PAD_X); press (M5_PAD_A); clock_ms += 16u * 3100u; step (100);
      expect ("while playing: not written yet", pl.active && log_has ("HDMI output for PACKED PIXELS: saved when playback stops") && nvm_writes == w0 && nv_find (pk) == 0);
      press (M5_PAD_Y); step (100);
      expect ("stopped: written", nv_find (pk) == 1 && log_has ("HDMI output for PACKED PIXELS saved: HDMI with audio"));
      press (M5_PAD_A); press (M5_PAD_A); press (M5_PAD_A); clock_ms += 16u * 3100u; step (100);
      expect ("Auto again, forgotten", hdmi_mode == 0 && nv_find (pk) == 0);
      press (M5_PAD_X); if (view == V_NOW) press (M5_PAD_B); }
    /* a message longer than a row: the bottom line shows its start, cut with "...", not its last few characters */
    say ("tags: %s / %s\n", "A very long title that goes on and on and on for quite a while yes", "Some Artist With A Long Name");
    step (10);
    { char r28[81]; row_text (28, r28);
      expect ("a long message shows from its start, cut with ...", !strncmp (r28, "tags: A very long", 17) && strlen (r28) == 80 && !strcmp (r28 + 77, "...")); }
    /* DSD256 on a build without capability bit 7 (the Tang's 37.5 MHz decoder): refused, the folder goes on */
    fake_caps = 0x7DFF & ~0x80u;
    for (int i = 0; i < browse.n; i++) if (!strcmp (l_name (&browse, i), "z_dsd256.wv")) sel = i;
    press (M5_PAD_A); step (400);
    show ("DSD256 refused");
    expect ("DSD256 is refused without capability bit 7", log_has ("DSD256 needs a 75 MHz FPGA build (not played)"));
    press (M5_PAD_Y); fake_caps = 0x7DFF;
    printf ("%s\n", errors ? "SOME CHECKS FAILED" : "ALL PASS");
    return errors ? 1 : 0;
}
