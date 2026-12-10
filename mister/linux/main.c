// SPDX-License-Identifier: BSD-3-Clause
/* main.c -- the WavPack player for MiSTer: the Linux side. BSD.
 *
 * The Tang Console standalone player's firmware (tang/player_fw: ui.inc.c, tags.c, cover.c, and common/c's stream builder and
 * player engine) on MiSTer's Linux, the ARM of the DE10-Nano. The FPGA side is the WavPack core (mister/WavPack.sv). This file
 * is the platform layer, as tang/player_fw/main.c is on the BL616:
 *   - the link: two byte rings in the DDR3 at 0x38000000, shared with the core (mister/rtl/ddr_link.v, layout in its header),
 *     mapped through /dev/mem; the same M2 frames as everywhere else go through them;
 *   - the files: plain Linux files under the music folder (ff_posix.c gives the firmware its FatFs calls; default
 *     /media/fat/music); the bitstream bytes go as DATA frames (the core cannot read the card itself);
 *   - the settings (the HDMI output per screen, unused here: MiSTer does HDMI) in a file beside the program.
 * The program runs all the time (started from /media/fat/linux/user-startup.sh) and touches the DDR3 only while MiSTer has the
 * WavPack core loaded (/tmp/CORENAME, written by MiSTer's main program): another core may use that memory. When the core stops
 * answering (another core loaded, or the core reloaded), it waits and connects again.
 *
 * Usage: wvplayer [MUSIC_FOLDER]
 * For tests on a PC: WVM_MEM=FILE maps that file instead of /dev/mem, WVM_ANYCORE=1 skips the /tmp/CORENAME check
 * (mister/linux/test: core_emu.c plays the core's part), WVM_CORENAME=FILE reads the core's name from FILE. */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "ff.h"
#include "m2_proto.h"
#include "m5_player.h"

void say (const char *fmt, ...);         /* ui.inc.c */
#define UI_REFS 0                         /* DATA frames: the core has no card of its own */
#define UI_FPGA_NAME "the WavPack core"
/* the cover: 240 x 240, written straight into the DDR3 for the core (mister/rtl/cover_ddr.v), not sent as IMAGE row frames */
static void cover_row_ddr (int row, const uint16_t *px);
#define UI_COVER_ROW(row, px) cover_row_ddr ((row), (px))

/* ---------------- time ---------------- */
uint32_t now_ms (void)
{
    struct timespec t; clock_gettime (CLOCK_MONOTONIC, &t);
    return (uint32_t)((uint64_t)t.tv_sec * 1000u + (uint64_t)t.tv_nsec / 1000000u);
}
static void sleep_ms (int ms) { struct timespec t = { ms / 1000, (long)(ms % 1000) * 1000000L }; nanosleep (&t, NULL); }

/* ---------------- the link: rings in the DDR3 ---------------- */
#define RING_PHYS 0x38000000u
#define RING_LEN  0x220000u               /* the rings, and the cover at +0x200000 */
#define H_MAGIC   0x00u                   /* [31:0] magic, [63:32] session (ours) */
#define H_DOWN_WR 0x08u                   /* ours */
#define H_DOWN_RD 0x10u                   /* the core's */
#define H_UP_WR   0x18u                   /* the core's */
#define H_UP_RD   0x20u                   /* ours */
#define H_ACK     0x28u                   /* the core's: [31:0] magic, [63:32] the session it accepted */
#define DOWN_OFF  0x10000u
#define DOWN_SIZE (1u << 20)
#define UP_OFF    0x110000u
#define UP_SIZE   (1u << 18)
#define MAGIC     0x314D5657u
#define COVER_OFF 0x200000u                /* the cover (mister/rtl/cover_ddr.v): 240 rows of 240 RGB565 pixels, 512 bytes apart */
#define COVER_STRIDE 512u
static volatile uint8_t *mem;
static uint32_t dw, ur, session;
static int link_up, any_core;
static uint32_t t_rx;                     /* when the last STATUS arrived */
static uint32_t rd32 (uint32_t off) { return *(volatile uint32_t *)(mem + off); }
static void wr32 (uint32_t off, uint32_t v) { *(volatile uint32_t *)(mem + off) = v; }
static void barrier (void) { __sync_synchronize (); }

static int mem_open (void)
{
    const char *f = getenv ("WVM_MEM");
    int fd = f ? open (f, O_RDWR) : open ("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { fprintf (stderr, "wvplayer: cannot open %s: %s\n", f ? f : "/dev/mem", strerror (errno)); return -1; }
    void *p = mmap (NULL, RING_LEN, PROT_READ | PROT_WRITE, MAP_SHARED, fd, f ? 0 : RING_PHYS);
    close (fd);
    if (p == MAP_FAILED) { fprintf (stderr, "wvplayer: mmap: %s\n", strerror (errno)); return -1; }
    mem = p;
    return 0;
}
/* is the WavPack core loaded? (MiSTer writes the loaded core's name to /tmp/CORENAME) */
static char core_name[64] = "(none yet)";
static int core_loaded (void)
{
    if (any_core) return 1;
    const char *cn = getenv ("WVM_CORENAME");              /* (tests: another file in its place) */
    char b[64] = { 0 }; FILE *f = fopen (cn ? cn : "/tmp/CORENAME", "r");
    if (!f) { snprintf (core_name, sizeof core_name, "(no /tmp/CORENAME)"); return 0; }
    size_t n = fread (b, 1, sizeof b - 1, f); fclose (f);
    while (n && (b[n - 1] == '\n' || b[n - 1] == '\r' || b[n - 1] == ' ')) b[--n] = 0;
    snprintf (core_name, sizeof core_name, "%s", b);
    return !strcmp (b, "WavPack");
}
/* still loaded? Checked at most every 100 ms while connected: once MiSTer loads another core, that core may
   use this part of the DDR3, so nothing more is written there (waiting for 3 s without STATUS would leave the rings, the cover
   and the header being written meanwhile) */
static int core_gone_said;
static int core_still_loaded (void)
{
    static uint32_t t_chk;
    if (any_core || now_ms () - t_chk < 100) return 1;
    t_chk = now_ms ();
    if (core_loaded ()) return 1;
    return 0;
}
/* a new session: the core answers within a few polls (about 30 us each) */
static int link_connect (void)
{
    if (!core_loaded ()) return 0;
    session = (uint32_t)time (NULL) ^ ((uint32_t)getpid () << 16) ^ now_ms ();
    if (session == 0) session = 1;
    wr32 (H_MAGIC + 4, session); barrier (); wr32 (H_MAGIC, MAGIC); barrier ();
    uint32_t t0 = now_ms ();
    while (now_ms () - t0 < 300) {
        if (rd32 (H_ACK) == MAGIC && rd32 (H_ACK + 4) == session) {
            barrier ();
            dw = rd32 (H_DOWN_RD); ur = rd32 (H_UP_WR);
            link_up = 1; t_rx = now_ms ();
            return 1;
        }
        sleep_ms (2);
    }
    return 0;
}
void link_poll (void);
/* frames to the core, waiting for room in the ring (giving up after 2 s: the core has gone) */
static uint32_t slog_n;
static int moved;                        /* bytes went either way in this round of the main loop */
void link_send (const uint8_t *p, int n)
{
    if (!link_up) return;
    if (!core_still_loaded ()) { link_up = 0; core_gone_said = 1; return; }
    slog_n++;
    uint32_t t0 = now_ms ();
    while (n > 0) {
        uint32_t room = DOWN_SIZE - (dw - rd32 (H_DOWN_RD));
        if (room == 0) {
            if (now_ms () - t0 > 2000) { link_up = 0; return; }
            if (!core_still_loaded ()) { link_up = 0; core_gone_said = 1; return; }
            link_poll (); sleep_ms (1); continue;
        }
        uint32_t k = (uint32_t)n < room ? (uint32_t)n : room;
        for (uint32_t i = 0; i < k; i++) mem[DOWN_OFF + ((dw + i) & (DOWN_SIZE - 1))] = p[i];
        barrier ();
        dw += k; wr32 (H_DOWN_WR, dw); barrier (); moved = 1;
        p += k; n -= (int)k;
    }
}

/* ---------------- the uplink: frames to their users (as tang/player_fw/main.c) ---------------- */
static m2_rxp_t up;
static m2_status_t last_st; static uint32_t last_caps; static int have_status;
static uint32_t st_blk, st_played, st_n; static uint8_t st_pflags;
static uint32_t pads;                    /* the joystick (STATUS [96:99], capability bit 11) */
static uint32_t ewin[64]; static uint32_t ew_n;   /* (the EDID window: none on MiSTer) */
void link_poll (void)
{
    if (!link_up) return;
    m2_frame_t f;
    uint32_t uw = rd32 (H_UP_WR);
    barrier ();
    if (uw == ur) return;
    moved = 1;
    while (ur != uw) {
        uint8_t c = mem[UP_OFF + (ur & (UP_SIZE - 1))]; ur++;
        if (m2_rxp_step (&up, c, &f) != 1) continue;
        if (f.type == M2_T_STATUS && f.len >= 76) {
            m2_status_t s; m2_status_decode (f.pl, &s);
            last_st = s; last_caps = m2_get32 (f.pl + 72); have_status = 1; t_rx = now_ms ();
            st_blk = m2_get32 (f.pl + 20); st_played = m2_get32 (f.pl + 40); st_pflags = f.pl[56]; st_n++;
            if (f.len >= 100) pads = m2_get32 (f.pl + 96);
            if (f.len >= 104) ewin[ew_n++ % 64] = m2_get32 (f.pl + 100);
        }
        m5p_rx (up.buf, 8 + f.len, now_ms ());
    }
    barrier ();
    wr32 (H_UP_RD, ur);
}

/* ---------------- what ui.inc.c needs besides ---------------- */
static uint32_t stack_used (void) { return 0; }
static void diag (void)
{
    char b[200];
    m5p_debug (b, sizeof b); say ("  engine: %s\n", b);
    say ("  core (%u STATUS): expects seq %u, frames ok %u bad %u seq %u room %u, flags %02x, blocks %u (%u bad), play flags %02x\n",
         (unsigned)st_n, (unsigned)last_st.expected_seq, (unsigned)last_st.frames_ok, (unsigned)last_st.frames_bad,
         (unsigned)last_st.drop_seq, (unsigned)last_st.drop_ovf, last_st.flags, (unsigned)(st_blk & 0xFFFFu), (unsigned)(st_blk >> 16),
         st_pflags);
}
void fileio_close_all (void) { }
/* the settings sector (ui.inc.c nv_*, the HDMI output per screen; MiSTer has no use for it, but the code is shared): a 4 KB file */
static char nv_file[600];
static uint32_t nv_base = 1;
static uint32_t nv_cand (int i) { return i == 0 ? 1u : 0u; }
static void nv_info (char *o, int n) { snprintf (o, (size_t)n, "file %.50s", nv_file); }
static int nv_load (uint8_t *b)
{
    memset (b, 0xFF, 4096);
    FILE *f = fopen (nv_file, "rb"); if (!f) return 0;
    size_t r = fread (b, 1, 4096, f); fclose (f); (void)r; return 0;
}
static int nv_read (uint32_t off, uint8_t *p, uint32_t n) { uint8_t b[4096]; if (off + n > 4096) return -1; nv_load (b); memcpy (p, b + off, n); return 0; }
static int nv_store (const uint8_t *b) { FILE *f = fopen (nv_file, "wb"); if (!f) return -1; size_t w = fwrite (b, 1, 4096, f); fclose (f); return w == 4096 ? 0 : -1; }
static int nv_erase (void) { uint8_t b[4096]; memset (b, 0xFF, sizeof b); return nv_store (b); }
static int nv_write (uint32_t off, const uint8_t *p, uint32_t n)
{
    uint8_t b[4096]; if (off + n > 4096) return -1; nv_load (b);
    for (uint32_t i = 0; i < n; i++) b[off + i] &= p[i];     /* (as flash: a write only clears bits) */
    return nv_store (b);
}
#include "ui.inc.c"

static void cover_row_ddr (int row, const uint16_t *px)
{
    if (row < 0 || row >= COVER_N || !link_up || !core_still_loaded ()) return;
    volatile uint32_t *d = (volatile uint32_t *)(mem + COVER_OFF + (uint32_t)row * COVER_STRIDE);
    for (int i = 0; i < COVER_N / 2; i++) d[i] = (uint32_t)px[2 * i] | ((uint32_t)px[2 * i + 1] << 16);
    if (row == COVER_N - 1) barrier ();   /* all of it in the DDR3 before the show frame */
}

/* the screen's lines also go to stdout (the log file) */
static uint32_t log_out;
static void log_flush (void)
{
    while (log_out < log_n) { if (log_n - log_out <= LOG_N) printf ("%s\n", logl[log_out % LOG_N]); log_out++; }
    fflush (stdout);
}

/* the core has just answered: start from a clean state (the core may have been reloaded: its screen, cover and player are empty) */
static void on_connect (void)
{
    uint8_t f[16];
    have_status = 0;
    uint32_t t0 = now_ms (), tp = 0;
    while (!have_status && now_ms () - t0 < 3000) {
        if (now_ms () - tp >= 200) { tp = now_ms (); link_send (f, m2_frame_encode (f, M2_T_PING, 0, NULL, 0)); }
        link_poll (); sleep_ms (1);
    }
    if (!have_status) { say ("the core does not answer (no STATUS)\n"); link_up = 0; return; }
    link_send (f, m2_frame_encode (f, M2_T_RESET, 0, NULL, 0));
    uint32_t t1 = now_ms (); while (now_ms () - t1 < 100) { link_poll (); sleep_ms (1); }
    say ("core connected (session %08x): capabilities %04x, flags %02x\n", (unsigned)session, (unsigned)last_caps, last_st.flags);
    scr_all = 1; cov_shown = -1; cov_have = 0; cov_key[0] = 0; cov_check = 1;   /* screen and cover again */
}

int main (int argc, char **argv)
{
    setvbuf (stdout, NULL, _IOLBF, 0);
    if (argc > 1) snprintf (ff_root, sizeof ff_root, "%s", argv[1]);
    { size_t l = strlen (ff_root); while (l > 1 && ff_root[l - 1] == '/') ff_root[--l] = 0; }
    { char d[512]; snprintf (d, sizeof d, "%s", argv[0]); char *s = strrchr (d, '/'); if (s) *s = 0; else snprintf (d, sizeof d, ".");
      snprintf (nv_file, sizeof nv_file, "%s/wvplayer_settings.bin", d); }
    any_core = getenv ("WVM_ANYCORE") != NULL;
    if (mem_open ()) return 1;
    wvs_set_clock (NULL);
    /* the core's stream buffers are block RAM (WavPack.sv: m5_core FIFO_AW 16, NS_LOG2 2, SD_FIFO 0): 64 KB each and 4 block slots,
       not the 4 MB rings the engine assumes by default (board, every track stopped with "no room" after ~69 KB) */
    m5p_set_window (1L << 16, 1L << 16, 1 << 2);
    say ("WavPack player for MiSTer (Linux side), build %s %s. Music folder %s.\n", __DATE__, __TIME__, ff_root);
    log_flush ();
    int mounted = 0, was_up = 0;
    uint32_t t_draw = 0, t_try = 0;
    for (;;) {
        if (!link_up) {
            if (was_up) {                                  /* the core went away */
                if (core_gone_said) say ("MiSTer loaded another core (%s): waiting for the WavPack core\n", core_name);
                else say ("the core stopped answering: waiting for it\n");
                log_flush (); core_gone_said = 0;
                pl_stop (); pl.stopped_err = 0; was_up = 0;
            }
            if (now_ms () - t_try < 500) { sleep_ms (20); continue; }
            t_try = now_ms ();
            if (!link_connect ()) {
                static char said[64]; static uint32_t t_said;
                if (strcmp (said, core_name) && now_ms () - t_said > 2000) {   /* (in the log: which core MiSTer has loaded) */
                    snprintf (said, sizeof said, "%s", core_name); t_said = now_ms ();
                    printf ("waiting for the WavPack core: MiSTer's core is %s%s\n", core_name,
                            strcmp (core_name, "WavPack") ? "" : " (loaded, but it does not answer)");
                }
                continue;
            }
            on_connect ();
            if (!link_up) continue;
            was_up = 1;
            if (!mounted) {
                if (f_mount (NULL, "", 0) == FR_OK) {
                    mounted = 1; browse_open ("");
                    say ("music folder %s: %d entries\n", ff_root, browse.n);
                    view = V_BROWSE;
                } else say ("no music folder %s (make it and put .wv files in it); trying again\n", ff_root);
            }
            draw (); log_flush ();
            continue;
        }
        moved = 0;
        if (!core_still_loaded ()) { link_up = 0; core_gone_said = 1; continue; }
        link_poll ();
        pl_step ();
        uint32_t pr = pad_pressed ();
        if (pr) on_buttons (pr);
        if (pr || now_ms () - t_draw >= 100) {
            t_draw = now_ms ();
            if (!mounted && f_mount (NULL, "", 0) == FR_OK) { mounted = 1; browse_open (""); view = V_BROWSE; say ("music folder %s: %d entries\n", ff_root, browse.n); }
            draw (); log_flush ();
        }
        if (now_ms () - t_rx > 3000) link_up = 0;          /* no STATUS for 3 s */
        if (!moved && !pl.active) sleep_ms (5);            /* idle: a few ms between rounds */
        else if (!moved) sleep_ms (1);
    }
}
