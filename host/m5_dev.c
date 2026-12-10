// SPDX-License-Identifier: BSD-3-Clause
/* m5_dev.c -- the device's player engine (common/c/m5_player.c + wvs.c) run on a PC: plays .wv files on an M5 board
 * exactly as the Game Bub's firmware will, with the serial port in place of the Game Bub's MCU-FPGA bus. It is
 * the test bench for the device code: same frames, same flow control, same end-of-track detection, no PC-side reference decode.
 *   m5_dev PORT FILE.wv [...] [--baud B] [--dsd-rate N] [--no-wvc] [--pause-at S --pause-for S] [--stop-at S] [--fixed] [--gapless]
 * --gapless: each next file is given to the engine (m5p_set_next) and joins the stream when its format matches
 * (no RESET between them), as the Game Bub plays a folder; a segment PASSes as one.
 * Per file: PASS when the FPGA reports the track played to the end with no underruns and no damaged blocks (BLOCK_DONE flags),
 * and the frames played equal the frames the descriptors carry. Works on the Edge board (12 Mbaud by default), the Game Bub over
 * USB, and m5_emu.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "m2_serial.h"
#include "m5_player.h"

static uint32_t now_ms (void) { return (uint32_t)(m2_now_us () / 1000); }

int main (int argc, char **argv) {
    const char *port = NULL; unsigned baud = 12000000u; wvs_opts_t o; int i, nf = 0, nfail = 0;
    double pause_at = -1, pause_for = 2, stop_at = -1; int gapless = 0;
    const char *files[256];
    m2_port *p;
    wvs_default_opts (&o); o.wvc = 1;
    for (i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (!strcmp (a, "--baud") && i + 1 < argc) { baud = (unsigned)atol (argv[++i]); if (baud < 100) baud *= 1000000u; }
        else if (!strcmp (a, "--dsd-rate") && i + 1 < argc) o.dsd_rate = (uint32_t)atol (argv[++i]);
        else if (!strcmp (a, "--no-wvc")) o.wvc = 0;
        else if (!strcmp (a, "--fixed")) { o.fixed = 1; o.datamax = 2048; }
        else if (!strcmp (a, "--pause-at") && i + 1 < argc) pause_at = atof (argv[++i]);
        else if (!strcmp (a, "--pause-for") && i + 1 < argc) pause_for = atof (argv[++i]);
        else if (!strcmp (a, "--stop-at") && i + 1 < argc) stop_at = atof (argv[++i]);
        else if (!strcmp (a, "--gapless")) gapless = 1;
        else if (!port) port = a;
        else if (nf < 256) files[nf++] = a;
    }
    if (!port || !nf) { fprintf (stderr, "usage: m5_dev PORT FILE.wv [...] [--baud B] [--dsd-rate N] [--no-wvc] [--fixed] [--pause-at S --pause-for S] [--stop-at S]\n"); return 2; }
    setvbuf (stdout, NULL, _IONBF, 0);
    if (!(p = m2p_open (port, baud))) return 1;
    for (i = 0; i < nf; ) {
        static uint8_t in[8192], out[16384];
        m5p_status_t s; uint32_t t0 = now_ms (), last = t0, paused_at = 0; int paused = 0, did_pause = 0, stopped = 0, n;
        int seg_given = 1, track_shown = 0;
        if (m5p_start (files[i], &o, now_ms ())) { m5p_get (&s); printf ("%s: %s\n", files[i], s.msg); nfail++; i++; continue; }
        if (gapless && i + 1 < nf) m5p_set_next (files[i + 1]);
        for (;;) {
            uint32_t t = now_ms ();
            while ((n = m2p_read (p, in, sizeof in)) > 0) m5p_rx (in, n, t);
            if (n < 0) { printf ("serial read error\n"); return 1; }
            n = m5p_tx (out, sizeof out, t);
            if (n > 0 && m2p_write (p, out, n) < 0) { printf ("serial write error\n"); return 1; }
            m5p_get (&s);
            if (gapless && s.segment_files != seg_given) {      /* a file joined: give the one after it */
                seg_given = s.segment_files;
                printf ("  [%s joins without a gap]\n", files[i + seg_given - 1]);
                m5p_set_next (i + seg_given < nf ? files[i + seg_given] : NULL);
            }
            if (s.track != track_shown) { track_shown = s.track; printf ("  [now playing %s]\n", files[i + s.track]); }
            if (s.state == M5P_DONE || s.state == M5P_ERROR || s.state == M5P_IDLE) break;
            if (s.rate > 0) {
                double pos = (double)s.played_frames / (double)s.rate;
                if (pause_at >= 0 && !did_pause && pos >= pause_at) { m5p_pause (1); paused = did_pause = 1; paused_at = t; printf ("  [pause at %.2f s]\n", pos); }
                if (paused && t - paused_at >= (uint32_t)(pause_for * 1000)) { m5p_pause (0); paused = 0; printf ("  [resume]\n"); }
                if (stop_at >= 0 && !stopped && pos >= stop_at) { m5p_stop (); stopped = 1; printf ("  [stop at %.2f s]\n", pos); }
            }
            if (t - last >= 1000) {
                last = t;
                printf ("  %s %.1f / %.1f s  %ld Hz %d-bit%s%s  underruns %u  blocks %u (damaged %u)\n", s.state == M5P_STARTING ? "starting" : "playing",
                        s.rate ? (double)s.played_frames / s.rate : 0.0, s.rate ? (double)s.total_frames / s.rate : 0.0, s.rate, s.bits,
                        s.is_dsd ? " DSD" : "", s.lossless ? " lossless" : "", s.underruns, s.blocks_done, s.blocks_bad);
            }
            if (n == 0) m2_sleep_us (500);
        }
        /* a stop: send the RESET out */
        if (stopped) { n = m5p_tx (out, sizeof out, now_ms ()); if (n > 0) m2p_write (p, out, n); }
        m5p_get (&s);
        {
            int ok = s.state == M5P_DONE && s.underruns == 0 && s.blocks_bad == 0 && s.played_frames == s.total_frames;
            if (stopped) ok = (s.state == M5P_IDLE);
            printf ("%s %s  %.2f s played of %.2f s, %ld Hz %d-bit %d ch%s%s, underruns %u, blocks %u (damaged %u), %.1f s wall%s%s\n",
                    ok ? "DEV PASS" : "DEV FAIL", files[i + s.track], s.rate ? (double)s.played_frames / s.rate : 0.0, s.rate ? (double)s.total_frames / s.rate : 0.0,
                    s.rate, s.bits, s.channels, s.is_dsd ? " DSD" : "", s.lossless ? " lossless" : "", s.underruns, s.blocks_done, s.blocks_bad,
                    (now_ms () - t0) / 1000.0, s.msg[0] ? ": " : "", s.msg);
            if (!ok) nfail += s.segment_files;
            if (s.segment_files > 1) printf ("  (a gapless segment of %d files: %s .. %s)\n", s.segment_files, files[i], files[i + s.segment_files - 1]);
        }
        i += stopped ? 1 : s.segment_files;
    }
    m2p_close (p);
    printf (nfail ? "DEV %d of %d FAILED\n" : "DEV ALL PASS: %d file(s)\n", nfail ? nfail : nf, nf);
    return nfail != 0;
}
