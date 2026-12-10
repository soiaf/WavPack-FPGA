// SPDX-License-Identifier: BSD-3-Clause
/* m5_player.h -- the device's player engine: plays one .wv file through the M5 frame protocol with
 * no PC. It takes frames from wvs.c (the streaming frame builder) and sends them when the FPGA has room for them, and reads the
 * FPGA's uplink (STATUS, BLOCK_DONE) for the credits, the playback position and the end of the track.
 *
 * Simpler than the PC's sender (host/m2_sender.h): the link is assumed reliable (the Game Bub's MCU-FPGA bus), so there is no
 * frame list and no go-back-N; one frame is held at a time. A frame the FPGA nevertheless reports lost (STATUS frames_bad /
 * drop_seq / drop_ovf rising) ends the track with an error. The RESET that starts a track is repeated until a STATUS confirms it.
 * Memory: wvs.c's ~11 KB plus about 5 KB here. No allocation. BSD.
 *
 * Use: m5p_start (file); then, in a loop: m5p_rx (bytes from the FPGA), m5p_tx (bytes to the FPGA, at most what its RX FIFO has
 * room for), m5p_get (state, position) for the display. m5p_pause, m5p_stop at any time.
 */
#ifndef M5_PLAYER_H
#define M5_PLAYER_H
#include <stdint.h>
#include "wvs.h"

enum { M5P_IDLE = 0, M5P_STARTING, M5P_PLAYING, M5P_DONE, M5P_ERROR };

typedef struct {
    int state;                  /* M5P_* */
    int paused;
    long rate; int bits, channels, is_dsd, dsd_mult_log2, hybrid, lossless;   /* lossless: correction file in use */
    uint32_t total_frames;      /* the track length in output frames (0 = unknown); exact once all blocks are built */
    uint32_t played_frames;     /* frames the FPGA has played (STATUS consumer frames) */
    uint32_t underruns;         /* STATUS underruns (the FPGA starved) */
    uint32_t blocks_done, blocks_bad;   /* BLOCK_DONE records, and those with a non-zero flag other than lossless / silence */
    uint32_t caps;              /* the bitstream's STATUS capabilities */
    int track;                  /* gapless: which file of the segment is playing (0 = the one m5p_start opened); the fields above
                                   (format, total_frames, played_frames) are that file's */
    int segment_files;          /* files in the segment so far (1 + those joined): the next one to give m5p_set_next is this one */
    char msg[256];              /* why it stopped (M5P_ERROR), or a note */
} m5p_status_t;

/* start playing a file (stops what is playing): 0 ok, else the open error (msg in m5p_get) */
int  m5p_start (const char *path, const wvs_opts_t *o, uint32_t now_ms);
/* bytes from the FPGA's uplink (any amount, any time) */
void m5p_rx (const uint8_t *b, int n, uint32_t now_ms);
/* fill out[] with whole frames, at most room bytes, that may be sent now; returns the byte count (0 = nothing now) */
int  m5p_tx (uint8_t *out, int room, uint32_t now_ms);
void m5p_pause (int on);        /* CONTROL PAUSE / RESUME */
void m5p_stop (void);           /* a RESET (silences the FPGA at once), then idle */
void m5p_get (m5p_status_t *s);
/* the engine's internal state as one line of text (diagnostics) */
int m5p_debug (char *o, int n);
/* Gapless: the file to play after the current one, without a gap when it has the same format (sample rate, bits,
   channels, DSD mode): it then continues the same stream (no RESET), and status.track / segment_files move on. A file of
   another format (or one that cannot be opened) does not join: the current segment ends (DONE) and the caller starts that file
   with m5p_start (a short gap). Give it once the previous one has joined (segment_files grew); NULL: none. */
void m5p_set_next (const char *path);
/* the FPGA's buffer sizes, if not the default 4 MB rings and 32 block slots (bytes of FIFO 1, of FIFO 2; block slots; 0 keeps one) */
void m5p_set_window (long fifo, long fifo2, int descs);

#endif
