// SPDX-License-Identifier: BSD-3-Clause
/* m5_player.c -- the device's player engine (see m5_player.h). */
#include <stdio.h>
#include <string.h>
#include "m2_proto.h"
#include "m5_player.h"

/* the FPGA's buffers (the credit windows): by default the SDRAM / DDR3 rings (4 MB each, as m5_host --sdram: the Game Bub, the Tang
   standalone player) and 32 block descriptor slots (NS_LOG2 5); m5p_set_window for a bitstream with block RAM buffers (the MiSTer
   core: 64 KB and 4 slots, as m5_host --bram) */
static long FIFO_CAP = 4000000L, FIFO2_CAP = 4000000L;
static uint32_t DESC_MAX = 32;
void m5p_set_window (long fifo, long fifo2, int descs)
{
    if (fifo > 0) FIFO_CAP = fifo;
    if (fifo2 > 0) FIFO2_CAP = fifo2;
    if (descs > 0) DESC_MAX = (uint32_t)descs;
}
#define RESET_RETRY_MS 100
#define TR_RING    8            /* gapless: tracks of the segment built but not yet finished playing (at most) */
#define REF_MAX    120          /* DATA_REF frames that may wait in the FPGA's reference queue (sd_ref.v: 128 entries) */

/* one track of the segment (gapless: the files that follow each other in one stream, joined without a RESET) */
typedef struct {
    long rate; int bits, channels, is_dsd, dsd_mult_log2, hybrid, lossless;
    uint32_t start;             /* the segment's frame count where this track begins */
    uint32_t frames;            /* its length in frames (an estimate until it is built) */
    int built;
} m5p_track_t;

static struct {
    m5p_status_t st;
    int open, built;                        /* a file is open in wvs; all its frames have been taken from wvs */
    uint8_t pend[8 + M2_MAXPL + 8]; int pend_n;   /* the next frame (re-encoded with our sequence number) */
    uint8_t ctl[16]; int ctl_n;             /* a CONTROL frame waiting to go first (pause / resume) */
    uint16_t seq;                           /* sequence number of the next frame after the RESET */
    int reset_ok; uint32_t reset_at; int reset_sends;
    uint32_t sent_data, sent_data2, sent_desc;   /* since the RESET (mod 2^32: the device's long is 32 bits, a long DSD256
                                               track passes 2 GB; differences against the STATUS counters stay exact) */
    uint32_t cons, cons2, descs;            /* what the FPGA has consumed (STATUS) */
    uint32_t base_bad, base_dseq, base_dovf; int have_base;
    m2_rxp_t rx;
    uint32_t dsd_bps;                       /* DSD: bytes per channel per second (for the length estimate) */
    /* underruns while paused are not underruns: the FPGA's counter goes on while its output is held (board) */
    uint32_t und_last, und_paused; uint32_t pause_played; int pause_hold;
    /* gapless: the files of one stream */
    wvs_opts_t opts;                        /* the options of m5p_start, for the files that join */
    char next[1040]; int has_next;          /* the file to join when the current one is built (m5p_set_next) */
    uint8_t cfg[16]; int cfg_len;           /* the segment's CONFIG (a file joins only with an identical one) */
    m5p_track_t tr[TR_RING]; int ntr;       /* tracks built or being built: number t is tr[t % TR_RING]; ntr = how many */
    uint32_t seg_played;                    /* the segment's frames played (STATUS) */
    int held_end;                           /* the END (its length) waits in P.pend: the ring was full when it came */
    /* DATA_REF frames (opts.refs): the FPGA queues them until its card reader has copied their bytes. A reference is
       surely done once the decoder has consumed past its last byte, so the end offsets of those sent are kept (per FIFO) and a
       new one goes only while fewer than REF_MAX are not yet consumed (conservative: the queue empties sooner than that) */
    uint32_t ref_end[2][REF_MAX + 8]; int ref_h[2], ref_n[2];
} P;

static void set_msg (const char *m) { snprintf (P.st.msg, sizeof P.st.msg, "%s", m); }

/* take the next frame from wvs and re-encode it with our sequence number (the builder numbers from 0; pause / resume frames
   are inserted, so the sender owns the numbering). RESET keeps sequence 0 and does not count. */
static void track_info (m5p_track_t *t);
static int join_next (void);

static void refill (void) {
    uint8_t pl[M2_MAXPL]; int n; uint8_t type; uint16_t len, sq;
    if (P.pend_n || P.built || !P.open) return;
    if (P.held_end) { n = P.held_end; P.held_end = 0; }
    else n = wvs_next (P.pend);
    if (n == 0) { P.built = 1; P.tr[(P.ntr - 1) % TR_RING].built = 1; track_info (&P.tr[(P.ntr - 1) % TR_RING]); return; }
    if (n < 0) { P.built = 1; P.st.state = M5P_ERROR; set_msg (wvs_message ()); return; }
    type = P.pend[1]; len = (uint16_t)(P.pend[4] | (P.pend[5] << 8));
    if (type == M2_T_CONTROL && len >= 1 && P.pend[6] == M2_C_END && P.has_next) {
        /* the end of a file with another one to follow: join it if it has the same format (the END is dropped then) */
        int j = join_next ();
        if (j < 0) { P.held_end = n; return; }   /* the ring of tracks is full: the END waits in P.pend, unsent */
        if (j > 0) return;                       /* joined: P.pend holds the next file's CONFIG, numbered */
        P.built = 1;                             /* not joined: this END is the segment's last frame */
    }
    sq = (uint16_t)(P.pend[2] | (P.pend[3] << 8));
    if (type == M2_T_RESET) { P.pend_n = n; P.seq = 0; return; }    /* the builder's RESET (sequence 0) */
    if (type == M2_T_CONFIG && P.ntr == 1 && len <= sizeof P.cfg) { memcpy (P.cfg, P.pend + 6, len); P.cfg_len = len; }
    if (sq == P.seq) { P.pend_n = n; P.seq++; return; }            /* the usual case: the builder's frame as it is */
    memcpy (pl, P.pend + 6, len);                                   /* built before a pause / resume was inserted: renumber */
    P.pend_n = m2_frame_encode (P.pend, type, P.seq++, pl, len);
}

/* The current file is built up to its END (in P.pend, not sent). Open the next file: if its CONFIG is the segment's, its frames
   continue the stream without RESET and START (as m5_host's gapless segments: its CONFIG is sent again, in place of the END),
   and 1 is returned with that CONFIG in P.pend; 0: it does not join (another format, or it cannot be opened): the END goes out
   and the segment ends there (the caller starts that file afresh); -1: not now (the tracks still to play fill the ring). */
static int join_next (void) {
    uint8_t f[8 + M2_MAXPL + 8]; char msg[256]; int n, k, ok = 1; uint16_t len;
    m5p_track_t *t;
    uint32_t done_frames;
    if (P.ntr - P.st.track >= TR_RING) return -1;
    t = &P.tr[(P.ntr - 1) % TR_RING];
    t->built = 1; track_info (t);                       /* its final length: all its blocks are built */
    done_frames = t->start + t->frames;
    P.has_next = 0;
    if (wvs_open (P.next, &P.opts, NULL, NULL, msg, sizeof msg)) ok = 0;
    for (k = 0; ok && k < 3; k++) {                     /* its first frames: RESET, CONFIG, START */
        n = wvs_next (f);
        if (n <= 0) { ok = 0; break; }
        len = (uint16_t)(f[4] | (f[5] << 8));
        if (k == 0 && f[1] != M2_T_RESET) ok = 0;
        if (k == 1 && (f[1] != M2_T_CONFIG || len != P.cfg_len || memcmp (f + 6, P.cfg, len))) ok = 0;
        if (k == 2 && !(f[1] == M2_T_CONTROL && len >= 1 && f[6] == M2_C_START)) ok = 0;
    }
    if (!ok) {                                          /* the segment ends with the END already in P.pend */
        wvs_close ();
        return 0;
    }
    /* joined: the CONFIG takes the END's place and our next number; the builder numbered its START 1 and continues from 2 */
    P.pend_n = m2_frame_encode (P.pend, M2_T_CONFIG, P.seq, P.cfg, (uint16_t)P.cfg_len);
    P.seq++;
    wvs_seq_add ((uint16_t)(P.seq - 2));
    t = &P.tr[P.ntr % TR_RING]; memset (t, 0, sizeof *t); t->start = done_frames; P.ntr++;
    track_info (t);
    P.st.segment_files++;
    return 1;
}

/* the file being built: its format and length (an estimate from the header until all its blocks are built) */
static void track_info (m5p_track_t *t) {
    wvs_info_t i; wvs_info (&i);
    t->rate = i.rate; t->bits = i.bits; t->channels = i.channels; t->is_dsd = i.is_dsd; t->dsd_mult_log2 = i.dsd_mult_log2;
    t->hybrid = i.hybrid; t->lossless = i.wvc_used > 0;
    if (t->built || P.built) t->frames = (uint32_t)i.frames;
    else if (i.total_samples != 0xFFFFFFFFu && i.rate > 0) {
        if (!i.is_dsd) t->frames = i.total_samples;
        else if (i.dsd_mult_log2 >= 2) t->frames = (uint32_t)((double)i.total_samples * (double)i.rate / (double)(352800L << (i.dsd_mult_log2 - 2)));
    }
}
/* the status shows the track that is playing (gapless: the segment's frame count tells which) */
static void info_update (void) {
    m5p_track_t *t;
    if (P.open && !P.tr[(P.ntr - 1) % TR_RING].built) track_info (&P.tr[(P.ntr - 1) % TR_RING]);
    while (P.st.track + 1 < P.ntr && P.seg_played >= P.tr[(P.st.track + 1) % TR_RING].start) P.st.track++;
    t = &P.tr[P.st.track % TR_RING];
    P.st.rate = t->rate; P.st.bits = t->bits; P.st.channels = t->channels; P.st.is_dsd = t->is_dsd; P.st.dsd_mult_log2 = t->dsd_mult_log2;
    P.st.hybrid = t->hybrid; P.st.lossless = t->lossless; P.st.total_frames = t->frames;
    P.st.played_frames = P.seg_played - t->start;
}

int m5p_start (const char *path, const wvs_opts_t *o, uint32_t now_ms) {
    char msg[256]; int rc;
    m5p_stop ();
    memset (&P.st, 0, sizeof P.st);
    P.open = P.built = 0; P.pend_n = P.ctl_n = 0; P.reset_ok = 0; P.reset_sends = 0; P.reset_at = now_ms;
    P.sent_data = P.sent_data2 = P.sent_desc = 0; P.cons = P.cons2 = P.descs = 0; P.have_base = 0;
    P.ref_h[0] = P.ref_h[1] = P.ref_n[0] = P.ref_n[1] = 0;
    P.und_last = P.und_paused = 0; P.pause_hold = 0;
    if (o) P.opts = *o; else wvs_default_opts (&P.opts);
    P.has_next = 0; P.held_end = 0; P.cfg_len = 0; P.seg_played = 0;
    memset (P.tr, 0, sizeof P.tr); P.ntr = 1; P.st.track = 0; P.st.segment_files = 1;
    rc = wvs_open (path, &P.opts, NULL, NULL, msg, sizeof msg);
    if (rc) { P.st.state = M5P_ERROR; set_msg (msg); return rc; }
    P.open = 1; P.st.state = M5P_STARTING;
    info_update ();
    refill ();                                    /* the RESET */
    return 0;
}

void m5p_stop (void) {
    if (P.open) wvs_close ();
    P.open = 0; P.built = 1; P.ctl_n = 0; P.has_next = 0; P.held_end = 0;
    /* a lone RESET silences the FPGA at once and empties its buffers; sent by the next m5p_tx */
    P.pend_n = m2_frame_encode (P.pend, M2_T_RESET, 0, NULL, 0);
    P.reset_ok = 1;                               /* nothing follows it, so there is nothing to confirm */
    if (P.st.state == M5P_STARTING || P.st.state == M5P_PLAYING) P.st.state = M5P_IDLE;
}

void m5p_pause (int on) {
    uint8_t pl[5]; uint16_t sq;
    if (P.st.state != M5P_PLAYING || on == P.st.paused) return;
    pl[0] = on ? M2_C_PAUSE : M2_C_RESUME; m2_put32 (pl + 1, 0);
    if (P.pend_n && P.pend[1] != M2_T_RESET) {      /* the CONTROL goes before the pending frame: it takes that frame's number */
        uint8_t type = P.pend[1], pl2[M2_MAXPL]; uint16_t len = (uint16_t)(P.pend[4] | (P.pend[5] << 8));
        sq = (uint16_t)(P.pend[2] | (P.pend[3] << 8));
        memcpy (pl2, P.pend + 6, len);
        P.pend_n = m2_frame_encode (P.pend, type, (uint16_t)(sq + 1), pl2, len);
    } else sq = P.seq;
    P.seq++;
    wvs_seq_add (1);                                /* the builder's later frames take the numbers after it */
    P.ctl_n = m2_frame_encode (P.ctl, M2_T_CONTROL, sq, pl, 5);
    P.st.paused = on;
    if (on) { P.pause_played = P.seg_played; P.pause_hold = 1; }
}

static void refs_retire (void) {
    int k;
    for (k = 0; k < 2; k++) {
        uint32_t c = k ? P.cons2 : P.cons;
        while (P.ref_n[k] && (int32_t)(c - P.ref_end[k][P.ref_h[k]]) >= 0) { P.ref_h[k] = (P.ref_h[k] + 1) % (REF_MAX + 8); P.ref_n[k]--; }
    }
}
static int may_send (const uint8_t *f) {
    uint8_t type = f[1]; uint32_t len = (uint32_t)(f[4] | (f[5] << 8));
    if (type == M2_T_DREF && len >= M2_DREF_LEN) {          /* the bytes it names count as DATA / DATA2 */
        type = f[6] == 2 ? M2_T_DATA2 : M2_T_DATA; len = m2_get32 (f + 6 + 7);
        refs_retire ();
        if (P.ref_n[0] + P.ref_n[1] >= REF_MAX) return 0;
    }
    if (type == M2_T_DATA && P.sent_data + len - P.cons > (uint32_t)FIFO_CAP) return 0;
    if (type == M2_T_DATA2 && P.sent_data2 + len - P.cons2 > (uint32_t)FIFO2_CAP) return 0;
    if (type == M2_T_BLOCK && P.sent_desc + 1 - P.descs > DESC_MAX) return 0;
    return 1;
}
static void count_sent (const uint8_t *f) {
    uint8_t type = f[1]; uint32_t len = (uint32_t)(f[4] | (f[5] << 8));
    if (type == M2_T_DREF && len >= M2_DREF_LEN) {
        int k = f[6] == 2 ? 1 : 0;
        type = k ? M2_T_DATA2 : M2_T_DATA; len = m2_get32 (f + 6 + 7);
        P.ref_end[k][(P.ref_h[k] + P.ref_n[k]) % (REF_MAX + 8)] = (k ? P.sent_data2 : P.sent_data) + len; P.ref_n[k]++;
    }
    if (type == M2_T_DATA) P.sent_data += len;
    if (type == M2_T_DATA2) P.sent_data2 += len;
    if (type == M2_T_BLOCK) P.sent_desc++;
}

int m5p_tx (uint8_t *out, int room, uint32_t now_ms) {
    int n = 0;
    if (P.ctl_n && P.ctl_n <= room) { memcpy (out, P.ctl, (size_t)P.ctl_n); n += P.ctl_n; P.ctl_n = 0; }
    for (;;) {
        refill ();
        if (!P.pend_n || P.pend_n > room - n) break;
        if (P.pend[1] == M2_T_RESET) {
            if (P.reset_ok && !P.open) {           /* the stop RESET */
                memcpy (out + n, P.pend, (size_t)P.pend_n); n += P.pend_n; P.pend_n = 0;
                break;
            }
            if (P.reset_sends && now_ms - P.reset_at < RESET_RETRY_MS) break;
            memcpy (out + n, P.pend, (size_t)P.pend_n); n += P.pend_n;
            P.reset_at = now_ms; P.reset_sends++;
            break;                                   /* the RESET stays pending until a STATUS confirms it */
        }
        if (!P.reset_ok || !may_send (P.pend)) break;
        memcpy (out + n, P.pend, (size_t)P.pend_n); n += P.pend_n;
        count_sent (P.pend); P.pend_n = 0;
    }
    if (P.open && P.st.state != M5P_ERROR) {
        info_update ();                                          /* every pass: DSD learns its rate from the first block */
        /* DSD256 needs a decoder clock of 75 MHz (STATUS capability bit 7); a slower build plays it with gaps and noise, and on
           the Tang standalone player the card reads it needs left the firmware too busy for the gamepad (board) */
        const m5p_track_t *b = &P.tr[(P.ntr - 1) % TR_RING];
        if (b->is_dsd && b->dsd_mult_log2 >= 4 && (P.st.caps & 1u) && !(P.st.caps & 0x80u)) {
            P.st.state = M5P_ERROR; set_msg ("DSD256 needs a 75 MHz FPGA build (not played)");
        }
    }
    return n;
}

static void on_status (const uint8_t *pl, int len) {
    uint16_t eseq; uint32_t cons, descs, cons2 = 0, bad, dseq, dovf; uint8_t pflags;
    if (len < 76) return;
    eseq = m2_get16 (pl); cons = m2_get32 (pl + 3); descs = m2_get32 (pl + 7);
    bad = m2_get32 (pl + 28); dseq = m2_get32 (pl + 32); dovf = m2_get32 (pl + 36);
    if (len >= 96) cons2 = m2_get32 (pl + 80);
    P.st.caps = m2_get32 (pl + 72);
    if (!P.reset_ok) {
        if (P.reset_sends && eseq == 0 && cons == 0 && descs == 0 && cons2 == 0) {
            P.reset_ok = 1; P.pend_n = 0;          /* the confirmed RESET leaves the queue */
            P.base_bad = bad; P.base_dseq = dseq; P.base_dovf = dovf; P.have_base = 1;
            P.st.state = M5P_PLAYING;
        }
        return;
    }
    if (!P.open) return;
    if ((int32_t)(cons - P.cons) > 0) P.cons = cons;
    if ((int32_t)(cons2 - P.cons2) > 0) P.cons2 = cons2;
    if ((int32_t)(descs - P.descs) > 0) P.descs = descs;
    P.seg_played = m2_get32 (pl + 40);
    info_update ();
    {   /* paused, or resumed but not yet playing again (the RESUME is still on its way): the counter's rise is not counted */
        uint32_t raw = m2_get32 (pl + 48), d = raw - P.und_last;
        P.und_last = raw;
        /* the STATUS that first shows playback moving again still carries the rise from the end of the pause
           (hundreds of frames), so it is left out too; the hold ends after it */
        if (P.pause_hold) P.und_paused += d;
        /* the position the pause really stopped at: the FPGA plays on a little after the PAUSE is sent (it is still on its
           way), so the position taken at m5p_pause can be passed before the output stops, and the hold then ended at the first
           STATUS after the RESUME, before playback moved again: the Game Bub counted 639 underruns in the 1.5 s after a 10 s
           pause (none elsewhere). So while paused it follows the reported position. */
        if (P.pause_hold && P.st.paused) P.pause_played = P.seg_played;
        if (P.pause_hold && !P.st.paused && P.seg_played != P.pause_played) P.pause_hold = 0;
        P.st.underruns = raw - P.und_paused;
    }
    pflags = pl[56];
    if (P.have_base && (bad != P.base_bad || dseq != P.base_dseq || dovf != P.base_dovf) && P.st.state == M5P_PLAYING) {
        P.st.state = M5P_ERROR;
        snprintf (P.st.msg, sizeof P.st.msg, "the FPGA lost frames (bad %u, out of sequence %u, no room %u)", bad - P.base_bad, dseq - P.base_dseq, dovf - P.base_dovf);
    }
    if ((pflags & 4) && P.st.state == M5P_PLAYING) { P.st.state = M5P_ERROR; set_msg ("format refused by the FPGA (sample rate, channels or sample type)"); }
    if (P.built && (pflags & 0x10) && (pflags & 0x80) && P.st.state == M5P_PLAYING && !P.pend_n) P.st.state = M5P_DONE;
}

void m5p_rx (const uint8_t *b, int n, uint32_t now_ms) {
    int i; m2_frame_t f;
    (void)now_ms;
    for (i = 0; i < n; i++) {
        if (m2_rxp_step (&P.rx, b[i], &f) != 1) continue;
        if (f.type == M2_T_STATUS) on_status (f.pl, f.len);
        else if (f.type == 0x82 && f.len >= 8) {   /* BLOCK_DONE: [4..7] flags */
            uint32_t fl = m2_get32 (f.pl + 4);
            P.st.blocks_done++;
            if (fl & 0x06) P.st.blocks_bad++;      /* decode error / muted */
        }
    }
}

void m5p_get (m5p_status_t *s) { *s = P.st; }

void m5p_set_next (const char *path) {
    if (!path || !path[0] || strlen (path) >= sizeof P.next) { P.has_next = 0; return; }
    memcpy (P.next, path, strlen (path) + 1); P.has_next = 1;
}

/* a line of the engine's state for a diagnostic print (the Tang player's board runs) */
int m5p_debug (char *o, int n) {
    return snprintf (o, (size_t)n, "next seq %u, reset %s (%d sent), in flight: data %u, data2 %u, blocks %u, refs %d+%d; pending %s %u",
                     (unsigned)P.seq, P.reset_ok ? "ok" : "unconfirmed", P.reset_sends, (unsigned)(P.sent_data - P.cons),
                     (unsigned)(P.sent_data2 - P.cons2), (unsigned)(P.sent_desc - P.descs), P.ref_n[0], P.ref_n[1],
                     P.pend_n ? "frame type" : "nothing", P.pend_n ? (unsigned)P.pend[1] : 0u);
}
