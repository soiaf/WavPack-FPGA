// SPDX-License-Identifier: BSD-3-Clause
/* m2_sender.h -- PC-side stream sender engine (frame list, credits, go-back-N).
 *
 * Time is an abstract int64 "now" supplied by the caller (byte-times in the
 * golden simulator, microseconds in the real host program); `rto` is in the
 * same unit.  The engine never touches a port: the caller asks for the next
 * frame when the wire is free (m2s_next_frame) and feeds decoded STATUS
 * frames in (m2s_on_status).
 *
 * Retransmission rules (validated in the M0 model):
 *  - fast path: a STATUS with the dropped flag whose expected_seq is behind
 *    the next frame to send rewinds the send pointer once per expected_seq;
 *  - timeout: no progress for `rto` while frames are outstanding rewinds to
 *    the oldest unacknowledged frame;
 *  - the caller finishes the frame on the wire first (frames are handed out
 *    whole), so a rewind never truncates a frame.
 * Credits: DATA may be sent only while (bytes sent - consumed seen) <= fifo_cap,
 * BLOCK only while (descs sent - descs consumed seen) <= desc_max.  Counters
 * are cumulative modulo 2^32 and compared modularly.
 * DATA2 (correction-file bytes): the same against consumed2 and fifo2_cap (STATUS [80:83]; the caller sets
 * st_cons2 / st_have2 before m2s_on_status). The RESET carries the consumed2 preload as its third word.
 */
#ifndef M2_SENDER_H
#define M2_SENDER_H
#include <stdlib.h>
#include "m2_proto.h"

typedef struct { uint8_t type; uint16_t len; uint8_t *pl; long cum_data, cum_desc, cum_data2; } m2_sf_t;

typedef struct {
    m2_sf_t *F; int nf, cap;
    uint16_t seq0;
    uint32_t cons_base, desc_base;
    int fifo_cap, desc_max;
    int64_t rto;
    /* run state */
    int reset_confirmed;
    int64_t reset_sent_at; int reset_sends;
    int next_idx, acked_idx;
    int64_t last_progress; long rewound_e; int rewinds;
    uint32_t cons_seen, desc_seen;
    long frames_sent;
    uint16_t last_e;
    int64_t reset_timeout;
    /* expected results (computed from the frame list) */
    long total_data; long total_blocks; uint32_t exp_data_crc, exp_desc_crc;
    /* the second FIFO (DATA2, correction-file bytes) */
    uint32_t cons2_base, cons2_seen; int fifo2_cap; long total_data2; uint32_t exp_data2_crc;
    uint32_t st_cons2; int st_have2;      /* the STATUS being processed: its consumed2, and whether it has one (96-byte STATUS) */
} m2_sender_t;

static inline void m2s_add(m2_sender_t *s, uint8_t type, uint8_t *pl, uint16_t len) {
    if (s->nf == s->cap) { s->cap = s->cap ? s->cap * 2 : 256; s->F = (m2_sf_t *)realloc(s->F, (size_t)s->cap * sizeof(m2_sf_t)); }
    s->F[s->nf].type = type; s->F[s->nf].len = len; s->F[s->nf].pl = pl; s->nf++;
}

/* Build a random stream: CONFIG, SET_RATE, START, then blocks of (BLOCK, DATA...), then END.
 * payload bytes per block uniform in [pmin, pmax]. */
static inline void m2s_build(m2_sender_t *s, m2_rng_t *r, int nblocks, int pmin, int pmax,
                             uint32_t rate_clocks, uint16_t seq0, uint32_t cons_base, uint32_t desc_base,
                             int fifo_cap, int desc_max, int64_t rto) {
    int b, i; long cd = 0, cs = 0;
    uint8_t *p;
    memset(s, 0, sizeof *s);
    s->seq0 = seq0; s->cons_base = cons_base; s->desc_base = desc_base;
    s->fifo_cap = fifo_cap; s->desc_max = desc_max; s->rto = rto;
    s->rewound_e = -1; s->cons_seen = cons_base; s->desc_seen = desc_base;
    p = (uint8_t *)calloc(1, 16); p[0] = 1; p[1] = 1; m2s_add(s, M2_T_CONFIG, p, 16);
    p = (uint8_t *)calloc(1, 5); p[0] = M2_C_SETRATE; m2_put32(p + 1, rate_clocks); m2s_add(s, M2_T_CONTROL, p, 5);
    p = (uint8_t *)calloc(1, 5); p[0] = M2_C_START; m2_put32(p + 1, 0); m2s_add(s, M2_T_CONTROL, p, 5);
    for (b = 0; b < nblocks; b++) {
        long payload = pmin + (long)(m2_rnd32(r) % (uint32_t)(pmax - pmin + 1)), left = payload;
        int dl = 60 + (int)(m2_rnd32(r) % 1400);
        uint8_t *d = (uint8_t *)malloc((size_t)dl);
        for (i = 0; i < dl; i++) d[i] = (uint8_t)m2_rnd32(r);
        m2_put32(d + 0, (uint32_t)b); m2_put32(d + 4, 2048); m2_put32(d + 8, 0); m2_put32(d + 12, (uint32_t)payload);
        m2s_add(s, M2_T_BLOCK, d, (uint16_t)dl);
        while (left > 0) {
            int l = 150 + (int)(m2_rnd32(r) % 363);
            if (l > left) l = (int)left;
            p = (uint8_t *)malloc((size_t)l);
            for (i = 0; i < l; i++) p[i] = (uint8_t)m2_rnd32(r);
            m2s_add(s, M2_T_DATA, p, (uint16_t)l);
            left -= l;
        }
    }
    p = (uint8_t *)calloc(1, 5); p[0] = M2_C_END; m2s_add(s, M2_T_CONTROL, p, 5);
    s->exp_data_crc = 0xFFFFFFFFu; s->exp_desc_crc = 0xFFFFFFFFu;
    for (i = 0; i < s->nf; i++) {
        int k;
        s->F[i].cum_data = cd; s->F[i].cum_desc = cs;
        if (s->F[i].type == M2_T_DATA) { cd += s->F[i].len; for (k = 0; k < s->F[i].len; k++) s->exp_data_crc = m2_crc32_update(s->exp_data_crc, s->F[i].pl[k]); }
        if (s->F[i].type == M2_T_BLOCK) { cs += 1; for (k = 0; k < s->F[i].len; k++) s->exp_desc_crc = m2_crc32_update(s->exp_desc_crc, s->F[i].pl[k]); }
    }
    s->total_data = cd; s->total_blocks = cs;
}

static inline void m2s_on_status(m2_sender_t *s, int64_t now, const m2_status_t *st) {
    int idx;
    if (!s->reset_confirmed) {
        if (st->expected_seq == s->seq0 && st->consumed == s->cons_base && st->descs == s->desc_base && (!s->st_have2 || s->st_cons2 == s->cons2_base)) {
            s->reset_confirmed = 1; s->last_progress = now;
        }
        return;
    }
    if ((int32_t)(st->consumed - s->cons_seen) > 0) s->cons_seen = st->consumed;
    if (s->st_have2 && (int32_t)(s->st_cons2 - s->cons2_seen) > 0) s->cons2_seen = s->st_cons2;
    if ((int32_t)(st->descs - s->desc_seen) > 0) s->desc_seen = st->descs;
    /* expected_seq is a 16-bit counter but a stream can have more than 65535 frames: unwrap it relative to the last acknowledged frame
       (a STATUS older than that gives a huge delta, which the idx <= nf test below rejects) */
    idx = s->acked_idx + (int)(uint16_t)(st->expected_seq - (uint16_t)(s->seq0 + s->acked_idx));
    if (idx <= s->nf && idx > s->acked_idx) { s->acked_idx = idx; s->rewound_e = -1; s->last_progress = now; }
    /* the board may acknowledge frames past a rewind point: a timeout rewind (no STATUS for rto, e.g. the PC was busy) set next_idx
       back to the acknowledgement known then, and STATUS frames already on their way then report everything received. Frames
       before acked_idx are freed (m5_host sender_release), so never resend them (m5_host read a freed payload and
       crashed on Windows) */
    if (s->next_idx < s->acked_idx) s->next_idx = s->acked_idx;
    s->last_e = st->expected_seq;
    if (st->flags & 1) {
        if (idx < s->next_idx && s->rewound_e != (long)st->expected_seq && idx >= s->acked_idx) {
            s->next_idx = idx; s->rewound_e = st->expected_seq; s->rewinds++;
        }
    }
}

static inline int m2s_may_send(const m2_sender_t *s, int idx) {
    const m2_sf_t *f = &s->F[idx];
    long cons = (long)(uint32_t)(s->cons_seen - s->cons_base);
    long desc = (long)(uint32_t)(s->desc_seen - s->desc_base);
    long cons2 = (long)(uint32_t)(s->cons2_seen - s->cons2_base);
    if (f->type == M2_T_DATA && f->cum_data + f->len - cons > s->fifo_cap) return 0;
    if (f->type == M2_T_DATA2 && f->cum_data2 + f->len - cons2 > (s->fifo2_cap ? s->fifo2_cap : s->fifo_cap)) return 0;
    if (f->type == M2_T_BLOCK && f->cum_desc + 1 - desc > s->desc_max) return 0;
    return 1;
}

/* Called when the wire is free.  Returns the length of the frame written to out (0 = nothing to send now). */
static inline int m2s_next_frame(m2_sender_t *s, int64_t now, uint8_t *out, int paused) {
    if (!s->reset_confirmed) {
        if (s->reset_sends == 0 || now - s->reset_sent_at > s->rto) {
            uint8_t pl[12];
            m2_put32(pl, s->cons_base); m2_put32(pl + 4, s->desc_base); m2_put32(pl + 8, s->cons2_base);
            s->reset_sent_at = now; s->reset_sends++;
            return m2_frame_encode(out, M2_T_RESET, s->seq0, pl, 12);     /* bitstreams without FIFO 2 read the first 8 bytes */
        }
        return 0;
    }
    if (s->acked_idx < s->next_idx && now - s->last_progress > s->rto) {
        s->next_idx = s->acked_idx; s->rewinds++; s->last_progress = now; s->rewound_e = -1;
    }
    if (s->acked_idx == s->next_idx) s->last_progress = now;
    if (s->next_idx < s->acked_idx) s->next_idx = s->acked_idx;
    if (!paused && s->next_idx < s->nf && m2s_may_send(s, s->next_idx)) {
        m2_sf_t *f = &s->F[s->next_idx];
        int n = m2_frame_encode(out, f->type, (uint16_t)(s->seq0 + s->next_idx), f->pl, f->len);
        s->next_idx++; s->frames_sent++;
        return n;
    }
    return 0;
}
#endif
