// SPDX-License-Identifier: BSD-3-Clause
/* m2_fpga_model.h -- byte-accurate reference model of the FPGA side of the M2 transport.
 * Same acceptance rules as stream_frame_rx.v / stream_byte_fifo.v / stream_desc_q.v /
 * stream_consumer.v (see the comments there).  Used by m2_gen (golden model + stimulus
 * generator) and m2_emu (software FPGA on a pseudo terminal, for testing m2_host).
 */
#ifndef M2_FPGA_MODEL_H
#define M2_FPGA_MODEL_H
#include <stdio.h>
#include <stdlib.h>
#include "m2_proto.h"

typedef struct {
    int st;                      /* 0 HUNT 1 TYPE 2 SEQ0 3 SEQ1 4 LEN0 5 LEN1 6 PAY 7 CRC0 8 CRC1 */
    uint8_t ftype; uint16_t fseq, flen, cnt, crc; uint8_t len_lo, crc_lo; int wr_ok;
    uint8_t pl[16];
    int64_t last_t; int64_t rx_timeout;
    int status_req;                 /* set by PING, RESET and dropped frames */
    uint8_t *stage; int stage_n;        /* provisional bytes of the current frame */
    uint16_t expected_seq;
    uint32_t frames_ok, frames_bad, drop_seq, drop_ovf;
    int dropped;
    /* queues */
    uint8_t *fifo; int fifo_cap, fifo_n, fifo_h, fifo_t;
    uint8_t (*dq)[M2_MAXPL]; int *dq_len, dq_max, dq_n, dq_h, dq_t;
    /* control */
    int running, paused, ended, prefilled; uint32_t prefill_thr;
    /* consumer */
    uint32_t consumed, descs, data_crc, desc_crc; int blk_active; long blk_remaining; double cons_acc;
    uint32_t period;                /* consumer clocks per byte, from SET_RATE (used by m2_emu; m2_gen paces by scenario) */
    /* the second FIFO (DATA2, correction-file bytes): filled like the first; a block whose descriptor has the
       correction extension (byte 91 bit 6) takes its correction bytes from it as well */
    uint8_t *fifo2; int fifo2_cap, fifo2_n, fifo2_h, fifo2_t;
    uint32_t consumed2, data2_crc; long blk_remaining2;
    long resets;                    /* RESET frames accepted (fpga_reset clears frames_bad, so a caller cannot tell from that) */
    long flushes;
    long fifo_max;
} fpga_t;

static void fpga_init(fpga_t *f, int fifo_cap, int dq_max, int64_t rx_timeout) {
    memset(f, 0, sizeof *f);
    f->rx_timeout = rx_timeout; f->last_t = -1;
    f->fifo_cap = fifo_cap; f->dq_max = dq_max;
    f->fifo = (uint8_t *)calloc((size_t)fifo_cap, 1);
    f->stage = (uint8_t *)calloc(M2_MAXPL, 1);
    f->dq = (uint8_t (*)[M2_MAXPL])calloc((size_t)dq_max, M2_MAXPL);
    f->dq_len = (int *)calloc((size_t)dq_max, sizeof(int));
    f->data_crc = f->desc_crc = 0xFFFFFFFFu;
    f->fifo2_cap = fifo_cap; f->fifo2 = (uint8_t *)calloc((size_t)fifo_cap, 1); f->data2_crc = 0xFFFFFFFFu;
}

static void fpga_reset(fpga_t *f, uint16_t seq, uint32_t c, uint32_t d) {
    f->expected_seq = seq;
    f->frames_ok = 1; f->frames_bad = 0; f->drop_seq = 0; f->drop_ovf = 0;
    f->fifo_n = f->fifo_h = f->fifo_t = 0; f->dq_n = f->dq_h = f->dq_t = 0;
    f->running = f->paused = f->ended = f->prefilled = 0; f->prefill_thr = 0;
    f->consumed = c; f->descs = d; f->data_crc = f->desc_crc = 0xFFFFFFFFu;
    f->blk_active = 0; f->blk_remaining = 0; f->cons_acc = 0;
    f->fifo2_n = f->fifo2_h = f->fifo2_t = 0; f->data2_crc = 0xFFFFFFFFu; f->blk_remaining2 = 0;
}

static void fpga_bad(fpga_t *f) { f->frames_bad++; f->dropped = 1; f->status_req = 1; f->st = 0; f->stage_n = 0; }

static void fpga_rx(fpga_t *f, int64_t now, uint8_t b) {
    if (f->st != 0 && f->last_t >= 0 && now - f->last_t > f->rx_timeout) fpga_bad(f);
    f->last_t = now;
    switch (f->st) {
    case 0: if (b == M2_SYNC) { f->crc = 0xFFFF; f->st = 1; } break;
    case 1: f->ftype = b; f->crc = m2_crc16_update(f->crc, b); f->st = 2; break;
    case 2: f->fseq = (uint16_t)((f->fseq & 0xFF00) | b); f->crc = m2_crc16_update(f->crc, b); f->st = 3; break;
    case 3: f->fseq = (uint16_t)((f->fseq & 0x00FF) | (b << 8)); f->crc = m2_crc16_update(f->crc, b); f->st = 4; break;
    case 4: f->len_lo = b; f->crc = m2_crc16_update(f->crc, b); f->st = 5; break;
    case 5: {
        uint16_t len = (uint16_t)(f->len_lo | (b << 8));
        f->crc = m2_crc16_update(f->crc, b);
        if (len > M2_MAXPL) { fpga_bad(f); break; }
        f->flen = len; f->cnt = 0; f->stage_n = 0;
        if (f->ftype == M2_T_DATA)       f->wr_ok = (f->fseq == f->expected_seq) && (f->fifo_cap - f->fifo_n >= len);
        else if (f->ftype == M2_T_DATA2) f->wr_ok = (f->fseq == f->expected_seq) && (f->fifo2_cap - f->fifo2_n >= len);
        else if (f->ftype == M2_T_BLOCK) f->wr_ok = (f->fseq == f->expected_seq) && (f->dq_n < f->dq_max);
        else                             f->wr_ok = 0;
        f->st = (len == 0) ? 7 : 6;
        break; }
    case 6:
        f->crc = m2_crc16_update(f->crc, b);
        if (f->cnt < 16) f->pl[f->cnt] = b;
        if (f->wr_ok) f->stage[f->stage_n++] = b;
        f->cnt++;
        if (f->cnt == f->flen) f->st = 7;
        break;
    case 7: f->crc_lo = b; f->st = 8; break;
    default: {
        int seq_ok = (f->fseq == f->expected_seq);
        f->st = 0;
        if ((uint16_t)(f->crc_lo | (b << 8)) != f->crc) { fpga_bad(f); break; }
        if (f->ftype == M2_T_PING) { f->frames_ok++; f->status_req = 1; break; }
        if (f->ftype == M2_T_RESET) {
            uint32_t c = 0, d = 0;
            if (f->flen >= 8) { c = m2_get32(f->pl); d = m2_get32(f->pl + 4); }
            fpga_reset(f, f->fseq, c, d); f->status_req = 1; f->resets++;
            f->consumed2 = f->flen >= 12 ? m2_get32(f->pl + 8) : 0;
            break;
        }
        if (!seq_ok) { f->drop_seq++; f->dropped = 1; f->status_req = 1; break; }
        if ((f->ftype == M2_T_DATA || f->ftype == M2_T_DATA2 || f->ftype == M2_T_BLOCK) && !f->wr_ok) { f->drop_ovf++; f->dropped = 1; f->status_req = 1; break; }
        f->expected_seq++; f->frames_ok++;
        if (f->ftype == M2_T_DATA) {
            int i;
            for (i = 0; i < f->stage_n; i++) { f->fifo[f->fifo_t] = f->stage[i]; f->fifo_t = (f->fifo_t + 1) % f->fifo_cap; }
            f->fifo_n += f->stage_n; if (f->fifo_n > f->fifo_max) f->fifo_max = f->fifo_n;
        } else if (f->ftype == M2_T_DATA2) {
            int i;
            for (i = 0; i < f->stage_n; i++) { f->fifo2[f->fifo2_t] = f->stage[i]; f->fifo2_t = (f->fifo2_t + 1) % f->fifo2_cap; }
            f->fifo2_n += f->stage_n;
        } else if (f->ftype == M2_T_BLOCK) {
            memcpy(f->dq[f->dq_t], f->stage, (size_t)f->stage_n); f->dq_len[f->dq_t] = f->stage_n;
            f->dq_t = (f->dq_t + 1) % f->dq_max; f->dq_n++;
        } else if (f->ftype == M2_T_CONTROL && f->flen >= 5) {
            uint32_t arg = m2_get32(f->pl + 1);
            switch (f->pl[0]) {
            case M2_C_START: f->running = 1; f->paused = 0; f->prefill_thr = arg; f->prefilled = 0; break;
            case M2_C_PAUSE: f->paused = 1; break;
            case M2_C_RESUME: f->paused = 0; break;
            case M2_C_END: f->ended = 1; break;
            case M2_C_SETRATE: f->period = arg; break;
            default: break;
            }
        }
        break; }
    }
}

/* consumer, advanced by one tick; rate in bytes per tick */
static void fpga_consume(fpga_t *f, double rate) {
    f->cons_acc += rate;
    if ((unsigned)f->fifo_n >= f->prefill_thr) f->prefilled = 1;
    while (f->cons_acc >= 1.0) {
        int run_ok = f->running && !f->paused && (f->prefilled || f->ended);
        f->cons_acc -= 1.0;
        if (!run_ok) { if (f->cons_acc > 1.0) f->cons_acc = 1.0; continue; }
        if (!f->blk_active) {
            if (f->dq_n > 0) {
                uint8_t *d = f->dq[f->dq_h]; int k, len = f->dq_len[f->dq_h];
                f->blk_remaining = (len >= 16) ? (long)m2_get32(d + 12) : 0;
                f->blk_remaining2 = 0;
                if (len >= 120 && (d[91] & 0x40)) {          /* the correction extension: its byte count */
                    int nt = d[88] & 31, xo = 120 + 80 * nt;
                    if (nt <= 16 && len >= xo + 32) f->blk_remaining2 = (long)m2_get32(d + xo + 4);
                }
                for (k = 0; k < len; k++) f->desc_crc = m2_crc32_update(f->desc_crc, d[k]);
                f->dq_h = (f->dq_h + 1) % f->dq_max; f->dq_n--; f->descs++; f->blk_active = 1;
                if (f->blk_remaining == 0 && f->blk_remaining2 == 0) f->blk_active = 0;
            }
        } else {
            if (f->blk_remaining > 0 && f->fifo_n > 0) {
                f->data_crc = m2_crc32_update(f->data_crc, f->fifo[f->fifo_h]);
                f->fifo_h = (f->fifo_h + 1) % f->fifo_cap; f->fifo_n--; f->consumed++; f->blk_remaining--;
            }
            if (f->blk_remaining2 > 0 && f->fifo2_n > 0) {      /* the two FIFOs are taken side by side */
                f->data2_crc = m2_crc32_update(f->data2_crc, f->fifo2[f->fifo2_h]);
                f->fifo2_h = (f->fifo2_h + 1) % f->fifo2_cap; f->fifo2_n--; f->consumed2++; f->blk_remaining2--;
            }
            if (f->blk_remaining == 0 && f->blk_remaining2 == 0) f->blk_active = 0;
        }
    }
}


#endif
