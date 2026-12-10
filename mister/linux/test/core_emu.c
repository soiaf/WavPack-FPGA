// SPDX-License-Identifier: BSD-3-Clause
/* core_emu.c -- the WavPack core's part, on a PC, for testing wvplayer. BSD.
 * Maps the same file as wvplayer (WVM_MEM) and does what mister/rtl/ddr_link.v and the player core do, in software:
 *   - the core's side of the rings (session acknowledgement, down_rd / up_wr);
 *   - a player: DATA / DATA2 bytes go into two FIFOs of FIFO_CAP bytes (the MiSTer core's block RAM, 64 KB; a frame that does not
 *     fit is dropped and counted as "no room", as the core does), consumed at RATE bytes per ms; STATUS (100 bytes, with the joystick word)
 *     every 10 ms and after PING / RESET; done (play flags 0x90) once the stream has ended and been consumed;
 *   - the screen: TEXT frames into an 80 x 30 terminal (0x01 row col moves, 0x02 / 0x03 inverted on / off), IMAGE rows counted.
 * At each RESET and at the end it prints the stream that went before: FIFO 1 / 2 bytes and CRC-32 (compare with pc_test).
 * Usage: core_emu MEMFILE DURATION_MS [MS:PADHEX ...]   (each pad word is held for 150 ms; bits as m2_proto.h M5_PAD_*)
 * Prints the screen at the end. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include "m2_proto.h"

static volatile uint8_t *mem;
static uint32_t rd32 (uint32_t o) { return *(volatile uint32_t *)(mem + o); }
static void wr32 (uint32_t o, uint32_t v) { *(volatile uint32_t *)(mem + o) = v; }
static uint32_t now_ms (void) { struct timespec t; clock_gettime (CLOCK_MONOTONIC, &t); return (uint32_t)(t.tv_sec * 1000u + t.tv_nsec / 1000000u); }
#define DOWN_OFF 0x10000u
#define DOWN_SIZE (1u << 20)
#define UP_OFF 0x110000u
#define UP_SIZE (1u << 18)
#define MAGIC 0x314D5657u
#define RATE 3000u
#define FIFO_CAP 65536u

static uint32_t session, active, down_rd, up_wr;
static void up_put (const uint8_t *p, int n)
{
    if (!active) return;
    while (UP_SIZE - (up_wr - rd32 (0x20)) < (uint32_t)n) usleep (200);
    for (int i = 0; i < n; i++) mem[UP_OFF + ((up_wr + i) & (UP_SIZE - 1))] = p[i];
    __sync_synchronize (); up_wr += (uint32_t)n; wr32 (0x18, up_wr); __sync_synchronize ();
}

static uint32_t fill[2], cons[2], crc[2], nblock, pads, t_start, dovf; static int ended, streams;
static uint32_t crc32b (uint32_t c, uint8_t b) { c ^= b; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); return c; }
static void status (void)
{
    uint8_t pl[100], f[120]; memset (pl, 0, sizeof pl);
    int done = ended && cons[0] == fill[0] && cons[1] == fill[1];
    m2_put32 (pl + 3, cons[0]); m2_put32 (pl + 7, nblock); m2_put32 (pl + 36, dovf); m2_put32 (pl + 40, done ? 0x7FFFFFFFu : cons[0] / 8u);
    pl[56] = done ? 0x90 : 0;
    m2_put32 (pl + 72, 0x197Fu);                 /* as the MiSTer core: no DSD256 (bit 7), no references (bit 10); gamepad (11), Latin-1 text (12) */
    m2_put32 (pl + 80, cons[1]); m2_put32 (pl + 96, pads);
    up_put (f, m2_frame_encode (f, M2_T_STATUS, 0, pl, 100));
}
static void stream_end (void)
{
    if (fill[0] || fill[1]) {
        printf ("stream %d: FIFO 1 %u bytes %08x, FIFO 2 %u bytes %08x%s\n", ++streams, fill[0], crc[0] ^ 0xFFFFFFFFu, fill[1],
                crc[1] ^ 0xFFFFFFFFu, ended ? "" : " (not ended)");
        fflush (stdout);
    }
    fill[0] = fill[1] = cons[0] = cons[1] = nblock = 0; crc[0] = crc[1] = 0xFFFFFFFFu; ended = 0;
}

static uint8_t scr[30][80]; static int cr, cc, inv, esc, images;
static void text (const uint8_t *p, int n)
{
    for (int i = 0; i < n; i++) {
        uint8_t c = p[i];
        if (esc == 1) { cr = c - 32; esc = 2; continue; }
        if (esc == 2) { cc = c - 32; esc = 0; continue; }
        if (c == 0x01) { esc = 1; continue; }
        if (c == 0x02) { inv = 1; continue; }
        if (c == 0x03) { inv = 0; continue; }
        if (c == '\n') { cr++; cc = 0; continue; }
        if (c == '\r') { cc = 0; continue; }
        if (cr >= 0 && cr < 30 && cc >= 0 && cc < 80) scr[cr][cc] = c;
        cc++;
    }
}
static void frame (const m2_frame_t *f)
{
    switch (f->type) {
    case M2_T_PING: status (); break;
    case M2_T_RESET: stream_end (); status (); break;
    case M2_T_DATA: case M2_T_DATA2: {
        int k = f->type == M2_T_DATA2;
        if (fill[k] - cons[k] + f->len > FIFO_CAP) { dovf++; break; }
        for (int i = 0; i < f->len; i++) crc[k] = crc32b (crc[k], f->pl[i]);
        fill[k] += f->len; break; }
    case M2_T_BLOCK: nblock++; break;
    case M2_T_CONTROL: if (f->len >= 1 && f->pl[0] == M2_C_END) ended = 1; break;
    case M2_T_TEXT: text (f->pl, f->len); break;
    case M2_T_IMAGE: images++; break;
    default: break;
    }
}

int main (int argc, char **argv)
{
    if (argc < 3) { fprintf (stderr, "usage: core_emu MEMFILE DURATION_MS [MS:PADHEX ...]\n"); return 2; }
    int fd = open (argv[1], O_RDWR); if (fd < 0) { perror (argv[1]); return 2; }
    mem = mmap (NULL, 0x150000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0); close (fd);
    if (mem == MAP_FAILED) { perror ("mmap"); return 2; }
    uint32_t dur = (uint32_t)atoi (argv[2]);
    memset (scr, ' ', sizeof scr); crc[0] = crc[1] = 0xFFFFFFFFu;
    m2_rxp_t rx; memset (&rx, 0, sizeof rx);
    t_start = now_ms ();
    uint32_t t_st = 0, t_cons = now_ms (), t_poll = 0;
    while (now_ms () - t_start < dur) {
        uint32_t t = now_ms () - t_start;
        pads = 0;
        for (int a = 3; a < argc; a++) { unsigned at, w; if (sscanf (argv[a], "%u:%x", &at, &w) == 2 && t >= at && t < at + 150) pads |= w; }
        if (now_ms () - t_poll >= 1) {                    /* the header, as ddr_link polls it */
            t_poll = now_ms ();
            if (rd32 (0x00) == MAGIC && (!active || rd32 (0x04) != session)) {
                session = rd32 (0x04); down_rd = rd32 (0x08); up_wr = rd32 (0x20); active = 0;
                wr32 (0x10, down_rd); wr32 (0x18, up_wr); __sync_synchronize ();
                wr32 (0x2C, session); wr32 (0x28, MAGIC); __sync_synchronize (); active = 1;
                printf ("core_emu: session %08x accepted at %u ms\n", session, t); fflush (stdout);
            }
        }
        if (active) {
            uint32_t dwr = rd32 (0x08); __sync_synchronize ();
            m2_frame_t f;
            while (down_rd != dwr) { uint8_t c = mem[DOWN_OFF + (down_rd & (DOWN_SIZE - 1))]; down_rd++; if (m2_rxp_step (&rx, c, &f) == 1) frame (&f); }
            wr32 (0x10, down_rd);
            while (now_ms () != t_cons) {                 /* the decoder */
                t_cons++;
                for (int k = 0; k < 2; k++) { uint32_t d = fill[k] - cons[k]; cons[k] += d > RATE ? RATE : d; }
            }
            if (now_ms () - t_st >= 10) { t_st = now_ms (); status (); }
        }
        usleep (200);
    }
    stream_end ();
    printf ("core_emu: %d streams, %d IMAGE frames, %u frames with no room; the screen:\n", streams, images, dovf);
    for (int r = 0; r < 30; r++) {
        char l[81]; for (int c = 0; c < 80; c++) { uint8_t ch = scr[r][c]; l[c] = (ch >= 32 && ch < 127) ? (char)ch : (ch >= 0xA0 ? '~' : ' '); }
        l[80] = 0; int e = 80; while (e > 0 && l[e - 1] == ' ') l[--e] = 0;
        printf ("|%s\n", l);
    }
    return 0;
}
