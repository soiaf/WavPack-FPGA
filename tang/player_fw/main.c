// SPDX-License-Identifier: BSD-3-Clause
/* main.c -- the Tang Console 138K standalone player's BL616 firmware.
 * BSD, like common/. Secondary-boot firmware at flash 0x40000 (as tang/bl616_link).
 *
 * The FPGA (tang/m5, build.tcl STANDALONE=1) reads the microSD card: the BL616 cannot reach it on this board. Everything goes over
 * UART1 at 10 Mbit/s (GPIO28 -> FPGA V14, FPGA U15 -> GPIO27), as M2 frames (common/c/m2_proto.h):
 *   to the FPGA:  the player's stream (common/c/m5_player.c over common/c/wvs.c with opts.refs: the bitstream bytes go as DATA_REF
 *                 frames, which the FPGA serves from the card itself), SECTOR_READ frames for the file system (FatFs, through
 *                 fileio.c), and TEXT frames (0x0A) for the HDMI screen;
 *   from the FPGA: STATUS / BLOCK_DONE (to m5_player) and SECTOR frames (to fileio.c).
 * Received bytes go into a ring by interrupt (the uplink can bring 1 MB/s while we are sending), and are parsed in the main loop.
 *
 * The screen (HDMI, 80 x 30 text drawn by the FPGA) has three views: folders (browse the card with the gamepad,
 * A plays a file and the rest of its folder after it), now playing, and the log. Files of one format in a folder play without
 * gaps (m5p_set_next). Buttons: see on_buttons() and the help line at the bottom of each view. */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "bflb_mtimer.h"
#include "bflb_uart.h"
#include "bflb_gpio.h"
#include "bflb_flash.h"
#include "bflb_clock.h"
#include "board.h"
#include "bl616_glb.h"
#include "hardware/uart_reg.h"
#include "ff.h"
#include "m2_proto.h"
#include "m5_player.h"
#include "fileio.h"

static struct bflb_device_s *u1, *gpio;

/* ---------------- UART: receive ring (interrupt), blocking send ---------------- */
#define RX_RING 32768
static volatile uint8_t rx_ring[RX_RING];
static volatile uint32_t rx_w, rx_r, rx_lost;
static void uart_isr (int irq, void *arg)
{
    (void)irq; (void)arg;
    uint32_t st = bflb_uart_get_intstatus (u1);
    if (st & UART_INTSTS_RTO) bflb_uart_int_clear (u1, UART_INTCLR_RTO);
    while (bflb_uart_rxavailable (u1)) {
        uint8_t c = (uint8_t)bflb_uart_getchar (u1);
        if (rx_w - rx_r < RX_RING) { rx_ring[rx_w % RX_RING] = c; rx_w++; } else rx_lost++;
    }
}
uint32_t now_ms (void) { return (uint32_t)(bflb_mtimer_get_time_us () / 1000u); }
/* the frames sent last (diagnostics: which one the FPGA missed) */
#define SLOG 24
static struct { uint8_t type; uint16_t seq, len; uint32_t t; } slog[SLOG];
static uint32_t slog_n, t_reset_sent; static int reset_grace;
/* whole frames, back to back (every caller sends such): straight into the TX FIFO (the SDK's putchar reads the timer for its
   timeout at every byte) */
void link_send (const uint8_t *p, int n)
{
    for (int i = 0; i + 8 <= n; ) {
        if (p[i] != 0xA5) break;
        uint16_t len = (uint16_t)(p[i + 4] | (p[i + 5] << 8));
        slog[slog_n % SLOG].type = p[i + 1]; slog[slog_n % SLOG].seq = (uint16_t)(p[i + 2] | (p[i + 3] << 8));
        slog[slog_n % SLOG].len = len; slog[slog_n % SLOG].t = now_ms (); slog_n++;
        if (p[i + 1] == M2_T_RESET) { t_reset_sent = now_ms (); reset_grace = 3; }
        i += 8 + len;
    }
    uint32_t rb = u1->reg_base;
    for (int i = 0; i < n; i++) {
        while ((getreg32 (rb + UART_FIFO_CONFIG_1_OFFSET) & UART_TX_FIFO_CNT_MASK) == 0) { }
        putreg8 (p[i], rb + UART_FIFO_WDATA_OFFSET);
    }
}

/* ---------------- the uplink: frames to their users ---------------- */
static m2_rxp_t up;
static m2_status_t last_st; static uint32_t last_caps; static int have_status;
/* from the STATUS frames, for the screen and the diagnostics */
static uint32_t st_blk, st_played, st_n, fpga_resets; static uint8_t st_pflags;
static uint32_t pads;                    /* the gamepads (STATUS [96:99], capability bit 11), 0 when the bitstream has none */
/* the EDID window (STATUS [100:103], capability bit 14): queued here, taken by the screen code (ui.inc.c) */
static uint32_t ewin[64]; static uint32_t ew_n;
static char reset_note[120];
/* parse what has arrived; SECTOR frames go to fileio.c, the rest to the player engine */
void link_poll (void)
{
    m2_frame_t f;
    while (rx_r != rx_w) {
        uint8_t c = rx_ring[rx_r % RX_RING]; rx_r++;
        if (m2_rxp_step (&up, c, &f) != 1) continue;
        if (f.type == M2_T_SECTOR) { fileio_sector (f.pl, f.len); continue; }
        if (f.type == M2_T_STATUS && f.len >= 76) {
            m2_status_t s; m2_status_decode (f.pl, &s);
            /* the FPGA's counters went back with no RESET from us in the last second: its player was reset (seen as
               "out of sequence 1" and a buffer that empties at once) */
            /* (the next 3 STATUS after a RESET of ours are not judged: one may have left before it arrived; a longer
               grace would hide a reset in a file's first second) */
            if (reset_grace) reset_grace--;
            else if (have_status && s.frames_ok < last_st.frames_ok) {
                fpga_resets++;
                uint32_t ax = f.len >= 100 ? m2_get32 (f.pl + 96) : 0;   /* the reset causes counted by the FPGA (tang_m5_top) */
                snprintf (reset_note, sizeof reset_note, "frames ok %u -> %u, flags %02x; FPGA: main PLL lock lost %u, audio PLL %u, S0 %s%s",
                          (unsigned)last_st.frames_ok, (unsigned)s.frames_ok, s.flags, (unsigned)(ax >> 28), (unsigned)((ax >> 12) & 15u),
                          (ax & (1u << 27)) ? "pressed" : "not pressed", (ax & (1u << 11)) ? ", S0 glitched" : "");
            }
            last_st = s; last_caps = m2_get32 (f.pl + 72); have_status = 1;
            st_blk = m2_get32 (f.pl + 20); st_played = m2_get32 (f.pl + 40); st_pflags = f.pl[56]; st_n++;
            if (f.len >= 100) pads = m2_get32 (f.pl + 96);
            if (f.len >= 104) ewin[ew_n++ % 64] = m2_get32 (f.pl + 100);
        }
        m5p_rx (up.buf, 8 + f.len, now_ms ());
    }
}

/* The SDK's start-up stack is 4 KB, with the .bss right below it, and the stream builder and player engine need more (2 KB
 * frame buffers in several nested calls, about 6.5 KB in all), so the default stack would run into the .bss. main() moves to this one; its last 64 bytes hold a pattern that is checked once a second. */
#define STACK_BYTES (48 * 1024)
static uint32_t big_stack[STACK_BYTES / 4] __attribute__((aligned(16)));
static int stack_ok (void) { for (int i = 0; i < 16; i++) if (big_stack[i] != 0x57A6C0DEu) return 0; return 1; }
static uint32_t stack_used (void)
{
    uint32_t i = 16; while (i < STACK_BYTES / 4 && big_stack[i] == 0x57A6C0DEu) i++;
    return STACK_BYTES - 4u * i;
}

static const char *tname (uint8_t t)
{
    switch (t) { case M2_T_CONFIG: return "CFG"; case M2_T_BLOCK: return "BLK"; case M2_T_DATA: return "DAT"; case M2_T_DATA2: return "DT2";
                 case M2_T_CONTROL: return "CTL"; case M2_T_PING: return "PNG"; case M2_T_RESET: return "RST"; case M2_T_DREF: return "REF";
                 case M2_T_SREAD: return "SRD"; case M2_T_TEXT: return "TXT"; default: return "?"; }
}
/* what the engine and the FPGA last said, and the frames sent last (sequenced ones; SECTOR_READ / TEXT left out) */
static void diag (void)
{
    char b[200]; char l[120]; int k = 0;
    m5p_debug (b, sizeof b); say ("  engine: %s\n", b);
    say ("  FPGA (%u STATUS): expects seq %u, frames ok %u bad %u seq %u room %u, flags %02x%s%s%s, blocks %u (%u bad), play flags %02x\n",
         (unsigned)st_n, (unsigned)last_st.expected_seq, (unsigned)last_st.frames_ok, (unsigned)last_st.frames_bad,
         (unsigned)last_st.drop_seq, (unsigned)last_st.drop_ovf, last_st.flags,
         (last_st.flags & 0x08) ? " UART-FRAMING-ERR" : "", (last_st.flags & 0x02) ? " UART-OVERFLOW" : "",
         (last_st.flags & 0x10) ? "" : " PLL-UNLOCKED", (unsigned)(st_blk & 0xFFFFu), (unsigned)(st_blk >> 16), st_pflags);
    if (fpga_resets) say ("  FPGA player reset seen %u time(s): %s\n", (unsigned)fpga_resets, reset_note);
    say ("  FPGA reset causes so far: main PLL lock lost %u, audio PLL %u, S0 %s%s; gamepad word %08x\n", (unsigned)(pads >> 28),
         (unsigned)((pads >> 12) & 15u), (pads & (1u << 27)) ? "pressed" : "not pressed", (pads & (1u << 11)) ? ", S0 glitched" : "",
         (unsigned)pads);
    l[0] = 0;
    for (uint32_t i = slog_n > SLOG ? slog_n - SLOG : 0; i < slog_n; i++) {
        uint8_t t = slog[i % SLOG].type;
        if (t == M2_T_SREAD || t == M2_T_TEXT) continue;
        int m = snprintf (l + k, sizeof l - (size_t)k, " %s%u", tname (t), (unsigned)slog[i % SLOG].seq);
        if (m < 0 || k + m >= (int)sizeof l - 1) break;
        k += m;
    }
    say ("  sent last:%s\n", l);
}

/* wait, reading what the FPGA sends meanwhile (it sends STATUS frames all the time: a plain delay of 3 s between rounds let them
   overflow the 32 KB receive ring, which then showed "RX LOST" on every line after) */
static void draw (void);
static void wait_ms (uint32_t ms)
{
    uint32_t t0 = now_ms (), td = 0;
    while (now_ms () - t0 < ms) { link_poll (); if (now_ms () - td >= 100) { td = now_ms (); draw (); } }
}

/* the screen settings' flash sector (ui.inc.c, nv_*): 4 KB in the BL616's flash, above this firmware (0x40000, about 130 KB)
   and Sipeed's debugger (below 0x40000). Candidates in order: 0x200000 (2 MB; on the test board it held other data), then the first 4 KB of each 64 KB from 0x1F0000 down to 0xA0000; ui.inc.c takes the one already holding its
   records, else the first that is empty (all 0xFF), and never writes a sector holding anything else. Erasing / writing stops
   interrupts for the time it takes (the SDK's flash calls; XIP code is not run meanwhile). */
static uint32_t nv_base = 0x200000u;
static uint32_t nv_cand (int i)
{
    if (i == 0) return 0x200000u;
    uint32_t a = 0x1F0000u - (uint32_t)(i - 1) * 0x10000u;
    return (i - 1) < 22 && a >= 0xA0000u ? a : 0;
}
static void nv_info (char *o, int n) { snprintf (o, (size_t)n, "flash %u KB, JEDEC %06x", (unsigned)(bflb_flash_get_size () / 1024u), (unsigned)bflb_flash_get_jedec_id ()); }
static int nv_read (uint32_t off, uint8_t *p, uint32_t n) { return bflb_flash_read (nv_base + off, p, n); }
static int nv_erase (void) { return bflb_flash_erase (nv_base, 4096); }
static int nv_write (uint32_t off, const uint8_t *p, uint32_t n) { return bflb_flash_write (nv_base + off, (uint8_t *)p, n); }
#include "ui.inc.c"

static void player_main (void) __attribute__((noreturn, noinline));
int main (void)
{
    for (uint32_t i = 0; i < STACK_BYTES / 4; i++) big_stack[i] = 0x57A6C0DEu;   /* (still on the start-up stack: nothing here
                                                                                     uses the big one yet) */
    __asm__ volatile ("mv sp, %0\n\tjr %1" : : "r" (big_stack + STACK_BYTES / 4), "r" (player_main) : "memory");
    __builtin_unreachable ();
}

static void player_main (void)
{
    board_init ();
    gpio = bflb_device_get_by_name ("gpio");
    bflb_gpio_uart_init (gpio, GPIO_PIN_28, GPIO_UART_FUNC_UART1_TX);
    bflb_gpio_uart_init (gpio, GPIO_PIN_27, GPIO_UART_FUNC_UART1_RX);
    GLB_Set_UART_CLK (ENABLE, HBN_UART_CLK_MUXPLL_160M, 0);      /* 160 MHz: 10 Mbit/s exactly */
    struct bflb_uart_config_s cfg;
    memset (&cfg, 0, sizeof cfg);
    cfg.baudrate = 10000000;
    cfg.data_bits = UART_DATA_BITS_8;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.parity = UART_PARITY_NONE;
    cfg.tx_fifo_threshold = 7;
    cfg.rx_fifo_threshold = 7;
    cfg.bit_order = UART_LSB_FIRST;
    u1 = bflb_device_get_by_name ("uart1");
    bflb_uart_init (u1, &cfg);
    bflb_uart_txint_mask (u1, true);
    bflb_uart_rxint_mask (u1, false);
    bflb_irq_attach (u1->irq_num, uart_isr, NULL);
    bflb_irq_enable (u1->irq_num);
    wvs_set_clock (NULL);
    fileio_setup ();
    wvs_cache_sizes (1024, 8192, 512);   /* references: the .wv's bitstream is not read here, only headers and metadata */
    wvs_reserve ();

    { uint32_t t0 = now_ms (); while (now_ms () - t0 < 1500) link_poll (); }   /* the FPGA loads its bitstream from flash at power-up */
    say ("\nWavPack player: BL616 firmware (secondary boot at 0x40000), CPU %u MHz, UART 10 Mbit/s to the FPGA. Build %s %s.\n",
         (unsigned)(bflb_clk_get_system_clock (BFLB_SYSTEM_CPU_CLK) / 1000000u), __DATE__, __TIME__);
    {   /* wait for the FPGA (a STATUS answers a PING), then a lone RESET: whatever an earlier run left in the FPGA (a stream, references
           still queued, the card held by the reference reader) is cleared before the card is used */
        uint8_t f[16]; uint32_t t0 = now_ms (), tp = 0; int said = 0;
        while (!have_status) {
            if (now_ms () - tp >= 200) { tp = now_ms (); link_send (f, m2_frame_encode (f, M2_T_PING, 0, NULL, 0)); }
            link_poll ();
            if (!said && now_ms () - t0 > 3000) { say ("Waiting for the FPGA (no STATUS yet: is tang_player.fs loaded?)\n"); said = 1; }
        }
        link_send (f, m2_frame_encode (f, M2_T_RESET, 0, NULL, 0));
        uint32_t t1 = now_ms (); while (now_ms () - t1 < 100) link_poll ();
        say ("FPGA ready after %u ms: capabilities %03x, flags %02x%s.\n", (unsigned)(t1 - t0), (unsigned)last_caps, last_st.flags,
             (last_st.flags & 0x10) ? "" : " (PLL not locked?)");
    }
    draw ();
    for (;;) {                                         /* the card */
        FRESULT r = fileio_mount ();
        if (r == FR_OK) break;
        say ("No card (FatFs error %d, card %s). Trying again in 3 s.\n", (int)r, fileio_card_msg ());
        wait_ms (3000);
    }
    browse_open ("");
    say ("card mounted: %d entries in the root folder\n", browse.n);
    view = V_BROWSE;
    uint32_t t_draw = 0, t_sec = now_ms ();
    for (;;) {
        link_poll ();
        pl_step ();
        uint32_t pr = pad_pressed ();
        if (pr) on_buttons (pr);
        if (pr || now_ms () - t_draw >= 100) { t_draw = now_ms (); draw (); }
        if (now_ms () - t_sec >= 1000) {
            t_sec += 1000;
            static int warned;
            if (!stack_ok () && !warned) { say ("STACK OVERFLOW (48 KB)\n"); warned = 1; }
            if (rx_lost) { say ("RX LOST: %u bytes from the FPGA lost\n", (unsigned)rx_lost); rx_lost = 0; }
            static uint32_t resets_seen;
            if (fpga_resets != resets_seen) {   /* the FPGA's player was reset (not by us): say so, with the causes it counted */
                say ("FPGA player reset %u time(s) so far: %s\n", (unsigned)fpga_resets, reset_note); resets_seen = fpga_resets;
            }
        }
    }
}
