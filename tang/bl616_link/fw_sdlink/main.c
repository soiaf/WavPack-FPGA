// SPDX-License-Identifier: BSD-3-Clause
/* main.c -- BL616 side of the FPGA SD card reader test for the Tang Console 138K (standalone player, test 3b). BSD, like
 * common/. Secondary-boot firmware at flash 0x40000. On this board the microSD card stays on the FPGA's side of its switch
 * (test 3), so the FPGA reads it (../sd_link_top.v, SPI mode) and serves it to us over UART1 at 10 Mbit/s; our text goes to
 * the FPGA's HDMI screen on the same line. Read only: nothing is written to the card.
 *
 *  1. Card init by the FPGA ('I'): status, OCR, card type, time.
 *  2. FatFs mount through the FPGA (diskio.c: 'R', up to 64 sectors per request): file system, cluster size.
 *  3. The root folder: up to 20 entries with sizes.
 *  4. The largest file in the root, through the UART: the first 8 MB (or all of it) with a CRC-32, timed.
 *  5. Its cluster map (FatFs fast seek): fragments; then the FPGA alone ('T' / 't') reads the same first 8 MB from those
 *     sectors and its CRC-32 must equal ours; then the whole file (up to 128 MB), timed: the FPGA's own read speed,
 *     what the player would get reading the card straight into its buffer.
 *  6. 64 seeks + 4 KB reads spread over the file (through the UART).
 * Repeated every 30 s. */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "bflb_mtimer.h"
#include "bflb_uart.h"
#include "bflb_gpio.h"
#include "bflb_clock.h"
#include "board.h"
#include "bl616_glb.h"
#include "ff.h"

static struct bflb_device_s *u1, *gpio;
static FATFS fs;
static FIL fil;
static uint8_t buf[32768 + 16];
static DIR dir;
static FILINFO fno;
static char big_name[FF_MAX_LFN + 2];
static uint32_t crc_tab[256];
static DWORD clmt[256];
static uint32_t link_errors;

#define VERIFY_BYTES (8u * 1024u * 1024u)
#define SPEED_BYTES  (128u * 1024u * 1024u)

static void put (uint8_t c) { bflb_uart_putchar (u1, c); }

static void say (const char *fmt, ...)
{
    char b[200];
    va_list ap;
    va_start (ap, fmt);
    vsnprintf (b, sizeof b, fmt, ap);
    va_end (ap);
    for (const char *p = b; *p; p++) put ((uint8_t)*p);
}

static void crc_init (void)
{
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        crc_tab[i] = c;
    }
}
static uint32_t crc_upd (uint32_t c, const uint8_t *p, uint32_t n) { while (n--) c = crc_tab[(c ^ *p++) & 0xFF] ^ (c >> 8); return c; }

static void kb_s (uint64_t bytes, uint64_t us, char *out, int n)
{
    uint64_t r = us ? bytes * 1000000u / us : 0;
    snprintf (out, n, "%u kB/s", (unsigned)(r / 1000u));
}

/* ---------------- the link to the FPGA ---------------- */
static void flush_rx (void) { while (bflb_uart_getchar (u1) >= 0) { } }

static void send_cmd (uint8_t op, uint32_t lba, uint32_t n)
{
    uint8_t c[10] = { 0x13, op, (uint8_t)lba, (uint8_t)(lba >> 8), (uint8_t)(lba >> 16), (uint8_t)(lba >> 24),
                      (uint8_t)n, (uint8_t)(n >> 8), (uint8_t)(n >> 16), (uint8_t)(n >> 24) };
    flush_rx ();
    for (int i = 0; i < 10; i++) put (c[i]);
}

/* n bytes, each within `gap_us` of the one before (the first within `first_us`): 0 ok, -1 timeout */
static int get_bytes (uint8_t *p, uint32_t n, uint32_t first_us, uint32_t gap_us)
{
    uint64_t t = bflb_mtimer_get_time_us ();
    uint32_t lim = first_us;
    for (uint32_t i = 0; i < n;) {
        int ch = bflb_uart_getchar (u1);
        if (ch >= 0) { p[i++] = (uint8_t)ch; t = bflb_mtimer_get_time_us (); lim = gap_us; }
        else if (bflb_mtimer_get_time_us () - t > lim) return -1;
    }
    return 0;
}
static uint32_t le32 (const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

static int card_status, card_hc, init_tries;
static uint32_t card_ocr, init_ms;

/* The card's initialisation can time out just after power-up (board, ACMD41 timeout in round 1, fine in
 * round 2), so up to 4 attempts. */
int link_sd_init (void)
{
    uint8_t a[9];
    uint64_t t0 = bflb_mtimer_get_time_us ();
    for (init_tries = 1; init_tries <= 4; init_tries++) {
        send_cmd ('I', 0, 0);
        if (get_bytes (a, 9, 5000000, 100000) != 0 || a[0] != 0xA5 || a[1] != 'I') card_status = -1;
        else { card_status = a[2]; card_ocr = le32 (a + 3); card_hc = a[7]; }
        if (card_status == 0) break;
        bflb_mtimer_delay_ms (200);
    }
    if (init_tries > 4) init_tries = 4;
    init_ms = (uint32_t)((bflb_mtimer_get_time_us () - t0) / 1000u);
    return card_status ? -1 : 0;
}

int link_sd_read (uint8_t *dst, uint32_t lba, unsigned n)
{
    uint8_t h[2], t[5];
    for (int attempt = 0; attempt < 3; attempt++) {
        send_cmd ('R', lba, n);
        if (get_bytes (h, 2, 1000000, 100000) != 0 || h[0] != 0xA5 || h[1] != 'R') { link_errors++; bflb_mtimer_delay_ms (50); continue; }
        if (get_bytes (dst, 512u * n, 1000000, 100000) != 0 || get_bytes (t, 5, 1000000, 100000) != 0) { link_errors++; bflb_mtimer_delay_ms (50); continue; }
        if (t[0] != 0) { say ("FPGA SD: read of %u sectors at %u: card status %u\n", n, (unsigned)lba, t[0]); return -1; }
        if ((crc_upd (0xFFFFFFFFu, dst, 512u * n) ^ 0xFFFFFFFFu) != le32 (t + 1)) { link_errors++; continue; }
        return 0;
    }
    return -1;
}

/* the FPGA reads sectors on its own: 'T' (new CRC) or 't' (CRC continued) */
static int fpga_scan (uint8_t op, uint32_t lba, uint32_t n, uint32_t *crc, uint32_t *clocks)
{
    uint8_t a[15];
    send_cmd (op, lba, n);
    if (get_bytes (a, 15, 60000000, 100000) != 0 || a[0] != 0xA5 || a[1] != 'T') return -1;
    *crc = le32 (a + 3); *clocks = le32 (a + 7);
    return a[2] ? -(int)a[2] - 1 : 0;
}

/* the file's first `limit` bytes (whole sectors) read by the FPGA alone, along its cluster map: 0 ok */
static int fpga_file (uint64_t limit, uint32_t *crc, uint64_t *clocks, uint64_t *bytes)
{
    uint64_t want = limit / 512u, done = 0;
    int first = 1;
    *clocks = 0; *bytes = 0;
    for (DWORD *e = clmt + 1; *e && done < want; e += 2) {
        uint64_t lba = (uint64_t)fs.database + (uint64_t)fs.csize * (e[1] - 2u);
        uint64_t n = (uint64_t)e[0] * fs.csize;
        if (n > want - done) n = want - done;
        while (n) {
            uint32_t k = n > 65536u ? 65536u : (uint32_t)n, c, cl;
            int r = fpga_scan (first ? 'T' : 't', (uint32_t)lba, k, &c, &cl);
            if (r) { say ("FPGA SD: scan of %u sectors at %u failed (%d)\n", (unsigned)k, (unsigned)lba, r); return -1; }
            first = 0; *crc = c; *clocks += cl; *bytes += 512u * (uint64_t)k;
            lba += k; n -= k; done += k;
        }
    }
    return 0;
}

static const char *fs_name (BYTE t)
{
    switch (t) { case FS_FAT12: return "FAT12"; case FS_FAT16: return "FAT16"; case FS_FAT32: return "FAT32";
                 case FS_EXFAT: return "exFAT"; default: return "?"; }
}

static void run (int round)
{
    char rate[32];
    link_errors = 0;
    FRESULT r = f_mount (&fs, "", 1);
    if (round == 1 || r != FR_OK)
        say ("FPGA SD: card init status %d (%s), OCR %08X, %s, %u ms, attempt %d\n", card_status,
             card_status == 0 ? "ok" : "failed", (unsigned)card_ocr, card_hc ? "SDHC / SDXC" : "SDSC", (unsigned)init_ms,
             init_tries);
    if (r != FR_OK) { say ("FPGA SD: mount failed (FatFs error %d)\n", (int)r); return; }
    if (round == 1) say ("FPGA SD: %s, clusters of %u KB, data from sector %u\n", fs_name (fs.fs_type),
                         (unsigned)(fs.csize * 512u / 1024u), (unsigned)fs.database);

    FSIZE_t big = 0;
    int n = 0;
    big_name[0] = 0;
    if (f_opendir (&dir, "/") != FR_OK) { say ("FPGA SD: cannot open the root folder\n"); return; }
    if (round == 1) say ("FPGA SD: root folder:\n");
    for (;;) {
        if (f_readdir (&dir, &fno) != FR_OK || fno.fname[0] == 0) break;
        n++;
        if (round == 1 && n <= 20) {
            if (fno.fattrib & AM_DIR) say ("  %.60s/\n", fno.fname);
            else say ("  %.60s  %u bytes\n", fno.fname, (unsigned)fno.fsize);
        }
        if (!(fno.fattrib & AM_DIR) && fno.fsize > big) { big = fno.fsize; strncpy (big_name, fno.fname, sizeof big_name - 1); }
    }
    f_closedir (&dir);
    if (round == 1 && n > 20) say ("  ... %d entries in all\n", n);
    if (big == 0) { say ("FPGA SD: no file in the root folder to read\n"); return; }

    /* 4. through the UART: the first 8 MB with a CRC */
    uint64_t vlen = big < VERIFY_BYTES ? (uint64_t)big : VERIFY_BYTES;
    vlen &= ~(uint64_t)511u;
    say ("FPGA SD: round %d: %.50s (%u bytes)\n", round, big_name, (unsigned)big);
    if (f_open (&fil, big_name, FA_READ) != FR_OK) { say ("FPGA SD: cannot open it\n"); return; }
    uint32_t crc = 0xFFFFFFFFu;
    uint64_t total = 0, t0 = bflb_mtimer_get_time_us ();
    while (total < vlen) {
        UINT got, want = (UINT)((vlen - total) > 32768u ? 32768u : (vlen - total));
        r = f_read (&fil, buf, want, &got);
        if (r != FR_OK || got == 0) { say ("FPGA SD: read error %d at %u\n", (int)r, (unsigned)total); break; }
        crc = crc_upd (crc, buf, got);
        total += got;
    }
    uint64_t us = bflb_mtimer_get_time_us () - t0;
    crc ^= 0xFFFFFFFFu;
    kb_s (total, us, rate, sizeof rate);
    say ("FPGA SD: via the UART: %u bytes in %u ms = %s, CRC-32 %08X, link retries %u\n", (unsigned)total,
         (unsigned)(us / 1000u), rate, (unsigned)crc, (unsigned)link_errors);

    /* 5. the cluster map, then the FPGA alone */
    clmt[0] = sizeof clmt / sizeof clmt[0];
    fil.cltbl = clmt;
    r = f_lseek (&fil, CREATE_LINKMAP);
    if (r != FR_OK) say ("FPGA SD: no cluster map (FatFs error %d: over %u fragments?)\n", (int)r, (unsigned)(clmt[0] / 2u - 1u));
    else {
        int frags = 0;
        for (DWORD *e = clmt + 1; *e; e += 2) frags++;
        uint32_t fcrc; uint64_t clocks, bytes;
        if (fpga_file (vlen, &fcrc, &clocks, &bytes) == 0)
            say ("FPGA SD: %d fragment%s; the FPGA's own read of the same %u bytes: CRC-32 %08X: %s\n", frags,
                 frags == 1 ? "" : "s", (unsigned)bytes, (unsigned)fcrc, fcrc == crc ? "matches" : "DIFFERENT");
        uint64_t slen = big < SPEED_BYTES ? (uint64_t)big : SPEED_BYTES;
        if (fpga_file (slen, &fcrc, &clocks, &bytes) == 0) {
            kb_s (bytes, clocks / 120u, rate, sizeof rate);
            say ("FPGA SD: the FPGA alone, %s: %u bytes in %u ms = %s\n", slen == (uint64_t)big ? "whole file" : "first 128 MB",
                 (unsigned)bytes, (unsigned)(clocks / 120000u), rate);
        }
    }
    fil.cltbl = 0;

    /* 6. 64 short reads spread over the file */
    t0 = bflb_mtimer_get_time_us ();
    uint32_t ok = 0;
    for (int i = 0; i < 64; i++) {
        UINT got;
        FSIZE_t at = (FSIZE_t)((uint64_t)big * (uint64_t)((i * 37) % 64) / 64u);
        if (f_lseek (&fil, at) == FR_OK && f_read (&fil, buf, 4096, &got) == FR_OK && got > 0) ok++;
    }
    us = bflb_mtimer_get_time_us () - t0;
    f_close (&fil);
    say ("FPGA SD: 64 seeks + 4 KB reads via the UART: %u ok, %u us each on average\n", (unsigned)ok, (unsigned)(us / 64u));
    f_unmount ("");
}

int main (void)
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
    crc_init ();

    bflb_mtimer_delay_ms (1500);     /* the FPGA loads its bitstream from flash at power-up */
    say ("\nBL616: SD card through the FPGA (secondary boot at 0x40000), CPU %u MHz, UART 10 Mbit/s. Read only.\n",
         (unsigned)(bflb_clk_get_system_clock (BFLB_SYSTEM_CPU_CLK) / 1000000u));
    for (int round = 1;; round++) {
        run (round);
        say ("BL616: round %d done; the next in 30 s\n", round);
        bflb_mtimer_delay_ms (30000);
    }
}
