// SPDX-License-Identifier: BSD-3-Clause
/* main.c -- BL616 SD card test for the Tang Console 138K (standalone player investigation, test 3). BSD, like common/.
 * Secondary-boot firmware at flash 0x40000, as the link test (../fw). Text goes to the FPGA's HDMI screen over UART1 at
 * 2 Mbit/s (the link test's bitstream, unchanged). Read only: nothing is written to the card.
 *
 *  1. TF_SDIO_SEL (BL616 GPIO16) high: the card's switch to the BL616 (as TangCore); SD host on GPIO10-15 (4-bit).
 *  2. Card init and FatFs mount (FAT12/16/32 and exFAT): card size, bus clock, bus width, file system.
 *  3. The root folder: up to 20 entries with sizes.
 *  4. The largest file in the root: read to the end twice in 32 KB pieces, timed; the first pass with a CRC-32 (the zlib /
 *     Python binascii.crc32 value) to compare on the PC; then reads of 4 KB pieces at 64 places spread over it (seek + read,
 *     as a player skipping around). Repeated every 30 s. */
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
#include "sdh_sd.h"

extern struct sd_card_s sd_card;
extern int sd_init_result;

extern void bflb_uart_set_console (struct bflb_device_s *dev);   /* the SDK (board.c declares it the same way) */
static struct bflb_device_s *u1;
/* the SD host's DMA does no cache maintenance: FatFs's objects and our buffer in non-cached RAM */
static ATTR_NOCACHE_NOINIT_RAM_SECTION __attribute__((aligned(32))) FATFS fs;
static ATTR_NOCACHE_NOINIT_RAM_SECTION __attribute__((aligned(32))) FIL fil;
static ATTR_NOCACHE_NOINIT_RAM_SECTION __attribute__((aligned(32))) uint8_t buf[32768];
static DIR dir;
static FILINFO fno;
static char big_name[FF_MAX_LFN + 2];
static uint32_t crc_tab[256];

static void say (const char *fmt, ...)
{
    char b[200];
    va_list ap;
    va_start (ap, fmt);
    vsnprintf (b, sizeof b, fmt, ap);
    va_end (ap);
    for (const char *p = b; *p; p++) bflb_uart_putchar (u1, (uint8_t)*p);
}

static void crc_init (void)
{
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        crc_tab[i] = c;
    }
}

static const char *fs_name (BYTE t)
{
    switch (t) { case FS_FAT12: return "FAT12"; case FS_FAT16: return "FAT16"; case FS_FAT32: return "FAT32";
                 case FS_EXFAT: return "exFAT"; default: return "?"; }
}

static void kb_s (uint64_t bytes, uint64_t us, char *out, int n)    /* "1234.5 kB/s" */
{
    uint64_t r = us ? bytes * 10000u / us : 0;     /* tenths of kB/s */
    snprintf (out, n, "%u.%u kB/s", (unsigned)(r / 10), (unsigned)(r % 10));
}

static struct bflb_device_s *gpio;
static int sel = 1;                  /* TF_SDIO_SEL level that worked (1 as TangCore; 0 is tried when 1 fails) */

static void run (int round)
{
    FRESULT r = FR_NOT_READY;
    for (int t = 0; t < 2; t++) {
        int s = t ? !sel : sel;
        if (s) bflb_gpio_set (gpio, GPIO_PIN_16); else bflb_gpio_reset (gpio, GPIO_PIN_16);
        bflb_mtimer_delay_ms (10);
        r = f_mount (&fs, "", 1);
        if (r == FR_OK) {
            if (s != sel || round == 1) say ("BL616 SD: mounted with TF_SDIO_SEL = %d\n", s);
            sel = s;
            break;
        }
        say ("BL616 SD: TF_SDIO_SEL = %d: mount failed (FatFs error %d; card init %d, ocr %08X, flags %X, rca %X, "
             "spec %u, bus %u kHz, %u blocks)\n", s, (int)r, sd_init_result, (unsigned)sd_card.ocr,
             (unsigned)sd_card.card_flag, (unsigned)sd_card.sd_rca, (unsigned)sd_card.card_spec_version,
             (unsigned)(sd_card.bus_clock_hz / 1000u), (unsigned)sd_card.block_count);
    }
    if (r != FR_OK) return;
    if (round == 1) {
        uint64_t mb = (uint64_t)sd_card.block_count * sd_card.block_size / 1000000u;
        say ("BL616 SD: card %u MB, %s, bus %u.%u MHz, %s; file system %s, cluster %u KB\n", (unsigned)mb,
             (sd_card.card_flag & SDH_SD_FLAG_SDXC) ? "SDXC" : (sd_card.card_flag & SDH_SD_FLAG_SDHC) ? "SDHC" : "SDSC",
             (unsigned)(sd_card.bus_clock_hz / 1000000u), (unsigned)(sd_card.bus_clock_hz / 100000u % 10),
             (sd_card.card_flag & SDH_SD_FLAG_SUP_4BIT) ? "4-bit capable" : "1-bit", fs_name (fs.fs_type),
             (unsigned)(fs.csize * 512u / 1024u));
    }
    /* the root folder */
    FSIZE_t big = 0;
    int n = 0;
    big_name[0] = 0;
    if (f_opendir (&dir, "/") != FR_OK) { say ("BL616 SD: cannot open the root folder\n"); return; }
    if (round == 1) say ("BL616 SD: root folder:\n");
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
    if (big == 0) { say ("BL616 SD: no file in the root folder to read\n"); return; }

    /* the largest file, twice */
    say ("BL616 SD: round %d: reading %.50s (%u bytes)\n", round, big_name, (unsigned)big);
    for (int pass = 0; pass < 2; pass++) {
        if (f_open (&fil, big_name, FA_READ) != FR_OK) { say ("BL616 SD: cannot open it\n"); return; }
        uint32_t crc = 0xFFFFFFFFu;
        uint64_t total = 0, t0 = bflb_mtimer_get_time_us ();
        UINT got;
        for (;;) {
            r = f_read (&fil, buf, sizeof buf, &got);
            if (r != FR_OK) { say ("BL616 SD: read error %d at %u\n", (int)r, (unsigned)total); break; }
            if (got == 0) break;
            if (pass == 0) for (UINT i = 0; i < got; i++) crc = crc_tab[(crc ^ buf[i]) & 0xFF] ^ (crc >> 8);
            total += got;
        }
        uint64_t us = bflb_mtimer_get_time_us () - t0;
        f_close (&fil);
        char rate[32];
        kb_s (total, us, rate, sizeof rate);
        if (pass == 0) say ("BL616 SD: pass 1 (with CRC): %u bytes in %u ms = %s, CRC-32 %08X\n", (unsigned)total,
                            (unsigned)(us / 1000), rate, (unsigned)(crc ^ 0xFFFFFFFFu));
        else say ("BL616 SD: pass 2 (read only): %u bytes in %u ms = %s\n", (unsigned)total, (unsigned)(us / 1000), rate);
    }
    /* 64 short reads spread over the file */
    if (f_open (&fil, big_name, FA_READ) == FR_OK) {
        uint64_t t0 = bflb_mtimer_get_time_us ();
        uint32_t ok = 0;
        for (int i = 0; i < 64; i++) {
            UINT got;
            FSIZE_t at = (FSIZE_t)((uint64_t)big * (uint64_t)((i * 37) % 64) / 64u);
            if (f_lseek (&fil, at) == FR_OK && f_read (&fil, buf, 4096, &got) == FR_OK && got > 0) ok++;
        }
        uint64_t us = bflb_mtimer_get_time_us () - t0;
        f_close (&fil);
        say ("BL616 SD: 64 seeks + 4 KB reads: %u ok, %u us each on average\n", (unsigned)ok, (unsigned)(us / 64));
    }
    f_unmount ("");
}

/* ---------------- wiring check, without the SD host ----------------
 * BL616 pins (Console schematic): GPIO10 D1, GPIO11 D0, GPIO12 CLK, GPIO13 CMD, GPIO14 D3, GPIO15 D2, GPIO16 TF_SDIO_SEL,
 * GPIO17 card detect. The card side has 10 kOhm pull-ups on D0-D3 and CMD: with the BL616's weak pull-downs on, a line
 * reads 1 if the switch connects it to the card, 0 if not. Then SD SPI mode by bit-banging (CS = D3, SCK = CLK,
 * MOSI = CMD, MISO = D0): CMD0 should answer 01, CMD8 01 000001AA. */
static const uint8_t sd_pins[6] = { GPIO_PIN_11, GPIO_PIN_10, GPIO_PIN_15, GPIO_PIN_14, GPIO_PIN_13, GPIO_PIN_12 };
static const char *sd_names[6] = { "D0", "D1", "D2", "D3", "CMD", "CLK" };
static char wiring[4][120];       /* the wiring check's lines, repeated at the end of each round */

static void bb_clk (void) { bflb_mtimer_delay_us (5); bflb_gpio_set (gpio, GPIO_PIN_12); bflb_mtimer_delay_us (5); bflb_gpio_reset (gpio, GPIO_PIN_12); }
static uint8_t bb_byte (uint8_t out)
{
    uint8_t in = 0;
    for (int i = 7; i >= 0; i--) {
        if (out & (1 << i)) bflb_gpio_set (gpio, GPIO_PIN_13); else bflb_gpio_reset (gpio, GPIO_PIN_13);
        bflb_mtimer_delay_us (5);
        bflb_gpio_set (gpio, GPIO_PIN_12);
        in = (uint8_t)((in << 1) | (bflb_gpio_read (gpio, GPIO_PIN_11) ? 1 : 0));
        bflb_mtimer_delay_us (5);
        bflb_gpio_reset (gpio, GPIO_PIN_12);
    }
    return in;
}
static int bb_cmd (uint8_t idx, uint32_t arg, uint8_t crc, uint8_t *resp, int n)
{
    bb_byte (0xFF);
    bb_byte ((uint8_t)(0x40 | idx));
    bb_byte ((uint8_t)(arg >> 24)); bb_byte ((uint8_t)(arg >> 16)); bb_byte ((uint8_t)(arg >> 8)); bb_byte ((uint8_t)arg);
    bb_byte (crc);
    int k;
    uint8_t r = 0xFF;
    for (k = 0; k < 16 && (r = bb_byte (0xFF)) == 0xFF; k++) { }
    resp[0] = r;
    for (int i = 1; i < n; i++) resp[i] = bb_byte (0xFF);
    return (r == 0xFF) ? -1 : 0;
}

/* ---------------- the switch seen from the FPGA (with the link test bitstream's sd_probe.v) ----------------
 * The BL616 lines float (inputs, no pulls); TF_SDIO_SEL is set each way and held for 4 s, and the pin is read back (input
 * enabled with the output). 0x12 asks the FPGA for an SPI probe from its side; the screen's top two lines show the levels
 * the FPGA sees and the probe's answers. With the switch on the FPGA's side, D0-D3 / CMD read 1 there and CMD0 answers 01. */
static char swline[2][120];
static int probes;

static void switch_test (void)
{
    for (int i = 0; i < 6; i++) bflb_gpio_init (gpio, sd_pins[i], GPIO_INPUT | GPIO_FLOAT | GPIO_SMT_EN);
    bflb_gpio_init (gpio, GPIO_PIN_17, GPIO_INPUT | GPIO_FLOAT | GPIO_SMT_EN);
    for (int s = 0; s < 2; s++) {
        if (s) bflb_gpio_set (gpio, GPIO_PIN_16); else bflb_gpio_reset (gpio, GPIO_PIN_16);
        bflb_mtimer_delay_ms (50);
        int rb = bflb_gpio_read (gpio, GPIO_PIN_16) ? 1 : 0;
        probes++;
        snprintf (swline[s], sizeof swline[0], "BL616 SD switch: TF_SDIO_SEL (GPIO16) set to %d, reads back %d; FPGA probe %02X\n",
                  s, rb, (unsigned)(probes & 0xFF));
        say ("%s", swline[s]);
        say ("  (for 6 s: the top lines show what the FPGA sees)\n");
        bflb_mtimer_delay_ms (5);
        bflb_uart_putchar (u1, 0x12);
        bflb_mtimer_delay_ms (6000);
    }
}

static void wiring_check (void)
{
    for (int s = 1; s >= 0; s--) {
        if (s) bflb_gpio_set (gpio, GPIO_PIN_16); else bflb_gpio_reset (gpio, GPIO_PIN_16);
        for (int i = 0; i < 6; i++) bflb_gpio_init (gpio, sd_pins[i], GPIO_INPUT | GPIO_PULLDOWN | GPIO_SMT_EN);
        bflb_gpio_init (gpio, GPIO_PIN_17, GPIO_INPUT | GPIO_FLOAT | GPIO_SMT_EN);
        bflb_mtimer_delay_ms (20);
        char line[120];
        int n = snprintf (line, sizeof line, "BL616 SD wiring: TF_SDIO_SEL = %d: lines with pull-downs:", s);
        for (int i = 0; i < 6; i++) n += snprintf (line + n, sizeof line - n, " %s=%d", sd_names[i], bflb_gpio_read (gpio, sd_pins[i]) ? 1 : 0);
        snprintf (line + n, sizeof line - n, ", detect GPIO17=%d\n", bflb_gpio_read (gpio, GPIO_PIN_17) ? 1 : 0);
        say ("%s", line);
        strcpy (wiring[1 - s], line);
    }
    for (int s = 1; s >= 0; s--) {
        if (s) bflb_gpio_set (gpio, GPIO_PIN_16); else bflb_gpio_reset (gpio, GPIO_PIN_16);
        bflb_gpio_init (gpio, GPIO_PIN_12, GPIO_OUTPUT | GPIO_FLOAT | GPIO_DRV_1);
        bflb_gpio_init (gpio, GPIO_PIN_13, GPIO_OUTPUT | GPIO_FLOAT | GPIO_DRV_1);
        bflb_gpio_init (gpio, GPIO_PIN_14, GPIO_OUTPUT | GPIO_FLOAT | GPIO_DRV_1);
        bflb_gpio_init (gpio, GPIO_PIN_11, GPIO_INPUT | GPIO_PULLUP | GPIO_SMT_EN);
        bflb_gpio_reset (gpio, GPIO_PIN_12);
        bflb_gpio_set (gpio, GPIO_PIN_13);
        bflb_gpio_set (gpio, GPIO_PIN_14);                 /* CS high: 80+ clocks to wake the card */
        bflb_mtimer_delay_ms (5);
        for (int i = 0; i < 100; i++) bb_clk ();
        bflb_gpio_reset (gpio, GPIO_PIN_14);               /* CS low: CMD0 puts it in SPI mode */
        uint8_t r[8] = { 0 };
        int e0 = bb_cmd (0, 0, 0x95, r, 1);
        uint8_t r0 = r[0];
        int e8 = bb_cmd (8, 0x1AA, 0x87, r, 5);
        bflb_gpio_set (gpio, GPIO_PIN_14);
        bb_byte (0xFF);
        snprintf (wiring[3 - s], sizeof wiring[0], "BL616 SD wiring: TF_SDIO_SEL = %d: SPI CMD0 -> %02X%s, CMD8 -> %02X %02X%02X%02X%02X%s\n",
                  s, r0, e0 ? " (no answer)" : "", r[0], r[1], r[2], r[3], r[4], e8 ? " (no answer)" : "");
        say ("%s", wiring[3 - s]);
    }
    bflb_gpio_set (gpio, GPIO_PIN_16);
    board_sdh_gpio_init ();             /* back to the SD host */
    bflb_mtimer_delay_ms (10);
}

int main (void)
{
    board_init ();
    gpio = bflb_device_get_by_name ("gpio");
    bflb_gpio_uart_init (gpio, GPIO_PIN_28, GPIO_UART_FUNC_UART1_TX);
    bflb_gpio_uart_init (gpio, GPIO_PIN_27, GPIO_UART_FUNC_UART1_RX);
    GLB_Set_UART_CLK (ENABLE, HBN_UART_CLK_MUXPLL_160M, 0);
    struct bflb_uart_config_s cfg;
    memset (&cfg, 0, sizeof cfg);
    cfg.baudrate = 2000000;
    cfg.data_bits = UART_DATA_BITS_8;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.parity = UART_PARITY_NONE;
    cfg.tx_fifo_threshold = 7;
    cfg.rx_fifo_threshold = 7;
    cfg.bit_order = UART_LSB_FIRST;
    u1 = bflb_device_get_by_name ("uart1");
    bflb_uart_init (u1, &cfg);
    bflb_uart_set_console (u1);      /* the SDK's log (its SD driver's messages) to the screen too */

    /* the card's switch to the BL616, then the SD host pins */
    bflb_gpio_init (gpio, GPIO_PIN_16, GPIO_OUTPUT | GPIO_INPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_3);   /* read back too */
    bflb_gpio_set (gpio, GPIO_PIN_16);
    board_sdh_gpio_init ();
    crc_init ();

    bflb_mtimer_delay_ms (1500);     /* the FPGA loads its bitstream from flash at power-up */
    say ("\nBL616 SD test (secondary boot at 0x40000), CPU %u MHz. Read only.\n",
         (unsigned)(bflb_clk_get_system_clock (BFLB_SYSTEM_CPU_CLK) / 1000000u));
    for (int round = 1;; round++) {
        switch_test ();
        wiring_check ();
        run (round);
        say ("BL616 SD: round %d done. The switch and wiring checks again:\n", round);
        for (int i = 0; i < 2; i++) say ("%s", swline[i]);
        for (int i = 0; i < 4; i++) say ("%s", wiring[i]);
        say ("BL616 SD: the next round in 30 s\n");
        bflb_mtimer_delay_ms (30000);
    }
}
