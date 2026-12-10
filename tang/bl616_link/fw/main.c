// SPDX-License-Identifier: BSD-3-Clause
/* main.c -- BL616 side of the Tang Console 138K BL616 link test (standalone player investigation, tests 1 and 2).
 * BSD, like common/. Runs as the "secondary" firmware at flash 0x40000, which Sipeed's debugger firmware (at 0x0, unchanged)
 * starts when no PC is attached. Talks to the FPGA over UART1: BL616 GPIO28 (TX) -> FPGA V14, FPGA U15 -> GPIO27 (RX), the
 * same pair the debugger uses for its USB serial port. The FPGA (../link_test_top.v) shows our text on HDMI.
 *
 * At 2 Mbit/s: text lines (shown on the screen); a test at rate code c (0..4 = 2 / 4 / 5 / 8 / 10 Mbit/s) is 0x11, '0' + c,
 * then both switch rates: we send N_FWD pattern bytes (16-bit LFSR, 8 steps per byte, seed 0xACE1 ^ c << 8), the FPGA checks
 * them and 2 ms later sends N_REV pattern bytes back (seed 0x1D2B ^ c), which we check; then back to 2 Mbit/s and our
 * results go to the screen. The rounds repeat every 20 s.
 * The UART runs from the 160 MHz PLL clock (bit times 80 / 40 / 32 / 20 / 16 clocks, all exact). */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "bflb_mtimer.h"
#include "bflb_uart.h"
#include "bflb_gpio.h"
#include "bflb_clock.h"
#include "board.h"
#include "bl616_glb.h"

#define N_FWD 1048576u
#define N_REV 262144u

static struct bflb_device_s *u1;
static uint32_t fifo_depth;
static const uint32_t rates[5] = { 2000000, 4000000, 5000000, 8000000, 10000000 };

static uint16_t lfsr8 (uint16_t s)
{
    for (int k = 0; k < 8; k++) s = (s & 1) ? (uint16_t)((s >> 1) ^ 0xB400) : (uint16_t)(s >> 1);
    return s;
}

static void put (uint8_t c) { bflb_uart_putchar (u1, c); }

static void say (const char *fmt, ...)
{
    char b[160];
    va_list ap;
    va_start (ap, fmt);
    vsnprintf (b, sizeof b, fmt, ap);
    va_end (ap);
    for (const char *p = b; *p; p++) put ((uint8_t)*p);
}

static void drain (void)            /* until the last byte has left the transmitter */
{
    while ((uint32_t)bflb_uart_feature_control (u1, UART_CMD_GET_TX_FIFO_CNT, 0) < fifo_depth) { }
    bflb_mtimer_delay_us (20);      /* the shift register (one byte at 2 Mbit/s is 5 us) */
}

static void set_rate (uint32_t baud) { bflb_uart_feature_control (u1, UART_CMD_SET_BAUD_RATE, baud); }

static void flush_rx (void) { while (bflb_uart_getchar (u1) >= 0) { } }

static void test (int c, int round)
{
    uint32_t mb = rates[c] / 1000000u;
    say ("BL616 %uM: round %d, sending %u bytes\n", (unsigned)mb, round, (unsigned)N_FWD);
    put (0x11); put ((uint8_t)('0' + c));
    drain ();
    set_rate (rates[c]);
    flush_rx ();
    bflb_mtimer_delay_ms (1);

    /* BL616 -> FPGA */
    uint16_t lf = (uint16_t)(0xACE1 ^ (c << 8));
    uint64_t t0 = bflb_mtimer_get_time_us ();
    for (uint32_t n = 0; n < N_FWD; n++) { lf = lfsr8 (lf); put ((uint8_t)lf); }
    drain ();
    uint64_t t1 = bflb_mtimer_get_time_us ();

    /* FPGA -> BL616 */
    uint16_t rl = (uint16_t)(0x1D2B ^ c);
    uint32_t got = 0, bad = 0;
    uint64_t tw = bflb_mtimer_get_time_us (), tf = 0, tl = 0, start = tw;
    while (got < N_REV) {
        int ch = bflb_uart_getchar (u1);
        uint64_t t = bflb_mtimer_get_time_us ();
        if (ch >= 0) {
            rl = lfsr8 (rl);
            if ((uint8_t)ch != (uint8_t)rl) bad++;
            if (got == 0) tf = t;
            tl = t; tw = t; got++;
        } else if ((got == 0 && t - start > 3000000) || (got != 0 && t - tw > 300000)) break;
    }
    bflb_mtimer_delay_ms (10);       /* the FPGA returns to 2 Mbit/s 2 ms after its last byte */
    set_rate (rates[0]);
    flush_rx ();
    bflb_mtimer_delay_ms (1);

    uint32_t us_tx = (uint32_t)(t1 - t0), us_rx = (uint32_t)(tl - tf);
    say ("BL616 %uM tx: %u bytes in %u us = %u kB/s\n", (unsigned)mb, (unsigned)N_FWD, (unsigned)us_tx,
         (unsigned)(us_tx ? (uint64_t)N_FWD * 1000u / us_tx : 0));
    say ("BL616 %uM rx: %u/%u bytes, %u wrong, %u kB/s\n", (unsigned)mb, (unsigned)got, (unsigned)N_REV, (unsigned)bad,
         (unsigned)(us_rx ? (uint64_t)(got - 1) * 1000u / us_rx : 0));
}

int main (void)
{
    board_init ();
    struct bflb_device_s *gpio = bflb_device_get_by_name ("gpio");
    bflb_gpio_uart_init (gpio, GPIO_PIN_28, GPIO_UART_FUNC_UART1_TX);
    bflb_gpio_uart_init (gpio, GPIO_PIN_27, GPIO_UART_FUNC_UART1_RX);
    GLB_Set_UART_CLK (ENABLE, HBN_UART_CLK_MUXPLL_160M, 0);   /* 160 MHz: every test rate is an exact divisor */

    struct bflb_uart_config_s cfg;
    memset (&cfg, 0, sizeof cfg);
    cfg.baudrate = rates[0];
    cfg.data_bits = UART_DATA_BITS_8;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.parity = UART_PARITY_NONE;
    cfg.flow_ctrl = 0;
    cfg.tx_fifo_threshold = 7;
    cfg.rx_fifo_threshold = 7;
    cfg.bit_order = UART_LSB_FIRST;
    u1 = bflb_device_get_by_name ("uart1");
    bflb_uart_init (u1, &cfg);
    fifo_depth = (uint32_t)bflb_uart_feature_control (u1, UART_CMD_GET_TX_FIFO_CNT, 0);   /* empty FIFO: all free */

    bflb_mtimer_delay_ms (1500);     /* the FPGA loads its bitstream from flash at power-up */
    say ("\nBL616: our firmware is running (secondary boot at 0x40000). CPU %u MHz, UART clock %u MHz\n",
         (unsigned)(bflb_clk_get_system_clock (BFLB_SYSTEM_CPU_CLK) / 1000000u),
         (unsigned)(bflb_clk_get_peripheral_clock (BFLB_DEVICE_TYPE_UART, 1) / 1000000u));
    for (int round = 1;; round++) {
        for (int c = 0; c < 5; c++) test (c, round);
        say ("BL616: round %d done; the next in 20 s\n", round);
        bflb_mtimer_delay_ms (20000);
    }
}
