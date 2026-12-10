// SPDX-License-Identifier: BSD-3-Clause
/* uart_soak.c -- PC side of the PC-link soak test (edge_a7/uart_soak_top.v echoes every byte).
 *
 * Sends a pseudo-random byte stream at full speed with at most WINDOW bytes in flight, reads the echo and checks it byte for
 * byte. A lost or extra byte is found by re-aligning on the next 32 bytes (counted as a slip), anything else as a corrupted
 * byte. Prints the throughput and error counts once a second and a verdict at the end.
 *
 * Build (from the repository root):
 *   Windows (Developer Command Prompt):  cl /O2 /D_CRT_SECURE_NO_WARNINGS edge_a7\uart_soak.c /Fe:uart_soak.exe
 *   Linux:                               cc -O2 -o uart_soak edge_a7/uart_soak.c
 * Run:  uart_soak COM5 12000000 [seconds=60] [window=16384]
 *   The rate must match the one selected on the board (LEDs 0..3 = 12 / 8 / 6 / 3 Mbaud; right button = next).
 *   Tip (Windows): Device Manager -> the board's COM port -> Port Settings -> Advanced -> Latency Timer = 1 ms.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include "../host/m2_serial.h"


#define BLK 4096
static uint8_t gen_blk[BLK];
static uint64_t gen_blk_no = (uint64_t)-1;
static void gen_block(uint64_t no) {
    uint32_t x = 0x9E3779B9u ^ (uint32_t)(no * 0x85EBCA6Bu) ^ (uint32_t)(no >> 32);
    int i;
    if (!x) x = 1;
    for (i = 0; i < BLK; i++) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; gen_blk[i] = (uint8_t)(x >> 11); }
    gen_blk_no = no;
}
static uint8_t prbs_at(uint64_t i) { if (i / BLK != gen_blk_no) gen_block(i / BLK); return gen_blk[i % BLK]; }

int main(int argc, char **argv) {
    const char *port;
    unsigned baud;
    double secs = 60;
    int window = 16384;
    m2_port *p;
    static uint8_t tx[BLK], rx[65536];
    static uint8_t hist[64];                    /* bytes after a mismatch (for re-alignment) */
    uint64_t sent = 0, expect = 0, got = 0, bad = 0, slips = 0, lost = 0, extra = 0, last_got = 0, last_sent = 0;
    unsigned comm = 0;
    int64_t t0, tlast, now;
    int nh = 0;

    if (argc < 3) { fprintf(stderr, "usage: uart_soak PORT BAUD [seconds=60] [window=16384]\n"); return 2; }
    port = argv[1]; baud = (unsigned)strtoul(argv[2], NULL, 10);
    if (argc > 3) secs = atof(argv[3]);
    if (argc > 4) window = atoi(argv[4]);
    if (window > 30000) { fprintf(stderr, "window must stay below the board's 32 KB echo FIFO\n"); return 2; }
    p = m2p_open(port, baud);
    if (!p) return 1;
    m2_sleep_us(200000);
    { uint8_t junk[4096]; while (m2p_read(p, junk, sizeof junk) > 0) ; }       /* drop anything left over */
    m2p_comm_errors(p);
    printf("uart_soak: %s at %u baud, %.0f s, window %d bytes (line maximum %.1f kB/s each way)\n", port, baud, secs, window, baud / 10.0 / 1000.0);
    t0 = tlast = m2_now_us();
    for (;;) {
        int n, k;
        now = m2_now_us();
        if ((now - t0) / 1e6 < secs) {
            while (sent - got < (uint64_t)window - BLK / 4) {
                int len = BLK / 4;
                for (k = 0; k < len; k++) tx[k] = prbs_at(sent + k);
                if (m2p_write(p, tx, len) < 0) { printf("serial write error\n"); return 1; }
                sent += len;
            }
        } else if (got >= sent || (now - t0) / 1e6 > secs + 2.0) break;
        n = m2p_read(p, rx, sizeof rx);
        if (n < 0) { printf("serial read error\n"); return 1; }
        for (k = 0; k < n; k++) {
            uint8_t b = rx[k];
            got++;
            if (nh == 0 && b == prbs_at(expect)) { expect++; continue; }
            /* mismatch: collect 33 bytes starting with this one, then decide what happened */
            hist[nh++] = b;
            if (nh == 33) {
                int d, j, ok;
                for (ok = 1, j = 1; j < 33 && ok; j++) ok = hist[j] == prbs_at(expect + j);
                if (ok) { bad++; expect += 33; nh = 0; continue; }                     /* one corrupted byte */
                for (d = 1; d <= 64; d++) {                                            /* d bytes lost */
                    for (ok = 1, j = 0; j < 33 && ok; j++) ok = hist[j] == prbs_at(expect + d + j);
                    if (ok) break;
                }
                if (ok) { slips++; lost += d; expect += d + 33; nh = 0; continue; }
                for (d = 1; d <= 8; d++) {                                             /* d extra bytes */
                    for (ok = 1, j = d; j < 33 && ok; j++) ok = hist[j] == prbs_at(expect + j - d);
                    if (ok) break;
                }
                if (ok) { slips++; extra += d; expect += 33 - d; nh = 0; continue; }
                bad++; expect++; memmove(hist, hist + 1, 32); nh = 32;                 /* unexplained: count one bad byte, slide on */
            }
        }
        if (n == 0) m2_sleep_us(200);
        comm |= m2p_comm_errors(p);
        if (now - tlast >= 1000000) {
            printf("  %5.1f s  out %7.1f kB/s  in %7.1f kB/s  total %llu bytes  corrupted %llu  slips %llu (lost %llu, extra %llu)  driver errors %02X\n",
                   (now - t0) / 1e6, (sent - last_sent) / ((now - tlast) / 1e6) / 1000.0, (got - last_got) / ((now - tlast) / 1e6) / 1000.0, (unsigned long long)got,
                   (unsigned long long)bad, (unsigned long long)slips, (unsigned long long)lost, (unsigned long long)extra, comm);
            last_got = got; last_sent = sent; tlast = now;
        }
    }
    now = m2_now_us();
    {
        double el = (now - t0) / 1e6;
        int pass = bad == 0 && slips == 0 && got == sent && comm == 0 && nh == 0;
        printf("%s: %llu bytes sent, %llu echoed back in %.1f s (%.1f kB/s each way, %.0f %% of the line), corrupted %llu, slips %llu (lost %llu, extra %llu), "
               "missing at the end %lld, driver errors %02X\n",
               pass ? "SOAK PASS" : "SOAK FAIL", (unsigned long long)sent, (unsigned long long)got, el, got / el / 1000.0, 100.0 * got / el / (baud / 10.0),
               (unsigned long long)bad, (unsigned long long)slips, (unsigned long long)lost, (unsigned long long)extra, (long long)(sent - got), comm);
        if (comm) printf("  driver error bits: 1 = PC receive queue overrun, 2 = adapter FIFO overrun, 8 = framing error\n");
        m2p_close(p);
        return pass ? 0 : 1;
    }
}
