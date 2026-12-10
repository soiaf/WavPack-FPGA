// SPDX-License-Identifier: BSD-3-Clause
/* us2_soak.c -- PC side of the ULX3S US2 link test (ulx3s/us2_test/us2_test_top.v; commands in us2_soak_app.v).
 *
 * Measures the USB full-speed link the FPGA runs on US2, each way, and checks every byte:
 *   identify   the board answers "US2SOAK1" (right port, right bitstream)
 *   down       PC -> board, MB megabytes of a test sequence; the board checks each byte and reports its count, the wrong
 *              bytes and its own time (48 MHz clocks) -- this is the direction the player needs
 *   up         board -> PC, the same amount; the PC checks it
 *   echo       both ways at once (MB / 4), at most 16 KB in flight
 * Build (from the repository root):
 *   Windows (Developer Command Prompt):  cl /O2 /D_CRT_SECURE_NO_WARNINGS ulx3s\us2_test\us2_soak.c /Fe:us2_soak.exe
 *   Linux:                               cc -O2 -o us2_soak ulx3s/us2_test/us2_soak.c      (also host\build_host.bat / .sh)
 * Run:  us2_soak PORT [MB=32] [tests=idue]      e.g.  us2_soak COM9      us2_soak COM9 64 d      us2_soak /dev/ttyACM0
 *   PORT is the US2 port's COM port (a new one appears when US2 is plugged in with us2_test.bit loaded), not the FT231X's.
 *   The baud rate means nothing on a USB CDC port; none is needed.
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include "../../host/m2_serial.h"

#define SEED 0x2545F491u
#define BLK  65536

typedef struct { uint32_t x; } seq_t;
static uint8_t seq_next(seq_t *s) { uint32_t x = s->x; x ^= x << 13; x ^= x >> 17; x ^= x << 5; s->x = x; return (uint8_t)x; }

static m2_port *P;
static int g_fail;

static void send_cmd(char op, uint32_t len) {
    uint8_t c[8] = { 'U', '2', (uint8_t)op, 0, (uint8_t)len, (uint8_t)(len >> 8), (uint8_t)(len >> 16), (uint8_t)(len >> 24) };
    if (m2p_write(P, c, 8) != 8) { fprintf(stderr, "write failed\n"); exit(1); }
}

/* read exactly n bytes; 0 if nothing arrives for timeout_ms */
static int read_exact(uint8_t *b, int n, int timeout_ms) {
    int got = 0; int64_t last = m2_now_us();
    while (got < n) {
        int k = m2p_read(P, b + got, n - got);
        if (k < 0) { fprintf(stderr, "read failed\n"); exit(1); }
        if (k > 0) { got += k; last = m2_now_us(); }
        else { if (m2_now_us() - last > (int64_t)timeout_ms * 1000) return 0; m2_sleep_us(200); }
    }
    return 1;
}
static uint32_t le32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static void drain(void) { uint8_t j[4096]; m2_sleep_us(100000); while (m2p_read(P, j, sizeof j) > 0) ; }

static int t_identify(void) {
    uint8_t r[16];
    send_cmd('I', 0);
    if (!read_exact(r, 16, 2000)) {
        printf("identify: no answer. Is this the US2 port's COM port, and is us2_test.bit loaded? (led[0] lights once the PC\n"
               "          has enumerated the board)\n");
        return 0;
    }
    if (memcmp(r, "US2SOAK1", 8)) { printf("identify: unexpected answer (%.8s)\n", (char *)r); return 0; }
    printf("identify: US2SOAK1, version %u\n", le32(r + 8));
    return 1;
}

static void t_down(uint32_t len) {
    static uint8_t b[BLK]; uint8_t r[16]; seq_t s = { SEED }; uint32_t sent = 0; int64_t t0, tl, now; double host, board;
    send_cmd('D', len);
    t0 = tl = m2_now_us();
    while (sent < len) {
        uint32_t k = len - sent < BLK ? len - sent : BLK, i;
        for (i = 0; i < k; i++) b[i] = seq_next(&s);
        if (m2p_write(P, b, (int)k) != (int)k) { printf("down: write failed after %u bytes (the board stopped taking data?)\n", sent); g_fail = 1; return; }
        sent += k; now = m2_now_us();
        if (now - tl >= 1000000) { printf("  down: %6.1f MB  %7.1f kB/s\n", sent / 1048576.0, sent / 1000.0 / ((now - t0) / 1e6)); tl = now; }
    }
    if (!read_exact(r, 16, 10000)) { printf("down: no report from the board (sent %u bytes)\n", sent); g_fail = 1; return; }
    now = m2_now_us();
    if (memcmp(r, "U2RD", 4)) { printf("down: bad report\n"); g_fail = 1; return; }
    host = len / 1000.0 / ((now - t0) / 1e6);
    board = le32(r + 12) ? le32(r + 4) / 1000.0 / (le32(r + 12) / 48e6) : 0;
    printf("down:  %u bytes, board counted %u, %u wrong;  %.1f kB/s (PC clock, command to report), %.1f kB/s (board clock)\n",
           len, le32(r + 4), le32(r + 8), host, board);
    if (le32(r + 4) != len || le32(r + 8)) g_fail = 1;
}

static void t_up(uint32_t len) {
    static uint8_t b[BLK]; seq_t s = { SEED }; uint32_t got = 0, bad = 0; int64_t t0, tl, now, last;
    send_cmd('U', len);
    t0 = tl = last = m2_now_us();
    while (got < len) {
        int k = m2p_read(P, b, (int)(len - got < BLK ? len - got : BLK)), i;
        now = m2_now_us();
        if (k < 0) { printf("up: read failed\n"); g_fail = 1; return; }
        if (k == 0) { if (now - last > 5000000) { printf("up: stopped after %u of %u bytes\n", got, len); g_fail = 1; return; } m2_sleep_us(200); continue; }
        for (i = 0; i < k; i++) if (b[i] != seq_next(&s)) bad++;
        got += (uint32_t)k; last = now;
        if (now - tl >= 1000000) { printf("  up:   %6.1f MB  %7.1f kB/s\n", got / 1048576.0, got / 1000.0 / ((now - t0) / 1e6)); tl = now; }
    }
    now = m2_now_us();
    printf("up:    %u bytes, %u wrong;  %.1f kB/s\n", got, bad, got / 1000.0 / ((now - t0) / 1e6));
    if (bad) g_fail = 1;
}

static void t_echo(uint32_t len) {
    static uint8_t tx[4096], rx[BLK]; seq_t st = { 0x1234567u }, sr = { 0x1234567u };
    uint32_t sent = 0, got = 0, bad = 0, i; int64_t t0, last, now; const uint32_t window = 16384;
    send_cmd('E', len);
    t0 = last = m2_now_us();
    while (got < len) {
        int k;
        if (sent < len && sent - got + sizeof tx <= window) {
            uint32_t n = len - sent < sizeof tx ? len - sent : (uint32_t)sizeof tx;
            for (i = 0; i < n; i++) tx[i] = seq_next(&st);
            if (m2p_write(P, tx, (int)n) != (int)n) { printf("echo: write failed\n"); g_fail = 1; return; }
            sent += n;
        }
        k = m2p_read(P, rx, sizeof rx); now = m2_now_us();
        if (k < 0) { printf("echo: read failed\n"); g_fail = 1; return; }
        if (k == 0) { if (now - last > 5000000) { printf("echo: stopped after %u of %u bytes\n", got, len); g_fail = 1; return; } if (sent - got + sizeof tx > window || sent >= len) m2_sleep_us(200); continue; }
        for (i = 0; i < (uint32_t)k; i++) if (rx[i] != seq_next(&sr)) bad++;
        got += (uint32_t)k; last = now;
    }
    now = m2_now_us();
    printf("echo:  %u bytes, %u wrong;  %.1f kB/s each way at once\n", got, bad, got / 1000.0 / ((now - t0) / 1e6));
    if (bad) g_fail = 1;
}

int main(int argc, char **argv) {
    double mb = 32; const char *tests = "idue"; uint32_t len;
    if (argc < 2) { fprintf(stderr, "usage: us2_soak PORT [MB=32] [tests=idue: i identify, d down, u up, e echo]\n"); return 2; }
    if (argc > 2) mb = atof(argv[2]);
    if (argc > 3) tests = argv[3];
    if (mb <= 0 || mb > 2000) { fprintf(stderr, "MB must be 0 < MB <= 2000\n"); return 2; }
    len = (uint32_t)(mb * 1048576.0);
    P = m2p_open(argv[1], 115200);              /* the rate is ignored by a USB CDC device */
    if (!P) return 1;
    drain();
    printf("us2_soak: %s, %.1f MB per direction (USB full-speed bulk ceiling about 1216 kB/s)\n", argv[1], mb);
    if (strchr(tests, 'i') && !t_identify()) return 1;
    if (strchr(tests, 'd')) t_down(len);
    if (strchr(tests, 'u')) t_up(len);
    if (strchr(tests, 'e')) t_echo(len / 4 ? len / 4 : 1);
    { unsigned e = m2p_comm_errors(P); if (e) { printf("driver reported errors: 0x%x\n", e); g_fail = 1; } }
    printf("%s\n", g_fail ? "FAIL" : "PASS");
    m2p_close(P);
    return g_fail;
}
