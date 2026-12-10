// SPDX-License-Identifier: GPL-3.0-only
// covertest: cover_decode on the PC. covertest FILE [OFFSET LENGTH] OUT.ppm -> exit 0 OK, else the COVER_E code
#include <stdio.h>
#include <stdlib.h>
#include "cover.h"
static unsigned char img[COVER_N * COVER_N * 3];
static int rows_seen[COVER_N], order_err = 0, last = -1, ticks = 0;
static int row(void *ctx, int y, const uint16_t *px, int n) {
    (void)ctx;
    if (y != last + 1 || y < 0 || y >= COVER_N || n != COVER_N) order_err++;
    last = y; rows_seen[y]++;
    for (int x = 0; x < n; x++) {
        unsigned v = px[x];
        img[(y * COVER_N + x) * 3 + 0] = ((v >> 10) & 31) << 3;
        img[(y * COVER_N + x) * 3 + 1] = ((v >> 5) & 31) << 3;
        img[(y * COVER_N + x) * 3 + 2] = (v & 31) << 3;
    }
    return 0;
}
static void tick(void) { ticks++; }
int main(int argc, char **argv) {
    const char *f = argv[1]; unsigned off = 0, len = 0; const char *out = argv[argc - 1];
    if (argc == 5) { off = strtoul(argv[2], 0, 0); len = strtoul(argv[3], 0, 0); }
    int rc = cover_decode(f, off, len, row, 0, tick);
    int missing = 0; for (int y = 0; y < COVER_N; y++) if (rows_seen[y] != (rc == 0)) missing++;
    printf("rc %d rows-ok %s order-errors %d ticks %d\n", rc, missing ? "NO" : "yes", order_err, ticks);
    if (rc == 0) { FILE *o = fopen(out, "wb"); fprintf(o, "P6\n%d %d\n255\n", COVER_N, COVER_N); fwrite(img, 1, sizeof img, o); fclose(o); }
    return rc == 0 ? (missing || order_err) : -rc;
}
