// SPDX-License-Identifier: GPL-3.0-only
// cover.h -- the album cover decoder (cover.c): a JPEG reduced to COVER_N x COVER_N RGB555 pixels, a row at a time.
#ifndef COVER_H
#define COVER_H
#include <stdint.h>

#define COVER_N 120

enum { COVER_OK = 0, COVER_E_OPEN = -1, COVER_E_FORMAT = -2, COVER_E_DECODE = -3, COVER_E_MEMORY = -4, COVER_E_STOPPED = -5 };

/* A finished row y (0..COVER_N-1): n pixels, RGB555 ([14:10] red). Return non-zero to stop. */
typedef int (*cover_row_fn)(void *ctx, int y, const uint16_t *px, int n);
/* Called often while decoding (every 512 input bytes and every band), for other work (the player keeps the FPGA fed). */
typedef void (*cover_tick_fn)(void);

/* Decode the JPEG at `offset` in the file at `path` (`length` bytes; 0: to the end of the file). Rows come out in order,
   each exactly once, unless an error stops it part way. Returns COVER_OK or a COVER_E_ code. */
int cover_decode(const char *path, uint32_t offset, uint32_t length, cover_row_fn row, void *ctx, cover_tick_fn tick);

#endif
