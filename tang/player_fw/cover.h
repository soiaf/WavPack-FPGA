// SPDX-License-Identifier: BSD-3-Clause
/* cover.h -- album covers for the Tang player's now-playing view (cover.c). BSD. */
#ifndef COVER_H
#define COVER_H
#include <stdint.h>
#include "ff.h"
#ifndef COVER_N
#define COVER_N 120                       /* the picture is COVER_N x COVER_N (the Tang shows it doubled: tang/m5/cover_frames.v; the
                                             MiSTer player builds with 240, shown as it is: mister/rtl/cover_ddr.v) */
#endif
enum { COVER_OK = 0, COVER_E_READ = 1, COVER_E_FORMAT = 2, COVER_E_SIZE = 3 };
typedef void (*cover_row_fn) (int row, const uint16_t *rgb565, void *ctx);   /* a finished row, top to bottom, each once */
typedef void (*cover_tick_fn) (void);                                         /* called often: keep the music going */
/* Where the cover of the .wv file at wv_path (in folder dir) is: its APEv2 tag's "Cover Art (Front)" item, else the folder's
   cover.jpg / folder.jpg / front.jpg (or .jpeg). 1 found: *path is the file holding it (wv_path or the image's path), the JPEG at
   [*off, *off + *len); 0: none. */
int cover_find (const char *wv_path, const char *dir, char *path, int path_n, uint32_t *off, uint32_t *len, int *embedded);
/* decode the JPEG at [off, off + len) of the file at path to COVER_N x COVER_N RGB565 (the centred square, reduced with a box
   filter; baseline JPEG only): COVER_OK or COVER_E_* */
uint32_t cover_read_ms (void);   /* the last cover_decode's time spent reading the card */
int cover_decode (const char *path, uint32_t off, uint32_t len, cover_row_fn row, void *ctx, cover_tick_fn tick);
#endif
