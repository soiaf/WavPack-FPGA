// SPDX-License-Identifier: BSD-3-Clause
/* tags.h -- title / artist / album of a .wv file for the Tang player's now-playing view (tags.c), and the text conversion for
 * the HDMI terminal (UTF-8 to its Latin-1 cells). BSD. */
#ifndef TAGS_H
#define TAGS_H
#include <stdint.h>
#define TAG_BYTES 160                     /* each value: UTF-8, NUL-terminated, cut at a character boundary (about 80 characters) */
typedef struct { char title[TAG_BYTES], artist[TAG_BYTES], album[TAG_BYTES]; } tags_t;
/* the file's tags: its APEv2 tag (WavPack's own, at the end), else (value by value) an ID3v1 tag (the last 128 bytes).
   Values missing or unreadable are "". Reads the file in small pieces (one 256-byte buffer); never more than a few kB. */
void tags_read (const char *path, tags_t *t);
/* UTF-8 text to terminal cells (ISO 8859-1, 0x20..0x7E and 0xA0..0xFF): letters outside Latin-1 become their base letter
   (Latin Extended-A: c caron -> c, l stroke -> l, oe ligature -> oe), typographic quotes and dashes their ASCII forms, anything
   else '?'; control characters a space. Bad UTF-8 bytes are taken as Latin-1 (old tags and names written that way).
   With ascii, the cells are folded to ASCII 0x20..0x7E as well (an FPGA without the Latin-1 font). At most n cells; returns the
   number written. */
int text_cells (const char *s, uint8_t *out, int n, int ascii);
/* one Latin-1 cell folded to ASCII (e acute -> e) */
uint8_t cell_ascii (uint8_t c);
#endif
