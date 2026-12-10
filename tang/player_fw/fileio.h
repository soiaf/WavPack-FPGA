// SPDX-License-Identifier: BSD-3-Clause
/* fileio.h -- the player firmware's card access through the FPGA (fileio.c). BSD. */
#ifndef FILEIO_H
#define FILEIO_H
#include <stdint.h>
#include "ff.h"
void link_send (const uint8_t *p, int n);    /* main.c */
void link_poll (void);                       /* main.c: parse what has arrived (SECTOR frames come back to fileio_sector) */
uint32_t now_ms (void);
void say (const char *fmt, ...);
void fileio_sector (const uint8_t *pl, int len);   /* a SECTOR frame's payload */
FRESULT fileio_mount (void);
void fileio_unmount (void);
void fileio_close_all (void);
const char *fileio_card_msg (void);
void fileio_setup (void);                   /* once at start-up: the stream builder's mapper */
#endif
