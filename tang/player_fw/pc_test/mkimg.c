// SPDX-License-Identifier: BSD-3-Clause
/* mkimg.c -- makes a FAT32 or exFAT card image with FatFs itself (read-write configuration: run.sh builds it with a copy of
 * FatFs and ffconf_rw.h) and copies files into it, writing them interleaved in odd-sized pieces so that they end up in many
 * fragments (the player's cluster maps and references must follow them). BSD.
 *   mkimg IMAGE SIZE_MB fat32|exfat FILE...    (FILE=/folder/name puts it there, folders made as needed) */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ff.h"
#include "diskio.h"
static uint8_t *img; static long img_n;
DSTATUS disk_initialize (BYTE p) { (void)p; return 0; }
DSTATUS disk_status (BYTE p) { (void)p; return 0; }
DRESULT disk_read (BYTE p, BYTE *b, LBA_t s, UINT n) { (void)p; if ((long)(s + n) * 512 > img_n) return RES_ERROR; memcpy (b, img + (long)s * 512, n * 512u); return RES_OK; }
DRESULT disk_write (BYTE p, const BYTE *b, LBA_t s, UINT n) { (void)p; if ((long)(s + n) * 512 > img_n) return RES_ERROR; memcpy (img + (long)s * 512, b, n * 512u); return RES_OK; }
DRESULT disk_ioctl (BYTE p, BYTE c, void *b) {
    (void)p;
    if (c == GET_SECTOR_COUNT) { *(LBA_t *)b = (LBA_t)(img_n / 512); return RES_OK; }
    if (c == GET_BLOCK_SIZE) { *(DWORD *)b = 1; return RES_OK; }
    if (c == GET_SECTOR_SIZE) { *(WORD *)b = 512; return RES_OK; }
    return RES_OK;
}
int main (int argc, char **argv) {
    static FATFS fs; static FIL f[16]; static uint8_t work[4096], buf[1 << 20]; FILE *in[16]; int nf = argc - 4, i, live;
    MKFS_PARM opt = { 0 };
    if (argc < 5 || nf > 16) { fprintf (stderr, "usage: mkimg IMAGE SIZE_MB fat32|exfat FILE...\n"); return 2; }
    img_n = atol (argv[2]) * 1024L * 1024L; img = calloc (1, (size_t)img_n);
    opt.fmt = strcmp (argv[3], "exfat") ? FM_FAT32 : FM_EXFAT; opt.au_size = (opt.fmt == FM_FAT32) ? 512 : 4096;   /* FAT32 needs 65525+ clusters */
    if (f_mkfs ("", &opt, work, sizeof work) != FR_OK) { fprintf (stderr, "mkfs failed\n"); return 1; }
    if (f_mount (&fs, "", 1) != FR_OK) { fprintf (stderr, "mount failed\n"); return 1; }
    for (i = 0; i < nf; i++) {
        char src[600]; snprintf (src, sizeof src, "%s", argv[4 + i]);
        char *eq = strchr (src, '='); char name[300];
        if (eq) {                                           /* SRC=/folder/name */
            *eq = 0; snprintf (name, sizeof name, "%s", eq + 1);
            for (char *q = name + 1; (q = strchr (q, '/')); q++) { *q = 0; f_mkdir (name); *q = '/'; }
        } else { const char *base = strrchr (src, '/'); snprintf (name, sizeof name, "/%s", base ? base + 1 : src); }
        const char *p = src;
        in[i] = fopen (p, "rb"); if (!in[i]) { fprintf (stderr, "cannot read %s\n", p); return 1; }
        if (f_open (&f[i], name, FA_WRITE | FA_CREATE_ALWAYS) != FR_OK) { fprintf (stderr, "cannot create %s\n", name); return 1; }
    }
    size_t piece = getenv ("MKIMG_PIECE") ? (size_t)atol (getenv ("MKIMG_PIECE")) : 7000;   /* (env: bigger pieces, fewer fragments) */
    if (piece < 1 || piece > sizeof buf) piece = sizeof buf;
    do {                                                   /* a piece of each file in turn: fragments */
        live = 0;
        for (i = 0; i < nf; i++) {
            size_t n = fread (buf, 1, piece, in[i]); UINT w;
            if (n == 0) continue;
            live = 1;
            if (f_write (&f[i], buf, (UINT)n, &w) != FR_OK || w != n) { fprintf (stderr, "write failed\n"); return 1; }
        }
    } while (live);
    for (i = 0; i < nf; i++) { f_close (&f[i]); fclose (in[i]); }
    f_unmount ("");
    FILE *o = fopen (argv[1], "wb"); fwrite (img, 1, (size_t)img_n, o); fclose (o);
    printf ("%s: %s, %ld MB, %d files, clusters of %s, written in %ld-byte pieces in turn\n", argv[1], argv[3], img_n >> 20, nf, opt.fmt == FM_FAT32 ? "512 bytes" : "4 KB", (long)piece);
    return 0;
}
