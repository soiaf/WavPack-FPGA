// SPDX-License-Identifier: BSD-3-Clause
/* fileio.c -- the player firmware's card access (BSD, like common/):
 *  * FatFs's sectors (diskio.c of ../bl616_link/fw_sdlink/fatfs calls link_sd_init / link_sd_read): SECTOR_READ frames to the
 *    FPGA, SECTOR frames back (common/rtl/sd_ref.v), at most 64 sectors per request, checked and retried;
 *  * the stream builder's files (common/c/wvs.c built with WVS_FILE_HOOKS): wvs_fd_* on FatFs files, two at a time (the .wv and
 *    its .wvc), each with its cluster map (FatFs fast seek, CREATE_LINKMAP);
 *  * the stream builder's mapper (opts.refs): a file offset -> the card sector, the offset in it, and how many bytes from there
 *    are contiguous on the card (to the end of the file's fragment), from that cluster map. */
#include <stdio.h>
#include <string.h>
#include "m2_proto.h"
#include "wvs.h"
#include "fileio.h"

/* ---------------- sectors through the FPGA ---------------- */
static struct { int on; uint8_t *dst; uint32_t lba, n, got; int bad; } rq;
static char card_msg[64] = "not tried";
uint32_t fileio_requests;                                  /* SECTOR_READ requests so far (diagnostics, pc_ui) */
const char *fileio_card_msg (void) { return card_msg; }

void fileio_sector (const uint8_t *pl, int len)
{
    if (!rq.on || len != 517) return;
    uint32_t lba = m2_get32 (pl);
    if (rq.got >= rq.n) return;                            /* all there: more would overrun dst (a late
                                                              answer to an abandoned longer request can continue the run) */
    if (lba != rq.lba + rq.got) return;                    /* an answer to an earlier, abandoned request */
    if (pl[516] != 0) { rq.bad = pl[516]; return; }
    memcpy (rq.dst + 512u * rq.got, pl + 4, 512);
    rq.got++;
}
static int read_once (uint8_t *dst, uint32_t lba, unsigned n)
{
    uint8_t pl[5], f[16];
    fileio_requests++;
    rq.on = 1; rq.dst = dst; rq.lba = lba; rq.n = n; rq.got = 0; rq.bad = 0;
    m2_put32 (pl, lba); pl[4] = (uint8_t)n;
    int fl = m2_frame_encode (f, M2_T_SREAD, 0, pl, 5);
    link_send (f, fl);
    uint32_t t = now_ms (), seen = 0;
    while (rq.got < n && !rq.bad) {
        link_poll ();
        if (rq.got != seen) { seen = rq.got; t = now_ms (); }
        else if (now_ms () - t > 3000) break;               /* the first sector can wait for the card's initialisation */
    }
    rq.on = 0;
    return (rq.got == n) ? 0 : rq.bad ? -(int)rq.bad - 1 : -1;
}
int link_sd_read (uint8_t *dst, uint32_t lba, unsigned n)
{
    int r = -1;
    for (int k = 0; k < 4 && r != 0; k++) r = read_once (dst, lba, n);
    if (r) say ("  card: %u sectors at %u could not be read (%d)\n", n, (unsigned)lba, r);
    return r;
}
int link_sd_init (void)
{
    static uint8_t b[512];
    uint32_t t0 = now_ms ();
    while (now_ms () - t0 < 8000) {                         /* the FPGA initialises the card by itself (retrying while it fails) */
        int r = read_once (b, 0, 1);
        if (r == 0) { strcpy (card_msg, "ok"); return 0; }
        snprintf (card_msg, sizeof card_msg, r == -1 ? "no answer from the FPGA" : "error %d", r == -1 ? 0 : -r - 1);
    }
    return -1;
}

/* ---------------- FatFs ---------------- */
static FATFS fs;
FRESULT fileio_mount (void) { return f_mount (&fs, "", 1); }
void fileio_unmount (void) { fileio_close_all (); f_unmount (""); }

/* ---------------- files for the stream builder ---------------- */
#define NSLOT 2
#define CLMT_N 512
static struct { int open; FIL f; DWORD clmt[CLMT_N]; int mapped; } slot[NSLOT];
void fileio_close_all (void) { for (int i = 0; i < NSLOT; i++) if (slot[i].open) { f_close (&slot[i].f); slot[i].open = 0; } }

int wvs_fd_open (const char *path)
{
    for (int i = 0; i < NSLOT; i++) if (!slot[i].open) {
        if (f_open (&slot[i].f, path, FA_READ) != FR_OK) return -1;
        slot[i].open = 1;
        slot[i].clmt[0] = CLMT_N;
        slot[i].f.cltbl = slot[i].clmt;
        FRESULT r = f_lseek (&slot[i].f, CREATE_LINKMAP);
        slot[i].mapped = (r == FR_OK);
        if (!slot[i].mapped) { slot[i].f.cltbl = NULL; say ("  %s: no cluster map (FatFs %d: over %d fragments?)\n", path, (int)r, CLMT_N / 2 - 1); }
        return i;
    }
    return -1;
}
void wvs_fd_close (int fd) { if (fd >= 0 && fd < NSLOT && slot[fd].open) { f_close (&slot[fd].f); slot[fd].open = 0; } }
long wvs_fd_size (int fd) { return (fd >= 0 && fd < NSLOT && slot[fd].open) ? (long)f_size (&slot[fd].f) : -1; }
int  wvs_fd_seek (int fd, long pos)
{
    if (fd < 0 || fd >= NSLOT || !slot[fd].open || pos < 0) return 0;
    return f_lseek (&slot[fd].f, (FSIZE_t)pos) == FR_OK && (long)f_tell (&slot[fd].f) == pos;
}
long wvs_fd_read (int fd, void *b, long n)
{
    UINT got = 0;
    if (fd < 0 || fd >= NSLOT || !slot[fd].open) return -1;
    if (f_read (&slot[fd].f, b, (UINT)n, &got) != FR_OK) return -1;
    return (long)got;
}

/* the mapper: wvs's file 0 is the .wv (opened first, slot 0), file 1 its .wvc (slot 1) */
static int map (void *ctx, int file, long off, uint32_t *lba, uint32_t *skip, long *run)
{
    (void)ctx;
    if (file < 0 || file >= NSLOT || !slot[file].open || !slot[file].mapped || off < 0) return -1;
    FIL *f = &slot[file].f;
    if ((FSIZE_t)off >= f_size (f)) return -1;
    uint32_t csz = (uint32_t)fs.csize * 512u, cl = (uint32_t)(off / csz), base = 0;
    for (DWORD *e = slot[file].clmt + 1; *e; e += 2) {
        if (cl < base + e[0]) {
            uint32_t clst = e[1] + (cl - base);
            uint32_t in = (uint32_t)(off % csz);
            *lba = (uint32_t)(fs.database + (LBA_t)fs.csize * (clst - 2u) + in / 512u);
            *skip = in % 512u;
            long r = (long)(base + e[0] - cl) * (long)csz - (long)in;
            if (r > (long)f_size (f) - off) r = (long)f_size (f) - off;
            *run = r;
            return 0;
        }
        base += e[0];
    }
    return -1;
}
void fileio_setup (void) { wvs_set_mapper (map, NULL); }
