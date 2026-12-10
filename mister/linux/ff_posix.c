// SPDX-License-Identifier: BSD-3-Clause
/* ff_posix.c -- ff.h's FatFs calls on Linux files, and the stream builder's file hooks (wvs.c, WVS_FILE_HOOKS), for the MiSTer
 * player. Paths are relative to the music folder (ff_root). BSD. */
#define _FILE_OFFSET_BITS 64
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "ff.h"
void *pd_open (const char *path);
void pd_close (void *d);
int pd_next (void *d, const char *dirpath, char *name, int n, int *isdir, unsigned long long *size);

char ff_root[512] = "/media/fat/music";
static char dir_path[1024];                            /* (one directory listing at a time, as the firmware does) */

void ff_full_path (char *o, int n, const char *path)
{
    while (*path == '/') path++;
    if (*path) snprintf (o, (size_t)n, "%s/%s", ff_root, path); else snprintf (o, (size_t)n, "%s", ff_root);
}
static FRESULT err (void) { return errno == ENOENT ? FR_NO_FILE : errno == ENOTDIR ? FR_NO_PATH : FR_DISK_ERR; }

FRESULT f_open (FIL *fp, const TCHAR *path, BYTE mode)
{
    char full[1024]; struct stat st; (void)mode;
    ff_full_path (full, sizeof full, path);
    fp->fd = open (full, O_RDONLY);
    if (fp->fd < 0) return err ();
    if (fstat (fp->fd, &st) || S_ISDIR (st.st_mode)) { close (fp->fd); fp->fd = -1; return FR_NO_FILE; }
    fp->fsize = (FSIZE_t)st.st_size; fp->fptr = 0;
    return FR_OK;
}
FRESULT f_close (FIL *fp) { if (fp->fd >= 0) close (fp->fd); fp->fd = -1; return FR_OK; }
FRESULT f_read (FIL *fp, void *buff, UINT btr, UINT *br)
{
    UINT got = 0;
    while (got < btr) {
        ssize_t r = read (fp->fd, (char *)buff + got, btr - got);
        if (r < 0) { if (errno == EINTR) continue; *br = got; return FR_DISK_ERR; }
        if (r == 0) break;
        got += (UINT)r;
    }
    fp->fptr += got; *br = got;
    return FR_OK;
}
FRESULT f_lseek (FIL *fp, FSIZE_t ofs)
{
    if (ofs > fp->fsize) ofs = fp->fsize;
    if (lseek (fp->fd, (off_t)ofs, SEEK_SET) < 0) return FR_DISK_ERR;
    fp->fptr = ofs;
    return FR_OK;
}
FRESULT f_opendir (DIR *dp, const TCHAR *path)
{
    ff_full_path (dir_path, sizeof dir_path, path);
    dp->d = pd_open (dir_path);
    return dp->d ? FR_OK : err ();
}
FRESULT f_closedir (DIR *dp) { pd_close (dp->d); dp->d = NULL; return FR_OK; }
FRESULT f_readdir (DIR *dp, FILINFO *fno)
{
    int isdir = 0; unsigned long long size = 0;
    memset (fno, 0, sizeof *fno);
    if (!dp->d || !pd_next (dp->d, dir_path, fno->fname, sizeof fno->fname, &isdir, &size)) return FR_OK;   /* end: fname "" */
    fno->fattrib = isdir ? AM_DIR : AM_ARC; fno->fsize = size;
    return FR_OK;
}
FRESULT f_stat (const TCHAR *path, FILINFO *fno)
{
    char full[1024]; struct stat st;
    ff_full_path (full, sizeof full, path);
    if (stat (full, &st)) return err ();
    memset (fno, 0, sizeof *fno);
    fno->fattrib = S_ISDIR (st.st_mode) ? AM_DIR : AM_ARC; fno->fsize = (FSIZE_t)st.st_size;
    const char *b = strrchr (path, '/'); snprintf (fno->fname, sizeof fno->fname, "%s", b ? b + 1 : path);
    return FR_OK;
}
FRESULT f_mount (FATFS *fs, const TCHAR *path, BYTE opt)
{
    (void)fs; (void)path; (void)opt; struct stat st;
    return (!stat (ff_root, &st) && S_ISDIR (st.st_mode)) ? FR_OK : FR_NO_PATH;
}
FRESULT f_unmount (const TCHAR *path) { (void)path; return FR_OK; }

/* the stream builder's files (wvs.c with WVS_FILE_HOOKS): plain descriptors, paths under the music folder */
int wvs_fd_open (const char *path) { char full[1024]; ff_full_path (full, sizeof full, path); return open (full, O_RDONLY); }
void wvs_fd_close (int fd) { if (fd >= 0) close (fd); }
long wvs_fd_size (int fd) { struct stat st; return fstat (fd, &st) ? -1 : (long)st.st_size; }
int wvs_fd_seek (int fd, long pos) { return lseek (fd, (off_t)pos, SEEK_SET) == (off_t)pos; }
long wvs_fd_read (int fd, void *b, long n) { long got = 0; while (got < n) { ssize_t r = read (fd, (char *)b + got, (size_t)(n - got)); if (r < 0 && errno == EINTR) continue; if (r <= 0) break; got += r; } return got > 0 ? got : -1; }
