// SPDX-License-Identifier: BSD-3-Clause
/* ff_win.c -- ff.h's FatFs calls and the stream builder's file hooks (wvs.c, WVS_FILE_HOOKS) on Windows files: mister/linux/
 * ff_posix.c's job, over win_os.c (UTF-8 names, long paths). Paths are relative to the music folder (ff_root). BSD. */
#include <stdio.h>
#include <string.h>
#include "ff.h"
void *pd_open (const char *path);
void pd_close (void *d);
int pd_next (void *d, const char *dirpath, char *name, int n, int *isdir, unsigned long long *size);
int  wf_open (const char *u, int *isdir, unsigned long long *size);
void wf_close (int i);
int  wf_seek (int i, unsigned long long pos);
long wf_read (int i, void *b, long n);

char ff_root[512] = ".";
static char dir_path[1024];

void ff_full_path (char *o, int n, const char *path)
{
    while (*path == '/') path++;
    if (*path) snprintf (o, (size_t)n, "%s/%s", ff_root, path); else snprintf (o, (size_t)n, "%s", ff_root);
}
FRESULT f_open (FIL *fp, const TCHAR *path, BYTE mode)
{
    char full[1024]; unsigned long long sz = 0; int isdir = 0; (void)mode;
    ff_full_path (full, sizeof full, path);
    fp->fd = wf_open (full, &isdir, &sz);
    if (fp->fd < 0) { fp->fd = -1; return FR_NO_FILE; }
    fp->fsize = (FSIZE_t)sz; fp->fptr = 0;
    return FR_OK;
}
FRESULT f_close (FIL *fp) { wf_close (fp->fd); fp->fd = -1; return FR_OK; }
FRESULT f_read (FIL *fp, void *buff, UINT btr, UINT *br)
{
    long r = wf_read (fp->fd, buff, (long)btr);
    if (r < 0) { *br = 0; return FR_DISK_ERR; }
    fp->fptr += (FSIZE_t)r; *br = (UINT)r;
    return FR_OK;
}
FRESULT f_lseek (FIL *fp, FSIZE_t ofs)
{
    if (ofs > fp->fsize) ofs = fp->fsize;
    if (!wf_seek (fp->fd, ofs)) return FR_DISK_ERR;
    fp->fptr = ofs;
    return FR_OK;
}
FRESULT f_opendir (DIR *dp, const TCHAR *path)
{
    ff_full_path (dir_path, sizeof dir_path, path);
    dp->d = pd_open (dir_path);
    return dp->d ? FR_OK : FR_NO_PATH;
}
FRESULT f_closedir (DIR *dp) { if (dp->d) pd_close (dp->d); dp->d = NULL; return FR_OK; }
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
    char full[1024]; unsigned long long sz = 0; int isdir = 0, h;
    ff_full_path (full, sizeof full, path);
    h = wf_open (full, &isdir, &sz);
    if (h == -1 || h == -2) return FR_NO_FILE;
    if (h >= 0) wf_close (h);
    memset (fno, 0, sizeof *fno);
    fno->fattrib = isdir ? AM_DIR : AM_ARC; fno->fsize = isdir ? 0 : (FSIZE_t)sz;
    const char *b = strrchr (path, '/'); snprintf (fno->fname, sizeof fno->fname, "%s", b ? b + 1 : path);
    return FR_OK;
}
FRESULT f_mount (FATFS *fs, const TCHAR *path, BYTE opt) { (void)fs; (void)path; (void)opt; return FR_OK; }
FRESULT f_unmount (const TCHAR *path) { (void)path; return FR_OK; }

/* the stream builder's files */
int  wvs_fd_open (const char *path) { char full[1024]; ff_full_path (full, sizeof full, path); int h = wf_open (full, NULL, NULL); return h >= 0 ? h : -1; }
void wvs_fd_close (int fd) { wf_close (fd); }
long wvs_fd_size (int fd)
{
    /* (wvs.c takes a long: on Windows 32 bits, so a single .wv file over 2 GB is refused, as on the 32-bit players) */
    extern int wf_size_of (int, unsigned long long *);
    unsigned long long s;
    return (wf_size_of (fd, &s) && s < 0x7FFFFFFFull) ? (long)s : -1;
}
int  wvs_fd_seek (int fd, long pos) { return pos >= 0 && wf_seek (fd, (unsigned long long)pos); }
long wvs_fd_read (int fd, void *b, long n) { long r = wf_read (fd, b, n); return r > 0 ? r : -1; }
