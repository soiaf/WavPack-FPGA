// SPDX-License-Identifier: BSD-3-Clause
/* ff.h -- the FatFs calls the player firmware uses (tang/player_fw: ui.inc.c, tags.c, cover.c), on Linux files.
 * Not FatFs: the same names and types, implemented in ff_posix.c over open / read / lseek and opendir / readdir. Every path
 * is under the music folder (ff_root, set by main.c): "/Album/a.wv" is <root>/Album/a.wv. Read only. BSD. */
#ifndef FF_POSIX_H
#define FF_POSIX_H
#include <stdint.h>
typedef unsigned int UINT;
typedef uint8_t BYTE;
typedef uint16_t WORD;
typedef uint32_t DWORD;
typedef char TCHAR;
typedef uint64_t FSIZE_t;
typedef enum { FR_OK = 0, FR_DISK_ERR, FR_INT_ERR, FR_NOT_READY, FR_NO_FILE, FR_NO_PATH, FR_INVALID_NAME, FR_DENIED, FR_EXIST,
               FR_INVALID_OBJECT, FR_WRITE_PROTECTED, FR_INVALID_DRIVE, FR_NOT_ENABLED, FR_NO_FILESYSTEM, FR_MKFS_ABORTED,
               FR_TIMEOUT, FR_LOCKED, FR_NOT_ENOUGH_CORE, FR_TOO_MANY_OPEN_FILES, FR_INVALID_PARAMETER } FRESULT;
#define FA_READ 0x01
#define AM_RDO 0x01
#define AM_HID 0x02
#define AM_SYS 0x04
#define AM_DIR 0x10
#define AM_ARC 0x20
typedef struct { int fd; FSIZE_t fsize, fptr; } FIL;
typedef struct { void *d; } DIR;                       /* (FatFs's name; the POSIX DIR stays inside posix_dir.c) */
typedef struct { FSIZE_t fsize; WORD fdate, ftime; BYTE fattrib; char altname[13]; char fname[256]; } FILINFO;
typedef struct { int unused; } FATFS;
#define f_size(fp) ((fp)->fsize)
#define f_tell(fp) ((fp)->fptr)
extern char ff_root[512];                              /* the music folder, no trailing '/' */
FRESULT f_open (FIL *fp, const TCHAR *path, BYTE mode);
FRESULT f_close (FIL *fp);
FRESULT f_read (FIL *fp, void *buff, UINT btr, UINT *br);
FRESULT f_lseek (FIL *fp, FSIZE_t ofs);
FRESULT f_opendir (DIR *dp, const TCHAR *path);
FRESULT f_closedir (DIR *dp);
FRESULT f_readdir (DIR *dp, FILINFO *fno);
FRESULT f_stat (const TCHAR *path, FILINFO *fno);
FRESULT f_mount (FATFS *fs, const TCHAR *path, BYTE opt);
FRESULT f_unmount (const TCHAR *path);
void ff_full_path (char *o, int n, const char *path);  /* <root> + path */
#endif
