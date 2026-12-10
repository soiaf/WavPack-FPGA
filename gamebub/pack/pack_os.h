// SPDX-License-Identifier: BSD-3-Clause
/* pack_os.h -- what mkwvpak and wvpak_check need from the operating system beyond standard C. BSD.
 * Linux / macOS: the C library. Windows (win/win_os.c): file names in UTF-8 everywhere inside the tools (the command line is
 * read as UTF-16 and converted; files are opened with their UTF-16 names, so accented and other non-ASCII names work, and paths
 * past 260 characters too); 64-bit seeks; the console set to UTF-8 for the notes. */
#ifndef PACK_OS_H
#define PACK_OS_H
#include <stdio.h>
#include <stdint.h>
#ifdef _WIN32
FILE *os_fopen (const char *utf8_path, const char *mode);
int   os_seek (FILE *f, uint64_t pos);                 /* 0 ok */
int   os_seek_end (FILE *f);                           /* 0 ok */
uint64_t os_tell (FILE *f);
void  os_args (int *argc, char ***argv);               /* the command line as UTF-8; the console's output in UTF-8 */
const uint8_t *os_map (const char *utf8_path, uint64_t *size);   /* the whole file mapped read-only; NULL on failure */
#else
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <sys/types.h>
static inline FILE *os_fopen (const char *p, const char *m) { return fopen (p, m); }
static inline int os_seek (FILE *f, uint64_t pos) { return fseeko (f, (off_t)pos, SEEK_SET); }
static inline int os_seek_end (FILE *f) { return fseeko (f, 0, SEEK_END); }
static inline uint64_t os_tell (FILE *f) { return (uint64_t)ftello (f); }
static inline void os_args (int *argc, char ***argv) { (void)argc; (void)argv; }
static inline const uint8_t *os_map (const char *p, uint64_t *size)
{
    struct stat st; void *m; int fd = open (p, O_RDONLY);
    if (fd < 0) return NULL;
    if (fstat (fd, &st) || st.st_size <= 0) { close (fd); return NULL; }
    m = mmap (NULL, (size_t)st.st_size, PROT_READ, MAP_PRIVATE, fd, 0);
    close (fd);
    if (m == MAP_FAILED) return NULL;
    *size = (uint64_t)st.st_size;
    return (const uint8_t *)m;
}
#endif
#endif
