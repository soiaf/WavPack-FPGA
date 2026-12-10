// SPDX-License-Identifier: BSD-3-Clause
/* win_os.c -- the Windows side of the pack tools. BSD.
 * pack_os.h's functions, a directory listing (pd_*, as mister/linux/posix_dir.c) and plain file access (wf_*) for ff_win.c,
 * all with UTF-8 names turned into UTF-16 for Windows. Kept apart from ff.h: windows.h has its own BYTE / WORD / DWORD. */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <shellapi.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <wchar.h>

/* UTF-8 path -> a full UTF-16 path with the \\?\ prefix (long paths); NULL on failure; free () it */
static wchar_t *wide_path (const char *u)
{
    int n = MultiByteToWideChar (CP_UTF8, 0, u, -1, NULL, 0);
    if (n <= 0) return NULL;
    wchar_t *w = (wchar_t *)malloc (sizeof (wchar_t) * (size_t)n);
    if (!w) return NULL;
    MultiByteToWideChar (CP_UTF8, 0, u, -1, w, n);
    for (wchar_t *p = w; *p; p++) if (*p == L'/') *p = L'\\';
    if (!wcsncmp (w, L"\\\\?\\", 4)) return w;
    DWORD m = GetFullPathNameW (w, 0, NULL, NULL);
    if (!m) return w;                                   /* (as given) */
    wchar_t *full = (wchar_t *)malloc (sizeof (wchar_t) * ((size_t)m + 8));
    if (!full) return w;
    if (!GetFullPathNameW (w, m, full + 0, NULL)) { free (full); return w; }
    free (w);
    wchar_t *out = (wchar_t *)malloc (sizeof (wchar_t) * ((size_t)m + 16));
    if (!out) return full;
    if (!wcsncmp (full, L"\\\\", 2)) { wcscpy (out, L"\\\\?\\UNC\\"); wcscat (out, full + 2); }   /* \\server\share */
    else { wcscpy (out, L"\\\\?\\"); wcscat (out, full); }
    free (full);
    return out;
}
static int to_utf8 (const wchar_t *w, char *o, int n)
{
    int k = WideCharToMultiByte (CP_UTF8, 0, w, -1, o, n, NULL, NULL);
    if (k <= 0) { if (n > 0) o[0] = 0; return 0; }
    return 1;
}

/* ---------------- pack_os.h ---------------- */
FILE *os_fopen (const char *u, const char *mode)
{
    wchar_t *w = wide_path (u), wm[8]; FILE *f;
    if (!w) return NULL;
    MultiByteToWideChar (CP_UTF8, 0, mode, -1, wm, 8);
    f = _wfopen (w, wm);
    free (w);
    return f;
}
int os_seek (FILE *f, uint64_t pos) { return _fseeki64 (f, (__int64)pos, SEEK_SET); }
int os_seek_end (FILE *f) { return _fseeki64 (f, 0, SEEK_END); }
uint64_t os_tell (FILE *f) { return (uint64_t)_ftelli64 (f); }
void os_args (int *argc, char ***argv)
{
    int n = 0;
    LPWSTR *wa = CommandLineToArgvW (GetCommandLineW (), &n);
    SetConsoleOutputCP (CP_UTF8);
    if (!wa) return;
    char **a = (char **)calloc ((size_t)n + 1, sizeof *a);
    if (!a) return;
    for (int i = 0; i < n; i++) {
        int k = WideCharToMultiByte (CP_UTF8, 0, wa[i], -1, NULL, 0, NULL, NULL);
        a[i] = (char *)malloc ((size_t)(k > 0 ? k : 1));
        if (!a[i]) return;
        if (k <= 0) a[i][0] = 0; else WideCharToMultiByte (CP_UTF8, 0, wa[i], -1, a[i], k, NULL, NULL);
    }
    LocalFree (wa);
    *argc = n; *argv = a;
}

/* ---------------- the directory listing (posix_dir.c's interface) ---------------- */
typedef struct { HANDLE h; WIN32_FIND_DATAW fd; int first; } pd_t;
void *pd_open (const char *path)
{
    size_t l = strlen (path);
    char *pat = (char *)malloc (l + 3);
    if (!pat) return NULL;
    memcpy (pat, path, l); pat[l] = '/'; pat[l + 1] = '*'; pat[l + 2] = 0;
    wchar_t *w = wide_path (pat);
    free (pat);
    if (!w) return NULL;
    pd_t *d = (pd_t *)calloc (1, sizeof *d);
    if (!d) { free (w); return NULL; }
    d->h = FindFirstFileW (w, &d->fd);
    free (w);
    if (d->h == INVALID_HANDLE_VALUE) { free (d); return NULL; }
    d->first = 1;
    return d;
}
void pd_close (void *v) { pd_t *d = (pd_t *)v; if (d) { FindClose (d->h); free (d); } }
int pd_next (void *v, const char *dirpath, char *name, int n, int *isdir, unsigned long long *size)
{
    pd_t *d = (pd_t *)v; (void)dirpath;
    for (;;) {
        if (!d->first && !FindNextFileW (d->h, &d->fd)) return 0;
        d->first = 0;
        if (!wcscmp (d->fd.cFileName, L".") || !wcscmp (d->fd.cFileName, L"..")) continue;
        if (!to_utf8 (d->fd.cFileName, name, n)) continue;      /* (a name too long for the buffer) */
        *isdir = (d->fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) ? 1 : 0;
        *size = ((unsigned long long)d->fd.nFileSizeHigh << 32) | d->fd.nFileSizeLow;
        return 1;
    }
}

/* ---------------- plain files, for ff_win.c (handles as small numbers) ---------------- */
#define WF_MAX 32
static HANDLE wf_h[WF_MAX];
int wf_open (const char *u, int *isdir, unsigned long long *size)   /* >= 0 the file, -1 not found, -2 another error */
{
    wchar_t *w = wide_path (u);
    if (!w) return -2;
    DWORD at = GetFileAttributesW (w);
    if (at == INVALID_FILE_ATTRIBUTES) { DWORD e = GetLastError (); free (w); return (e == ERROR_FILE_NOT_FOUND || e == ERROR_PATH_NOT_FOUND) ? -1 : -2; }
    if (isdir) *isdir = (at & FILE_ATTRIBUTE_DIRECTORY) ? 1 : 0;
    if (at & FILE_ATTRIBUTE_DIRECTORY) { free (w); return size ? (*size = 0, -3) : -3; }
    HANDLE h = CreateFileW (w, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_EXISTING, FILE_FLAG_SEQUENTIAL_SCAN, NULL);
    free (w);
    if (h == INVALID_HANDLE_VALUE) return -2;
    for (int i = 0; i < WF_MAX; i++) if (!wf_h[i]) {
        LARGE_INTEGER s; wf_h[i] = h;
        if (size) *size = GetFileSizeEx (h, &s) ? (unsigned long long)s.QuadPart : 0;
        return i;
    }
    CloseHandle (h);
    return -2;
}
void wf_close (int i) { if (i >= 0 && i < WF_MAX && wf_h[i]) { CloseHandle (wf_h[i]); wf_h[i] = NULL; } }
int wf_seek (int i, unsigned long long pos)   /* 1 ok */
{
    LARGE_INTEGER p; p.QuadPart = (LONGLONG)pos;
    return i >= 0 && i < WF_MAX && wf_h[i] && SetFilePointerEx (wf_h[i], p, NULL, FILE_BEGIN);
}
long wf_read (int i, void *b, long n)          /* bytes read; 0 at the end; -1 an error */
{
    long got = 0;
    if (i < 0 || i >= WF_MAX || !wf_h[i]) return -1;
    while (got < n) {
        DWORD r = 0;
        if (!ReadFile (wf_h[i], (char *)b + got, (DWORD)(n - got), &r, NULL)) return got ? got : -1;
        if (r == 0) break;
        got += (long)r;
    }
    return got;
}
int wf_size_of (int i, unsigned long long *s)   /* 1 ok */
{
    LARGE_INTEGER v;
    if (i < 0 || i >= WF_MAX || !wf_h[i] || !GetFileSizeEx (wf_h[i], &v)) return 0;
    *s = (unsigned long long)v.QuadPart;
    return 1;
}
const uint8_t *os_map (const char *u, uint64_t *size)
{
    wchar_t *w = wide_path (u); LARGE_INTEGER s; const uint8_t *p = NULL;
    if (!w) return NULL;
    HANDLE f = CreateFileW (w, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, FILE_FLAG_RANDOM_ACCESS, NULL);
    free (w);
    if (f == INVALID_HANDLE_VALUE) return NULL;
    if (GetFileSizeEx (f, &s) && s.QuadPart > 0) {
        HANDLE m = CreateFileMappingW (f, NULL, PAGE_READONLY, 0, 0, NULL);
        if (m) { p = (const uint8_t *)MapViewOfFile (m, FILE_MAP_READ, 0, 0, 0); CloseHandle (m); }
        if (p) *size = (uint64_t)s.QuadPart;
    }
    CloseHandle (f);
    return p;
}
