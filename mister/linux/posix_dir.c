// SPDX-License-Identifier: BSD-3-Clause
/* posix_dir.c -- directory listing for ff_posix.c, in its own file: <dirent.h>'s DIR is not FatFs's DIR. BSD. */
#include <dirent.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
void *pd_open (const char *path) { return opendir (path); }
void pd_close (void *d) { if (d) closedir ((DIR *)d); }
/* the next entry: 1 (name, isdir, size filled), 0 at the end */
int pd_next (void *d, const char *dirpath, char *name, int n, int *isdir, unsigned long long *size)
{
    struct dirent *e;
    while ((e = readdir ((DIR *)d)) != NULL) {
        if (!strcmp (e->d_name, ".") || !strcmp (e->d_name, "..")) continue;
        char full[1024]; struct stat st;
        snprintf (full, sizeof full, "%s/%s", dirpath, e->d_name);
        if (stat (full, &st)) continue;
        snprintf (name, (size_t)n, "%s", e->d_name);
        *isdir = S_ISDIR (st.st_mode) ? 1 : 0; *size = (unsigned long long)st.st_size;
        return 1;
    }
    return 0;
}
