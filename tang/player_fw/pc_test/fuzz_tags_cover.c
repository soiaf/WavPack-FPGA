// SPDX-License-Identifier: BSD-3-Clause
/* fuzz_tags_cover.c -- the player's tag and cover code (tags.c, cover.c, tjpgd) on damaged input, on the PC. BSD.
 *   fz decode IMG OUT.ppm      decode a picture file, write the COVER_N x COVER_N result, check every row comes once, in order
 *   fz tags FILE               print a file's tags (and their terminal cells)
 *   fz find FILE               cover_find + cover_decode on a .wv (its embedded cover)
 *   fz fuzz SEEDDIR ITER SEED  mutated seeds through tags_read, text_cells, cover_find, cover_decode */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "ff.h"
#include "tags.h"
#include "cover.h"
void *pd_open (const char *path); void pd_close (void *d);
int pd_next (void *d, const char *dirpath, char *name, int n, int *isdir, unsigned long long *size);

uint32_t now_ms (void) { struct timespec t; clock_gettime (CLOCK_MONOTONIC, &t); return (uint32_t)(t.tv_sec * 1000 + t.tv_nsec / 1000000); }
static uint16_t pic[COVER_N][COVER_N]; static int next_row, row_err;
static void row_cb (int r, const uint16_t *px, void *ctx)
{
    (void)ctx;
    if (r != next_row || r < 0 || r >= COVER_N) { row_err++; return; }
    memcpy (pic[r], px, sizeof pic[r]); next_row++;
}
static int ticks; static void tick (void) { ticks++; }
static int decode (const char *path, uint32_t off, uint32_t len)
{
    next_row = 0; row_err = 0;
    int rc = cover_decode (path, off, len, row_cb, NULL, tick);
    if (rc == COVER_OK && (next_row != COVER_N || row_err)) { fprintf (stderr, "ROWS: %d rows, %d out of order\n", next_row, row_err); abort (); }
    if (rc != COVER_OK && row_err) { fprintf (stderr, "ROWS out of order on a failed decode\n"); abort (); }
    return rc;
}
static void write_file (const char *p, const uint8_t *b, size_t n) { FILE *f = fopen (p, "wb"); fwrite (b, 1, n, f); fclose (f); }
static uint8_t *read_file (const char *p, size_t *n)
{
    FILE *f = fopen (p, "rb"); if (!f) return NULL;
    fseek (f, 0, SEEK_END); *n = (size_t)ftell (f); fseek (f, 0, SEEK_SET);
    uint8_t *b = malloc (*n + 1); if (fread (b, 1, *n, f) != *n) { fclose (f); free (b); return NULL; } fclose (f); return b;
}
static void tags_all (const char *path, int print)
{
    tags_t t; tags_read (path, &t);
    const char *v[3] = { t.title, t.artist, t.album };
    for (int i = 0; i < 3; i++) {
        if (strlen (v[i]) >= TAG_BYTES) { fprintf (stderr, "TAG too long\n"); abort (); }
        uint8_t c[200]; int n = text_cells (v[i], c, 80, 0), m = text_cells (v[i], c, 80, 1);
        if (n > 80 || m > 80) abort ();
        for (int k = 0; k < m; k++) if (c[k] < 0x20 || c[k] > 0x7E) { fprintf (stderr, "ASCII cell %02x\n", c[k]); abort (); }
        if (print) { n = text_cells (v[i], c, 80, 0); printf ("  [%s] -> \"", v[i]); for (int k = 0; k < n; k++) putchar (c[k] < 0x80 ? c[k] : '~'); printf ("\"\n"); }
    }
}
static unsigned long long rs;
static unsigned rnd (void) { rs = rs * 6364136223846793005ULL + 1442695040888963407ULL; return (unsigned)(rs >> 33); }
static size_t mutate (uint8_t *b, size_t n, size_t cap)
{
    int k = 1 + rnd () % 8;
    while (k--) {
        unsigned op = rnd () % 10; size_t at;
        /* half the changes near the end (the tags) or the start (the JPEG headers) */
        if (!n) break;
        if (rnd () & 1) at = n - 1 - rnd () % (n < 600 ? n : 600); else at = rnd () % (n < 2000 ? n : 2000);
        if (rnd () % 4 == 0) at = rnd () % n;
        switch (op) {
        case 0: case 1: case 2: b[at] ^= (uint8_t)(1u << (rnd () % 8)); break;
        case 3: b[at] = (uint8_t)rnd (); break;
        case 4: { static const uint8_t I[] = { 0, 0xFF, 0x7F, 0x80, 0xFE, 0x01, 0x20, 0xC0, 0xE0, 0xF0 }; b[at] = I[rnd () % sizeof I]; break; }
        case 5: if (at + 4 <= n) { uint32_t v = (rnd () & 1) ? 0xFFFFFFFFu - rnd () % 64 : rnd () % 70000; memcpy (b + at, &v, 4); } break;
        case 6: n = at + 1; break;                                                          /* cut */
        case 7: if (n + 16 < cap) { memmove (b + at + 16, b + at, n - at); for (int i = 0; i < 16; i++) b[at + i] = (uint8_t)rnd (); n += 16; } break;
        case 8: if (at + 16 < n) { memmove (b + at, b + at + 16, n - at - 16); n -= 16; } break;
        default: if (n > 8) { size_t a = rnd () % n, l = 1 + rnd () % 8; if (a + l < n && at + l < n) memcpy (b + at, b + a, l); } break;
        }
    }
    return n;
}
int main (int argc, char **argv)
{
    if (argc < 3) { fprintf (stderr, "usage: see fz.c\n"); return 2; }
    char cwd[400]; if (!getcwd (cwd, sizeof cwd)) return 2;
    if (!strcmp (argv[1], "decode")) {
        snprintf (ff_root, sizeof ff_root, "%s", "/");
        size_t n; uint8_t *b = read_file (argv[2], &n); if (!b) return 2; free (b);
        int rc = decode (argv[2], 0, (uint32_t)n);
        printf ("%s: %d (rows %d)\n", argv[2], rc, next_row);
        if (rc == COVER_OK && argc > 3) {
            FILE *f = fopen (argv[3], "wb"); fprintf (f, "P6 %d %d 255\n", COVER_N, COVER_N);
            for (int y = 0; y < COVER_N; y++) for (int x = 0; x < COVER_N; x++) { uint16_t v = pic[y][x]; fputc ((v >> 11) << 3, f); fputc (((v >> 5) & 63) << 2, f); fputc ((v & 31) << 3, f); }
            fclose (f);
        }
        return rc;
    }
    if (!strcmp (argv[1], "tags")) { snprintf (ff_root, sizeof ff_root, "/"); tags_all (argv[2], 1); return 0; }
    if (!strcmp (argv[1], "find")) {
        snprintf (ff_root, sizeof ff_root, "/");
        char p[600]; uint32_t off, len; int emb;
        if (!cover_find (argv[2], "/nonexistent", p, sizeof p, &off, &len, &emb)) { printf ("no cover\n"); return 1; }
        printf ("cover in %s at %u, %u bytes (embedded %d): %d\n", p, off, len, emb, decode (p, off, len));
        return 0;
    }
    if (!strcmp (argv[1], "fuzz") && argc >= 5) {
        const char *sd = argv[2]; long iter = atol (argv[3]); rs = (unsigned long long)atol (argv[4]) * 2654435761ULL + 1;
        char work[512]; snprintf (work, sizeof work, "%s/fzwork_%s", cwd, argv[4]);
        char cmd[700]; snprintf (cmd, sizeof cmd, "mkdir -p '%s'", work); if (system (cmd)) return 2;
        snprintf (ff_root, sizeof ff_root, "%s", work);
        char names[64][256]; int ns = 0, isd; unsigned long long sz; void *d = pd_open (sd);
        while (d && ns < 64 && pd_next (d, sd, names[ns], 256, &isd, &sz)) ns++;
        pd_close (d);
        size_t cap = 8u << 20; uint8_t *b = malloc (cap); long ok_dec = 0, ok_tags = 0;
        for (long it = 0; it < iter; it++) {
            char p[800]; snprintf (p, sizeof p, "%s/%s", sd, names[rnd () % ns]);
            size_t n; uint8_t *s = read_file (p, &n); if (!s || n > cap / 2) { free (s); continue; }
            memcpy (b, s, n); free (s);
            n = mutate (b, n, cap);
            int is_wv = strstr (p, ".wv") != NULL;
            char fp[800]; snprintf (fp, sizeof fp, "%s/%s", work, is_wv ? "x.wv" : "cover.jpg");
            unlink (fp); write_file (fp, b, n);
            if (is_wv) {
                tags_all ("/x.wv", 0); ok_tags++;
                char cp[600]; uint32_t off, len; int emb;
                if (cover_find ("/x.wv", "/", cp, sizeof cp, &off, &len, &emb) && emb) ok_dec += decode (cp, off, len) == COVER_OK;
            } else ok_dec += decode ("/cover.jpg", 0, (uint32_t)n) == COVER_OK;
            if (it % 20000 == 0) { printf ("%ld ...\n", it); fflush (stdout); }
        }
        printf ("fuzz done: %ld iterations, %ld tag reads, %ld covers decoded\n", iter, ok_tags, ok_dec);
        return 0;
    }
    return 2;
}
